#include "joint.h"
#include "TCA9548A.h"
#include "PCF8575.h"
#include "AS5600.h"
#include "uros_logger.h"
#include "driver/rmt_tx.h"
#include "esp_err.h"
#include <math.h>
#include "esp_timer.h"
#include <string.h>
#define TAG "joint"

/* 2π, compatible with C99 (M_PI may be unavailable without _GNU_SOURCE) */
#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif


#define STEP_MOTOR_RESOLUTION_HZ 1000000 // 1MHz resolution

static TaskHandle_t s_joint_task_handle = NULL;

IRAM_ATTR
static bool joint_rmt_tx_done_cb(rmt_channel_handle_t ch, const rmt_tx_done_event_data_t *e, void *arg) {
    robot_joint_t *j = arg;
    BaseType_t woken = pdFALSE;
    if (!j) return false;
    if (__atomic_sub_fetch(&j->tx_pending, 1, __ATOMIC_ACQ_REL) == 0) {
        j->ramp_done = true;
        if (s_joint_task_handle)
            xTaskNotifyFromISR(s_joint_task_handle, NOTIFY_RAMP_DONE, eSetBits, &woken);
    }
    return woken == pdTRUE;
}

void joint_set_task_handle(TaskHandle_t handle) {
    ASYNC_SAFE_LOGD(TAG, "Setting joint task handle: %p", handle);
    s_joint_task_handle = handle;
}

bool joint_init(robot_joint_t* joint){
    if (joint == NULL) {
        ASYNC_SAFE_LOGE(TAG, "joint_init called with NULL pointer");
        return false;
    }

    ASYNC_SAFE_LOGI(TAG, "[%s] Starting joint initialization on GPIO %d", 
                    joint->name ? joint->name : "unknown", (int)joint->step_pwm_channel);
    
    //joint state
    joint->target_frequency     = 0;
    joint->target_steps         = 0;
    joint->enabled              = false;
    joint->current_frequency    = 0;
    joint->current_dir          = true;
    joint->target_dir           = false;
    joint->target_enable        = false;

    // Continuous position tracker
    if (joint->gear_ratio <= 1e-6f) {
        ASYNC_SAFE_LOGW(TAG, "[%s] Invalid gear_ratio %.6f; defaulting to 1.0",
                        joint->name ? joint->name : "unknown", (double)joint->gear_ratio);
        joint->gear_ratio = 1.0f;
    }
    joint->prev_motor_angle_rad = 0.0;
    joint->total_rad            = 0.0;
    joint->velocity_rad_s       = 0.0;
    joint->tracker_initialized  = false;
    joint->prev_sample_time_us  = 0;

    //RMT state
    joint->rmt_channel          = NULL;
    joint->curve_encoders[0]    = NULL;
    joint->curve_encoders[1]    = NULL;
    joint->uniform_encoder      = NULL;
    joint->active_curve_index   = 0;
    joint->curve_ready          = false;
    
    joint->abort_epoch          = 0;
    joint->tx_pending           = 0;
    joint->tx_ring              = 0;
    memset(&joint->curve_payloads, 0, sizeof(joint->curve_payloads));
    memset(&joint->uniform_payloads, 0, sizeof(joint->uniform_payloads));

    // Ramp state
    joint->phase                = PHASE_IDLE;
    joint->ramp_start_time_us   = 0;
    joint->ramp_start_frequency = 0;
    joint->ramp_accel_sign      = 0;
    joint->ramp_done            = false;
    joint->curve_ready          = false;

    // Motion plan
    memset(&joint->motion_plan, 0, sizeof(motion_plan_t));
    
    if (!set_pin(joint->pcf_en_pin, !joint->enabled)) {
        ASYNC_SAFE_LOGE(TAG, "[%s] Failed to set enable via I2C on pin %d", 
                        joint->name, (int)joint->pcf_en_pin);
        //return false;
    }

    // RMT CHANNEL INIT
    rmt_tx_channel_config_t tx_chan_config = {
        .clk_src = RMT_CLK_SRC_DEFAULT,
        .gpio_num = joint->step_pwm_channel,
        .mem_block_symbols = 64,
        .resolution_hz = STEP_MOTOR_RESOLUTION_HZ,
        .trans_queue_depth = 10,
    };

    esp_err_t err = rmt_new_tx_channel(&tx_chan_config, &joint->rmt_channel);
    if (err != ESP_OK) {
        ASYNC_SAFE_LOGE(TAG, "[%s] Failed to create RMT channel: %s", 
                        joint->name ? joint->name : "unknown", esp_err_to_name(err));
        return false;
    }

    rmt_tx_event_callbacks_t cbs = {
        .on_trans_done = joint_rmt_tx_done_cb,
    };
    
    err = rmt_tx_register_event_callbacks(joint->rmt_channel, &cbs, joint);
    if (err != ESP_OK) {
        ASYNC_SAFE_LOGE(TAG, "[%s] Failed to register RMT callbacks: %s", 
                        joint->name ? joint->name : "unknown", esp_err_to_name(err));
        goto init_fail;
    }

    stepper_motor_encoder_config_t stepper_config = {
        .resolution = STEP_MOTOR_RESOLUTION_HZ,
        .abort_epoch = &joint->abort_epoch
    };
    
    // uniform encoder
    err = rmt_new_stepper_motor_uniform_encoder(&stepper_config, &joint->uniform_encoder);
    if (err != ESP_OK) {
        ASYNC_SAFE_LOGE(TAG, "[%s] Failed to create uniform encoder: %s", 
                        joint->name ? joint->name : "unknown", esp_err_to_name(err));
        goto init_fail;
    }

    // curve encoder (double buffer)
    err = rmt_new_stepper_motor_curve_encoder(&stepper_config, &joint->curve_encoders[0]);
    if (err != ESP_OK) goto init_fail;

    err = rmt_new_stepper_motor_curve_encoder(&stepper_config, &joint->curve_encoders[1]);
    if (err != ESP_OK) goto init_fail;

    rmt_enable(joint->rmt_channel);

    ASYNC_SAFE_LOGI(TAG, "[%s] Successfully initialized joint", joint->name ? joint->name : "unknown");
    return true;

init_fail:
    // Cleanup if any initialization fails halfway through
    if (joint->curve_encoders[0]) rmt_del_encoder(joint->curve_encoders[0]);
    if (joint->curve_encoders[1]) rmt_del_encoder(joint->curve_encoders[1]);
    if (joint->uniform_encoder) rmt_del_encoder(joint->uniform_encoder);
    if (joint->rmt_channel) rmt_del_channel(joint->rmt_channel);
    joint->curve_encoders[0] = NULL;
    joint->curve_encoders[1] = NULL;
    joint->uniform_encoder = NULL;
    joint->rmt_channel = NULL;
    return false;
}

// ENCODER
bool joint_read_position(robot_joint_t* joint) {
    if (joint == NULL) {
        return false;
    }
    //switch tca channel
    if (!set_i2c_mux_channel(joint->tca_mux_channel)) {
        ASYNC_SAFE_LOGE(TAG, "[%s] Failed to set I2C mux channel: %d",
                        joint->name ? joint->name : "unknown",
                        (int)joint->tca_mux_channel);
        return false;
    }

    // Read raw 12-bit motor angle from AS5600.
    uint16_t raw = read_raw_angle();
    if (raw == AS5600_ERROR_I2C_INIT) {
        ASYNC_SAFE_LOGE(TAG, "[%s] AS5600 I2C not init on mux %d",
                        joint->name ? joint->name : "unknown",
                        (int)joint->tca_mux_channel);
        /* Do NOT modify tracker state on sensor error. */
        return false;
    }
    if (raw == AS5600_ERROR_I2C_READ) {
        ASYNC_SAFE_LOGE(TAG, "[%s] AS5600 I2C read failed on mux %d",
                        joint->name ? joint->name : "unknown",
                        (int)joint->tca_mux_channel);
        return false;
    }

    double motor_angle_rad = (double)raw * (double)AS5600_RAW_TO_RADIANS;

    int64_t now_us = esp_timer_get_time();

    if (!joint->tracker_initialized) {
        joint->prev_motor_angle_rad = motor_angle_rad;
        joint->prev_sample_time_us  = now_us;
        joint->tracker_initialized  = true;
        return true;
    }

    double delta_motor = motor_angle_rad - joint->prev_motor_angle_rad;
    if (delta_motor > M_PI)  delta_motor -= 2.0 * M_PI;
    if (delta_motor < -M_PI) delta_motor += 2.0 * M_PI;

    // Apply gear reduction to get joint delta
    double delta_joint = delta_motor / (double)joint->gear_ratio;

    // Accumulate into continuous joint position 
    joint->total_rad += delta_joint;

    // Velocity (signed, in rad/s)
    int64_t dt_us = now_us - joint->prev_sample_time_us;
    if (dt_us > 0) {
        joint->velocity_rad_s = delta_joint / ((double)dt_us * 1e-6);
    }

    // Update reference for next sample.
    joint->prev_motor_angle_rad = motor_angle_rad;
    joint->prev_sample_time_us  = now_us;

    return true;
}

// STEPPER MOTOR EXECUTION
float joint_get_actual_frequency(robot_joint_t* joint) {
    const char* j_name = joint->name; 

    if (joint->phase == PHASE_IDLE) return 0.0f;
    if (joint->phase == PHASE_CRUISE) return joint->motion_plan.peak_freq;
    
    int64_t elapsed_us = esp_timer_get_time() - joint->ramp_start_time_us;
    float elapsed_s = (float)elapsed_us / 1000000.0f;
    
    // a_avg = a_max * (1 - P/2)
    float a_avg = joint->motion_profile_config.max_acceleration_hz_s *
             (1.0f - joint->motion_profile_config.jerk_ratio / 2.0f);
    
    // v = v0 + at
    float estimated_v = joint->ramp_start_frequency + (joint->ramp_accel_sign * a_avg * elapsed_s);
    
    float target_v = (joint->phase == PHASE_ACCEL) ? joint->motion_plan.peak_freq : joint->motion_plan.end_freq;
    
    // Log delta times and calculated variables
    ASYNC_SAFE_LOGD(TAG, "[%s] dt_us: %lld, dt_s: %.6f, a_avg: %.2f", 
                    j_name, (long long)elapsed_us, elapsed_s, a_avg);
                    
    ASYNC_SAFE_LOGD(TAG, "[%s] sign: %d, est_v: %.2f, target_v: %.2f", 
                    j_name, joint->ramp_accel_sign, estimated_v, target_v);
    
    if ((joint->ramp_accel_sign > 0 && estimated_v > target_v) || //clamp the freq on accel
        (joint->ramp_accel_sign < 0 && estimated_v < target_v)) { //clamp the freq on decel
        
        ASYNC_SAFE_LOGD(TAG, "[%s] Clamping est_v to target_v: %.2f", j_name, target_v);
        return target_v;
    }
    
    return estimated_v;
}

bool joint_plan_movement(robot_joint_t* joint, uint32_t displacement_steps, int32_t frequency_hz) {
    const char* j_name = joint->name ? joint->name : "unknown";
    ASYNC_SAFE_LOGI(TAG, "[%s] Planning: %lu steps at %ld Hz", j_name, (unsigned long)displacement_steps, (long)frequency_hz);

    if (joint->phase == PHASE_IDLE) {
        joint_set_direction(joint, frequency_hz > 0);
    }

    float actual_start_freq_mag = joint_get_actual_frequency(joint);
    float actual_start_freq_signed = joint->current_dir ? actual_start_freq_mag : -actual_start_freq_mag;

    joint->target_steps = displacement_steps;
    joint->target_frequency = frequency_hz;
    joint->target_dir = frequency_hz > 0;
    if (!motion_profile_calculate(&joint->motion_profile_config, actual_start_freq_signed, displacement_steps, (float)frequency_hz, &joint->motion_plan)) {
        ASYNC_SAFE_LOGE(TAG, "[%s] Math error in motion profile calculation", j_name);
        return false;
    }
    joint->curve_ready = false;
    return true;
}

void joint_precalculate_curve(robot_joint_t* joint) {
    if (!joint) return;
    
    uint8_t inactive_idx = joint->active_curve_index ^ 1; 
    
    stepper_motor_curve_update_config_t update_config = {
        .accel_hz_per_s = joint->motion_profile_config.max_acceleration_hz_s,
        .jerk_ratio = joint->motion_profile_config.jerk_ratio,
    };

    if (joint->motion_plan.accel_steps > 0) {
        update_config.start_freq_hz = joint->motion_plan.start_freq;
        update_config.end_freq_hz = joint->motion_plan.peak_freq;
        update_config.max_steps = joint->motion_plan.accel_steps;
    } else if (joint->motion_plan.decel_steps > 0) {
        update_config.start_freq_hz = joint->motion_plan.peak_freq;
        update_config.end_freq_hz = joint->motion_plan.end_freq;
        update_config.max_steps = joint->motion_plan.decel_steps;
    } else {
        return;
    }
    
    rmt_update_stepper_motor_curve_table(joint->curve_encoders[inactive_idx], &update_config);
    joint->curve_ready = true;
}

void joint_abort_nonblocking(robot_joint_t *j) {
    if (j) __atomic_add_fetch(&j->abort_epoch, 1, __ATOMIC_RELEASE);
}

void joint_wait_idle(robot_joint_t *j) {
    if (!j) return;
    j->ramp_done = false;
    j->phase = PHASE_IDLE;
}

static bool joint_tx(robot_joint_t *j, rmt_encoder_handle_t enc, const void *payload, size_t sz) {
    rmt_transmit_config_t cfg = { .loop_count = 0, .flags.queue_nonblocking = true };
    __atomic_add_fetch(&j->tx_pending, 1, __ATOMIC_ACQ_REL); 
    esp_err_t e = rmt_transmit(j->rmt_channel, enc, payload, sz, &cfg);
    if (e != ESP_OK) {
        __atomic_sub_fetch(&j->tx_pending, 1, __ATOMIC_ACQ_REL);
        ASYNC_SAFE_LOGE(TAG, "[%s] rmt_transmit failed: %s", j->name, esp_err_to_name(e));
        return false;
    }
    return true;
}

bool joint_execute_movement(robot_joint_t* joint) {
    if (!joint) return false;
    const char* j_name = joint->name ? joint->name : "unknown";
    ASYNC_SAFE_LOGI(TAG, "[%s] Executing movement, Current phase: %d", j_name, joint->phase);

    if (joint->phase != PHASE_IDLE && !joint->ramp_done) {
        return true;
    }
    joint->ramp_done = false;

    // STATE MACHINE UPDATE
    switch (joint->phase) {
    case PHASE_IDLE:
        if (joint->motion_plan.accel_steps > 0) {
            joint->phase = PHASE_ACCEL;
        } else if (joint->motion_plan.cruise_steps > 0) {
            joint->phase = PHASE_CRUISE;
        } else if (joint->motion_plan.decel_steps > 0) {
            joint->phase = PHASE_DECEL;
        }
        break;
    case PHASE_ACCEL:
        if (joint->motion_plan.cruise_steps > 0) {
            joint->phase = PHASE_CRUISE;
        } else if (joint->motion_plan.decel_steps > 0) {
            joint->phase = PHASE_DECEL;
        } else {
            joint->phase = PHASE_IDLE;
        }
        break;
    case PHASE_CRUISE:
        joint->phase = (joint->motion_plan.decel_steps > 0) ? PHASE_DECEL : PHASE_IDLE;
        break;
    case PHASE_DECEL:
        if (joint->motion_plan.requires_reversal) {
            joint->motion_plan.requires_reversal = false;

            joint->phase = PHASE_IDLE;
            if (!joint_set_direction(joint, joint->target_dir)) {
                ASYNC_SAFE_LOGE(TAG, "[%s] Failed to flip DIR pin after reversal stop. Aborting.", j_name);
                return false;
            }
            ASYNC_SAFE_LOGI(TAG, "[%s] Stopped for reversal. DIR -> %d. Replanning.", j_name, (int)joint->current_dir);

            if (!joint_plan_movement(joint, joint->target_steps, joint->target_frequency)) {
                ASYNC_SAFE_LOGE(TAG, "[%s] Replan after reversal failed", j_name);
                return false;
            }
            return joint_execute_movement(joint);
        }
        joint->phase = PHASE_IDLE;
        break;
    }   
    
    // HARDWARE EXECUTION
    switch (joint->phase) {
    case PHASE_ACCEL: { 
        joint_set_enable(joint, true);

        if (joint->curve_ready) {
            joint->active_curve_index ^= 1;
            joint->curve_ready = false;
        } else {
            stepper_motor_curve_update_config_t update_config = {
                .start_freq_hz = joint->motion_plan.start_freq,
                .end_freq_hz = joint->motion_plan.peak_freq,
                .accel_hz_per_s = joint->motion_profile_config.max_acceleration_hz_s,
                .jerk_ratio = joint->motion_profile_config.jerk_ratio,
                .max_steps = joint->motion_plan.accel_steps,
            };
            rmt_update_stepper_motor_curve_table(joint->curve_encoders[joint->active_curve_index], &update_config);
        }

        joint->ramp_start_time_us = esp_timer_get_time();
        joint->ramp_start_frequency = joint->motion_plan.start_freq;
        joint->ramp_accel_sign = (joint->motion_plan.peak_freq >= joint->motion_plan.start_freq) ? 1 : -1;
        
        rmt_encoder_handle_t enc = joint->curve_encoders[joint->active_curve_index];
        stepper_motor_curve_payload_t *p = &joint->curve_payloads[joint->tx_ring++ % TX_RING];
        p->points = rmt_stepper_get_active_points(enc);
        p->epoch  = __atomic_load_n(&joint->abort_epoch, __ATOMIC_ACQUIRE);
        if (!joint_tx(joint, enc, p, sizeof(*p))) return false;
        
        break;
    }
    case PHASE_CRUISE: {
        joint_set_enable(joint, true);
        stepper_motor_uniform_payload_t *p = &joint->uniform_payloads[joint->tx_ring++ % TX_RING];
        rmt_stepper_uniform_prepare_payload(joint->uniform_encoder,
                                            (uint32_t)joint->motion_plan.peak_freq,
                                            joint->motion_plan.cruise_steps,
                                            p);
                                            
        joint->ramp_start_time_us = esp_timer_get_time();
        joint->ramp_start_frequency = joint->motion_plan.peak_freq;
        joint->ramp_accel_sign = 0;

        p->epoch = __atomic_load_n(&joint->abort_epoch, __ATOMIC_ACQUIRE);
        if (!joint_tx(joint, joint->uniform_encoder, p, sizeof(*p))) return false;
        
        break;
    }
    case PHASE_DECEL: {
        joint_set_enable(joint, true);
        if (joint->curve_ready) {
            joint->active_curve_index ^= 1;
            joint->curve_ready = false;
        } else {
            stepper_motor_curve_update_config_t update_config = {
                .start_freq_hz = joint->motion_plan.peak_freq,
                .end_freq_hz = joint->motion_plan.end_freq,
                .accel_hz_per_s = joint->motion_profile_config.max_acceleration_hz_s,
                .jerk_ratio = joint->motion_profile_config.jerk_ratio,
                .max_steps = joint->motion_plan.decel_steps,
            };
            rmt_update_stepper_motor_curve_table(joint->curve_encoders[joint->active_curve_index], &update_config);
        }

        joint->ramp_start_time_us = esp_timer_get_time();
        joint->ramp_start_frequency = joint->motion_plan.peak_freq;
        joint->ramp_accel_sign = -1;

        rmt_encoder_handle_t enc = joint->curve_encoders[joint->active_curve_index];
        stepper_motor_curve_payload_t *p = &joint->curve_payloads[joint->tx_ring++ % TX_RING];
        p->points = rmt_stepper_get_active_points(enc);
        p->epoch  = __atomic_load_n(&joint->abort_epoch, __ATOMIC_ACQUIRE);
        if (!joint_tx(joint, enc, p, sizeof(*p))) return false;

        break;
    }
    case PHASE_IDLE:
        joint->ramp_start_frequency = 0;
        joint->ramp_accel_sign = 0;
        joint_set_enable(joint, joint->target_enable);
        break;
    default:
        break;
    }

    return true;
}

bool joint_set_enable(robot_joint_t* joint, bool enable){    
    if(joint == NULL) {
        ASYNC_SAFE_LOGE(TAG, "joint_set_enable called with NULL pointer");
        return false;
    }

    if(joint->enabled == enable) return true;

    if (!set_pin(joint->pcf_en_pin, !enable)) { // HIGH deactivates the driver
        ASYNC_SAFE_LOGE(TAG, "[%s] Failed to set enable v  %d via I2C", joint->name, (int)joint->pcf_en_pin);
        return false;
    }
    
    joint->enabled = enable;
    return true;
}

bool joint_set_direction(robot_joint_t* joint, bool dir) {
    if (joint == NULL) {
        ASYNC_SAFE_LOGE(TAG, "joint_set_direction called with NULL pointer");
        return false;
    }

    if (joint->current_dir == dir) return true;

    if (!set_pin(joint->pcf_dir_pin, dir)) {
        ASYNC_SAFE_LOGE(TAG, "[%s] Failed to set DIR via I2C on pin %d", joint->name, (int)joint->pcf_dir_pin);
        return false;
    }
    
    joint->current_dir = dir;
    return true;
}

void joint_reset_position(robot_joint_t* joint) {
    if (joint == NULL) {
        ASYNC_SAFE_LOGE(TAG, "joint_reset_position called with NULL pointer");
        return;
    }
    joint->total_rad      = 0.0;
    joint->velocity_rad_s = 0.0;
    ASYNC_SAFE_LOGI(TAG, "[%s] Wheel odometry reset", joint->name ? joint->name : "unknown");
}