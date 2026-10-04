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

#define STEP_MOTOR_RESOLUTION_HZ 1000000 // 1MHz resolution
#define MAX_FREQUENCY 1300 // NEEDS TUNING
#define MIN_FREQ_HZ 100
#define DEFAULT_ACCEL_HZ_PER_SEC 1000.0f 
#define DEFAULT_JERK_RATIO 1.0f

static TaskHandle_t s_joint_task_handle = NULL;

IRAM_ATTR
static bool joint_rmt_tx_done_cb(rmt_channel_handle_t channel, const rmt_tx_done_event_data_t *edata, void *user_data) {
    robot_joint_t *joint = (robot_joint_t *)user_data;
    if (joint) {
        joint->ramp_done = true;
    }
    BaseType_t high_task_awoken = pdFALSE;
    if (s_joint_task_handle != NULL) {
        xTaskNotifyFromISR(s_joint_task_handle, NOTIFY_RAMP_DONE, eSetBits, &high_task_awoken);
    }
    return (high_task_awoken == pdTRUE);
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
    joint->current_position_rad = 0.0f;
    joint->current_frequency    = 0;
    joint->current_dir          = true;
    joint->target_dir           = false;
    joint->target_enable        = false;

    //RMT state
    joint->rmt_channel          = NULL;
    joint->curve_encoder        = NULL;
    joint->uniform_encoder      = NULL;
    joint->channel_enabled      = false;
    joint->curve_sample_payload = 0;
    memset(&joint->uniform_speed_payload, 0, sizeof(stepper_motor_uniform_payload_t));

    // Ramp state
    joint->phase                = PHASE_IDLE;
    joint->ramp_start_time_us   = 0;
    joint->ramp_start_frequency = 0;
    joint->ramp_accel_sign      = 0;
    joint->ramp_done            = false;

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
        goto init_fail; // Use goto for clean error handling/cleanup
    }

    stepper_motor_encoder_config_t stepper_config = {
        .resolution = STEP_MOTOR_RESOLUTION_HZ,
    };
    
    // uniform encoder
    err = rmt_new_stepper_motor_uniform_encoder(&stepper_config, &joint->uniform_encoder);
    if (err != ESP_OK) {
        ASYNC_SAFE_LOGE(TAG, "[%s] Failed to create uniform encoder: %s", 
                        joint->name ? joint->name : "unknown", esp_err_to_name(err));
        goto init_fail;
    }

    // curve encoder
    err = rmt_new_stepper_motor_curve_encoder(&stepper_config, &joint->curve_encoder);
    if (err != ESP_OK) {
        ASYNC_SAFE_LOGE(TAG, "[%s] Failed to create curve encoder: %s", 
                        joint->name ? joint->name : "unknown", esp_err_to_name(err));
        goto init_fail;
    }
    
    ASYNC_SAFE_LOGI(TAG, "[%s] Successfully initialized joint", joint->name ? joint->name : "unknown");
    return true;

init_fail:
    // Cleanup if any initialization fails halfway through
    if (joint->uniform_encoder) rmt_del_encoder(joint->uniform_encoder);
    if (joint->rmt_channel) rmt_del_channel(joint->rmt_channel);
    joint->uniform_encoder = NULL;
    joint->rmt_channel = NULL;
    return false;
}

// ENCODER
bool joint_read_position(robot_joint_t* joint){
    //switch mux
    if(!set_i2c_mux_channel(joint->tca_mux_channel)){
        ASYNC_SAFE_LOGE(TAG, "[%s] Failed to set I2C mux channel: %d", joint->name ? joint->name : "unknown", (int)joint->tca_mux_channel);
        return false;
    }
    
    // read as5600
    uint16_t raw_angle = read_raw_angle();
    if (raw_angle == AS5600_ERROR_I2C_INIT) {
        ASYNC_SAFE_LOGE(TAG, "[%s] AS5600 I2C not init on mux %d", joint->name ? joint->name : "unknown", (int)joint->tca_mux_channel);
        joint->current_position_rad = AS5600_ERROR_I2C_INIT;
        return false;
    } else if (raw_angle == AS5600_ERROR_I2C_READ) {
        ASYNC_SAFE_LOGE(TAG, "[%s] AS5600 I2C read failed on mux %d", joint->name ? joint->name : "unknown", (int)joint->tca_mux_channel);
        joint->current_position_rad = AS5600_ERROR_I2C_READ;
        return false;
    } else {
        joint->current_position_rad = (float)raw_angle * AS5600_RAW_TO_DEGREES;
        ASYNC_SAFE_LOGD(TAG, "[%s] Position read: raw=%d, rad=%.3f", joint->name ? joint->name : "unknown", (int)raw_angle, joint->current_position_rad);
        return true;
    }
}

// STEPPER MOTOR EXECUTION
float joint_get_actual_frequency(robot_joint_t* joint) {
    if (joint->phase == PHASE_IDLE) return 0.0f;
    if (joint->phase == PHASE_CRUISE) return joint->motion_plan.peak_freq;
    
    int64_t elapsed_us = esp_timer_get_time() - joint->ramp_start_time_us;
    float elapsed_s = (float)elapsed_us / 1000000.0f;
    
    // v = v0 + at
    float estimated_v = joint->ramp_start_frequency + 
                        (joint->ramp_accel_sign * joint->motion_profile_config.max_acceleration_hz_s * elapsed_s);
    
    float target_v = (joint->phase == PHASE_ACCEL) ? joint->motion_plan.peak_freq : joint->motion_plan.end_freq;
    
    if ((joint->ramp_accel_sign > 0 && estimated_v > target_v) || //clamp the freq on accel
        (joint->ramp_accel_sign < 0 && estimated_v < target_v)) { //clamp the freq on decel
        return target_v;
    }
    
    return estimated_v;
}

bool joint_plan_movement(robot_joint_t* joint, uint32_t displacement_steps, int32_t frequency_hz) {
    const char* j_name = joint->name ? joint->name : "unknown";
    ASYNC_SAFE_LOGI(TAG, "[%s] Planning: %lu steps at %ld Hz", j_name, (unsigned long)displacement_steps, (long)frequency_hz);

    float actual_start_freq_mag = joint_get_actual_frequency(joint);
    float actual_start_freq_signed = joint->current_dir ? actual_start_freq_mag : -actual_start_freq_mag;

    joint->target_steps = displacement_steps;
    joint->target_frequency = frequency_hz;
    joint->target_dir = frequency_hz > 0;
    if (!motion_profile_calculate(&joint->motion_profile_config, actual_start_freq_signed, displacement_steps, (float)frequency_hz, &joint->motion_plan)) {
        ASYNC_SAFE_LOGE(TAG, "[%s] Math error in motion profile calculation", j_name);
        return false;
    }

    if (joint->phase != PHASE_IDLE && joint->channel_enabled) {
        ASYNC_SAFE_LOGD(TAG, "[%s] Active movement detected. Soft-aborting RMT...", j_name);
        if (joint->phase == PHASE_CRUISE) {
            rmt_stepper_uniform_encoder_abort(joint->uniform_encoder);
        } else {
            rmt_stepper_curve_encoder_abort(joint->curve_encoder);
        }
        rmt_tx_wait_all_done(joint->rmt_channel, -1);
    }
    joint->ramp_done = false;
    joint->ramp_done = false;
    joint->phase = PHASE_IDLE; 
    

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
            joint->current_dir = joint->target_dir;

            if (!set_pin(joint->pcf_dir_pin, joint->current_dir)) {
                ASYNC_SAFE_LOGE(TAG, "[%s] Failed to flip DIR pin after reversal stop. Aborting.", j_name);
                joint->phase = PHASE_IDLE;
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
    default:
        break;
    }

    

    // HARDWARE EXECUTION
    switch (joint->phase) {
    case PHASE_ACCEL: {
        joint_set_enable(joint, true);
        stepper_motor_curve_update_config_t update_config = {
            .start_freq_hz = joint->motion_plan.start_freq,
            .end_freq_hz = joint->motion_plan.peak_freq,
            .accel_hz_per_s = joint->motion_profile_config.max_acceleration_hz_s,
            .jerk_ratio = joint->motion_profile_config.jerk_ratio,
            .max_steps = joint->motion_plan.accel_steps,
        };

        rmt_update_stepper_motor_curve_table(joint->curve_encoder, &update_config);
        joint->curve_sample_payload = rmt_stepper_get_active_points(joint->curve_encoder);

        joint->ramp_start_time_us = esp_timer_get_time();
        joint->ramp_start_frequency = joint->motion_plan.start_freq;
        // Direction of freq change. Handles speed-ups (+1) AND speed-downs (-1) during overrides
        joint->ramp_accel_sign = (joint->motion_plan.peak_freq >= joint->motion_plan.start_freq) ? 1 : -1;

        if (!joint->channel_enabled) {
            rmt_enable(joint->rmt_channel);
            joint->channel_enabled = true;
        }
        rmt_transmit_config_t tx_cfg = { .loop_count = 0 };
        esp_err_t err = rmt_transmit(joint->rmt_channel, joint->curve_encoder, &joint->curve_sample_payload, sizeof(joint->curve_sample_payload), &tx_cfg);
        if (err != ESP_OK) {
            ASYNC_SAFE_LOGE(TAG, "[%s] rmt_transmit failed in PHASE_ACCEL: %s", j_name, esp_err_to_name(err));
            return false;
        }
        break;
    }
    case PHASE_CRUISE: {
        joint_set_enable(joint, true);
        rmt_stepper_uniform_prepare_payload(joint->uniform_encoder,
                                            (uint32_t)joint->motion_plan.peak_freq,
                                            joint->motion_plan.cruise_steps,
                                            &joint->uniform_speed_payload);

        rmt_encoder_reset(joint->uniform_encoder);

        joint->ramp_start_time_us = esp_timer_get_time();
        joint->ramp_start_frequency = joint->motion_plan.peak_freq;
        joint->ramp_accel_sign = 0;

        if (!joint->channel_enabled) {
            rmt_enable(joint->rmt_channel);
            joint->channel_enabled = true;
        }
        rmt_transmit_config_t tx_cfg = { .loop_count = 0 };
        rmt_transmit(joint->rmt_channel, joint->uniform_encoder, &joint->uniform_speed_payload, sizeof(joint->uniform_speed_payload), &tx_cfg);
        break;
    }
    case PHASE_DECEL: {
        joint_set_enable(joint, true);
        stepper_motor_curve_update_config_t update_config = {
            .start_freq_hz = joint->motion_plan.peak_freq,
            .end_freq_hz = joint->motion_plan.end_freq,
            .accel_hz_per_s = joint->motion_profile_config.max_acceleration_hz_s,
            .jerk_ratio = joint->motion_profile_config.jerk_ratio,
            .max_steps = joint->motion_plan.decel_steps,
        };

        rmt_update_stepper_motor_curve_table(joint->curve_encoder, &update_config);
        joint->curve_sample_payload = rmt_stepper_get_active_points(joint->curve_encoder);

        joint->ramp_start_time_us = esp_timer_get_time();
        joint->ramp_start_frequency = joint->motion_plan.peak_freq;
        joint->ramp_accel_sign = -1;

        if (!joint->channel_enabled) {
            rmt_enable(joint->rmt_channel);
            joint->channel_enabled = true;
        }
        rmt_transmit_config_t tx_cfg = { .loop_count = 0 };
        esp_err_t err = rmt_transmit(joint->rmt_channel, joint->curve_encoder, &joint->curve_sample_payload, sizeof(joint->curve_sample_payload), &tx_cfg);
        if (err != ESP_OK) {
            ASYNC_SAFE_LOGE(TAG, "[%s] rmt_transmit failed in PHASE_DECEL: %s", j_name, esp_err_to_name(err));
            return false;
        }
        break;
    }
    case PHASE_IDLE:
        if (joint->channel_enabled) {
            rmt_disable(joint->rmt_channel);
            joint->channel_enabled = false;
        }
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
    if(joint->enabled == enable) return true;
    
    if(joint == NULL) {
        ASYNC_SAFE_LOGE(TAG, "joint_set_enable called with NULL pointer");
        return false;
    }

    if (!set_pin(joint->pcf_en_pin, !enable)) { // HIGH deactivates the driver
        ASYNC_SAFE_LOGE(TAG, "[%s] Failed to set enable v  %d via I2C", joint->name, (int)joint->pcf_en_pin);
        return false;
    }
    
    joint->enabled = enable;
    return true;
}