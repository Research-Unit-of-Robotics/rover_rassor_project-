#include "joint.h"
#include "TCA9548A.h"
#include "PCF8575.h"
#include "AS5600.h"
#include "uros_logger.h"
#include "driver/rmt_tx.h"
#include "stepper_motor_encoder.h"
#include "esp_err.h"
#include <math.h>

#define TAG "joint"

#define STEP_MOTOR_RESOLUTION_HZ 1000000 // 1MHz resolution
#define MAX_FREQUENCY 1300 // NEEDS TUNING
#define MIN_FREQ_HZ 100
#define DEFAULT_ACCEL_HZ_PER_SEC 1000.0f 
#define DEFAULT_JERK_RATIO 1.0f

static TaskHandle_t s_joint_task_handle = NULL;

void joint_set_task_handle(TaskHandle_t handle) {
    s_joint_task_handle = handle;
}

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

bool joint_init(robot_joint_t* joint){
    if (joint == NULL) {
        return false;
    }

    joint->is_ramping = false;
    joint->ramp_done = false;
    joint->channel_enabled = false;

    rmt_tx_channel_config_t tx_chan_config = {
        .clk_src = RMT_CLK_SRC_DEFAULT, // select clock source
        .gpio_num = joint->step_pwm_channel,
        .mem_block_symbols = 64,
        .resolution_hz = STEP_MOTOR_RESOLUTION_HZ,
        .trans_queue_depth = 10, // set the number of transactions that can be pending in the background
    };

    esp_err_t err = rmt_new_tx_channel(&tx_chan_config, &joint->rmt_channel);

    if (err != ESP_OK) {
        ASYNC_SAFE_LOGE(TAG, "Failed to create RMT channel for %s: %s", joint->name ? joint->name : "unknown", esp_err_to_name(err));
        rmt_del_channel(joint->rmt_channel);
        joint->rmt_channel = NULL;
        return false;
    }

    rmt_tx_event_callbacks_t cbs = {
        .on_trans_done = joint_rmt_tx_done_cb,
    };
    err = rmt_tx_register_event_callbacks(joint->rmt_channel, &cbs, joint);
    if (err != ESP_OK) {
        ASYNC_SAFE_LOGE(TAG, "Failed to register RMT callbacks for %s: %s", joint->name ? joint->name : "unknown", esp_err_to_name(err));
        rmt_del_channel(joint->rmt_channel);
        joint->rmt_channel = NULL;
        return false;
    }

    stepper_motor_encoder_config_t stepper_config = {
        .resolution = STEP_MOTOR_RESOLUTION_HZ,
    };
    
    err = rmt_new_stepper_motor_uniform_encoder(&stepper_config, &joint->uniform_encoder);

    if (err != ESP_OK) {
        ASYNC_SAFE_LOGE(TAG, "Failed to create uniform encoder for %s: %s", joint->name ? joint->name : "unknown", esp_err_to_name(err));
        rmt_del_channel(joint->rmt_channel);
        joint->rmt_channel = NULL;
        return false;
    }

    // Allocate memory for the curve encoder ONCE at boot
    err = rmt_new_stepper_motor_curve_encoder(&stepper_config, &joint->curve_encoder);

    if (err != ESP_OK) {
        ASYNC_SAFE_LOGE(TAG, "Failed to create curve encoder for %s: %s", joint->name ? joint->name : "unknown", esp_err_to_name(err));
        rmt_del_channel(joint->rmt_channel);
        joint->rmt_channel = NULL;
        return false;
    }
    
    ASYNC_SAFE_LOGI(TAG, "Initialized RMT TX channel on GPIO %d for joint %s", joint->step_pwm_channel, joint->name ? joint->name : "unknown");
    return true;
}

bool joint_read_position(robot_joint_t* joint){
    //switch mux
    if(!set_i2c_mux_channel(joint->tca_mux_channel)){
        ASYNC_SAFE_LOGE(TAG, "Failed to set channel: %d", joint->tca_mux_channel);
        return false;
    }
    // read as5600
    uint16_t raw_angle = read_raw_angle();
    if (raw_angle == AS5600_ERROR_I2C_INIT) {
        ASYNC_SAFE_LOGE(TAG, "AS5600 I2C not init on mux %d", joint->tca_mux_channel);
        joint->current_position_rad = AS5600_ERROR_I2C_INIT;
        return false;
    } else if (raw_angle == AS5600_ERROR_I2C_READ) {
        ASYNC_SAFE_LOGE(TAG, "AS5600 I2C read failed on mux %d", joint->tca_mux_channel);
        joint->current_position_rad = AS5600_ERROR_I2C_READ;
        return false;
    } else {
        joint->current_position_rad = (float)raw_angle * AS5600_RAW_TO_DEGREES;
        return true;
    }
}

// creates the rmt signal
bool joint_set_velocity(robot_joint_t* joint, int32_t frequency_hz){
    ASYNC_SAFE_LOGI(TAG, "Current frequency for %s: %d", joint->name ? joint->name : "unknown", joint->current_frequency);
    bool target_dir = frequency_hz > 0;
    uint32_t abs_freq = abs(frequency_hz);
    uint16_t target_freq = (abs_freq > MAX_FREQUENCY) ? MAX_FREQUENCY : (uint16_t)abs_freq;

    if (target_freq > 0 && target_freq < MIN_FREQ_HZ) target_freq = MIN_FREQ_HZ; 
    
    if (target_freq == joint->current_frequency && target_dir == joint->current_dir) return true;

    // Reclaim completed/interrupted descriptors back into READY queue (prevents descriptor leakage)
    rmt_tx_wait_all_done(joint->rmt_channel, 0);
    
    // Reset state machines without deleting memory
    if (joint->curve_encoder) {
        rmt_encoder_reset(joint->curve_encoder);
    }
    if (joint->uniform_encoder) {
        rmt_encoder_reset(joint->uniform_encoder);
    }

    if (target_freq == 0) {
        // Actually stop the motor: cancel any in-flight transmission (the uniform
        // encoder was submitted with loop_count = -1, i.e. it runs forever until
        // explicitly disabled) and drop the enabled flag so a later non-zero
        // command can re-enable the channel cleanly.
        if (joint->channel_enabled) {
            esp_err_t disable_err = rmt_disable(joint->rmt_channel);
            if (disable_err != ESP_OK) {
                ASYNC_SAFE_LOGE(TAG, "Failed to disable RMT channel for %s: %s", joint->name ? joint->name : "unknown", esp_err_to_name(disable_err));
            }
            joint->channel_enabled = false;
        }
        joint->current_frequency = 0;
        joint->current_dir = target_dir;
        joint->is_ramping = false;
        return true;  
    }

    // Direction handling: if direction reversed while moving, start acceleration from MIN_FREQ_HZ
    bool dir_changed = (target_dir != joint->current_dir && joint->current_frequency > 0);
    set_pin(joint->pcf_dir_pin, target_dir);
    joint->current_dir = target_dir;
    
    uint16_t start_freq = (dir_changed || joint->current_frequency == 0) ? MIN_FREQ_HZ : joint->current_frequency;

    // Enable hardware before pushing queues -- but only if it isn't already
    // enabled. rmt_enable() returns ESP_ERR_INVALID_STATE when called on a
    // channel that's already enabled, and since this function runs on every
    // velocity update (not just the first), calling it unconditionally failed
    // on every call after the first for every joint.
    if (!joint->channel_enabled) {
        esp_err_t enable_err = rmt_enable(joint->rmt_channel);
        if (enable_err != ESP_OK) {
            ASYNC_SAFE_LOGE(TAG, "Failed to enable RMT channel for %s: %s", joint->name ? joint->name : "unknown", esp_err_to_name(enable_err));
            return false;
        }
        joint->channel_enabled = true;
    }

    esp_err_t err;

    // Only inject an acceleration curve if the frequency is actually changing
    if (start_freq != target_freq && joint->curve_encoder) {
        stepper_motor_curve_update_config_t update_config = {
            .start_freq_hz = start_freq,
            .end_freq_hz = target_freq,
            .accel_hz_per_s = DEFAULT_ACCEL_HZ_PER_SEC,
            .jerk_ratio = DEFAULT_JERK_RATIO,
        };

        // Mathematically update the fixed block of memory in-place
        rmt_update_stepper_motor_curve_table(joint->curve_encoder, &update_config);

        // Get exact number of points generated by the true kinematics equations
        joint->curve_sample_payload = rmt_stepper_get_active_points(joint->curve_encoder);

        if (joint->curve_sample_payload > 0) {
            rmt_transmit_config_t tx_curve_config = { .loop_count = 0 };
            joint->is_ramping = true;
            joint->current_frequency = target_freq;

            // Submit ONLY the curve! Do NOT queue uniform behind it to prevent queue accumulation and races!
            err = rmt_transmit(joint->rmt_channel, joint->curve_encoder, &joint->curve_sample_payload, sizeof(joint->curve_sample_payload), &tx_curve_config);
            if (err != ESP_OK) {
                ASYNC_SAFE_LOGE(TAG, "Failed to transmit curve for %s: %s", joint->name ? joint->name : "unknown", esp_err_to_name(err));
                joint->is_ramping = false;
            } else {
                return true;
            }
        }
    }

    // Direct uniform continuous step signal (if start_freq == target_freq or curve skipped)
    rmt_transmit_config_t tx_uniform_config = { .loop_count = -1 };
    joint->uniform_speed_payload = target_freq;
    joint->current_frequency = target_freq;
    joint->is_ramping = false;
    err = rmt_transmit(joint->rmt_channel, joint->uniform_encoder, &joint->uniform_speed_payload, sizeof(joint->uniform_speed_payload), &tx_uniform_config);
    if (err != ESP_OK) {
        ASYNC_SAFE_LOGE(TAG, "Failed to transmit uniform for %s: %s", joint->name ? joint->name : "unknown", esp_err_to_name(err));
        return false;
    }

    return true;
}

void joint_on_ramp_finished(robot_joint_t* joint) {
    if (!joint || !joint->is_ramping || !joint->ramp_done || !joint->channel_enabled) {
        return;
    }
    joint->is_ramping = false;
    joint->ramp_done = false;

    // Recycle the completed curve transaction from COMPLETE queue
    rmt_tx_wait_all_done(joint->rmt_channel, 0);

    // Queue the uniform continuous step signal now that curve has completed
    rmt_transmit_config_t tx_uniform_config = { .loop_count = -1 };
    joint->uniform_speed_payload = joint->current_frequency;
    esp_err_t err = rmt_transmit(joint->rmt_channel, joint->uniform_encoder, 
                                 &joint->uniform_speed_payload, 
                                 sizeof(joint->uniform_speed_payload), 
                                 &tx_uniform_config);
    if (err != ESP_OK) {
        ASYNC_SAFE_LOGE(TAG, "Failed to start uniform transmission for %s: %s", 
                        joint->name ? joint->name : "unknown", esp_err_to_name(err));
    }
}

bool joint_set_enable(robot_joint_t* joint, bool enable){
    if(joint == NULL) return false;
    set_pin(joint->pcf_en_pin, !enable); //HIGH deactivates the driver
    joint->enabled = enable;
    return true;
}