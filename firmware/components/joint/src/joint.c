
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
#define DEFAULT_SAMPLE_POINTS 500
#define MAX_SAMPLE_POINTS 2000
#define ACCEL_FACTOR 1.0f 
#define MAX_FREQUENCY 1300 // NEEDS TUNING
#define MIN_FREQ_HZ 100

bool joint_init(robot_joint_t* joint){
    if (joint == NULL) {
        return false;
    }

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

    stepper_motor_uniform_encoder_config_t uniform_config = {
        .resolution = STEP_MOTOR_RESOLUTION_HZ,
    };
    err = rmt_new_stepper_motor_uniform_encoder(&uniform_config, &joint->uniform_encoder);

    if (err != ESP_OK) {
        ASYNC_SAFE_LOGE(TAG, "Failed to create uniform encoder for %s: %s", joint->name ? joint->name : "unknown", esp_err_to_name(err));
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

    if (joint->channel_enabled) {
        rmt_disable(joint->rmt_channel); 
        joint->channel_enabled = false;
    }
    
    if (joint->curve_encoder) {
        rmt_del_encoder(joint->curve_encoder);
        joint->curve_encoder = NULL;
    }
    rmt_encoder_reset(joint->uniform_encoder);

    if (target_freq == 0) {
        joint->current_frequency = 0;
        joint->current_dir = target_dir;
        return true;  
    }

    set_pin(joint->pcf_dir_pin, target_dir);
    
    uint16_t start_freq = (joint->current_frequency == 0) ? MIN_FREQ_HZ : joint->current_frequency;
    uint32_t delta_freq = abs((int)target_freq - (int)start_freq);

    uint32_t sample_points = 0;
    if (delta_freq > 1) {
        uint32_t desired_points = (uint32_t)(delta_freq * ACCEL_FACTOR);
        sample_points = (desired_points >= DEFAULT_SAMPLE_POINTS) ? DEFAULT_SAMPLE_POINTS : desired_points;
        if (sample_points > MAX_SAMPLE_POINTS) {
            sample_points = MAX_SAMPLE_POINTS;
        }
        if (sample_points >= delta_freq) {
            sample_points = delta_freq;
        }
        if (sample_points < 2) {
            sample_points = 0;
        }
    }

    esp_err_t err;

    err = rmt_enable(joint->rmt_channel);
    if(err != ESP_OK){
        ASYNC_SAFE_LOGE(TAG, "Failed to enable RMT channel for %s: %s", joint->name ? joint->name : "unknown", esp_err_to_name(err));
        return false;
    }
    joint->channel_enabled = true;

    if (sample_points > 0) {
        stepper_motor_curve_encoder_config_t curve_config = {
            .resolution = STEP_MOTOR_RESOLUTION_HZ,
            .sample_points = sample_points,
            .start_freq_hz = start_freq,
            .end_freq_hz = target_freq,
        };
        esp_err_t err = rmt_new_stepper_motor_curve_encoder(&curve_config, &joint->curve_encoder);
        if (err == ESP_OK) {
            rmt_transmit_config_t tx_curve_config = { .loop_count = 0 };
            joint->curve_sample_payload = sample_points;
            rmt_transmit(joint->rmt_channel, joint->curve_encoder, &joint->curve_sample_payload, sizeof(joint->curve_sample_payload), &tx_curve_config);
        }
    }

    rmt_transmit_config_t tx_uniform_config = { .loop_count = -1 };
    joint->uniform_speed_payload = target_freq;
    rmt_transmit(joint->rmt_channel, joint->uniform_encoder, &joint->uniform_speed_payload, sizeof(joint->uniform_speed_payload), &tx_uniform_config);

    joint->current_frequency = target_freq;
    joint->current_dir = target_dir;

    return true;
}

bool joint_set_enable(robot_joint_t* joint, bool enable){
    if(joint == NULL) return false;
    set_pin(joint->pcf_en_pin, !enable); //HIGH deactivates the driver
    joint->enabled = enable;
    return true;
}