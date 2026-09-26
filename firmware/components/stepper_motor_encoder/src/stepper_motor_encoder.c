/*
 * SPDX-FileCopyrightText: 2021-2022 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include "esp_check.h"
#include "esp_attr.h" 
#include "stepper_motor_encoder.h"
#include <math.h>

static const char *TAG = "stepper_motor_encoder";

typedef struct {
    rmt_encoder_t base;
    rmt_encoder_handle_t copy_encoder;
    uint32_t resolution;
    uint32_t active_sample_points; 
    struct {
        uint32_t is_accel_curve: 1;
    } flags;
    rmt_symbol_word_t curve_table[STEPPER_MOTOR_CURVE_SAMPLE_POINTS];
} rmt_stepper_curve_encoder_t;

IRAM_ATTR
static size_t rmt_encode_stepper_motor_curve(rmt_encoder_t *encoder, rmt_channel_handle_t channel,
                                             const void *primary_data, size_t data_size, rmt_encode_state_t *ret_state)
{
    rmt_stepper_curve_encoder_t *motor_encoder = __containerof(encoder, rmt_stepper_curve_encoder_t, base);
    rmt_encoder_handle_t copy_encoder = motor_encoder->copy_encoder;
    rmt_encode_state_t session_state = RMT_ENCODING_RESET;
    
    // primary_data will be active_sample_points passed from rmt_transmit
    uint32_t points_num = *(uint32_t *)primary_data; 
    
    // Safety clamp to prevent buffer overflow
    if (points_num > STEPPER_MOTOR_CURVE_SAMPLE_POINTS) {
        points_num = STEPPER_MOTOR_CURVE_SAMPLE_POINTS;
    }

    // Because we generate the curve sequentially starting at 0, no offset math is needed!
    size_t encoded_symbols = copy_encoder->encode(copy_encoder, channel, 
                                                  &motor_encoder->curve_table[0],
                                                  points_num * sizeof(rmt_symbol_word_t), 
                                                  &session_state);
    
    *ret_state = session_state;
    return encoded_symbols;
}

static esp_err_t rmt_del_stepper_motor_curve_encoder(rmt_encoder_t *encoder)
{
    rmt_stepper_curve_encoder_t *motor_encoder = __containerof(encoder, rmt_stepper_curve_encoder_t, base);
    if (motor_encoder->copy_encoder) {
        rmt_del_encoder(motor_encoder->copy_encoder);
    }
    free(motor_encoder);
    return ESP_OK;
}

IRAM_ATTR
static esp_err_t rmt_reset_stepper_motor_curve_encoder(rmt_encoder_t *encoder)
{
    rmt_stepper_curve_encoder_t *motor_encoder = __containerof(encoder, rmt_stepper_curve_encoder_t, base);
    rmt_encoder_reset(motor_encoder->copy_encoder);
    return ESP_OK;
}

esp_err_t rmt_new_stepper_motor_curve_encoder(const stepper_motor_encoder_config_t *config, rmt_encoder_handle_t *ret_encoder)
{
    esp_err_t ret = ESP_OK;
    rmt_stepper_curve_encoder_t *step_encoder = NULL;

    ESP_GOTO_ON_FALSE(config && ret_encoder, ESP_ERR_INVALID_ARG, err, TAG, "invalid arguments");
    ESP_GOTO_ON_FALSE(config->resolution, ESP_ERR_INVALID_ARG, err, TAG, "resolution can't be zero");

    // Allocates memory for the struct AND the embedded fixed-size curve_table array
    step_encoder = rmt_alloc_encoder_mem(sizeof(rmt_stepper_curve_encoder_t));
    ESP_GOTO_ON_FALSE(step_encoder, ESP_ERR_NO_MEM, err, TAG, "no mem for stepper curve encoder");

    rmt_copy_encoder_config_t copy_encoder_config = {};
    ESP_GOTO_ON_ERROR(rmt_new_copy_encoder(&copy_encoder_config, &step_encoder->copy_encoder), err, TAG, "create copy encoder failed");

    step_encoder->resolution = config->resolution;
    step_encoder->active_sample_points = 0;
    
    step_encoder->base.del = rmt_del_stepper_motor_curve_encoder;
    step_encoder->base.encode = rmt_encode_stepper_motor_curve;
    step_encoder->base.reset = rmt_reset_stepper_motor_curve_encoder;
    
    *ret_encoder = &(step_encoder->base);
    return ESP_OK;

err:
    if (step_encoder) {
        if (step_encoder->copy_encoder) {
            rmt_del_encoder(step_encoder->copy_encoder);
        }
        free(step_encoder);
    }
    return ret;
}

esp_err_t rmt_update_stepper_motor_curve_table(rmt_encoder_handle_t encoder, const stepper_motor_curve_update_config_t *update_config)
{
    ESP_RETURN_ON_FALSE(encoder && update_config, ESP_ERR_INVALID_ARG, TAG, "invalid arguments");
    ESP_RETURN_ON_FALSE(update_config->start_freq_hz != update_config->end_freq_hz, ESP_ERR_INVALID_ARG, TAG, "start freq can't equal end freq");
    ESP_RETURN_ON_FALSE(update_config->accel_hz_per_s > 0.0f, ESP_ERR_INVALID_ARG, TAG, "acceleration must be positive");

    rmt_stepper_curve_encoder_t *motor_encoder = __containerof(encoder, rmt_stepper_curve_encoder_t, base);

    bool is_accel = update_config->start_freq_hz < update_config->end_freq_hz;
    motor_encoder->flags.is_accel_curve = is_accel;

    // Kinematics: V_f^2 = V_0^2 + 2ax -> solve for required steps (x)
    float f0_sq = (float)update_config->start_freq_hz * update_config->start_freq_hz;
    float f1_sq = (float)update_config->end_freq_hz * update_config->end_freq_hz;
    float two_a = 2.0f * update_config->accel_hz_per_s;

    uint32_t required_steps = (uint32_t)(fabs(f1_sq - f0_sq) / two_a);

    if (required_steps < 2) required_steps = 2;

    // Constrain steps to our max allocated buffer
    if (required_steps > STEPPER_MOTOR_CURVE_SAMPLE_POINTS) {
        required_steps = STEPPER_MOTOR_CURVE_SAMPLE_POINTS;
        // The distance is capped, so acceleration MUST increase to hit target freq in space allowed
        two_a = fabs(f1_sq - f0_sq) / (required_steps - 1);
    }

    // Save actual points to be passed as primary_data during transmission
    motor_encoder->active_sample_points = required_steps;

    for (uint32_t i = 0; i < required_steps; i++) {
        // Increment for acceleration, decrement for deceleration
        float current_sq = is_accel ? (f0_sq + (two_a * i)) : (f0_sq - (two_a * i));
        
        if (current_sq < 0) current_sq = 0.0f; // Protect against float rounding errors
        
        float current_freq = sqrtf(current_sq);
        if (current_freq < 1.0f) current_freq = 1.0f; // Protect against div zero

        uint32_t symbol_duration = (uint32_t)(motor_encoder->resolution / current_freq / 2.0f);

        // Always write sequentially starting from 0
        motor_encoder->curve_table[i].level0 = 0;
        motor_encoder->curve_table[i].duration0 = symbol_duration;
        motor_encoder->curve_table[i].level1 = 1;
        motor_encoder->curve_table[i].duration1 = symbol_duration;
    }

    return ESP_OK;
}

// Simple helper function to retrieve active steps for the transmit payload
uint32_t rmt_stepper_get_active_points(rmt_encoder_handle_t encoder) {
    if (!encoder) return 0;
    rmt_stepper_curve_encoder_t *motor_encoder = __containerof(encoder, rmt_stepper_curve_encoder_t, base);
    return motor_encoder->active_sample_points;
}

// UNIFORM ENCODER

typedef struct {
    rmt_encoder_t base;
    rmt_encoder_handle_t copy_encoder;
    uint32_t resolution;
} rmt_stepper_uniform_encoder_t;

static size_t rmt_encode_stepper_motor_uniform(rmt_encoder_t *encoder, rmt_channel_handle_t channel, const void *primary_data, size_t data_size, rmt_encode_state_t *ret_state)
{
    rmt_stepper_uniform_encoder_t *motor_encoder = __containerof(encoder, rmt_stepper_uniform_encoder_t, base);
    rmt_encoder_handle_t copy_encoder = motor_encoder->copy_encoder;
    rmt_encode_state_t session_state = RMT_ENCODING_RESET;
    uint32_t target_freq_hz = *(uint32_t *)primary_data;
    uint32_t symbol_duration = motor_encoder->resolution / target_freq_hz / 2;
    rmt_symbol_word_t freq_sample = {
        .level0 = 0,
        .duration0 = symbol_duration,
        .level1 = 1,
        .duration1 = symbol_duration,
    };
    size_t encoded_symbols = copy_encoder->encode(copy_encoder, channel, &freq_sample, sizeof(freq_sample), &session_state);
    *ret_state = session_state;
    return encoded_symbols;
}

static esp_err_t rmt_del_stepper_motor_uniform_encoder(rmt_encoder_t *encoder)
{
    rmt_stepper_uniform_encoder_t *motor_encoder = __containerof(encoder, rmt_stepper_uniform_encoder_t, base);
    rmt_del_encoder(motor_encoder->copy_encoder);
    free(motor_encoder);
    return ESP_OK;
}

static esp_err_t rmt_reset_stepper_motor_uniform(rmt_encoder_t *encoder)
{
    rmt_stepper_uniform_encoder_t *motor_encoder = __containerof(encoder, rmt_stepper_uniform_encoder_t, base);
    rmt_encoder_reset(motor_encoder->copy_encoder);
    return ESP_OK;
}

esp_err_t rmt_new_stepper_motor_uniform_encoder(const stepper_motor_encoder_config_t *config, rmt_encoder_handle_t *ret_encoder)
{
    esp_err_t ret = ESP_OK;
    rmt_stepper_uniform_encoder_t *step_encoder = NULL;
    ESP_GOTO_ON_FALSE(config && ret_encoder, ESP_ERR_INVALID_ARG, err, TAG, "invalid arguments");
    step_encoder = rmt_alloc_encoder_mem(sizeof(rmt_stepper_uniform_encoder_t));
    ESP_GOTO_ON_FALSE(step_encoder, ESP_ERR_NO_MEM, err, TAG, "no mem for stepper uniform encoder");
    rmt_copy_encoder_config_t copy_encoder_config = {};
    ESP_GOTO_ON_ERROR(rmt_new_copy_encoder(&copy_encoder_config, &step_encoder->copy_encoder), err, TAG, "create copy encoder failed");

    step_encoder->resolution = config->resolution;
    step_encoder->base.del = rmt_del_stepper_motor_uniform_encoder;
    step_encoder->base.encode = rmt_encode_stepper_motor_uniform;
    step_encoder->base.reset = rmt_reset_stepper_motor_uniform;
    *ret_encoder = &(step_encoder->base);
    return ESP_OK;
err:
    if (step_encoder) {
        if (step_encoder->copy_encoder) {
            rmt_del_encoder(step_encoder->copy_encoder);
        }
        free(step_encoder);
    }
    return ret;
}