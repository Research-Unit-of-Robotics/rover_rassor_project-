#pragma once

#include <stdint.h>
#include "driver/rmt_encoder.h"
#include "motion_profile.h"

#ifdef __cplusplus
extern "C" {
#endif

#define STEPPER_MOTOR_CURVE_MAX_SYMBOLS 1000
#define STEPPER_MOTOR_UNIFORM_MAX_SYMBOLS 64


/**
 * @brief Stepper motor encoder configuration
 */
typedef struct {
    uint32_t resolution; // Encoder resolution, in Hz
    volatile uint32_t *abort_epoch;
} stepper_motor_encoder_config_t;

/**
 * @brief Stepper motor curve encoder (update) configuration
 */
typedef struct {
    uint32_t start_freq_hz;
    uint32_t end_freq_hz;
    float accel_hz_per_s;
    float    jerk_ratio;
    uint32_t max_steps;
} stepper_motor_curve_update_config_t;

typedef struct {
    uint32_t freq_hz;            // informational / for logging only
    uint32_t step_count;         // number of step pulses to emit
    uint32_t half_period_ticks;  // precomputed resolution
    uint32_t epoch;
} stepper_motor_uniform_payload_t;

typedef struct { 
    uint32_t points; 
    uint32_t epoch; 
} stepper_motor_curve_payload_t;

/**
 * @brief Create stepper motor curve encoder
 *s
 * @param[in] config Encoder configuration
 * @param[out] ret_encoder Returned encoder handle
 * @return
 *      - ESP_ERR_INVALID_ARG for any invalid arguments
 *      - ESP_ERR_NO_MEM out of memory when creating step motor encoder
 *      - ESP_OK if creating encoder successfully
 */
esp_err_t rmt_new_stepper_motor_curve_encoder(const stepper_motor_encoder_config_t *config, rmt_encoder_handle_t *ret_encoder);

// updates the curve table
esp_err_t rmt_update_stepper_motor_curve_table(rmt_encoder_handle_t encoder, const stepper_motor_curve_update_config_t *update_config);

// gets the active points from the curve
uint32_t rmt_stepper_get_active_points(rmt_encoder_handle_t encoder);

// aborts the curve encoder
void rmt_stepper_curve_encoder_abort(rmt_encoder_handle_t encoder);

esp_err_t rmt_stepper_uniform_prepare_payload(rmt_encoder_handle_t encoder,
                                               uint32_t freq_hz,
                                               uint32_t step_count,
                                               stepper_motor_uniform_payload_t *out_payload);

void rmt_stepper_uniform_encoder_abort(rmt_encoder_handle_t encoder);

/**
 * @brief Create RMT encoder for encoding step motor uniform phase into RMT symbols
 *
 * @param[in] config Encoder configuration
 * @param[out] ret_encoder Returned encoder handle
 * @return
 *      - ESP_ERR_INVALID_ARG for any invalid arguments
 *      - ESP_ERR_NO_MEM out of memory when creating step motor encoder
 *      - ESP_OK if creating encoder successfully
 */
esp_err_t rmt_new_stepper_motor_uniform_encoder(const stepper_motor_encoder_config_t *config, rmt_encoder_handle_t *ret_encoder);


#ifdef __cplusplus
}
#endif
