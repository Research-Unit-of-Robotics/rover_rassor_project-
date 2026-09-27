#pragma once

#include <stdint.h>
#include "driver/rmt_encoder.h"

#ifdef __cplusplus
extern "C" {
#endif

#define STEPPER_MOTOR_CURVE_SAMPLE_POINTS 128

/**
 * @brief Stepper motor curve encoder (update) configuration
 */
typedef struct {
    uint32_t start_freq_hz;
    uint32_t end_freq_hz;
    float accel_hz_per_s;
    float    jerk_ratio;
} stepper_motor_curve_update_config_t;

/**
 * @brief Stepper motor encoder configuration
 */
typedef struct {
    uint32_t resolution; // Encoder resolution, in Hz
} stepper_motor_encoder_config_t;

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

esp_err_t rmt_update_stepper_motor_curve_table(rmt_encoder_handle_t encoder, const stepper_motor_curve_update_config_t *update_config);

uint32_t rmt_stepper_get_active_points(rmt_encoder_handle_t encoder);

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
