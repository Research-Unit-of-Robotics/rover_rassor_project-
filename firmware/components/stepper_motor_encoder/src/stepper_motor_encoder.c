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
    uint32_t symbols_sent;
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
    rmt_encode_state_t state_out = (rmt_encode_state_t)0;
 
    uint32_t points_num = *(uint32_t *)primary_data;
 
    if (points_num > STEPPER_MOTOR_CURVE_SAMPLE_POINTS) {
        points_num = STEPPER_MOTOR_CURVE_SAMPLE_POINTS;
    }
 
    uint32_t already_sent = motor_encoder->symbols_sent;
    if (already_sent > points_num) {
        already_sent = 0;
    }
    uint32_t remaining = points_num - already_sent;
 
    size_t encoded_bytes = copy_encoder->encode(copy_encoder, channel,
                                                &motor_encoder->curve_table[already_sent],
                                                remaining * sizeof(rmt_symbol_word_t),
                                                &session_state);
 
    motor_encoder->symbols_sent = already_sent + (uint32_t)(encoded_bytes / sizeof(rmt_symbol_word_t));
 
    if (session_state & RMT_ENCODING_COMPLETE) {
        state_out |= RMT_ENCODING_COMPLETE;
        motor_encoder->symbols_sent = 0;
    }
    if (session_state & RMT_ENCODING_MEM_FULL) {
        state_out |= RMT_ENCODING_MEM_FULL;
    }
 
    *ret_state = state_out;
    return encoded_bytes;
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
    motor_encoder->symbols_sent = 0;
    return ESP_OK;
}
 
esp_err_t rmt_new_stepper_motor_curve_encoder(const stepper_motor_encoder_config_t *config, rmt_encoder_handle_t *ret_encoder)
{
    esp_err_t ret = ESP_OK;
    rmt_stepper_curve_encoder_t *step_encoder = NULL;
 
    ESP_GOTO_ON_FALSE(config && ret_encoder, ESP_ERR_INVALID_ARG, err, TAG, "invalid arguments");
    ESP_GOTO_ON_FALSE(config->resolution, ESP_ERR_INVALID_ARG, err, TAG, "resolution can't be zero");
 
    step_encoder = rmt_alloc_encoder_mem(sizeof(rmt_stepper_curve_encoder_t));
    ESP_GOTO_ON_FALSE(step_encoder, ESP_ERR_NO_MEM, err, TAG, "no mem for stepper curve encoder");
 
    rmt_copy_encoder_config_t copy_encoder_config = {};
    ESP_GOTO_ON_ERROR(rmt_new_copy_encoder(&copy_encoder_config, &step_encoder->copy_encoder), err, TAG, "create copy encoder failed");
 
    step_encoder->resolution = config->resolution;
    step_encoder->active_sample_points = 0;
    step_encoder->symbols_sent = 0;
 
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
    ESP_RETURN_ON_FALSE(update_config->jerk_ratio >= 0.0f && update_config->jerk_ratio <= 1.0f, ESP_ERR_INVALID_ARG, TAG, "jerk_ratio (P) must be within [0, 1]");
 
    rmt_stepper_curve_encoder_t *motor_encoder = __containerof(encoder, rmt_stepper_curve_encoder_t, base);
 
    bool is_accel = update_config->start_freq_hz < update_config->end_freq_hz;
    float dir = is_accel ? 1.0f : -1.0f;
    motor_encoder->flags.is_accel_curve = is_accel;
 
    float v0 = (float)update_config->start_freq_hz;
    float v_target = (float)update_config->end_freq_hz;
    float a_max = update_config->accel_hz_per_s;
    float P = update_config->jerk_ratio;
 
    // a_avg = a_max * (1 - P/2): P=0 -> instant a_max, P=1 -> triangular profile
    // averaging to a_max/2. See point 3/4 of the derivation.
    float a_avg = a_max * (1.0f - P / 2.0f);
 
    float v0_sq = v0 * v0;
    float v_target_sq = v_target * v_target;
 
    // Required displacement (steps) to go from v0 to v_target at a_avg:
    // Δx = |v_f^2 - v_0^2| / (2 * a_avg)
    uint32_t required_steps = (uint32_t)(fabsf(v_target_sq - v0_sq) / (2.0f * a_avg));
    if (required_steps < 2) {
        required_steps = 2;
    }
 
    float v_f = v_target;
 
    if (required_steps > STEPPER_MOTOR_CURVE_SAMPLE_POINTS) {
        required_steps = STEPPER_MOTOR_CURVE_SAMPLE_POINTS;
 
        float v_f_sq = v0_sq + dir * 2.0f * a_avg * (float)required_steps;
        if (v_f_sq < 0.0f) {
            v_f_sq = 0.0f;
        }
        v_f = sqrtf(v_f_sq);
        if (v_f < 1.0f) {
            v_f = 1.0f; // guard against div-by-zero later
        }
    }
 
    motor_encoder->active_sample_points = required_steps;
    motor_encoder->symbols_sent = 0; // any progress from a prior transmission is now stale
 
    float T = fabsf(v_f - v0) / a_avg;
    if (T < 1e-6f) {
        T = 1e-6f;
    }
    float t1 = P * T / 2.0f;
 
    float v_prev = v0;
    float t_elapsed = 0.0f;
 
    for (uint32_t i = 0; i < required_steps; i++) {
        float dt_est;
        if (i == 0) {
            // v0 == 0 makes 1/v0 undefined; use Austin's standard first-interval
            // correction for a jerk-limited ramp starting from rest.
            dt_est = (v0 > 0.0f) ? (1.0f / v0) : (0.676f * sqrtf(2.0f / a_max));
        } else {
            dt_est = 1.0f / v_prev;
        }
        t_elapsed += dt_est;
 
        float t_clamped = t_elapsed;
        if (t_clamped > T) {
            t_clamped = T;
        }
 
        // Instantaneous acceleration at this point in (normalized) time:
        // a_n = min(2n/P, 1, 2(1-n)/P) * a_max, where n = t/T.
        float a_n;
        if (t1 <= 0.0f) {
            a_n = a_max; // P == 0: acceleration is instantly at maximum
        } else {
            float n = t_clamped / T;
            float ramp_up = 2.0f * n / P;
            float ramp_down = 2.0f * (1.0f - n) / P;
            float m = fminf(ramp_up, 1.0f);
            m = fminf(m, ramp_down);
            a_n = m * a_max;
        }
 
        float v_curr = v_prev + dir * a_n * dt_est;
 
        // Don't overshoot the achieved target on the final step(s).
        if (is_accel) {
            if (v_curr > v_f) {
                v_curr = v_f;
            }
        } else {
            if (v_curr < v_f) {
                v_curr = v_f;
            }
        }
        if (v_curr < 1.0f) {
            v_curr = 1.0f; // protect against div-by-zero when computing symbol_duration
        }
 
        uint32_t symbol_duration = (uint32_t)(motor_encoder->resolution / v_curr / 2.0f);
 
        motor_encoder->curve_table[i].level0 = 0;
        motor_encoder->curve_table[i].duration0 = symbol_duration;
        motor_encoder->curve_table[i].level1 = 1;
        motor_encoder->curve_table[i].duration1 = symbol_duration;
 
        v_prev = v_curr;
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