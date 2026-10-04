#include "esp_check.h"
#include "esp_attr.h"
#include "stepper_motor_encoder.h"
#include <math.h>
 
static const char *TAG = "stepper_motor_encoder";

// CURVE ENCODER
typedef struct {
    rmt_encoder_t base;
    rmt_encoder_handle_t copy_encoder;
    uint32_t resolution;
    uint32_t active_sample_points;
    uint32_t symbols_sent;
    struct {
        uint32_t is_accel_curve: 1;
    } flags;
    volatile bool abort_flag;
    rmt_symbol_word_t curve_table[STEPPER_MOTOR_CURVE_MAX_SYMBOLS];
} rmt_stepper_curve_encoder_t;
 
IRAM_ATTR
static size_t rmt_encode_stepper_motor_curve(rmt_encoder_t *encoder, rmt_channel_handle_t channel,
                                             const void *primary_data, size_t data_size, rmt_encode_state_t *ret_state)
{
    rmt_stepper_curve_encoder_t *motor_encoder = __containerof(encoder, rmt_stepper_curve_encoder_t, base);
    if (motor_encoder->abort_flag) {
        *ret_state = RMT_ENCODING_COMPLETE;
        motor_encoder->abort_flag = false; 
        motor_encoder->symbols_sent = 0;
        return 0;
    }
    rmt_encoder_handle_t copy_encoder = motor_encoder->copy_encoder;

    if (!primary_data) {
        *ret_state = RMT_ENCODING_COMPLETE;
        return 0;
    }

    uint32_t points_num = *(const uint32_t *)primary_data;

    if (points_num > STEPPER_MOTOR_CURVE_MAX_SYMBOLS) {
        points_num = STEPPER_MOTOR_CURVE_MAX_SYMBOLS;
    }

    if (points_num == 0) {
        *ret_state = RMT_ENCODING_COMPLETE;
        return 0;
    }

    return copy_encoder->encode(copy_encoder, channel,
                                motor_encoder->curve_table,
                                points_num * sizeof(rmt_symbol_word_t),
                                ret_state);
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

void rmt_stepper_curve_encoder_abort(rmt_encoder_handle_t encoder) {
    if (!encoder) return;
    rmt_stepper_curve_encoder_t *motor_encoder = __containerof(encoder, rmt_stepper_curve_encoder_t, base);
    motor_encoder->abort_flag = true;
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
    step_encoder->abort_flag = false;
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
    ESP_RETURN_ON_FALSE(update_config->max_steps > 0, ESP_ERR_INVALID_ARG, TAG, "max steps must be positive");

    rmt_stepper_curve_encoder_t *motor_encoder = __containerof(encoder, rmt_stepper_curve_encoder_t, base);

    bool is_accel = update_config->start_freq_hz < update_config->end_freq_hz;
    float dir = is_accel ? 1.0f : -1.0f;
    motor_encoder->flags.is_accel_curve = is_accel;

    float v0 = (float)update_config->start_freq_hz;
    float v_target = (float)update_config->end_freq_hz;
    float a_max = update_config->accel_hz_per_s;
    float P = update_config->jerk_ratio;
    float a_avg = a_max * (1.0f - P / 2.0f);

    uint32_t required_steps = update_config->max_steps;
    float v_f = v_target;

    if (required_steps > STEPPER_MOTOR_CURVE_MAX_SYMBOLS) {
        required_steps = STEPPER_MOTOR_CURVE_MAX_SYMBOLS;

        float v0_sq = v0 * v0;
        float v_f_sq = v0_sq + dir * 2.0f * a_avg * (float)required_steps;
        if (v_f_sq < 0.0f) {
            v_f_sq = 0.0f;
        }
        v_f = sqrtf(v_f_sq);
        if (v_f < 1.0f) {
            v_f = 1.0f;
        }
    }

    motor_encoder->active_sample_points = required_steps;
    motor_encoder->symbols_sent = 0;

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
            dt_est = (v0 > 0.0f) ? (1.0f / v0) : (0.676f * sqrtf(2.0f / a_max));
        } else {
            dt_est = 1.0f / v_prev;
        }
        t_elapsed += dt_est;

        float t_clamped = t_elapsed;
        if (t_clamped > T) {
            t_clamped = T;
        }

        float a_n;
        if (t1 <= 0.0f) {
            a_n = a_max;
        } else {
            float n = t_clamped / T;
            float ramp_up = 2.0f * n / P;
            float ramp_down = 2.0f * (1.0f - n) / P;
            float m = fminf(ramp_up, 1.0f);
            m = fminf(m, ramp_down);
            a_n = m * a_max;
        }

        float v_curr = v_prev + dir * a_n * dt_est;

        if (is_accel) {
            if (v_curr > v_f) v_curr = v_f;
        } else {
            if (v_curr < v_f) v_curr = v_f;
        }
        if (v_curr < 1.0f) v_curr = 1.0f;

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
    rmt_encoder_handle_t simple_encoder;
    uint32_t resolution;
    volatile bool abort_flag;
} rmt_stepper_uniform_encoder_t;

esp_err_t rmt_stepper_uniform_prepare_payload(rmt_encoder_handle_t encoder,
                                               uint32_t freq_hz,
                                               uint32_t step_count,
                                               stepper_motor_uniform_payload_t *out_payload)
{
    ESP_RETURN_ON_FALSE(encoder && out_payload, ESP_ERR_INVALID_ARG, TAG, "invalid arguments");
    rmt_stepper_uniform_encoder_t *motor_encoder = __containerof(encoder, rmt_stepper_uniform_encoder_t, base);

    if (freq_hz == 0) {
        freq_hz = 1; 
    }
    
    uint32_t half = motor_encoder->resolution / (freq_hz * 2);
    if (half == 0) {
        half = 1;
    }

    out_payload->freq_hz = freq_hz;
    out_payload->step_count = step_count;
    out_payload->half_period_ticks = half;
    return ESP_OK;
}

IRAM_ATTR
static size_t rmt_stepper_uniform_encode_cb(const void *data, size_t data_size,
                                            size_t symbols_written,
                                            size_t symbols_free,
                                            rmt_symbol_word_t *symbols,
                                            bool *done, void *arg)
{
    const stepper_motor_uniform_payload_t *payload = (const stepper_motor_uniform_payload_t *)data;

    if (!payload || payload->step_count == 0 || payload->half_period_ticks == 0) {
        *done = true;
        return 0;
    }

    uint32_t total_steps = payload->step_count;
    if (symbols_written >= total_steps) {
        *done = true;
        return 0;
    }

    uint32_t remaining = total_steps - (uint32_t)symbols_written;
    size_t to_encode = (remaining < symbols_free) ? remaining : symbols_free;

    uint32_t half = payload->half_period_ticks;
    rmt_symbol_word_t freq_sample = {
        .level0 = 0,
        .duration0 = half,
        .level1 = 1,
        .duration1 = half,
    };

    for (size_t i = 0; i < to_encode; i++) {
        symbols[i] = freq_sample;
    }

    if (symbols_written + to_encode >= total_steps) {
        *done = true;
    }

    return to_encode;
}

IRAM_ATTR
static size_t rmt_encode_stepper_motor_uniform(rmt_encoder_t *encoder, rmt_channel_handle_t channel,
                                              const void *primary_data, size_t data_size, rmt_encode_state_t *ret_state)
{
    rmt_stepper_uniform_encoder_t *motor_encoder = __containerof(encoder, rmt_stepper_uniform_encoder_t, base);
    if (motor_encoder->abort_flag) {
        *ret_state = RMT_ENCODING_COMPLETE;
        motor_encoder->abort_flag = false;
        rmt_encoder_reset(motor_encoder->simple_encoder);
        return 0;
    }
    return motor_encoder->simple_encoder->encode(motor_encoder->simple_encoder, channel, primary_data, data_size, ret_state);
}

static esp_err_t rmt_del_stepper_motor_uniform_encoder(rmt_encoder_t *encoder)
{
    rmt_stepper_uniform_encoder_t *motor_encoder = __containerof(encoder, rmt_stepper_uniform_encoder_t, base);
    if (motor_encoder->simple_encoder) {
        rmt_del_encoder(motor_encoder->simple_encoder);
    }
    free(motor_encoder);
    return ESP_OK;
}

IRAM_ATTR
static esp_err_t rmt_reset_stepper_motor_uniform(rmt_encoder_t *encoder)
{
    rmt_stepper_uniform_encoder_t *motor_encoder = __containerof(encoder, rmt_stepper_uniform_encoder_t, base);
    return rmt_encoder_reset(motor_encoder->simple_encoder);
}

esp_err_t rmt_new_stepper_motor_uniform_encoder(const stepper_motor_encoder_config_t *config, rmt_encoder_handle_t *ret_encoder)
{
    esp_err_t ret = ESP_OK;
    rmt_stepper_uniform_encoder_t *step_encoder = NULL;
    ESP_GOTO_ON_FALSE(config && ret_encoder, ESP_ERR_INVALID_ARG, err, TAG, "invalid arguments");
    ESP_GOTO_ON_FALSE(config->resolution, ESP_ERR_INVALID_ARG, err, TAG, "resolution can't be zero");

    step_encoder = rmt_alloc_encoder_mem(sizeof(rmt_stepper_uniform_encoder_t));
    ESP_GOTO_ON_FALSE(step_encoder, ESP_ERR_NO_MEM, err, TAG, "no mem for stepper uniform encoder");

    step_encoder->resolution = config->resolution;

    rmt_simple_encoder_config_t simple_encoder_config = {
        .callback = rmt_stepper_uniform_encode_cb,
        .arg = step_encoder,
        .min_chunk_size = STEPPER_MOTOR_UNIFORM_MAX_SYMBOLS,
    };
    ESP_GOTO_ON_ERROR(rmt_new_simple_encoder(&simple_encoder_config, &step_encoder->simple_encoder), err, TAG, "create simple encoder failed");

    step_encoder->base.del = rmt_del_stepper_motor_uniform_encoder;
    step_encoder->base.encode = rmt_encode_stepper_motor_uniform;
    step_encoder->base.reset = rmt_reset_stepper_motor_uniform;
    step_encoder->abort_flag = false;

    *ret_encoder = &(step_encoder->base);
    return ESP_OK;

err:
    if (step_encoder) {
        if (step_encoder->simple_encoder) {
            rmt_del_encoder(step_encoder->simple_encoder);
        }
        free(step_encoder);
    }
    return ret;
}

void rmt_stepper_uniform_encoder_abort(rmt_encoder_handle_t encoder) {
    if (!encoder) return;
    rmt_stepper_uniform_encoder_t *motor_encoder = __containerof(encoder, rmt_stepper_uniform_encoder_t, base);
    motor_encoder->abort_flag = true;
}