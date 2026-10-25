//motion_profile.c
#include "motion_profile.h"
#include <math.h>
#include <stddef.h>

#include "uros_logger.h"
#define TAG "m_profile"

bool motion_profile_calculate(
    const motion_profile_config_t* config,
    float current_freq,
    uint32_t target_steps,
    float target_freq,
    motion_plan_t* out_plan
) {
     ASYNC_SAFE_LOGD(TAG, "--- Profile Calc Start | CurFreq: %.1f | TgtFreq: %.1f | TgtSteps: %lu ---", 
                    (double)current_freq, (double)target_freq, (unsigned long)target_steps);
                    
    if (config == NULL || out_plan == NULL) {
        ASYNC_SAFE_LOGD(TAG, "Profile Calc Failed: config or out_plan is NULL");
        return false;
    }
    if (config->max_acceleration_hz_s <= 0.0f) {
        ASYNC_SAFE_LOGD(TAG, "Profile Calc Failed: max_acceleration <= 0");
        return false;
    }

    bool target_dir = target_freq > 0;              //target direction
    bool current_dir = current_freq > 0;            //current direction
    float a = config->max_acceleration_hz_s;        //accel (hz/s^2)
    float v0 = fabsf(current_freq);                 //initial velocity (hz/s)
    float vt = fabsf(target_freq);                  //peak velocity (hz/s)
    float ve = config->min_frequency_hz;            //end velocity (hz/s)
    float P = config->jerk_ratio;                   //jerk ratio
    uint16_t max_curve_symbols = config->max_curve_symbols;
    float a_avg = a * (1.0f - P / 2.0f); //  a_avg = a_max * (1 - P/2)
    float v0_raw = v0;

    if (v0 < ve) {
        v0 = ve;
    }
    if (vt > config->max_frequency_hz) {
        vt = config->max_frequency_hz;
    }
    if (vt < ve) {
        vt = ve;
    }

    ASYNC_SAFE_LOGD(TAG, "Kinematics | a_avg: %.2f | v0: %.1f | vt: %.1f | ve: %.1f | dir(cur/tgt): %d/%d", 
                    (double)a_avg, (double)v0, (double)vt, (double)ve, current_dir, target_dir);

    const float v0_sq = v0 * v0;
    const float vt_sq = vt * vt;
    const float ve_sq = ve * ve;
    const float two_a_avg = 2.0f * a_avg;

     if (target_steps == 0) {
        if (v0 <= ve) {
            out_plan->accel_steps = 0;
            out_plan->cruise_steps = 0;
            out_plan->decel_steps = 0;
            out_plan->peak_freq = v0;
        } else {
            float stop_steps_f = (v0_sq - ve_sq) / (two_a_avg);
            uint32_t stop_steps = (uint32_t)stop_steps_f + 1;
            if (stop_steps > max_curve_symbols) {
                stop_steps = max_curve_symbols;
            }
            out_plan->accel_steps = 0;
            out_plan->cruise_steps = 0;
            out_plan->decel_steps = stop_steps;
            out_plan->peak_freq = v0;
        }
        
        out_plan->direction = current_dir;
        out_plan->start_freq = v0;
        out_plan->end_freq = ve;
        out_plan->requires_reversal = false;
        
        ASYNC_SAFE_LOGD(TAG, "Plan: target_steps=0 (Stop) | decel_steps: %lu", (unsigned long)out_plan->decel_steps);
        return true;
    }

    out_plan->direction = target_dir;
    out_plan->start_freq = v0;
    out_plan->end_freq = ve;
    
    // checks if direction is reversed
    if (current_dir != target_dir && v0_raw > ve) {
        float stop_steps_f = (v0_raw * v0_raw - ve * ve) / (2.0f * a_avg);
        uint32_t stop_steps = (uint32_t)fminf(stop_steps_f, (float)target_steps);
        if (stop_steps < 1) stop_steps = 1;

        out_plan->direction        = current_dir;   
        out_plan->start_freq       = v0_raw;
        out_plan->peak_freq        = v0_raw;
        out_plan->end_freq         = ve;
        out_plan->accel_steps      = 0;
        out_plan->cruise_steps     = 0;
        out_plan->decel_steps      = stop_steps;
        out_plan->requires_reversal = true;   // NEW field on motion_plan_t
        
        ASYNC_SAFE_LOGD(TAG, "Plan: Reversal Required | stop_steps: %lu", (unsigned long)stop_steps);
        return true;
    }

    // Calculate the absolute minimum steps required just to stop from current_freq
    float min_stop_steps_f = 0.0f;
    if (v0 > ve) {
        // Δx = |v_f^2 - v_0^2| / (2 * a_avg)
        min_stop_steps_f = (v0_sq - ve_sq) / (two_a_avg);
        min_stop_steps_f = min_stop_steps_f > max_curve_symbols ?  max_curve_symbols : min_stop_steps_f;
    }
    
    ASYNC_SAFE_LOGD(TAG, "min_stop_steps: %.1f", (double)min_stop_steps_f);

    // Not enough distance to stop, discard the requested target_freq.
    // Clamp the entire movement to a deceleration curve.
    if (min_stop_steps_f >= (float)target_steps) {
        out_plan->accel_steps = 0;
        out_plan->peak_freq = v0;
        out_plan->cruise_steps = 0;
        out_plan->decel_steps = target_steps;
        
        ASYNC_SAFE_LOGD(TAG, "Plan: Insufficient distance to stop | Forcing decel only. decel_steps: %lu", 
                        (unsigned long)target_steps);
        return true;
    }

    //trapezoidal steps
    // Δx = |v_f^2 - v_0^2| / (2 * a_avg)
    float accel_steps_f = fabsf(vt_sq - v0_sq) / (two_a_avg);
    float decel_steps_f = fabsf(vt_sq - ve_sq) / (two_a_avg);
    
    ASYNC_SAFE_LOGD(TAG, "Ideal Profile | accel_steps: %.1f | decel_steps: %.1f", 
                    (double)accel_steps_f, (double)decel_steps_f);
    
    //triangular condition
    if ((accel_steps_f + decel_steps_f) > (float)target_steps) {
        //v_p = sqrt( (2a_avg*S + v_0^2 + v_e^2) / 2 )
        float vp_sq = ((two_a_avg * (float)target_steps) + (v0_sq) + (ve_sq)) / 2.0f;
        float vp = sqrtf(vp_sq);

        // Re-calculate phase steps based on the new peak velocity
        // Δx = |v_f^2 - v_0^2| / (2 * a_avg)
        accel_steps_f = fabsf(vp_sq - v0_sq) / (two_a_avg);
        
        out_plan->peak_freq = vp;
        out_plan->accel_steps = (uint32_t)accel_steps_f;
        out_plan->decel_steps = target_steps - out_plan->accel_steps; 
        out_plan->cruise_steps = 0;
        
        ASYNC_SAFE_LOGD(TAG, "Plan: Triangular | peak_freq: %.1f | acc: %lu | dec: %lu", 
                        (double)vp, (unsigned long)out_plan->accel_steps, (unsigned long)out_plan->decel_steps);
        
    } else {
        //perfect trapezoidal profile
        out_plan->peak_freq = vt;
        out_plan->accel_steps = (uint32_t)accel_steps_f;
        out_plan->decel_steps = (uint32_t)decel_steps_f;
        out_plan->cruise_steps = target_steps - out_plan->accel_steps - out_plan->decel_steps;
        
        ASYNC_SAFE_LOGD(TAG, "Plan: Trapezoidal | peak_freq: %.1f | acc: %lu | cru: %lu | dec: %lu", 
                        (double)vt, (unsigned long)out_plan->accel_steps, 
                        (unsigned long)out_plan->cruise_steps, (unsigned long)out_plan->decel_steps);
    }

    return true;
}