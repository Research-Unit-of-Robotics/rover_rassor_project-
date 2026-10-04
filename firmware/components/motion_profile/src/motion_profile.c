//motion_profile.c
#include "motion_profile.h"
#include <math.h>
#include <stddef.h>

bool motion_profile_calculate(
    const motion_profile_config_t* config,
    float current_freq,
    uint32_t target_steps,
    float target_freq,
    motion_plan_t* out_plan
) {
    if (config == NULL || out_plan == NULL || target_steps == 0) {
        return false;
    }
    if (config->max_acceleration_hz_s <= 0.0f) {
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
    float a_avg = a * (1.0f - P / 2.0f); //  a_avg = a_max * (1 - P/2): P=0 -> instant a_max, P=1 -> triangular profile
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
            out_plan->accel_steps = 0;
            out_plan->cruise_steps = 0;
            out_plan->decel_steps = (uint32_t)stop_steps_f + 1;
            out_plan->peak_freq = v0;
        }
        
        out_plan->direction = current_dir;
        out_plan->start_freq = v0;
        out_plan->end_freq = ve;
        out_plan->requires_reversal = false;
        return true;
    }

    out_plan->direction = target_dir;
    out_plan->start_freq = v0;
    out_plan->end_freq = ve;
    // checks if direction is reversed
    if (current_dir != target_dir && v0_raw > ve) {
        float a_avg = config->max_acceleration_hz_s * (1.0f - config->jerk_ratio / 2.0f);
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
        return true;
    }

    // Calculate the absolute minimum steps required just to stop from current_freq
    float min_stop_steps_f = 0.0f;
    if (v0 > ve) {
        // Δx = |v_f^2 - v_0^2| / (2 * a_avg)
        min_stop_steps_f = (v0_sq - ve_sq) / (two_a_avg);
        min_stop_steps_f = min_stop_steps_f > max_curve_symbols ?  max_curve_symbols : min_stop_steps_f;
    }
    
    // Not enough distance to stop, discard the requested target_freq.
    // Clamp the entire movement to a deceleration curve.
    if (min_stop_steps_f >= (float)target_steps) {
        out_plan->accel_steps = 0;
        out_plan->peak_freq = v0;
        out_plan->cruise_steps = 0;
        out_plan->decel_steps = target_steps;
        return true;
    }

    //trapezoidal steps
    // Δx = |v_f^2 - v_0^2| / (2 * a_avg)
    float accel_steps_f = fabsf(vt_sq - v0_sq) / (two_a_avg);
    float decel_steps_f = fabsf(vt_sq - ve_sq) / (two_a_avg);
    
    //avoids overflowing the motion curve buffer
    accel_steps_f = accel_steps_f > max_curve_symbols ?  max_curve_symbols : accel_steps_f;
    decel_steps_f = decel_steps_f > max_curve_symbols ?  max_curve_symbols : decel_steps_f;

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
        
    } else {
        //perfect trapezoidal profile
        out_plan->peak_freq = vt;
        out_plan->accel_steps = (uint32_t)accel_steps_f;
        out_plan->decel_steps = (uint32_t)decel_steps_f;
        out_plan->cruise_steps = target_steps - out_plan->accel_steps - out_plan->decel_steps;
    }

    return true;
}