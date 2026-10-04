#pragma once

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Physical configuration constraints for the motor.
 * Keep this static or pass it in from your joint initialization.
 */
typedef struct {
    const float min_frequency_hz;      // Minimum speed
    const float max_frequency_hz;      // Maximum speed
    const float max_acceleration_hz_s; // Maximum acceleration
    const float jerk_ratio;            // percentage of time spent with non-zero jerk during acceleration (0.0 - 1.0)
    const uint16_t max_curve_symbols;  // maximum number of rmt symbols available in the curve encoder
} motion_profile_config_t;

/**
 * @brief The resulting kinematic plan. 
 * This contains exactly how many steps belong to each phase and the exact 
 * frequencies required to transition cleanly.
 */
typedef struct {
    bool direction;             

    // Phase 1: Acceleration
    uint32_t accel_steps;        // Steps required to reach peak_freq
    float start_freq;            // Starting frequency (Hz)
    
    // Phase 2: Cruise
    uint32_t cruise_steps;       // Steps to maintain at peak_freq
    float peak_freq;             // Target frequency achieved after acceleration (Hz)

    // Phase 3: Deceleration
    uint32_t decel_steps;        // Steps required to stop from peak_freq
    float end_freq;              // The final frequency before stopping (usually min_frequency_hz)
    
    bool requires_reversal;      // Whether the motor needs to reverse direction to complete the move
} motion_plan_t;

/**
 * @brief Calculates a safe, physically possible motion profile based on current state.
 * 
 * This function handles:
 * - Standard Trapezoidal profiles (Accel -> Cruise -> Decel)
 * - Triangular profiles (Displacement too small to reach target_freq)
 * - Overspeed clamping (Displacement too small to safely decelerate from current_freq)
 * 
 * @param config         Pointer to physical limits (accel rate, min/max freq)
 * @param current_freq   The actual, current speed of the motor in Hz (absolute value)
 * @param target_steps   Total requested displacement in steps (must be > 0)
 * @param target_freq    Requested cruising speed in Hz (absolute value)
 * @param target_dir     Requested direction (true = forward, false = backward)
 * @param out_plan       Pointer to the motion_plan_t struct to populate
 * 
 * @return true if a valid plan was created, false if arguments were invalid.
 */
bool motion_profile_calculate(
    const motion_profile_config_t* config,
    float current_freq,
    uint32_t target_steps,
    float target_freq,
    motion_plan_t* out_plan
);

#ifdef __cplusplus
}
#endif