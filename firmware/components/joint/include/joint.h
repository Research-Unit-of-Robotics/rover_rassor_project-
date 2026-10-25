#ifndef JOINT_H
#define JOINT_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include "driver/rmt_tx.h"
#include "stepper_motor_encoder.h"
#include "motion_profile.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define NOTIFY_RAMP_DONE (1 << 2)
#define TX_RING 16 

typedef enum {
    PHASE_IDLE=0,
    PHASE_ACCEL,
    PHASE_CRUISE,
    PHASE_DECEL
} motion_phase_t;

// HARDWARE DEFINITION 
typedef struct {
    //hardware
    const char* name;
    const uint8_t tca_mux_channel;
    const uint8_t pcf_en_pin;
    const uint8_t pcf_dir_pin;
    const uint8_t step_pwm_channel; 
    
    // joint state
    int32_t target_frequency;
    uint32_t target_steps;
    bool enabled;
    uint16_t current_frequency;
    bool current_dir;
    bool target_dir;
    bool target_enable;

    float gear_ratio;
    double prev_motor_angle_rad;
    double total_rad;
    double velocity_rad_s;
    bool tracker_initialized;
    int64_t prev_sample_time_us;

    // rmt
    rmt_channel_handle_t rmt_channel;
    rmt_encoder_handle_t curve_encoders[2]; //double buffer
    rmt_encoder_handle_t uniform_encoder;
    uint32_t curve_sample_payload;
    uint8_t active_curve_index;

    volatile uint32_t abort_epoch, tx_pending;  uint8_t tx_ring;
    stepper_motor_curve_payload_t   curve_payloads[TX_RING];
    stepper_motor_uniform_payload_t uniform_payloads[TX_RING];

    // ramp state
    motion_phase_t phase;
    int64_t ramp_start_time_us;
    uint16_t ramp_start_frequency;
    int8_t ramp_accel_sign; // 1 accel or -1 decel
    bool ramp_done;
    bool curve_ready;

    //motion profile
    const motion_profile_config_t motion_profile_config;
    motion_plan_t motion_plan;
    
} robot_joint_t;


bool joint_init(robot_joint_t* joint);
bool joint_read_position(robot_joint_t* joint);
bool joint_plan_movement(robot_joint_t* joint, uint32_t displacement_steps, int32_t frequency_hz);
bool joint_execute_movement(robot_joint_t* joint);
bool joint_set_enable(robot_joint_t* joint, bool enable);
bool joint_set_direction(robot_joint_t* joint, bool dir);
void joint_set_task_handle(TaskHandle_t handle);
float joint_get_actual_frequency(robot_joint_t* joint);
void joint_reset_position(robot_joint_t* joint);
void joint_precalculate_curve(robot_joint_t* joint);
void joint_abort_nonblocking(robot_joint_t* joint);
void joint_wait_idle(robot_joint_t* joint);
#endif