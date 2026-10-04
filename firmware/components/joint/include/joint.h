#ifndef JOINT_H
#define JOINT_H

#include <stdint.h>
#include <stdbool.h>
#include "driver/rmt_tx.h"
#include "stepper_motor_encoder.h"
#include "motion_profile.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define NOTIFY_RAMP_DONE (1 << 2)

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
    float current_position_rad;
    uint16_t current_frequency;
    bool current_dir;
    bool target_dir;
    bool target_enable;
    
    // rmt
    rmt_channel_handle_t rmt_channel;
    rmt_encoder_handle_t curve_encoder;
    rmt_encoder_handle_t uniform_encoder;
    bool channel_enabled;
    uint32_t curve_sample_payload;
    stepper_motor_uniform_payload_t uniform_speed_payload;

    // ramp state s
    motion_phase_t phase;
    int64_t ramp_start_time_us;
    uint16_t ramp_start_frequency;
    int8_t ramp_accel_sign; // 1 accel or -1 decel
    bool ramp_done;


    //motion profile
    const motion_profile_config_t motion_profile_config;
    motion_plan_t motion_plan;
    
} robot_joint_t;


bool joint_init(robot_joint_t* joint);
bool joint_read_position(robot_joint_t* joint);
bool joint_plan_movement(robot_joint_t* joint, uint32_t displacement_steps, int32_t frequency_hz);
bool joint_execute_movement(robot_joint_t* joint);
bool joint_set_enable(robot_joint_t* joint, bool enable);
void joint_set_task_handle(TaskHandle_t handle);
#endif