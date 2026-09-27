#ifndef JOINT_H
#define JOINT_H

#include <stdint.h>
#include <stdbool.h>
#include "driver/rmt_tx.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define NOTIFY_RAMP_DONE (1 << 2)

// HARDWARE DEFINITION 
typedef struct {
    const char* name;
    const uint8_t tca_mux_channel;
    const uint8_t pcf_en_pin;
    const uint8_t pcf_dir_pin;
    const uint8_t step_pwm_channel; 
    
    float current_position_rad;
    bool enabled;
    uint16_t current_frequency;           
    int32_t target_frequency;
    bool current_dir;
    

    rmt_channel_handle_t rmt_channel;
    rmt_encoder_handle_t curve_encoder;
    rmt_encoder_handle_t uniform_encoder;
    bool channel_enabled;
    uint32_t uniform_speed_payload;
    uint32_t curve_sample_payload;

    bool is_ramping;
    volatile bool ramp_done;
} robot_joint_t;

bool joint_init(robot_joint_t* joint);
bool joint_read_position(robot_joint_t* joint);
bool joint_set_velocity(robot_joint_t* joint, int32_t frequency_hz);
bool joint_set_enable(robot_joint_t* joint, bool enable);
void joint_on_ramp_finished(robot_joint_t* joint);
void joint_set_task_handle(TaskHandle_t handle);
#endif