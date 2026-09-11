#ifndef JOINT_H
#define JOINT_H

#include <stdint.h>
#include <stdbool.h>
#include "driver/rmt_tx.h"

// Define the hardware mapping for a single joint
// In joint.h, update robot_joint_t:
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
} robot_joint_t;

bool joint_init(robot_joint_t* joint);
// returns angle in rads
bool joint_read_position(robot_joint_t* joint);
// sets the motor pwm
bool joint_set_velocity(robot_joint_t* joint, int32_t frequency_hz);
#endif