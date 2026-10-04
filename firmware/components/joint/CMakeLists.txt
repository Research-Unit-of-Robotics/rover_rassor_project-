idf_component_register(SRCS src/joint.c
                       INCLUDE_DIRS "include"
                       REQUIRES uros_utils driver esp_timer as5600 tca9548a pcf8575 stepper_motor_encoder motion_profile)
