idf_component_register(SRCS src/stepper_motor_encoder.c
                       INCLUDE_DIRS "include"
                       REQUIRES uros_utils driver motion_profile)