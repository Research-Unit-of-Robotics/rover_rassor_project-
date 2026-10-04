idf_component_register(SRCS "main.c"
                       INCLUDE_DIRS "."
                       REQUIRES micro_ros_espidf_component uros_utils joint as5600 pcf8575 tca9548a stepper_motor_encoder esp_timer)