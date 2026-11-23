idf_component_register(SRCS "main.c"
                       INCLUDE_DIRS "."
                       REQUIRES micro_ros_espidf_component uros_utils joint as5600 pcf8575 tca9548a stepper_motor_encoder adxl345
                                 esp_driver_i2c esp_driver_uart esp_driver_gpio esp_timer)