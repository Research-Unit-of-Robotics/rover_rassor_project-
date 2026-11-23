idf_component_register(SRCS src/uros_logger.c src/esp32_serial_transport.c
                       INCLUDE_DIRS "include"
                       REQUIRES micro_ros_espidf_component esp_driver_uart esp_driver_gpio esp_timer)
