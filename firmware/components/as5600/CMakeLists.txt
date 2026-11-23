idf_component_register(SRCS "src/AS5600.c"
                       INCLUDE_DIRS "include"
                       REQUIRES esp_driver_i2c uros_utils)