idf_component_register(SRCS "src/PCF8575.c"
                       INCLUDE_DIRS "include"
                       REQUIRES esp_driver_i2c uros_utils)