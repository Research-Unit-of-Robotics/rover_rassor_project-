idf_component_register(SRCS "src/TCA9548A.c"
                       INCLUDE_DIRS "include"
                       REQUIRES esp_driver_i2c uros_utils)