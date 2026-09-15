#ifndef AS5600_H
#define AS5600_H

#include <stdint.h>
#include "driver/i2c_master.h"

const static uint16_t AS5600_ERROR_I2C_INIT = 0xFFFF;
const static uint16_t AS5600_ERROR_I2C_READ = 0xFFFE;
const static uint16_t AS5600_OK             = 0x0FFF;

// Math
const static float AS5600_RAW_TO_RADIANS = (3.1415927 * 2.0) / 4096.0;
const static float AS5600_RAW_TO_DEGREES = 360.0 / 4096.0;

// Interface functions
void AS5600_init(i2c_master_bus_handle_t bus_handle);
uint16_t read_raw_angle();

#endif