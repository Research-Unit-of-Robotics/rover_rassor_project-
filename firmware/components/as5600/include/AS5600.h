#ifndef AS5600_H
#define AS5600_H

#include <stdint.h>
#include "driver/i2c_master.h"

static const uint16_t AS5600_ERROR_I2C_INIT = 0xFFFF;
static const uint16_t AS5600_ERROR_I2C_READ = 0xFFFE;
static const uint16_t AS5600_OK             = 0x0FFF;

// Math
static const float AS5600_RAW_TO_RADIANS = (3.1415927f * 2.0f) / 4096.0f;
static const float AS5600_RAW_TO_DEGREES = 360.0f / 4096.0f;

// Interface functions
void AS5600_init(i2c_master_bus_handle_t bus_handle);
uint16_t read_raw_angle(void);
uint16_t read_angle(void);

#endif
