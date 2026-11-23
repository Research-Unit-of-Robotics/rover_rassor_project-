#ifndef PCF8575_H
#define PCF8575_H

#include <stdbool.h>
#include <stdint.h>
#include "driver/i2c_master.h"

void PCF8575_init(i2c_master_bus_handle_t bus_handle);
bool set_pin(uint8_t pin, bool value);
bool get_pin(uint8_t pin, bool *value);

#endif

