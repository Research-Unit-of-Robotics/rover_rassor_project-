#ifndef TCA9548A_H
#define TCA9548A_H

#include <stdbool.h>
#include <stdint.h>
#include "driver/i2c_master.h"

void TCA9548A_init(i2c_master_bus_handle_t bus_handle);
bool set_i2c_mux_channel(uint8_t channel);

#endif

