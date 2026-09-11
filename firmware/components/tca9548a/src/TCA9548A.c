#include "TCA9548A.h"
#include "uros_logger.h"
#include "freertos/FreeRTOS.h"

#define I2C_TIMEOUT_MS 100
#define TAG            "TCA9548A"

#define TCA9548A_DEFAULT_ADDRESS 0x70

static i2c_master_dev_handle_t dev_handle = NULL;

void TCA9548A_init(i2c_master_bus_handle_t bus_handle) {
    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = TCA9548A_DEFAULT_ADDRESS,
        .scl_speed_hz = 100000,
    };
    esp_err_t err = i2c_master_bus_add_device(bus_handle, &dev_cfg, &dev_handle);
    if (err != ESP_OK) ASYNC_SAFE_LOGE(TAG, "Device add failed: %s", esp_err_to_name(err));
}

bool set_i2c_mux_channel(uint8_t channel) {
    if (dev_handle == NULL) {
        ASYNC_SAFE_LOGE(TAG, "I2C device handle not initialized");
        return false;
    }

    if (channel > 7) {
        ASYNC_SAFE_LOGE(TAG, "Invalid channel: %u", channel);
        return false;
    }

    uint8_t data = 1 << channel;
    esp_err_t err = i2c_master_transmit(
        dev_handle,
        &data,
        1,
        I2C_TIMEOUT_MS / portTICK_PERIOD_MS
    );

    if (err != ESP_OK) {
        ASYNC_SAFE_LOGE(TAG, "I2C transmit failed: %s", esp_err_to_name(err));
        return false;
    }

    return true;
}