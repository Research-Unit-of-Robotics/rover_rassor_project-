#include "PCF8575.h"
#include "uros_logger.h"
#include "freertos/FreeRTOS.h"

#define I2C_TIMEOUT_MS 100
#define TAG            "PCF8575"
#define PCF8575_DEFAULT_ADDRESS 0x20

static i2c_master_dev_handle_t dev_handle = NULL;
static uint16_t write_buffer = 0;
static uint16_t read_buffer = 0;

void PCF8575_init(i2c_master_bus_handle_t bus_handle) {
    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = PCF8575_DEFAULT_ADDRESS,
        .scl_speed_hz = 100000,
    };
    esp_err_t err = i2c_master_bus_add_device(bus_handle, &dev_cfg, &dev_handle);
    if (err != ESP_OK) ASYNC_SAFE_LOGE(TAG, "Device add failed: %s", esp_err_to_name(err));
}

bool set_pin(uint8_t pin, bool value) {
    if (dev_handle == NULL) {
        ASYNC_SAFE_LOGE(TAG, "I2C device handle not initialized");
        return false;
    }
    if (pin > 15) {
        ASYNC_SAFE_LOGE(TAG, "Invalid pin: %u", pin);
        return false;
    }
    if (value) {
        write_buffer |= (1 << pin);
    } else {
        write_buffer &= ~(1 << pin);
    }
    esp_err_t err = i2c_master_transmit(
        dev_handle,
        (uint8_t *)&write_buffer,
        2,
        I2C_TIMEOUT_MS / portTICK_PERIOD_MS
    );
    if (err != ESP_OK) {
        ASYNC_SAFE_LOGE(TAG, "I2C write failed: %s", esp_err_to_name(err));
        return false;
    }
    return true;
}

bool get_pin(uint8_t pin, bool *value) {
    if (dev_handle == NULL) {
        ASYNC_SAFE_LOGE(TAG, "I2C device handle not initialized");
        return false;
    }
    if (pin > 15) {
        ASYNC_SAFE_LOGE(TAG, "Invalid pin: %u", pin);
        return false;
    }
    esp_err_t err = i2c_master_receive(
        dev_handle,
        (uint8_t *)&read_buffer,
        2,
        I2C_TIMEOUT_MS / portTICK_PERIOD_MS
    );
    if (err != ESP_OK) {
        ASYNC_SAFE_LOGE(TAG, "I2C read failed: %s", esp_err_to_name(err));
        return false;
    }
    *value = (read_buffer >> pin) & 1;
    return true;
}