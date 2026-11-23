#include "PCF8575.h"
#include "uros_logger.h"

#define I2C_TIMEOUT_MS          100
#define TAG                     "PCF8575"
#define PCF8575_DEFAULT_ADDRESS 0x20

static i2c_master_dev_handle_t dev_handle = NULL;
static i2c_master_bus_handle_t pcf_bus_handle = NULL;
static uint16_t write_buffer = 0xFFFF;
static uint16_t read_buffer = 0;

void PCF8575_init(i2c_master_bus_handle_t bus_handle) {
    pcf_bus_handle = bus_handle;
    uint16_t target_addr = PCF8575_DEFAULT_ADDRESS;
    bool found = false;

    if (i2c_master_probe(bus_handle, PCF8575_DEFAULT_ADDRESS, I2C_TIMEOUT_MS) == ESP_OK) {
        found = true;
        target_addr = PCF8575_DEFAULT_ADDRESS;
        ASYNC_SAFE_LOGI(TAG, "PCF8575 acknowledged at default address 0x%02X", target_addr);
    } else {
        for (uint16_t addr = 0x20; addr <= 0x27; addr++) {
            if (i2c_master_probe(bus_handle, addr, I2C_TIMEOUT_MS) == ESP_OK) {
                target_addr = addr;
                found = true;
                ASYNC_SAFE_LOGI(TAG, "PCF8575 detected at address 0x%02X", target_addr);
                break;
            }
        }
    }

    if (!found) {
        ASYNC_SAFE_LOGW(TAG, "No PCF8575 ACK on 0x20-0x27, trying 0x%02X", target_addr);
    }

    if (dev_handle != NULL) {
        i2c_master_bus_rm_device(dev_handle);
        dev_handle = NULL;
    }

    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = target_addr,
        .scl_speed_hz = 100000,
    };
    esp_err_t err = i2c_master_bus_add_device(bus_handle, &dev_cfg, &dev_handle);
    if (err != ESP_OK) {
        ASYNC_SAFE_LOGE(TAG, "PCF8575 device add failed: %s", esp_err_to_name(err));
        dev_handle = NULL;
    }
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
        I2C_TIMEOUT_MS
    );
    if (err != ESP_OK) {
        if (pcf_bus_handle != NULL) {
            i2c_master_bus_reset(pcf_bus_handle);
            err = i2c_master_transmit(dev_handle, (uint8_t *)&write_buffer, 2, I2C_TIMEOUT_MS);
        }
        if (err != ESP_OK) {
            ASYNC_SAFE_LOGE(TAG, "I2C write failed after recovery: %s", esp_err_to_name(err));
            return false;
        }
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
        I2C_TIMEOUT_MS
    );
    if (err != ESP_OK) {
        ASYNC_SAFE_LOGE(TAG, "I2C read failed: %s", esp_err_to_name(err));
        return false;
    }
    *value = (read_buffer >> pin) & 1;
    return true;
}
