#include "AS5600.h"
#include "uros_logger.h" 
#include "freertos/FreeRTOS.h"

#define I2C_TIMEOUT_MS 100
#define TAG            "AS5600"

// addresses
#define AS5600_DEFAULT_ADDRESS             0x36
const uint8_t AS5600_RAW_ANGLE           = 0x0C;  
const uint8_t AS5600_ANGLE               = 0x0E;
const uint8_t AS5600_CONF_OUTPUT_MODE    = 0x30;
const uint8_t AS5600_CONF                = 0x07;   //  + 0x08

// Global handle declaration
static i2c_master_dev_handle_t dev_handle = NULL;

void AS5600_init(i2c_master_bus_handle_t bus_handle){
    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = AS5600_DEFAULT_ADDRESS,
        .scl_speed_hz = 100000,
    };
    esp_err_t err = i2c_master_bus_add_device(bus_handle, &dev_cfg, &dev_handle);
    if (err != ESP_OK) ASYNC_SAFE_LOGE(TAG, "Device add failed: %s", esp_err_to_name(err));
}

uint16_t read_raw_angle() {
    uint8_t data[2] = {0};

    // Transmit register address (1 byte) and receive angle (2 bytes)
    esp_err_t err = i2c_master_transmit_receive(
        dev_handle, 
        &AS5600_RAW_ANGLE, 1, 
        data, 2, 
        I2C_TIMEOUT_MS / portTICK_PERIOD_MS
    );
    
    if (err != ESP_OK) {
        ASYNC_SAFE_LOGE(TAG, "I2C read failed: %s", esp_err_to_name(err));
        return AS5600_ERROR_I2C_READ;
    }

    // Combine high and low bytes (16-bit resolution)
    uint16_t raw_angle = (data[0] << 8) | data[1];
    raw_angle &= AS5600_OK; // 12 bit mask
    return raw_angle;
}

uint16_t read_angle() {
    if (dev_handle == NULL) return AS5600_ERROR_I2C_INIT;
    uint8_t data[2] = {0};
    
    // Transmit register address (1 byte) and receive angle (2 bytes)
    esp_err_t err = i2c_master_transmit_receive(
        dev_handle, 
        &AS5600_ANGLE, 1, 
        data, 2, 
        I2C_TIMEOUT_MS / portTICK_PERIOD_MS
    );

    if (err != ESP_OK) {
        ASYNC_SAFE_LOGE(TAG, "I2C read failed: %s", esp_err_to_name(err));
        return AS5600_ERROR_I2C_READ;
    }

    uint16_t angle = (data[0] << 8) | data[1];
    angle &= AS5600_OK; // 12 bit mask
    return angle;
}

