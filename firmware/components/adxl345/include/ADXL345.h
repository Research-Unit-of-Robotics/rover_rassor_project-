#ifndef ADXL345_H
#define ADXL345_H

#include <stdint.h>
#include <stdbool.h>
#include "driver/i2c_master.h"
#include "esp_err.h"

/* ── Output data rate ───────────────────────────────────────────────────── */
typedef enum {
    ADXL345_DATARATE_3200_HZ = 0x0F, ///< 1600 Hz bandwidth
    ADXL345_DATARATE_1600_HZ = 0x0E, ///<  800 Hz bandwidth
    ADXL345_DATARATE_800_HZ  = 0x0D, ///<  400 Hz bandwidth
    ADXL345_DATARATE_400_HZ  = 0x0C, ///<  200 Hz bandwidth
    ADXL345_DATARATE_200_HZ  = 0x0B, ///<  100 Hz bandwidth
    ADXL345_DATARATE_100_HZ  = 0x0A, ///<   50 Hz bandwidth (default)
    ADXL345_DATARATE_50_HZ   = 0x09, ///<   25 Hz bandwidth
    ADXL345_DATARATE_25_HZ   = 0x08, ///< 12.5 Hz bandwidth
    ADXL345_DATARATE_12_5_HZ = 0x07, ///< 6.25 Hz bandwidth
    ADXL345_DATARATE_6_25_HZ = 0x06, ///< 3.13 Hz bandwidth
    ADXL345_DATARATE_3_13_HZ = 0x05, ///< 1.56 Hz bandwidth
    ADXL345_DATARATE_1_56_HZ = 0x04, ///< 0.78 Hz bandwidth
    ADXL345_DATARATE_0_78_HZ = 0x03, ///< 0.39 Hz bandwidth
    ADXL345_DATARATE_0_39_HZ = 0x02, ///< 0.20 Hz bandwidth
    ADXL345_DATARATE_0_20_HZ = 0x01, ///< 0.10 Hz bandwidth
    ADXL345_DATARATE_0_10_HZ = 0x00, ///< 0.05 Hz bandwidth
} adxl345_datarate_t;

/* ── Measurement range ──────────────────────────────────────────────────── */
typedef enum {
    ADXL345_RANGE_2_G  = 0x00, ///< ±2 g  (default, ~3.9 mg/LSB)
    ADXL345_RANGE_4_G  = 0x01, ///< ±4 g  (~7.8 mg/LSB)
    ADXL345_RANGE_8_G  = 0x02, ///< ±8 g  (~15.6 mg/LSB)
    ADXL345_RANGE_16_G = 0x03, ///< ±16 g (~31.3 mg/LSB)
} adxl345_range_t;

/* ── Raw accelerometer reading (counts) ─────────────────────────────────── */
typedef struct {
    int16_t x;
    int16_t y;
    int16_t z;
} accel_t;

/* ── Public API ─────────────────────────────────────────────────────────── */

/**
 * @brief  Initialise the ADXL345 and place it in measurement mode.
 *
 * @param  bus_handle  I2C master bus to attach the device to.
 * @return ESP_OK on success.
 */
esp_err_t ADXL345_init(i2c_master_bus_handle_t bus_handle);

/**
 * @brief  Read raw X/Y/Z acceleration counts.
 *
 * @param  out  Pointer to an accel_t struct that receives the values.
 * @return ESP_OK on success.
 */
esp_err_t ADXL345_read(accel_t *out);

/**
 * @brief  Set the output data rate (ODR).
 *
 * @param  rate  One of the adxl345_datarate_t values.
 * @return ESP_OK on success.
 */
esp_err_t ADXL345_set_data_rate(adxl345_datarate_t rate);

/**
 * @brief  Set the measurement range (±2 / ±4 / ±8 / ±16 g).
 *         Full-resolution mode is always enabled.
 *
 * @param  range  One of the adxl345_range_t values.
 * @return ESP_OK on success.
 */
esp_err_t ADXL345_set_range(adxl345_range_t range);

/**
 * @brief  Enable or disable low-power mode.
 *         In low-power mode the device trades some noise for reduced current.
 *
 * @param  enable  true = low-power on, false = normal operation.
 * @return ESP_OK on success.
 */
esp_err_t ADXL345_set_low_power(bool enable);

#endif /* ADXL345_H */