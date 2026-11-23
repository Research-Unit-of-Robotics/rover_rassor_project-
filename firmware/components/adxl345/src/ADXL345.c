#include "ADXL345.h"
#include "uros_logger.h"

#define TAG            "ADXL345"
#define I2C_TIMEOUT_MS 100

/* ── I2C address ────────────────────────────────────────────────────────── */
#define ADXL345_I2C_ADDR    0x1D   /* ALT address (SDO high); use 0x53 if SDO pulled low */

/* ── Register map ───────────────────────────────────────────────────────── */
#define REG_DEVID       0x00
#define REG_BW_RATE     0x2C
#define REG_POWER_CTL   0x2D
#define REG_DATA_FORMAT 0x31
#define REG_DATAX0      0x32   /* through DATAZ1 (0x37), auto-incremented */

/* ── POWER_CTL bits ─────────────────────────────────────────────────────── */
#define POWER_CTL_MEASURE   (1 << 3)

/* ── DATA_FORMAT bits ───────────────────────────────────────────────────── */
#define DATA_FORMAT_FULL_RES (1 << 3)  /* keep full-resolution always on */

/* ── Static device handle ───────────────────────────────────────────────── */
static i2c_master_dev_handle_t s_dev = NULL;

/* ── Internal helpers ───────────────────────────────────────────────────── */

static esp_err_t reg_write(uint8_t reg, uint8_t val)
{
    uint8_t buf[2] = { reg, val };
    return i2c_master_transmit(s_dev, buf, sizeof(buf), I2C_TIMEOUT_MS);
}

static esp_err_t reg_read(uint8_t reg, uint8_t *data, size_t len)
{
    return i2c_master_transmit_receive(s_dev, &reg, 1, data, len, I2C_TIMEOUT_MS);
}

/* ── Public API ─────────────────────────────────────────────────────────── */

esp_err_t ADXL345_init(i2c_master_bus_handle_t bus_handle)
{
    esp_err_t err;

    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address  = ADXL345_I2C_ADDR,
        .scl_speed_hz    = 400000,
    };

    err = i2c_master_bus_add_device(bus_handle, &dev_cfg, &s_dev);
    if (err != ESP_OK) {
        ASYNC_SAFE_LOGE(TAG, "Bus add failed: %s", esp_err_to_name(err));
        return err;
    }

    /* Verify device ID (should be 0xE5) */
    uint8_t devid = 0;
    err = reg_read(REG_DEVID, &devid, 1);
    if (err != ESP_OK || devid != 0xE5) {
        ASYNC_SAFE_LOGE(TAG, "DEVID mismatch (got 0x%02X)", devid);
        return ESP_ERR_NOT_FOUND;
    }

    /* Default: ±2 g, full-resolution, 100 Hz ODR, normal power */
    err = reg_write(REG_DATA_FORMAT, DATA_FORMAT_FULL_RES | ADXL345_RANGE_2_G);
    if (err != ESP_OK) return err;

    err = reg_write(REG_BW_RATE, ADXL345_DATARATE_100_HZ);
    if (err != ESP_OK) return err;

    /* Wake the device */
    err = reg_write(REG_POWER_CTL, POWER_CTL_MEASURE);
    if (err != ESP_OK) {
        ASYNC_SAFE_LOGE(TAG, "Measure mode failed: %s", esp_err_to_name(err));
        return err;
    }

    ASYNC_SAFE_LOGI(TAG, "ADXL345 ready");
    return ESP_OK;
}

esp_err_t ADXL345_read(accel_t *out)
{
    if (!s_dev) return ESP_ERR_INVALID_STATE;
    if (!out)   return ESP_ERR_INVALID_ARG;

    uint8_t raw[6] = {0};
    esp_err_t err = reg_read(REG_DATAX0, raw, sizeof(raw));
    if (err != ESP_OK) {
        ASYNC_SAFE_LOGE(TAG, "Read failed: %s", esp_err_to_name(err));
        return err;
    }

    /* Data is little-endian, 16-bit two's complement */
    out->x = (int16_t)((raw[1] << 8) | raw[0]);
    out->y = (int16_t)((raw[3] << 8) | raw[2]);
    out->z = (int16_t)((raw[5] << 8) | raw[4]);
    return ESP_OK;
}

esp_err_t ADXL345_set_data_rate(adxl345_datarate_t rate)
{
    if (!s_dev) return ESP_ERR_INVALID_STATE;
    /* BW_RATE[3:0] = rate; bit 4 (LOW_POWER) untouched via RMW */
    uint8_t bw = 0;
    esp_err_t err = reg_read(REG_BW_RATE, &bw, 1);
    if (err != ESP_OK) return err;
    bw = (bw & 0xF0) | (rate & 0x0F);
    return reg_write(REG_BW_RATE, bw);
}

esp_err_t ADXL345_set_range(adxl345_range_t range)
{
    if (!s_dev) return ESP_ERR_INVALID_STATE;
    /* DATA_FORMAT: keep FULL_RES, update range bits [1:0] */
    uint8_t fmt = 0;
    esp_err_t err = reg_read(REG_DATA_FORMAT, &fmt, 1);
    if (err != ESP_OK) return err;
    fmt = (fmt & ~0x03) | (range & 0x03);
    return reg_write(REG_DATA_FORMAT, fmt);
}

esp_err_t ADXL345_set_low_power(bool enable)
{
    if (!s_dev) return ESP_ERR_INVALID_STATE;
    uint8_t bw = 0;
    esp_err_t err = reg_read(REG_BW_RATE, &bw, 1);
    if (err != ESP_OK) return err;
    if (enable) bw |=  (1 << 4);
    else        bw &= ~(1 << 4);
    return reg_write(REG_BW_RATE, bw);
}

