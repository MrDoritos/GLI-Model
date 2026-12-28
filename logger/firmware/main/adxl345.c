#include "adxl345.h"
#include "board_config.h"
#include "esp_log.h"
#include <string.h>

static const char *TAG = "adxl345";

#define REG_DEVID        0x00
#define REG_BW_RATE      0x2C
#define REG_POWER_CTL    0x2D
#define REG_DATA_FORMAT  0x31
#define REG_DATAX0       0x32
#define DEVID_EXPECTED   0xE5

/* FULL_RES scale factor = 3.9 mg / LSB across all ranges */
#define ADXL345_G_PER_LSB 0.00390625f

static esp_err_t reg_write(i2c_master_dev_handle_t dev, uint8_t reg, uint8_t val) {
    uint8_t buf[2] = { reg, val };
    return i2c_master_transmit(dev, buf, sizeof(buf), 50);
}

static esp_err_t reg_read(i2c_master_dev_handle_t dev, uint8_t reg, uint8_t *out, size_t len) {
    return i2c_master_transmit_receive(dev, &reg, 1, out, len, 50);
}

static esp_err_t try_probe_addr(adxl345_t *imu, i2c_master_bus_handle_t bus, uint8_t addr) {
    i2c_device_config_t cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = addr,
        .scl_speed_hz = IMU_I2C_FREQ_HZ,
    };
    i2c_master_dev_handle_t dev = NULL;
    esp_err_t err = i2c_master_bus_add_device(bus, &cfg, &dev);
    if (err != ESP_OK) return err;

    uint8_t devid = 0;
    err = reg_read(dev, REG_DEVID, &devid, 1);
    if (err != ESP_OK || devid != DEVID_EXPECTED) {
        i2c_master_bus_rm_device(dev);
        if (err == ESP_OK) {
            ESP_LOGW(TAG, "Unexpected DEVID 0x%02X at 0x%02X (expected 0xE5)", devid, addr);
            return ESP_ERR_INVALID_RESPONSE;
        }
        return ESP_ERR_NOT_FOUND;
    }

    /* Configure ±16 g FULL_RES, 400 Hz ODR, Measure mode */
    err = reg_write(dev, REG_DATA_FORMAT, 0x0B);
    if (err == ESP_OK) err = reg_write(dev, REG_BW_RATE, 0x0C);
    if (err == ESP_OK) err = reg_write(dev, REG_POWER_CTL, 0x08);
    if (err != ESP_OK) {
        i2c_master_bus_rm_device(dev);
        return err;
    }

    imu->dev = dev;
    imu->addr = addr;
    imu->ready = true;
    ESP_LOGI(TAG, "ADXL345 online at 0x%02X (DEVID=0xE5, 400 Hz, ±16g FULL_RES)", addr);
    return ESP_OK;
}

esp_err_t adxl345_init(adxl345_t *imu, i2c_master_bus_handle_t bus) {
    memset(imu, 0, sizeof(*imu));
    if (!bus) return ESP_ERR_INVALID_ARG;

    esp_err_t err = try_probe_addr(imu, bus, ADXL345_ADDR_PRIMARY);
    if (err == ESP_OK) return ESP_OK;
    return try_probe_addr(imu, bus, ADXL345_ADDR_ALT);
}

esp_err_t adxl345_read_g(adxl345_t *imu, float *ax_g, float *ay_g, float *az_g) {
    if (!imu || !imu->ready || !imu->dev) return ESP_ERR_INVALID_STATE;
    uint8_t raw[6] = { 0 };
    esp_err_t err = reg_read(imu->dev, REG_DATAX0, raw, sizeof(raw));
    if (err != ESP_OK) return err;

    int16_t rx = (int16_t)((raw[1] << 8) | raw[0]);
    int16_t ry = (int16_t)((raw[3] << 8) | raw[2]);
    int16_t rz = (int16_t)((raw[5] << 8) | raw[4]);

    *ax_g = rx * ADXL345_G_PER_LSB;
    *ay_g = ry * ADXL345_G_PER_LSB;
    *az_g = rz * ADXL345_G_PER_LSB;
    return ESP_OK;
}

void adxl345_deinit(adxl345_t *imu) {
    if (imu && imu->dev) {
        i2c_master_bus_rm_device(imu->dev);
        imu->dev = NULL;
    }
    if (imu) imu->ready = false;
}
