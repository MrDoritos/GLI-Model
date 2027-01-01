#include "ism330dhcx.h"
#include "board_config.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <string.h>

static const char *TAG = "ism330dhcx";

/* ST ISM330DHCX Register Map (DS13012) */
#define REG_DRDY_PULSE_CFG 0x0B
#define REG_INT1_CTRL      0x0D
#define REG_WHO_AM_I       0x0F
#define REG_CTRL1_XL       0x10
#define REG_CTRL2_G        0x11
#define REG_CTRL3_C        0x12
#define REG_CTRL8_XL       0x17
#define REG_STATUS_REG     0x1E
#define REG_OUT_TEMP_L     0x20

#define WHO_AM_I_EXPECTED 0x6B

/* CTRL1_XL: ODR_XL = 416 Hz (0110), FS_XL = ±16 g (01 when XL_FS_MODE=0) -> 0x64 */
#define CTRL1_XL_VAL     0x64
/* CTRL2_G : ODR_G  = 416 Hz (0110), FS_G  = ±500 dps (01) -> 0x64 */
#define CTRL2_G_VAL      0x64
/* CTRL3_C : BDU=1 (0x40) | IF_INC=1 (0x04) -> 0x44 */
#define CTRL3_C_CFG      0x44
#define CTRL3_C_SW_RESET 0x01

/* Sensitivities from DS13012 Table 2 */
#define ISM330_G_PER_LSB   0.000488f  /* ±16 g  -> 0.488 mg/LSB */
#define ISM330_DPS_PER_LSB 0.01750f   /* ±500 dps -> 17.50 mdps/LSB */
#define ISM330_TEMP_LSB_C  256.0f     /* 256 LSB/°C, zero level = 25 °C */

static esp_err_t reg_write(i2c_master_dev_handle_t dev, uint8_t reg, uint8_t val) {
    uint8_t buf[2] = { reg, val };
    return i2c_master_transmit(dev, buf, sizeof(buf), 50);
}

static esp_err_t reg_read(i2c_master_dev_handle_t dev, uint8_t reg, uint8_t *out, size_t len) {
    return i2c_master_transmit_receive(dev, &reg, 1, out, len, 50);
}

static esp_err_t try_probe_addr(ism330dhcx_t *imu, i2c_master_bus_handle_t bus, uint8_t addr) {
    i2c_device_config_t cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = addr,
        .scl_speed_hz = IMU_I2C_FREQ_HZ,
    };
    i2c_master_dev_handle_t dev = NULL;
    esp_err_t err = i2c_master_bus_add_device(bus, &cfg, &dev);
    if (err != ESP_OK) return err;

    uint8_t whoami = 0;
    err = reg_read(dev, REG_WHO_AM_I, &whoami, 1);
    if (err != ESP_OK || whoami != WHO_AM_I_EXPECTED) {
        i2c_master_bus_rm_device(dev);
        if (err == ESP_OK) {
            ESP_LOGW(TAG, "Unexpected WHO_AM_I 0x%02X at 0x%02X (expected 0x6B)", whoami, addr);
            return ESP_ERR_INVALID_RESPONSE;
        }
        return ESP_ERR_NOT_FOUND;
    }

    /* Software reset to start from known datasheet defaults */
    (void)reg_write(dev, REG_CTRL3_C, CTRL3_C_SW_RESET);
    vTaskDelay(pdMS_TO_TICKS(20));

    err = reg_write(dev, REG_CTRL3_C, CTRL3_C_CFG);
    if (err == ESP_OK) err = reg_write(dev, REG_CTRL8_XL, 0x00);       /* XL_FS_MODE=0 (01 = ±16g) */
    if (err == ESP_OK) err = reg_write(dev, REG_DRDY_PULSE_CFG, 0x80); /* DRDY_PULSED=1 (75 us active-HIGH) */
    if (err == ESP_OK) err = reg_write(dev, REG_INT1_CTRL, 0x01);      /* INT1_DRDY_XL @ 416 Hz */
    if (err == ESP_OK) err = reg_write(dev, REG_CTRL1_XL, CTRL1_XL_VAL);
    if (err == ESP_OK) err = reg_write(dev, REG_CTRL2_G,  CTRL2_G_VAL);
    if (err != ESP_OK) {
        i2c_master_bus_rm_device(dev);
        return err;
    }

    imu->dev = dev;
    imu->addr = addr;
    imu->ready = true;
    ESP_LOGI(TAG, "ISM330DHCX online at 0x%02X (WHO_AM_I=0x6B, 416 Hz, ±16g / ±500 dps, INT1 DRDY pulsed)", addr);
    return ESP_OK;
}

esp_err_t ism330dhcx_init(ism330dhcx_t *imu, i2c_master_bus_handle_t bus) {
    memset(imu, 0, sizeof(*imu));
    if (!bus) return ESP_ERR_INVALID_ARG;

    esp_err_t err = try_probe_addr(imu, bus, ISM330_ADDR_PRIMARY);
    if (err == ESP_OK) return ESP_OK;
    return try_probe_addr(imu, bus, ISM330_ADDR_ALT);
}

esp_err_t ism330dhcx_read_burst(ism330dhcx_t *imu, ism330dhcx_sample_t *out) {
    if (!imu || !imu->ready || !imu->dev || !out) return ESP_ERR_INVALID_STATE;
    out->valid = false;

    /* Contiguous 14-byte burst: TEMP(2) + GYRO XYZ(6) + ACCEL XYZ(6) */
    uint8_t raw[14] = { 0 };
    esp_err_t err = reg_read(imu->dev, REG_OUT_TEMP_L, raw, sizeof(raw));
    if (err != ESP_OK) return err;

    int16_t rt = (int16_t)((raw[1]  << 8) | raw[0]);
    int16_t gx = (int16_t)((raw[3]  << 8) | raw[2]);
    int16_t gy = (int16_t)((raw[5]  << 8) | raw[4]);
    int16_t gz = (int16_t)((raw[7]  << 8) | raw[6]);
    int16_t ax = (int16_t)((raw[9]  << 8) | raw[8]);
    int16_t ay = (int16_t)((raw[11] << 8) | raw[10]);
    int16_t az = (int16_t)((raw[13] << 8) | raw[12]);

    out->temp_c = 25.0f + ((float)rt / ISM330_TEMP_LSB_C);
    out->gx_dps = (float)gx * ISM330_DPS_PER_LSB;
    out->gy_dps = (float)gy * ISM330_DPS_PER_LSB;
    out->gz_dps = (float)gz * ISM330_DPS_PER_LSB;
    out->ax_g   = (float)ax * ISM330_G_PER_LSB;
    out->ay_g   = (float)ay * ISM330_G_PER_LSB;
    out->az_g   = (float)az * ISM330_G_PER_LSB;
    out->valid  = true;
    return ESP_OK;
}

esp_err_t ism330dhcx_read(ism330dhcx_t *imu, ism330dhcx_sample_t *out) {
    if (!imu || !imu->ready || !imu->dev || !out) return ESP_ERR_INVALID_STATE;
    out->valid = false;

    uint8_t status = 0;
    esp_err_t err = reg_read(imu->dev, REG_STATUS_REG, &status, 1);
    if (err != ESP_OK) return err;
    if ((status & 0x03) == 0) {
        return ESP_OK; /* no new accel/gyro sample yet */
    }
    return ism330dhcx_read_burst(imu, out);
}

void ism330dhcx_deinit(ism330dhcx_t *imu) {
    if (imu && imu->dev) {
        i2c_master_bus_rm_device(imu->dev);
        imu->dev = NULL;
    }
    if (imu) imu->ready = false;
}
