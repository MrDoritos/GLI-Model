#pragma once

#include "driver/i2c_master.h"
#include "esp_err.h"
#include <stdbool.h>
#include <stdint.h>

typedef struct {
    i2c_master_dev_handle_t dev;
    uint8_t addr;
    bool    ready;
} ism330dhcx_t;

typedef struct {
    float ax_g, ay_g, az_g;
    float gx_dps, gy_dps, gz_dps;
    float temp_c;
    bool  valid;
} ism330dhcx_sample_t;

esp_err_t ism330dhcx_init(ism330dhcx_t *imu, i2c_master_bus_handle_t bus);
esp_err_t ism330dhcx_read(ism330dhcx_t *imu, ism330dhcx_sample_t *out);
/* Direct 14-byte burst read (TEMP + GYRO + ACCEL), skipping STATUS_REG poll when woken by INT1 DRDY. */
esp_err_t ism330dhcx_read_burst(ism330dhcx_t *imu, ism330dhcx_sample_t *out);
void      ism330dhcx_deinit(ism330dhcx_t *imu);
