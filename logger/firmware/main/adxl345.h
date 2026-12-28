#pragma once

#include "driver/i2c_master.h"
#include "esp_err.h"
#include <stdint.h>

typedef struct {
    i2c_master_dev_handle_t dev;
    uint8_t addr;
    bool    ready;
} adxl345_t;

esp_err_t adxl345_init(adxl345_t *imu, i2c_master_bus_handle_t bus);
esp_err_t adxl345_read_g(adxl345_t *imu, float *ax_g, float *ay_g, float *az_g);
void      adxl345_deinit(adxl345_t *imu);
