#pragma once

#include "app_state.h"
#include "driver/spi_master.h"
#include "esp_err.h"
#include <stdbool.h>

#define SSD1351_WIDTH   128
#define SSD1351_HEIGHT  128

esp_err_t ssd1351_init(spi_host_device_t host);
void      ssd1351_render_telemetry(const telemetry_snapshot_t *snap);
void      ssd1351_task(void *arg);
