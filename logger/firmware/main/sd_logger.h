#pragma once

#include "driver/spi_master.h"
#include "esp_err.h"
#include <stdbool.h>
#include <stdint.h>

typedef struct {
    bool     mounted;
    void    *card;          /* sdmmc_card_t* opaque */
    char     filename[24];
    char     full_path[48];
    uint32_t bytes_written;
    uint32_t free_mb;
} sd_logger_t;

esp_err_t sd_logger_mount(sd_logger_t *sd, spi_host_device_t host);
void      sd_logger_unmount(sd_logger_t *sd);
void      sd_logger_task(void *arg);
