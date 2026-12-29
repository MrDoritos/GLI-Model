#pragma once

#include "driver/spi_master.h"
#include "esp_err.h"
#include <stdbool.h>
#include <stdint.h>

typedef struct {
    uint32_t id;
    uint8_t  dlc;
    uint8_t  data[8];
} can_frame_t;

typedef struct {
    spi_device_handle_t spi;
    bool ready;
} mcp2515_t;

/* Initializes MCP2515 on an already-initialized SPI host (8 MHz crystal, 500 kbps).
 * Returns ESP_ERR_NOT_FOUND cleanly if unplugged or MISO contention prevents response. */
esp_err_t mcp2515_init(mcp2515_t *can, spi_host_device_t host, bool listen_only);
esp_err_t mcp2515_send_frame(mcp2515_t *can, const can_frame_t *frame);
bool      mcp2515_read_frame(mcp2515_t *can, can_frame_t *out);
void      mcp2515_read_errors(mcp2515_t *can, uint8_t *eflg, uint8_t *tec, uint8_t *rec, uint8_t *txb0ctrl, uint8_t *canstat);
void      mcp2515_clear_eflg(mcp2515_t *can);
void      mcp2515_deinit(mcp2515_t *can);
void      mcp2515_set_timing(mcp2515_t *can, uint8_t cnf1, uint8_t c2, uint8_t c3, bool listen_only);
void      mcp2515_set_tp20_dyn_filters(mcp2515_t *can, uint32_t id1, uint32_t id2, bool listen_only);
bool      mcp2515_loopback_selftest(mcp2515_t *can);
