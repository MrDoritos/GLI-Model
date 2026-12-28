#pragma once

#include "mcp2515.h"
#include <stdbool.h>
#include <stdint.h>

typedef struct {
    bool     connected;
    bool     turbo_active;
    uint32_t ecu_rx_id;     /* Tester -> ECU (typically 0x740) */
    uint32_t tester_rx_id;  /* ECU -> Tester (typically 0x300) */
    uint8_t  tx_seq;
    uint8_t  rx_seq;
    uint64_t last_rx_us;
} tp20_session_t;

typedef struct {
    uint8_t type;
    uint8_t a;
    uint8_t b;
    float   value;
} kwp_cell_t;

typedef struct {
    uint8_t    group;
    uint8_t    cell_count;
    kwp_cell_t cells[8];
} kwp_group_reply_t;

/* Opens 01-Engine (app=0x01) TP 2.0 channel, starts KWP session 0x89, and enables Turbo (0x83 0x03). */
bool tp20_open_engine(mcp2515_t *can, tp20_session_t *s, bool enable_turbo);

/* Sends KWP2000 0x21 <group> and receives/decodes the full multi-frame 0x61 <group> reply. */
bool tp20_read_group(mcp2515_t *can, tp20_session_t *s, uint8_t group, kwp_group_reply_t *out);

/* Sends A3 keep-alive ping and waits for A1 reply. */
bool tp20_keepalive(mcp2515_t *can, tp20_session_t *s);

/* Decodes a single 3-byte VW KWP2000 cell triplet using MED9.1 bench-verified formulas. */
float kwp_decode_cell(uint8_t type, uint8_t a, uint8_t b);
