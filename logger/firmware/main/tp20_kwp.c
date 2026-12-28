#include "tp20_kwp.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <string.h>

static const char *TAG = "tp20_kwp";

float kwp_decode_cell(uint8_t type, uint8_t a, uint8_t b) {
    switch (type) {
        case 0x01: return 0.2f * a * b;                  /* RPM (verified) */
        case 0x05: return 0.1f * a * ((float)b - 100.0f);/* Temp °C (bench-verified: -48.0°C) */
        case 0x12: return 0.04f * a * b;                 /* mbar abs (bench-verified: 420.0 mbar) */
        case 0x14: return 0.01f * a * ((float)b - 128.0f);/* Signed % */
        case 0x16: return 0.001f * a * b;                /* ms injection timing */
        case 0x19: return 0.01f * a * b;                 /* g/s MAF (confirm non-zero in car) */
        case 0x21: return (a != 0) ? (100.0f * b / a) : 0.0f; /* % Load/N75 (2-pt verified!) */
        case 0x60: return 0.1f * a * b;                  /* mbar abs (bench-verified: 2680.0 mbar) */
        default:   return (float)b;
    }
}

static bool wait_rx_id(mcp2515_t *can, uint32_t expected_id, can_frame_t *out, uint32_t timeout_ms) {
    uint64_t deadline = esp_timer_get_time() + (uint64_t)timeout_ms * 1000ULL;
    while (esp_timer_get_time() < deadline) {
        can_frame_t f;
        if (mcp2515_read_frame(can, &f)) {
            if (f.id == expected_id) {
                *out = f;
                return true;
            }
        } else {
            vTaskDelay(pdMS_TO_TICKS(1));
        }
    }
    return false;
}

static bool send_frame_wait(mcp2515_t *can, const can_frame_t *f) {
    for (int i = 0; i < 20; i++) {
        if (mcp2515_send_frame(can, f) == ESP_OK) return true;
        vTaskDelay(pdMS_TO_TICKS(1));
    }
    return false;
}

static bool tp20_send_ack(mcp2515_t *can, tp20_session_t *s, uint8_t next_seq) {
    can_frame_t ack = {
        .id = s->ecu_rx_id,
        .dlc = 1,
        .data = { (uint8_t)(0xB0 | (next_seq & 0x0F)) },
    };
    return send_frame_wait(can, &ack);
}

static bool tp20_kwp_transact(
    mcp2515_t *can,
    tp20_session_t *s,
    const uint8_t *req,
    uint16_t req_len,
    uint8_t *resp,
    uint16_t resp_cap,
    uint16_t *resp_len_out,
    uint32_t timeout_ms
) {
    /* Build length-prefixed KWP payload: [len_hi, len_lo, req...] */
    uint8_t pkt[32];
    if (req_len + 2 > sizeof(pkt)) return false;
    pkt[0] = (uint8_t)(req_len >> 8);
    pkt[1] = (uint8_t)(req_len & 0xFF);
    memcpy(&pkt[2], req, req_len);
    uint16_t total = (uint16_t)(req_len + 2);

    /* Send in 7-byte TP 2.0 chunks (0x2x more, 0x1x last+ACK) */
    uint16_t off = 0;
    while (off < total) {
        uint16_t rem = (uint16_t)(total - off);
        uint8_t chunk = rem > 7 ? 7 : (uint8_t)rem;
        bool is_last = (off + chunk >= total);
        uint8_t hdr = (uint8_t)((is_last ? 0x10 : 0x20) | (s->tx_seq & 0x0F));

        can_frame_t f = { .id = s->ecu_rx_id, .dlc = (uint8_t)(1 + chunk) };
        f.data[0] = hdr;
        memcpy(&f.data[1], &pkt[off], chunk);
        if (!send_frame_wait(can, &f)) return false;
        s->tx_seq = (uint8_t)((s->tx_seq + 1) & 0x0F);
        off += chunk;
        if (!is_last) {
            vTaskDelay(pdMS_TO_TICKS(5));
            continue;
        }

        /* Wait for ECU ACK after final frame (or every chunk) */
        if (is_last) {
            can_frame_t rx;
            uint64_t deadline = esp_timer_get_time() + (uint64_t)timeout_ms * 1000ULL;
            bool got_ack = false;
            bool started_resp = false;
            uint8_t buf[96];
            uint16_t blen = 0;

            while (esp_timer_get_time() < deadline) {
                if (!mcp2515_read_frame(can, &rx)) {
                    vTaskDelay(pdMS_TO_TICKS(1));
                    continue;
                }
                if (rx.id != s->tester_rx_id || rx.dlc < 1) continue;
                s->last_rx_us = esp_timer_get_time();

                uint8_t op = rx.data[0] >> 4;
                uint8_t seq = rx.data[0] & 0x0F;
                if (op == 0xB) {
                    got_ack = true;
                    continue;
                }
                if (op == 0xA) {
                    /* Keep-alive/timing response — ignore during transact */
                    continue;
                }
                if (op == 0x1 || op == 0x2 || op == 0x3) {
                    started_resp = true;
                    s->rx_seq = (uint8_t)((seq + 1) & 0x0F);
                    uint8_t n = rx.dlc > 1 ? (uint8_t)(rx.dlc - 1) : 0;
                    if (blen + n <= sizeof(buf)) {
                        memcpy(&buf[blen], &rx.data[1], n);
                        blen += n;
                    }
                    if (op == 0x1) {
                        tp20_send_ack(can, s, s->rx_seq);
                        if (blen < 2) {
                            ESP_LOGW(TAG, "req 0x%02X short blen=%u", req[0], blen);
                            return false;
                        }
                        uint16_t klen = (uint16_t)((buf[0] << 8) | buf[1]);
                        if (blen < 2 + klen || klen > resp_cap) {
                            ESP_LOGW(TAG, "req 0x%02X len mismatch blen=%u klen=%u cap=%u", req[0], blen, klen, resp_cap);
                            return false;
                        }
                        memcpy(resp, &buf[2], klen);
                        *resp_len_out = klen;
                        return true;
                    }
                    if (op == 0x3) {
                        tp20_send_ack(can, s, s->rx_seq);
                    }
                }
            }
            ESP_LOGW(TAG, "req 0x%02X timeout: ack=%d started=%d blen=%u", req[0], got_ack, started_resp, blen);
            return false;
        }
    }
    return false;
}

bool tp20_keepalive(mcp2515_t *can, tp20_session_t *s) {
    if (!s->connected) return false;
    can_frame_t ping = { .id = s->ecu_rx_id, .dlc = 1, .data = { 0xA3 } };
    if (mcp2515_send_frame(can, &ping) != ESP_OK) return false;
    can_frame_t rx;
    if (wait_rx_id(can, s->tester_rx_id, &rx, 150) && rx.dlc >= 1 && rx.data[0] == 0xA1) {
        s->last_rx_us = esp_timer_get_time();
        return true;
    }
    return false;
}

bool tp20_open_engine(mcp2515_t *can, tp20_session_t *s, bool enable_turbo) {
    memset(s, 0, sizeof(*s));

    /* Drain any stale RX frames */
    can_frame_t dummy;
    for (int i = 0; i < 8 && mcp2515_read_frame(can, &dummy); i++) {}

    /* Step 1: Open channel to 01-Engine (exact captured VCDS frame) */
    can_frame_t open_req = {
        .id = 0x200,
        .dlc = 7,
        .data = { 0x01, 0xC0, 0x00, 0x10, 0x00, 0x03, 0x01 },
    };
    if (mcp2515_send_frame(can, &open_req) != ESP_OK) return false;

    can_frame_t setup_rx;
    if (!wait_rx_id(can, 0x201, &setup_rx, 250) || setup_rx.dlc < 7 || setup_rx.data[1] != 0xD0) {
        return false;
    }

    s->tester_rx_id = (uint32_t)setup_rx.data[2] | ((uint32_t)(setup_rx.data[3] & 0x07) << 8);
    s->ecu_rx_id    = (uint32_t)setup_rx.data[4] | ((uint32_t)(setup_rx.data[5] & 0x07) << 8);
    if (s->tester_rx_id == 0 || s->ecu_rx_id == 0) return false;

    /* Lock MCP2515 RXB1 hardware filter strictly onto dynamic tester_rx_id (NORMAL mode!) */
    mcp2515_set_tp20_dyn_filters(can, s->tester_rx_id, s->tester_rx_id, false);

    /* Step 2: Negotiate TP 2.0 channel parameters (exact captured VCDS frame) */
    can_frame_t param_tx = {
        .id = s->ecu_rx_id,
        .dlc = 6,
        .data = { 0xA0, 0x0F, 0x8A, 0xFF, 0x32, 0xFF },
    };
    if (mcp2515_send_frame(can, &param_tx) != ESP_OK) return false;

    can_frame_t param_rx;
    if (!wait_rx_id(can, s->tester_rx_id, &param_rx, 250) || param_rx.dlc < 1 || param_rx.data[0] != 0xA1) {
        return false;
    }

    s->connected = true;
    s->last_rx_us = esp_timer_get_time();

    /* Step 3: StartDiagnosticSession 0x89 */
    const uint8_t sess_req[2] = { 0x10, 0x89 };
    uint8_t resp[32];
    uint16_t rlen = 0;
    if (!tp20_kwp_transact(can, s, sess_req, 2, resp, sizeof(resp), &rlen, 400) ||
        rlen < 2 || resp[0] != 0x50 || resp[1] != 0x89) {
        ESP_LOGW(TAG, "KWP 10 89 failed (rlen=%u r0=0x%02X)", rlen, rlen ? resp[0] : 0);
        s->connected = false;
        return false;
    }

    /* Step 4: Enable VCDS Turbo Mode (AccessTimingParameter -> 2.0x faster polling!) */
    if (enable_turbo) {
        const uint8_t t_read[2] = { 0x83, 0x00 };
        bool ok_r = tp20_kwp_transact(can, s, t_read, 2, resp, sizeof(resp), &rlen, 300);
        ESP_LOGI(TAG, "Turbo read: ok=%d rlen=%u r0=0x%02X", ok_r, rlen, rlen ? resp[0] : 0);
        if (ok_r && rlen >= 2 && resp[0] == 0xC3) {
            const uint8_t t_set[7] = { 0x83, 0x03, 0x00, 0xFF, 0x00, 0xFF, 0x00 };
            bool ok_s = tp20_kwp_transact(can, s, t_set, 7, resp, sizeof(resp), &rlen, 300);
            ESP_LOGI(TAG, "Turbo set : ok=%d rlen=%u r0=0x%02X", ok_s, rlen, rlen ? resp[0] : 0);
            if (ok_s && rlen >= 2 && resp[0] == 0xC3) {
                s->turbo_active = true;
            }
        }
    }

    ESP_LOGI(TAG, "TP20 connected: tester_rx=0x%03lX ecu_rx=0x%03lX session=0x89 turbo=%d",
             (unsigned long)s->tester_rx_id, (unsigned long)s->ecu_rx_id, s->turbo_active ? 1 : 0);
    return true;
}

bool tp20_read_group(mcp2515_t *can, tp20_session_t *s, uint8_t group, kwp_group_reply_t *out) {
    if (!s->connected) return false;
    memset(out, 0, sizeof(*out));
    const uint8_t req[2] = { 0x21, group };
    uint8_t resp[64];
    uint16_t rlen = 0;
    if (!tp20_kwp_transact(can, s, req, 2, resp, sizeof(resp), &rlen, 300)) {
        return false;
    }
    if (rlen < 5 || resp[0] != 0x61 || resp[1] != group) {
        ESP_LOGW(TAG, "group 0x%02X bad reply rlen=%u r0=0x%02X r1=0x%02X",
                 group, rlen, rlen > 0 ? resp[0] : 0, rlen > 1 ? resp[1] : 0);
        return false;
    }
    out->group = group;
    uint16_t body = (uint16_t)(rlen - 2);
    uint8_t n = (uint8_t)(body / 3);
    if (n > 8) n = 8;
    out->cell_count = n;
    for (uint8_t i = 0; i < n; i++) {
        uint8_t t = resp[2 + i * 3];
        uint8_t a = resp[2 + i * 3 + 1];
        uint8_t b = resp[2 + i * 3 + 2];
        out->cells[i].type = t;
        out->cells[i].a = a;
        out->cells[i].b = b;
        out->cells[i].value = kwp_decode_cell(t, a, b);
    }
    return true;
}
