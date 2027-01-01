#include "tp20_kwp.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <stdio.h>
#include <string.h>

static const char *TAG = "tp20_kwp";

float kwp_decode_cell(uint8_t type, uint8_t a, uint8_t b) {
    switch (type) {
        case 0x01: return 0.2f * a * b;                        /* RPM (bench-verified) */
        case 0x05: return 0.1f * a * ((float)b - 100.0f);      /* Temp °C (bench-verified) */
        case 0x07: return 0.01f * a * b;                       /* Speed km/h */
        case 0x10: return (float)b;                            /* Bitfield / flags (raw) */
        case 0x12: return 0.04f * a * b;                       /* mbar abs (bench-verified: 905/420) */
        case 0x14: return 0.01f * a * ((float)b - 128.0f);     /* Signed % trim (bench-verified) */
        case 0x15: return 0.001f * a * b;                      /* Voltage V (bench: 12.22V / 1.87V) */
        case 0x16: return 0.001f * a * b;                      /* ms injection timing */
        case 0x17: return (float)a * (float)b / 256.0f;        /* % throttle / duty (bench: 99.6%) */
        case 0x19: return (256.0f * a + b) / 180.0f;           /* g/s MAF (1/36 g/s = 0.1 kg/h per 5 LSB; VCDS-verified) */
        case 0x1B: return 0.01f * a * ((float)b - 128.0f);     /* Ign timing deg BTDC (0.75°/LSB verified) */
        case 0x1F: return (float)a * (float)b / 2560.0f;       /* Lambda (bench 031: 1.000) */
        case 0x21: return (a != 0) ? (100.0f * b / a) : 0.0f;  /* % Load / N75 (bench-verified) */
        case 0x22: return 0.01f * a * ((float)b - 128.0f);     /* Knock retard deg KW */
        case 0x25: return (float)b;                            /* Enum / status byte */
        case 0x34: return 0.02f * a * b;                       /* Torque Nm / factor */
        case 0x36: return (float)b;                            /* Counter (e.g. misfires) */
        case 0x42: return 0.001f * a * b;                      /* O2 sensor voltage V (bench: 0.76V) */
        case 0x53: return 0.01f * (256.0f * a + b);            /* HPFP rail pressure bar (VCDS G230-verified) */
        case 0x60: return 0.1f * a * b;                        /* mbar abs (bench-verified: 2680) */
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

static tp20_res_t tp20_kwp_transact_ex(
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
    if (req_len + 2 > sizeof(pkt)) return TP20_RES_LINK_ERR;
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
        if (!send_frame_wait(can, &f)) return TP20_RES_LINK_ERR;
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
            uint8_t buf[224];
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
                    if (rx.data[0] == 0xA3) {
                        /* ECU sends A3 Connection Test every ~1.0 s — MUST reply A1 or ECU closes channel after ~7 s! */
                        can_frame_t ka_rep = {
                            .id = s->ecu_rx_id,
                            .dlc = 6,
                            .data = { 0xA1, 0x0F, 0x8A, 0xFF, 0x32, 0xFF },
                        };
                        send_frame_wait(can, &ka_rep);
                    } else if (rx.data[0] == 0xA8) {
                        ESP_LOGW(TAG, "TP20 ECU sent A8 disconnect");
                        return TP20_RES_LINK_ERR;
                    }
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
                            return TP20_RES_UNSUP;
                        }
                        uint16_t klen = (uint16_t)((buf[0] << 8) | buf[1]);
                        if (blen < 2 + klen || klen > resp_cap) {
                            ESP_LOGW(TAG, "req 0x%02X len mismatch blen=%u klen=%u cap=%u", req[0], blen, klen, resp_cap);
                            return TP20_RES_UNSUP;
                        }
                        memcpy(resp, &buf[2], klen);
                        *resp_len_out = klen;
                        return TP20_RES_OK;
                    }
                    if (op == 0x3) {
                        tp20_send_ack(can, s, s->rx_seq);
                    }
                }
            }
            uint8_t ef = 0, tc = 0, rc = 0, tx0 = 0, cs = 0;
            mcp2515_read_errors(can, &ef, &tc, &rc, &tx0, &cs);
            ESP_LOGW(TAG, "req 0x%02X arg=0x%02X timeout: ack=%d started=%d blen=%u tx_seq=%u rx_seq=%u eflg=%02X tec=%u rec=%u age=%llums",
                     req[0], req_len > 1 ? req[1] : 0, got_ack, started_resp, blen,
                     s->tx_seq, s->rx_seq, ef, tc, rc,
                     (unsigned long long)((esp_timer_get_time() - s->last_rx_us) / 1000ULL));
            return got_ack ? TP20_RES_UNSUP : TP20_RES_LINK_ERR;
        }
    }
    return TP20_RES_LINK_ERR;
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
    return tp20_kwp_transact_ex(can, s, req, req_len, resp, resp_cap, resp_len_out, timeout_ms) == TP20_RES_OK;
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

void tp20_close(mcp2515_t *can, tp20_session_t *s) {
    if (!can || !s) return;
    if (s->connected && s->ecu_rx_id != 0) {
        can_frame_t disc = { .id = s->ecu_rx_id, .dlc = 1, .data = { 0xA8 } };
        mcp2515_send_frame(can, &disc);
        can_frame_t rx;
        wait_rx_id(can, s->tester_rx_id, &rx, 40);
    }
    memset(s, 0, sizeof(*s));
}

static bool tp20_open_module(
    mcp2515_t *can,
    tp20_session_t *s,
    uint8_t dest_addr,
    uint32_t setup_timeout_ms,
    uint32_t param_timeout_ms
) {
    memset(s, 0, sizeof(*s));

    /* Drain any stale RX frames */
    can_frame_t dummy;
    for (int i = 0; i < 8 && mcp2515_read_frame(can, &dummy); i++) {}

    /* Step 1: Open TP 2.0 channel to requested module (0x01=Engine, 0x17=Instruments) */
    can_frame_t open_req = {
        .id = 0x200,
        .dlc = 7,
        .data = { dest_addr, 0xC0, 0x00, 0x10, 0x00, 0x03, 0x01 },
    };
    if (mcp2515_send_frame(can, &open_req) != ESP_OK) return false;

    can_frame_t setup_rx;
    if (!wait_rx_id(can, 0x201, &setup_rx, setup_timeout_ms) || setup_rx.dlc < 7 || setup_rx.data[1] != 0xD0) {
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
    if (!wait_rx_id(can, s->tester_rx_id, &param_rx, param_timeout_ms) || param_rx.dlc < 1 || param_rx.data[0] != 0xA1) {
        return false;
    }

    s->connected = true;
    s->last_rx_us = esp_timer_get_time();
    return true;
}

bool tp20_read_cluster_info(
    mcp2515_t *can,
    float *odo_km_out,
    float *fuel_l_out,
    float *fuel_ohm_out,
    char *raw_out,
    size_t raw_cap
) {
    if (odo_km_out)   *odo_km_out = 0.0f;
    if (fuel_l_out)   *fuel_l_out = 0.0f;
    if (fuel_ohm_out) *fuel_ohm_out = 0.0f;
    if (raw_out && raw_cap > 0) raw_out[0] = '\0';

    tp20_session_t cs;
    /* Short bounded timeout (400 ms setup) so bench without cluster still connects 01-Engine fast */
    if (!tp20_open_module(can, &cs, 0x17, 400, 300)) {
        ESP_LOGI(TAG, "17-Instruments not responding (bench/timeout)");
        return false;
    }

    /* Try VAG KWP2000 session 0x89; fall back quickly to 0x81 if cluster rejects 0x89 */
    uint8_t resp[64];
    uint16_t rlen = 0;
    const uint8_t s89[2] = { 0x10, 0x89 };
    const uint8_t s81[2] = { 0x10, 0x81 };
    bool sess_ok = tp20_kwp_transact_ex(can, &cs, s89, 2, resp, sizeof(resp), &rlen, 220) == TP20_RES_OK &&
                   rlen >= 2 && resp[0] == 0x50;
    if (!sess_ok) {
        sess_ok = tp20_kwp_transact_ex(can, &cs, s81, 2, resp, sizeof(resp), &rlen, 200) == TP20_RES_OK &&
                  rlen >= 2 && resp[0] == 0x50;
    }
    if (!sess_ok) {
        ESP_LOGW(TAG, "17-Instruments KWP session rejected (rlen=%u r0=0x%02X)", rlen, rlen ? resp[0] : 0);
        tp20_close(can, &cs);
        return false;
    }

    /* Read Group 002 (Odometer, Fuel Volume, Fuel Sender Ohm, Status/Temp) */
    const uint8_t g2[2] = { 0x21, 0x02 };
    tp20_res_t res = tp20_kwp_transact_ex(can, &cs, g2, 2, resp, sizeof(resp), &rlen, 250);
    tp20_close(can, &cs);

    if (res != TP20_RES_OK || rlen < 5 || resp[0] != 0x61 || resp[1] != 0x02) {
        ESP_LOGW(TAG, "17-Instruments G002 read failed (res=%d rlen=%u r0=0x%02X)",
                 (int)res, rlen, rlen ? resp[0] : 0);
        return false;
    }

    uint8_t n = (uint8_t)((rlen - 2) / 3);
    if (n > 4) n = 4;
    float vals[4] = { 0 };
    uint8_t types[4] = { 0 }, a_b[4] = { 0 }, b_b[4] = { 0 };
    for (uint8_t i = 0; i < n; i++) {
        types[i] = resp[2 + i * 3];
        a_b[i]   = resp[2 + i * 3 + 1];
        b_b[i]   = resp[2 + i * 3 + 2];
        vals[i]  = kwp_decode_cell(types[i], a_b[i], b_b[i]);
    }

    /* Log exact raw triplets so cluster cell formulas can be verified in-car */
    ESP_LOGI(TAG, "17-Instruments G002 (%u cells): [0x%02X:%u,%u=%.1f] [0x%02X:%u,%u=%.1f] [0x%02X:%u,%u=%.1f] [0x%02X:%u,%u=%.1f]",
             n,
             types[0], a_b[0], b_b[0], vals[0],
             types[1], a_b[1], b_b[1], vals[1],
             types[2], a_b[2], b_b[2], vals[2],
             types[3], a_b[3], b_b[3], vals[3]);

    if (raw_out && raw_cap > 0) {
        int off = 0;
        for (uint8_t i = 0; i < n && (size_t)off < raw_cap; i++) {
            off += snprintf(raw_out + off, raw_cap - (size_t)off, "%s%02X:%02X%02X",
                            i ? ";" : "", types[i], a_b[i], b_b[i]);
        }
    }
    if (odo_km_out && n >= 1)   *odo_km_out = vals[0];
    if (fuel_l_out && n >= 2)   *fuel_l_out = vals[1];
    if (fuel_ohm_out && n >= 3) *fuel_ohm_out = vals[2];
    return true;
}

bool tp20_open_engine(mcp2515_t *can, tp20_session_t *s, bool enable_turbo) {
    if (!tp20_open_module(can, s, 0x01, 250, 250)) {
        return false;
    }

    /* Step 3: StartDiagnosticSession 0x89 */
    const uint8_t sess_req[2] = { 0x10, 0x89 };
    uint8_t resp[32];
    uint16_t rlen = 0;
    if (!tp20_kwp_transact(can, s, sess_req, 2, resp, sizeof(resp), &rlen, 400) ||
        rlen < 2 || resp[0] != 0x50 || resp[1] != 0x89) {
        ESP_LOGW(TAG, "KWP 10 89 failed (rlen=%u r0=0x%02X)", rlen, rlen ? resp[0] : 0);
        tp20_close(can, s);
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

tp20_res_t tp20_read_group_ex(mcp2515_t *can, tp20_session_t *s, uint8_t group, kwp_group_reply_t *out) {
    if (!s->connected) return TP20_RES_LINK_ERR;
    memset(out, 0, sizeof(*out));
    const uint8_t req[2] = { 0x21, group };
    uint8_t resp[64];
    uint16_t rlen = 0;
    tp20_res_t res = tp20_kwp_transact_ex(can, s, req, 2, resp, sizeof(resp), &rlen, 300);
    if (res != TP20_RES_OK) {
        return res;
    }
    if (rlen >= 3 && resp[0] == 0x7F && resp[1] == 0x21) {
        ESP_LOGW(TAG, "group %03u unsupported (NRC=0x%02X)", group, resp[2]);
        return TP20_RES_UNSUP;
    }
    if (rlen < 5 || resp[0] != 0x61 || resp[1] != group) {
        ESP_LOGW(TAG, "group 0x%02X bad reply rlen=%u r0=0x%02X r1=0x%02X",
                 group, rlen, rlen > 0 ? resp[0] : 0, rlen > 1 ? resp[1] : 0);
        return TP20_RES_UNSUP;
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
    return TP20_RES_OK;
}

bool tp20_read_group(mcp2515_t *can, tp20_session_t *s, uint8_t group, kwp_group_reply_t *out) {
    return tp20_read_group_ex(can, s, group, out) == TP20_RES_OK;
}

void kwp_format_dtc(uint16_t code, char out[8]) {
    static const char PFX[4] = { 'P', 'C', 'B', 'U' };
    char p = PFX[(code >> 14) & 0x03];
    uint16_t rest = (uint16_t)(code & 0x3FFF);
    snprintf(out, 8, "%c%04X", p, rest);
}

bool tp20_read_dtcs(mcp2515_t *can, tp20_session_t *s, app_dtc_t *out, uint8_t max_out, uint8_t *count_out) {
    if (!s->connected || !out || !count_out) return false;
    *count_out = 0;

    static const uint8_t REQS[2][4] = {
        { 0x18, 0x02, 0xFF, 0x00 }, /* VAG MED9.1 standard: identified DTCs by status */
        { 0x18, 0x00, 0xFF, 0x00 }, /* Fallback: all DTCs */
    };
    uint8_t resp[192];
    uint16_t rlen = 0;

    for (int attempt = 0; attempt < 2; attempt++) {
        if (!tp20_kwp_transact(can, s, REQS[attempt], 4, resp, sizeof(resp), &rlen, 600)) {
            continue;
        }
        if (rlen >= 2 && resp[0] == 0x58) {
            uint8_t n = resp[1];
            uint8_t avail = (rlen > 2) ? (uint8_t)((rlen - 2) / 3) : 0;
            if (n > avail) n = avail;
            if (n > max_out) n = max_out;
            for (uint8_t i = 0; i < n; i++) {
                out[i].code   = (uint16_t)(((uint16_t)resp[2 + i * 3] << 8) | resp[2 + i * 3 + 1]);
                out[i].status = resp[2 + i * 3 + 2];
            }
            *count_out = n;
            ESP_LOGI(TAG, "DTC read (mode 0x%02X): %u codes", REQS[attempt][1], n);
            return true;
        }
        if (rlen >= 3 && resp[0] == 0x7F && resp[1] == 0x18) {
            ESP_LOGW(TAG, "DTC mode 0x%02X negative reply NRC=0x%02X", REQS[attempt][1], resp[2]);
            continue;
        }
        ESP_LOGW(TAG, "DTC unexpected reply rlen=%u r0=0x%02X", rlen, rlen ? resp[0] : 0);
    }
    return false;
}

bool tp20_clear_dtcs(mcp2515_t *can, tp20_session_t *s) {
    if (!s->connected) return false;
    const uint8_t req[3] = { 0x14, 0xFF, 0x00 };
    uint8_t resp[32];
    uint16_t rlen = 0;
    if (!tp20_kwp_transact(can, s, req, 3, resp, sizeof(resp), &rlen, 600)) {
        return false;
    }
    bool ok = (rlen >= 1 && resp[0] == 0x54);
    ESP_LOGI(TAG, "DTC clear: ok=%d rlen=%u r0=0x%02X", ok ? 1 : 0, rlen, rlen ? resp[0] : 0);
    return ok;
}
