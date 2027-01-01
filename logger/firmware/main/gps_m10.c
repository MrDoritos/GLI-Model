#include "gps_m10.h"
#include "app_state.h"
#include "board_config.h"
#include "driver/gpio.h"
#include "driver/uart.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <stdio.h>
#include <string.h>

static const char *TAG = "gps_m10";

#if GPS_ENABLED

/* ---- 1 PPS Hardware Timestamp ISR (GPIO42, high-Z falling edge — active-LOW pulse) ---- */
static portMUX_TYPE s_pps_mux = portMUX_INITIALIZER_UNLOCKED;
static volatile uint64_t s_pps_last_us = 0;
static volatile uint32_t s_pps_period_us = 0;
static volatile uint32_t s_pps_count = 0;
static volatile bool     s_pps_pending = false;

static void IRAM_ATTR gps_pps_isr(void *arg) {
    (void)arg;
    uint64_t t_us = (uint64_t)esp_timer_get_time();
    portENTER_CRITICAL_ISR(&s_pps_mux);
    uint64_t prev = s_pps_last_us;
    uint64_t dt = (prev > 0 && t_us > prev) ? (t_us - prev) : 0;
    if (prev == 0 || dt >= 200000ULL) { /* reject <200 ms bounce/glitches */
        s_pps_last_us = t_us;
        s_pps_period_us = (dt > 0 && dt < 10000000ULL) ? (uint32_t)dt : 0;
        s_pps_count++;
        s_pps_pending = true;
    }
    portEXIT_CRITICAL_ISR(&s_pps_mux);
}

/* UBX protocol framing */
static void ubx_send(const uint8_t cls, const uint8_t id, const uint8_t *payload, uint16_t len) {
    uint8_t hdr[6] = { 0xB5, 0x62, cls, id, (uint8_t)(len & 0xFF), (uint8_t)(len >> 8) };
    uint8_t ck_a = 0, ck_b = 0;
    for (int i = 2; i < 6; i++) { ck_a += hdr[i]; ck_b += ck_a; }
    for (uint16_t i = 0; i < len; i++) { ck_a += payload[i]; ck_b += ck_a; }
    uint8_t ftr[2] = { ck_a, ck_b };
    uart_write_bytes(GPS_UART_PORT, hdr, sizeof(hdr));
    if (len > 0 && payload) uart_write_bytes(GPS_UART_PORT, payload, len);
    uart_write_bytes(GPS_UART_PORT, ftr, sizeof(ftr));
}

/* Append a key-value entry into a UBX-CFG-VALSET payload buffer */
static size_t kv_u1(uint8_t *buf, size_t off, uint32_t key, uint8_t val) {
    buf[off++] = (uint8_t)(key & 0xFF);
    buf[off++] = (uint8_t)((key >> 8) & 0xFF);
    buf[off++] = (uint8_t)((key >> 16) & 0xFF);
    buf[off++] = (uint8_t)((key >> 24) & 0xFF);
    buf[off++] = val;
    return off;
}

static size_t kv_u2(uint8_t *buf, size_t off, uint32_t key, uint16_t val) {
    buf[off++] = (uint8_t)(key & 0xFF);
    buf[off++] = (uint8_t)((key >> 8) & 0xFF);
    buf[off++] = (uint8_t)((key >> 16) & 0xFF);
    buf[off++] = (uint8_t)((key >> 24) & 0xFF);
    buf[off++] = (uint8_t)(val & 0xFF);
    buf[off++] = (uint8_t)(val >> 8);
    return off;
}

static size_t kv_u4(uint8_t *buf, size_t off, uint32_t key, uint32_t val) {
    buf[off++] = (uint8_t)(key & 0xFF);
    buf[off++] = (uint8_t)((key >> 8) & 0xFF);
    buf[off++] = (uint8_t)((key >> 16) & 0xFF);
    buf[off++] = (uint8_t)((key >> 24) & 0xFF);
    buf[off++] = (uint8_t)(val & 0xFF);
    buf[off++] = (uint8_t)((val >> 8) & 0xFF);
    buf[off++] = (uint8_t)((val >> 16) & 0xFF);
    buf[off++] = (uint8_t)((val >> 24) & 0xFF);
    return off;
}

/* Configure SEQuRE M10-25Q for Automotive mode, 10 Hz UBX-NAV-PVT on UART1, NMEA off */
static void m10_send_config(uint32_t target_baud, bool switch_baud_only) {
    uint8_t p[96];
    size_t off = 0;
    p[off++] = 0x00; /* version 0 */
    p[off++] = 0x03; /* layers: RAM (bit 0) + BBR (bit 1) */
    p[off++] = 0x00;
    p[off++] = 0x00;

    if (switch_baud_only) {
        off = kv_u4(p, off, 0x40520001u, target_baud); /* CFG-UART1-BAUDRATE */
    } else {
        off = kv_u2(p, off, 0x30210001u, (uint16_t)(1000 / GPS_RATE_HZ)); /* CFG-RATE-MEAS = 100 ms */
        off = kv_u2(p, off, 0x30210002u, 1);                              /* CFG-RATE-NAV = 1 */
        off = kv_u1(p, off, 0x20110021u, 4);                              /* CFG-NAVSPG-DYNMODEL = Automotive */
        off = kv_u1(p, off, 0x20910007u, 1);                              /* CFG-MSGOUT-UBX_NAV_PVT_UART1 = 1 */
        /* Turn off noisy NMEA sentences on UART1 */
        off = kv_u1(p, off, 0x209100BBu, 0); /* GGA */
        off = kv_u1(p, off, 0x209100CAu, 0); /* GLL */
        off = kv_u1(p, off, 0x209100C0u, 0); /* GSA */
        off = kv_u1(p, off, 0x209100C5u, 0); /* GSV */
        off = kv_u1(p, off, 0x209100ACu, 0); /* RMC */
        off = kv_u1(p, off, 0x209100B1u, 0); /* VTG */
    }
    ubx_send(0x06, 0x8A, p, (uint16_t)off);
}

/* Explicitly enable GPS + Galileo + BeiDou + GLONASS + SBAS (max 4 primary GNSS on u-blox M10)
 * in its own VALSET packet so we see a dedicated ACK/NAK without affecting rate/PVT config. */
static void m10_enable_constellations(void) {
    uint8_t p[96];
    size_t off = 0;
    p[off++] = 0x00; /* version 0 */
    p[off++] = 0x03; /* layers: RAM + BBR */
    p[off++] = 0x00;
    p[off++] = 0x00;
    off = kv_u1(p, off, 0x1031001Fu, 1); /* CFG-SIGNAL-GPS_ENA */
    off = kv_u1(p, off, 0x10310001u, 1); /* CFG-SIGNAL-GPS_L1CA_ENA */
    off = kv_u1(p, off, 0x10310020u, 1); /* CFG-SIGNAL-SBAS_ENA */
    off = kv_u1(p, off, 0x10310005u, 1); /* CFG-SIGNAL-SBAS_L1CA_ENA */
    off = kv_u1(p, off, 0x10310021u, 1); /* CFG-SIGNAL-GAL_ENA */
    off = kv_u1(p, off, 0x10310007u, 1); /* CFG-SIGNAL-GAL_E1_ENA */
    off = kv_u1(p, off, 0x10310022u, 1); /* CFG-SIGNAL-BDS_ENA */
    off = kv_u1(p, off, 0x1031000Du, 1); /* CFG-SIGNAL-BDS_B1_ENA */
    off = kv_u1(p, off, 0x10310025u, 1); /* CFG-SIGNAL-GLO_ENA */
    off = kv_u1(p, off, 0x10310018u, 1); /* CFG-SIGNAL-GLO_L1_ENA */
    off = kv_u1(p, off, 0x10310024u, 0); /* CFG-SIGNAL-QZSS_ENA = off (not overhead in NA) */
    ubx_send(0x06, 0x8A, p, (uint16_t)off);
}

/* Enable AssistNow Autonomous (CFG-ANA-ENABLE = 0x10230001) in its own VALSET so we see
 * an unambiguous ACK/NAK without risking any other configuration keys. */
static void m10_enable_ana(void) {
    uint8_t p[16];
    size_t off = 0;
    p[off++] = 0x00; /* version 0 */
    p[off++] = 0x03; /* layers: RAM + BBR */
    p[off++] = 0x00;
    p[off++] = 0x00;
    off = kv_u1(p, off, 0x10230001u, 1); /* CFG-ANA-ENABLE */
    ubx_send(0x06, 0x8A, p, (uint16_t)off);
}

static uint16_t read_u16_le(const uint8_t *p) {
    return (uint16_t)p[0] | ((uint16_t)p[1] << 8);
}

static uint32_t read_u32_le(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static int32_t read_i32_le(const uint8_t *p) {
    return (int32_t)read_u32_le(p);
}

typedef enum {
    UBX_SYNC1 = 0,
    UBX_SYNC2,
    UBX_CLS,
    UBX_ID,
    UBX_LEN1,
    UBX_LEN2,
    UBX_PAYLOAD,
    UBX_CKA,
    UBX_CKB,
} ubx_parse_state_t;

typedef struct {
    ubx_parse_state_t st;
    uint8_t  cls;
    uint8_t  id;
    uint16_t len;
    uint16_t idx;
    uint8_t  ck_a;
    uint8_t  ck_b;
    uint8_t  rx_cka;
    uint8_t  payload[640];
} ubx_parser_t;

static bool ubx_feed(ubx_parser_t *up, uint8_t b, uint8_t *out_cls, uint8_t *out_id, uint16_t *out_len) {
    switch (up->st) {
        case UBX_SYNC1:
            if (b == 0xB5) up->st = UBX_SYNC2;
            break;
        case UBX_SYNC2:
            if (b == 0x62) up->st = UBX_CLS;
            else if (b != 0xB5) up->st = UBX_SYNC1;
            break;
        case UBX_CLS:
            up->cls = b; up->ck_a = b; up->ck_b = up->ck_a; up->st = UBX_ID;
            break;
        case UBX_ID:
            up->id = b; up->ck_a += b; up->ck_b += up->ck_a; up->st = UBX_LEN1;
            break;
        case UBX_LEN1:
            up->len = b; up->ck_a += b; up->ck_b += up->ck_a; up->st = UBX_LEN2;
            break;
        case UBX_LEN2:
            up->len |= ((uint16_t)b << 8);
            up->ck_a += b; up->ck_b += up->ck_a;
            up->idx = 0;
            if (up->len > sizeof(up->payload)) {
                up->st = UBX_SYNC1;
            } else if (up->len == 0) {
                up->st = UBX_CKA;
            } else {
                up->st = UBX_PAYLOAD;
            }
            break;
        case UBX_PAYLOAD:
            up->payload[up->idx++] = b;
            up->ck_a += b; up->ck_b += up->ck_a;
            if (up->idx >= up->len) up->st = UBX_CKA;
            break;
        case UBX_CKA:
            up->rx_cka = b;
            up->st = UBX_CKB;
            break;
        case UBX_CKB:
            up->st = UBX_SYNC1;
            if (up->rx_cka == up->ck_a && b == up->ck_b) {
                if (out_cls) *out_cls = up->cls;
                if (out_id)  *out_id  = up->id;
                if (out_len) *out_len = up->len;
                return true;
            }
            break;
    }
    return false;
}

void gps_m10_task(void *arg) {
    (void)arg;

    uart_config_t ucfg = {
        .baud_rate = GPS_BAUD,
        .data_bits = UART_DATA_8_BITS,
        .parity    = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    esp_err_t err = uart_driver_install(GPS_UART_PORT, 1024, 512, 0, NULL, 0);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "uart_driver_install failed: %s", esp_err_to_name(err));
        vTaskDelete(NULL);
        return;
    }
    uart_param_config(GPS_UART_PORT, &ucfg);
    uart_set_pin(GPS_UART_PORT, GPS_TX_GPIO, GPS_RX_GPIO, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);

    ESP_LOGI(TAG, "SEQuRE M10-25Q GPS started on UART1 (TX=GPIO%d -> RX, RX=GPIO%d <- TX)",
             GPS_TX_GPIO, GPS_RX_GPIO);

    /* Reset GPIO42 (MTMS) cleanly to plain high-Z falling-edge input (active-LOW M10 TIMEPULSE) */
    gpio_reset_pin(GPS_PPS_GPIO);
    gpio_config_t pps_io = {
        .pin_bit_mask = (1ULL << GPS_PPS_GPIO),
        .mode = GPIO_MODE_INPUT,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .intr_type = GPIO_INTR_NEGEDGE,
    };
    gpio_config(&pps_io);
    gpio_isr_handler_add(GPS_PPS_GPIO, gps_pps_isr, NULL);
    ESP_LOGI(TAG, "GPS PPS interrupt armed on GPIO%d (falling edge, high-Z, level=%d)",
             GPS_PPS_GPIO, gpio_get_level(GPS_PPS_GPIO));

    app_state_lock();
    app_state_mut()->gps.state = SUBSYS_NO_DATA;
    snprintf(app_state_mut()->gps.detail, 24, "PROBE UART1");
    app_state_unlock();

    static const uint32_t BAUDS[] = { 115200, 9600, 38400 };
    uint32_t baud_idx = 0;
    uint32_t active_baud = GPS_BAUD;
    bool configured = false;
    uint64_t last_rx_us = 0;
    uint64_t last_cfg_us = 0;
    uint64_t last_diag_poll_us = 0;
    uint64_t last_probe_us = esp_timer_get_time();
    uint64_t rate_win_us = last_probe_us;
    uint32_t pvt_count = 0;
    uint32_t byte_count = 0;
    uint8_t  pvt_valid = 0;
    uint16_t pvt_year = 0;
    uint8_t  pvt_mon = 0, pvt_day = 0, pvt_hr = 0, pvt_min = 0, pvt_sec = 0;
    uint32_t pvt_hacc_mm = 0;
    ubx_parser_t up = { 0 };
    uint8_t rxbuf[512];

    while (1) {
        int n = uart_read_bytes(GPS_UART_PORT, rxbuf, sizeof(rxbuf), pdMS_TO_TICKS(25));
        uint64_t now = esp_timer_get_time();

        /* Log any newly captured GPS 1 PPS rising edge with exact ISR microsecond timestamp */
        if (s_pps_pending) {
            uint64_t p_ts = 0;
            uint32_t p_dt = 0, p_cnt = 0;
            portENTER_CRITICAL(&s_pps_mux);
            p_ts = s_pps_last_us;
            p_dt = s_pps_period_us;
            p_cnt = s_pps_count;
            s_pps_pending = false;
            portEXIT_CRITICAL(&s_pps_mux);

            log_record_t prec = {
                .t_us = p_ts,
                .type = REC_PPS,
                .gps_ms = p_dt,
            };
            log_ring_push(&prec);

            app_state_lock();
            telemetry_snapshot_t *pst = app_state_mut();
            pst->gps_pps_count = p_cnt;
            pst->gps_pps_period_us = p_dt;
            pst->gps_pps_last_us = p_ts;
            app_state_unlock();

            if (p_dt > 0) {
                int32_t err_us = (int32_t)p_dt - 1000000;
                ESP_LOGI(TAG, "PPS #%lu: dt=%luus (err=%+ldus)",
                         (unsigned long)p_cnt, (unsigned long)p_dt, (long)err_us);
            } else {
                ESP_LOGI(TAG, "PPS #%lu: edge locked @ %llu us",
                         (unsigned long)p_cnt, (unsigned long long)p_ts);
            }
        }

        if (n > 0) {
            last_rx_us = now;
            byte_count += (uint32_t)n;
            bool saw_nmea = false;
            for (int i = 0; i < n; i++) {
                uint8_t c = rxbuf[i];
                if (c == '$') saw_nmea = true;
                uint8_t cls = 0, id = 0;
                uint16_t plen = 0;
                if (ubx_feed(&up, c, &cls, &id, &plen)) {
                    if (cls == 0x05 && id == 0x01 && plen >= 2) {
                        ESP_LOGI(TAG, "UBX-ACK-ACK for 0x%02X/0x%02X", up.payload[0], up.payload[1]);
                    } else if (cls == 0x05 && id == 0x00 && plen >= 2) {
                        ESP_LOGW(TAG, "UBX-ACK-NAK for 0x%02X/0x%02X", up.payload[0], up.payload[1]);
                    } else if (cls == 0x0A && id == 0x04 && plen >= 40) {
                        /* UBX-MON-VER */
                        char sw[31] = { 0 }, hw[11] = { 0 };
                        memcpy(sw, &up.payload[0], 30);
                        memcpy(hw, &up.payload[30], 10);
                        ESP_LOGI(TAG, "MON-VER: SW='%s' HW='%s' (len=%u)", sw, hw, plen);
                        for (uint16_t off = 40; off + 30 <= plen; off += 30) {
                            char ext[31] = { 0 };
                            memcpy(ext, &up.payload[off], 30);
                            ESP_LOGI(TAG, "MON-VER EXT: '%s'", ext);
                        }
                    } else if (cls == 0x01 && id == 0x35 && plen >= 8) {
                        /* UBX-NAV-SAT */
                        uint8_t nsv = up.payload[5];
                        uint8_t max_sv = (uint8_t)((plen - 8) / 12);
                        if (nsv > max_sv) nsv = max_sv;
                        uint8_t c_gps = 0, c_gal = 0, c_bds = 0, c_glo = 0, c_sbas = 0, c_used = 0;
                        uint8_t c_cno_gt0 = 0, top_cno[4] = { 0 };
                        char top_lbl[4][8] = { "---", "---", "---", "---" };
                        static const char *GNSS[7] = { "G", "S", "E", "C", "I", "Q", "R" };
                        for (uint8_t s = 0; s < nsv; s++) {
                            const uint8_t *e = &up.payload[8 + 12 * s];
                            uint8_t gnss = e[0];
                            uint8_t svid = e[1];
                            uint8_t cno  = e[2];
                            uint32_t fl  = read_u32_le(&e[8]);
                            if (fl & (1u << 3)) c_used++;
                            if (gnss == 0) c_gps++;
                            else if (gnss == 1) c_sbas++;
                            else if (gnss == 2) c_gal++;
                            else if (gnss == 3) c_bds++;
                            else if (gnss == 6) c_glo++;
                            if (cno > 0) {
                                c_cno_gt0++;
                                for (int k = 0; k < 4; k++) {
                                    if (cno > top_cno[k]) {
                                        for (int m = 3; m > k; m--) {
                                            top_cno[m] = top_cno[m - 1];
                                            memcpy(top_lbl[m], top_lbl[m - 1], 8);
                                        }
                                        top_cno[k] = cno;
                                        snprintf(top_lbl[k], 8, "%s%u", gnss < 7 ? GNSS[gnss] : "?", svid);
                                        break;
                                    }
                                }
                            }
                        }
                        app_state_lock();
                        telemetry_snapshot_t *sa = app_state_mut();
                        sa->gps_sat_total = nsv;
                        sa->gps_sat_used  = c_used;
                        sa->gps_sat_gps   = c_gps;
                        sa->gps_sat_gal   = c_gal;
                        sa->gps_sat_bds   = c_bds;
                        sa->gps_sat_glo   = c_glo;
                        for (int k = 0; k < 4; k++) {
                            sa->gps_top_cno[k] = top_cno[k];
                            snprintf(sa->gps_top_lbl[k], sizeof(sa->gps_top_lbl[k]), "%s", top_lbl[k]);
                        }
                        app_state_unlock();
                        ESP_LOGI(TAG, "SAT: total=%u (G:%u E:%u C:%u R:%u S:%u) cno>0=%u used=%u top=[%s:%u %s:%u %s:%u %s:%u dBHz]",
                                 nsv, c_gps, c_gal, c_bds, c_glo, c_sbas, c_cno_gt0, c_used,
                                 top_lbl[0], top_cno[0], top_lbl[1], top_cno[1],
                                 top_lbl[2], top_cno[2], top_lbl[3], top_cno[3]);
                    } else if (cls == 0x01 && id == 0x07 && plen >= 92) {
                        /* UBX-NAV-PVT */
                        uint32_t i_tow   = read_u32_le(&up.payload[0]);
                        pvt_year  = read_u16_le(&up.payload[4]);
                        pvt_mon   = up.payload[6];
                        pvt_day   = up.payload[7];
                        pvt_hr    = up.payload[8];
                        pvt_min   = up.payload[9];
                        pvt_sec   = up.payload[10];
                        pvt_valid = up.payload[11];
                        pvt_hacc_mm = read_u32_le(&up.payload[40]);
                        uint8_t  fix_t   = up.payload[20];
                        uint8_t  num_sv  = up.payload[23];
                        double   lon_deg = (double)read_i32_le(&up.payload[24]) * 1e-7;
                        double   lat_deg = (double)read_i32_le(&up.payload[28]) * 1e-7;
                        float    alt_m   = (float)read_i32_le(&up.payload[36]) * 0.001f;
                        float    spd_kph = (float)read_i32_le(&up.payload[60]) * 0.0036f;
                        float    hdg_deg = (float)read_i32_le(&up.payload[64]) * 1e-5f;
                        pvt_count++;

                        app_state_lock();
                        telemetry_snapshot_t *st = app_state_mut();
                        st->gps_fix_type = fix_t;
                        st->gps_sats = num_sv;
                        st->gps_lat_deg = lat_deg;
                        st->gps_lon_deg = lon_deg;
                        st->gps_alt_m = alt_m;
                        st->gps_speed_kph = spd_kph;
                        st->gps_heading_deg = hdg_deg;
                        st->gps_hacc_m = (float)pvt_hacc_mm * 0.001f;
                        st->gps_itow_ms = i_tow;
                        st->gps_utc_year = pvt_year;
                        st->gps_utc_mon  = pvt_mon;
                        st->gps_utc_day  = pvt_day;
                        st->gps_utc_hr   = pvt_hr;
                        st->gps_utc_min  = pvt_min;
                        st->gps_utc_sec  = pvt_sec;
                        st->gps_utc_valid = pvt_valid;
                        st->gps_last_us = now;
                        if (fix_t >= 2) {
                            st->gps.state = SUBSYS_OK;
                            snprintf(st->gps.detail, 24, "%uD S:%u %luHZ",
                                     fix_t >= 3 ? 3u : 2u, num_sv, (unsigned long)st->gps_hz);
                        } else {
                            st->gps.state = SUBSYS_NO_DATA;
                            snprintf(st->gps.detail, 24, "NO FIX S:%u", num_sv);
                        }
                        app_state_unlock();

                        if (fix_t >= 2) {
                            log_record_t rec = {
                                .t_us = now,
                                .type = REC_GPS,
                                .speed_kph = spd_kph,
                                .gps_lat_deg = lat_deg,
                                .gps_lon_deg = lon_deg,
                                .gps_ms = i_tow,
                                .valid_mask = CAN_BIT_SPEED,
                            };
                            log_ring_push(&rec);
                        }
                    }
                }
            }

            /* Switch baud to 115200 if we detected module talking at 9600/38400, then push config */
            if (!configured && (now - last_cfg_us) >= 1000000ULL) {
                last_cfg_us = now;
                if (active_baud != GPS_BAUD) {
                    ESP_LOGI(TAG, "GPS active at %lu baud — switching to %d baud", (unsigned long)active_baud, GPS_BAUD);
                    m10_send_config(GPS_BAUD, true);
                    vTaskDelay(pdMS_TO_TICKS(100));
                    uart_set_baudrate(GPS_UART_PORT, GPS_BAUD);
                    active_baud = GPS_BAUD;
                    vTaskDelay(pdMS_TO_TICKS(50));
                }
                ESP_LOGI(TAG, "Sending UBX-CFG-VALSET (Automotive, %d Hz, UBX-NAV-PVT, NMEA off)", GPS_RATE_HZ);
                m10_send_config(GPS_BAUD, false);
                vTaskDelay(pdMS_TO_TICKS(60));
                ESP_LOGI(TAG, "Enabling GNSS constellations: GPS + Galileo + BeiDou + GLONASS + SBAS (QZSS off) + hot GNSS restart");
                m10_enable_constellations();
                vTaskDelay(pdMS_TO_TICKS(60));
                ESP_LOGI(TAG, "Enabling AssistNow Autonomous (CFG-ANA-ENABLE=1)");
                m10_enable_ana();
                vTaskDelay(pdMS_TO_TICKS(60));
                ESP_LOGI(TAG, "Polling UBX-MON-VER (0x0A/0x04)...");
                ubx_send(0x0A, 0x04, NULL, 0);
                vTaskDelay(pdMS_TO_TICKS(60));
                /* Hot start (navBbrMask=0x0000 keeps time/ephemeris) + controlled GNSS restart (0x02)
                 * so CFG-SIGNAL-* changes take effect immediately on u-blox M10. */
                static const uint8_t rst_hot[4] = { 0x00, 0x00, 0x02, 0x00 };
                ubx_send(0x06, 0x04, rst_hot, sizeof(rst_hot));
                configured = true;
            } else if (saw_nmea && pvt_count == 0 && (now - last_cfg_us) >= 2500000ULL) {
                last_cfg_us = now;
                m10_send_config(GPS_BAUD, false);
            }
        } else {
            /* No UART bytes yet: cycle baud every 1.2 s until connected */
            if (last_rx_us == 0 || (now - last_rx_us) >= 2500000ULL) {
                configured = false;
                if ((now - last_probe_us) >= 1200000ULL) {
                    last_probe_us = now;
                    baud_idx = (baud_idx + 1) % (sizeof(BAUDS) / sizeof(BAUDS[0]));
                    active_baud = BAUDS[baud_idx];
                    uart_set_baudrate(GPS_UART_PORT, active_baud);
                    app_state_lock();
                    app_state_mut()->gps.state = SUBSYS_MISSING;
                    snprintf(app_state_mut()->gps.detail, 24, "NO UART %luk", (unsigned long)(active_baud / 1000));
                    app_state_mut()->gps_hz = 0;
                    app_state_unlock();
                }
            }
        }

        if ((now - rate_win_us) >= 1000000ULL) {
            app_state_lock();
            telemetry_snapshot_t *st = app_state_mut();
            st->gps_hz = pvt_count;
            st->gps_rx_bps = byte_count;
            st->gps_baud = active_baud;
            if (configured && (now - last_diag_poll_us) >= 2000000ULL) {
                last_diag_poll_us = now;
                ubx_send(0x01, 0x35, NULL, 0); /* Poll UBX-NAV-SAT every 2 s for live OLED bars */
            }
            if (st->gps_fix_type >= 2 && (now - st->gps_last_us) < 1500000ULL) {
                ESP_LOGI(TAG, "LIVE GPS: %uD SATS=%u hAcc=%.1fm SPD=%.1fkm/h ALT=%.1fm HDG=%.1f RATE=%luHZ PPS=%lu UTC=%04u-%02u-%02uT%02u:%02u:%02uZ(v=0x%02X)",
                         st->gps_fix_type >= 3 ? 3u : 2u, st->gps_sats, pvt_hacc_mm * 0.001f,
                         st->gps_speed_kph, st->gps_alt_m, st->gps_heading_deg, (unsigned long)pvt_count,
                         (unsigned long)st->gps_pps_count,
                         pvt_year, pvt_mon, pvt_day, pvt_hr, pvt_min, pvt_sec, pvt_valid);
            } else if (byte_count > 0) {
                ESP_LOGI(TAG, "GPS: fix=%u sats=%u pvt=%luHZ rx=%luB/s baud=%lu itow=%lums UTC=%04u-%02u-%02uT%02u:%02u:%02uZ(v=0x%02X) hAcc=%.0fm",
                         st->gps_fix_type, st->gps_sats, (unsigned long)pvt_count,
                         (unsigned long)byte_count, (unsigned long)active_baud,
                         (unsigned long)st->gps_itow_ms,
                         pvt_year, pvt_mon, pvt_day, pvt_hr, pvt_min, pvt_sec, pvt_valid,
                         pvt_hacc_mm * 0.001f);
            } else {
                ESP_LOGI(TAG, "GPS: NO UART DATA (baud=%lu, check TX->GPIO39 RX<-GPIO38 V=5V/3V3 GND)",
                         (unsigned long)active_baud);
            }
            app_state_unlock();
            pvt_count = 0;
            byte_count = 0;
            rate_win_us = now;
        }
    }
}

#else

void gps_m10_task(void *arg) {
    (void)arg;
    vTaskDelete(NULL);
}

#endif /* GPS_ENABLED */
