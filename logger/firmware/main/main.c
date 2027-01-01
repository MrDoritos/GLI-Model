#include "ism330dhcx.h"
#include "app_state.h"
#include "board_config.h"
#include "dtc_lookup.h"
#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "driver/spi_master.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_psram.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "mcp2515.h"
#include "gps_m10.h"
#include "tp20_kwp.h"
#include "nvs.h"
#include "nvs_flash.h"
#include "sd_logger.h"
#include "ssd1351.h"
#include "web_ui.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

static const char *TAG = "gli_logger";

/* Shared state + SPI3 bus mutex + ring buffer */
static SemaphoreHandle_t s_state_mux = NULL;
static SemaphoreHandle_t s_spi3_mux = NULL;
static SemaphoreHandle_t s_tp20_txn_mux = NULL;
static volatile bool s_sd_wants_bus = false;
static volatile bool s_sd_paused = false;
static volatile dtc_req_t s_dtc_pending = DTC_REQ_NONE;
static telemetry_snapshot_t s_state;

static portMUX_TYPE s_ring_mux = portMUX_INITIALIZER_UNLOCKED;
static log_record_t *s_ring = NULL;
static uint32_t s_ring_cap = 0;
static uint32_t s_ring_head = 0;
static uint32_t s_ring_tail = 0;
static uint32_t s_ring_drops = 0;
static uint32_t s_seq_counter = 0;

void app_state_lock(void) { xSemaphoreTake(s_state_mux, portMAX_DELAY); }
void app_state_unlock(void) { xSemaphoreGive(s_state_mux); }
/* Serializes ALL SPI3_HOST access (MCP2515 + sdspi + FATFS) across Core 0 & Core 1 */
void app_spi3_lock(void) { if (s_spi3_mux) xSemaphoreTake(s_spi3_mux, portMAX_DELAY); }
void app_spi3_unlock(void) { if (s_spi3_mux) xSemaphoreGive(s_spi3_mux); }
/* Coordinates SD writes strictly BETWEEN TP 2.0 request-response pairs so MED9.1 is 100% quiet during SD I/O.
 * Lock ordering: s_tp20_txn_mux -> s_spi3_mux (never hold s_state_mux while acquiring either). */
void app_tp20_txn_lock(void) { if (s_tp20_txn_mux) xSemaphoreTake(s_tp20_txn_mux, portMAX_DELAY); }
void app_tp20_txn_unlock(void) { if (s_tp20_txn_mux) xSemaphoreGive(s_tp20_txn_mux); }
void app_sd_set_wants_bus(bool wants) { s_sd_wants_bus = wants; }
bool app_sd_wants_bus(void) { return s_sd_wants_bus; }
void app_sd_set_paused(bool paused) { s_sd_paused = paused; }
bool app_sd_is_paused(void) { return s_sd_paused; }

uint8_t app_groups_get_masked(uint8_t *out_groups, uint8_t *out_masks, uint8_t max_out) {
    app_state_lock();
    uint8_t c = s_state.log_group_count;
    if (c > max_out) c = max_out;
    for (uint8_t i = 0; i < c; i++) {
        if (out_groups) out_groups[i] = s_state.log_groups[i];
        if (out_masks)  out_masks[i]  = s_state.log_bmasks[i] ? s_state.log_bmasks[i] : 0x0F;
    }
    app_state_unlock();
    return c;
}

uint8_t app_groups_get(uint8_t *out_groups, uint8_t max_out) {
    return app_groups_get_masked(out_groups, NULL, max_out);
}

bool app_groups_set_masked(const uint8_t *groups, const uint8_t *masks, uint8_t count, bool persist_nvs) {
    if (!groups || count == 0 || count > APP_MAX_GROUPS) return false;
    uint8_t norm_masks[APP_MAX_GROUPS];
    app_state_lock();
    s_state.log_group_count = count;
    memset(s_state.group_snaps, 0, sizeof(s_state.group_snaps));
    for (uint8_t i = 0; i < count; i++) {
        uint8_t m = masks ? (uint8_t)(masks[i] & 0x0F) : 0x0F;
        if (m == 0) m = 0x0F;
        norm_masks[i] = m;
        s_state.log_groups[i] = groups[i];
        s_state.log_bmasks[i] = m;
        s_state.group_snaps[i].group = groups[i];
    }
    app_state_unlock();

    if (persist_nvs) {
        nvs_handle_t h;
        if (nvs_open("gli_cfg", NVS_READWRITE, &h) == ESP_OK) {
            nvs_set_blob(h, "groups", groups, count);
            nvs_set_blob(h, "bmasks", norm_masks, count);
            nvs_commit(h);
            nvs_close(h);
        }
    }
    ESP_LOGI(TAG, "Logged groups updated (%u): [%u:%X%s%u:%X%s%u:%X]",
             count,
             groups[0], norm_masks[0],
             count > 1 ? "," : "", count > 1 ? groups[1] : 0, count > 1 ? norm_masks[1] : 0,
             count > 2 ? "," : "", count > 2 ? groups[2] : 0, count > 2 ? norm_masks[2] : 0);
    return true;
}

bool app_groups_set(const uint8_t *groups, uint8_t count, bool persist_nvs) {
    return app_groups_set_masked(groups, NULL, count, persist_nvs);
}

void app_carousel_set(bool enabled, bool persist_nvs) {
    app_state_lock();
    s_state.carousel_enabled = enabled;
    app_state_unlock();
    if (persist_nvs) {
        nvs_handle_t h;
        if (nvs_open("gli_cfg", NVS_READWRITE, &h) == ESP_OK) {
            nvs_set_u8(h, "carousel", enabled ? 1 : 0);
            nvs_commit(h);
            nvs_close(h);
        }
    }
    ESP_LOGI(TAG, "Slow background carousel: %s", enabled ? "ON (~3 Hz)" : "OFF (locked core)");
}

bool app_carousel_get(void) {
    app_state_lock();
    bool en = s_state.carousel_enabled;
    app_state_unlock();
    return en;
}

void app_dtc_request(dtc_req_t req) {
    s_dtc_pending = req;
    app_state_lock();
    s_state.dtc_busy = (req != DTC_REQ_NONE);
    app_state_unlock();
}

dtc_req_t app_dtc_take_pending(void) {
    dtc_req_t r = s_dtc_pending;
    s_dtc_pending = DTC_REQ_NONE;
    return r;
}

void app_dtc_persist_nvs(const app_dtc_t *list, uint8_t count, uint32_t uptime_s) {
    if (count > APP_MAX_DTCS) count = APP_MAX_DTCS;
    nvs_handle_t h;
    if (nvs_open("gli_cfg", NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_u8(h, "dtc_cnt", count);
        nvs_set_u32(h, "dtc_ts", uptime_s);
        if (count > 0 && list) {
            nvs_set_blob(h, "dtcs", list, count * sizeof(app_dtc_t));
        } else {
            nvs_erase_key(h, "dtcs");
        }
        nvs_commit(h);
        nvs_close(h);
    }
}

bool app_dtc_save_to_sd(void) {
    telemetry_snapshot_t snap;
    app_state_get(&snap);
    if (snap.sd.state != SUBSYS_OK) {
        return false;
    }

    uint32_t scan_id = snap.dtc_read_seq;
    bool ok = false;
    app_sd_set_wants_bus(true);
    app_tp20_txn_lock();
    app_spi3_lock();
    /* Write CSV header only when file does not exist yet */
    FILE *chk = fopen(SD_MOUNT_POINT "/logs/DTCS.CSV", "r");
    bool exists = (chk != NULL);
    if (chk) fclose(chk);

    FILE *f = fopen(SD_MOUNT_POINT "/logs/DTCS.CSV", "a");
    if (f) {
        if (!exists) {
            fprintf(f, "scan_id,log_file,uptime_s,code,status_hex,flags,description\n");
        }
        if (snap.dtc_count == 0) {
            fprintf(f, "%lu,%s,%lu,NONE,0x00,OK,No fault codes stored\n",
                    (unsigned long)scan_id, snap.log_filename, (unsigned long)snap.dtc_read_uptime_s);
        } else {
            for (uint8_t i = 0; i < snap.dtc_count && i < APP_MAX_DTCS; i++) {
                char code_str[8], flags[32];
                kwp_format_dtc(snap.dtcs[i].code, code_str);
                dtc_status_flags(snap.dtcs[i].status, flags, sizeof(flags));
                fprintf(f, "%lu,%s,%lu,%s,0x%02X,\"%s\",\"%s\"\n",
                        (unsigned long)scan_id, snap.log_filename, (unsigned long)snap.dtc_read_uptime_s,
                        code_str, snap.dtcs[i].status, flags, dtc_describe(snap.dtcs[i].code));
            }
        }
        fflush(f);
        fclose(f);
        ok = true;
    }
    app_spi3_unlock();
    app_tp20_txn_unlock();
    app_sd_set_wants_bus(false);

    if (ok) {
        app_state_lock();
        s_state.dtc_sd_saves++;
        app_state_unlock();
        ESP_LOGI(TAG, "Saved %u DTC(s) snapshot #%lu to /sdcard/logs/DTCS.CSV",
                 snap.dtc_count, (unsigned long)scan_id);
    }
    return ok;
}

telemetry_snapshot_t *app_state_mut(void) { return &s_state; }

void app_state_get(telemetry_snapshot_t *out) {
    app_state_lock();
    *out = s_state;
    app_state_unlock();
    log_ring_stats(&out->ring_used, &out->ring_cap, &out->ring_drops);
}

bool log_ring_push(const log_record_t *rec) {
    if (!s_ring || s_ring_cap == 0) return false;
    bool ok = false;
    portENTER_CRITICAL(&s_ring_mux);
    uint32_t next = (s_ring_head + 1) % s_ring_cap;
    if (next == s_ring_tail) {
        s_ring_drops++;
    } else {
        s_ring[s_ring_head] = *rec;
        s_ring[s_ring_head].seq = ++s_seq_counter;
        s_ring_head = next;
        ok = true;
    }
    portEXIT_CRITICAL(&s_ring_mux);
    return ok;
}

bool log_ring_pop(log_record_t *out) {
    if (!s_ring || s_ring_cap == 0) return false;
    bool ok = false;
    portENTER_CRITICAL(&s_ring_mux);
    if (s_ring_tail != s_ring_head) {
        *out = s_ring[s_ring_tail];
        s_ring_tail = (s_ring_tail + 1) % s_ring_cap;
        ok = true;
    }
    portEXIT_CRITICAL(&s_ring_mux);
    return ok;
}

void log_ring_stats(uint32_t *used, uint32_t *cap, uint32_t *drops) {
    portENTER_CRITICAL(&s_ring_mux);
    if (used)  *used  = (s_ring_head + s_ring_cap - s_ring_tail) % s_ring_cap;
    if (cap)   *cap   = s_ring_cap;
    if (drops) *drops = s_ring_drops;
    portEXIT_CRITICAL(&s_ring_mux);
}

void app_trigger_sync_mark(void) {
    uint64_t now = esp_timer_get_time();
    log_record_t rec = { .t_us = now, .type = REC_MARK, .mark = 1 };
    app_state_lock();
    rec.ax_g = s_state.ax_g;
    rec.ay_g = s_state.ay_g;
    rec.az_g = s_state.az_g;
    rec.gx_dps = s_state.gx_dps;
    rec.gy_dps = s_state.gy_dps;
    rec.gz_dps = s_state.gz_dps;
    rec.imu_temp_c = s_state.imu_temp_c;
    s_state.mark_count++;
    s_state.peak_g = 0.0f;
    s_state.flash_until_us = now + 120000ULL; /* 120 ms magenta camera sync flash */
    app_state_unlock();
    log_ring_push(&rec);
    ESP_LOGI(TAG, "SYNC MARK #%lu @ %llu us", (unsigned long)s_state.mark_count, (unsigned long long)now);
}

/* ---- Core 1 Task: ISM330DHCX 6-DoF @ 416 Hz (Qwiic I2C0 + INT1 DRDY ISR w/ poll fallback) ---- */
static portMUX_TYPE s_imu_irq_mux = portMUX_INITIALIZER_UNLOCKED;
static TaskHandle_t s_imu_task_handle = NULL;
static volatile uint64_t s_imu_irq_ts_us = 0;
static volatile uint32_t s_imu_irq_total = 0;

static void IRAM_ATTR imu_int1_isr(void *arg) {
    (void)arg;
    uint64_t ts = (uint64_t)esp_timer_get_time();
    portENTER_CRITICAL_ISR(&s_imu_irq_mux);
    s_imu_irq_ts_us = ts;
    s_imu_irq_total++;
    portEXIT_CRITICAL_ISR(&s_imu_irq_mux);
    BaseType_t hpw = pdFALSE;
    if (s_imu_task_handle) {
        vTaskNotifyGiveFromISR(s_imu_task_handle, &hpw);
        if (hpw) portYIELD_FROM_ISR();
    }
}

static void imu_task(void *arg) {
    i2c_master_bus_handle_t bus = (i2c_master_bus_handle_t)arg;
    ism330dhcx_t imu = { 0 };
    uint64_t last_retry_us = 0;
    uint64_t rate_window_us = esp_timer_get_time();
    uint32_t rate_count = 0;
    uint32_t irq_count = 0;
    int err_streak = 0;

    s_imu_task_handle = xTaskGetCurrentTaskHandle();

    /* Configure IMU INT1 (GPIO6) active-HIGH rising-edge DRDY interrupt with pull-down */
    gpio_config_t int_io = {
        .pin_bit_mask = (1ULL << IMU_INT1_GPIO),
        .mode = GPIO_MODE_INPUT,
        .pull_down_en = GPIO_PULLDOWN_ENABLE,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .intr_type = GPIO_INTR_POSEDGE,
    };
    gpio_config(&int_io);
    gpio_isr_handler_add(IMU_INT1_GPIO, imu_int1_isr, NULL);
    ESP_LOGI(TAG, "IMU INT1 DRDY interrupt armed on GPIO%d (rising edge, poll fallback enabled)", IMU_INT1_GPIO);

    while (1) {
        uint64_t now = esp_timer_get_time();
        if (!imu.ready) {
            if (now - last_retry_us >= (uint64_t)SUBSYS_RETRY_MS * 1000ULL) {
                last_retry_us = now;
                if (ism330dhcx_init(&imu, bus) == ESP_OK) {
                    app_state_lock();
                    s_state.imu.state = SUBSYS_OK;
                    snprintf(s_state.imu.detail, 24, "ISM330 0x%02X", imu.addr);
                    app_state_unlock();
                    err_streak = 0;
                    ulTaskNotifyTake(pdTRUE, 0); /* clear stale edge before first wait */
                } else {
                    app_state_lock();
                    s_state.imu.state = SUBSYS_MISSING;
                    snprintf(s_state.imu.detail, 24, "NO 0x6B/0x6A");
                    s_state.imu_hz = 0;
                    s_state.imu_int_hz = 0;
                    s_state.imu_int_active = false;
                    app_state_unlock();
                }
            }
            vTaskDelay(pdMS_TO_TICKS(100));
            continue;
        }

        /* Sleep zero-CPU until INT1 DRDY fires (10 ms timeout falls back cleanly to STATUS_REG poll) */
        uint32_t notified = ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(10));
        uint64_t sample_ts = 0;
        ism330dhcx_sample_t smp = { 0 };
        esp_err_t rerr;
        if (notified > 0) {
            portENTER_CRITICAL(&s_imu_irq_mux);
            sample_ts = s_imu_irq_ts_us;
            portEXIT_CRITICAL(&s_imu_irq_mux);
            if (sample_ts == 0) sample_ts = esp_timer_get_time();
            irq_count++;
            rerr = ism330dhcx_read_burst(&imu, &smp);
        } else {
            sample_ts = esp_timer_get_time();
            rerr = ism330dhcx_read(&imu, &smp);
        }

        if (rerr == ESP_OK) {
            err_streak = 0;
            if (smp.valid) {
                rate_count++;
                float g_horiz = sqrtf(smp.ax_g * smp.ax_g + smp.ay_g * smp.ay_g);

                log_record_t rec = {
                    .t_us = sample_ts,
                    .type = REC_IMU,
                    .ax_g = smp.ax_g, .ay_g = smp.ay_g, .az_g = smp.az_g,
                    .gx_dps = smp.gx_dps, .gy_dps = smp.gy_dps, .gz_dps = smp.gz_dps,
                    .imu_temp_c = smp.temp_c,
                };
                log_ring_push(&rec);

                app_state_lock();
                s_state.ax_g = smp.ax_g;
                s_state.ay_g = smp.ay_g;
                s_state.az_g = smp.az_g;
                s_state.gx_dps = smp.gx_dps;
                s_state.gy_dps = smp.gy_dps;
                s_state.gz_dps = smp.gz_dps;
                s_state.imu_temp_c = smp.temp_c;
                if (g_horiz > s_state.peak_g) s_state.peak_g = g_horiz;
                s_state.imu_last_us = sample_ts;
                if (sample_ts - rate_window_us >= 1000000ULL) {
                    s_state.imu_hz = rate_count;
                    s_state.imu_int_hz = irq_count;
                    s_state.imu_int_active = (irq_count > 0);
                    snprintf(s_state.imu.detail, 24,
                             irq_count > 0 ? "ISM330 0x%02X IRQ" : "ISM330 0x%02X POLL",
                             imu.addr);
                    ESP_LOGI(TAG, "IMU: %luHZ (%s %luHZ) ax=%+.3f ay=%+.3f az=%+.3f gx=%+.1f gy=%+.1f gz=%+.1f T=%.1fC",
                             (unsigned long)rate_count,
                             irq_count > 0 ? "INT1" : "POLL",
                             (unsigned long)irq_count,
                             smp.ax_g, smp.ay_g, smp.az_g,
                             smp.gx_dps, smp.gy_dps, smp.gz_dps,
                             smp.temp_c);
                    rate_count = 0;
                    irq_count = 0;
                    rate_window_us = sample_ts;
                }
                app_state_unlock();
            }
        } else if (++err_streak >= 10) {
            ESP_LOGW(TAG, "ISM330DHCX I2C lost, dropping to retry mode");
            ism330dhcx_deinit(&imu);
            app_state_lock();
            s_state.imu.state = SUBSYS_ERROR;
            snprintf(s_state.imu.detail, 24, "I2C LOST");
            s_state.imu_hz = 0;
            s_state.imu_int_hz = 0;
            s_state.imu_int_active = false;
            app_state_unlock();
        }
    }
}

/* ---- Core 1 Task: MCP2515 ISO 15765-4 OBD-II Poller (8 MHz, 500 kbps) ---- */
static const uint8_t FAST_PIDS[] = { 0x0C, 0x0D, 0x0B, 0x10, 0x11 };
static const uint8_t SLOW_PIDS[] = { 0x0F, 0x0E, 0x05, 0x49, 0x42 };

static void decode_obd_pid(const can_frame_t *f, log_record_t *rec, telemetry_snapshot_t *st) {
    if (f->dlc < 4 || f->data[1] != 0x41) return;
    uint8_t pid = f->data[2];
    uint8_t A = f->data[3];
    uint8_t B = f->dlc >= 5 ? f->data[4] : 0;

    switch (pid) {
        case 0x0C: /* RPM */
            rec->rpm = ((A * 256.0f) + B) * 0.25f;
            rec->valid_mask |= CAN_BIT_RPM;
            st->rpm = rec->rpm;
            st->can_valid_mask |= CAN_BIT_RPM;
            break;
        case 0x0D: /* Vehicle Speed (km/h) */
            rec->speed_kph = (float)A;
            rec->valid_mask |= CAN_BIT_SPEED;
            st->speed_kph = rec->speed_kph;
            st->can_valid_mask |= CAN_BIT_SPEED;
            break;
        case 0x0B: /* MAP (kPa abs) */
            rec->map_kpa = (float)A;
            rec->valid_mask |= CAN_BIT_MAP;
            st->map_kpa = rec->map_kpa;
            st->boost_psi = (rec->map_kpa - AMBIENT_PRESSURE_KPA) * 0.1450377f;
            st->can_valid_mask |= CAN_BIT_MAP;
            break;
        case 0x10: /* MAF (g/s) */
            rec->maf_gs = ((A * 256.0f) + B) * 0.01f;
            rec->valid_mask |= CAN_BIT_MAF;
            st->maf_gs = rec->maf_gs;
            st->can_valid_mask |= CAN_BIT_MAF;
            break;
        case 0x11: /* Throttle (%) */
            rec->thr_pct = A * (100.0f / 255.0f);
            rec->valid_mask |= CAN_BIT_THR;
            st->thr_pct = rec->thr_pct;
            st->can_valid_mask |= CAN_BIT_THR;
            break;
        case 0x49: /* Pedal Position D (%) */
            rec->pedal_pct = A * (100.0f / 255.0f);
            rec->valid_mask |= CAN_BIT_PEDAL;
            st->pedal_pct = rec->pedal_pct;
            st->can_valid_mask |= CAN_BIT_PEDAL;
            break;
        case 0x0F: /* IAT (C) */
            rec->iat_c = (float)A - 40.0f;
            rec->valid_mask |= CAN_BIT_IAT;
            st->iat_c = rec->iat_c;
            st->can_valid_mask |= CAN_BIT_IAT;
            break;
        case 0x0E: /* Timing Advance (deg) */
            rec->timing_deg = A * 0.5f - 64.0f;
            rec->valid_mask |= CAN_BIT_TIMING;
            st->timing_deg = rec->timing_deg;
            st->can_valid_mask |= CAN_BIT_TIMING;
            break;
        case 0x05: /* Coolant (C) */
            rec->coolant_c = (float)A - 40.0f;
            rec->valid_mask |= CAN_BIT_COOLANT;
            st->coolant_c = rec->coolant_c;
            st->can_valid_mask |= CAN_BIT_COOLANT;
            break;
        case 0x42: /* Control Module Voltage (V) */
            rec->ecu_v = ((A * 256.0f) + B) * 0.001f;
            rec->valid_mask |= CAN_BIT_ECUV;
            st->ecu_v = rec->ecu_v;
            st->can_valid_mask |= CAN_BIT_ECUV;
            break;
        default:
            break;
    }
}

/* Standard VW PQ35 MED9.1 high-rate broadcast IDs (filtered out during TP 2.0 sniffing) */
static bool is_vw_broadcast_id(uint32_t id) {
    switch (id) {
        case 0x280: case 0x284: case 0x288:
        case 0x380: case 0x480: case 0x488:
        case 0x580: case 0x588:
            return true;
        default:
            return false;
    }
}

static void can_task(void *arg) {
    (void)arg;
    mcp2515_t can = { 0 };
    uint64_t last_retry_us = 0;
    uint64_t rate_window_us = esp_timer_get_time();
    uint32_t rx_count = 0;
    uint32_t fast_idx = 0, slow_idx = 0, cycle = 0;
    uint32_t tx_ok = 0, tx_busy = 0, rx_non_obd = 0;
    uint32_t last_rx_id = 0;
    uint8_t  seen_log_count = 0;
    uint32_t seen_ids[16] = { 0 };
    bool     pid_caps_queried = false;
    uint32_t tp20_ecu_rx = 0;    /* Tester -> ECU dynamic CAN ID (from 0x201 reply) */
    uint32_t tp20_tester_rx = 0; /* ECU -> Tester dynamic CAN ID (from 0x200/0x201) */
    uint32_t tp20_count = 0;
    const bool passive_mode = (CAN_LISTEN_ONLY != 0) || (CAN_SNIFF_TP20 != 0);
    const bool use_tp20 = (CAN_USE_TP20 != 0) && !passive_mode;
    tp20_session_t tp20 = { 0 };
    uint32_t tp20_fail_streak = 0;
    uint32_t tp20_grp_idx = 0;
    static const uint8_t CAROUSEL_GROUPS[] = { 118, 4, 3, 20, 32, 106, 113 };
    uint32_t carousel_idx = 0;
    uint64_t last_carousel_us = esp_timer_get_time();
    uint64_t grp_skip_until_us[256] = { 0 }; /* Auto-skip unsupported groups (e.g. 130/134) for 30 s */
    bool scan_pending = (CAN_TP20_SCAN_ALL != 0);
    /* Zero-recompile trigger: holding GPIO1 LOW during startup requests a 001..255 ECU group scan
     * (GPIO1 is configured once in app_main() before tasks start). */
    if (!scan_pending && use_tp20 && gpio_get_level(BTN_MARK_GPIO) == 0) {
        scan_pending = true;
        ESP_LOGI(TAG, "GPIO1 held at boot — queued TP20 group scan (001..255)");
    }

    /* Stagger initial CAN probe slightly behind SD mount so both don't spike SPI3 at boot */
    vTaskDelay(pdMS_TO_TICKS(300));

    while (1) {
        uint64_t now = esp_timer_get_time();
        if (!can.ready) {
            if (now - last_retry_us >= (uint64_t)SUBSYS_RETRY_MS * 1000ULL) {
                last_retry_us = now;
                if (mcp2515_init(&can, BUS_SPI_HOST, true) == ESP_OK) {
                    /* Quick 10 ms silicon loopback self-test (verifies SPI + MCP2515 + divider) */
                    mcp2515_loopback_selftest(&can);
                    mcp2515_set_timing(&can, 0x00, 0x91, 0x01, passive_mode);
                    pid_caps_queried = false;
                    app_state_lock();
                    s_state.can.state = SUBSYS_NO_DATA;
                    snprintf(s_state.can.detail, 24,
                             CAN_SNIFF_TP20 ? "SNIFF TP20" : (use_tp20 ? "TP20 INIT" : (CAN_LISTEN_ONLY ? "LISTEN 8MHZ" : "8MHZ WAIT BUS")));
                    app_state_unlock();
                } else {
                    app_state_lock();
                    s_state.can.state = SUBSYS_MISSING;
                    snprintf(s_state.can.detail, 24,
                             CAN_USE_TWAI ? "TWAI ERR" : "NO MCP2515");
                    s_state.can_hz = 0;
                    app_state_unlock();
                }
            }
            vTaskDelay(pdMS_TO_TICKS(100));
            continue;
        }

        /* ---- Native VW TP 2.0 + Turbo Mode active polling (002, 115, 118) ---- */
        if (use_tp20) {
            static bool s_cluster_tried = false;
            static bool s_raw_logged[256] = { false };
            /* Wait until >= 5 s post-boot before one-shot 17-Instruments (0x17 G002) query so gateway is settled */
            if (!s_cluster_tried && esp_timer_get_time() >= 5000000ULL) {
                s_cluster_tried = true;
                if (tp20.connected) {
                    app_tp20_txn_lock();
                    tp20_close(&can, &tp20);
                    app_tp20_txn_unlock();
                }
                float odo_km = 0.0f, fuel_l = 0.0f, fuel_ohm = 0.0f;
                char raw[48] = "";
                app_tp20_txn_lock();
                bool cok = tp20_read_cluster_info(&can, &odo_km, &fuel_l, &fuel_ohm, raw, sizeof(raw));
                app_tp20_txn_unlock();
                if (cok) {
                    app_state_lock();
                    s_state.cluster_valid = true;
                    s_state.odo_km = odo_km;
                    s_state.fuel_liters = fuel_l;
                    s_state.fuel_ohm = fuel_ohm;
                    s_state.fuel_mass_kg = fuel_l * 0.745f;
                    snprintf(s_state.cluster_raw, sizeof(s_state.cluster_raw), "%s", raw);
                    app_state_unlock();
                }
                continue;
            }
            if (!tp20.connected) {
                app_tp20_txn_lock();
                bool opened = tp20_open_engine(&can, &tp20, CAN_TP20_TURBO != 0);
                if (opened) mcp2515_clear_eflg(&can);
                app_tp20_txn_unlock();
                if (opened) {
                    tp20_fail_streak = 0;
                    app_state_lock();
                    s_state.tp20_turbo = tp20.turbo_active;
                    s_state.can.state = SUBSYS_OK;
                    snprintf(s_state.can.detail, 24, tp20.turbo_active ? "TP20 TURBO" : (CAN_USE_TWAI ? "TP20 TWAI" : "TP20 8MHZ"));
                    app_state_unlock();
                } else {
                    app_state_lock();
                    s_state.can.state = SUBSYS_NO_DATA;
                    snprintf(s_state.can.detail, 24, "TP20 WAIT ECU");
                    app_state_unlock();
                    vTaskDelay(pdMS_TO_TICKS(500));
                }
                continue;
            }

            /* User-triggered one-shot ECU measuring-block scan (001..255) -> /sdcard/logs/SCAN_01.CSV */
            if (scan_pending) {
                scan_pending = false;
                /* Pause periodic LOG_XXXX.CSV flushes during scan so SPI3 stays free for 4-frame TP20 replies;
                 * IMU samples stay safely buffered in the 1.4 MB PSRAM ring buffer (~40 s headroom). */
                app_sd_set_paused(true);
                vTaskDelay(pdMS_TO_TICKS(50));
                app_spi3_lock();
                FILE *sf = fopen(SD_MOUNT_POINT "/logs/SCAN_01.CSV", "w");
                if (sf) {
                    fprintf(sf, "group,cells,c0_type,c0_a,c0_b,c0_val,c1_type,c1_a,c1_b,c1_val,c2_type,c2_a,c2_b,c2_val,c3_type,c3_a,c3_b,c3_val,extra_cells\n");
                }
                app_spi3_unlock();
                uint32_t found = 0;
                uint32_t miss_streak = 0;
                ESP_LOGI(TAG, "Starting TP20 measuring-block scan (groups 001..255)...");
                for (uint16_t g = 1; g <= 255; g++) {
                    app_state_lock();
                    s_state.can.state = SUBSYS_NO_DATA;
                    snprintf(s_state.can.detail, 24, "SCAN %03u/255 (%lu)", g, (unsigned long)found);
                    app_state_unlock();

                    kwp_group_reply_t srep;
                    bool got = tp20_read_group(&can, &tp20, (uint8_t)g, &srep);
                    if (!got) {
                        vTaskDelay(pdMS_TO_TICKS(20));
                        got = tp20_read_group(&can, &tp20, (uint8_t)g, &srep);
                    }
                    if (got && srep.cell_count > 0) {
                        miss_streak = 0;
                        found++;
                        ESP_LOGI(TAG, "SCAN GRP %03u (%u cells): [0x%02X:%d,%d=%.2f] [0x%02X:%d,%d=%.2f] [0x%02X:%d,%d=%.2f] [0x%02X:%d,%d=%.2f]",
                                 g, srep.cell_count,
                                 srep.cells[0].type, srep.cells[0].a, srep.cells[0].b, srep.cells[0].value,
                                 srep.cells[1].type, srep.cells[1].a, srep.cells[1].b, srep.cells[1].value,
                                 srep.cells[2].type, srep.cells[2].a, srep.cells[2].b, srep.cells[2].value,
                                 srep.cells[3].type, srep.cells[3].a, srep.cells[3].b, srep.cells[3].value);
                        if (sf) {
                            app_spi3_lock();
                            fprintf(sf, "%03u,%u", g, srep.cell_count);
                            for (int c = 0; c < 4; c++) {
                                if (c < srep.cell_count) {
                                    fprintf(sf, ",0x%02X,%u,%u,%.3f",
                                            srep.cells[c].type, srep.cells[c].a, srep.cells[c].b, srep.cells[c].value);
                                } else {
                                    fprintf(sf, ",,,,");
                                }
                            }
                            fprintf(sf, ",%u\n", srep.cell_count > 4 ? (srep.cell_count - 4) : 0);
                            app_spi3_unlock();
                        }
                    } else if (++miss_streak >= 3) {
                        ESP_LOGW(TAG, "SCAN TP20 lost @ grp %03u, reconnecting...", g);
                        miss_streak = 0;
                        if (!tp20_open_engine(&can, &tp20, CAN_TP20_TURBO != 0)) {
                            vTaskDelay(pdMS_TO_TICKS(150));
                        }
                    }
                    vTaskDelay(pdMS_TO_TICKS(10));
                }
                if (sf) {
                    app_spi3_lock();
                    fflush(sf);
                    fclose(sf);
                    app_spi3_unlock();
                    ESP_LOGI(TAG, "TP20 scan complete: %lu groups saved to /sdcard/logs/SCAN_01.CSV", (unsigned long)found);
                } else {
                    ESP_LOGI(TAG, "TP20 scan complete: %lu groups (SD not mounted — serial only)", (unsigned long)found);
                }
                app_sd_set_paused(false);
                app_state_lock();
                s_state.can.state = SUBSYS_OK;
                snprintf(s_state.can.detail, 24, "SCAN DONE: %lu", (unsigned long)found);
                app_state_unlock();
            }

            /* Process on-demand KWP2000 Fault Code Read/Clear requested from phone web UI */
            dtc_req_t dreq = app_dtc_take_pending();
            if (dreq == DTC_REQ_READ) {
                app_dtc_t list[APP_MAX_DTCS];
                uint8_t dcnt = 0;
                app_tp20_txn_lock();
                bool ok = tp20_read_dtcs(&can, &tp20, list, APP_MAX_DTCS, &dcnt);
                app_tp20_txn_unlock();
                uint32_t up_s = (uint32_t)(esp_timer_get_time() / 1000000ULL);
                if (ok) {
                    app_dtc_persist_nvs(list, dcnt, up_s);
                    app_state_lock();
                    s_state.dtc_busy = false;
                    s_state.dtc_has_read = true;
                    s_state.dtc_from_nvs = false;
                    s_state.dtc_read_seq++;
                    s_state.dtc_read_uptime_s = up_s;
                    s_state.dtc_count = dcnt;
                    memcpy(s_state.dtcs, list, dcnt * sizeof(app_dtc_t));
                    snprintf(s_state.dtc_msg, sizeof(s_state.dtc_msg),
                             dcnt == 0 ? "0 fault codes stored (saved)." : "%u fault code(s) found (saved).", dcnt);
                    app_state_unlock();
                    app_dtc_save_to_sd();
                } else {
                    app_state_lock();
                    s_state.dtc_busy = false;
                    snprintf(s_state.dtc_msg, sizeof(s_state.dtc_msg), "DTC read failed (retry).");
                    app_state_unlock();
                }
            } else if (dreq == DTC_REQ_CLEAR) {
                app_tp20_txn_lock();
                bool ok = tp20_clear_dtcs(&can, &tp20);
                app_tp20_txn_unlock();
                uint32_t up_s = (uint32_t)(esp_timer_get_time() / 1000000ULL);
                app_state_lock();
                s_state.dtc_busy = false;
                if (ok) {
                    s_state.dtc_count = 0;
                    s_state.dtc_from_nvs = false;
                    s_state.dtc_read_uptime_s = up_s;
                    snprintf(s_state.dtc_msg, sizeof(s_state.dtc_msg), "Cleared (SD history kept).");
                } else {
                    snprintf(s_state.dtc_msg, sizeof(s_state.dtc_msg), "DTC clear failed.");
                }
                app_state_unlock();
                if (ok) {
                    app_dtc_persist_nvs(NULL, 0, up_s);
                }
            }

            uint8_t active_groups[APP_MAX_GROUPS];
            uint8_t active_masks[APP_MAX_GROUPS];
            uint8_t gcount = app_groups_get_masked(active_groups, active_masks, APP_MAX_GROUPS);
            if (gcount == 0) { active_groups[0] = 0x02; active_masks[0] = 0x0F; gcount = 1; }

            /* Slow background carousel (~3 Hz, 1 poll every 333 ms) cycles context/slow channels
             * while leaving ~30 Hz for the fast core groups (default: 002, 054, 115 -> ~10 Hz each). */
            bool is_carousel = false;
            uint8_t gslot = 0;
            uint8_t grp = 0;
            uint8_t bmask = 0x0F;
            uint64_t poll_now = esp_timer_get_time();
            if (app_carousel_get() && (poll_now - last_carousel_us) >= 333000ULL) {
                last_carousel_us = poll_now;
                const size_t ncar = sizeof(CAROUSEL_GROUPS) / sizeof(CAROUSEL_GROUPS[0]);
                for (size_t try_i = 0; try_i < ncar; try_i++) {
                    uint8_t cand = CAROUSEL_GROUPS[carousel_idx++ % ncar];
                    bool in_core = false;
                    for (uint8_t k = 0; k < gcount; k++) {
                        if (active_groups[k] == cand) { in_core = true; break; }
                    }
                    if (!in_core) {
                        grp = cand;
                        is_carousel = true;
                        break;
                    }
                }
            }
            if (!is_carousel) {
                /* Pick next core group that isn't currently backed off as unsupported */
                bool found_slot = false;
                for (uint8_t tries = 0; tries < gcount; tries++) {
                    uint8_t cand_slot = (uint8_t)(tp20_grp_idx++ % gcount);
                    uint8_t cand_grp = active_groups[cand_slot];
                    if (poll_now >= grp_skip_until_us[cand_grp]) {
                        gslot = cand_slot;
                        grp = cand_grp;
                        bmask = active_masks[cand_slot];
                        found_slot = true;
                        break;
                    }
                }
                if (!found_slot) {
                    /* All selected groups unsupported — retry group 0 slowly without killing link */
                    gslot = 0;
                    grp = active_groups[0];
                    bmask = active_masks[0];
                    vTaskDelay(pdMS_TO_TICKS(500));
                }
            }
            kwp_group_reply_t rep;
            /* Hold TP 2.0 txn lock across the entire request->4-frame reply so SD never interrupts mid-reply */
            app_tp20_txn_lock();
            tp20_res_t grp_res = tp20_read_group_ex(&can, &tp20, grp, &rep);
            app_tp20_txn_unlock();
            if (app_sd_wants_bus()) {
                vTaskDelay(pdMS_TO_TICKS(2));
            }
            if (grp_res == TP20_RES_OK && rep.cell_count >= 1) {
                if (!s_raw_logged[grp]) {
                    s_raw_logged[grp] = true;
                    ESP_LOGI(TAG, "RAW G%03u (%u): [0x%02X:%u,%u=%.3f] [0x%02X:%u,%u=%.3f] [0x%02X:%u,%u=%.3f] [0x%02X:%u,%u=%.3f]",
                             grp, rep.cell_count,
                             rep.cells[0].type, rep.cells[0].a, rep.cells[0].b, rep.cells[0].value,
                             rep.cells[1].type, rep.cells[1].a, rep.cells[1].b, rep.cells[1].value,
                             rep.cells[2].type, rep.cells[2].a, rep.cells[2].b, rep.cells[2].value,
                             rep.cells[3].type, rep.cells[3].a, rep.cells[3].b, rep.cells[3].value);
                    /* Store one-shot raw bytes in a TP20 record so offline tools can verify exact KWP scaling */
                    log_record_t rraw = {
                        .t_us = esp_timer_get_time(),
                        .type = REC_TP20,
                        .can_id = 0x1000u | grp,
                        .can_dlc = 8,
                    };
                    for (uint8_t c = 0; c < 4 && c < rep.cell_count; c++) {
                        rraw.can_data[c * 2]     = rep.cells[c].type;
                        rraw.can_data[c * 2 + 1] = rep.cells[c].a;
                    }
                    log_ring_push(&rraw);
                    /* Second frame carries (A, B) pairs for all 4 cells */
                    log_record_t rrawb = {
                        .t_us = rraw.t_us,
                        .type = REC_TP20,
                        .can_id = 0x2000u | grp,
                        .can_dlc = 8,
                    };
                    for (uint8_t c = 0; c < 4 && c < rep.cell_count; c++) {
                        rrawb.can_data[c * 2]     = rep.cells[c].a;
                        rrawb.can_data[c * 2 + 1] = rep.cells[c].b;
                    }
                    log_ring_push(&rrawb);
                }
                grp_skip_until_us[grp] = 0;
                tp20_fail_streak = 0;
                rx_count++;
                uint64_t ts = esp_timer_get_time();
                log_record_t rec = { .t_us = ts, .type = REC_CAN };

                app_state_lock();
                s_state.can_last_us = ts;
                s_state.can.state = SUBSYS_OK;
                s_state.tp20_turbo = tp20.turbo_active;

                if (is_carousel) {
                    s_state.carousel_last_grp = grp;
                    s_state.carousel_last_snap.group = grp;
                    s_state.carousel_last_snap.cell_count = rep.cell_count > 4 ? 4 : rep.cell_count;
                    for (uint8_t c = 0; c < 4; c++) {
                        s_state.carousel_last_snap.types[c] = (c < rep.cell_count) ? rep.cells[c].type : 0;
                        s_state.carousel_last_snap.vals[c]  = (c < rep.cell_count) ? rep.cells[c].value : 0.0f;
                    }
                } else if (gslot < APP_MAX_GROUPS) {
                    /* Store raw decoded values for every active core group */
                    s_state.group_snaps[gslot].group = grp;
                    s_state.group_snaps[gslot].cell_count = rep.cell_count > 4 ? 4 : rep.cell_count;
                    for (uint8_t c = 0; c < 4; c++) {
                        s_state.group_snaps[gslot].types[c] = (c < rep.cell_count) ? rep.cells[c].type : 0;
                        s_state.group_snaps[gslot].vals[c]  = (c < rep.cell_count) ? rep.cells[c].value : 0.0f;
                    }
                }

                if (grp == 2 && rep.cell_count >= 4) {
                    rec.rpm = rep.cells[0].value;
                    rec.valid_mask |= CAN_BIT_RPM;
                    s_state.rpm = rec.rpm;
                    s_state.can_valid_mask |= CAN_BIT_RPM;
                    s_state.load_pct = rep.cells[1].value;
                    s_state.inj_ms = rep.cells[2].value;
                    rec.maf_gs = rep.cells[3].value;
                    rec.valid_mask |= CAN_BIT_MAF;
                    s_state.maf_gs = rec.maf_gs;
                    s_state.can_valid_mask |= CAN_BIT_MAF;
                } else if (grp == 54 && rep.cell_count >= 4) {
                    rec.rpm = rep.cells[0].value;
                    rec.valid_mask |= CAN_BIT_RPM;
                    s_state.rpm = rec.rpm;
                    s_state.can_valid_mask |= CAN_BIT_RPM;
                    s_state.load_pct = rep.cells[1].value;
                    rec.pedal_pct = rep.cells[2].value;
                    rec.valid_mask |= CAN_BIT_PEDAL;
                    s_state.pedal_pct = rec.pedal_pct;
                    s_state.can_valid_mask |= CAN_BIT_PEDAL;
                    rec.thr_pct = rep.cells[3].value;
                    rec.valid_mask |= CAN_BIT_THR;
                    s_state.thr_pct = rec.thr_pct;
                    s_state.can_valid_mask |= CAN_BIT_THR;
                } else if (grp == 115 && rep.cell_count >= 4) {
                    rec.rpm = rep.cells[0].value;
                    rec.valid_mask |= CAN_BIT_RPM;
                    s_state.rpm = rec.rpm;
                    s_state.can_valid_mask |= CAN_BIT_RPM;
                    s_state.load_pct = rep.cells[1].value;
                    s_state.spec_boost_mbar = rep.cells[2].value;
                    float act_mbar = rep.cells[3].value;
                    rec.map_kpa = act_mbar * 0.1f;
                    rec.valid_mask |= CAN_BIT_MAP;
                    s_state.map_kpa = rec.map_kpa;
                    s_state.boost_psi = (rec.map_kpa - AMBIENT_PRESSURE_KPA) * 0.1450377f;
                    s_state.can_valid_mask |= CAN_BIT_MAP;
                } else if (grp == 118 && rep.cell_count >= 4) {
                    rec.rpm = rep.cells[0].value;
                    rec.valid_mask |= CAN_BIT_RPM;
                    s_state.rpm = rec.rpm;
                    s_state.can_valid_mask |= CAN_BIT_RPM;
                    rec.iat_c = rep.cells[1].value;
                    rec.valid_mask |= CAN_BIT_IAT;
                    s_state.iat_c = rec.iat_c;
                    s_state.can_valid_mask |= CAN_BIT_IAT;
                    s_state.n75_pct = rep.cells[2].value;
                    float act_mbar = rep.cells[3].value;
                    rec.map_kpa = act_mbar * 0.1f;
                    rec.valid_mask |= CAN_BIT_MAP;
                    s_state.map_kpa = rec.map_kpa;
                    s_state.boost_psi = (rec.map_kpa - AMBIENT_PRESSURE_KPA) * 0.1450377f;
                    s_state.can_valid_mask |= CAN_BIT_MAP;
                } else {
                    /* Custom / carousel group: decode known named fields AND log raw REC_KWP */
                    if (grp == 4 && rep.cell_count >= 3) {
                        rec.ecu_v = rep.cells[1].value;
                        s_state.ecu_v = rec.ecu_v;
                        s_state.can_valid_mask |= CAN_BIT_ECUV;
                        rec.coolant_c = rep.cells[2].value;
                        s_state.coolant_c = rec.coolant_c;
                        s_state.can_valid_mask |= CAN_BIT_COOLANT;
                    } else if (grp == 3 && rep.cell_count >= 4) {
                        rec.timing_deg = rep.cells[3].value;
                        s_state.timing_deg = rec.timing_deg;
                        s_state.can_valid_mask |= CAN_BIT_TIMING;
                    }
                    rec.type = REC_KWP;
                    rec.can_id = grp;
                    uint8_t cc = rep.cell_count > 4 ? 4 : rep.cell_count;
                    rec.can_dlc = (uint8_t)((bmask << 4) | cc);
                    for (uint8_t c = 0; c < 4; c++) {
                        rec.kwp_vals[c] = (c < rep.cell_count) ? rep.cells[c].value : 0.0f;
                    }
                    if (rep.cells[0].type == 0x01) {
                        s_state.rpm = rep.cells[0].value;
                        s_state.can_valid_mask |= CAN_BIT_RPM;
                    }
                }
                app_state_unlock();
                log_ring_push(&rec);
            } else if (grp_res == TP20_RES_UNSUP) {
                /* Group unsupported by ECU (e.g. 130/134/230) — back off THIS group for 30 s, keep session alive! */
                grp_skip_until_us[grp] = esp_timer_get_time() + 30000000ULL;
                ESP_LOGW(TAG, "Group %03u unsupported/empty — skipping for 30 s (keeping TP20 alive)", grp);
            } else if (++tp20_fail_streak >= 3) {
                /* Probe once with 0xA3 keepalive before tearing down Turbo Mode */
                app_tp20_txn_lock();
                bool alive = tp20_keepalive(&can, &tp20);
                if (!alive) {
                    /* Explicit 0xA8 disconnect frees J533/MED9.1 channel immediately instead of ~8 s keepalive stall */
                    tp20_close(&can, &tp20);
                }
                app_tp20_txn_unlock();
                tp20_fail_streak = 0;
                if (alive) {
                    ESP_LOGW(TAG, "TP20 hiccup recovered via 0xA3 keepalive");
                } else {
                    ESP_LOGW(TAG, "TP20 session lost, sent 0xA8 & reconnecting...");
                    app_state_lock();
                    s_state.can.state = SUBSYS_NO_DATA;
                    snprintf(s_state.can.detail, 24, "TP20 RECONN");
                    app_state_unlock();
                    vTaskDelay(pdMS_TO_TICKS(50));
                }
            }

            now = esp_timer_get_time();
            if (now - rate_window_us >= 1000000ULL) {
                uint8_t eflg = 0, tec = 0, rec_e = 0, txb0 = 0, canstat = 0;
                mcp2515_read_errors(&can, &eflg, &tec, &rec_e, &txb0, &canstat);
                telemetry_snapshot_t snap;
                app_state_get(&snap);
                ESP_LOGI(TAG, "LIVE TP20%s: RPM=%.0f LOAD=%.1f%% SPEC=%.0fmbar ACT=%.0fmbar(%+.1fPSI) MAF=%.2fg/s INJ=%.2fms IAT=%.1fC N75=%.1f%% | IMU=%luHZ SD=%luKB DRP=%lu GRP=%luHZ E=%02X",
                         snap.tp20_turbo ? "[TURBO]" : "",
                         snap.rpm, snap.load_pct, snap.spec_boost_mbar, snap.map_kpa * 10.0f, snap.boost_psi,
                         snap.maf_gs, snap.inj_ms, snap.iat_c, snap.n75_pct,
                         (unsigned long)snap.imu_hz, (unsigned long)(snap.sd_bytes_written / 1024),
                         (unsigned long)snap.ring_drops, (unsigned long)rx_count, eflg);
                app_state_lock();
                s_state.can_hz = rx_count;
                s_state.can_eflg = eflg;
                s_state.can_tec = tec;
                s_state.can_rec = rec_e;
                app_state_unlock();
                rx_count = 0;
                rate_window_us = now;
            }
            continue;
        }

        /* Send next OBD-II request unless passive/sniffer mode */
        if (!passive_mode) {
            uint8_t pid;
            if (!pid_caps_queried && cycle < 3) {
                static const uint8_t CAPS_PIDS[3] = { 0x00, 0x20, 0x40 };
                pid = CAPS_PIDS[cycle];
                if (cycle == 2) pid_caps_queried = true;
            } else if ((cycle % 10) == 9) {
                pid = SLOW_PIDS[slow_idx++ % (sizeof(SLOW_PIDS) / sizeof(SLOW_PIDS[0]))];
            } else {
                pid = FAST_PIDS[fast_idx++ % (sizeof(FAST_PIDS) / sizeof(FAST_PIDS[0]))];
            }
            /* Query supported PIDs on 0x7E0; alternate 0x7DF/0x7E0 thereafter */
            uint32_t tx_id = (!pid_caps_queried || (cycle & 1)) ? 0x7E0 : 0x7DF;
            cycle++;
            can_frame_t req = {
                .id = tx_id,
                .dlc = 8,
                .data = { 0x02, 0x01, pid, 0x00, 0x00, 0x00, 0x00, 0x00 },
            };
            if (mcp2515_send_frame(&can, &req) == ESP_OK) tx_ok++;
            else tx_busy++;
        }

        /* Drain incoming frames for up to 20 ms */
        uint64_t deadline = esp_timer_get_time() + 20000ULL;
        while (esp_timer_get_time() < deadline) {
            can_frame_t f;
            if (mcp2515_read_frame(&can, &f)) {
                rx_count++;
                uint64_t ts = esp_timer_get_time();
                if (f.id >= 0x7E8 && f.id <= 0x7EF) {
                    /* Log supported-PID bitmask replies (0x00, 0x20, 0x40) once cleanly */
                    if (f.dlc >= 7 && f.data[1] == 0x41 && (f.data[2] == 0x00 || f.data[2] == 0x20 || f.data[2] == 0x40)) {
                        ESP_LOGI(TAG, "OBD CAPS 0x%03lX PID 0x%02X: %02X %02X %02X %02X",
                                 (unsigned long)f.id, f.data[2],
                                 f.data[3], f.data[4], f.data[5], f.data[6]);
                    }
                    log_record_t rec = { .t_us = ts, .type = REC_CAN };
                    app_state_lock();
                    decode_obd_pid(&f, &rec, &s_state);
                    s_state.can_last_us = ts;
                    s_state.can.state = SUBSYS_OK;
                    snprintf(s_state.can.detail, 24, "OBD OK 8MHZ");
                    app_state_unlock();
                    if (rec.valid_mask) log_ring_push(&rec);
                } else {
                    /* VW TP 2.0 channel setup detection (0x200 req, 0x201..0x20F ECU reply) */
                    bool is_tp20_setup = (f.id == 0x200) || (f.id >= 0x201 && f.id <= 0x20F);
                    bool is_tp20_dyn = (tp20_ecu_rx && f.id == tp20_ecu_rx) ||
                                       (tp20_tester_rx && f.id == tp20_tester_rx);

                    if (is_tp20_setup && f.dlc >= 7 && f.data[1] == 0xD0) {
                        uint32_t rxid = (uint32_t)f.data[2] | ((uint32_t)(f.data[3] & 0x07) << 8);
                        uint32_t txid = (uint32_t)f.data[4] | ((uint32_t)(f.data[5] & 0x07) << 8);
                        tp20_tester_rx = rxid;
                        tp20_ecu_rx = txid;
                        ESP_LOGI(TAG, "TP20 SETUP 0x%03lX: dest=0x%02X tester_rx=0x%03lX ecu_rx=0x%03lX app=0x%02X",
                                 (unsigned long)f.id, f.data[0],
                                 (unsigned long)tp20_tester_rx, (unsigned long)tp20_ecu_rx, f.data[6]);
#if CAN_SNIFF_TP20
                        mcp2515_set_tp20_dyn_filters(&can, tp20_tester_rx, tp20_ecu_rx, true);
#endif
                    }

                    if (is_tp20_setup || is_tp20_dyn || (CAN_SNIFF_TP20 && !is_vw_broadcast_id(f.id))) {
                        tp20_count++;
                        ESP_LOGI(TAG, "TP20 %s 0x%03lX [%u]: %02X %02X %02X %02X %02X %02X %02X %02X",
                                 (f.id == tp20_ecu_rx || f.id == 0x200) ? "TX->" : "<-RX",
                                 (unsigned long)f.id, f.dlc,
                                 f.data[0], f.data[1], f.data[2], f.data[3],
                                 f.data[4], f.data[5], f.data[6], f.data[7]);
                        log_record_t tr = { .t_us = ts, .type = REC_TP20, .can_id = f.id, .can_dlc = f.dlc };
                        memcpy(tr.can_data, f.data, f.dlc);
                        log_ring_push(&tr);
                        if (CAN_SNIFF_TP20) {
                            app_state_lock();
                            s_state.can.state = SUBSYS_OK;
                            s_state.can_last_us = ts;
                            snprintf(s_state.can.detail, 24, "TP20:%lu 0x%03lX", (unsigned long)tp20_count, (unsigned long)f.id);
                            app_state_unlock();
                        }
                    } else if (!is_vw_broadcast_id(f.id)) {
                        rx_non_obd++;
                        last_rx_id = f.id;
                        bool seen = false;
                        for (uint8_t i = 0; i < seen_log_count; i++) {
                            if (seen_ids[i] == f.id) { seen = true; break; }
                        }
                        if (!seen && seen_log_count < 16) {
                            seen_ids[seen_log_count++] = f.id;
                            ESP_LOGI(TAG, "CAN RX ID=0x%03lX dlc=%u data=[%02X %02X %02X %02X %02X %02X %02X %02X]",
                                     (unsigned long)f.id, f.dlc,
                                     f.data[0], f.data[1], f.data[2], f.data[3],
                                     f.data[4], f.data[5], f.data[6], f.data[7]);
                        }
                    } else {
                        rx_non_obd++;
                        last_rx_id = f.id;
                    }
                }
            } else {
                vTaskDelay(pdMS_TO_TICKS(2));
            }
        }

        now = esp_timer_get_time();
        if (now - rate_window_us >= 1000000ULL) {
            uint8_t eflg = 0, tec = 0, rec_e = 0, txb0 = 0, canstat = 0;
            mcp2515_read_errors(&can, &eflg, &tec, &rec_e, &txb0, &canstat);
            if (s_state.can.state == SUBSYS_OK && !CAN_SNIFF_TP20) {
                telemetry_snapshot_t snap;
                app_state_get(&snap);
                ESP_LOGI(TAG, "LIVE OBD [0x%03X]: RPM=%.0f SPD=%.1fkm/h MAP=%.1fkPa(%+.1fPSI) MAF=%.2fg/s THR=%.1f%% PED=%.1f%% IAT=%.0fC TIM=%.1f CLT=%.0fC V=%.2f | IMU=%luHZ SD=%luKB DRP=%lu CAN=%luHZ E=%02X",
                         snap.can_valid_mask, snap.rpm, snap.speed_kph, snap.map_kpa, snap.boost_psi,
                         snap.maf_gs, snap.thr_pct, snap.pedal_pct, snap.iat_c, snap.timing_deg,
                         snap.coolant_c, snap.ecu_v,
                         (unsigned long)snap.imu_hz, (unsigned long)(snap.sd_bytes_written / 1024),
                         (unsigned long)snap.ring_drops, (unsigned long)rx_count, eflg);
            } else {
                ESP_LOGI(TAG, "CAN DIAG: stat=0x%02X txb0=0x%02X eflg=0x%02X tec=%u rec=%u tx=%lu busy=%lu rx=%lu (nonOBD=%lu tp20=%lu last=0x%03lX)",
                         canstat, txb0, eflg, tec, rec_e,
                         (unsigned long)tx_ok, (unsigned long)tx_busy,
                         (unsigned long)rx_count, (unsigned long)rx_non_obd,
                         (unsigned long)tp20_count, (unsigned long)last_rx_id);
            }
            app_state_lock();
            s_state.can_hz = rx_count;
            s_state.can_eflg = eflg;
            s_state.can_tec = tec;
            s_state.can_rec = rec_e;
            if (s_state.can.state == SUBSYS_NO_DATA && rx_non_obd == 0) {
                snprintf(s_state.can.detail, 24, "T:%u R:%u TX:%02X", tec, rec_e, txb0);
            }
            if (now - s_state.can_last_us > 2000000ULL && s_state.can.state == SUBSYS_OK) {
                s_state.can.state = SUBSYS_NO_DATA;
                snprintf(s_state.can.detail, 24, "NO OBD RESP");
            }
            app_state_unlock();
            rx_count = 0;
            tx_ok = 0;
            tx_busy = 0;
            rate_window_us = now;
        }
    }
}

/* ---- Button task: short press = cycle page, long press (>=600 ms) = sync mark ---- */
static void button_task(void *arg) {
    (void)arg;
    bool prev_down = false;
    uint64_t down_us = 0;
    bool long_fired = false;

    while (1) {
        bool down = (gpio_get_level(BTN_MARK_GPIO) == 0);
        uint64_t now = esp_timer_get_time();
        if (down && !prev_down) {
            down_us = now;
            long_fired = false;
        } else if (down && !long_fired && (now - down_us) >= 600000ULL) {
            long_fired = true;
            app_trigger_sync_mark();
        } else if (!down && prev_down && !long_fired && (now - down_us) >= 30000ULL) {
            app_state_lock();
            s_state.page = (uint8_t)((s_state.page + 1) % 5);
            app_state_unlock();
        }
        prev_down = down;
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

void app_main(void) {
    s_state_mux = xSemaphoreCreateMutex();
    s_spi3_mux = xSemaphoreCreateMutex();
    s_tp20_txn_mux = xSemaphoreCreateMutex();
    memset(&s_state, 0, sizeof(s_state));
    s_state.boot_us = esp_timer_get_time();
#if GPS_ENABLED
    s_state.gps.state = SUBSYS_INIT;
    snprintf(s_state.gps.detail, 24, "PROBE UART1");
#else
    s_state.gps.state = SUBSYS_STAGE1_NONE;
    snprintf(s_state.gps.detail, 24, "NONE (STG1)");
#endif
    s_state.disp.state = SUBSYS_INIT;
    s_state.imu.state  = SUBSYS_INIT;
    s_state.can.state  = SUBSYS_INIT;
    s_state.sd.state   = SUBSYS_INIT;

    esp_err_t nvs_err = nvs_flash_init();
    if (nvs_err == ESP_ERR_NVS_NO_FREE_PAGES || nvs_err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        nvs_flash_erase();
        nvs_flash_init();
    }

    /* Load persisted TP 2.0 core groups + 4-bit block masks + carousel toggle from NVS
     * Default boot profile: FAST Core [002, 054, 115] + SLOW Carousel ON (~3 Hz) */
    uint8_t def_groups[3] = { 2, 54, 115 };
    uint8_t nvs_groups[APP_MAX_GROUPS] = { 0 };
    uint8_t nvs_masks[APP_MAX_GROUPS] = { 0x0F, 0x0F, 0x0F, 0x0F, 0x0F, 0x0F };
    size_t nvs_len = sizeof(nvs_groups);
    size_t mask_len = sizeof(nvs_masks);
    uint8_t car_val = 1; /* ON by default */
    nvs_handle_t cfg_h;
    bool loaded_groups = false;
    if (nvs_open("gli_cfg", NVS_READONLY, &cfg_h) == ESP_OK) {
        if (nvs_get_blob(cfg_h, "groups", nvs_groups, &nvs_len) == ESP_OK &&
            nvs_len >= 1 && nvs_len <= APP_MAX_GROUPS) {
            loaded_groups = true;
            if (nvs_get_blob(cfg_h, "bmasks", nvs_masks, &mask_len) != ESP_OK || mask_len != nvs_len) {
                for (size_t i = 0; i < nvs_len; i++) nvs_masks[i] = 0x0F;
            }
        }
        nvs_get_u8(cfg_h, "carousel", &car_val);
        nvs_close(cfg_h);
    }
    if (loaded_groups) {
        app_groups_set_masked(nvs_groups, nvs_masks, (uint8_t)nvs_len, false);
    } else {
        app_groups_set_masked(def_groups, NULL, 3, false);
    }
    app_carousel_set(car_val != 0, false);

    /* Restore last saved DTC scan from NVS so quick checks survive power cycles */
    if (nvs_open("gli_cfg", NVS_READONLY, &cfg_h) == ESP_OK) {
        uint8_t dcnt = 0;
        uint32_t dts = 0;
        if (nvs_get_u8(cfg_h, "dtc_cnt", &dcnt) == ESP_OK && dcnt <= APP_MAX_DTCS) {
            nvs_get_u32(cfg_h, "dtc_ts", &dts);
            size_t dbytes = dcnt * sizeof(app_dtc_t);
            bool ok = (dcnt == 0);
            if (dcnt > 0 && nvs_get_blob(cfg_h, "dtcs", s_state.dtcs, &dbytes) == ESP_OK) {
                ok = true;
            }
            if (ok) {
                s_state.dtc_has_read = true;
                s_state.dtc_from_nvs = true;
                s_state.dtc_count = dcnt;
                s_state.dtc_read_uptime_s = dts;
                snprintf(s_state.dtc_msg, sizeof(s_state.dtc_msg),
                         "Last saved scan: %u code(s).", dcnt);
                ESP_LOGI(TAG, "Restored %u saved DTC(s) from NVS", dcnt);
            }
        }
        nvs_close(cfg_h);
    }

    /* Allocate ring buffer in Octal PSRAM (fallback cleanly to SRAM) */
    size_t psram_bytes = LOG_RING_CAP_PSRAM * sizeof(log_record_t);
    s_ring = (log_record_t *)heap_caps_malloc(psram_bytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (s_ring) {
        s_ring_cap = LOG_RING_CAP_PSRAM;
        s_state.psram_active = true;
        ESP_LOGI(TAG, "Ring buffer: %lu recs (%u KB) in Octal PSRAM",
                 (unsigned long)s_ring_cap, (unsigned)(psram_bytes / 1024));
    } else {
        size_t sram_bytes = LOG_RING_CAP_SRAM * sizeof(log_record_t);
        s_ring = (log_record_t *)heap_caps_malloc(sram_bytes, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
        s_ring_cap = s_ring ? LOG_RING_CAP_SRAM : 0;
        s_state.psram_active = false;
        ESP_LOGW(TAG, "PSRAM unavailable; fallback ring buffer: %lu recs in internal SRAM",
                 (unsigned long)s_ring_cap);
    }

    /* Drive all SPI CS lines HIGH BEFORE initializing shared buses */
    gpio_config_t cs_io = {
        .pin_bit_mask = (1ULL << DISP_CS_GPIO) | (1ULL << SD_CS_GPIO)
#if !CAN_USE_TWAI
            | (1ULL << CAN_CS_GPIO)
#endif
        ,
        .mode = GPIO_MODE_OUTPUT,
    };
    gpio_config(&cs_io);
    gpio_set_level(DISP_CS_GPIO, 1);
#if !CAN_USE_TWAI
    gpio_set_level(CAN_CS_GPIO, 1);
#endif
    gpio_set_level(SD_CS_GPIO, 1);

    /* Configure BTN_MARK_GPIO once before spawning tasks */
    gpio_config_t btn_io = {
        .pin_bit_mask = (1ULL << BTN_MARK_GPIO),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
    };
    gpio_config(&btn_io);

    /* Shared GPIO ISR service for IMU INT1 (GPIO6) and GPS PPS (GPIO42) */
    esp_err_t isr_err = gpio_install_isr_service(0);
    if (isr_err != ESP_OK && isr_err != ESP_ERR_INVALID_STATE) {
        ESP_LOGW(TAG, "gpio_install_isr_service failed: %s", esp_err_to_name(isr_err));
    }

    /* Init SPI2 (FSPI): Display (write-only unless SD_USE_SHARED_SPI2=1) */
    spi_bus_config_t disp_bus = {
        .mosi_io_num = DISP_MOSI_GPIO,
        .miso_io_num = SD_USE_SHARED_SPI2 ? BUS_MISO_GPIO : -1,
        .sclk_io_num = DISP_SCLK_GPIO,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = 4096,
    };
    spi_bus_initialize(DISP_SPI_HOST, &disp_bus, SPI_DMA_CH_AUTO);

    if (ssd1351_init(DISP_SPI_HOST) == ESP_OK) {
        s_state.disp.state = SUBSYS_OK;
        snprintf(s_state.disp.detail, 24, "SSD1351 128x128");
    } else {
        s_state.disp.state = SUBSYS_ERROR;
        snprintf(s_state.disp.detail, 24, "SPI2 INIT ERR");
    }

    /* Init SPI3 (HSPI): MCP2515 (+ SD unless SD_USE_SHARED_SPI2=1) */
    spi_bus_config_t bus3 = {
        .mosi_io_num = BUS_MOSI_GPIO,
        .miso_io_num = BUS_MISO_GPIO,
        .sclk_io_num = BUS_SCLK_GPIO,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = 4096,
    };
    spi_bus_initialize(BUS_SPI_HOST, &bus3, SPI_DMA_CH_AUTO);

    /* Init I2C0: SparkFun Micro ISM330DHCX (Qwiic) */
    i2c_master_bus_handle_t i2c_bus = NULL;
    i2c_master_bus_config_t i2c_cfg = {
        .i2c_port = IMU_I2C_PORT,
        .sda_io_num = IMU_I2C_SDA_GPIO,
        .scl_io_num = IMU_I2C_SCL_GPIO,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    if (i2c_new_master_bus(&i2c_cfg, &i2c_bus) != ESP_OK) {
        ESP_LOGW(TAG, "I2C0 bus init failed — ISM330DHCX disabled");
        i2c_bus = NULL;
    }

    ESP_LOGI(TAG, "Mk5 GLI Logger %s booted (" LOGGER_PWR_LABEL ", %s, %s, SSD1351)",
             LOGGER_FW_VERSION,
             CAN_USE_TWAI ? "TWAI VP230" : "MCP2515 8MHz",
             GPS_ENABLED ? "M10-25Q 10Hz" : "NO GPS");

    /* Start Wi-Fi SoftAP (GLI-Logger / 192.168.4.1) & embedded mobile web UI */
    web_ui_start();

    spi_host_device_t sd_host = SD_USE_SHARED_SPI2 ? DISP_SPI_HOST : BUS_SPI_HOST;

    /* Core 1: real-time acquisition (8192 stack gives FATFS headroom for on-demand SCAN_01.CSV) */
    xTaskCreatePinnedToCore(imu_task, "imu_task", 4096, i2c_bus, 6, NULL, 1);
    xTaskCreatePinnedToCore(can_task, "can_task", 8192, NULL,    5, NULL, 1);
#if GPS_ENABLED
    xTaskCreatePinnedToCore(gps_m10_task, "gps_task", 6144, NULL, 4, NULL, 1);
#endif
    xTaskCreatePinnedToCore(button_task, "btn_task", 2048, NULL, 4, NULL, 1);

    /* Core 0: SD flush & 128x128 OLED rendering */
    xTaskCreatePinnedToCore(sd_logger_task, "sd_task", 8192, (void *)(uintptr_t)sd_host, 4, NULL, 0);
    xTaskCreatePinnedToCore(ssd1351_task,   "disp_task", 4096, NULL, 3, NULL, 0);
}
