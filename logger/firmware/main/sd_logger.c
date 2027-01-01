#include "sd_logger.h"
#include "app_state.h"
#include "board_config.h"
#include "driver/sdspi_host.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_vfs_fat.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs.h"
#include "nvs_flash.h"
#include "sdmmc_cmd.h"
#include <errno.h>
#include <stdio.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>

static const char *TAG = "sd_logger";

static uint32_t next_log_index(void) {
    nvs_handle_t h;
    uint32_t idx = 1;
    if (nvs_open("gli_log", NVS_READWRITE, &h) == ESP_OK) {
        nvs_get_u32(h, "seq", &idx);
        uint32_t next = idx + 1;
        nvs_set_u32(h, "seq", next);
        nvs_commit(h);
        nvs_close(h);
    }
    return idx;
}

static void update_free_space(sd_logger_t *sd) {
    uint64_t total = 0, free_b = 0;
    app_spi3_lock();
    esp_err_t err = esp_vfs_fat_info(SD_MOUNT_POINT, &total, &free_b);
    app_spi3_unlock();
    if (err == ESP_OK) {
        sd->free_mb = (uint32_t)(free_b / (1024ULL * 1024ULL));
    }
}

esp_err_t sd_logger_mount(sd_logger_t *sd, spi_host_device_t host_slot) {
    memset(sd, 0, sizeof(*sd));

    esp_vfs_fat_sdmmc_mount_config_t mount_cfg = {
        .format_if_mount_failed = false,
        .max_files = 4,
        .allocation_unit_size = 16 * 1024,
    };
    sdmmc_host_t host = SDSPI_HOST_DEFAULT();
    host.slot = host_slot;
    host.max_freq_khz = SD_SPI_CLOCK_KHZ;

    sdspi_device_config_t slot_cfg = SDSPI_DEVICE_CONFIG_DEFAULT();
    slot_cfg.gpio_cs = SD_CS_GPIO;
    slot_cfg.host_id = host_slot;

    sdmmc_card_t *card = NULL;
    app_spi3_lock();
    esp_err_t err = esp_vfs_fat_sdspi_mount(SD_MOUNT_POINT, &host, &slot_cfg, &mount_cfg, &card);
    if (err == ESP_OK) {
        mkdir(SD_MOUNT_POINT "/logs", 0775);
    }
    app_spi3_unlock();
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "SD card mount failed (%s) — continuing without SD", esp_err_to_name(err));
        return err;
    }

    sd->mounted = true;
    sd->card = card;

    uint32_t idx = next_log_index();
    snprintf(sd->filename, sizeof(sd->filename), "LOG_%04lu.CSV", (unsigned long)(idx % 10000));
    snprintf(sd->full_path, sizeof(sd->full_path), SD_MOUNT_POINT "/logs/%s", sd->filename);
    update_free_space(sd);

    ESP_LOGI(TAG, "SD mounted: %s (%lu MB free)", sd->full_path, (unsigned long)sd->free_mb);
    return ESP_OK;
}

void sd_logger_unmount(sd_logger_t *sd) {
    if (sd && sd->mounted && sd->card) {
        app_spi3_lock();
        esp_vfs_fat_sdcard_unmount(SD_MOUNT_POINT, (sdmmc_card_t *)sd->card);
        app_spi3_unlock();
        sd->card = NULL;
        sd->mounted = false;
    }
}

static size_t format_record(const log_record_t *r, char *buf, size_t cap) {
    if (r->type == REC_IMU) {
        return (size_t)snprintf(buf, cap,
            "%llu,%lu,IMU,%.4f,%.4f,%.4f,,,,,,,,,,,,,,,%.2f,%.2f,%.2f,%.2f\n",
            (unsigned long long)r->t_us, (unsigned long)r->seq,
            r->ax_g, r->ay_g, r->az_g,
            r->gx_dps, r->gy_dps, r->gz_dps, r->imu_temp_c);
    }
    if (r->type == REC_MARK) {
        return (size_t)snprintf(buf, cap,
            "%llu,%lu,MARK,%.4f,%.4f,%.4f,,,,,,,,,,,1,,,,%.2f,%.2f,%.2f,%.2f\n",
            (unsigned long long)r->t_us, (unsigned long)r->seq,
            r->ax_g, r->ay_g, r->az_g,
            r->gx_dps, r->gy_dps, r->gz_dps, r->imu_temp_c);
    }
    if (r->type == REC_TP20) {
        return (size_t)snprintf(buf, cap,
            "%llu,%lu,TP20,0x%03lX,%u,%02X%02X%02X%02X%02X%02X%02X%02X,,,,,,,,,,,0,,,,,,,\n",
            (unsigned long long)r->t_us, (unsigned long)r->seq,
            (unsigned long)r->can_id, r->can_dlc,
            r->can_data[0], r->can_data[1], r->can_data[2], r->can_data[3],
            r->can_data[4], r->can_data[5], r->can_data[6], r->can_data[7]);
    }
    if (r->type == REC_GPS) {
        return (size_t)snprintf(buf, cap,
            "%llu,%lu,GPS,,,,,%.1f,,,,,,,,,0,%.7f,%.7f,%lu,,,,\n",
            (unsigned long long)r->t_us, (unsigned long)r->seq,
            r->speed_kph, r->gps_lat_deg, r->gps_lon_deg, (unsigned long)r->gps_ms);
    }
    if (r->type == REC_PPS) {
        /* 24 columns exact: gps_ms col carries measured inter-PPS interval in microseconds */
        return (size_t)snprintf(buf, cap,
            "%llu,%lu,PPS,,,,,,,,,,,,,,0,,,%lu,,,,\n",
            (unsigned long long)r->t_us, (unsigned long)r->seq,
            (unsigned long)r->gps_ms);
    }
    if (r->type == REC_KWP) {
        uint8_t mask = (uint8_t)((r->can_dlc >> 4) & 0x0F);
        if (mask == 0) mask = 0x0F;
        char c0[16] = "", c1[16] = "", c2[16] = "", c3[16] = "";
        if (mask & 0x01) snprintf(c0, sizeof(c0), "%.3f", r->kwp_vals[0]);
        if (mask & 0x02) snprintf(c1, sizeof(c1), "%.3f", r->kwp_vals[1]);
        if (mask & 0x04) snprintf(c2, sizeof(c2), "%.3f", r->kwp_vals[2]);
        if (mask & 0x08) snprintf(c3, sizeof(c3), "%.3f", r->kwp_vals[3]);
        return (size_t)snprintf(buf, cap,
            "%llu,%lu,KWP,%03lu,%s,%s,%s,%s,,,,,,,,,0,,,,,,,\n",
            (unsigned long long)r->t_us, (unsigned long)r->seq,
            (unsigned long)r->can_id, c0, c1, c2, c3);
    }
    /* REC_CAN */
    char s_rpm[16] = "", s_spd[16] = "", s_map[16] = "", s_maf[16] = "";
    char s_thr[16] = "", s_ped[16] = "", s_iat[16] = "", s_tim[16] = "";
    char s_clt[16] = "", s_vlt[16] = "";
    if (r->valid_mask & CAN_BIT_RPM)     snprintf(s_rpm, sizeof(s_rpm), "%.0f", r->rpm);
    if (r->valid_mask & CAN_BIT_SPEED)   snprintf(s_spd, sizeof(s_spd), "%.1f", r->speed_kph);
    if (r->valid_mask & CAN_BIT_MAP)     snprintf(s_map, sizeof(s_map), "%.1f", r->map_kpa);
    if (r->valid_mask & CAN_BIT_MAF)     snprintf(s_maf, sizeof(s_maf), "%.2f", r->maf_gs);
    if (r->valid_mask & CAN_BIT_THR)     snprintf(s_thr, sizeof(s_thr), "%.1f", r->thr_pct);
    if (r->valid_mask & CAN_BIT_PEDAL)   snprintf(s_ped, sizeof(s_ped), "%.1f", r->pedal_pct);
    if (r->valid_mask & CAN_BIT_IAT)     snprintf(s_iat, sizeof(s_iat), "%.1f", r->iat_c);
    if (r->valid_mask & CAN_BIT_TIMING)  snprintf(s_tim, sizeof(s_tim), "%.1f", r->timing_deg);
    if (r->valid_mask & CAN_BIT_COOLANT) snprintf(s_clt, sizeof(s_clt), "%.1f", r->coolant_c);
    if (r->valid_mask & CAN_BIT_ECUV)    snprintf(s_vlt, sizeof(s_vlt), "%.2f", r->ecu_v);

    return (size_t)snprintf(buf, cap,
        "%llu,%lu,CAN,,,,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s,,,,,,,,\n",
        (unsigned long long)r->t_us, (unsigned long)r->seq,
        s_rpm, s_spd, s_map, s_maf, s_thr, s_ped, s_iat, s_tim, s_clt, s_vlt);
}

static char s_batch[4096];

void sd_logger_task(void *arg) {
    spi_host_device_t host = (spi_host_device_t)(uintptr_t)arg;
    sd_logger_t sd = { 0 };
    FILE *fp = NULL;
    size_t batch_len = 0;
    uint64_t last_flush_us = esp_timer_get_time();
    uint64_t last_fsync_us = last_flush_us;
    uint64_t last_retry_us = 0;
    bool cluster_logged = false;

    while (1) {
        uint64_t now = esp_timer_get_time();

        if (!sd.mounted) {
            if (now - last_retry_us >= (uint64_t)SUBSYS_RETRY_MS * 1000ULL) {
                last_retry_us = now;
                app_state_lock();
                app_state_mut()->sd.state = SUBSYS_MISSING;
                snprintf(app_state_mut()->sd.detail, 24, "NO CARD / SPI");
                app_state_unlock();

                if (sd_logger_mount(&sd, host) == ESP_OK) {
                    app_spi3_lock();
                    fp = fopen(sd.full_path, "w");
                    if (fp) {
                        const char *hdr =
                            "# schema=gli_logger_v2,fw=" LOGGER_FW_VERSION
                            ",imu=ISM330DHCX_416Hz_16g_500dps"
#if CAN_USE_TWAI
                            ",can=TWAI_VP230_500k"
#else
                            ",can=MCP2515_8MHz_500k"
#endif
                            ",mount=cupholder"
#if GPS_ENABLED
                            ",gps=M10_25Q_10Hz\n"
#else
                            ",gps=none\n"
#endif
                            "t_us,seq,rec,ax_g,ay_g,az_g,rpm,speed_kph,map_kpa,maf_gs,"
                            "thr_pct,pedal_pct,iat_c,timing_deg,coolant_c,ecu_v,mark,"
                            "lat_deg,lon_deg,gps_ms,gx_dps,gy_dps,gz_dps,imu_temp_c\n";
                        size_t hl = strlen(hdr);
                        fwrite(hdr, 1, hl, fp);
                        fflush(fp);
                        fsync(fileno(fp));
                        app_spi3_unlock();
                        sd.bytes_written += (uint32_t)hl;
                        cluster_logged = false;

                        app_state_lock();
                        telemetry_snapshot_t *st = app_state_mut();
                        st->sd.state = SUBSYS_OK;
                        snprintf(st->sd.detail, 24, "%s", sd.filename);
                        snprintf(st->log_filename, sizeof(st->log_filename), "%s", sd.filename);
                        st->sd_free_mb = sd.free_mb;
                        app_state_unlock();
                    } else {
                        app_spi3_unlock();
                        ESP_LOGE(TAG, "fopen(%s) failed: errno=%d", sd.full_path, errno);
                        sd_logger_unmount(&sd);
                        app_state_lock();
                        app_state_mut()->sd.state = SUBSYS_ERROR;
                        snprintf(app_state_mut()->sd.detail, 24, "OPEN ERR %d", errno);
                        app_state_unlock();
                    }
                }
            }
            /* Drain ring buffer while unmounted so stats stay fresh and we don't log stale backlog */
            log_record_t drop_rec;
            while (log_ring_pop(&drop_rec)) {}
            vTaskDelay(pdMS_TO_TICKS(100));
            continue;
        }

        /* One-shot stamp of boot 17-Instruments reading once both SD & cluster are ready */
        if (!cluster_logged && fp && !app_sd_is_paused()) {
            telemetry_snapshot_t csnap;
            app_state_get(&csnap);
            if (csnap.cluster_valid) {
                char cline[160];
                int cl = snprintf(cline, sizeof(cline),
                    "# cluster: odo_km=%.1f,fuel_L=%.1f,fuel_kg=%.2f,fuel_ohm=%.1f,raw=%s\n",
                    csnap.odo_km, csnap.fuel_liters, csnap.fuel_mass_kg, csnap.fuel_ohm, csnap.cluster_raw);
                if (cl > 0 && batch_len + (size_t)cl < sizeof(s_batch)) {
                    memcpy(s_batch + batch_len, cline, (size_t)cl);
                    batch_len += (size_t)cl;
                    cluster_logged = true;
                }
            }
        }

        /* Pop records into 4 KB batch buffer */
        log_record_t rec;
        bool saw_mark = false;
        while (batch_len + 192 < sizeof(s_batch) && log_ring_pop(&rec)) {
            if (rec.type == REC_MARK) saw_mark = true;
            batch_len += format_record(&rec, s_batch + batch_len, sizeof(s_batch) - batch_len);
        }

        bool need_flush = batch_len > 0 &&
            (saw_mark || batch_len >= 2048 || (now - last_flush_us) >= (uint64_t)SD_FLUSH_INTERVAL_MS * 1000ULL);

        if (app_sd_is_paused()) {
            vTaskDelay(pdMS_TO_TICKS(25));
            continue;
        }

        if (need_flush && fp) {
            app_sd_set_wants_bus(true);
            app_tp20_txn_lock();
            app_spi3_lock();
            size_t written = fwrite(s_batch, 1, batch_len, fp);
            if (written != batch_len) {
                fclose(fp);
                app_spi3_unlock();
                app_tp20_txn_unlock();
                app_sd_set_wants_bus(false);
                ESP_LOGE(TAG, "SD write error (%u/%u), unmounting for retry", (unsigned)written, (unsigned)batch_len);
                fp = NULL;
                sd_logger_unmount(&sd);
                batch_len = 0;
                app_state_lock();
                app_state_mut()->sd.state = SUBSYS_ERROR;
                snprintf(app_state_mut()->sd.detail, 24, "WRITE ERR");
                app_state_unlock();
                continue;
            }
            sd.bytes_written += (uint32_t)written;
            batch_len = 0;
            last_flush_us = now;

            bool do_fsync = saw_mark || (now - last_fsync_us) >= (uint64_t)SD_FSYNC_INTERVAL_MS * 1000ULL;
            if (do_fsync) {
                fflush(fp);
                fsync(fileno(fp));
                last_fsync_us = now;
            }
            app_spi3_unlock();
            if (do_fsync) {
                update_free_space(&sd);
            }
            app_tp20_txn_unlock();
            app_sd_set_wants_bus(false);

            app_state_lock();
            telemetry_snapshot_t *st = app_state_mut();
            st->sd_bytes_written = sd.bytes_written;
            st->sd_free_mb = sd.free_mb;
            app_state_unlock();
        }

        vTaskDelay(pdMS_TO_TICKS(15));
    }
}
