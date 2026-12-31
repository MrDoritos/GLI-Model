#include "board_config.h"

#if CAN_USE_TWAI

#include "driver/twai.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "mcp2515.h"
#include <string.h>

static const char *TAG = "twai_can";
static bool s_installed = false;
static bool s_listen_only = false;

static esp_err_t twai_install_and_start(bool listen_only) {
    if (s_installed) {
        twai_stop();
        twai_driver_uninstall();
        s_installed = false;
    }

    twai_mode_t mode = listen_only ? TWAI_MODE_LISTEN_ONLY : TWAI_MODE_NORMAL;
    twai_general_config_t g_cfg = TWAI_GENERAL_CONFIG_DEFAULT(
        (gpio_num_t)CAN_TWAI_TX_GPIO,
        (gpio_num_t)CAN_TWAI_RX_GPIO,
        mode
    );
    g_cfg.tx_queue_len = 16;
    g_cfg.rx_queue_len = 32;
    g_cfg.alerts_enabled = TWAI_ALERT_BUS_OFF | TWAI_ALERT_ERR_PASS | TWAI_ALERT_RECOVERY_IN_PROGRESS | TWAI_ALERT_BUS_RECOVERED;

    twai_timing_config_t t_cfg = TWAI_TIMING_CONFIG_500KBITS();
    twai_filter_config_t f_cfg = TWAI_FILTER_CONFIG_ACCEPT_ALL();

    esp_err_t err = twai_driver_install(&g_cfg, &t_cfg, &f_cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "twai_driver_install failed: %s", esp_err_to_name(err));
        return err;
    }
    err = twai_start();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "twai_start failed: %s", esp_err_to_name(err));
        twai_driver_uninstall();
        return err;
    }
    s_installed = true;
    s_listen_only = listen_only;
    ESP_LOGI(TAG, "TWAI (SN65HVD230/VP230) started: TX=GPIO%d RX=GPIO%d 500kbps mode=%s",
             CAN_TWAI_TX_GPIO, CAN_TWAI_RX_GPIO, listen_only ? "LISTEN_ONLY" : "NORMAL");
    return ESP_OK;
}

esp_err_t mcp2515_init(mcp2515_t *can, spi_host_device_t host, bool listen_only) {
    (void)host;
    memset(can, 0, sizeof(*can));
    esp_err_t err = twai_install_and_start(listen_only);
    if (err == ESP_OK) {
        can->ready = true;
    }
    return err;
}

void mcp2515_set_timing(mcp2515_t *can, uint8_t cnf1, uint8_t c2, uint8_t c3, bool listen_only) {
    (void)cnf1; (void)c2; (void)c3;
    if (s_installed && s_listen_only == listen_only) {
        can->ready = true;
        return;
    }
    if (twai_install_and_start(listen_only) == ESP_OK) {
        can->ready = true;
    }
}

bool mcp2515_loopback_selftest(mcp2515_t *can) {
    (void)can;
    /* Internal TWAI verified by hardware install; skip external bus self-test so we never disturb car */
    return s_installed;
}

void mcp2515_set_tp20_dyn_filters(mcp2515_t *can, uint32_t id1, uint32_t id2, bool listen_only) {
    (void)can; (void)id1; (void)id2; (void)listen_only;
    /* TWAI uses ACCEPT_ALL with 32-deep RX FIFO; software filter in main.c handles IDs cleanly */
}

esp_err_t mcp2515_send_frame(mcp2515_t *can, const can_frame_t *frame) {
    if (!can || !can->ready || !frame || frame->dlc > 8) return ESP_ERR_INVALID_STATE;
    twai_message_t msg = {
        .identifier = frame->id,
        .data_length_code = frame->dlc,
        .extd = 0,
        .rtr = 0,
    };
    memcpy(msg.data, frame->data, frame->dlc);
    esp_err_t err = twai_transmit(&msg, pdMS_TO_TICKS(15));
    if (err != ESP_OK) {
        twai_status_info_t st;
        if (twai_get_status_info(&st) == ESP_OK && st.state == TWAI_STATE_BUS_OFF) {
            ESP_LOGW(TAG, "TWAI BUS_OFF detected — initiating recovery");
            twai_initiate_recovery();
        }
    }
    return err;
}

bool mcp2515_read_frame(mcp2515_t *can, can_frame_t *out) {
    if (!can || !can->ready || !out) return false;
    twai_message_t msg;
    if (twai_receive(&msg, 0) != ESP_OK) return false;
    if (msg.extd || msg.rtr) return false;
    out->id = msg.identifier;
    out->dlc = msg.data_length_code > 8 ? 8 : msg.data_length_code;
    memcpy(out->data, msg.data, out->dlc);
    return true;
}

void mcp2515_read_errors(mcp2515_t *can, uint8_t *eflg, uint8_t *tec, uint8_t *rec, uint8_t *txb0ctrl, uint8_t *canstat) {
    (void)can;
    uint8_t fl = 0, t = 0, r = 0, cs = 0;
    if (s_installed) {
        twai_status_info_t st;
        if (twai_get_status_info(&st) == ESP_OK) {
            t = st.tx_error_counter > 255 ? 255 : (uint8_t)st.tx_error_counter;
            r = st.rx_error_counter > 255 ? 255 : (uint8_t)st.rx_error_counter;
            cs = (uint8_t)st.state;
            if (st.state == TWAI_STATE_BUS_OFF) {
                fl |= 0x20;
                twai_initiate_recovery();
            } else if (st.state == TWAI_STATE_STOPPED) {
                twai_start();
            }
            if (t >= 128) fl |= 0x10;
            if (r >= 128) fl |= 0x08;
            if (t >= 96 || r >= 96) fl |= 0x01;
        }
    }
    if (eflg)     *eflg = fl;
    if (tec)      *tec = t;
    if (rec)      *rec = r;
    if (txb0ctrl) *txb0ctrl = 0;
    if (canstat)  *canstat = cs;
}

void mcp2515_clear_eflg(mcp2515_t *can) {
    (void)can;
    if (s_installed) {
        uint32_t alerts = 0;
        twai_read_alerts(&alerts, 0);
    }
}

void mcp2515_deinit(mcp2515_t *can) {
    if (s_installed) {
        twai_stop();
        twai_driver_uninstall();
        s_installed = false;
    }
    if (can) can->ready = false;
}

#endif /* CAN_USE_TWAI */
