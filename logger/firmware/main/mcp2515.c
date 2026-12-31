#include "board_config.h"

#if !CAN_USE_TWAI

#include "mcp2515.h"
#include "app_state.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <string.h>

static const char *TAG = "mcp2515";

/* MCP2515 SPI opcodes */
#define CMD_RESET       0xC0
#define CMD_READ        0x03
#define CMD_WRITE       0x02
#define CMD_BITMOD      0x05
#define CMD_RTS_TXB0    0x81
#define CMD_READ_RXB0   0x90
#define CMD_READ_RXB1   0x94

/* MCP2515 registers */
#define REG_CANSTAT     0x0E
#define REG_CANCTRL     0x0F
#define REG_TEC         0x1C
#define REG_REC         0x1D
#define REG_CNF3        0x28
#define REG_CNF2        0x29
#define REG_CNF1        0x2A
#define REG_CANINTE     0x2B
#define REG_CANINTF     0x2C
#define REG_EFLG        0x2D
#define REG_TXB0CTRL    0x30
#define REG_TXB0SIDH    0x31
#define REG_RXB0CTRL    0x60
#define REG_RXB1CTRL    0x70

#define MODE_MASK       0xE0
#define MODE_NORMAL     0x00
#define MODE_LISTENONLY 0x60
#define MODE_CONFIG     0x80

/* Verified 8 MHz crystal @ 500 kbps: BRP=0 (TQ=250 ns), 1+2+3+2 = 8 TQ = 2 us (75% sample point, VW/Bosch spec) */
#define CNF1_8MHZ_500K  0x00
#define CNF2_8MHZ_500K  0x91
#define CNF3_8MHZ_500K  0x01

/* Serializes every SPI3_HOST transaction against Core 0 sdspi/FATFS */
static esp_err_t mcp_spi_tx(spi_device_handle_t spi, spi_transaction_t *t) {
    app_spi3_lock();
    esp_err_t err = spi_device_transmit(spi, t);
    app_spi3_unlock();
    return err;
}

static esp_err_t mcp_reset(spi_device_handle_t spi) {
    uint8_t cmd = CMD_RESET;
    spi_transaction_t t = { .length = 8, .tx_buffer = &cmd };
    return mcp_spi_tx(spi, &t);
}

static uint8_t mcp_read_reg(spi_device_handle_t spi, uint8_t reg) {
    uint8_t tx[3] = { CMD_READ, reg, 0x00 };
    uint8_t rx[3] = { 0 };
    spi_transaction_t t = { .length = 24, .tx_buffer = tx, .rx_buffer = rx };
    if (mcp_spi_tx(spi, &t) != ESP_OK) return 0xFF;
    return rx[2];
}

static void mcp_write_reg(spi_device_handle_t spi, uint8_t reg, uint8_t val) {
    uint8_t tx[3] = { CMD_WRITE, reg, val };
    spi_transaction_t t = { .length = 24, .tx_buffer = tx };
    mcp_spi_tx(spi, &t);
}

static void mcp_bitmod(spi_device_handle_t spi, uint8_t reg, uint8_t mask, uint8_t data) {
    uint8_t tx[4] = { CMD_BITMOD, reg, mask, data };
    spi_transaction_t t = { .length = 32, .tx_buffer = tx };
    mcp_spi_tx(spi, &t);
}

static bool mcp_set_mode(spi_device_handle_t spi, uint8_t mode) {
    mcp_bitmod(spi, REG_CANCTRL, MODE_MASK, mode);
    for (int i = 0; i < 20; i++) {
        if ((mcp_read_reg(spi, REG_CANSTAT) & MODE_MASK) == mode) return true;
        vTaskDelay(pdMS_TO_TICKS(2));
    }
    return false;
}

esp_err_t mcp2515_init(mcp2515_t *can, spi_host_device_t host, bool listen_only) {
    memset(can, 0, sizeof(*can));

    spi_device_interface_config_t dev_cfg = {
        .clock_speed_hz = CAN_SPI_CLOCK_HZ,
        .mode = 0,
        .spics_io_num = CAN_CS_GPIO,
        .queue_size = 4,
    };
    spi_device_handle_t spi = NULL;
    app_spi3_lock();
    esp_err_t err = spi_bus_add_device(host, &dev_cfg, &spi);
    app_spi3_unlock();
    if (err != ESP_OK) return err;

    mcp_reset(spi);
    vTaskDelay(pdMS_TO_TICKS(15));

    /* Probe: after reset MCP2515 must enter CONFIG mode (0x80) */
    uint8_t stat = mcp_read_reg(spi, REG_CANSTAT);
    if ((stat & MODE_MASK) != MODE_CONFIG) {
        ESP_LOGW(TAG, "MCP2515 not responding (CANSTAT=0x%02X; check wiring, 1k/2k divider & SD MISO)", stat);
        app_spi3_lock();
        spi_bus_remove_device(spi);
        app_spi3_unlock();
        return ESP_ERR_NOT_FOUND;
    }

    /* Bit timing for 8 MHz crystal @ 500 kbps */
    mcp_write_reg(spi, REG_CNF1, CNF1_8MHZ_500K);
    mcp_write_reg(spi, REG_CNF2, CNF2_8MHZ_500K);
    mcp_write_reg(spi, REG_CNF3, CNF3_8MHZ_500K);

    /* Receive valid frames only (RXM=00):
     * - OBD mode: hardware filter RXB0=0x7E8..0x7EF, RXB1=0x200..0x20F (eliminates 450Hz broadcast RX0OVR!)
     * - TP20 sniff mode: zero masks (accept all valid IDs so dynamic VCDS channels are captured) */
#if CAN_SNIFF_TP20 || CAN_USE_TP20
    /* Hardware-filtered TP 2.0: drops 450 Hz 0x280..0x588 spam in silicon (zero RX0OVR!).
     * RXB0: 0x200..0x20F (channel setup). RXB1: 0x300..0x30F, 0x740..0x74F, 0x7E0..0x7EF (plus dynamic!). */
    mcp_write_reg(spi, 0x20, (uint8_t)(0x7F0 >> 3));
    mcp_write_reg(spi, 0x21, (uint8_t)((0x7F0 & 0x07) << 5));
    mcp_write_reg(spi, 0x00, (uint8_t)(0x200 >> 3));
    mcp_write_reg(spi, 0x01, (uint8_t)((0x200 & 0x07) << 5));
    mcp_write_reg(spi, 0x04, (uint8_t)(0x200 >> 3));
    mcp_write_reg(spi, 0x05, (uint8_t)((0x200 & 0x07) << 5));

    mcp_write_reg(spi, 0x24, (uint8_t)(0x7F0 >> 3));
    mcp_write_reg(spi, 0x25, (uint8_t)((0x7F0 & 0x07) << 5));
    mcp_write_reg(spi, 0x08, (uint8_t)(0x300 >> 3));
    mcp_write_reg(spi, 0x09, (uint8_t)((0x300 & 0x07) << 5));
    mcp_write_reg(spi, 0x10, (uint8_t)(0x740 >> 3));
    mcp_write_reg(spi, 0x11, (uint8_t)((0x740 & 0x07) << 5));
    mcp_write_reg(spi, 0x14, (uint8_t)(0x7E0 >> 3));
    mcp_write_reg(spi, 0x15, (uint8_t)((0x7E0 & 0x07) << 5));
    mcp_write_reg(spi, 0x18, (uint8_t)(0x760 >> 3));
    mcp_write_reg(spi, 0x19, (uint8_t)((0x760 & 0x07) << 5));
#else
    /* RXM0 = 0x7F8 -> RXF0/1 = 0x7E8 (matches 0x7E8..0x7EF OBD-II ECU replies) */
    mcp_write_reg(spi, 0x20, (uint8_t)(0x7F8 >> 3));
    mcp_write_reg(spi, 0x21, (uint8_t)((0x7F8 & 0x07) << 5));
    mcp_write_reg(spi, 0x00, (uint8_t)(0x7E8 >> 3));
    mcp_write_reg(spi, 0x01, (uint8_t)((0x7E8 & 0x07) << 5));
    mcp_write_reg(spi, 0x04, (uint8_t)(0x7E8 >> 3));
    mcp_write_reg(spi, 0x05, (uint8_t)((0x7E8 & 0x07) << 5));
    /* RXM1 = 0x7F0 -> RXF2..5 = 0x200 (matches 0x200..0x20F VW TP 2.0 setup) */
    mcp_write_reg(spi, 0x24, (uint8_t)(0x7F0 >> 3));
    mcp_write_reg(spi, 0x25, (uint8_t)((0x7F0 & 0x07) << 5));
    mcp_write_reg(spi, 0x08, (uint8_t)(0x200 >> 3));
    mcp_write_reg(spi, 0x09, (uint8_t)((0x200 & 0x07) << 5));
    mcp_write_reg(spi, 0x10, (uint8_t)(0x200 >> 3));
    mcp_write_reg(spi, 0x11, (uint8_t)((0x200 & 0x07) << 5));
    mcp_write_reg(spi, 0x14, (uint8_t)(0x200 >> 3));
    mcp_write_reg(spi, 0x15, (uint8_t)((0x200 & 0x07) << 5));
    mcp_write_reg(spi, 0x18, (uint8_t)(0x200 >> 3));
    mcp_write_reg(spi, 0x19, (uint8_t)((0x200 & 0x07) << 5));
#endif
    mcp_write_reg(spi, REG_RXB0CTRL, 0x04);
    mcp_write_reg(spi, REG_RXB1CTRL, 0x00);
    mcp_write_reg(spi, REG_CANINTF, 0x00);
    mcp_write_reg(spi, REG_CANINTE, 0x03); /* RX0IF | RX1IF */

    /* Read-back verify timing register to guard against floating MISO */
    uint8_t cnf2 = mcp_read_reg(spi, REG_CNF2);
    if (cnf2 != CNF2_8MHZ_500K) {
        ESP_LOGW(TAG, "MCP2515 verify failed (CNF2=0x%02X != 0x%02X)", cnf2, CNF2_8MHZ_500K);
        app_spi3_lock();
        spi_bus_remove_device(spi);
        app_spi3_unlock();
        return ESP_ERR_INVALID_RESPONSE;
    }

    uint8_t target = listen_only ? MODE_LISTENONLY : MODE_NORMAL;
    if (!mcp_set_mode(spi, target)) {
        ESP_LOGW(TAG, "MCP2515 failed to enter %s mode", listen_only ? "LISTEN_ONLY" : "NORMAL");
        app_spi3_lock();
        spi_bus_remove_device(spi);
        app_spi3_unlock();
        return ESP_ERR_TIMEOUT;
    }

    can->spi = spi;
    can->ready = true;
    /* Dump key registers right after init + raw check */
    uint8_t c1 = mcp_read_reg(spi, REG_CNF1);
    uint8_t c2 = mcp_read_reg(spi, REG_CNF2);
    uint8_t c3 = mcp_read_reg(spi, REG_CNF3);
    uint8_t r0 = mcp_read_reg(spi, REG_RXB0CTRL);
    uint8_t r1 = mcp_read_reg(spi, REG_RXB1CTRL);
    ESP_LOGI(TAG, "MCP2515 online @ %d kHz SPI (CNF=%02X %02X %02X RXB=%02X/%02X, %s)",
             CAN_SPI_CLOCK_HZ / 1000, c1, c2, c3, r0, r1, listen_only ? "LISTEN_ONLY" : "NORMAL");
    return ESP_OK;
}

esp_err_t mcp2515_send_frame(mcp2515_t *can, const can_frame_t *frame) {
    if (!can || !can->ready || !frame) return ESP_ERR_INVALID_STATE;
    if (mcp_read_reg(can->spi, REG_TXB0CTRL) & 0x08) {
        return ESP_ERR_TIMEOUT; /* TXB0 busy */
    }

    uint8_t tx[15] = { 0 };
    tx[0] = CMD_WRITE;
    tx[1] = REG_TXB0SIDH;
    tx[2] = (uint8_t)(frame->id >> 3);
    tx[3] = (uint8_t)((frame->id & 0x07) << 5);
    tx[4] = 0;
    tx[5] = 0;
    uint8_t dlc = frame->dlc > 8 ? 8 : frame->dlc;
    tx[6] = dlc;
    memcpy(&tx[7], frame->data, dlc);

    spi_transaction_t t = { .length = (7 + dlc) * 8, .tx_buffer = tx };
    app_spi3_lock();
    esp_err_t err = spi_device_transmit(can->spi, &t);
    if (err == ESP_OK) {
        uint8_t rts = CMD_RTS_TXB0;
        spi_transaction_t rt = { .length = 8, .tx_buffer = &rts };
        err = spi_device_transmit(can->spi, &rt);
    }
    app_spi3_unlock();
    return err;
}

static bool read_rxb(spi_device_handle_t spi, uint8_t cmd, uint8_t clear_flag, can_frame_t *out) {
    (void)cmd;
    uint8_t base_reg = (clear_flag == 0x01) ? 0x61 : 0x71;
    uint8_t tx[15] = { 0 };
    uint8_t rx[15] = { 0 };
    tx[0] = CMD_READ;
    tx[1] = base_reg;
    spi_transaction_t t = { .length = 15 * 8, .tx_buffer = tx, .rx_buffer = rx };
    if (mcp_spi_tx(spi, &t) != ESP_OK) return false;

    uint32_t sidh = rx[2];
    uint32_t sidl = rx[3];
    if (sidl & 0x08) {
        mcp_bitmod(spi, REG_CANINTF, clear_flag, 0x00);
        return false;
    }
    out->id = (sidh << 3) | (sidl >> 5);
    uint8_t dlc = rx[6] & 0x0F;
    if (dlc > 8) dlc = 8;
    out->dlc = dlc;
    memcpy(out->data, &rx[7], dlc);
    mcp_bitmod(spi, REG_CANINTF, clear_flag, 0x00);
    return true;
}

bool mcp2515_read_frame(mcp2515_t *can, can_frame_t *out) {
    if (!can || !can->ready || !out) return false;
    uint8_t intf = mcp_read_reg(can->spi, REG_CANINTF);
    if (intf & 0x01) {
        return read_rxb(can->spi, CMD_READ_RXB0, 0x01, out);
    }
    if (intf & 0x02) {
        return read_rxb(can->spi, CMD_READ_RXB1, 0x02, out);
    }
    return false;
}

void mcp2515_read_errors(mcp2515_t *can, uint8_t *eflg, uint8_t *tec, uint8_t *rec, uint8_t *txb0ctrl, uint8_t *canstat) {
    if (!can || !can->ready) return;
    if (eflg)     *eflg     = mcp_read_reg(can->spi, REG_EFLG);
    if (tec)      *tec      = mcp_read_reg(can->spi, REG_TEC);
    if (rec)      *rec      = mcp_read_reg(can->spi, REG_REC);
    if (txb0ctrl) *txb0ctrl = mcp_read_reg(can->spi, REG_TXB0CTRL);
    if (canstat)  *canstat  = mcp_read_reg(can->spi, REG_CANSTAT);
}

void mcp2515_clear_eflg(mcp2515_t *can) {
    if (!can || !can->ready) return;
    mcp_write_reg(can->spi, REG_EFLG, 0x00);
}

void mcp2515_set_timing(mcp2515_t *can, uint8_t cnf1, uint8_t cnf2, uint8_t cnf3, bool listen_only) {
    if (!can || !can->ready) return;
    mcp_set_mode(can->spi, MODE_CONFIG);
    mcp_write_reg(can->spi, REG_CNF1, cnf1);
    mcp_write_reg(can->spi, REG_CNF2, cnf2);
    mcp_write_reg(can->spi, REG_CNF3, cnf3);
    mcp_write_reg(can->spi, REG_CANINTF, 0x00);
    mcp_write_reg(can->spi, REG_EFLG, 0x00);
    mcp_set_mode(can->spi, listen_only ? MODE_LISTENONLY : MODE_NORMAL);
}

void mcp2515_set_tp20_dyn_filters(mcp2515_t *can, uint32_t id1, uint32_t id2, bool listen_only) {
    if (!can || !can->ready) return;
    mcp_set_mode(can->spi, MODE_CONFIG);
    /* RXM0 = 0x7F0 -> RXF0 = id1 (uses RXB0+BUKT->RXB1 rollover = 2x hardware FIFO!), RXF1 = 0x200 */
    mcp_write_reg(can->spi, 0x00, (uint8_t)((id1 & 0x7F0) >> 3));
    mcp_write_reg(can->spi, 0x01, (uint8_t)(((id1 & 0x7F0) & 0x07) << 5));
    mcp_write_reg(can->spi, 0x04, (uint8_t)(0x200 >> 3));
    mcp_write_reg(can->spi, 0x05, (uint8_t)((0x200 & 0x07) << 5));
    /* RXM1 = 0x7F0 -> RXF2 = id1, RXF3 = id2 (aligned to 16-ID window, safe for 0x300/0x740/etc.) */
    mcp_write_reg(can->spi, 0x08, (uint8_t)((id1 & 0x7F0) >> 3));
    mcp_write_reg(can->spi, 0x09, (uint8_t)(((id1 & 0x7F0) & 0x07) << 5));
    mcp_write_reg(can->spi, 0x10, (uint8_t)((id2 & 0x7F0) >> 3));
    mcp_write_reg(can->spi, 0x11, (uint8_t)(((id2 & 0x7F0) & 0x07) << 5));
    mcp_set_mode(can->spi, listen_only ? MODE_LISTENONLY : MODE_NORMAL);
}

bool mcp2515_loopback_selftest(mcp2515_t *can) {
    if (!can || !can->ready) return false;
    /* Note: loopback test only matches RXB0 when RXM=00 if RXF0 matches 0x7DF — temporarily clear mask */
    mcp_set_mode(can->spi, MODE_CONFIG);
    uint8_t om0h = mcp_read_reg(can->spi, 0x20), om0l = mcp_read_reg(can->spi, 0x21);
    uint8_t om1h = mcp_read_reg(can->spi, 0x24), om1l = mcp_read_reg(can->spi, 0x25);
    mcp_write_reg(can->spi, 0x20, 0x00);
    mcp_write_reg(can->spi, 0x21, 0x00);
    mcp_write_reg(can->spi, 0x24, 0x00);
    mcp_write_reg(can->spi, 0x25, 0x00);
    mcp_set_mode(can->spi, 0x40); /* MODE_LOOPBACK */
    mcp_write_reg(can->spi, REG_CANINTF, 0x00);
    can_frame_t tx = { .id = 0x7DF, .dlc = 8, .data = { 0x02, 0x01, 0x0C, 0xAA, 0x55, 0x12, 0x34, 0x56 } };
    if (mcp2515_send_frame(can, &tx) != ESP_OK) {
        ESP_LOGE(TAG, "LOOPBACK TX failed!");
        mcp_set_mode(can->spi, MODE_CONFIG);
        mcp_write_reg(can->spi, 0x20, om0h);
        mcp_write_reg(can->spi, 0x21, om0l);
        mcp_write_reg(can->spi, 0x24, om1h);
        mcp_write_reg(can->spi, 0x25, om1l);
        return false;
    }
    vTaskDelay(pdMS_TO_TICKS(10));
    can_frame_t rx = { 0 };
    bool got = mcp2515_read_frame(can, &rx);
    bool match = got && rx.id == tx.id && rx.dlc == tx.dlc && memcmp(rx.data, tx.data, 8) == 0;
    ESP_LOGI(TAG, "LOOPBACK %s: got=%d ID=0x%03lX dlc=%u [%02X %02X %02X %02X %02X %02X %02X %02X]",
             match ? "PASS" : "FAIL", got, (unsigned long)rx.id, rx.dlc,
             rx.data[0], rx.data[1], rx.data[2], rx.data[3],
             rx.data[4], rx.data[5], rx.data[6], rx.data[7]);
    mcp_set_mode(can->spi, MODE_CONFIG);
    mcp_write_reg(can->spi, 0x20, om0h);
    mcp_write_reg(can->spi, 0x21, om0l);
    mcp_write_reg(can->spi, 0x24, om1h);
    mcp_write_reg(can->spi, 0x25, om1l);
    mcp_set_mode(can->spi, MODE_LISTENONLY);
    mcp_write_reg(can->spi, REG_CANINTF, 0x00);
    mcp_write_reg(can->spi, REG_EFLG, 0x00);
    return match;
}

void mcp2515_deinit(mcp2515_t *can) {
    if (can && can->spi) {
        app_spi3_lock();
        spi_bus_remove_device(can->spi);
        app_spi3_unlock();
        can->spi = NULL;
    }
    if (can) can->ready = false;
}

#endif /* !CAN_USE_TWAI */
