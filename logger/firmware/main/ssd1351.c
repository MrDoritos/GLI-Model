#include "ssd1351.h"
#include "board_config.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

static const char *TAG = "ssd1351";

/* RGB565 big-endian (byte-swapped for direct SPI push) */
static inline uint16_t rgb565(uint8_t r, uint8_t g, uint8_t b) {
    uint16_t c = (uint16_t)(((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3));
    return (uint16_t)((c >> 8) | (c << 8));
}

#define COL_BLACK   0x0000
#define COL_WHITE   rgb565(255, 255, 255)
#define COL_SLATE   rgb565(70, 82, 98)
#define COL_DARK    rgb565(26, 32, 42)
#define COL_DIM     rgb565(135, 148, 166)
#define COL_GREEN   rgb565(34, 197, 94)
#define COL_AMBER   rgb565(250, 204, 21)
#define COL_RED     rgb565(239, 68, 68)
#define COL_CYAN    rgb565(56, 189, 248)
#define COL_ORANGE  rgb565(249, 115, 22)
#define COL_MAGENTA rgb565(255, 0, 255)

static spi_device_handle_t s_spi = NULL;
static uint16_t s_fb[SSD1351_WIDTH * SSD1351_HEIGHT];

/* Compact 5x7 ASCII font (0x20..0x5F uppercase, digits, punctuation) */
static const uint8_t FONT5X7[64][5] = {
    {0x00,0x00,0x00,0x00,0x00}, /* ' ' */ {0x00,0x00,0x5F,0x00,0x00}, /* ! */
    {0x00,0x07,0x00,0x07,0x00}, /* " */   {0x14,0x7F,0x14,0x7F,0x14}, /* # */
    {0x24,0x2A,0x7F,0x2A,0x12}, /* $ */   {0x23,0x13,0x08,0x64,0x62}, /* % */
    {0x36,0x49,0x55,0x22,0x50}, /* & */   {0x00,0x05,0x03,0x00,0x00}, /* ' */
    {0x00,0x1C,0x22,0x41,0x00}, /* ( */   {0x00,0x41,0x22,0x1C,0x00}, /* ) */
    {0x14,0x08,0x3E,0x08,0x14}, /* * */   {0x08,0x08,0x3E,0x08,0x08}, /* + */
    {0x00,0x50,0x30,0x00,0x00}, /* , */   {0x08,0x08,0x08,0x08,0x08}, /* - */
    {0x00,0x60,0x60,0x00,0x00}, /* . */   {0x20,0x10,0x08,0x04,0x02}, /* / */
    {0x3E,0x51,0x49,0x45,0x3E}, /* 0 */   {0x00,0x42,0x7F,0x40,0x00}, /* 1 */
    {0x42,0x61,0x51,0x49,0x46}, /* 2 */   {0x21,0x41,0x45,0x4B,0x31}, /* 3 */
    {0x18,0x14,0x12,0x7F,0x10}, /* 4 */   {0x27,0x45,0x45,0x45,0x39}, /* 5 */
    {0x3C,0x4A,0x49,0x49,0x30}, /* 6 */   {0x01,0x71,0x09,0x05,0x03}, /* 7 */
    {0x36,0x49,0x49,0x49,0x36}, /* 8 */   {0x06,0x49,0x49,0x29,0x1E}, /* 9 */
    {0x00,0x36,0x36,0x00,0x00}, /* : */   {0x00,0x56,0x36,0x00,0x00}, /* ; */
    {0x08,0x14,0x22,0x41,0x00}, /* < */   {0x14,0x14,0x14,0x14,0x14}, /* = */
    {0x00,0x41,0x22,0x14,0x08}, /* > */   {0x02,0x01,0x51,0x09,0x06}, /* ? */
    {0x32,0x49,0x79,0x41,0x3E}, /* @ */   {0x7E,0x11,0x11,0x11,0x7E}, /* A */
    {0x7F,0x49,0x49,0x49,0x36}, /* B */   {0x3E,0x41,0x41,0x41,0x22}, /* C */
    {0x7F,0x41,0x41,0x22,0x1C}, /* D */   {0x7F,0x49,0x49,0x49,0x41}, /* E */
    {0x7F,0x09,0x09,0x09,0x01}, /* F */   {0x3E,0x41,0x49,0x49,0x7A}, /* G */
    {0x7F,0x08,0x08,0x08,0x7F}, /* H */   {0x00,0x41,0x7F,0x41,0x00}, /* I */
    {0x20,0x40,0x41,0x3F,0x01}, /* J */   {0x7F,0x08,0x14,0x22,0x41}, /* K */
    {0x7F,0x40,0x40,0x40,0x40}, /* L */   {0x7F,0x02,0x0C,0x02,0x7F}, /* M */
    {0x7F,0x04,0x08,0x10,0x7F}, /* N */   {0x3E,0x41,0x41,0x41,0x3E}, /* O */
    {0x7F,0x09,0x09,0x09,0x06}, /* P */   {0x3E,0x41,0x51,0x21,0x5E}, /* Q */
    {0x7F,0x09,0x19,0x29,0x46}, /* R */   {0x46,0x49,0x49,0x49,0x31}, /* S */
    {0x01,0x01,0x7F,0x01,0x01}, /* T */   {0x3F,0x40,0x40,0x40,0x3F}, /* U */
    {0x1F,0x20,0x40,0x20,0x1F}, /* V */   {0x3F,0x40,0x38,0x40,0x3F}, /* W */
    {0x63,0x14,0x08,0x14,0x63}, /* X */   {0x07,0x08,0x70,0x08,0x07}, /* Y */
    {0x61,0x51,0x49,0x45,0x43}, /* Z */   {0x00,0x7F,0x41,0x41,0x00}, /* [ */
    {0x02,0x04,0x08,0x10,0x20}, /* \ */   {0x00,0x41,0x41,0x7F,0x00}, /* ] */
    {0x04,0x02,0x01,0x02,0x04}, /* ^ */   {0x40,0x40,0x40,0x40,0x40}, /* _ */
};

static void send_cmd(uint8_t cmd) {
    gpio_set_level(DISP_DC_GPIO, 0);
    spi_transaction_t t = { .length = 8, .tx_buffer = &cmd };
    spi_device_polling_transmit(s_spi, &t);
}

static void send_data(const void *data, size_t len) {
    if (len == 0) return;
    gpio_set_level(DISP_DC_GPIO, 1);
    /* Push in <= 4096-byte chunks so SPI DMA/polling stays happy */
    const uint8_t *p = (const uint8_t *)data;
    while (len > 0) {
        size_t chunk = len > 4096 ? 4096 : len;
        spi_transaction_t t = { .length = chunk * 8, .tx_buffer = p };
        spi_device_polling_transmit(s_spi, &t);
        p += chunk;
        len -= chunk;
    }
}

static void ssd1351_hw_reset_and_init(void) {
    gpio_set_level(DISP_DC_GPIO, 1);
    gpio_set_level(DISP_RST_GPIO, 1);
    vTaskDelay(pdMS_TO_TICKS(180));
    gpio_set_level(DISP_RST_GPIO, 0);
    vTaskDelay(pdMS_TO_TICKS(50));
    gpio_set_level(DISP_RST_GPIO, 1);
    vTaskDelay(pdMS_TO_TICKS(180));

    /* SSD1351 init sequence (Waveshare 1.5" 128x128 RGB565 OLED) */
    const uint8_t unlock1 = 0x12, unlock2 = 0xB1, remaps = 0x74, start_ln = 0x00, offset = 0x00;
    const uint8_t clk = 0xF1, mux = 0x7F, vsl[3] = {0xA0, 0xB5, 0x55}, prechg = 0x32;
    const uint8_t prechg2 = 0x01, vcomh = 0x05, cont_abc[3] = {0xC8, 0x80, 0xC8}, cont_m = 0x0F;
    const uint8_t gpio_cfg = 0x00, func_sel = 0x01, phase = 0x32, inv = 0xA6;

    send_cmd(0xFD); send_data(&unlock1, 1);
    send_cmd(0xFD); send_data(&unlock2, 1);
    send_cmd(0xAE);                         /* display off */
    vTaskDelay(pdMS_TO_TICKS(15));
    send_cmd(0xB3); send_data(&clk, 1);     /* clock div */
    send_cmd(0xCA); send_data(&mux, 1);     /* mux ratio 128 */
    send_cmd(0xA0); send_data(&remaps, 1);  /* 16-bit RGB565 color depth */
    send_cmd(0xA1); send_data(&start_ln, 1);
    send_cmd(0xA2); send_data(&offset, 1);
    send_cmd(0xB5); send_data(&gpio_cfg, 1);
    send_cmd(0xAB); send_data(&func_sel, 1);
    send_cmd(0xB1); send_data(&phase, 1);
    send_cmd(0xB4); send_data(vsl, 3);
    send_cmd(0xBB); send_data(&prechg, 1);
    send_cmd(0xB6); send_data(&prechg2, 1);
    send_cmd(0xBE); send_data(&vcomh, 1);
    send_cmd(0xC1); send_data(cont_abc, 3);
    send_cmd(0xC7); send_data(&cont_m, 1);
    send_cmd(inv);                          /* normal display */

    /* Clear GRAM before turning the panel on so cold power-up shows no static */
    memset(s_fb, 0, sizeof(s_fb));
    const uint8_t col_addr[2] = { 0, SSD1351_WIDTH - 1 };
    const uint8_t row_addr[2] = { 0, SSD1351_HEIGHT - 1 };
    send_cmd(0x15); send_data(col_addr, 2);
    send_cmd(0x75); send_data(row_addr, 2);
    send_cmd(0x5C); send_data(s_fb, sizeof(s_fb));

    send_cmd(0xAF);                         /* display on */
    vTaskDelay(pdMS_TO_TICKS(25));
    send_cmd(0xAF);                         /* redundant wake for slow OLED boost ramp */
}

esp_err_t ssd1351_init(spi_host_device_t host) {
    gpio_config_t io = {
        .pin_bit_mask = (1ULL << DISP_DC_GPIO) | (1ULL << DISP_RST_GPIO),
        .mode = GPIO_MODE_OUTPUT,
    };
    gpio_config(&io);
    gpio_set_level(DISP_DC_GPIO, 1);
    gpio_set_level(DISP_RST_GPIO, 1);

    spi_device_interface_config_t dev_cfg = {
        .clock_speed_hz = DISP_SPI_CLOCK_HZ,
        .mode = 0,
        .spics_io_num = DISP_CS_GPIO,
        .queue_size = 2,
    };
    esp_err_t err = spi_bus_add_device(host, &dev_cfg, &s_spi);
    if (err != ESP_OK) return err;

    ssd1351_hw_reset_and_init();
    ESP_LOGI(TAG, "SSD1351 128x128 OLED initialized @ %d MHz", DISP_SPI_CLOCK_HZ / 1000000);
    return ESP_OK;
}

static inline void px(int x, int y, uint16_t c) {
    if ((unsigned)x < SSD1351_WIDTH && (unsigned)y < SSD1351_HEIGHT) {
        s_fb[y * SSD1351_WIDTH + x] = c;
    }
}

static void fill_rect(int x, int y, int w, int h, uint16_t c) {
    for (int yy = y; yy < y + h; yy++) {
        for (int xx = x; xx < x + w; xx++) px(xx, yy, c);
    }
}

static void draw_circle(int cx, int cy, int r, uint16_t c) {
    int x = r, y = 0, err = 1 - r;
    while (x >= y) {
        px(cx + x, cy + y, c); px(cx + y, cy + x, c);
        px(cx - y, cy + x, c); px(cx - x, cy + y, c);
        px(cx - x, cy - y, c); px(cx - y, cy - x, c);
        px(cx + y, cy - x, c); px(cx + x, cy - y, c);
        y++;
        if (err < 0) err += 2 * y + 1;
        else { x--; err += 2 * (y - x + 1); }
    }
}

static void draw_text(int x, int y, const char *s, uint16_t fg, uint16_t bg, int scale) {
    while (*s) {
        char ch = *s++;
        if (ch >= 'a' && ch <= 'z') ch -= 32;
        if (ch < 0x20 || ch > 0x5F) ch = ' ';
        const uint8_t *g = FONT5X7[ch - 0x20];
        for (int col = 0; col < 5; col++) {
            uint8_t bits = g[col];
            for (int row = 0; row < 7; row++) {
                uint16_t col_val = (bits & (1u << row)) ? fg : bg;
                if (col_val == bg && bg == COL_BLACK) continue;
                fill_rect(x + col * scale, y + row * scale, scale, scale, col_val);
            }
        }
        x += 6 * scale;
    }
}

static uint16_t state_color(subsys_state_t s) {
    switch (s) {
        case SUBSYS_OK:          return COL_GREEN;
        case SUBSYS_INIT:
        case SUBSYS_NO_DATA:     return COL_AMBER;
        case SUBSYS_MISSING:
        case SUBSYS_ERROR:       return COL_RED;
        default:                 return COL_SLATE;
    }
}

static const char *state_short(subsys_state_t s) {
    switch (s) {
        case SUBSYS_OK:          return "OK";
        case SUBSYS_INIT:        return "INIT";
        case SUBSYS_NO_DATA:     return "WAIT";
        case SUBSYS_MISSING:     return "MISS";
        case SUBSYS_ERROR:       return "ERR";
        default:                 return "N/A";
    }
}

static void draw_pill(int x, int y, const char *label, subsys_state_t st) {
    uint16_t bg = state_color(st);
    uint16_t fg = (st == SUBSYS_NO_DATA || st == SUBSYS_INIT || st == SUBSYS_OK) ? COL_BLACK : COL_WHITE;
    fill_rect(x, y, 29, 11, bg);
    draw_text(x + 6, y + 2, label, fg, bg, 1);
}

static void draw_status_bar(const telemetry_snapshot_t *snap) {
    fill_rect(0, 0, 128, 15, COL_DARK);
    draw_pill(2,  2, "CAN", snap->can.state);
    draw_pill(34, 2, "IMU", snap->imu.state);
    draw_pill(66, 2, "SD",  snap->sd.state);
    draw_pill(98, 2, "GPS", snap->gps.state);
}

static void draw_missing_banner(const telemetry_snapshot_t *snap) {
    char msg[32] = "";
    if (snap->can.state == SUBSYS_MISSING || snap->can.state == SUBSYS_ERROR) strcat(msg, "CAN ");
    if (snap->imu.state == SUBSYS_MISSING || snap->imu.state == SUBSYS_ERROR) strcat(msg, "IMU ");
    if (snap->sd.state  == SUBSYS_MISSING || snap->sd.state  == SUBSYS_ERROR) strcat(msg, "SD ");
    if (msg[0]) {
        char line[40];
        snprintf(line, sizeof(line), "MISS: %s", msg);
        fill_rect(0, 114, 128, 14, rgb565(90, 16, 16));
        draw_text(4, 118, line, COL_WHITE, rgb565(90, 16, 16), 1);
    } else if (snap->sd.state == SUBSYS_OK && snap->log_filename[0]) {
        char line[32];
        snprintf(line, sizeof(line), "%s  MK:%lu", snap->log_filename, (unsigned long)snap->mark_count);
        fill_rect(0, 114, 128, 14, COL_DARK);
        draw_text(4, 118, line, COL_DIM, COL_DARK, 1);
    }
}

/* Short 3-char block labels for common MED9.1 groups (zero heap, no extra CAN polling) */
static void group_short_labels(uint8_t grp, const char *out[4]) {
    switch (grp) {
        case 1:   out[0]="RPM"; out[1]="CLT"; out[2]="LMB"; out[3]="BIT"; break;
        case 2:   out[0]="RPM"; out[1]="LD%"; out[2]="INJ"; out[3]="MAF"; break;
        case 3:   out[0]="RPM"; out[1]="MAF"; out[2]="THR"; out[3]="IGN"; break;
        case 4:   out[0]="RPM"; out[1]="VLT"; out[2]="CLT"; out[3]="IAT"; break;
        case 5:   out[0]="RPM"; out[1]="LD%"; out[2]="SPD"; out[3]="STS"; break;
        case 10:  out[0]="RPM"; out[1]="LD%"; out[2]="THR"; out[3]="IGN"; break;
        case 11:  out[0]="RPM"; out[1]="CLT"; out[2]="IAT"; out[3]="IGN"; break;
        case 14:  out[0]="RPM"; out[1]="LD%"; out[2]="MSF"; out[3]="STS"; break;
        case 15:  out[0]="CY1"; out[1]="CY2"; out[2]="CY3"; out[3]="STS"; break;
        case 16:  out[0]="CY4"; out[1]="STS"; out[2]="STS"; out[3]="STS"; break;
        case 20:  out[0]="KN1"; out[1]="KN2"; out[2]="KN3"; out[3]="KN4"; break;
        case 22:  out[0]="RPM"; out[1]="LD%"; out[2]="KN1"; out[3]="KN2"; break;
        case 23:  out[0]="RPM"; out[1]="LD%"; out[2]="KN3"; out[3]="KN4"; break;
        case 31:  out[0]="LMA"; out[1]="LMS"; out[2]="STS"; out[3]="STS"; break;
        case 32:  out[0]="IDL"; out[1]="PRT"; out[2]="STS"; out[3]="STS"; break;
        case 33:  out[0]="STF"; out[1]="O2V"; out[2]="STS"; out[3]="STS"; break;
        case 50:  out[0]="RPM"; out[1]="TGT"; out[2]="AC";  out[3]="CMP"; break;
        case 54:  out[0]="RPM"; out[1]="LD%"; out[2]="PED"; out[3]="THR"; break;
        case 60:  out[0]="TP1"; out[1]="TP2"; out[2]="LRN"; out[3]="TBA"; break;
        case 62:  out[0]="TP1"; out[1]="TP2"; out[2]="PD1"; out[3]="PD2"; break;
        case 93:  out[0]="RPM"; out[1]="LD%"; out[2]="PHS"; out[3]="STS"; break;
        case 101: out[0]="RPM"; out[1]="LD%"; out[2]="INJ"; out[3]="MAF"; break;
        case 103: out[0]="LPF"; out[1]="CT1"; out[2]="CT2"; out[3]="RES"; break;
        case 106: out[0]="LPF"; out[1]="DTY"; out[2]="STS"; out[3]="STS"; break;
        case 110: out[0]="RPM"; out[1]="CLT"; out[2]="INJ"; out[3]="THR"; break;
        case 112: out[0]="STS"; out[1]="TMP"; out[2]="CAT"; out[3]="EGT"; break;
        case 113: out[0]="RPM"; out[1]="LD%"; out[2]="THR"; out[3]="BAR"; break;
        case 114: out[0]="LSP"; out[1]="LCR"; out[2]="LAC"; out[3]="N75"; break;
        case 115: out[0]="RPM"; out[1]="LD%"; out[2]="SPC"; out[3]="ACT"; break;
        case 116: out[0]="RPM"; out[1]="FCR"; out[2]="CCR"; out[3]="ICR"; break;
        case 117: out[0]="RPM"; out[1]="PED"; out[2]="THR"; out[3]="SPC"; break;
        case 118: out[0]="RPM"; out[1]="IAT"; out[2]="N75"; out[3]="ACT"; break;
        case 119: out[0]="RPM"; out[1]="LIM"; out[2]="N75"; out[3]="ACT"; break;
        case 130: out[0]="RAD"; out[1]="ENG"; out[2]="FAN"; out[3]="STS"; break;
        case 134: out[0]="OIL"; out[1]="AMB"; out[2]="IAT"; out[3]="ENG"; break;
        case 230: out[0]="HSP"; out[1]="HAC"; out[2]="HDF"; out[3]="STS"; break;
        case 231: out[0]="LPF"; out[1]="DTY"; out[2]="ADP"; out[3]="STS"; break;
        default:  out[0]="B1";  out[1]="B2";  out[2]="B3";  out[3]="B4";  break;
    }
}

static void fmt_cell_compact(float v, char out[6]) {
    float av = v < 0.0f ? -v : v;
    if (av >= 1000.0f) snprintf(out, 6, "%4.0f", v);
    else if (av >= 100.0f) snprintf(out, 6, "%3.0f", v);
    else if (av >= 10.0f)  snprintf(out, 6, "%4.1f", v);
    else                   snprintf(out, 6, "%4.2f", v);
}

/* Main Page (Page 0): passively displays cached values of the active logged groups & blocks.
 * Zero extra CAN traffic — display updates are 100% decoupled from can_task polling. */
static void draw_page_blocks(const telemetry_snapshot_t *snap, uint64_t now) {
    char buf[32];
    bool can_live = (snap->can.state == SUBSYS_OK) && (now - snap->can_last_us < 1500000ULL);
    uint8_t gc = snap->log_group_count;
    if (gc > APP_MAX_GROUPS) gc = APP_MAX_GROUPS;

    /* Compact header row showing poll rate + carousel status */
    if (snap->carousel_enabled) {
        snprintf(buf, sizeof(buf), "%luHZ  CAR:%03u", (unsigned long)snap->can_hz, snap->carousel_last_grp);
    } else {
        snprintf(buf, sizeof(buf), "%luHZ  LOCKED", (unsigned long)snap->can_hz);
    }
    draw_text(2, 17, buf, can_live ? COL_CYAN : COL_AMBER, COL_BLACK, 1);

    if (gc == 0) {
        draw_text(10, 56, "NO GROUPS SELECTED", COL_AMBER, COL_BLACK, 1);
        return;
    }

    /* Fit up to 4 groups at once (y=28..100); if 5-6 active, alternate pages every 2.5 s */
    uint8_t start = 0;
    if (gc > 4) {
        uint32_t page_slot = (uint32_t)((now / 2500000ULL) & 1ULL);
        start = page_slot ? 4 : 0;
        snprintf(buf, sizeof(buf), "%lu/2", (unsigned long)(page_slot + 1));
        draw_text(108, 17, buf, COL_DIM, COL_BLACK, 1);
    }

    int y = 28;
    uint8_t shown = 0;
    for (uint8_t i = start; i < gc && shown < 4; i++, shown++) {
        uint8_t g = snap->log_groups[i];
        uint8_t mask = snap->log_bmasks[i] ? snap->log_bmasks[i] : 0x0F;
        const char *lbl[4];
        group_short_labels(g, lbl);

        /* Row 1: Group number + 4 short block labels */
        snprintf(buf, sizeof(buf), "%03u", g);
        draw_text(1, y, buf, COL_ORANGE, COL_BLACK, 1);
        for (int b = 0; b < 4; b++) {
            bool on = (mask & (1u << b)) != 0;
            draw_text(22 + b * 27, y, lbl[b], on ? COL_DIM : COL_DARK, COL_BLACK, 1);
        }

        /* Row 2: Cached live values (dimmed "-" if masked off) */
        const app_group_snap_t *gs = &snap->group_snaps[i];
        for (int b = 0; b < 4; b++) {
            bool on = (mask & (1u << b)) != 0;
            if (!can_live || gs->group != g) {
                draw_text(22 + b * 27, y + 8, "--", COL_SLATE, COL_BLACK, 1);
            } else if (!on) {
                draw_text(22 + b * 27, y + 8, "OFF", COL_DARK, COL_BLACK, 1);
            } else {
                char vb[6];
                fmt_cell_compact(gs->vals[b], vb);
                draw_text(20 + b * 27, y + 8, vb, (b == 0) ? COL_WHITE : COL_GREEN, COL_BLACK, 1);
            }
        }
        y += 19;
        if (shown < 3 && (i + 1) < gc) {
            fill_rect(0, y - 2, 128, 1, COL_DARK);
        }
    }

    /* Bottom live carousel line (when space allows and carousel polled something) */
    if (snap->carousel_enabled && snap->carousel_last_grp > 0 && y <= 104) {
        const app_group_snap_t *cs = &snap->carousel_last_snap;
        const char *cl[4];
        group_short_labels(cs->group, cl);
        char v1[6], v2[6];
        fmt_cell_compact(cs->vals[1], v1);
        fmt_cell_compact(cs->vals[2], v2);
        snprintf(buf, sizeof(buf), "C%03u %s:%s %s:%s", cs->group, cl[1], v1, cl[2], v2);
        buf[21] = '\0';
        draw_text(1, 105, buf, COL_DIM, COL_BLACK, 1);
    }
}

static void draw_page_drive(const telemetry_snapshot_t *snap, uint64_t now) {
    bool can_live = (snap->can.state == SUBSYS_OK) && (now - snap->can_last_us < 1500000ULL);
    bool imu_live = (snap->imu.state == SUBSYS_OK) && (now - snap->imu_last_us < 500000ULL);
    char buf[32];

    /* Boost bar (-12 to +24 PSI) */
    draw_text(4, 19, "BOOST", COL_DIM, COL_BLACK, 1);
    if (can_live && (snap->can_valid_mask & CAN_BIT_MAP)) {
        snprintf(buf, sizeof(buf), "%+.1f PSI", snap->boost_psi);
        uint16_t bcol = snap->boost_psi > 18.0f ? COL_RED : (snap->boost_psi > 2.0f ? COL_AMBER : COL_CYAN);
        draw_text(68, 19, buf, bcol, COL_BLACK, 1);
        fill_rect(4, 30, 120, 10, COL_DARK);
        float frac = (snap->boost_psi + 12.0f) / 36.0f;
        if (frac < 0.0f) frac = 0.0f;
        if (frac > 1.0f) frac = 1.0f;
        fill_rect(4, 30, (int)(frac * 120.0f), 10, bcol);
    } else {
        draw_text(68, 19, can_live ? "WAIT MAP" : "NO CAN", COL_RED, COL_BLACK, 1);
        fill_rect(4, 30, 120, 10, COL_DARK);
    }

    /* Big RPM / MPH split */
    fill_rect(0, 44, 128, 1, COL_SLATE);
    fill_rect(68, 45, 1, 40, COL_SLATE);

    if (can_live && (snap->can_valid_mask & CAN_BIT_RPM)) {
        snprintf(buf, sizeof(buf), "%4.0f", snap->rpm);
        draw_text(6, 51, buf, COL_WHITE, COL_BLACK, 2);
    } else {
        draw_text(14, 51, "---", COL_RED, COL_BLACK, 2);
    }
    draw_text(22, 71, "RPM", COL_DIM, COL_BLACK, 1);

    if (can_live && (snap->can_valid_mask & CAN_BIT_SPEED)) {
        float mph = snap->speed_kph * 0.621371f;
        snprintf(buf, sizeof(buf), "%3.0f", mph);
        draw_text(74, 51, buf, COL_CYAN, COL_BLACK, 2);
    } else {
        draw_text(76, 51, "--", COL_RED, COL_BLACK, 2);
    }
    draw_text(88, 71, "MPH", COL_DIM, COL_BLACK, 1);

    fill_rect(0, 85, 128, 1, COL_SLATE);

    /* Secondary telemetry or live IMU fallback */
    if (can_live) {
        snprintf(buf, sizeof(buf), "MAF:%3.0f  IAT:%3.0fC", snap->maf_gs, snap->iat_c);
        draw_text(4, 90, buf, COL_WHITE, COL_BLACK, 1);
        if (snap->spec_boost_mbar > 0.0f || snap->tp20_turbo) {
            snprintf(buf, sizeof(buf), "LD:%3.0f%% N75:%3.0f%%", snap->load_pct, snap->n75_pct);
        } else {
            snprintf(buf, sizeof(buf), "THR:%3.0f%% V:%4.1f", snap->thr_pct, snap->ecu_v);
        }
        draw_text(4, 101, buf, COL_DIM, COL_BLACK, 1);
    } else if (imu_live) {
        snprintf(buf, sizeof(buf), "AX:%+.2fG AY:%+.2fG", snap->ax_g, snap->ay_g);
        draw_text(4, 90, buf, COL_GREEN, COL_BLACK, 1);
        snprintf(buf, sizeof(buf), "AZ:%+.2fG  %luHZ", snap->az_g, (unsigned long)snap->imu_hz);
        draw_text(4, 101, buf, COL_DIM, COL_BLACK, 1);
    } else {
        draw_text(4, 92, "NO LIVE SENSORS", COL_RED, COL_BLACK, 1);
        draw_text(4, 102, "CHECK WIRING / P3", COL_DIM, COL_BLACK, 1);
    }
}

static void draw_page_gmeter(const telemetry_snapshot_t *snap) {
    if (snap->imu.state != SUBSYS_OK) {
        draw_text(14, 48, "IMU MISSING", COL_RED, COL_BLACK, 1);
        draw_text(6, 62, "ISM330 @ 0X6B/6A", COL_DIM, COL_BLACK, 1);
        draw_text(10, 74, "CHECK QWIIC 4/5", COL_DIM, COL_BLACK, 1);
        return;
    }
    const int cx = 64, cy = 52, rad = 32;
    draw_circle(cx, cy, rad, COL_SLATE);
    draw_circle(cx, cy, (rad * 2) / 3, COL_DARK);
    fill_rect(cx - rad, cy, rad * 2 + 1, 1, COL_DARK);
    fill_rect(cx, cy - rad, 1, rad * 2 + 1, COL_DARK);

    /* Plot lateral (-Y right/left) and longitudinal (+X up) scaled to 1.5 g */
    int dx = (int)(-snap->ay_g / 1.5f * rad);
    int dy = (int)(-snap->ax_g / 1.5f * rad);
    if (dx > rad) dx = rad;
    if (dx < -rad) dx = -rad;
    if (dy > rad) dy = rad;
    if (dy < -rad) dy = -rad;
    fill_rect(cx + dx - 3, cy + dy - 3, 7, 7, COL_CYAN);

    char buf[32];
    snprintf(buf, sizeof(buf), "X%+.2f Y%+.2f Z%+.2f", snap->ax_g, snap->ay_g, snap->az_g);
    draw_text(2, 90, buf, COL_WHITE, COL_BLACK, 1);
    snprintf(buf, sizeof(buf), "G%+4.0f %+4.0f %+4.0fD/S", snap->gx_dps, snap->gy_dps, snap->gz_dps);
    draw_text(2, 99, buf, COL_CYAN, COL_BLACK, 1);
    snprintf(buf, sizeof(buf), "PK:%.2fG %luHZ %.0fC", snap->peak_g, (unsigned long)snap->imu_hz, snap->imu_temp_c);
    draw_text(2, 108, buf, COL_AMBER, COL_BLACK, 1);
}

static void draw_page_diag(const telemetry_snapshot_t *snap, uint64_t now) {
    char buf[36];
    uint32_t up_s = (uint32_t)((now - snap->boot_us) / 1000000ULL);
    uint32_t mm = (up_s / 60) % 60, hh = up_s / 3600, ss = up_s % 60;

    snprintf(buf, sizeof(buf), "CAN:%-4s %luHZ E%02X", state_short(snap->can.state), (unsigned long)snap->can_hz, snap->can_eflg);
    draw_text(2, 20, buf, state_color(snap->can.state), COL_BLACK, 1);
    snprintf(buf, sizeof(buf), "    %s", snap->can.detail);
    draw_text(2, 30, buf, COL_DIM, COL_BLACK, 1);

    snprintf(buf, sizeof(buf), "IMU:%-4s %luHZ", state_short(snap->imu.state), (unsigned long)snap->imu_hz);
    draw_text(2, 42, buf, state_color(snap->imu.state), COL_BLACK, 1);
    snprintf(buf, sizeof(buf), "    %s", snap->imu.detail);
    draw_text(2, 52, buf, COL_DIM, COL_BLACK, 1);

    snprintf(buf, sizeof(buf), "SD :%-4s %luMB", state_short(snap->sd.state), (unsigned long)snap->sd_free_mb);
    draw_text(2, 64, buf, state_color(snap->sd.state), COL_BLACK, 1);
    snprintf(buf, sizeof(buf), "    %s", snap->sd.detail);
    draw_text(2, 74, buf, COL_DIM, COL_BLACK, 1);

    snprintf(buf, sizeof(buf), "GPS:%-4s %s", state_short(snap->gps.state), snap->gps.detail);
    draw_text(2, 86, buf, state_color(snap->gps.state), COL_BLACK, 1);
    snprintf(buf, sizeof(buf), "DRP:%lu %s", (unsigned long)snap->ring_drops, snap->psram_active ? "PSRAM" : "SRAM");
    draw_text(2, 96, buf, snap->ring_drops > 0 ? COL_RED : COL_DIM, COL_BLACK, 1);
    snprintf(buf, sizeof(buf), "UP %02lu:%02lu:%02lu MK:%lu", (unsigned long)hh, (unsigned long)mm, (unsigned long)ss, (unsigned long)snap->mark_count);
    draw_text(2, 106, buf, COL_WHITE, COL_BLACK, 1);
}

static void draw_page_gps(const telemetry_snapshot_t *snap, uint64_t now) {
    char buf[36];
    bool uart_ok = (snap->gps_rx_bps > 0) || (snap->gps_last_us > 0 && (now - snap->gps_last_us) < 2500000ULL);
    bool has_fix = (snap->gps_fix_type >= 2) && (now - snap->gps_last_us < 2000000ULL);
    bool has_time = (snap->gps_utc_year >= 2024);
    bool time_locked = (snap->gps_utc_valid & 0x02) != 0;

    /* Header: fix state + PVT Hz + baud */
    const char *fix_lbl = !uart_ok ? "NO UART" : (snap->gps_fix_type >= 3 ? "3D FIX" : (snap->gps_fix_type == 2 ? "2D FIX" : "NO FIX"));
    uint16_t fix_col = !uart_ok ? COL_RED : (snap->gps_fix_type >= 3 ? COL_GREEN : (snap->gps_fix_type == 2 ? COL_AMBER : COL_ORANGE));
    snprintf(buf, sizeof(buf), "%-7s %2luHZ %luk", fix_lbl, (unsigned long)snap->gps_hz, (unsigned long)(snap->gps_baud / 1000));
    draw_text(2, 17, buf, fix_col, COL_BLACK, 1);

    /* UTC Time (large!) once received */
    if (has_time) {
        snprintf(buf, sizeof(buf), "%02u:%02u:%02u", snap->gps_utc_hr, snap->gps_utc_min, snap->gps_utc_sec);
        draw_text(2, 29, buf, time_locked ? COL_GREEN : COL_CYAN, COL_BLACK, 2);
        draw_text(101, 29, "UTC", time_locked ? COL_GREEN : COL_DIM, COL_BLACK, 1);
        draw_text(101, 38, time_locked ? "LOCK" : "CLK", time_locked ? COL_GREEN : COL_DIM, COL_BLACK, 1);
        snprintf(buf, sizeof(buf), "%04u-%02u-%02u", snap->gps_utc_year, snap->gps_utc_mon, snap->gps_utc_day);
        draw_text(2, 46, buf, COL_DIM, COL_BLACK, 1);
    } else {
        draw_text(2, 29, "--:--:--", COL_SLATE, COL_BLACK, 2);
        draw_text(2, 46, "WAIT GPS TIME", COL_DIM, COL_BLACK, 1);
    }

    /* Satellite counts by constellation */
    snprintf(buf, sizeof(buf), "G:%u E:%u C:%u R:%u U:%u",
             snap->gps_sat_gps, snap->gps_sat_gal, snap->gps_sat_bds, snap->gps_sat_glo, snap->gps_sat_used);
    draw_text(2, 57, buf, COL_WHITE, COL_BLACK, 1);

    /* Top 4 C/N0 signal bars (0..45 dB-Hz, tick at 28 dB-Hz lock threshold) */
    const int bx = 42, bw = 82, thr_x = bx + (28 * bw) / 45;
    for (int k = 0; k < 4; k++) {
        int y = 68 + k * 9;
        uint8_t cno = snap->gps_top_cno[k];
        const char *lbl = snap->gps_top_lbl[k][0] ? snap->gps_top_lbl[k] : "---";
        snprintf(buf, sizeof(buf), "%-3s%2u", lbl, cno);
        draw_text(2, y, buf, cno > 0 ? COL_WHITE : COL_SLATE, COL_BLACK, 1);

        fill_rect(bx, y + 1, bw, 5, COL_DARK);
        int fill = (cno * bw) / 45;
        if (fill > bw) fill = bw;
        if (fill > 0) {
            uint16_t bc = cno >= 28 ? COL_GREEN : (cno >= 20 ? COL_AMBER : COL_RED);
            fill_rect(bx, y + 1, fill, 5, bc);
        }
        /* Vertical tick marking ~28 dB-Hz lock threshold */
        fill_rect(thr_x, y, 1, 7, COL_WHITE);
    }

    /* Bottom live metric line */
    if (has_fix) {
        snprintf(buf, sizeof(buf), "SPD:%4.1fK  H:%.1fM", snap->gps_speed_kph, snap->gps_hacc_m);
        draw_text(2, 105, buf, COL_GREEN, COL_BLACK, 1);
    } else {
        snprintf(buf, sizeof(buf), "RX:%luB/S  T:%u", (unsigned long)snap->gps_rx_bps, snap->gps_sat_total);
        draw_text(2, 105, buf, COL_DIM, COL_BLACK, 1);
    }
}

static void flush_fb(void) {
    uint8_t col_addr[2] = { 0, SSD1351_WIDTH - 1 };
    uint8_t row_addr[2] = { 0, SSD1351_HEIGHT - 1 };
    send_cmd(0x15); send_data(col_addr, 2);
    send_cmd(0x75); send_data(row_addr, 2);
    send_cmd(0x5C);
    send_data(s_fb, sizeof(s_fb));
}

void ssd1351_render_telemetry(const telemetry_snapshot_t *snap) {
    if (!s_spi) return;
    uint64_t now = esp_timer_get_time();

    /* Bright magenta sync flash (visible in 2K interior Viofo camera for ±16 ms alignment) */
    if (now < snap->flash_until_us) {
        for (int i = 0; i < SSD1351_WIDTH * SSD1351_HEIGHT; i++) s_fb[i] = COL_MAGENTA;
        draw_text(24, 56, "SYNC!", COL_WHITE, COL_MAGENTA, 2);
        flush_fb();
        return;
    }

    memset(s_fb, 0, sizeof(s_fb));
    draw_status_bar(snap);
    if (snap->page == 0)      draw_page_blocks(snap, now);
    else if (snap->page == 1) draw_page_drive(snap, now);
    else if (snap->page == 2) draw_page_gmeter(snap);
    else if (snap->page == 3) draw_page_diag(snap, now);
    else                      draw_page_gps(snap, now);
    draw_missing_banner(snap);
    flush_fb();
}

void ssd1351_task(void *arg) {
    (void)arg;
    telemetry_snapshot_t snap;
    const TickType_t period = pdMS_TO_TICKS(1000 / DISP_REFRESH_HZ);
    bool post_boot_reinit = false;
    while (1) {
        /* One-shot full hardware reset + re-init ~2.8 s after boot (after Wi-Fi phy_init / SD / GPS spikes settle).
         * Matches pressing the MCU RESET button automatically on every cold power-on! */
        if (!post_boot_reinit && s_spi && esp_timer_get_time() >= 2800000ULL) {
            post_boot_reinit = true;
            ssd1351_hw_reset_and_init();
            ESP_LOGI(TAG, "SSD1351 post-boot cold-rail re-init done");
        }
        app_state_get(&snap);
        ssd1351_render_telemetry(&snap);
        vTaskDelay(period);
    }
}
