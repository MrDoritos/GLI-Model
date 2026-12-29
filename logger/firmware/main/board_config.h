#pragma once

#include "driver/spi_master.h"
#include "driver/i2c_master.h"

/* ============================================================================
 * Mk5 GLI Stage 1 Data Logger — Locked Pinout & Hardware Configuration
 * MCU: ESP32-S3-WROOM-1-N16R8 (16 MB Flash, 8 MB Octal PSRAM, ESP-IDF 6.0)
 * Keep GPIO26..GPIO37 (Octal Flash/PSRAM), GPIO0/3/45/46 (strapping),
 * and GPIO19/20 (native USB) unused!
 * ============================================================================ */

#define LOGGER_FW_VERSION       "1.0-stg1"
#define LOGGER_PWR_LABEL        "AMS1117 5V"

/* --- I2C0: ADXL345 (3-axis accel, 3.3 V, tie CS=3V3, SDO=GND -> 0x53) --- */
#define IMU_I2C_PORT            I2C_NUM_0
#define IMU_I2C_SDA_GPIO        4
#define IMU_I2C_SCL_GPIO        5
#define IMU_I2C_FREQ_HZ         400000
#define IMU_INT1_GPIO           6
#define ADXL345_ADDR_PRIMARY    0x53
#define ADXL345_ADDR_ALT        0x1D
#define IMU_SAMPLE_RATE_HZ      400

/* --- SPI2 (FSPI): Waveshare 1.5" 128x128 16-bit RGB OLED (SSD1351) --- */
#define DISP_SPI_HOST           SPI2_HOST
#define DISP_MOSI_GPIO          11
#define DISP_SCLK_GPIO          12
#define DISP_CS_GPIO            10
#define DISP_DC_GPIO            9
#define DISP_RST_GPIO           8
#define DISP_SPI_CLOCK_HZ       20000000
#define DISP_REFRESH_HZ         18

/* --- SPI3 (HSPI): MCP2515 (8 MHz crystal, 500 kbps) + MicroSD breakout --- */
/* NOTE: MCP2515 NOT yet 3.3V-modded — use 1k/2k voltage dividers on SO & INT! */
#define BUS_SPI_HOST            SPI3_HOST
#define BUS_MOSI_GPIO           15
#define BUS_MISO_GPIO           16
#define BUS_SCLK_GPIO           17

#define CAN_CS_GPIO             18
#define CAN_INT_GPIO            21
#define CAN_SPI_CLOCK_HZ        1000000
/* Set to 1 for native VW TP 2.0 + KWP2000 polling (002, 115, 118 -> real Boost PSI!)
 * Set to 0 for standard ISO 15765-4 OBD-II Mode 01 (note: MED9.1 lacks PID 0x0B MAP). */
#define CAN_USE_TP20            1
#define CAN_TP20_TURBO          1
/* Set to 1 (OR hold GPIO1 button low at boot) to run a one-shot TP 2.0 scan of groups 001..255
 * and save all responding cells to /sdcard/logs/SCAN_01.CSV before resuming normal logging. */
#define CAN_TP20_SCAN_ALL       0
/* Set to 1 for initial silent listen-only check on bench MED9.1 or in-car */
#define CAN_LISTEN_ONLY         0
/* Set to 1 for passive VW TP 2.0 + KWP2000 sniffing while VCDS polls (no TX, filters 0x280..0x588) */
#define CAN_SNIFF_TP20          0
/* Mk5 GLI ambient pressure baseline (~910 mbar logged -> 91.0 kPa; adjust to local elev) */
#define AMBIENT_PRESSURE_KPA    91.0f

#define SD_CS_GPIO              7
#define SD_MOUNT_POINT          "/sdcard"
#define SD_SPI_CLOCK_KHZ        10000
/* Set to 1 ONLY if your SD breakout fails to tri-state MISO when CS=HIGH
 * (moves SD onto SPI2 alongside write-only SSD1351, isolating MCP2515 on SPI3). */
#define SD_USE_SHARED_SPI2      0

/* --- Controls & Status --- */
#define BTN_MARK_GPIO           1       /* active LOW, internal pull-up */
#define LED_STATUS_GPIO         2       /* optional */

/* --- Ring Buffer & Flush Timing --- */
#define LOG_RING_CAP_PSRAM      16384   /* ~1 MB in Octal PSRAM (~40 s buffer @ 400 Hz) */
#define LOG_RING_CAP_SRAM       512     /* fallback if PSRAM unavailable */
#define SD_FLUSH_INTERVAL_MS    250
#define SD_FSYNC_INTERVAL_MS    2000

/* --- Retry Interval for Missing / Disconnected Components --- */
#define SUBSYS_RETRY_MS         3000

/* --- Wi-Fi SoftAP & Phone Web UI (192.168.4.1) --- */
#define WIFI_AP_ENABLED         1
#define WIFI_AP_SSID            "GLI-Logger"
#define WIFI_AP_PASS            "mk5gli20t"
#define WIFI_AP_CHANNEL         6
#define WIFI_AP_MAX_CONN        2
#define TP20_MAX_GROUPS         6
