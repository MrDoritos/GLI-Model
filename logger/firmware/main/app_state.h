#pragma once

#include <stdbool.h>
#include <stdint.h>

#define APP_MAX_GROUPS 6
#define APP_MAX_DTCS   32

typedef struct {
    uint16_t code;          /* Raw 16-bit SAE/VAG DTC (top 2 bits = P/C/B/U, 14 bits = digits) */
    uint8_t  status;        /* KWP2000 status byte */
} app_dtc_t;

typedef struct {
    uint8_t  group;
    uint8_t  cell_count;
    uint8_t  types[4];
    float    vals[4];
} app_group_snap_t;

typedef enum {
    DTC_REQ_NONE = 0,
    DTC_REQ_READ,
    DTC_REQ_CLEAR,
} dtc_req_t;

typedef enum {
    SUBSYS_STAGE1_NONE = 0, /* intentionally not installed yet (e.g., GPS) */
    SUBSYS_INIT,
    SUBSYS_OK,
    SUBSYS_NO_DATA,         /* controller alive, waiting for traffic/frames */
    SUBSYS_MISSING,         /* failed probe / unplugged */
    SUBSYS_ERROR,           /* runtime fault / mount error */
} subsys_state_t;

typedef struct {
    subsys_state_t state;
    char detail[24];        /* short diagnostic label for Page 3 */
} subsys_status_t;

typedef enum {
    REC_IMU  = 1,
    REC_CAN  = 2,
    REC_MARK = 3,
    REC_TP20 = 4,
    REC_KWP  = 5,
    REC_GPS  = 6,
    REC_PPS  = 7,
} log_rec_type_t;

/* Compact fixed-size record stored in PSRAM lock-free-style spinlock ring buffer */
typedef struct {
    uint64_t t_us;
    uint32_t seq;
    uint8_t  type;
    uint8_t  mark;
    uint16_t valid_mask;    /* bitmask of populated CAN fields */
    float ax_g, ay_g, az_g;
    float gx_dps, gy_dps, gz_dps;
    float imu_temp_c;
    float rpm;
    float speed_kph;
    float map_kpa;
    float maf_gs;
    float thr_pct;
    float pedal_pct;
    float iat_c;
    float timing_deg;
    float coolant_c;
    float ecu_v;
    uint32_t can_id;        /* populated for REC_TP20 / group # for REC_KWP */
    uint8_t  can_dlc;       /* DLC for REC_TP20 / cell count for REC_KWP */
    uint8_t  can_data[8];   /* raw bytes for REC_TP20 / cell types[0..3] for REC_KWP */
    float    kwp_vals[4];   /* decoded values for REC_KWP */
    double   gps_lat_deg;   /* populated for REC_GPS */
    double   gps_lon_deg;   /* populated for REC_GPS */
    uint32_t gps_ms;        /* iTOW ms for REC_GPS */
} log_record_t;

#define CAN_BIT_RPM      (1u << 0)
#define CAN_BIT_SPEED    (1u << 1)
#define CAN_BIT_MAP      (1u << 2)
#define CAN_BIT_MAF      (1u << 3)
#define CAN_BIT_THR      (1u << 4)
#define CAN_BIT_PEDAL    (1u << 5)
#define CAN_BIT_IAT      (1u << 6)
#define CAN_BIT_TIMING   (1u << 7)
#define CAN_BIT_COOLANT  (1u << 8)
#define CAN_BIT_ECUV     (1u << 9)

typedef struct {
    /* Subsystem health */
    subsys_status_t disp;
    subsys_status_t imu;
    subsys_status_t can;
    subsys_status_t sd;
    subsys_status_t gps;

    /* Live GPS readings (SEQuRE M10-25Q, 10 Hz UBX-NAV-PVT + NAV-SAT) */
    uint8_t  gps_fix_type;
    uint8_t  gps_sats;
    uint32_t gps_hz;
    uint64_t gps_last_us;
    double   gps_lat_deg;
    double   gps_lon_deg;
    float    gps_alt_m;
    float    gps_speed_kph;
    float    gps_heading_deg;
    float    gps_hacc_m;
    uint32_t gps_itow_ms;
    uint16_t gps_utc_year;
    uint8_t  gps_utc_mon;
    uint8_t  gps_utc_day;
    uint8_t  gps_utc_hr;
    uint8_t  gps_utc_min;
    uint8_t  gps_utc_sec;
    uint8_t  gps_utc_valid;
    uint32_t gps_rx_bps;
    uint32_t gps_baud;
    uint8_t  gps_sat_total;
    uint8_t  gps_sat_used;
    uint8_t  gps_sat_gps;
    uint8_t  gps_sat_gal;
    uint8_t  gps_sat_bds;
    uint8_t  gps_sat_glo;
    uint8_t  gps_top_cno[4];
    char     gps_top_lbl[4][8];
    uint32_t gps_pps_count;
    uint32_t gps_pps_period_us;
    uint64_t gps_pps_last_us;

    /* Live IMU readings (ISM330DHCX 6-DoF accel + gyro + die temp) */
    float ax_g, ay_g, az_g;
    float gx_dps, gy_dps, gz_dps;
    float imu_temp_c;
    float peak_g;
    uint32_t imu_hz;
    uint32_t imu_int_hz;
    bool     imu_int_active;
    uint64_t imu_last_us;

    /* Live OBD-II / CAN readings */
    float rpm;
    float speed_kph;
    float map_kpa;
    float boost_psi;
    float maf_gs;
    float thr_pct;
    float pedal_pct;
    float iat_c;
    float timing_deg;
    float coolant_c;
    float ecu_v;
    float spec_boost_mbar;
    float load_pct;
    float n75_pct;
    float inj_ms;
    bool  tp20_turbo;
    uint16_t can_valid_mask;
    uint32_t can_hz;
    uint64_t can_last_us;
    uint8_t  can_eflg;
    uint8_t  can_tec;
    uint8_t  can_rec;

    /* One-shot boot 17-Instruments (0x17, Group 002) snapshot */
    bool     cluster_valid;
    float    odo_km;
    float    fuel_liters;
    float    fuel_ohm;
    float    fuel_mass_kg;
    char     cluster_raw[48];

    /* Dynamic TP 2.0 logged groups, 4-bit block masks & slow background carousel */
    uint8_t  log_group_count;
    uint8_t  log_groups[APP_MAX_GROUPS];
    uint8_t  log_bmasks[APP_MAX_GROUPS];
    bool     carousel_enabled;
    uint8_t  carousel_last_grp;
    app_group_snap_t carousel_last_snap;
    app_group_snap_t group_snaps[APP_MAX_GROUPS];

    /* KWP2000 Fault Codes (DTCs) — persisted to NVS & appended to /sdcard/logs/DTCS.CSV */
    bool     dtc_busy;
    bool     dtc_has_read;
    bool     dtc_from_nvs;
    char     dtc_msg[48];
    uint32_t dtc_read_seq;
    uint32_t dtc_read_uptime_s;
    uint32_t dtc_sd_saves;
    uint8_t  dtc_count;
    app_dtc_t dtcs[APP_MAX_DTCS];

    /* SD & logging stats */
    char     log_filename[24];
    uint32_t sd_bytes_written;
    uint32_t sd_free_mb;
    uint32_t ring_drops;
    uint32_t ring_used;
    uint32_t ring_cap;
    bool     psram_active;

    /* Wi-Fi AP info */
    bool     ap_active;
    uint8_t  ap_clients;

    /* UI & sync marker */
    uint8_t  page;          /* 0=Drive, 1=G-Meter, 2=Diag */
    uint32_t mark_count;
    uint64_t flash_until_us;
    uint64_t boot_us;
} telemetry_snapshot_t;

void app_state_lock(void);
void app_state_unlock(void);
void app_spi3_lock(void);
void app_spi3_unlock(void);
void app_tp20_txn_lock(void);
void app_tp20_txn_unlock(void);
void app_sd_set_wants_bus(bool wants);
bool app_sd_wants_bus(void);
void app_sd_set_paused(bool paused);
bool app_sd_is_paused(void);
telemetry_snapshot_t *app_state_mut(void);
void app_state_get(telemetry_snapshot_t *out);

bool log_ring_push(const log_record_t *rec);
bool log_ring_pop(log_record_t *out);
void log_ring_stats(uint32_t *used, uint32_t *cap, uint32_t *drops);
void app_trigger_sync_mark(void);

uint8_t app_groups_get(uint8_t *out_groups, uint8_t max_out);
uint8_t app_groups_get_masked(uint8_t *out_groups, uint8_t *out_masks, uint8_t max_out);
bool    app_groups_set(const uint8_t *groups, uint8_t count, bool persist_nvs);
bool    app_groups_set_masked(const uint8_t *groups, const uint8_t *masks, uint8_t count, bool persist_nvs);
void    app_carousel_set(bool enabled, bool persist_nvs);
bool    app_carousel_get(void);

void      app_dtc_request(dtc_req_t req);
dtc_req_t app_dtc_take_pending(void);
bool      app_dtc_save_to_sd(void);
void      app_dtc_persist_nvs(const app_dtc_t *list, uint8_t count, uint32_t uptime_s);
