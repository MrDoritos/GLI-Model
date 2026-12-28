#pragma once

#include <stdbool.h>
#include <stdint.h>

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
} log_rec_type_t;

/* Compact fixed-size record stored in PSRAM lock-free-style spinlock ring buffer */
typedef struct {
    uint64_t t_us;
    uint32_t seq;
    uint8_t  type;
    uint8_t  mark;
    uint16_t valid_mask;    /* bitmask of populated CAN fields */
    float ax_g, ay_g, az_g;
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
    uint32_t can_id;        /* populated for REC_TP20 */
    uint8_t  can_dlc;
    uint8_t  can_data[8];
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

    /* Live IMU readings */
    float ax_g, ay_g, az_g;
    float peak_g;
    uint32_t imu_hz;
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

    /* SD & logging stats */
    char     log_filename[24];
    uint32_t sd_bytes_written;
    uint32_t sd_free_mb;
    uint32_t ring_drops;
    uint32_t ring_used;
    uint32_t ring_cap;
    bool     psram_active;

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
void app_sd_set_paused(bool paused);
bool app_sd_is_paused(void);
telemetry_snapshot_t *app_state_mut(void);
void app_state_get(telemetry_snapshot_t *out);

bool log_ring_push(const log_record_t *rec);
bool log_ring_pop(log_record_t *out);
void log_ring_stats(uint32_t *used, uint32_t *cap, uint32_t *drops);
void app_trigger_sync_mark(void);
