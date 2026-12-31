#pragma once

#include <stdbool.h>
#include <stdint.h>

/* FreeRTOS task for SEQuRE M10-25Q (u-blox M10) 10 Hz UBX-NAV-PVT GPS on UART1.
 * Auto-probes 115200 / 9600 / 38400 baud, applies Automotive dynamic model + 10 Hz UBX-NAV-PVT
 * via UBX-CFG-VALSET, updates app_state, and pushes REC_GPS records to the SD ring buffer. */
void gps_m10_task(void *arg);
