#pragma once

#include <stdint.h>

/* Returns a concise human-readable description for common VW/Audi 2.0T FSI (MED9.1 / BPY)
 * and generic SAE P/U codes. Never returns NULL. */
const char *dtc_describe(uint16_t code);

/* Formats KWP2000 DTC status byte into compact human-readable flags (e.g., "MIL,CONF" or "INT"). */
void dtc_status_flags(uint8_t status, char *out, int cap);
