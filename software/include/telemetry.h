#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "gnss.h"
#include "nmea.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Binary frames on RTT up-channel 1, read by tools/bridge.py for the web interface.
 * Frame: 0xEC, type, len, payload[len], xor of type..payload. Payloads are little-endian.
 *
 * GSV (1), one per GSV sentence: u8 module, u8 constellation, u8 count,
 *   then count x { u8 prn, u8 elevation_deg, u16 azimuth_deg, u8 cn0_dbhz }.
 * MODULE (2), one per module per second: u8 module, u8 flags (bit0 alive, bit1 fix),
 *   u8 fix_quality, u8 satellites, u16 hdop_centi, u16 fault_score, i32 lat_e7, i32 lon_e7,
 *   i32 alt_cm, u32 nmea_sentences, u32 nmea_checksum_errors.
 * FUSION (3), once per second after the 8 MODULE frames: u32 tick_ms, u8 status, u8 has_fix,
 *   u8 used_modules, u8 rejected_modules, i32 lat_e7, i32 lon_e7, i32 alt_cm,
 *   u16 avg_hdop_centi, u16 max_residual_cm, u32 epoch_time_ms, u8 clock_on_hse.
 */
#define TELEMETRY_SYNC 0xECu
#define TELEMETRY_TYPE_GSV 1u
#define TELEMETRY_TYPE_MODULE 2u
#define TELEMETRY_TYPE_FUSION 3u

void Telemetry_SendGsv(uint8_t module_index, GnssConstellation constellation, const NmeaGsv *gsv);
void Telemetry_SendStatus(bool clock_on_hse);

#ifdef __cplusplus
}
#endif
