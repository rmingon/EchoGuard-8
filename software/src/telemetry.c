#include "telemetry.h"

#include <string.h>

#include "gnss_fusion.h"
#include "rtt.h"

#define PAYLOAD_MAX 32u
#define FRESH_MS 2000u

typedef struct __attribute__((packed)) {
	uint8_t prn;
	uint8_t elevation_deg;
	uint16_t azimuth_deg;
	uint8_t cn0_dbhz;
} SatRecord;

typedef struct __attribute__((packed)) {
	uint8_t module;
	uint8_t constellation;
	uint8_t count;
	SatRecord sats[NMEA_GSV_SATS_PER_MSG];
} GsvRecord;

typedef struct __attribute__((packed)) {
	uint8_t module;
	uint8_t flags;
	uint8_t fix_quality;
	uint8_t satellites;
	uint16_t hdop_centi;
	uint16_t fault_score;
	int32_t lat_e7;
	int32_t lon_e7;
	int32_t alt_cm;
	uint32_t nmea_sentences;
	uint32_t nmea_checksum_errors;
} ModuleRecord;

typedef struct __attribute__((packed)) {
	uint32_t tick_ms;
	uint8_t status;
	uint8_t has_fix;
	uint8_t used_modules;
	uint8_t rejected_modules;
	int32_t lat_e7;
	int32_t lon_e7;
	int32_t alt_cm;
	uint16_t avg_hdop_centi;
	uint16_t max_residual_cm;
	uint32_t epoch_time_ms;
	uint8_t clock_on_hse;
} FusionRecord;

_Static_assert(sizeof(GsvRecord) <= PAYLOAD_MAX, "GsvRecord");
_Static_assert(sizeof(ModuleRecord) <= PAYLOAD_MAX, "ModuleRecord");
_Static_assert(sizeof(FusionRecord) <= PAYLOAD_MAX, "FusionRecord");

static void send(uint8_t type, const void *payload, uint8_t len) {
	uint8_t frame[PAYLOAD_MAX + 4u];
	frame[0] = TELEMETRY_SYNC;
	frame[1] = type;
	frame[2] = len;
	memcpy(&frame[3], payload, len);

	uint8_t sum = 0;
	for (unsigned i = 1; i < 3u + len; i++) {
		sum ^= frame[i];
	}
	frame[3u + len] = sum;
	(void)Rtt_WriteBlock(RTT_CHANNEL_TELEMETRY, frame, 4u + len);
}

void Telemetry_SendGsv(uint8_t module_index, GnssConstellation constellation, const NmeaGsv *gsv) {
	GsvRecord r;
	r.module = module_index;
	r.constellation = (uint8_t)constellation;
	r.count = gsv->sat_count;
	for (uint8_t i = 0; i < gsv->sat_count; i++) {
		r.sats[i].prn = gsv->sats[i].prn;
		r.sats[i].elevation_deg = gsv->sats[i].elevation_deg;
		r.sats[i].azimuth_deg = gsv->sats[i].azimuth_deg;
		r.sats[i].cn0_dbhz = gsv->sats[i].cn0_dbhz;
	}
	send(TELEMETRY_TYPE_GSV, &r, (uint8_t)(3u + r.count * sizeof(SatRecord)));
}

void Telemetry_SendStatus(bool clock_on_hse) {
	uint32_t now = HAL_GetTick();

	for (uint8_t i = 1; i <= GNSS_MODULE_COUNT; i++) {
		const GnssModuleState *m = Gnss_GetModule(i);
		bool alive = m->last_rx_tick != 0 && (now - m->last_rx_tick) <= FRESH_MS;
		bool fix = alive && m->has_fix && (now - m->last_fix_tick) <= FRESH_MS;

		uint16_t fault_score = 0;
		(void)GnssFusion_GetModuleFaultScore(i, &fault_score);

		ModuleRecord r = {0};
		r.module = i;
		r.flags = (uint8_t)((alive ? 1u : 0u) | (fix ? 2u : 0u));
		r.fix_quality = m->fix_quality;
		r.satellites = m->satellites;
		r.hdop_centi = m->hdop_centi;
		r.fault_score = fault_score;
		r.lat_e7 = m->lat_e7;
		r.lon_e7 = m->lon_e7;
		r.alt_cm = m->alt_cm;
		r.nmea_sentences = m->nmea_sentences;
		r.nmea_checksum_errors = m->nmea_checksum_errors;
		send(TELEMETRY_TYPE_MODULE, &r, sizeof(r));
	}

	GnssFusionResult f = {0};
	(void)GnssFusion_GetResult(&f);

	FusionRecord r = {0};
	r.tick_ms = now;
	r.status = (uint8_t)f.status;
	r.has_fix = f.has_fix ? 1u : 0u;
	r.used_modules = f.used_modules;
	r.rejected_modules = f.rejected_modules;
	r.lat_e7 = f.lat_e7;
	r.lon_e7 = f.lon_e7;
	r.alt_cm = f.alt_cm;
	r.avg_hdop_centi = f.avg_hdop_centi;
	r.max_residual_cm = f.max_residual_cm;
	r.epoch_time_ms = f.epoch_time_ms;
	r.clock_on_hse = clock_on_hse ? 1u : 0u;
	send(TELEMETRY_TYPE_FUSION, &r, sizeof(r));
}
