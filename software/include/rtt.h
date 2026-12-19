#pragma once

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

#define RTT_CHANNEL_CONSOLE 0u
#define RTT_CHANNEL_TELEMETRY 1u

void Rtt_Init(void);

/* Writes the whole block or nothing. Returns false when the host is not reading fast enough. */
bool Rtt_WriteBlock(unsigned channel, const void *data, unsigned len);

#ifdef __cplusplus
}
#endif
