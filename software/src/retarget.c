#include "stm32f1xx_hal.h"

#include "FreeRTOS.h"

#include <errno.h>
#include <string.h>
#include <sys/unistd.h>

#include "rtt.h"

/*
 * printf() goes to SEGGER RTT up-channel 0 (read over SWD by J-Link, no extra pin).
 * Up-channel 1 carries the binary telemetry frames (see telemetry.h).
 * SWO/ITM can't be used on this board: PB3 (TRACESWO) is wired as SPI1 SCK.
 *
 * Minimal RTT control block, layout-compatible with SEGGER's. The J-Link host finds it by
 * scanning RAM for the "SEGGER RTT" id. Writes are non-blocking: when the host isn't reading
 * and the buffer is full, extra output is dropped.
 */

#ifndef RTT_UP_BUFFER_SIZE
#define RTT_UP_BUFFER_SIZE 1024u
#endif

/* Holds the GSV burst of the 8 modules (about 1.3 KB within 200 ms) between two host reads. */
#ifndef RTT_TELEMETRY_BUFFER_SIZE
#define RTT_TELEMETRY_BUFFER_SIZE 2048u
#endif

typedef struct {
	const char *name;
	char *buffer;
	unsigned size;
	volatile unsigned wr_off;
	volatile unsigned rd_off;
	unsigned flags;
} RttRingBuffer;

typedef struct {
	char id[16];
	int max_up_buffers;
	int max_down_buffers;
	RttRingBuffer up[2];
	RttRingBuffer down[1];
} RttControlBlock;

static char rtt_up_buffer[RTT_UP_BUFFER_SIZE];
static char rtt_telemetry_buffer[RTT_TELEMETRY_BUFFER_SIZE];
static char rtt_down_buffer[16];
RttControlBlock _SEGGER_RTT;

void Rtt_Init(void)
{
	RttControlBlock *cb = &_SEGGER_RTT;

	memset(cb, 0, sizeof(*cb));
	cb->max_up_buffers = 2;
	cb->max_down_buffers = 1;

	cb->up[0].name = "Terminal";
	cb->up[0].buffer = rtt_up_buffer;
	cb->up[0].size = sizeof(rtt_up_buffer);

	cb->up[RTT_CHANNEL_TELEMETRY].name = "Telemetry";
	cb->up[RTT_CHANNEL_TELEMETRY].buffer = rtt_telemetry_buffer;
	cb->up[RTT_CHANNEL_TELEMETRY].size = sizeof(rtt_telemetry_buffer);

	cb->down[0].name = "Terminal";
	cb->down[0].buffer = rtt_down_buffer;
	cb->down[0].size = sizeof(rtt_down_buffer);

	/* Publish the id last so the host never sees a half-initialised block. */
	__DMB();
	memcpy(&cb->id[7], "RTT", 4);
	__DMB();
	memcpy(&cb->id[0], "SEGGER ", 7);
	__DMB();
}

/* whole: write all of data or nothing, so a frame is never cut. Otherwise the tail is dropped. */
static bool rtt_write(unsigned channel, const char *data, unsigned len, bool whole)
{
	RttRingBuffer *rb = &_SEGGER_RTT.up[channel];
	if (rb->buffer == NULL)
	{
		return false;
	}

	/*
	 * Mask only interrupts at configMAX_SYSCALL_INTERRUPT_PRIORITY and below, like a FreeRTOS
	 * critical section, but usable before the scheduler starts and from an ISR. A full
	 * __disable_irq() here held the soft UART tick (TIM3, priority 4) back for the whole copy
	 * of a printf block (up to ~1 KB), long enough to corrupt bytes on every soft UART at once.
	 */
	uint32_t basepri = __get_BASEPRI();
	__set_BASEPRI_MAX(configMAX_SYSCALL_INTERRUPT_PRIORITY);
	__DSB();
	__ISB();

	unsigned wr = rb->wr_off;
	unsigned rd = rb->rd_off;
	unsigned free_bytes = (rd > wr) ? (rd - wr - 1u) : (rb->size - (wr - rd) - 1u);
	bool fits = (len <= free_bytes);
	if (!fits)
	{
		len = whole ? 0u : free_bytes;
	}

	while (len-- > 0u)
	{
		rb->buffer[wr++] = *data++;
		if (wr >= rb->size)
		{
			wr = 0;
		}
	}
	__DMB();
	rb->wr_off = wr;

	__set_BASEPRI(basepri);
	return fits;
}

bool Rtt_WriteBlock(unsigned channel, const void *data, unsigned len)
{
	return rtt_write(channel, data, len, true);
}

int _write(int file, char *ptr, int len)
{
	(void)file;
	if (ptr == NULL || len <= 0)
	{
		errno = EINVAL;
		return -1;
	}

	(void)rtt_write(RTT_CHANNEL_CONSOLE, ptr, (unsigned)len, false);
	return len;
}
