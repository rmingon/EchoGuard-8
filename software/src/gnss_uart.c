#include "gnss_uart.h"

#include "FreeRTOS.h"
#include "task.h"

#include <stdbool.h>
#include <stddef.h>
#include <string.h>

static UART_HandleTypeDef huart1;
static UART_HandleTypeDef huart2;
static UART_HandleTypeDef huart3;

#ifndef GNSS_UART_RING_SIZE
#define GNSS_UART_RING_SIZE 256u
#endif

typedef struct {
	volatile uint16_t head;
	volatile uint16_t tail;
	uint8_t buffer[GNSS_UART_RING_SIZE];
} RingBuffer;

static RingBuffer rb_usart1;
static RingBuffer rb_usart2;
static RingBuffer rb_usart3;

typedef enum {
	SOFT_RX_IDLE = 0,
	SOFT_RX_START = 1,
	SOFT_RX_DATA = 2,
	SOFT_RX_STOP = 3,
} SoftRxState;

/*
 * Oversampling of the software UART: the TIM3 tick runs at baud * soft_oversample. 8 up to 9600
 * baud, 4 above: the tick costs a few hundred cycles, so 19200 * 8 would leave no CPU at 72 MHz.
 */
#define SOFT_UART_OVERSAMPLE_LOW_BAUD 8u
#define SOFT_UART_OVERSAMPLE_HIGH_BAUD 4u
static uint8_t soft_oversample = SOFT_UART_OVERSAMPLE_LOW_BAUD;

typedef struct {
	/* RX: ticks are counted down to the next sampling point. */
	SoftRxState state;
	uint8_t rx_count;
	uint8_t rx_bits;
	uint8_t rx_byte;
	RingBuffer rb;

	/*
	 * TX, driven from the same tick. Idle when tx_pos >= tx_len. The writer only touches the
	 * buffer while idle and publishes it by setting tx_len last.
	 */
	uint8_t tx_buf[GNSS_UART_TX_SIZE];
	volatile uint16_t tx_len;
	volatile uint16_t tx_pos;
	uint16_t tx_shift; /* Frame bits left to send, LSB first (start, 8 data, stop). */
	uint8_t tx_count; /* Ticks left in the current bit. */
	uint8_t tx_bits_left;
} SoftUartChannel;

/* Pins of the channels that use the software UART, resolved once at init for the tick. */
typedef struct {
	SoftUartChannel *ch;
	volatile uint32_t *tx_bsrr;
	uint32_t tx_mask;
	bool rx_on_gpiob; /* Soft RX pins are all on GPIOA or GPIOB. */
	uint16_t rx_mask;
} SoftUartPins;

static SoftUartPins soft_pins[GNSS_MODULE_COUNT];
static uint8_t soft_pin_count;

static SoftUartChannel soft_channels[GNSS_MODULE_COUNT];

static uint8_t rx_byte_usart1;
static uint8_t rx_byte_usart2;
static uint8_t rx_byte_usart3;

const GnssUartPins kGnssUartPins[GNSS_MODULE_COUNT] = {
	{.module_index = 1,
	 .tx_port = GPIOB,
	 .tx_pin = GPIO_PIN_10,
	 .rx_port = GPIOB,
	 .rx_pin = GPIO_PIN_11,
	 .uart_instance = USART3},
	{.module_index = 2,
	 .tx_port = GPIOA,
	 .tx_pin = GPIO_PIN_2,
	 .rx_port = GPIOA,
	 .rx_pin = GPIO_PIN_3,
	 .uart_instance = USART2},
	{.module_index = 3,
	 .tx_port = GPIOB,
	 .tx_pin = GPIO_PIN_6,
	 .rx_port = GPIOB,
	 .rx_pin = GPIO_PIN_7,
	 .uart_instance = USART1},
	{.module_index = 4,
	 .tx_port = GPIOB,
	 .tx_pin = GPIO_PIN_8,
	 .rx_port = GPIOB,
	 .rx_pin = GPIO_PIN_9,
	 .uart_instance = NULL},
	{.module_index = 5,
	 .tx_port = GPIOB,
	 .tx_pin = GPIO_PIN_12,
	 .rx_port = GPIOB,
	 .rx_pin = GPIO_PIN_13,
	 .uart_instance = NULL},
	{.module_index = 6,
	 .tx_port = GPIOB,
	 .tx_pin = GPIO_PIN_14,
	 .rx_port = GPIOB,
	 .rx_pin = GPIO_PIN_15,
	 .uart_instance = NULL},
	{.module_index = 7,
	 .tx_port = GPIOA,
	 .tx_pin = GPIO_PIN_4,
	 .rx_port = GPIOA,
	 .rx_pin = GPIO_PIN_5,
	 .uart_instance = NULL},
	{.module_index = 8,
	 .tx_port = GPIOA,
	 .tx_pin = GPIO_PIN_6,
	 .rx_port = GPIOA,
	 .rx_pin = GPIO_PIN_7,
	 .uart_instance = NULL},
};

static UART_HandleTypeDef *hardware_handle_for_instance(USART_TypeDef *instance) {
	if (instance == USART1) {
		return &huart1;
	}
	if (instance == USART2) {
		return &huart2;
	}
	if (instance == USART3) {
		return &huart3;
	}
	return NULL;
}

static RingBuffer *ring_for_instance(USART_TypeDef *instance) {
	if (instance == USART1) {
		return &rb_usart1;
	}
	if (instance == USART2) {
		return &rb_usart2;
	}
	if (instance == USART3) {
		return &rb_usart3;
	}
	return NULL;
}

static uint8_t *rx_byte_for_instance(USART_TypeDef *instance) {
	if (instance == USART1) {
		return &rx_byte_usart1;
	}
	if (instance == USART2) {
		return &rx_byte_usart2;
	}
	if (instance == USART3) {
		return &rx_byte_usart3;
	}
	return NULL;
}

UART_HandleTypeDef *GnssUart_GetHardwareHandle(uint8_t module_index) {
	for (size_t i = 0; i < GNSS_MODULE_COUNT; i++) {
		if (kGnssUartPins[i].module_index == module_index) {
			return hardware_handle_for_instance(kGnssUartPins[i].uart_instance);
		}
	}
	return NULL;
}

void GnssUart_GpioInit(void) {
	__HAL_RCC_AFIO_CLK_ENABLE();
	__HAL_RCC_GPIOA_CLK_ENABLE();
	__HAL_RCC_GPIOB_CLK_ENABLE();

	/* GNSS #3 uses USART1 remapped to PB6/PB7. */
	__HAL_AFIO_REMAP_USART1_ENABLE();

	for (size_t i = 0; i < GNSS_MODULE_COUNT; i++) {
		const GnssUartPins *pins = &kGnssUartPins[i];

		GPIO_InitTypeDef gpio = {0};

		/*
		 * RX: input (works for both HW UART and SW UART). Pull-up keeps the line at the UART
		 * idle level when the module is not populated, so empty footprints don't feed noise.
		 */
		gpio.Pin = pins->rx_pin;
		gpio.Mode = GPIO_MODE_INPUT;
		gpio.Pull = GPIO_PULLUP;
		HAL_GPIO_Init(pins->rx_port, &gpio);

		/*
		 * TX: HW UART uses alternate function; software UART drives a push-pull GPIO, set to the
		 * idle (high) level before switching it to output so the module never sees a start bit.
		 */
		gpio.Pin = pins->tx_pin;
		gpio.Pull = GPIO_NOPULL;
		gpio.Speed = GPIO_SPEED_FREQ_HIGH;
		if (pins->uart_instance != NULL) {
			gpio.Mode = GPIO_MODE_AF_PP;
		} else {
			HAL_GPIO_WritePin(pins->tx_port, pins->tx_pin, GPIO_PIN_SET);
			gpio.Mode = GPIO_MODE_OUTPUT_PP;
		}
		HAL_GPIO_Init(pins->tx_port, &gpio);
	}
}

static void uart_init(UART_HandleTypeDef *huart, USART_TypeDef *instance, uint32_t baudrate) {
	huart->Instance = instance;
	huart->Init.BaudRate = baudrate;
	huart->Init.WordLength = UART_WORDLENGTH_8B;
	huart->Init.StopBits = UART_STOPBITS_1;
	huart->Init.Parity = UART_PARITY_NONE;
	huart->Init.Mode = UART_MODE_TX_RX;
	huart->Init.HwFlowCtl = UART_HWCONTROL_NONE;
	huart->Init.OverSampling = UART_OVERSAMPLING_16;
	(void)HAL_UART_Init(huart);
}

void GnssUart_HardwareUartsInit(uint32_t baudrate) {
	__HAL_RCC_USART1_CLK_ENABLE();
	__HAL_RCC_USART2_CLK_ENABLE();
	__HAL_RCC_USART3_CLK_ENABLE();

	/*
	 * Note: only GNSS modules #1..#3 are wired to valid STM32F103 hardware USART pin pairs:
	 * - #1: USART3 (PB10/PB11)
	 * - #2: USART2 (PA2/PA3)
	 * - #3: USART1 remap (PB6/PB7)
	 *
	 * Modules #4..#8 require a software UART (or other acquisition method) if you intend to
	 * receive from all 8 modules concurrently.
	 */
	uart_init(&huart1, USART1, baudrate);
	uart_init(&huart2, USART2, baudrate);
	uart_init(&huart3, USART3, baudrate);

	HAL_NVIC_SetPriority(USART1_IRQn, 6, 0);
	HAL_NVIC_EnableIRQ(USART1_IRQn);
	HAL_NVIC_SetPriority(USART2_IRQn, 6, 0);
	HAL_NVIC_EnableIRQ(USART2_IRQn);
	HAL_NVIC_SetPriority(USART3_IRQn, 6, 0);
	HAL_NVIC_EnableIRQ(USART3_IRQn);
}

void GnssUart_StartHardwareRx(void) {
	(void)HAL_UART_Receive_IT(&huart1, &rx_byte_usart1, 1);
	(void)HAL_UART_Receive_IT(&huart2, &rx_byte_usart2, 1);
	(void)HAL_UART_Receive_IT(&huart3, &rx_byte_usart3, 1);
}

static void ring_push_byte(RingBuffer *rb, uint8_t byte) {
	uint16_t head = rb->head;
	uint16_t next = (uint16_t)((head + 1u) % (uint16_t)sizeof(rb->buffer));
	if (next == rb->tail) {
		return;
	}
	rb->buffer[head] = byte;
	rb->head = next;
}

static size_t ring_pop_bytes(RingBuffer *rb, uint8_t *dst, size_t max_len) {
	size_t count = 0;
	while (count < max_len) {
		uint16_t tail = rb->tail;
		if (tail == rb->head) {
			break;
		}
		dst[count++] = rb->buffer[tail];
		rb->tail = (uint16_t)((tail + 1u) % (uint16_t)sizeof(rb->buffer));
	}
	return count;
}

size_t GnssUart_ReadBytes(uint8_t module_index, uint8_t *dst, size_t max_len) {
	UART_HandleTypeDef *huart = GnssUart_GetHardwareHandle(module_index);
	if (huart != NULL && huart->Instance != NULL) {
		RingBuffer *rb = ring_for_instance(huart->Instance);
		if (rb == NULL) {
			return 0;
		}
		return ring_pop_bytes(rb, dst, max_len);
	}

	if (module_index < 1 || module_index > GNSS_MODULE_COUNT) {
		return 0;
	}
	return ring_pop_bytes(&soft_channels[module_index - 1].rb, dst, max_len);
}

void GnssUart_IrqHandler(USART_TypeDef *instance) {
	UART_HandleTypeDef *huart = hardware_handle_for_instance(instance);
	if (huart == NULL) {
		return;
	}
	HAL_UART_IRQHandler(huart);
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart) {
	if (huart == NULL || huart->Instance == NULL) {
		return;
	}
	RingBuffer *rb = ring_for_instance(huart->Instance);
	uint8_t *byte = rx_byte_for_instance(huart->Instance);
	if (rb == NULL || byte == NULL) {
		return;
	}
	ring_push_byte(rb, *byte);
	(void)HAL_UART_Receive_IT(huart, byte, 1);
}

#define SOFT_UART_FAST __attribute__((optimize("O2")))

static inline SOFT_UART_FAST void soft_tx_tick(const SoftUartPins *p, uint8_t os) {
	SoftUartChannel *ch = p->ch;
	if (ch->tx_pos >= ch->tx_len) {
		return;
	}
	if (ch->tx_count == 0) {
		if (ch->tx_bits_left == 0) {
			ch->tx_shift = (uint16_t)(((uint16_t)ch->tx_buf[ch->tx_pos] << 1) | 0x200u);
			ch->tx_bits_left = 10u;
		}
		*p->tx_bsrr = (ch->tx_shift & 1u) ? p->tx_mask : (p->tx_mask << 16);
		ch->tx_shift >>= 1;
		ch->tx_bits_left--;
		ch->tx_count = os;
	}
	/* The byte is done once its stop bit has lasted a full bit time. */
	if (--ch->tx_count == 0 && ch->tx_bits_left == 0) {
		ch->tx_pos++;
	}
}

static inline SOFT_UART_FAST void soft_rx_tick(SoftUartChannel *ch, bool level, uint8_t os) {
	if (ch->state == SOFT_RX_IDLE) {
		if (!level) {
			ch->state = SOFT_RX_START;
			ch->rx_count = (uint8_t)(os / 2u);
		}
		return;
	}
	if (--ch->rx_count != 0) {
		return;
	}
	ch->rx_count = os;

	switch (ch->state) {
	case SOFT_RX_START:
		if (level) {
			ch->state = SOFT_RX_IDLE; /* Glitch, not a start bit. */
		} else {
			ch->state = SOFT_RX_DATA;
			ch->rx_bits = 0;
			ch->rx_byte = 0;
		}
		break;
	case SOFT_RX_DATA:
		ch->rx_byte = (uint8_t)((ch->rx_byte >> 1) | (level ? 0x80u : 0u));
		if (++ch->rx_bits == 8u) {
			ch->state = SOFT_RX_STOP;
		}
		break;
	default: /* SOFT_RX_STOP */
		if (level) {
			ring_push_byte(&ch->rb, ch->rx_byte);
		}
		ch->state = SOFT_RX_IDLE;
		break;
	}
}

static SOFT_UART_FAST void soft_uart_tick(void) {
	/* One read per port: every channel is sampled at the same instant, and IDR is slow (APB2). */
	uint32_t idr_a = GPIOA->IDR;
	uint32_t idr_b = GPIOB->IDR;
	uint8_t os = soft_oversample;

	for (uint8_t i = 0; i < soft_pin_count; i++) {
		const SoftUartPins *p = &soft_pins[i];
		soft_tx_tick(p, os);
		soft_rx_tick(p->ch, ((p->rx_on_gpiob ? idr_b : idr_a) & p->rx_mask) != 0, os);
	}
}

void GnssUart_SoftUartInit(uint32_t baudrate) {
	/* Stop the tick first: this may run again to change the baud rate. */
	TIM3->CR1 = 0;
	memset(soft_channels, 0, sizeof(soft_channels));
	soft_oversample = (baudrate > 9600u) ? SOFT_UART_OVERSAMPLE_HIGH_BAUD : SOFT_UART_OVERSAMPLE_LOW_BAUD;

	soft_pin_count = 0;
	for (size_t i = 0; i < GNSS_MODULE_COUNT; i++) {
		const GnssUartPins *pins = &kGnssUartPins[i];
		if (pins->uart_instance != NULL) {
			continue;
		}
		SoftUartPins *p = &soft_pins[soft_pin_count++];
		p->ch = &soft_channels[i];
		p->tx_bsrr = &pins->tx_port->BSRR;
		p->tx_mask = pins->tx_pin;
		p->rx_on_gpiob = (pins->rx_port == GPIOB);
		p->rx_mask = pins->rx_pin;
	}

	/*
	 * TIM3 only generates the sampling tick (update interrupt, no channel enabled), so its
	 * channel pins (PA6/PA7/PB0/PB1) keep their GPIO roles. TIM2 is left to the PPS capture.
	 *
	 * The timer counts the raw timer clock (no prescaler): at 72 MHz the tick period is
	 * rounded to 1/72 us, which keeps the baud error far below the UART tolerance.
	 */
	__HAL_RCC_TIM3_CLK_ENABLE();

	uint32_t tim_clk = HAL_RCC_GetPCLK1Freq();
	if ((RCC->CFGR & RCC_CFGR_PPRE1) != RCC_CFGR_PPRE1_DIV1) {
		tim_clk *= 2u;
	}

	uint32_t tick_hz = baudrate * soft_oversample;
	uint32_t period = (tim_clk + (tick_hz / 2u)) / tick_hz;
	if (period < 2u) {
		period = 2u;
	}
	if (period > 0x10000u) {
		period = 0x10000u;
	}

	/*
	 * Priority 4: above the USART/TIM2/SPI interrupts (6) so a sampling tick is never held
	 * back by them, and above configMAX_SYSCALL_INTERRUPT_PRIORITY (5) so FreeRTOS critical
	 * sections do not mask it either. Allowed because the tick path calls no FreeRTOS API.
	 * A delayed tick shifts the sampling point by one oversampling step.
	 */
	HAL_NVIC_SetPriority(TIM3_IRQn, 4, 0);
	HAL_NVIC_EnableIRQ(TIM3_IRQn);

	TIM3->CR1 = 0;
	TIM3->PSC = 0;
	TIM3->ARR = (uint16_t)(period - 1u);
	TIM3->CNT = 0;
	TIM3->EGR = TIM_EGR_UG;
	TIM3->SR = 0;
	TIM3->DIER = TIM_DIER_UIE;
	TIM3->CR1 = TIM_CR1_CEN;
}

void GnssUart_TimIrqHandler(void) {
	if ((TIM3->SR & TIM_SR_UIF) != 0) {
		TIM3->SR = ~TIM_SR_UIF;
		soft_uart_tick();
	}
}

static SoftUartChannel *soft_channel_for_module(uint8_t module_index) {
	if (module_index < 1 || module_index > GNSS_MODULE_COUNT) {
		return NULL;
	}
	if (kGnssUartPins[module_index - 1].uart_instance != NULL) {
		return NULL;
	}
	return &soft_channels[module_index - 1];
}

bool GnssUart_TxBusy(uint8_t module_index) {
	SoftUartChannel *ch = soft_channel_for_module(module_index);
	return ch != NULL && ch->tx_pos < ch->tx_len;
}

/* Wait for a software channel to go idle: sleeps once the scheduler runs, spins before. */
static bool soft_tx_wait_idle(uint8_t module_index, uint32_t start, uint32_t timeout_ms) {
	while (GnssUart_TxBusy(module_index)) {
		if ((HAL_GetTick() - start) >= timeout_ms) {
			return false;
		}
		if (xTaskGetSchedulerState() == taskSCHEDULER_RUNNING) {
			vTaskDelay(1);
		}
	}
	return true;
}

bool GnssUart_Write(uint8_t module_index, const uint8_t *data, size_t len, uint32_t timeout_ms) {
	if (data == NULL || len == 0) {
		return true;
	}

	UART_HandleTypeDef *huart = GnssUart_GetHardwareHandle(module_index);
	if (huart != NULL && huart->Instance != NULL) {
		if (len > 0xFFFFu) {
			return false;
		}
		return HAL_UART_Transmit(huart, data, (uint16_t)len, timeout_ms) == HAL_OK;
	}

	SoftUartChannel *ch = soft_channel_for_module(module_index);
	if (ch == NULL || len > sizeof(ch->tx_buf)) {
		return false;
	}

	uint32_t start = HAL_GetTick();
	if (!soft_tx_wait_idle(module_index, start, timeout_ms)) {
		return false;
	}

	ch->tx_len = 0;
	ch->tx_pos = 0;
	memcpy(ch->tx_buf, data, len);
	ch->tx_len = (uint16_t)len;

	return soft_tx_wait_idle(module_index, start, timeout_ms);
}
