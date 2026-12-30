/*
 * Copyright (c) 2018 Nordic Semiconductor ASA
 *
 * SPDX-License-Identifier: LicenseRef-Nordic-5-Clause
 */
#include <errno.h>
#include <nrf.h>
#include <esb.h>
#include <stddef.h>
#include <string.h>
#include <nrf_erratas.h>

#include <hal/nrf_radio.h>
#include <hal/nrf_timer.h>
#include <nrfx_timer.h>

#ifdef NRF53_SERIES
#include "hal/nrf_vreqctrl.h"
#endif /* NRF53_SERIES */

#include <zephyr/irq.h>
#include <zephyr/logging/log.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/drivers/gpio.h>

#if defined(CONFIG_MPSL_FEM)
#include <mpsl_fem_protocol_api.h>
#endif

#include "esb_peripherals.h"
#include "esb_ppi_api.h"

LOG_MODULE_REGISTER(esb, CONFIG_ESB_LOG_LEVEL);

/* Constants */

/* 2 Mb RX wait for acknowledgment time-out value.
 * ASUS P723 tuned to 150 us.
 */
#define RX_ACK_TIMEOUT_US_2MBPS 150
/* 1 Mb RX wait for acknowledgment time-out value. */
#define RX_ACK_TIMEOUT_US_1MBPS 300
/* 250 Kb RX wait for acknowledgment time-out value. */
#define RX_ACK_TIMEOUT_US_250KBPS 300
/* 1 Mb RX wait for acknowledgment time-out (combined with BLE). */
#define RX_ACK_TIMEOUT_US_1MBPS_BLE 300
/* 4 Mb RX wait for acknowledgment time-out value (ASUS SpeedNova 8K: 30 us). */
#define RX_ACK_TIMEOUT_US_4MBPS 30

/* Minimum retransmit time */
#define RETRANSMIT_DELAY_MIN 435

/* Radio Tx ramp-up time in microseconds (ASUS P723: 40 us / 20 us fast). */
#define TX_RAMP_UP_TIME_US 40

/* Radio Rx fast ramp-up time in microseconds. */
#define TX_FAST_RAMP_UP_TIME_US 20

/* Radio Rx ramp-up time in microseconds. */
#define RX_RAMP_UP_TIME_US 124

/* Interrupt flags */
/* Interrupt mask value for TX success. */
#define INT_TX_SUCCESS_MSK BIT(0)
/* Interrupt mask value for TX failure. */
#define INT_TX_FAILED_MSK BIT(1)
/* Interrupt mask value for RX_DR. */
#define INT_RX_DATA_RECEIVED_MSK BIT(2)

/* Mask value to signal updating BASE0 radio address. */
#define ADDR_UPDATE_MASK_BASE0  BIT(0)
/* Mask value to signal updating BASE1 radio address. */
#define ADDR_UPDATE_MASK_BASE1  BIT(1)
/* Mask value to signal updating radio prefixes. */
#define ADDR_UPDATE_MASK_PREFIX BIT(2)

/* Radio address event latency in microseconds. */
#define ADDR_EVENT_LATENCY_US (13)

 /* The maximum value for PID. */
#define PID_MAX 3

#define BIT_MASK_UINT_8(x) (0xFF >> (8 - (x)))

/* Radio base frequency. */
#define RADIO_BASE_FREQUENCY 2400UL

/* NRF5340 Radio high voltage gain. */
#define NRF5340_HIGH_VOLTAGE_GAIN 3

/* Fast switching is available for the nRF54H20 SoC.
 * The nRF54H20 is a non-RSSISTOP device.
 */
#if defined(RADIO_SHORTS_DISABLED_RSSISTOP_Msk)
#define RADIO_SHORTS_COMMON                                                                        \
		(NRF_RADIO_SHORT_READY_START_MASK | ESB_SHORT_DISABLE_MASK |                       \
		NRF_RADIO_SHORT_ADDRESS_RSSISTART_MASK | NRF_RADIO_SHORT_DISABLED_RSSISTOP_MASK)
#else
/* Devices without RSSISTOP task will stop RSSI measurement after specific period. */
#define RADIO_SHORTS_FAST_SWITCHING_NO_RSSISTOP                                                    \
		(NRF_RADIO_SHORT_READY_START_MASK | NRF_RADIO_SHORT_ADDRESS_RSSISTART_MASK)
#define RADIO_SHORTS_NO_FAST_SWITCHING_NO_RSSISTOP                                                 \
		(NRF_RADIO_SHORT_READY_START_MASK | ESB_SHORT_DISABLE_MASK |                       \
		NRF_RADIO_SHORT_ADDRESS_RSSISTART_MASK)

#define RADIO_SHORTS_COMMON RADIO_SHORTS_FAST_SWITCHING_NO_RSSISTOP
#endif  /* !defined(RADIO_SHORTS_DISABLED_RSSISTOP_Msk) */

/* Flag for changing radio channel. */
#define RF_CHANNEL_UPDATE_FLAG 0

/* Empty trim value */
#define TRIM_VALUE_EMPTY 0xFFFFFFFF

/* Internal Enhanced ShockBurst module state. */
enum esb_state {
	ESB_STATE_IDLE,		/* Idle. */
	ESB_STATE_PTX_TX,       /* Transmitting without acknowledgment. */
	ESB_STATE_PTX_TX_ACK,   /* Transmitting with acknowledgment. */
	ESB_STATE_PTX_RX_ACK,   /* Transmitting with acknowledgment and
				 * reception of payload with the
				 * acknowledgment response.
				 */
	ESB_STATE_PRX,		/* Receiving packets without ACK. */
	ESB_STATE_PRX_SEND_ACK, /* Transmitting ACK in RX mode. */
	ESB_STATE_PTX_TXIDLE,   /* Transmitter stage is idle but enabled */
};

/* Pipe info PID and CRC and acknowledgment payload. */
struct pipe_info {
	uint32_t crc;	  /* CRC of the last received packet (up to 24-bit).
			   * Used to detect retransmits.
			   */
	uint8_t pid;	  /* Packet ID of the last received packet
			   * Used to detect retransmits.
			   */
	bool ack_payload; /* State of the transmission of ACK payloads. */
};

/* Structure used by the PRX to organize ACK payloads for multiple pipes. */
struct payload_wrap {
	/* Pointer to the ACK payload. */
	struct esb_payload  *p_payload;
	/* Value used to determine if the current payload pointer is used. */
	bool in_use;
	/* Pointer to the next ACK payload queued on the same pipe. */
	struct payload_wrap *p_next;
};

/* First-in, first-out queue of payloads to be transmitted. */
struct payload_tx_fifo {
	 /* Payload queue */
	struct esb_payload *payload[CONFIG_ESB_TX_FIFO_SIZE];

	uint32_t back;	/* Back of the queue (last in). */
	uint32_t front;	/* Front of queue (first out). */
	uint32_t count;	/* Number of elements in the queue. */
};

/* First-in, first-out queue of received payloads. */
struct payload_rx_fifo {
	 /* Payload queue */
	struct esb_payload *payload[CONFIG_ESB_RX_FIFO_SIZE];

	uint32_t back;	/* Back of the queue (last in). */
	uint32_t front;	/* Front of queue (first out). */
	uint32_t count;	/* Number of elements in the queue. */
};

/* Fixed radio PDU header definition. */
struct esb_radio_fixed_pdu {
	/* Packet ID of the last received packet. Used to detect retransmits. */
	uint8_t pid:2;
	uint8_t rfu:6;
	uint8_t rfu1;
} __packed;

/* Dynamic length radio PDU header definition. */
struct esb_radio_dynamic_pdu {
	/* Payload length. */
#if CONFIG_ESB_MAX_PAYLOAD_LENGTH > 63
	uint8_t length;
#else
	uint8_t length:6;
	uint8_t rfu0:2;
#endif /* CONFIG_ESB_MAX_PAYLOAD_LENGTH > 63 */

	/* Disable acknowledge. */
	uint8_t no_ack:1;

	/* Packet ID of the last received packet. Used to detect retransmits. */
	uint8_t pid:2;
	uint8_t rfu1:5;
} __packed;

/* Radio PDU header definition. */
union esb_radio_pdu_type {
	/* Fixed PDU header. */
	struct esb_radio_fixed_pdu fixed_pdu;

	/* Dynamic PDU header. */
	struct esb_radio_dynamic_pdu dpl_pdu;
} __packed;

/* Radio PDU definition. */
struct esb_radio_pdu {
	/* PDU header. */
	union esb_radio_pdu_type type;

	/* PDU data. */
	uint8_t data[];
} __packed;

/* Enhanced ShockBurst address.
 *
 * Enhanced ShockBurst addresses consist of a base address and a prefix
 * that is unique for each pipe. See @ref esb_addressing in the ESB user
 * guide for more information.
 */
struct esb_address {
	uint8_t base_addr_p0[4];	/* Base address for pipe 0, in big endian. */
	uint8_t base_addr_p1[4];   /* Base address for pipe 1-7, in big endian. */
	uint8_t pipe_prefixes[8];	/* Address prefix for pipe 0 to 7. */
	uint8_t num_pipes;		/* Number of pipes available. */
	uint8_t addr_length;	/* Length of the address plus the prefix. */
	uint8_t rx_pipes_enabled;	/* Bitfield for enabled pipes. */
	uint8_t rf_channel;        /* Channel to use (between 0 and 100). */
	atomic_t rf_channel_flags;	/* Flags for setting the channel. */
};

static nrfx_timer_t esb_timer = ESB_NRFX_TIMER_INSTANCE;
const struct device *g_hfxo_clk_dev = DEVICE_DT_GET(DT_NODELABEL(hfxo)); /* 0x2300FB9C */

static bool esb_initialized;
static struct esb_config esb_cfg;
atomic_t g_low_temp_mode; /* 0x2301A444 */
static volatile enum esb_state esb_state = ESB_STATE_IDLE;

/* Default address configuration for ESB.
 * Roughly equal to the nRF24Lxx defaults, except for the number of pipes,
 * because more pipes are supported.
 */
__ALIGN(4)
static struct esb_address esb_addr = {
	.base_addr_p0 = {0xE7, 0xE7, 0xE7, 0xE7},
	.base_addr_p1 = {0xC2, 0xC2, 0xC2, 0xC2},
	.pipe_prefixes = {0xE7, 0xC2, 0xC3, 0xC4, 0xC5, 0xC6, 0xC7, 0xC8},
	.addr_length = 5,
	.num_pipes = CONFIG_ESB_PIPE_COUNT,
	.rf_channel = 2,
	.rx_pipes_enabled = 0xFF
};

static esb_event_handler event_handler;
static struct esb_payload *current_payload;

/* FIFOs and buffers */
static struct payload_tx_fifo tx_fifo;
static struct payload_rx_fifo rx_fifo;

static uint8_t tx_payload_buffer[CONFIG_ESB_MAX_PAYLOAD_LENGTH +
				 sizeof(struct esb_radio_pdu)];
static uint8_t rx_payload_buffer[CONFIG_ESB_MAX_PAYLOAD_LENGTH +
				 sizeof(struct esb_radio_pdu)];

/* Random access buffer variables for ACK payload handling */
struct payload_wrap ack_pl_wrap[CONFIG_ESB_TX_FIFO_SIZE];
struct payload_wrap *ack_pl_wrap_pipe[CONFIG_ESB_PIPE_COUNT];

/* Run time variables */
static uint8_t pids[CONFIG_ESB_PIPE_COUNT];
static struct pipe_info rx_pipe_info[CONFIG_ESB_PIPE_COUNT];
static volatile uint32_t interrupt_flags;
static volatile uint32_t retransmits_remaining;
static volatile uint32_t last_tx_attempts;
static volatile uint32_t wait_for_ack_timeout_us;

static uint32_t radio_shorts_common = RADIO_SHORTS_COMMON;
static bool fast_switching = true;
static bool g_esb_sync_mode;
static int8_t cached_tx_power_dbm;
static bool cached_tx_power_valid;

/* External application hooks in RAMFUNC (ram_07 / ram_03 / ram_09c) */
extern int esb_clock_req(void);
extern uint32_t main_sub_23003e34(void);
extern uint8_t g_esb_clk_on;
extern uint8_t g_rf_sleep_stage;
extern uint8_t g_rf_sleeping;
extern uint8_t g_rf_reinit_req;

/* Nested-safe PRIMASK critical section (< 1.5 us, masks ZLI RADIO_0_IRQn) */
static inline uint32_t esb_primask_lock(void)
{
	uint32_t primask = __get_PRIMASK();

	__disable_irq();
	__DMB();
	return primask;
}

static inline void esb_primask_unlock(uint32_t primask)
{
	__DMB();
	if (primask == 0U) {
		__enable_irq();
	}
}

/* RAM-local byte copy helper so ESB RAMFUNC paths avoid MRAM memcpy veneers
 * and never issue unaligned 32-bit LDRD/STM accesses on struct esb_payload.
 */
static inline void esb_ram_memcpy(void *dst, const void *src, size_t len)
{
	uint8_t *d = (uint8_t *)dst;
	const uint8_t *s = (const uint8_t *)src;

	while (len--) {
		*d++ = *s++;
	}
}

static void esb_irq_disable(void);

#if defined(CONFIG_MPSL_FEM)
static const mpsl_fem_event_t rx_event = {
	.type = MPSL_FEM_EVENT_TYPE_TIMER,
	.event.timer = {
		.p_timer_instance = ESB_NRF_TIMER_INSTANCE,
		.compare_channel_mask = (BIT(NRF_TIMER_CC_CHANNEL2) | BIT(NRF_TIMER_CC_CHANNEL3)),
		.counter_period = {
			.end = RX_RAMP_UP_TIME_US,
		},
	},
};

static const mpsl_fem_event_t tx_event = {
	.type = MPSL_FEM_EVENT_TYPE_TIMER,
	.event.timer = {
		.p_timer_instance = ESB_NRF_TIMER_INSTANCE,
		.compare_channel_mask = (BIT(NRF_TIMER_CC_CHANNEL2) | BIT(NRF_TIMER_CC_CHANNEL3)),
		.counter_period = {
			.end = TX_RAMP_UP_TIME_US,
		},
	},
};

static mpsl_fem_event_t tx_time_shifted = {
	.type = MPSL_FEM_EVENT_TYPE_TIMER,
	.event.timer = {
		.p_timer_instance = ESB_NRF_TIMER_INSTANCE,
		.compare_channel_mask = (BIT(NRF_TIMER_CC_CHANNEL2) | BIT(NRF_TIMER_CC_CHANNEL3)),
	},
};

static mpsl_fem_event_t disable_event = {
	.type = MPSL_FEM_EVENT_TYPE_GENERIC,
};
#endif /* defined(CONFIG_MPSL_FEM) */

/* These function pointers are changed dynamically, depending on protocol
 * configuration and state. Note that they will be 0 initialized.
 */
static void (*on_radio_disabled)(void);
static void (*on_timer_compare1)(void);
static void (*update_rf_payload_format)(uint32_t payload_length);

/*  The following functions are assigned to the function pointers above. */
static void on_radio_disabled_tx_noack(void);
static void on_radio_disabled_tx(void);
static void on_radio_disabled_tx_wait_for_ack(void);
static void on_radio_disabled_rx(void);
static void on_radio_disabled_rx_ack(void);
static void on_radio_end_tx_noack(void);

/*  Function to do bytewise bit-swap on an unsigned 32-bit value */
static uint32_t bytewise_bit_swap(const uint8_t *input)
{
#if defined(__CORTEX_M) && (__CORTEX_M >= 0x03U)
	uint32_t inp = sys_get_le32(input);

	return sys_cpu_to_be32((uint32_t)__RBIT(inp));
#else
	uint32_t inp = sys_get_le32(input);

	inp = (inp & 0xF0F0F0F0) >> 4 | (inp & 0x0F0F0F0F) << 4;
	inp = (inp & 0xCCCCCCCC) >> 2 | (inp & 0x33333333) << 2;
	inp = (inp & 0xAAAAAAAA) >> 1 | (inp & 0x55555555) << 1;
	return inp;
#endif
}

/* Convert a base address from nRF24L format to nRF5 format */
static uint32_t addr_conv(const uint8_t *addr)
{
	return __REV(bytewise_bit_swap(addr));
}

static inline void apply_errata143_workaround(void)
{
	/* Workaround for Errata 143
	 * Check if the most significant bytes of address 0 (including
	 * prefix) match those of another address. It's recommended to
	 * use a unique address 0 since this will avoid the 3dBm penalty
	 * incurred from the workaround.
	 */
	uint32_t base_address_mask =
		esb_addr.addr_length == 5 ? 0xFFFF0000 : 0xFF000000;

	/* Load the two addresses before comparing them to ensure
	 * defined ordering of volatile accesses.
	 */
	uint32_t addr0 = nrf_radio_base0_get(NRF_RADIO) & base_address_mask;
	uint32_t addr1 = nrf_radio_base1_get(NRF_RADIO) & base_address_mask;

	if (addr0 == addr1) {
		uint32_t radio_prefix0 = nrf_radio_prefix0_get(NRF_RADIO);
		uint32_t radio_prefix1 = nrf_radio_prefix1_get(NRF_RADIO);

		uint8_t prefix0 = radio_prefix0 & RADIO_PREFIX0_AP0_Msk;
		uint8_t prefix1 = (radio_prefix0 & RADIO_PREFIX0_AP1_Msk) >> RADIO_PREFIX0_AP1_Pos;
		uint8_t prefix2 = (radio_prefix0 & RADIO_PREFIX0_AP2_Msk) >> RADIO_PREFIX0_AP2_Pos;
		uint8_t prefix3 = (radio_prefix0 & RADIO_PREFIX0_AP3_Msk) >> RADIO_PREFIX0_AP3_Pos;
		uint8_t prefix4 = radio_prefix1 & RADIO_PREFIX1_AP4_Msk;
		uint8_t prefix5 = (radio_prefix1 & RADIO_PREFIX1_AP5_Msk) >> RADIO_PREFIX1_AP5_Pos;
		uint8_t prefix6 = (radio_prefix1 & RADIO_PREFIX1_AP6_Msk) >> RADIO_PREFIX1_AP6_Pos;
		uint8_t prefix7 = (radio_prefix1 & RADIO_PREFIX1_AP7_Msk) >> RADIO_PREFIX1_AP7_Pos;

		if ((prefix0 == prefix1) || (prefix0 == prefix2) ||
		    (prefix0 == prefix3) || (prefix0 == prefix4) ||
		    (prefix0 == prefix5) || (prefix0 == prefix6) ||
		    (prefix0 == prefix7)) {
			/* This will cause a 3dBm sensitivity loss,
			 * avoid using such address combinations if possible.
			 */
			*(volatile uint32_t *)0x40001774 =
				((*(volatile uint32_t *)0x40001774) & 0xfffffffe) | 0x01000000;
		}
	}
}

static void esb_fem_for_tx_set(bool ack)
{
	uint32_t timer_shorts;

	timer_shorts = NRF_TIMER_SHORT_COMPARE2_STOP_MASK;

	if (ack) {
		/* In case of expecting ACK reception, clear the timer to start counting from 0
		 * on the RADIO_DISABLED event.
		 */
		timer_shorts |= NRF_TIMER_SHORT_COMPARE2_CLEAR_MASK;
	}

#if defined(CONFIG_MPSL_FEM)
	if (mpsl_fem_pa_configuration_set(&tx_event, &disable_event) == 0) {
		esb_ppi_for_fem_set();
	} else
#endif
	{
		uint16_t ramp_up = esb_cfg.use_fast_ramp_up ? TX_FAST_RAMP_UP_TIME_US :
							      TX_RAMP_UP_TIME_US;
		nrf_timer_cc_set(esb_timer.p_reg, NRF_TIMER_CC_CHANNEL2, ramp_up);
	}

	nrf_timer_shorts_set(esb_timer.p_reg, timer_shorts);
}

static void esb_fem_for_rx_set(void)
{
#if defined(CONFIG_MPSL_FEM)
	if (mpsl_fem_lna_configuration_set(&rx_event, &disable_event) == 0) {
		esb_ppi_for_fem_set();
		nrf_timer_shorts_set(esb_timer.p_reg,
			(NRF_TIMER_SHORT_COMPARE2_CLEAR_MASK | NRF_TIMER_SHORT_COMPARE2_STOP_MASK));
	}
#endif
}

static void esb_fem_for_ack_rx(void)
{
#if defined(CONFIG_MPSL_FEM)
	/* Timer is running and timer's shorts and PPI connections have been configured. */
	mpsl_fem_pa_configuration_clear();
	mpsl_fem_lna_configuration_set(&rx_event, &disable_event);
#endif
}

static void esb_fem_for_tx_ack(void)
{
#if defined(CONFIG_MPSL_FEM)
	/* Timer is running and timer's shorts and PPI connections have been configured. */
	mpsl_fem_lna_configuration_clear();
	mpsl_fem_pa_configuration_set(&tx_event, &disable_event);
#endif
}

static void reset_esb_fem(void)
{
	nrf_timer_task_trigger(esb_timer.p_reg, NRF_TIMER_TASK_STOP);
	nrf_timer_task_trigger(esb_timer.p_reg, NRF_TIMER_TASK_CLEAR);

#if defined(CONFIG_MPSL_FEM)
	mpsl_fem_lna_configuration_clear();
	mpsl_fem_pa_configuration_clear();
#endif

	esb_ppi_for_fem_clear();

#if defined(CONFIG_MPSL_FEM)
	mpsl_fem_deactivate_now(MPSL_FEM_ALL);
	mpsl_fem_disable();
#endif

	nrf_radio_shorts_disable(NRF_RADIO, 0xFFFFFFFF);
	nrf_radio_int_disable(NRF_RADIO, 0xFFFFFFFF);

	on_radio_disabled = NULL;

	if (nrf_radio_state_get(NRF_RADIO) != NRF_RADIO_STATE_DISABLED) {
		nrf_radio_event_clear(NRF_RADIO, NRF_RADIO_EVENT_DISABLED);
		nrf_radio_task_trigger(NRF_RADIO, NRF_RADIO_TASK_DISABLE);

		while (!nrf_radio_event_check(NRF_RADIO, NRF_RADIO_EVENT_DISABLED)) {
			/* wait for radio disable */
		}
	}

	nrf_radio_event_clear(NRF_RADIO, NRF_RADIO_EVENT_DISABLED);
}

static void esb_fem_lna_reset(void)
{
	nrf_timer_task_trigger(esb_timer.p_reg, NRF_TIMER_TASK_STOP);
	nrf_timer_task_trigger(esb_timer.p_reg, NRF_TIMER_TASK_CLEAR);

	esb_ppi_for_fem_clear();

#if defined(CONFIG_MPSL_FEM)
	mpsl_fem_lna_configuration_clear();
	mpsl_fem_disable();
#endif
}

static void esb_fem_pa_reset(void)
{
#if defined(CONFIG_MPSL_FEM)
	mpsl_fem_pa_configuration_clear();
#endif

	nrf_timer_task_trigger(esb_timer.p_reg, NRF_TIMER_TASK_STOP);
	nrf_timer_task_trigger(esb_timer.p_reg, NRF_TIMER_TASK_CLEAR);

	esb_ppi_for_fem_clear();

#if defined(CONFIG_MPSL_FEM)
	mpsl_fem_disable();
#endif
}

void esb_fem_for_rx_ack(void)
{
#if defined(CONFIG_MPSL_FEM)
	mpsl_fem_pa_configuration_clear();
	mpsl_fem_lna_configuration_set(&rx_event, &disable_event);
#endif

	/* The timer is running, shorts must be reconfigured because we do not want to
	 * stop timer after front-end module was triggered. Timer needs to count ACK reception
	 * timeout and potential retransmission delay.
	 */
	nrf_timer_shorts_disable(esb_timer.p_reg,
			(NRF_TIMER_SHORT_COMPARE2_CLEAR_MASK | NRF_TIMER_SHORT_COMPARE2_STOP_MASK));
}

void esb_fem_for_tx_retry(void)
{
#if defined(CONFIG_MPSL_FEM)
	/* The radio is ramped-up with delay set in the timer compare channel 1.
	 * Calculate the ramp-up time for external front-end module.
	 */
	tx_time_shifted.event.timer.counter_period.end =
		nrf_timer_cc_get(esb_timer.p_reg, NRF_TIMER_CC_CHANNEL1) + TX_RAMP_UP_TIME_US;
#endif

	/* This starts the ESB TIMER on the radio disabled event. This connection is needed even
	 * when front-end module is not used.
	 */
	esb_ppi_for_fem_set();

#if defined(CONFIG_MPSL_FEM)
	if (mpsl_fem_pa_configuration_set(&tx_time_shifted, &disable_event) == 0) {
		nrf_timer_shorts_set(esb_timer.p_reg,
			(NRF_TIMER_SHORT_COMPARE2_CLEAR_MASK | NRF_TIMER_SHORT_COMPARE2_STOP_MASK));
	}
#endif
}

void esb_fem_for_tx_retry_clear(void)
{
	esb_ppi_for_fem_clear();

#if defined(CONFIG_MPSL_FEM)
	mpsl_fem_pa_configuration_clear();
	mpsl_fem_deactivate_now(MPSL_FEM_ALL);
#endif

	nrf_timer_shorts_disable(esb_timer.p_reg,
			(NRF_TIMER_SHORT_COMPARE2_CLEAR_MASK | NRF_TIMER_SHORT_COMPARE2_STOP_MASK));
}

static void radio_start(void)
{
	/* Event generator unit is used to start radio and protocol timer if needed. */
	nrf_egu_task_trigger(ESB_EGU, ESB_EGU_TASK);
}

static void update_rf_payload_format_esb_dpl(uint32_t payload_length)
{
	nrf_radio_packet_conf_t packet_config = { 0 };

	packet_config.s0len = 0;
	packet_config.s1len = 3;

	/* Using 6 bits or 8 bits for length */
	packet_config.lflen = (CONFIG_ESB_MAX_PAYLOAD_LENGTH <= 32) ? 6 : 8;
	packet_config.whiteen = false;
	packet_config.big_endian = true;
	packet_config.balen = (esb_addr.addr_length - 1);
	packet_config.statlen = 0;
	packet_config.maxlen = CONFIG_ESB_MAX_PAYLOAD_LENGTH;
#if defined(RADIO_PCNF0_PLEN_Msk)
	if (esb_cfg.bitrate == ESB_BITRATE_2MBPS) {
		packet_config.plen = NRF_RADIO_PREAMBLE_LENGTH_16BIT;
	}

#if defined(RADIO_MODE_MODE_Ble_2Mbit)
	if (esb_cfg.bitrate == ESB_BITRATE_2MBPS_BLE) {
		packet_config.plen = NRF_RADIO_PREAMBLE_LENGTH_16BIT;
	}
#endif /* defined(RADIO_MODE_MODE_Ble_2Mbit) */

#if defined(RADIO_MODE_MODE_Nrf_4Mbit0_5) || defined(RADIO_MODE_MODE_Nrf_4Mbit_0BT6)
	if (esb_cfg.bitrate == ESB_BITRATE_4MBPS) {
		packet_config.plen = NRF_RADIO_PREAMBLE_LENGTH_16BIT;
	}
#endif /* defined(RADIO_MODE_MODE_Nrf_4Mbit0_5) || defined(RADIO_MODE_MODE_Nrf_4Mbit_0BT6) */

#endif /* defined(RADIO_PCNF0_PLEN_Msk) */

	nrf_radio_packet_configure(NRF_RADIO, &packet_config);
}

static void update_rf_payload_format_esb(uint32_t payload_length)
{
	const nrf_radio_packet_conf_t packet_config = {
		.s0len = 1,
		.lflen = 0,
		.s1len = 1,
		.whiteen = false,
		.big_endian = true,
		.balen = (esb_addr.addr_length - 1),
		.statlen = payload_length,
		.maxlen = payload_length
	};

	nrf_radio_packet_configure(NRF_RADIO, &packet_config);
}

static void update_radio_addresses(uint8_t update_mask)
{
	if ((update_mask & ADDR_UPDATE_MASK_BASE0) != 0) {
		nrf_radio_base0_set(NRF_RADIO, addr_conv(esb_addr.base_addr_p0));
	}

	if ((update_mask & ADDR_UPDATE_MASK_BASE1) != 0) {
		nrf_radio_base1_set(NRF_RADIO, addr_conv(esb_addr.base_addr_p1));
	}

	if ((update_mask & ADDR_UPDATE_MASK_PREFIX) != 0) {
		nrf_radio_prefix0_set(NRF_RADIO, bytewise_bit_swap(&esb_addr.pipe_prefixes[0]));
		nrf_radio_prefix1_set(NRF_RADIO, bytewise_bit_swap(&esb_addr.pipe_prefixes[4]));
	}

	/* Workaround for Errata 143 */
#if NRF52_ERRATA_143_ENABLE_WORKAROUND
	if (nrf52_errata_143()) {
		apply_errata143_workaround();
	}
#endif
}

#if defined(CONFIG_SOC_SERIES_NRF54HX) || defined(CONFIG_SOC_SERIES_NRF54LX)
static nrf_radio_txpower_t dbm_to_nrf_radio_txpower(int8_t tx_power)
{
	switch (tx_power) {
#if defined(RADIO_TXPOWER_TXPOWER_Neg100dBm)
	case -100:
		return RADIO_TXPOWER_TXPOWER_Neg100dBm;
#endif /* defined(RADIO_TXPOWER_TXPOWER_Neg100dBm) */

#if defined(RADIO_TXPOWER_TXPOWER_Neg70dBm)
	case -70:
		return RADIO_TXPOWER_TXPOWER_Neg70dBm;
#endif /* defined(RADIO_TXPOWER_TXPOWER_Neg70dBm) */

#if defined(RADIO_TXPOWER_TXPOWER_Neg46dBm)
	case -46:
		return RADIO_TXPOWER_TXPOWER_Neg46dBm;
#endif /* defined(RADIO_TXPOWER_TXPOWER_Neg46dBm) */

	case -40:
		return RADIO_TXPOWER_TXPOWER_Neg40dBm;

#if defined(RADIO_TXPOWER_TXPOWER_Neg30dBm)
	case -30:
		return RADIO_TXPOWER_TXPOWER_Neg30dBm;
#endif /* defined(RADIO_TXPOWER_TXPOWER_Neg30dBm) */

#if defined(RADIO_TXPOWER_TXPOWER_Neg28dBm)
	case -28:
		return RADIO_TXPOWER_TXPOWER_Neg28dBm;
#endif /* defined(RADIO_TXPOWER_TXPOWER_Neg28dBm) */

#if defined(RADIO_TXPOWER_TXPOWER_Neg22dBm)
	case -22:
		return RADIO_TXPOWER_TXPOWER_Neg22dBm;
#endif /* defined(RADIO_TXPOWER_TXPOWER_Neg22dBm) */

	case -20:
		return RADIO_TXPOWER_TXPOWER_Neg20dBm;

#if defined(RADIO_TXPOWER_TXPOWER_Neg18dBm)
	case -18:
		return RADIO_TXPOWER_TXPOWER_Neg18dBm;
#endif /* defined(RADIO_TXPOWER_TXPOWER_Neg18dBm) */

	case -16:
		return RADIO_TXPOWER_TXPOWER_Neg16dBm;

#if defined(RADIO_TXPOWER_TXPOWER_Neg14dBm)
	case -14:
		return RADIO_TXPOWER_TXPOWER_Neg14dBm;
#endif /* defined(RADIO_TXPOWER_TXPOWER_Neg14dBm) */

	case -12:
		return RADIO_TXPOWER_TXPOWER_Neg12dBm;

#if defined(RADIO_TXPOWER_TXPOWER_Neg10dBm)
	case -10:
		return RADIO_TXPOWER_TXPOWER_Neg10dBm;
#endif /* defined(RADIO_TXPOWER_TXPOWER_Neg10dBm) */

#if defined(RADIO_TXPOWER_TXPOWER_Neg9dBm)
	case -9:
		return RADIO_TXPOWER_TXPOWER_Neg9dBm;
#endif /* defined(RADIO_TXPOWER_TXPOWER_Neg9dBm) */

	case -8:
		return RADIO_TXPOWER_TXPOWER_Neg8dBm;

#if defined(RADIO_TXPOWER_TXPOWER_Neg7dBm)
	case -7:
		return RADIO_TXPOWER_TXPOWER_Neg7dBm;
#endif /* defined(RADIO_TXPOWER_TXPOWER_Neg7dBm) */

#if defined(RADIO_TXPOWER_TXPOWER_Neg6dBm)
	case -6:
		return RADIO_TXPOWER_TXPOWER_Neg6dBm;
#endif /* defined(RADIO_TXPOWER_TXPOWER_Neg6dBm) */

#if defined(RADIO_TXPOWER_TXPOWER_Neg5dBm)
	case -5:
		return RADIO_TXPOWER_TXPOWER_Neg5dBm;
#endif /* defined(RADIO_TXPOWER_TXPOWER_Neg5dBm) */

	case -4:
		return RADIO_TXPOWER_TXPOWER_Neg4dBm;

#if defined(RADIO_TXPOWER_TXPOWER_Neg3dBm)
	case -3:
		return RADIO_TXPOWER_TXPOWER_Neg3dBm;
#endif /* defined (RADIO_TXPOWER_TXPOWER_Neg3dBm) */

#if defined(RADIO_TXPOWER_TXPOWER_Neg2dBm)
	case -2:
		return RADIO_TXPOWER_TXPOWER_Neg2dBm;
#endif /* defined (RADIO_TXPOWER_TXPOWER_Neg2dBm) */

#if defined(RADIO_TXPOWER_TXPOWER_Neg1dBm)
	case -1:
		return RADIO_TXPOWER_TXPOWER_Neg1dBm;
#endif /* defined (RADIO_TXPOWER_TXPOWER_Neg1dBm) */

	case 0:
		return RADIO_TXPOWER_TXPOWER_0dBm;

#if defined(RADIO_TXPOWER_TXPOWER_Pos1dBm)
	case 1:
		return RADIO_TXPOWER_TXPOWER_Pos1dBm;
#endif /* defined(RADIO_TXPOWER_TXPOWER_Pos1dBm) */

#if defined(RADIO_TXPOWER_TXPOWER_Pos2dBm)
	case 2:
		return RADIO_TXPOWER_TXPOWER_Pos2dBm;
#endif /* defined(RADIO_TXPOWER_TXPOWER_Pos2dBm) */

#if defined(RADIO_TXPOWER_TXPOWER_Pos3dBm)
	case 3:
		return RADIO_TXPOWER_TXPOWER_Pos3dBm;
#endif /* defined(RADIO_TXPOWER_TXPOWER_Pos3dBm) */

#if defined(RADIO_TXPOWER_TXPOWER_Pos4dBm)
	case 4:
		return RADIO_TXPOWER_TXPOWER_Pos4dBm;
#endif /* defined(RADIO_TXPOWER_TXPOWER_Pos4dBm) */

#if defined(RADIO_TXPOWER_TXPOWER_Pos5dBm)
	case 5:
		return RADIO_TXPOWER_TXPOWER_Pos5dBm;
#endif /* defined(RADIO_TXPOWER_TXPOWER_Pos5dBm) */

#if defined(RADIO_TXPOWER_TXPOWER_Pos6dBm)
	case 6:
		return RADIO_TXPOWER_TXPOWER_Pos6dBm;
#endif /* defined(RADIO_TXPOWER_TXPOWER_Pos6dBm) */

#if defined(RADIO_TXPOWER_TXPOWER_Pos7dBm)
	case 7:
		return RADIO_TXPOWER_TXPOWER_Pos7dBm;
#endif /* defined(RADIO_TXPOWER_TXPOWER_Pos7dBm) */

#if defined(RADIO_TXPOWER_TXPOWER_Pos8dBm)
	case 8:
		return RADIO_TXPOWER_TXPOWER_Pos8dBm;
#endif /* defined(RADIO_TXPOWER_TXPOWER_Pos8dBm) */

#if defined(RADIO_TXPOWER_TXPOWER_Pos9dBm)
	case 9:
		return RADIO_TXPOWER_TXPOWER_Pos9dBm;
#endif /* defined(RADIO_TXPOWER_TXPOWER_Pos9dBm) */

#if defined(RADIO_TXPOWER_TXPOWER_Pos10dBm)
	case 10:
		return RADIO_TXPOWER_TXPOWER_Pos10dBm;
#endif /* defined(RADIO_TXPOWER_TXPOWER_Pos10dBm) */

	default:
		printk("TX power to enumerator conversion failed, defaulting to 0 dBm\n");
		return RADIO_TXPOWER_TXPOWER_0dBm;
	}
}
#endif /* defined(CONFIG_SOC_SERIES_NRF54HX) || defined(CONFIG_SOC_SERIES_NRF54LX) */

static void update_radio_tx_power(void)
{
#if !(defined(CONFIG_SOC_SERIES_NRF54HX) || defined(CONFIG_SOC_SERIES_NRF54LX))
	int32_t err;
	mpsl_tx_power_split_t tx_power;

	(void)mpsl_fem_tx_power_split(esb_cfg.tx_output_power, &tx_power,
				      (RADIO_BASE_FREQUENCY + esb_addr.rf_channel), false);

	err = mpsl_fem_pa_power_control_set(tx_power.fem_pa_power_control);
	if (err) {
		/* Should not happen. */
		__ASSERT_NO_MSG(false);
	}

#ifdef NRF53_SERIES
	bool high_voltage = false;

	if (tx_power.radio_tx_power > 0) {
		high_voltage = true;
		tx_power.radio_tx_power -= NRF5340_HIGH_VOLTAGE_GAIN;
	}

	nrf_vreqctrl_radio_high_voltage_set(NRF_VREQCTRL_NS, high_voltage);
#endif /* NRF53_SERIES */

	nrf_radio_txpower_set(NRF_RADIO, tx_power.radio_tx_power);
#else
	if (cached_tx_power_valid && (cached_tx_power_dbm == esb_cfg.tx_output_power)) {
		return;
	}
	nrf_radio_txpower_set(NRF_RADIO, dbm_to_nrf_radio_txpower(esb_cfg.tx_output_power));
	cached_tx_power_dbm = esb_cfg.tx_output_power;
	cached_tx_power_valid = true;
#endif /* !(defined(CONFIG_SOC_SERIES_NRF54HX) || defined(CONFIG_SOC_SERIES_NRF54LX)) */
}

static bool update_radio_bitrate(void)
{
	nrf_radio_mode_set(NRF_RADIO, esb_cfg.bitrate);

	switch (esb_cfg.bitrate) {

#if defined(RADIO_MODE_MODE_Nrf_4Mbit0_5) || defined(RADIO_MODE_MODE_Nrf_4Mbit_0BT6)
	case ESB_BITRATE_4MBPS:
		wait_for_ack_timeout_us = RX_ACK_TIMEOUT_US_4MBPS;
		break;
#endif /* defined(RADIO_MODE_MODE_Nrf_4Mbit0_5) || define(RADIO_MODE_MODE_Nrf_4Mbit_0BT6) */

	case ESB_BITRATE_2MBPS:

#if defined(RADIO_MODE_MODE_Ble_2Mbit)
	case ESB_BITRATE_2MBPS_BLE:
#endif /* defined(RADIO_MODE_MODE_Ble_2Mbit) */

		wait_for_ack_timeout_us = RX_ACK_TIMEOUT_US_2MBPS;
		break;

	case ESB_BITRATE_1MBPS:
		wait_for_ack_timeout_us = RX_ACK_TIMEOUT_US_1MBPS;
		break;

#if defined(RADIO_MODE_MODE_Nrf_250Kbit)
	case ESB_BITRATE_250KBPS:
		wait_for_ack_timeout_us = RX_ACK_TIMEOUT_US_250KBPS;
		break;
#endif /* defined(RADIO_MODE_MODE_Nrf_250Kbit) */

	case ESB_BITRATE_1MBPS_BLE:
		wait_for_ack_timeout_us = RX_ACK_TIMEOUT_US_1MBPS_BLE;
		break;

	default:
		/* Should not be reached */
		return false;
	}

	if (esb_cfg.retransmit_delay < (wait_for_ack_timeout_us + 62U)) {
		esb_cfg.retransmit_delay = wait_for_ack_timeout_us + 62U;
	}

	return true;
}

static bool update_radio_protocol(void)
{
	switch (esb_cfg.protocol) {
	case ESB_PROTOCOL_ESB_DPL:
		update_rf_payload_format = update_rf_payload_format_esb_dpl;
		break;

	case ESB_PROTOCOL_ESB:
		update_rf_payload_format = update_rf_payload_format_esb;
		break;

	default:
		/* Should not be reached */
		return false;
	}
	return true;
}

static bool update_radio_crc(void)
{
	switch (esb_cfg.crc) {
	case ESB_CRC_24BIT:
		nrf_radio_crcinit_set(NRF_RADIO, 0xFFFFFFUL); /* Initial value */
		nrf_radio_crc_configure(NRF_RADIO, ESB_CRC_24BIT, NRF_RADIO_CRC_ADDR_INCLUDE,
					0x10065BUL); /* 24-bit BLE/SpeedNova CRC poly */
		break;

	case ESB_CRC_16BIT:
		nrf_radio_crcinit_set(NRF_RADIO, 0xFFFFUL); /* Initial value */
		nrf_radio_crc_configure(NRF_RADIO, ESB_CRC_16BIT, NRF_RADIO_CRC_ADDR_INCLUDE,
					0x11021UL); /* CRC poly: x^16+x^12^x^5+1 */
		break;

	case ESB_CRC_8BIT:
		nrf_radio_crcinit_set(NRF_RADIO, 0xFFUL); /* Initial value */
		nrf_radio_crc_configure(NRF_RADIO, ESB_CRC_8BIT, NRF_RADIO_CRC_ADDR_INCLUDE,
					0x107UL); /* CRC poly: x^8+x^2^x^1+1 */
		break;

	case ESB_CRC_OFF:
		nrf_radio_crcinit_set(NRF_RADIO, 0x00UL);
		nrf_radio_crc_configure(NRF_RADIO, ESB_CRC_OFF, NRF_RADIO_CRC_ADDR_INCLUDE, 0x00UL);

		break;

	default:
		return false;
	}

	return true;
}

static bool update_radio_parameters(void)
{
	bool params_valid = true;

	params_valid &= update_radio_bitrate();
	params_valid &= update_radio_protocol();
	params_valid &= update_radio_crc();
	update_rf_payload_format(esb_cfg.payload_length);

	return params_valid;
}

static void reset_fifos(void)
{
	tx_fifo.back = 0;
	tx_fifo.front = 0;
	tx_fifo.count = 0;

	rx_fifo.back = 0;
	rx_fifo.front = 0;
	rx_fifo.count = 0;
}

static void initialize_fifos(void)
{
	static struct esb_payload rx_payload[CONFIG_ESB_RX_FIFO_SIZE];
	static struct esb_payload tx_payload[CONFIG_ESB_TX_FIFO_SIZE];

	reset_fifos();

	for (size_t i = 0; i < CONFIG_ESB_TX_FIFO_SIZE; i++) {
		tx_fifo.payload[i] = &tx_payload[i];
	}

	struct esb_payload *p = rx_payload;

	for (size_t i = 0; p < &rx_payload[CONFIG_ESB_RX_FIFO_SIZE]; i++, p++) {
		rx_fifo.payload[i] = p;
	}

	for (size_t i = 0; i < CONFIG_ESB_TX_FIFO_SIZE; i++) {
		ack_pl_wrap[i].p_payload = &tx_payload[i];
		ack_pl_wrap[i].in_use = false;
		ack_pl_wrap[i].p_next = NULL;
	}

	memset(ack_pl_wrap_pipe, 0, sizeof(ack_pl_wrap_pipe));
}

static void tx_fifo_remove_last(void)
{
	uint32_t pm = esb_primask_lock();

	if (tx_fifo.count == 0U) {
		esb_primask_unlock(pm);
		return;
	}

	tx_fifo.count--;
	if (++tx_fifo.front >= CONFIG_ESB_TX_FIFO_SIZE) {
		tx_fifo.front = 0U;
	}

	esb_primask_unlock(pm);
}

/*  Function to push the content of the rx_buffer to the RX FIFO.
 *
 *  The module will point the register NRF_RADIO->PACKETPTR to a buffer for
 *  receiving packets. After receiving a packet the module will call this
 *  function to copy the received data to the RX FIFO.
 *
 *  @param  pipe Pipe number to set for the packet.
 *  @param  pid  Packet ID.
 *
 *  @retval true   Operation successful.
 *  @retval false  Operation failed.
 */
static bool rx_fifo_push_rfbuf(uint8_t pipe, uint8_t pid)
{
	if (rx_fifo.count >= CONFIG_ESB_RX_FIFO_SIZE) {
		return false;
	}

	if (esb_cfg.protocol == ESB_PROTOCOL_ESB_DPL) {
		if (rx_payload_buffer[0] > CONFIG_ESB_MAX_PAYLOAD_LENGTH) {
			return false;
		}

		rx_fifo.payload[rx_fifo.back]->length = rx_payload_buffer[0];
	} else if (esb_cfg.mode == ESB_MODE_PTX) {
		/* Received packet is an acknowledgment */
		rx_fifo.payload[rx_fifo.back]->length = 0;
	} else {
		rx_fifo.payload[rx_fifo.back]->length = esb_cfg.payload_length;
	}

	esb_ram_memcpy(rx_fifo.payload[rx_fifo.back]->data, &rx_payload_buffer[2],
		       rx_fifo.payload[rx_fifo.back]->length);

	rx_fifo.payload[rx_fifo.back]->pipe = pipe;
	rx_fifo.payload[rx_fifo.back]->rssi = nrf_radio_rssi_sample_get(NRF_RADIO);
	rx_fifo.payload[rx_fifo.back]->pid = pid;
	rx_fifo.payload[rx_fifo.back]->noack = !(rx_payload_buffer[1] & 0x01);

	if (++rx_fifo.back >= CONFIG_ESB_RX_FIFO_SIZE) {
		rx_fifo.back = 0;
	}
	rx_fifo.count++;

	return true;
}

static void esb_timer_handler(nrf_timer_event_t event_type, void *context)
{
	if (nrf_timer_int_enable_check(esb_timer.p_reg, NRF_TIMER_INT_COMPARE1_MASK)) {
		nrf_timer_event_clear(esb_timer.p_reg, NRF_TIMER_EVENT_COMPARE1);
		if (on_timer_compare1 != NULL) {
			on_timer_compare1();
		}
	}
}

static int sys_timer_init(void)
{
	nrfx_err_t nrfx_err;
	const nrfx_timer_config_t config = {
		.frequency = NRFX_MHZ_TO_HZ(1),
		.mode = NRF_TIMER_MODE_TIMER,
		.bit_width = NRF_TIMER_BIT_WIDTH_16,
	};

	nrfx_err = nrfx_timer_init(&esb_timer, &config, esb_timer_handler);
	if (nrfx_err != NRFX_SUCCESS) {
		LOG_ERR("Failed to initialize nrfx timer (err %d)", nrfx_err);
		return -EFAULT;
	}

	/* Explicitly keep COMPARE0/1/2 timer interrupts disabled (eliminates spurious COMPARE2 IRQs) */
	nrf_timer_int_disable(esb_timer.p_reg,
			      NRF_TIMER_INT_COMPARE0_MASK |
			      NRF_TIMER_INT_COMPARE1_MASK |
			      NRF_TIMER_INT_COMPARE2_MASK);

	return 0;
}

static void sys_timer_deinit(void)
{
	nrfx_timer_uninit(&esb_timer);
}

static void start_tx_transaction(void)
{
	bool ack = true;
	bool is_tx_idle = false;
	last_tx_attempts = 1;
	/* Prepare the payload */
	current_payload = tx_fifo.payload[tx_fifo.front];

	switch (esb_cfg.protocol) {
	case ESB_PROTOCOL_ESB:
		update_rf_payload_format(current_payload->length);

		tx_payload_buffer[0] = current_payload->pid;
		tx_payload_buffer[1] = 0;

		esb_ram_memcpy(&tx_payload_buffer[2], current_payload->data, current_payload->length);

		if (fast_switching) {
			nrf_radio_shorts_set(NRF_RADIO, radio_shorts_common);
			nrf_radio_int_enable(NRF_RADIO, ESB_RADIO_INT_END_MASK);
		} else {
			nrf_radio_shorts_set(NRF_RADIO,
					(radio_shorts_common | NRF_RADIO_SHORT_DISABLED_RXEN_MASK));
		}
		nrf_radio_int_enable(NRF_RADIO, NRF_RADIO_INT_DISABLED_MASK);

		/* Configure the retransmit counter */
		retransmits_remaining = esb_cfg.retransmit_count;
		on_radio_disabled = on_radio_disabled_tx;
		esb_state = ESB_STATE_PTX_TX_ACK;
		break;

	case ESB_PROTOCOL_ESB_DPL:
		ack = !current_payload->noack || !esb_cfg.selective_auto_ack;

		tx_payload_buffer[0] = current_payload->length;
		tx_payload_buffer[1] = (current_payload->pid << 1) |
				       (current_payload->noack ? 0x00 : 0x01);

		esb_ram_memcpy(&tx_payload_buffer[2], current_payload->data, current_payload->length);

		/* Handling ack if noack is set to false or if
		 * selective auto ack is turned off
		 */
		if (ack) {
			if (fast_switching) {
				nrf_radio_shorts_set(NRF_RADIO, radio_shorts_common);
				nrf_radio_int_enable(NRF_RADIO, ESB_RADIO_INT_END_MASK);
			} else {
				nrf_radio_shorts_set(NRF_RADIO,
					(radio_shorts_common | NRF_RADIO_SHORT_DISABLED_RXEN_MASK));
			}

			/* Configure the retransmit counter */
			retransmits_remaining = esb_cfg.retransmit_count;
			on_radio_disabled = on_radio_disabled_tx;
			esb_state = ESB_STATE_PTX_TX_ACK;
			nrf_radio_int_enable(NRF_RADIO, NRF_RADIO_INT_DISABLED_MASK);
		} else if (IS_ENABLED(CONFIG_ESB_NEVER_DISABLE_TX)) {
			nrf_radio_shorts_set(NRF_RADIO, radio_shorts_common &
					~ESB_SHORT_DISABLE_MASK);
			nrf_timer_shorts_set(esb_timer.p_reg,
					(NRF_TIMER_SHORT_COMPARE1_STOP_MASK |
					NRF_TIMER_SHORT_COMPARE1_CLEAR_MASK));

			/* Configure timer to produce an ISR after retransmit_delay */
			nrfx_timer_clear(&esb_timer);
			nrfx_timer_compare(&esb_timer, NRF_TIMER_CC_CHANNEL1,
				esb_cfg.retransmit_delay, true);

			/* Configure PPI to start the timer when transmission ends */
			esb_ppi_for_wait_for_rx_set();

			on_timer_compare1 = on_radio_end_tx_noack;
			on_radio_disabled = NULL;
			is_tx_idle = ((esb_state == ESB_STATE_PTX_TXIDLE) ||
						(esb_state == ESB_STATE_PTX_TX));
			esb_state = ESB_STATE_PTX_TX;
		} else {
			nrf_radio_shorts_set(NRF_RADIO, radio_shorts_common |
					     ESB_SHORT_DISABLE_MASK);

			on_radio_disabled = on_radio_disabled_tx_noack;
			esb_state = ESB_STATE_PTX_TX;
			nrf_radio_int_enable(NRF_RADIO, NRF_RADIO_INT_DISABLED_MASK);
		}

		break;

	default:
		/* Should not be reached */
		break;
	}

	nrf_radio_txaddress_set(NRF_RADIO, current_payload->pipe);
	nrf_radio_rxaddresses_set(NRF_RADIO, BIT(current_payload->pipe));
	{
		uint8_t ch = esb_addr.rf_channel;

		if (esb_cfg.bitrate == ESB_BITRATE_4MBPS) {
			if (ch > 77U) {
				ch = 77U;
			}
		} else if (ch > 78U) {
			ch = 79U;
		} else if (ch == 3U) {
			ch = 2U;
		}
		nrf_radio_frequency_set(NRF_RADIO, (RADIO_BASE_FREQUENCY + ch));
	}
	atomic_clear_bit(&esb_addr.rf_channel_flags, RF_CHANNEL_UPDATE_FLAG);

	update_radio_tx_power();

	nrf_radio_packetptr_set(NRF_RADIO, tx_payload_buffer);

	NVIC_ClearPendingIRQ(ESB_RADIO_IRQ_NUMBER);
	irq_enable(ESB_RADIO_IRQ_NUMBER);

	nrf_radio_event_clear(NRF_RADIO, NRF_RADIO_EVENT_ADDRESS);
	nrf_radio_event_clear(NRF_RADIO, NRF_RADIO_EVENT_PAYLOAD);
	nrf_radio_event_clear(NRF_RADIO, NRF_RADIO_EVENT_DISABLED);
	nrf_radio_event_clear(NRF_RADIO, ESB_RADIO_EVENT_END);

	/* Trigger different radio event if radio is disabled or idle */
	if (is_tx_idle) {
		nrf_radio_task_trigger(NRF_RADIO, NRF_RADIO_TASK_START);
	} else {
		esb_ppi_for_txrx_set(false, ack);
		esb_fem_for_tx_set(ack);

		radio_start();
	}
}

static void set_evt_interrupt(void)
{
	if (IS_ENABLED(ESB_EVT_USING_EGU)) {
		nrf_egu_task_trigger(ESB_EGU, ESB_EGU_EVT_TASK);
	} else {
		NVIC_SetPendingIRQ(ESB_EVT_IRQ_NUMBER);
	}
}

static void on_radio_end_tx_noack(void)
{
	/* Timer compare is cleared by PPI - we still need to disable Interrupt flag */
	nrf_timer_int_disable(esb_timer.p_reg,  nrf_timer_compare_int_get(NRF_TIMER_CC_CHANNEL1));
	esb_ppi_for_wait_for_rx_clear();

	uint32_t pm = esb_primask_lock();

	interrupt_flags |= INT_TX_SUCCESS_MSK;
	tx_fifo_remove_last();

	if (tx_fifo.count == 0U) {
		esb_state = ESB_STATE_PTX_TXIDLE;
		esb_primask_unlock(pm);
		set_evt_interrupt();
	} else {
		start_tx_transaction();
		esb_primask_unlock(pm);
		set_evt_interrupt();
	}
}

static void on_radio_disabled_tx_noack(void)
{
	esb_fem_pa_reset();
	esb_ppi_for_txrx_clear(false, false);

	uint32_t pm = esb_primask_lock();

	interrupt_flags |= INT_TX_SUCCESS_MSK;
	tx_fifo_remove_last();

	if (tx_fifo.count == 0U) {
		esb_state = ESB_STATE_IDLE;
		esb_primask_unlock(pm);
		set_evt_interrupt();
	} else {
		start_tx_transaction();
		esb_primask_unlock(pm);
		set_evt_interrupt();
	}
}

static void on_radio_disabled_tx(void)
{
	esb_ppi_for_txrx_clear(false, true);
	/* The timer was triggered on radio disabled event so we can clear PPI connections here. */
	esb_ppi_for_fem_clear();
	esb_fem_for_rx_ack();
	esb_ppi_for_retransmission_clear();

	/* Stop and clear timer, then configure ACK timeout (CC0) and retransmit (CC1).
	 * COMPARE2 interrupt is intentionally NOT enabled (killed 8,000 spurious Prio-0
	 * TIMER021 IRQs/sec from leftover ASUS debug code).
	 */
	nrf_timer_task_trigger(esb_timer.p_reg, NRF_TIMER_TASK_STOP);
	nrf_timer_task_trigger(esb_timer.p_reg, NRF_TIMER_TASK_CLEAR);
	nrf_timer_cc_set(esb_timer.p_reg, NRF_TIMER_CC_CHANNEL0,
			 (wait_for_ack_timeout_us + ADDR_EVENT_LATENCY_US));

	uint16_t ramp_up = esb_cfg.use_fast_ramp_up ? TX_FAST_RAMP_UP_TIME_US : TX_RAMP_UP_TIME_US;
	nrf_timer_cc_set(esb_timer.p_reg, NRF_TIMER_CC_CHANNEL1,
			 (esb_cfg.retransmit_delay - ramp_up));

	nrf_timer_shorts_set(esb_timer.p_reg,
		(NRF_TIMER_SHORT_COMPARE1_STOP_MASK | NRF_TIMER_SHORT_COMPARE1_CLEAR_MASK));

	nrf_timer_event_clear(esb_timer.p_reg, NRF_TIMER_EVENT_COMPARE0);
	nrf_timer_event_clear(esb_timer.p_reg, NRF_TIMER_EVENT_COMPARE1);
	nrf_timer_event_clear(esb_timer.p_reg, NRF_TIMER_EVENT_COMPARE2);

	/* Arm ACK-wait DPPI BEFORE starting RXEN and ACK timeout timer (zero race window) */
	esb_ppi_for_wait_for_ack_set();

	/* Remove the DISABLED -> RXEN shortcut, to make sure the radio stays
	 * disabled after the RX window
	 */
	nrf_radio_shorts_set(NRF_RADIO, radio_shorts_common);
	nrf_radio_packetptr_set(NRF_RADIO, rx_payload_buffer);
	nrf_radio_event_clear(NRF_RADIO, ESB_RADIO_EVENT_END);
	nrf_radio_event_clear(NRF_RADIO, NRF_RADIO_EVENT_ADDRESS);

	if (esb_cfg.protocol == ESB_PROTOCOL_ESB) {
		update_rf_payload_format(0);
	}

	on_radio_disabled = on_radio_disabled_tx_wait_for_ack;
	esb_state = ESB_STATE_PTX_RX_ACK;

	if (fast_switching) {
		nrf_radio_task_trigger(NRF_RADIO, NRF_RADIO_TASK_RXEN);
	}
	nrf_timer_task_trigger(esb_timer.p_reg, NRF_TIMER_TASK_START);
}

static void on_radio_disabled_tx_wait_for_ack(void)
{
	/* This marks the completion of a TX_RX sequence (TX with ACK) */

	/* Make sure the timer will not deactivate the radio if a packet is
	 * received.
	 */
	esb_ppi_for_wait_for_ack_clear();

#if defined(CONFIG_MPSL_FEM)
	/* Just clear LNA configuration and disable front-end module. */
	mpsl_fem_lna_configuration_clear();
	mpsl_fem_disable();
#endif

	/* If the radio has received a packet and the CRC status is OK */
	if (nrf_radio_event_check(NRF_RADIO, ESB_RADIO_EVENT_END) &&
	    nrf_radio_crc_status_check(NRF_RADIO)) {
		uint32_t pm = esb_primask_lock();

		interrupt_flags |= INT_TX_SUCCESS_MSK;
		last_tx_attempts = esb_cfg.retransmit_count - retransmits_remaining + 1;

		tx_fifo_remove_last();

		if ((esb_cfg.protocol != ESB_PROTOCOL_ESB) && (rx_payload_buffer[0] > 0)) {
			if (rx_fifo_push_rfbuf(
				nrf_radio_txaddress_get(NRF_RADIO), rx_payload_buffer[1] >> 1)) {
				interrupt_flags |= INT_RX_DATA_RECEIVED_MSK;
			}
		}

		if ((tx_fifo.count == 0U) || (esb_cfg.tx_mode == ESB_TXMODE_MANUAL)) {
			/* Keep radio warm in RXIDLE only during active 8 kHz motion/button traffic.
			 * Disable cleanly during idle keepalive tiers, Zone Mode idle, <= 4 kHz, and sleep.
			 */
			if (!(main_sub_23003e34() && (g_rf_sleep_stage == 0U) && !g_rf_sleeping)) {
				esb_ppi_for_txrx_clear(true, false);
				reset_esb_fem();
			}
			esb_state = ESB_STATE_IDLE;
			esb_primask_unlock(pm);
			set_evt_interrupt();
		} else {
			start_tx_transaction();
			esb_primask_unlock(pm);
			set_evt_interrupt();
		}
	} else {
		if (retransmits_remaining-- == 0) {
			uint32_t pm = esb_primask_lock();

			/* Disable radio cleanly on TX failure (prevents RXIDLE leak on
			 * bad-CRC ACK, sleep keepalive failure, or idle keepalive timeout).
			 */
			esb_ppi_for_txrx_clear(true, false);
			esb_ppi_for_retransmission_clear();
			reset_esb_fem();

			/* All retransmits are expended, and the TX operation is
			 * suspended
			 */
			last_tx_attempts = esb_cfg.retransmit_count + 1;
			interrupt_flags |= INT_TX_FAILED_MSK;

			esb_state = ESB_STATE_IDLE;
			esb_primask_unlock(pm);
			set_evt_interrupt();
		} else {
			bool radio_started = true;

			nrf_radio_event_clear(NRF_RADIO, NRF_RADIO_EVENT_READY);

			/* There are still more retransmits left, TX mode should
			 * be entered again as soon as the system timer reaches
			 * CC[1].
			 */
			if (fast_switching) {
				nrf_radio_shorts_set(NRF_RADIO, radio_shorts_common);
			} else {
				nrf_radio_shorts_set(NRF_RADIO,
					(radio_shorts_common | NRF_RADIO_SHORT_DISABLED_RXEN_MASK));
			}
			update_rf_payload_format(current_payload->length);

			nrf_radio_packetptr_set(NRF_RADIO, tx_payload_buffer);

			on_radio_disabled = on_radio_disabled_tx;
			esb_state = ESB_STATE_PTX_TX_ACK;

			update_radio_tx_power();

			/* Transmission is armed on TIMER's CC1. */
			esb_fem_for_tx_retry();
			esb_ppi_for_retransmission_set();

			/* Check if PPI worked. If not we are to late with retransmission but it is
			 * ok to start retransmission here.
			 */
			if (nrf_timer_event_check(esb_timer.p_reg, NRF_TIMER_EVENT_COMPARE1)) {
				radio_started =
					(nrf_radio_state_get(NRF_RADIO) == NRF_RADIO_STATE_TXRU) ||
					(nrf_radio_event_check(NRF_RADIO, NRF_RADIO_EVENT_READY));
			} else {
				/* Resume timer in case of CRC errors. */
				nrf_timer_task_trigger(esb_timer.p_reg, NRF_TIMER_TASK_START);
			}

			if (!radio_started) {
				/* Clear retransmission configuration. */
				esb_fem_for_tx_retry_clear();
				esb_ppi_for_retransmission_clear();

				/* Start radio here. */
				esb_ppi_for_txrx_set(false, true);
				esb_fem_for_tx_set(true);

				radio_start();
			}
		}
	}
}

static void clear_events_restart_rx(void)
{
	esb_fem_lna_reset();
	esb_ppi_for_txrx_clear(true, false);

	nrf_radio_shorts_set(NRF_RADIO, radio_shorts_common);

	update_rf_payload_format(esb_cfg.payload_length);

	nrf_radio_packetptr_set(NRF_RADIO, rx_payload_buffer);

	nrf_radio_event_clear(NRF_RADIO, NRF_RADIO_EVENT_DISABLED);
	nrf_radio_task_trigger(NRF_RADIO, NRF_RADIO_TASK_DISABLE);

	while (!nrf_radio_event_check(NRF_RADIO, NRF_RADIO_EVENT_DISABLED)) {
		/* wait for register to settle */
	}

	nrf_radio_event_clear(NRF_RADIO, NRF_RADIO_EVENT_DISABLED);

	nrf_radio_shorts_set(NRF_RADIO, (radio_shorts_common | NRF_RADIO_SHORT_DISABLED_TXEN_MASK));

	esb_ppi_for_txrx_set(true, false);
	esb_fem_for_rx_set();

	radio_start();
}

static void on_radio_disabled_rx_dpl(bool retransmit_payload,
				     struct pipe_info *pipe_info)
{
	struct esb_radio_pdu *tx_pdu = (struct esb_radio_pdu *)tx_payload_buffer;
	struct esb_radio_pdu *rx_pdu = (struct esb_radio_pdu *)rx_payload_buffer;

	uint32_t pipe = nrf_radio_rxmatch_get(NRF_RADIO);

	if (tx_fifo.count > 0 && ack_pl_wrap_pipe[pipe] != NULL) {
		current_payload = ack_pl_wrap_pipe[pipe]->p_payload;

		/* Pipe stays in ACK with payload until TX FIFO is empty */
		/* Do not report TX success on first ack payload or retransmit */
		if (pipe_info->ack_payload == true && !retransmit_payload) {
			ack_pl_wrap_pipe[pipe]->in_use = false;
			ack_pl_wrap_pipe[pipe] = ack_pl_wrap_pipe[pipe]->p_next;
			tx_fifo.count--;
			if (tx_fifo.count > 0 && ack_pl_wrap_pipe[pipe] != NULL) {
				current_payload = ack_pl_wrap_pipe[pipe]->p_payload;
			} else {
				current_payload = 0;
			}

			/* ACK payloads also require TX_DS */
			/* (page 40 of the 'nRF24LE1_Product_Specification_rev1_6.pdf') */
			interrupt_flags |= INT_TX_SUCCESS_MSK;
		}

		if (current_payload != 0) {
			pipe_info->ack_payload = true;
			update_rf_payload_format(current_payload->length);

			tx_pdu->type.dpl_pdu.length = current_payload->length;
			esb_ram_memcpy(tx_pdu->data, current_payload->data, current_payload->length);
		} else {
			pipe_info->ack_payload = false;
			update_rf_payload_format(0);
			tx_pdu->type.dpl_pdu.length = 0;
		}
	} else {
		pipe_info->ack_payload = false;
		update_rf_payload_format(0);
		tx_pdu->type.dpl_pdu.length = 0;
	}

	tx_pdu->type.dpl_pdu.pid = rx_pdu->type.dpl_pdu.pid;
	tx_pdu->type.dpl_pdu.no_ack = rx_pdu->type.dpl_pdu.no_ack;
}

static void on_radio_disabled_rx(void)
{
	bool retransmit_payload = false;
	bool send_rx_event = true;
	struct pipe_info *pipe_info;
	struct esb_radio_pdu *rx_pdu = (struct esb_radio_pdu *)rx_payload_buffer;
	struct esb_radio_pdu *tx_pdu = (struct esb_radio_pdu *)tx_payload_buffer;

	if (!nrf_radio_crc_status_check(NRF_RADIO)) {
		clear_events_restart_rx();
		return;
	}

	if (rx_fifo.count >= CONFIG_ESB_RX_FIFO_SIZE) {
		clear_events_restart_rx();
		return;
	}

	pipe_info = &rx_pipe_info[nrf_radio_rxmatch_get(NRF_RADIO)];

	if ((nrf_radio_rxcrc_get(NRF_RADIO) == pipe_info->crc) &&
	    (rx_pdu->type.dpl_pdu.pid) == pipe_info->pid) {
		retransmit_payload = true;
		send_rx_event = false;
	}

	pipe_info->pid = rx_pdu->type.dpl_pdu.pid;
	pipe_info->crc = nrf_radio_rxcrc_get(NRF_RADIO);

	/* Check if an ack should be sent */
	if ((esb_cfg.selective_auto_ack == false) || rx_pdu->type.dpl_pdu.no_ack) {
		esb_fem_for_tx_ack();

		switch (esb_cfg.protocol) {
		case ESB_PROTOCOL_ESB_DPL:
			on_radio_disabled_rx_dpl(retransmit_payload, pipe_info);
			break;

		case ESB_PROTOCOL_ESB:
			update_rf_payload_format(0);

			tx_pdu->type.fixed_pdu.pid = rx_pdu->type.fixed_pdu.pid;
			tx_pdu->type.fixed_pdu.rfu1 = 0;

			break;
		}

		esb_state = ESB_STATE_PRX_SEND_ACK;

		update_radio_tx_power();

		nrf_radio_txaddress_set(NRF_RADIO, nrf_radio_rxmatch_get(NRF_RADIO));
		nrf_radio_packetptr_set(NRF_RADIO, tx_pdu);

		if (fast_switching) {
			nrf_radio_shorts_set(NRF_RADIO, radio_shorts_common);
			nrf_radio_task_trigger(NRF_RADIO, NRF_RADIO_TASK_TXEN);
		} else {
			nrf_radio_shorts_set(NRF_RADIO,
				     (radio_shorts_common | NRF_RADIO_SHORT_DISABLED_RXEN_MASK));
		}

		on_radio_disabled = on_radio_disabled_rx_ack;
	} else {
		clear_events_restart_rx();
	}

	if (send_rx_event) {
		/* Push the new packet to the RX buffer and trigger a received
		 * event if the operation was
		 * successful.
		 */
		if (rx_fifo_push_rfbuf(nrf_radio_rxmatch_get(NRF_RADIO), pipe_info->pid)) {
			interrupt_flags |= INT_RX_DATA_RECEIVED_MSK;
			set_evt_interrupt();
		}
	}
}

static void on_radio_disabled_rx_ack(void)
{
	esb_fem_for_ack_rx();

	update_rf_payload_format(esb_cfg.payload_length);

	nrf_radio_packetptr_set(NRF_RADIO, rx_payload_buffer);
	if (fast_switching) {
		nrf_radio_shorts_set(NRF_RADIO, radio_shorts_common);
		nrf_radio_task_trigger(NRF_RADIO, NRF_RADIO_TASK_RXEN);
	} else {
		nrf_radio_shorts_set(NRF_RADIO, (radio_shorts_common |
						 NRF_RADIO_SHORT_DISABLED_TXEN_MASK));
	}
	on_radio_disabled = on_radio_disabled_rx;

	esb_state = ESB_STATE_PRX;
}

static inline void fast_switchinng_set_channel(uint8_t channel)
{
	*(volatile uint32_t *)((uint8_t *)(NRF_RADIO) +  0x70C) &= ~(1 << 31);
	if (esb_cfg.bitrate == ESB_BITRATE_4MBPS) {
		if (channel > 77U) {
			channel = 77U;
		}
	} else {
		if (channel > 78U) {
			channel = 79U;
		} else if (channel == 3U) {
			channel = 2U;
		}
	}
	nrf_radio_frequency_set(NRF_RADIO, (RADIO_BASE_FREQUENCY + channel));
	*(volatile uint32_t *)((uint8_t *)(NRF_RADIO) +  0x07C) = 1;
}

/* Retrieve interrupt flags and reset them.
 *
 * @param[out] interrupts	Interrupt flags.
 */
static void get_and_clear_irqs(uint32_t *interrupts)
{
	__ASSERT_NO_MSG(interrupts != NULL);

	uint32_t pm = esb_primask_lock();

	*interrupts = interrupt_flags;
	interrupt_flags = 0U;

	esb_primask_unlock(pm);
}

static void radio_irq_handler(void)
{
	if (nrf_radio_int_enable_check(NRF_RADIO, NRF_RADIO_INT_DISABLED_MASK) &&
	    nrf_radio_event_check(NRF_RADIO, NRF_RADIO_EVENT_DISABLED)) {
		nrf_radio_event_clear(NRF_RADIO, NRF_RADIO_EVENT_DISABLED);
		/* Call the correct on_radio_disable function, depending on the
		 * current protocol state.
		 */
		if (on_radio_disabled) {
			on_radio_disabled();
		}
	}

	if (nrf_radio_int_enable_check(NRF_RADIO, ESB_RADIO_INT_END_MASK) &&
	    nrf_radio_event_check(NRF_RADIO, ESB_RADIO_EVENT_END)) {
		/* The PHYEND event is called when fast switching is enabled
		 * instead of the DISABLE event.
		 * This event is handled in the analogous way to the disable event.
		 */
		if (on_radio_disabled) {
			on_radio_disabled();
		}
		nrf_radio_event_clear(NRF_RADIO, ESB_RADIO_EVENT_END);
	}

#if defined(CONFIG_ESB_FAST_CHANNEL_SWITCHING)
	if ((esb_cfg.mode == ESB_MODE_PRX) &&
	    nrf_radio_int_enable_check(NRF_RADIO, NRF_RADIO_INT_RXREADY_MASK) &&
	    nrf_radio_event_check(NRF_RADIO, NRF_RADIO_EVENT_RXREADY)) {
		nrf_radio_event_clear(NRF_RADIO, NRF_RADIO_EVENT_RXREADY);
		if (atomic_test_and_clear_bit(&esb_addr.rf_channel_flags, RF_CHANNEL_UPDATE_FLAG)) {
			fast_switchinng_set_channel(esb_addr.rf_channel);
		}
	}
#endif /* defined(CONFIG_ESB_FAST_CHANNEL_SWITCHING) */
}

static void esb_evt_irq_handler(void)
{
	uint32_t interrupts;
	struct esb_evt event;

	event.tx_attempts = last_tx_attempts;

	get_and_clear_irqs(&interrupts);
	if (event_handler != NULL) {
		if (interrupts & INT_TX_SUCCESS_MSK) {
			event.evt_id = ESB_EVENT_TX_SUCCESS;
			event_handler(&event);
		}
		if (interrupts & INT_TX_FAILED_MSK) {
			event.evt_id = ESB_EVENT_TX_FAILED;
			event_handler(&event);
		}
		if (interrupts & INT_RX_DATA_RECEIVED_MSK) {
			event.evt_id = ESB_EVENT_RX_RECEIVED;
			event_handler(&event);
		}
	}
}

#if IS_ENABLED(CONFIG_ESB_DYNAMIC_INTERRUPTS)

/* ZLI RADIO_0_IRQn handler: NO ISR_DIRECT_PM() allowed inside ZLI */
static void radio_dynamic_irq_handler(const void *args)
{
	ARG_UNUSED(args);
	radio_irq_handler();
}

/* Normal Zephyr IRQ (via _isr_wrapper) at CONFIG_ESB_EVENT_IRQ_PRIORITY (1):
 * preemptable by RADIO_0_IRQn (Prio 0) and safe for Zephyr kernel APIs.
 */
static void evt_dynamic_irq_handler(const void *args)
{
	ARG_UNUSED(args);
	if (IS_ENABLED(ESB_EVT_USING_EGU)) {
		nrf_egu_event_clear(ESB_EGU, ESB_EGU_EVT_EVENT);
	}
	esb_evt_irq_handler();
}

/* ZLI ESB_TIMER_IRQ handler: NO ISR_DIRECT_PM() allowed inside ZLI */
static void timer_dynamic_irq_handler(const void *args)
{
	ARG_UNUSED(args);
	ESB_TIMER_IRQ_HANDLER();
}

#else /* !IS_ENABLED(CONFIG_ESB_DYNAMIC_INTERRUPTS) */

ISR_DIRECT_DECLARE(esb_radio_direct_irq_handler)
{
	radio_irq_handler();

	return 0;
}

static void esb_evt_normal_irq_handler(const void *args)
{
	ARG_UNUSED(args);
	if (IS_ENABLED(ESB_EVT_USING_EGU)) {
		nrf_egu_event_clear(ESB_EGU, ESB_EGU_EVT_EVENT);
	}
	esb_evt_irq_handler();
}

ISR_DIRECT_DECLARE(ESB_SYS_TIMER_IRQHandler)
{
	return 0;
}

#endif /* IS_ENABLED(CONFIG_ESB_DYNAMIC_INTERRUPTS) */

static void esb_irq_disable(void)
{
	irq_disable(ESB_RADIO_IRQ_NUMBER);
	irq_disable(ESB_EVT_IRQ_NUMBER);
	irq_disable(ESB_TIMER_IRQ);
}

int esb_init(const struct esb_config *config)
{
	int err;

	if (!config) {
		return -EINVAL;
	}

	if (esb_initialized) {
		esb_disable();
	}

	event_handler = config->event_handler;

	esb_ram_memcpy(&esb_cfg, config, sizeof(esb_cfg));

	if (fast_switching) {
		if (!esb_cfg.use_fast_ramp_up) {
			return -EINVAL;
		}
	}

	interrupt_flags = 0;
	cached_tx_power_valid = false;

	for (uint8_t i = 0; i < CONFIG_ESB_PIPE_COUNT; i++) {
		rx_pipe_info[i] = (struct pipe_info){ 0 };
	}
	memset(pids, 0, sizeof(pids));

	update_radio_parameters();

	/* Configure radio address registers according to ESB default values */
	nrf_radio_base0_set(NRF_RADIO, 0xE7E7E7E7);
	nrf_radio_base1_set(NRF_RADIO, 0x43434343);
	nrf_radio_prefix0_set(NRF_RADIO, 0x23C343E7);
	nrf_radio_prefix1_set(NRF_RADIO, 0x13E363A3);

	memset(tx_payload_buffer, 0, sizeof(tx_payload_buffer));
	memset(rx_payload_buffer, 0, sizeof(rx_payload_buffer));

	initialize_fifos();

	err = sys_timer_init();
	if (err) {
		LOG_ERR("Failed to initialize ESB system timer");
		return err;
	}

	err = esb_ppi_init();
	if (err) {
		LOG_ERR("Failed to initialize PPI");
		return err;
	}

#if defined(CONFIG_MPSL_FEM)
	disable_event.event.generic.event = esb_ppi_radio_disabled_get();
#endif

	nrf_radio_fast_ramp_up_enable_set(NRF_RADIO, esb_cfg.use_fast_ramp_up);

#if defined(CONFIG_ESB_FAST_CHANNEL_SWITCHING)
	/* Enable RXREADY IRQ ONLY in PRX mode (eliminates 8,000 spurious Prio-0
	 * RXREADY IRQs/sec in PTX mode while preserving PTX channel switching).
	 */
	if (esb_cfg.mode == ESB_MODE_PRX) {
		nrf_radio_int_enable(NRF_RADIO, NRF_RADIO_INT_RXREADY_MASK);
	} else {
		nrf_radio_int_disable(NRF_RADIO, NRF_RADIO_INT_RXREADY_MASK);
	}
#endif /* defined(CONFIG_ESB_FAST_CHANNEL_SWITCHING) */

#if IS_ENABLED(CONFIG_ESB_DYNAMIC_INTERRUPTS)

	/* Ensure IRQs are disabled before attaching. */
	esb_irq_disable();

	/* RADIO_0_IRQn and ESB_TIMER_IRQ stay ZLI direct-dynamic (no_reschedule).
	 * EGU020_IRQn (ESB_EVT_IRQ_NUMBER) is intentionally NOT direct/ZLI: it runs
	 * via Zephyr's _isr_wrapper at normal priority CONFIG_ESB_EVENT_IRQ_PRIORITY (1)
	 * so it never blocks RADIO_0_IRQn and can safely call Zephyr kernel APIs.
	 */
	ARM_IRQ_DIRECT_DYNAMIC_CONNECT(ESB_RADIO_IRQ_NUMBER, CONFIG_ESB_RADIO_IRQ_PRIORITY,
				       IRQ_ZERO_LATENCY, no_reschedule);
	ARM_IRQ_DIRECT_DYNAMIC_CONNECT(ESB_TIMER_IRQ, CONFIG_ESB_RADIO_IRQ_PRIORITY,
				       IRQ_ZERO_LATENCY, no_reschedule);

	irq_connect_dynamic(ESB_RADIO_IRQ_NUMBER, CONFIG_ESB_RADIO_IRQ_PRIORITY,
			    radio_dynamic_irq_handler, NULL, IRQ_ZERO_LATENCY);
	irq_connect_dynamic(ESB_EVT_IRQ_NUMBER, CONFIG_ESB_EVENT_IRQ_PRIORITY,
			    evt_dynamic_irq_handler, NULL, 0);
	irq_connect_dynamic(ESB_TIMER_IRQ, CONFIG_ESB_RADIO_IRQ_PRIORITY,
			    timer_dynamic_irq_handler, NULL, IRQ_ZERO_LATENCY);

#else /* !IS_ENABLED(CONFIG_ESB_DYNAMIC_INTERRUPTS) */

	IRQ_DIRECT_CONNECT(ESB_RADIO_IRQ_NUMBER, CONFIG_ESB_RADIO_IRQ_PRIORITY,
			   esb_radio_direct_irq_handler, IRQ_ZERO_LATENCY);
	IRQ_CONNECT(ESB_EVT_IRQ_NUMBER, CONFIG_ESB_EVENT_IRQ_PRIORITY,
		    esb_evt_normal_irq_handler, NULL, 0);
	IRQ_DIRECT_CONNECT(ESB_TIMER_IRQ, CONFIG_ESB_RADIO_IRQ_PRIORITY,
			   ESB_TIMER_IRQ_HANDLER, IRQ_ZERO_LATENCY);

#endif /* IS_ENABLED(CONFIG_ESB_DYNAMIC_INTERRUPTS) */

	irq_enable(ESB_RADIO_IRQ_NUMBER);
	irq_enable(ESB_EVT_IRQ_NUMBER);
	if (IS_ENABLED(ESB_EVT_USING_EGU)) {
		nrf_egu_int_enable(ESB_EGU, ESB_EGU_EVT_INT);
	}
	irq_enable(ESB_TIMER_IRQ);

	esb_state = ESB_STATE_IDLE;
	esb_initialized = true;

	if (nrf52_errata_182()) {
		/* Check if the device is an nRF52832 Rev. 2. */
		/* Workaround for nRF52832 rev 2 errata 182 */
		*(volatile uint32_t *)0x4000173C |= (1 << 10);
	}

#if defined(CONFIG_SOC_SERIES_NRF54HX)
	/* Apply HMPAN-102 workaround for nRF54H series */
	*(volatile uint32_t *)0x5302C7E4 =
				(((*((volatile uint32_t *)0x5302C7E4)) & 0xFF000FFF) | 0x0012C000);

	/* Apply HMPAN-18 workaround for nRF54H series - load trim values*/
	if (*(volatile uint32_t *) 0x0FFFE458 != TRIM_VALUE_EMPTY) {
		*(volatile uint32_t *) 0x5302C734 = *(volatile uint32_t *) 0x0FFFE458;
	}

	if (*(volatile uint32_t *) 0x0FFFE45C != TRIM_VALUE_EMPTY) {
		*(volatile uint32_t *) 0x5302C738 = *(volatile uint32_t *) 0x0FFFE45C;
	}

	if (*(volatile uint32_t *) 0x0FFFE460 != TRIM_VALUE_EMPTY) {
		*(volatile uint32_t *) 0x5302C73C = *(volatile uint32_t *) 0x0FFFE460;
	}

	if (*(volatile uint32_t *) 0x0FFFE464 != TRIM_VALUE_EMPTY) {
		*(volatile uint32_t *) 0x5302C740 = *(volatile uint32_t *) 0x0FFFE464;
	}

	if (*(volatile uint32_t *) 0x0FFFE468 != TRIM_VALUE_EMPTY) {
		*(volatile uint32_t *) 0x5302C74C = *(volatile uint32_t *) 0x0FFFE468;
	}

	if (*(volatile uint32_t *) 0x0FFFE46C != TRIM_VALUE_EMPTY) {
		*(volatile uint32_t *) 0x5302C7D8 = *(volatile uint32_t *) 0x0FFFE46C;
	}

	if (*(volatile uint32_t *) 0x0FFFE470 != TRIM_VALUE_EMPTY) {
		*(volatile uint32_t *) 0x5302C840 = *(volatile uint32_t *) 0x0FFFE470;
	}

	if (*(volatile uint32_t *) 0x0FFFE474 != TRIM_VALUE_EMPTY) {
		*(volatile uint32_t *) 0x5302C844 = *(volatile uint32_t *) 0x0FFFE474;
	}

	if (*(volatile uint32_t *) 0x0FFFE478 != TRIM_VALUE_EMPTY) {
		*(volatile uint32_t *) 0x5302C848 = *(volatile uint32_t *) 0x0FFFE478;
	}

	if (*(volatile uint32_t *) 0x0FFFE47C != TRIM_VALUE_EMPTY) {
		*(volatile uint32_t *) 0x5302C84C = *(volatile uint32_t *) 0x0FFFE47C;
	}

	/* Apply HMPAN-103 workaround for nRF54H series*/
	if ((*(volatile uint32_t *) 0x5302C8A0 == 0x80000000) ||
		(*(volatile uint32_t *) 0x5302C8A0 == 0x0058120E)) {
		*(volatile uint32_t *) 0x5302C8A0 = 0x0058090E;
	}

	*(volatile uint32_t *) 0x5302C8A4 = 0x00F8AA5F;
	*(volatile uint32_t *) 0x5302C7AC = 0x8672827A;
	*(volatile uint32_t *) 0x5302C7B0 = 0x7E768672;
	*(volatile uint32_t *) 0x5302C7B4 = 0x0406007E;
#endif /* (CONFIG_SOC_SERIES_NRF54HX) */

	return 0;
}

int esb_suspend(void)
{
	if (esb_state != ESB_STATE_IDLE) {
		return -EBUSY;
	}

	/*  Clear PPI */
	esb_ppi_disable_all();

	esb_state = ESB_STATE_IDLE;

	return 0;
}

void esb_idle_power_down(void)
{
	if (!esb_initialized) {
		return;
	}

	uint32_t pm = esb_primask_lock();

	if (esb_state == ESB_STATE_IDLE) {
		esb_ppi_for_txrx_clear(true, false);
		esb_ppi_for_retransmission_clear();
		reset_esb_fem();
		cached_tx_power_valid = false;
	}

	esb_primask_unlock(pm);
}

void esb_disable(void)
{
	esb_ppi_disable_all();

	sys_timer_deinit();
	esb_ppi_deinit();

	/* Radio ramp-up time to default mode */
	nrf_radio_fast_ramp_up_enable_set(NRF_RADIO, false);
	reset_esb_fem();

	event_handler = NULL;
	esb_state = ESB_STATE_IDLE;
	esb_initialized = false;
	cached_tx_power_valid = false;

	reset_fifos();

	memset(rx_pipe_info, 0, sizeof(rx_pipe_info));
	memset(pids, 0, sizeof(pids));

	esb_irq_disable();
}

bool esb_is_idle(void)
{
	return (esb_state == ESB_STATE_IDLE);
}

static struct payload_wrap *find_free_payload_cont(void)
{
	for (int i = 0; i < CONFIG_ESB_TX_FIFO_SIZE; i++) {
		if (!ack_pl_wrap[i].in_use) {
			return &ack_pl_wrap[i];
		}
	}

	return 0;
}

int esb_write_payload(const struct esb_payload *payload, bool start_tx)
{
	if (!esb_initialized) {
		return -EACCES;
	}

	if (payload == NULL) {
		return -EINVAL;
	}

	if ((payload->length == 0) || (payload->length > CONFIG_ESB_MAX_PAYLOAD_LENGTH) ||
	    ((esb_cfg.protocol == ESB_PROTOCOL_ESB) &&
	     (payload->length > esb_cfg.payload_length))) {
		return -EMSGSIZE;
	}

	if (payload->pipe >= CONFIG_ESB_PIPE_COUNT) {
		return -EINVAL;
	}

	/* Ensure radio clock is enabled in thread context before auto-TX */
	if (start_tx && (esb_cfg.mode == ESB_MODE_PTX) &&
	    (esb_cfg.tx_mode == ESB_TXMODE_AUTO) && (g_esb_clk_on == 0U)) {
		if (k_is_in_isr()) {
			return -EAGAIN;
		}
		if (esb_clock_req() != 0) {
			return -EIO;
		}
	}

	uint32_t pm = esb_primask_lock();

	if (tx_fifo.count >= CONFIG_ESB_TX_FIFO_SIZE) {
		esb_primask_unlock(pm);
		return -ENOMEM;
	}

	if (esb_cfg.mode == ESB_MODE_PTX) {
		/* Copy only 5-byte header + active payload->length bytes safely (no uint32_t cast) */
		struct esb_payload *dst = tx_fifo.payload[tx_fifo.back];

		dst->length = payload->length;
		dst->pipe = payload->pipe;
		dst->rssi = payload->rssi;
		dst->noack = payload->noack;
		pids[payload->pipe] = (pids[payload->pipe] + 1U) & PID_MAX;
		dst->pid = pids[payload->pipe];
		esb_ram_memcpy(dst->data, payload->data, payload->length);

		if (++tx_fifo.back >= CONFIG_ESB_TX_FIFO_SIZE) {
			tx_fifo.back = 0U;
		}

		tx_fifo.count++;

		if (start_tx &&
		    (esb_cfg.tx_mode == ESB_TXMODE_AUTO) &&
		    (tx_fifo.count > 0U) &&
		    ((esb_state == ESB_STATE_IDLE) ||
		     (IS_ENABLED(CONFIG_ESB_NEVER_DISABLE_TX) &&
		      (esb_state == ESB_STATE_PTX_TXIDLE)))) {
			start_tx_transaction();
		}
	} else {
		struct payload_wrap *new_ack_payload = find_free_payload_cont();

		if (new_ack_payload == NULL) {
			esb_primask_unlock(pm);
			return -ENOMEM;
		}

		struct esb_payload *dst = new_ack_payload->p_payload;

		new_ack_payload->in_use = true;
		new_ack_payload->p_next = NULL;

		dst->length = payload->length;
		dst->pipe = payload->pipe;
		dst->rssi = payload->rssi;
		dst->noack = payload->noack;
		pids[payload->pipe] = (pids[payload->pipe] + 1U) & PID_MAX;
		dst->pid = pids[payload->pipe];
		esb_ram_memcpy(dst->data, payload->data, payload->length);

		if (ack_pl_wrap_pipe[payload->pipe] == NULL) {
			ack_pl_wrap_pipe[payload->pipe] = new_ack_payload;
		} else {
			struct payload_wrap *pl = ack_pl_wrap_pipe[payload->pipe];

			while (pl->p_next != NULL) {
				pl = pl->p_next;
			}
			pl->p_next = new_ack_payload;
		}
		tx_fifo.count++;
	}

	esb_primask_unlock(pm);

	return 0;
}

int esb_read_rx_payload(struct esb_payload *payload)
{
	if (!esb_initialized) {
		return -EACCES;
	}
	if (payload == NULL) {
		return -EINVAL;
	}

	uint32_t pm = esb_primask_lock();

	if (rx_fifo.count == 0U) {
		esb_primask_unlock(pm);
		return -ENODATA;
	}

	const struct esb_payload *src = rx_fifo.payload[rx_fifo.front];
	uint8_t len = src->length;

	if (len > CONFIG_ESB_MAX_PAYLOAD_LENGTH) {
		len = CONFIG_ESB_MAX_PAYLOAD_LENGTH;
	}

	payload->length = len;
	payload->pipe = src->pipe;
	payload->rssi = src->rssi;
	payload->pid = src->pid;
	payload->noack = src->noack;
	esb_ram_memcpy(payload->data, src->data, len);

	if (++rx_fifo.front >= CONFIG_ESB_RX_FIFO_SIZE) {
		rx_fifo.front = 0U;
	}

	rx_fifo.count--;

	esb_primask_unlock(pm);

	return 0;
}

int esb_start_tx(void)
{
	if (!esb_initialized) {
		return -EACCES;
	}

	/* NEVER call esb_clock_req() from EGU020_IRQn / ISR (deadlocks on GRTC) */
	if (g_esb_clk_on == 0U) {
		if (k_is_in_isr()) {
			return -EAGAIN;
		}
		if (esb_clock_req() != 0) {
			return -EIO;
		}
	}

	uint32_t pm = esb_primask_lock();

	if (esb_state != ESB_STATE_IDLE) {
		esb_primask_unlock(pm);
		return -EBUSY;
	}

	if (tx_fifo.count == 0U) {
		esb_primask_unlock(pm);
		return -ENODATA;
	}

	start_tx_transaction();

	esb_primask_unlock(pm);

	return 0;
}

int esb_start_rx(void)
{
	if (esb_state != ESB_STATE_IDLE) {
		return -EBUSY;
	}

	nrf_radio_int_disable(NRF_RADIO, 0xFFFFFFFF);
	nrf_radio_event_clear(NRF_RADIO, NRF_RADIO_EVENT_DISABLED);

	on_radio_disabled = on_radio_disabled_rx;

	if (fast_switching) {
		nrf_radio_shorts_set(NRF_RADIO, radio_shorts_common);
		nrf_radio_int_enable(NRF_RADIO, ESB_RADIO_INT_END_MASK);
	} else {
		nrf_radio_shorts_set(NRF_RADIO, (radio_shorts_common |
						 NRF_RADIO_SHORT_DISABLED_TXEN_MASK));
	}

	nrf_radio_int_enable(NRF_RADIO, NRF_RADIO_INT_DISABLED_MASK);
#if defined(CONFIG_ESB_FAST_CHANNEL_SWITCHING)
	nrf_radio_int_enable(NRF_RADIO, NRF_RADIO_INT_RXREADY_MASK);
#endif

	esb_state = ESB_STATE_PRX;

	nrf_radio_rxaddresses_set(NRF_RADIO, esb_addr.rx_pipes_enabled);
	nrf_radio_frequency_set(NRF_RADIO, (RADIO_BASE_FREQUENCY + esb_addr.rf_channel));
	atomic_clear_bit(&esb_addr.rf_channel_flags, RF_CHANNEL_UPDATE_FLAG);
	nrf_radio_packetptr_set(NRF_RADIO, rx_payload_buffer);

	NVIC_ClearPendingIRQ(ESB_RADIO_IRQ_NUMBER);
	irq_enable(ESB_RADIO_IRQ_NUMBER);

	nrf_radio_event_clear(NRF_RADIO, NRF_RADIO_EVENT_ADDRESS);
	nrf_radio_event_clear(NRF_RADIO, NRF_RADIO_EVENT_PAYLOAD);
	nrf_radio_event_clear(NRF_RADIO, NRF_RADIO_EVENT_DISABLED);

	esb_ppi_for_txrx_set(true, false);
	esb_fem_for_rx_set();

	radio_start();

	return 0;
}

int esb_stop_rx(void)
{
	if ((esb_state != ESB_STATE_PRX) && (esb_state != ESB_STATE_PRX_SEND_ACK)) {
		return -EINVAL;
	}

	esb_ppi_for_txrx_clear(true, false);
	reset_esb_fem();

	nrf_radio_shorts_disable(NRF_RADIO, 0xFFFFFFFF);
	nrf_radio_int_disable(NRF_RADIO, 0xFFFFFFFF);

	on_radio_disabled = NULL;

	nrf_radio_event_clear(NRF_RADIO, NRF_RADIO_EVENT_DISABLED);
	nrf_radio_task_trigger(NRF_RADIO, NRF_RADIO_TASK_DISABLE);

	while (!nrf_radio_event_check(NRF_RADIO, NRF_RADIO_EVENT_DISABLED)) {
		/* wait for register to settle */
	}

	nrf_radio_event_clear(NRF_RADIO, NRF_RADIO_EVENT_DISABLED);

	esb_state = ESB_STATE_IDLE;

	return 0;
}

int esb_flush_tx(void)
{
	if (!esb_initialized) {
		return -EACCES;
	}

	uint32_t pm = esb_primask_lock();

	tx_fifo.count = 0U;
	tx_fifo.back = 0U;
	tx_fifo.front = 0U;

	for (size_t i = 0; i < CONFIG_ESB_TX_FIFO_SIZE; i++) {
		ack_pl_wrap[i].in_use = false;
		ack_pl_wrap[i].p_next = NULL;
	}

	for (size_t i = 0; i < CONFIG_ESB_PIPE_COUNT; i++) {
		ack_pl_wrap_pipe[i] = NULL;
	}

	esb_primask_unlock(pm);

	return 0;
}

int esb_pop_tx(void)
{
	if (!esb_initialized) {
		return -EACCES;
	}

	uint32_t pm = esb_primask_lock();

	if (tx_fifo.count == 0U) {
		esb_primask_unlock(pm);
		return -ENODATA;
	}

	/* Upstream NCS fix: pop from FIFO front (oldest item), NOT back */
	if (++tx_fifo.front >= CONFIG_ESB_TX_FIFO_SIZE) {
		tx_fifo.front = 0U;
	}
	tx_fifo.count--;

	esb_primask_unlock(pm);

	return 0;
}

bool esb_tx_empty(void)
{
	return tx_fifo.count == 0;
}

bool esb_tx_full(void)
{
	return tx_fifo.count >= CONFIG_ESB_TX_FIFO_SIZE;
}

int esb_flush_rx(void)
{
	if (!esb_initialized) {
		return -EACCES;
	}

	uint32_t pm = esb_primask_lock();

	rx_fifo.count = 0U;
	rx_fifo.back = 0U;
	rx_fifo.front = 0U;

	memset(rx_pipe_info, 0, sizeof(rx_pipe_info));

	esb_primask_unlock(pm);

	return 0;
}

int esb_set_address_length(uint8_t length)
{
	if (esb_state != ESB_STATE_IDLE) {
		return -EBUSY;
	}
	if (!((length > 2) && (length < 6))) {
		return -EINVAL;
	}

	esb_addr.addr_length = length;

	update_rf_payload_format(esb_cfg.payload_length);

	return 0;
}

int esb_set_base_address_0(const uint8_t *addr)
{
	if (esb_state != ESB_STATE_IDLE) {
		return -EBUSY;
	}
	if (addr == NULL) {
		return -EINVAL;
	}

	esb_ram_memcpy(esb_addr.base_addr_p0, addr, sizeof(esb_addr.base_addr_p0));

	update_radio_addresses(ADDR_UPDATE_MASK_BASE0);

	return 0;
}

int esb_set_base_address_1(const uint8_t *addr)
{
	if (esb_state != ESB_STATE_IDLE) {
		return -EBUSY;
	}
	if (addr == NULL) {
		return -EINVAL;
	}

	esb_ram_memcpy(esb_addr.base_addr_p1, addr, sizeof(esb_addr.base_addr_p1));

	update_radio_addresses(ADDR_UPDATE_MASK_BASE1);

	return 0;
}

int esb_set_prefixes(const uint8_t *prefixes, uint8_t num_pipes)
{
	if (esb_state != ESB_STATE_IDLE) {
		return -EBUSY;
	}
	if (prefixes == NULL) {
		return -EINVAL;
	}
	if (!(num_pipes <= CONFIG_ESB_PIPE_COUNT)) {
		return -EINVAL;
	}

	esb_ram_memcpy(esb_addr.pipe_prefixes, prefixes, num_pipes);

	esb_addr.num_pipes = num_pipes;
	esb_addr.rx_pipes_enabled = BIT_MASK_UINT_8(num_pipes);

	update_radio_addresses(ADDR_UPDATE_MASK_PREFIX);

	return 0;
}

int esb_update_prefix(uint8_t pipe, uint8_t prefix)
{
	if (esb_state != ESB_STATE_IDLE) {
		return -EBUSY;
	}
	if (pipe >= CONFIG_ESB_PIPE_COUNT) {
		return -EINVAL;
	}

	esb_addr.pipe_prefixes[pipe] = prefix;

	update_radio_addresses(ADDR_UPDATE_MASK_PREFIX);

	return 0;
}

int esb_enable_pipes(uint8_t enable_mask)
{
	if (esb_state != ESB_STATE_IDLE) {
		return -EBUSY;
	}
	if ((enable_mask | BIT_MASK_UINT_8(CONFIG_ESB_PIPE_COUNT)) !=
	    BIT_MASK_UINT_8(CONFIG_ESB_PIPE_COUNT)) {
		return -EINVAL;
	}

	esb_addr.rx_pipes_enabled = enable_mask;

	return 0;
}

int esb_set_rf_channel(uint32_t channel)
{
	if (channel > 100) {
		return -EINVAL;
	}

	if (esb_state != ESB_STATE_IDLE) {
		if (IS_ENABLED(CONFIG_ESB_FAST_CHANNEL_SWITCHING)) {
			if (esb_state == ESB_STATE_PRX) {
				fast_switchinng_set_channel(channel);
			} else {
				atomic_set_bit(&esb_addr.rf_channel_flags, RF_CHANNEL_UPDATE_FLAG);
			}
		} else {
			return -EBUSY;
		}
	}

	esb_addr.rf_channel = channel;

	return 0;
}

int esb_get_rf_channel(uint32_t *channel)
{
	if (channel == NULL) {
		return -EINVAL;
	}

	*channel = esb_addr.rf_channel;

	return 0;
}

int esb_set_tx_power(int8_t tx_output_power)
{
	if (esb_state != ESB_STATE_IDLE) {
		return -EBUSY;
	}

	esb_cfg.tx_output_power = tx_output_power;
	cached_tx_power_valid = false;

	return 0;
}

int esb_set_retransmit_delay(uint16_t delay)
{
	if (esb_state != ESB_STATE_IDLE) {
		return -EBUSY;
	}
	if (delay < RETRANSMIT_DELAY_MIN) {
		return -EINVAL;
	}

	esb_cfg.retransmit_delay = delay;

	return 0;
}

int esb_set_retransmit_count(uint16_t count)
{
	if (esb_state != ESB_STATE_IDLE) {
		return -EBUSY;
	}

	esb_cfg.retransmit_count = count;

	return 0;
}

int esb_set_bitrate(enum esb_bitrate bitrate)
{
	if (esb_state != ESB_STATE_IDLE) {
		return -EBUSY;
	}

	esb_cfg.bitrate = bitrate;

	return update_radio_bitrate() ? 0 : -EINVAL;
}

int esb_reuse_pid(uint8_t pipe)
{
	if (esb_state != ESB_STATE_IDLE) {
		return -EBUSY;
	}
	if (!(pipe < CONFIG_ESB_PIPE_COUNT)) {
		return -EINVAL;
	}

	pids[pipe] = (pids[pipe] + PID_MAX) % (PID_MAX + 1);

	return 0;
}

bool get_fast_switching(void)
{
	return fast_switching;
}

void set_fast_switching(bool enable)
{
	fast_switching = enable;
	radio_shorts_common = enable ? RADIO_SHORTS_FAST_SWITCHING_NO_RSSISTOP
				     : RADIO_SHORTS_NO_FAST_SWITCHING_NO_RSSISTOP;
}

bool get_esb_sync_mode(void)
{
	return g_esb_sync_mode;
}

void set_sync_mode(bool enable)
{
	if (g_esb_sync_mode && !enable) {
		g_rf_reinit_req = 1;
	}
	g_esb_sync_mode = enable;
	esb_cfg.retransmit_delay = 85;
	update_radio_bitrate();
}
