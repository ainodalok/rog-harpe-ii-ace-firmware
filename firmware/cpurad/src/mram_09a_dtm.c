/*
 * P723 (ASUS ROG Harpe II Ace, Nordic nRF54H20 cpurad)
 * Direct Test Mode (DTM) Radio Engine, Hardware Validator & 2-Wire Command Parser
 *
 * Covers catalog entries #155..#183 (0x0E08B72C..0x0E08C6C8).
 * Ported from NCS v3.0.0-preview1 direct_test_mode (dtm.c, dtm_hw.c, dtm_uart_twowire.c)
 * with ASUS proprietary 4 Mbps PHYs (modes 9 & 10) and channel 0x3F 1 MHz frequency stepper.
 */

#include <errno.h>
#include "p723_unified.h"

#if CONFIG_P723_FACTORY_DTM

#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <zephyr/kernel.h>
#include <zephyr/irq.h>
#include <zephyr/drivers/clock_control.h>
#include <zephyr/drivers/clock_control/nrf_clock_control.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/sys/notify.h>
#include <zephyr/sys/onoff.h>
#include <zephyr/sys/printk.h>
#include <hal/nrf_egu.h>
#include <hal/nrf_lrcconf.h>
#include <hal/nrf_radio.h>
#include <hal/nrf_timer.h>
#include <helpers/nrfx_gppi.h>
#include <nrfx_timer.h>

/* ============================================================================
 * DTM Constants, Types & Hardware Configuration (nRF54H20 cpurad)
 * ========================================================================== */

#define DEFAULT_TIMER_INSTANCE           020
#define DTM_RADIO_IRQn                   RADIO_0_IRQn
#define DTM_EGU                          NRF_EGU020
#define DTM_EGU_EVENT                    NRF_EGU_EVENT_TRIGGERED0
#define DTM_EGU_TASK                     NRF_EGU_TASK_TRIGGER0
#define DTM_RADIO_SHORT_READY_START_MASK NRF_RADIO_SHORT_READY_START_MASK
#define DTM_RADIO_SHORT_END_DISABLE_MASK NRF_RADIO_SHORT_PHYEND_DISABLE_MASK

#define ENDPOINT_EGU_RADIO_TX            BIT(1)
#define ENDPOINT_EGU_RADIO_RX            BIT(2)
#define ENDPOINT_TIMER_RADIO_TX          BIT(3)
#define ENDPOINT_FORK_EGU_TIMER          BIT(4)

#define RFPHY_TEST_0X0F_REF_PATTERN      0x0FU
#define RFPHY_TEST_0X55_REF_PATTERN      0x55U
#define RFPHY_TEST_0XFF_REF_PATTERN      0xFFU
#define RFPHY_TEST_0X00_REF_PATTERN      0x00U
#define RFPHY_TEST_0XF0_REF_PATTERN      0xF0U
#define RFPHY_TEST_0XAA_REF_PATTERN      0xAAU

#define DTM_RADIO_ADDRESS                0x71764129U
#define DTM_HEADER_OFFSET                0U
#define DTM_HEADER_SIZE                  2U
#define DTM_HEADER_WITH_CTE_SIZE         3U
#define DTM_HEADER_CTEINFO_OFFSET        2U
#define DTM_PKT_CP_BIT                   0x20U
#define DTM_PAYLOAD_MAX_SIZE             255U
#define DTM_LENGTH_OFFSET                1U
#define DTM_PDU_MAX_MEMORY_SIZE          (DTM_HEADER_WITH_CTE_SIZE + DTM_PAYLOAD_MAX_SIZE)
#define DTM_CTE_SAMPLE_DATA_SIZE         0x52U
#define CRC_POLY                         0x0000065BU
#define CRC_INIT                         0x00555555U
#define PACKET_HEADER_S0_LEN             1U
#define PACKET_HEADER_S1_LEN             0U
#define PACKET_HEADER_LF_LEN             8U
#define PACKET_STATIC_LEN                0U
#define PACKET_BA_LEN                    3U
#define NRF_MAX_PAYLOAD_OCTETS           0x00FFU
#define NRF_MAX_RX_TX_TIME               0x0424U
#define PHYS_CH_MAX                      39U
#define TRIM_VALUE_EMPTY                 0xFFFFFFFFU

#include "p723_dtm_int.h"


enum dtm_vs_subcmd {
	CARRIER_TEST = 0,
	CARRIER_TEST_STUDIO = 1,
	SET_TX_POWER = 2,
};

struct dtm_pdu {
	uint8_t content[DTM_PDU_MAX_MEMORY_SIZE];
};

struct dtm_cte_info {
	enum dtm_cte_mode mode;
	enum dtm_cte_slot slot;
	uint8_t *antenna_pattern;
	uint8_t antenna_pattern_len;
	uint32_t data[DTM_CTE_SAMPLE_DATA_SIZE];
	uint8_t time;
	uint8_t antenna_number;
	uint8_t info;
	dtm_iq_report_callback_t iq_rep_cb;
};

static struct dtm_instance {
	enum dtm_state state;
	uint16_t rx_pkt_count;
	struct dtm_pdu pdu[2];
	struct dtm_pdu *current_pdu;
	uint32_t packet_len;
	enum dtm_packet packet_type;
	uint32_t phys_ch;
	nrf_radio_preamble_length_t packet_hdr_plen;
	uint32_t address;
	const nrfx_timer_t timer;
	bool strict_mode;
	nrf_radio_mode_t radio_mode;
	int8_t txpower;
	struct dtm_cte_info cte_info;
	uint8_t ppi_radio_start;
	atomic_t endpoint_state;
} dtm_inst = {
	.state = STATE_UNINITIALIZED,
	.packet_hdr_plen = NRF_RADIO_PREAMBLE_LENGTH_8BIT,
	.address = DTM_RADIO_ADDRESS,
	.timer = NRFX_TIMER_INSTANCE(DEFAULT_TIMER_INSTANCE),
	.radio_mode = NRF_RADIO_MODE_BLE_1MBIT,
	.txpower = 0,
};

/* ASUS 1 MHz frequency offset stepper & last-command cache (0x2301A45C, 0x2301D8CF..D3) */
/* ASUS 1 MHz frequency offset stepper & last-command cache (LIFO -> 0x2301A45C, 0x2301D8CF..D2) */
static uint32_t        g_dtm_freq_offset;  /* 0x2301A45C */
static uint8_t         g_dtm_last_rx_ch;   /* 0x2301D8D2 */
static enum dtm_packet g_dtm_last_tx_pkt;  /* 0x2301D8D1 */
static uint8_t         g_dtm_last_tx_ch;   /* 0x2301D8D0 */
static uint8_t         g_dtm_last_tx_len;  /* 0x2301D8CF */

/* LIFO reverse order -> supported_features (0x0E0B310C), prbs15 (0x0E0B3118), prbs9 (0x0E0B3218) */
static const uint8_t dtm_prbs9_content[] = {
	0xFF, 0xC1, 0xFB, 0xE8, 0x4C, 0x90, 0x72, 0x8B,
	0xE7, 0xB3, 0x51, 0x89, 0x63, 0xAB, 0x23, 0x23,
	0x02, 0x84, 0x18, 0x72, 0xAA, 0x61, 0x2F, 0x3B,
	0x51, 0xA8, 0xE5, 0x37, 0x49, 0xFB, 0xC9, 0xCA,
	0x0C, 0x18, 0x53, 0x2C, 0xFD, 0x45, 0xE3, 0x9A,
	0xE6, 0xF1, 0x5D, 0xB0, 0xB6, 0x1B, 0xB4, 0xBE,
	0x2A, 0x50, 0xEA, 0xE9, 0x0E, 0x9C, 0x4B, 0x5E,
	0x57, 0x24, 0xCC, 0xA1, 0xB7, 0x59, 0xB8, 0x87,
	0xFF, 0xE0, 0x7D, 0x74, 0x26, 0x48, 0xB9, 0xC5,
	0xF3, 0xD9, 0xA8, 0xC4, 0xB1, 0xD5, 0x91, 0x11,
	0x01, 0x42, 0x0C, 0x39, 0xD5, 0xB0, 0x97, 0x9D,
	0x28, 0xD4, 0xF2, 0x9B, 0xA4, 0xFD, 0x64, 0x65,
	0x06, 0x8C, 0x29, 0x96, 0xFE, 0xA2, 0x71, 0x4D,
	0xF3, 0xF8, 0x2E, 0x58, 0xDB, 0x0D, 0x5A, 0x5F,
	0x15, 0x28, 0xF5, 0x74, 0x07, 0xCE, 0x25, 0xAF,
	0x2B, 0x12, 0xE6, 0xD0, 0xDB, 0x2C, 0xDC, 0xC3,
	0x7F, 0xF0, 0x3E, 0x3A, 0x13, 0xA4, 0xDC, 0xE2,
	0xF9, 0x6C, 0x54, 0xE2, 0xD8, 0xEA, 0xC8, 0x88,
	0x00, 0x21, 0x86, 0x9C, 0x6A, 0xD8, 0xCB, 0x4E,
	0x14, 0x6A, 0xF9, 0x4D, 0xD2, 0x7E, 0xB2, 0x32,
	0x03, 0xC6, 0x14, 0x4B, 0x7F, 0xD1, 0xB8, 0xA6,
	0x79, 0x7C, 0x17, 0xAC, 0xED, 0x06, 0xAD, 0xAF,
	0x0A, 0x94, 0x7A, 0xBA, 0x03, 0xE7, 0x92, 0xD7,
	0x15, 0x09, 0x73, 0xE8, 0x6D, 0x16, 0xEE, 0xE1,
	0x3F, 0x78, 0x1F, 0x9D, 0x09, 0x52, 0x6E, 0xF1,
	0x7C, 0x36, 0x2A, 0x71, 0x6C, 0x75, 0x64, 0x44,
	0x80, 0x10, 0x43, 0x4E, 0x35, 0xEC, 0x65, 0x27,
	0x0A, 0xB5, 0xFC, 0x26, 0x69, 0x3F, 0x59, 0x99,
	0x01, 0x63, 0x8A, 0xA5, 0xBF, 0x68, 0x5C, 0xD3,
	0x3C, 0xBE, 0x0B, 0xD6, 0x76, 0x83, 0xD6, 0x57,
	0x05, 0x4A, 0x3D, 0xDD, 0x81, 0x73, 0xC9, 0xEB,
	0x8A, 0x84, 0x39, 0xF4, 0x36, 0x0B, 0xF7
};


static const uint8_t dtm_prbs15_content[] = {
	0xFF, 0x7F, 0x00, 0x20, 0x00, 0x18, 0x00, 0x0A,
	0x80, 0x07, 0x20, 0x02, 0x98, 0x01, 0xAA, 0x80,
	0x7F, 0x20, 0x20, 0x18, 0x18, 0x0A, 0x8A, 0x87,
	0x27, 0x22, 0x9A, 0x99, 0xAB, 0x2A, 0xFF, 0x5F,
	0x00, 0x38, 0x00, 0x12, 0x80, 0x0D, 0xA0, 0x05,
	0xB8, 0x03, 0x32, 0x81, 0xD5, 0xA0, 0x5F, 0x38,
	0x38, 0x12, 0x92, 0x8D, 0xAD, 0xA5, 0xBD, 0xBB,
	0x31, 0xB3, 0x54, 0x75, 0xFF, 0x67, 0x00, 0x2A,
	0x80, 0x1F, 0x20, 0x08, 0x18, 0x06, 0x8A, 0x82,
	0xE7, 0x21, 0x8A, 0x98, 0x67, 0x2A, 0xAA, 0x9F,
	0x3F, 0x28, 0x10, 0x1E, 0x8C, 0x08, 0x65, 0xC6,
	0xAB, 0x12, 0xFF, 0x4D, 0x80, 0x35, 0xA0, 0x17,
	0x38, 0x0E, 0x92, 0x84, 0x6D, 0xA3, 0x6D, 0xB9,
	0xED, 0xB2, 0xCD, 0xB5, 0x95, 0xB7, 0x2F, 0x36,
	0x9C, 0x16, 0xE9, 0xCE, 0xCE, 0xD4, 0x54, 0x5F,
	0x7F, 0x78, 0x20, 0x22, 0x98, 0x19, 0xAA, 0x8A,
	0xFF, 0x27, 0x00, 0x1A, 0x80, 0x0B, 0x20, 0x07,
	0x58, 0x02, 0xBA, 0x81, 0xB3, 0x20, 0x75, 0xD8,
	0x27, 0x1A, 0x9A, 0x8B, 0x2B, 0x27, 0x5F, 0x5A,
	0xB8, 0x3B, 0x32, 0x93, 0x55, 0xAD, 0xFF, 0x3D,
	0x80, 0x11, 0xA0, 0x0C, 0x78, 0x05, 0xE2, 0x83,
	0x09, 0xA1, 0xC6, 0xF8, 0x52, 0xC2, 0xBD, 0x91,
	0xB1, 0xAC, 0x74, 0x7D, 0xE7, 0x61, 0x8A, 0xA8,
	0x67, 0x3E, 0xAA, 0x90, 0x7F, 0x2C, 0x20, 0x1D,
	0xD8, 0x09, 0x9A, 0x86, 0xEB, 0x22, 0xCF, 0x59,
	0x94, 0x3A, 0xEF, 0x53, 0x0C, 0x3D, 0xC5, 0xD1,
	0x93, 0x1C, 0x6D, 0xC9, 0xED, 0x96, 0xCD, 0xAE,
	0xD5, 0xBC, 0x5F, 0x31, 0xF8, 0x14, 0x42, 0x8F,
	0x71, 0xA4, 0x24, 0x7B, 0x5B, 0x63, 0x7B, 0x69,
	0xE3, 0x6E, 0xC9, 0xEC, 0x56, 0xCD, 0xFE, 0xD5,
	0x80, 0x5F, 0x20, 0x38, 0x18, 0x12, 0x8A, 0x8D,
	0xA7, 0x25, 0xBA, 0x9B, 0x33, 0x2B, 0x55
};


static const struct dtm_supp_features supported_features = {
	.data_len_ext = true,
	.phy_2m = true,
	.stable_mod = false,
	.coded_phy = true,
	.cte = false,
	.ant_switching = false,
	.aod_1us_tx = false,
	.aod_1us_rx = false,
	.aoa_1us_rx = false,
};


/* ============================================================================
 * Internal Static Helpers
 * ========================================================================== */

static nrf_radio_txpower_t dbm_to_nrf_radio_txpower(int8_t tx_power)
{
	switch (tx_power) {
	case -70: return RADIO_TXPOWER_TXPOWER_Neg70dBm;
	case -40: return RADIO_TXPOWER_TXPOWER_Neg40dBm;
	case -30: return RADIO_TXPOWER_TXPOWER_Neg30dBm;
	case -20: return RADIO_TXPOWER_TXPOWER_Neg20dBm;
	case -16: return RADIO_TXPOWER_TXPOWER_Neg16dBm;
	case -12: return RADIO_TXPOWER_TXPOWER_Neg12dBm;
	case -8:  return RADIO_TXPOWER_TXPOWER_Neg8dBm;
	case -4:  return RADIO_TXPOWER_TXPOWER_Neg4dBm;
	case -2:  return RADIO_TXPOWER_TXPOWER_Neg2dBm;
	case -1:  return RADIO_TXPOWER_TXPOWER_Neg1dBm;
	case 0:   return RADIO_TXPOWER_TXPOWER_0dBm;
	case 1:   return RADIO_TXPOWER_TXPOWER_Pos1dBm;
	case 2:   return RADIO_TXPOWER_TXPOWER_Pos2dBm;
	case 3:   return RADIO_TXPOWER_TXPOWER_Pos3dBm;
	case 4:   return RADIO_TXPOWER_TXPOWER_Pos4dBm;
	case 5:   return RADIO_TXPOWER_TXPOWER_Pos5dBm;
	case 6:   return RADIO_TXPOWER_TXPOWER_Pos6dBm;
	case 7:   return RADIO_TXPOWER_TXPOWER_Pos7dBm;
	case 8:   return RADIO_TXPOWER_TXPOWER_Pos8dBm;
	case 9:   return RADIO_TXPOWER_TXPOWER_Pos9dBm;
	case 10:  return RADIO_TXPOWER_TXPOWER_Pos10dBm;
	default:  return RADIO_TXPOWER_TXPOWER_0dBm;
	}
}

static uint16_t radio_frequency_get(uint8_t channel)
{
	return (uint16_t)(2402U + g_dtm_freq_offset + ((uint32_t)channel << 1));
}

/* ============================================================================
 * Core DTM Radio & Timer Routines (#155..#162)
 * ========================================================================== */

/* @mram 0x0E08B72C..0x0E08B730 cat=155 */
__noinline static void dtm_timer_handler(nrf_timer_event_t event_type, void *context)
{
	ARG_UNUSED(event_type);
	ARG_UNUSED(context);
}

/* @mram 0x0E08B730..0x0E08B78C cat=156 */
__noinline static void radio_reset(void)
{
	if (nrfx_gppi_channel_check(dtm_inst.ppi_radio_start)) {
		nrfx_gppi_channels_disable(BIT(dtm_inst.ppi_radio_start));
	}

	nrf_radio_shorts_set(NRF_RADIO, 0U);
	nrf_radio_event_clear(NRF_RADIO, NRF_RADIO_EVENT_DISABLED);

	nrf_radio_task_trigger(NRF_RADIO, NRF_RADIO_TASK_DISABLE);
	while (!nrf_radio_event_check(NRF_RADIO, NRF_RADIO_EVENT_DISABLED)) {
	}
	nrf_radio_event_clear(NRF_RADIO, NRF_RADIO_EVENT_DISABLED);

	irq_disable(DTM_RADIO_IRQn);
	nrf_radio_int_disable(NRF_RADIO,
			      NRF_RADIO_INT_READY_MASK |
			      NRF_RADIO_INT_ADDRESS_MASK |
			      NRF_RADIO_INT_END_MASK);

	dtm_inst.rx_pkt_count = 0U;
}

/* @mram 0x0E08B78C..0x0E08B840 cat=157 */
__noinline static void endpoints_clear(void)
{
	if (atomic_test_and_clear_bit(&dtm_inst.endpoint_state, ENDPOINT_FORK_EGU_TIMER)) {
		nrfx_gppi_fork_endpoint_clear(
			dtm_inst.ppi_radio_start,
			nrf_timer_task_address_get(dtm_inst.timer.p_reg, NRF_TIMER_TASK_START));
	}
	if (atomic_test_and_clear_bit(&dtm_inst.endpoint_state, ENDPOINT_EGU_RADIO_TX)) {
		nrfx_gppi_channel_endpoints_clear(
			dtm_inst.ppi_radio_start,
			nrf_egu_event_address_get(DTM_EGU, DTM_EGU_EVENT),
			nrf_radio_task_address_get(NRF_RADIO, NRF_RADIO_TASK_TXEN));
	}
	if (atomic_test_and_clear_bit(&dtm_inst.endpoint_state, ENDPOINT_EGU_RADIO_RX)) {
		nrfx_gppi_channel_endpoints_clear(
			dtm_inst.ppi_radio_start,
			nrf_egu_event_address_get(DTM_EGU, DTM_EGU_EVENT),
			nrf_radio_task_address_get(NRF_RADIO, NRF_RADIO_TASK_RXEN));
	}
	if (atomic_test_and_clear_bit(&dtm_inst.endpoint_state, ENDPOINT_TIMER_RADIO_TX)) {
		nrfx_gppi_channel_endpoints_clear(
			dtm_inst.ppi_radio_start,
			nrf_timer_event_address_get(dtm_inst.timer.p_reg, NRF_TIMER_EVENT_COMPARE0),
			nrf_radio_task_address_get(NRF_RADIO, NRF_RADIO_TASK_TXEN));
	}
}

/* @mram 0x0E08B840..0x0E08B8A4 cat=158 */
__noinline static void dtm_test_done(void)
{
	nrfx_timer_disable(&dtm_inst.timer);

	if (nrfx_gppi_channel_check(dtm_inst.ppi_radio_start)) {
		nrfx_gppi_channels_disable(BIT(dtm_inst.ppi_radio_start));
	}
	nrf_egu_event_clear(DTM_EGU, DTM_EGU_EVENT);
	endpoints_clear();

	nrf_timer_shorts_set(dtm_inst.timer.p_reg, 0U);
	nrf_timer_int_disable(dtm_inst.timer.p_reg, ~((uint32_t)0U));

	nrfx_timer_clear(&dtm_inst.timer);
	radio_reset();
	dtm_inst.state = STATE_IDLE;
}

static void radio_handler(const void *context);

/* @mram 0x0E08B8A4..0x0E08B968 cat=159 */
__noinline static int radio_init(void)
{
	nrf_radio_packet_conf_t packet_conf;

	if (!dtm_hw_radio_validate(dtm_inst.txpower, dtm_inst.radio_mode)) {
		printk("Incorrect settings for radio mode and TX power\n");
		return -EINVAL;
	}

	radio_reset();

	nrf_radio_txpower_set(NRF_RADIO, dbm_to_nrf_radio_txpower(dtm_inst.txpower));
	nrf_radio_mode_set(NRF_RADIO, dtm_inst.radio_mode);
	nrf_radio_fast_ramp_up_enable_set(NRF_RADIO, false);

	nrf_radio_prefix0_set(NRF_RADIO, dtm_inst.address >> 24);
	nrf_radio_base0_set(NRF_RADIO, dtm_inst.address << 8);
	nrf_radio_rxaddresses_set(NRF_RADIO, RADIO_RXADDRESSES_ADDR0_Enabled);
	nrf_radio_txaddress_set(NRF_RADIO, 0x00U);

	nrf_radio_crcinit_set(NRF_RADIO, CRC_INIT);
	nrf_radio_crc_configure(NRF_RADIO, RADIO_CRCCNF_LEN_Three,
				NRF_RADIO_CRC_ADDR_SKIP, CRC_POLY);

	memset(&packet_conf, 0, sizeof(packet_conf));
	packet_conf.s0len = PACKET_HEADER_S0_LEN;
	packet_conf.s1len = PACKET_HEADER_S1_LEN;
	packet_conf.lflen = PACKET_HEADER_LF_LEN;
	packet_conf.plen = dtm_inst.packet_hdr_plen;
	packet_conf.whiteen = false;
	packet_conf.big_endian = false;
	packet_conf.balen = PACKET_BA_LEN;
	packet_conf.statlen = PACKET_STATIC_LEN;
	packet_conf.maxlen = DTM_PAYLOAD_MAX_SIZE;

	if ((dtm_inst.radio_mode != NRF_RADIO_MODE_BLE_1MBIT) &&
	    (dtm_inst.radio_mode != NRF_RADIO_MODE_BLE_2MBIT)) {
#if defined(RADIO_PCNF0_TERMLEN_Msk)
		packet_conf.termlen = 3U;
#endif
#if defined(RADIO_PCNF0_CILEN_Msk)
		packet_conf.cilen = 2U;
#endif
	}

	nrf_radio_packet_configure(NRF_RADIO, &packet_conf);
	return 0;
}

static inline bool check_pdu(const struct dtm_pdu *pdu)
{
	uint8_t pattern;
	uint32_t pdu_packet_type = (uint32_t)(pdu->content[DTM_HEADER_OFFSET] & 0x0FU);
	uint32_t length = pdu->content[DTM_LENGTH_OFFSET];
	uint8_t header_len = (dtm_inst.cte_info.mode != DTM_CTE_MODE_OFF) ?
			     DTM_HEADER_WITH_CTE_SIZE : DTM_HEADER_SIZE;
	const uint8_t *payload = pdu->content + header_len;

	if (length > DTM_PAYLOAD_MAX_SIZE) {
		return false;
	}

	if (((dtm_inst.radio_mode == NRF_RADIO_MODE_BLE_1MBIT) ||
	     (dtm_inst.radio_mode == NRF_RADIO_MODE_BLE_2MBIT)) &&
	    (pdu_packet_type > (uint32_t)DTM_PDU_TYPE_0X55)) {
		return false;
	}

	if (dtm_hw_radio_lr_check(dtm_inst.radio_mode) &&
	    (pdu_packet_type > (uint32_t)DTM_PDU_TYPE_0XFF)) {
		return false;
	}

	switch (pdu_packet_type) {
	case DTM_PDU_TYPE_PRBS9:
		return (memcmp(payload, dtm_prbs9_content, length) == 0);
	case DTM_PDU_TYPE_0X0F:
		pattern = RFPHY_TEST_0X0F_REF_PATTERN;
		break;
	case DTM_PDU_TYPE_0X55:
		pattern = RFPHY_TEST_0X55_REF_PATTERN;
		break;
	case DTM_PDU_TYPE_PRBS15:
		return (memcmp(payload, dtm_prbs15_content, length) == 0);
	case DTM_PDU_TYPE_0XFF:
		pattern = RFPHY_TEST_0XFF_REF_PATTERN;
		break;
	case DTM_PDU_TYPE_0X00:
		pattern = RFPHY_TEST_0X00_REF_PATTERN;
		break;
	case DTM_PDU_TYPE_0XF0:
		pattern = RFPHY_TEST_0XF0_REF_PATTERN;
		break;
	case DTM_PDU_TYPE_0XAA:
		pattern = RFPHY_TEST_0XAA_REF_PATTERN;
		break;
	default:
		return false;
	}

	for (uint8_t k = 0U; k < length; k++) {
		if (pdu->content[k + 2U] != pattern) {
			return false;
		}
	}

	return true;
}

/* @mram 0x0E08BABC..0x0E08BB5C cat=161 */
__noinline void radio_prepare(bool rx)
{
	nrf_radio_frequency_set(NRF_RADIO, radio_frequency_get((uint8_t)dtm_inst.phys_ch));
	nrf_radio_packetptr_set(NRF_RADIO, dtm_inst.current_pdu);
	nrf_radio_event_clear(NRF_RADIO, NRF_RADIO_EVENT_READY);

	nrf_radio_shorts_set(NRF_RADIO,
			     DTM_RADIO_SHORT_READY_START_MASK |
			     DTM_RADIO_SHORT_END_DISABLE_MASK);

	NVIC_ClearPendingIRQ(DTM_RADIO_IRQn);
	irq_enable(DTM_RADIO_IRQn);
	nrf_radio_int_enable(NRF_RADIO,
			     NRF_RADIO_INT_READY_MASK |
			     NRF_RADIO_INT_ADDRESS_MASK |
			     NRF_RADIO_INT_END_MASK);

	if (!rx) {
		nrf_radio_txpower_set(NRF_RADIO, dbm_to_nrf_radio_txpower(dtm_inst.txpower));
	} else {
		nrf_radio_event_clear(NRF_RADIO, NRF_RADIO_EVENT_END);
		nrf_radio_task_trigger(NRF_RADIO, NRF_RADIO_TASK_RXEN);
	}
}

/* @mram 0x0E08BB5C..0x0E08BBAC cat=162 */
__noinline int clock_init(void)
{
	int err;
	int res;
	const struct device *radio_clk_dev =
		DEVICE_DT_GET_OR_NULL(DT_CLOCKS_CTLR(DT_NODELABEL(radio)));
	struct onoff_client radio_cli;

	nrf_lrcconf_poweron_force_set(NRF_LRCCONF010, NRF_LRCCONF_POWER_DOMAIN_1, true);

	sys_notify_init_spinwait(&radio_cli.notify);
	(void)nrf_clock_control_request(radio_clk_dev, NULL, &radio_cli);

	do {
		err = sys_notify_fetch_result(&radio_cli.notify, &res);
		if ((err == 0) && (res != 0)) {
			printk("Clock could not be started: %d\n", res);
			return res;
		}
	} while (err == -EAGAIN);

	return 0;
}

static inline int timer_init(void)
{
	nrfx_err_t err;
	nrfx_timer_config_t timer_cfg = {
		.frequency = NRFX_MHZ_TO_HZ(1),
		.mode = NRF_TIMER_MODE_TIMER,
		.bit_width = NRF_TIMER_BIT_WIDTH_16,
	};

	err = nrfx_timer_init(&dtm_inst.timer, &timer_cfg, dtm_timer_handler);
	if (err != NRFX_SUCCESS) {
		printk("nrfx_timer_init failed with: %d\n", err);
		return -EAGAIN;
	}

	IRQ_CONNECT(TIMER020_IRQn, 3, nrfx_timer_020_irq_handler, NULL, 0);

	return 0;
}

static inline int gppi_init(void)
{
	nrfx_err_t err;

	err = nrfx_gppi_channel_alloc(&dtm_inst.ppi_radio_start);
	if (err != NRFX_SUCCESS) {
		printk("nrfx_gppi_channel_alloc failed with: %d\n", err);
		return -EAGAIN;
	}

	return 0;
}

/* @mram 0x0E08BBAC..0x0E08BD94 cat=162 */
DTM_NOIPA int dtm_init(dtm_iq_report_callback_t callback)
{
	int err;

	err = clock_init();
	if (err != 0) {
		return err;
	}

	/* HMPAN-102 workaround */
	*(volatile uint32_t *)0x5302C7E4U =
		((*(volatile uint32_t *)0x5302C7E4U) & 0xFF000FFFU) | 0x0012C000U;

	/* HMPAN-18 trim loading from FICR */
	if (*(volatile uint32_t *)0x0FFFE458U != TRIM_VALUE_EMPTY) {
		*(volatile uint32_t *)0x5302C734U = *(volatile uint32_t *)0x0FFFE458U;
	}
	if (*(volatile uint32_t *)0x0FFFE45CU != TRIM_VALUE_EMPTY) {
		*(volatile uint32_t *)0x5302C738U = *(volatile uint32_t *)0x0FFFE45CU;
	}
	if (*(volatile uint32_t *)0x0FFFE460U != TRIM_VALUE_EMPTY) {
		*(volatile uint32_t *)0x5302C73CU = *(volatile uint32_t *)0x0FFFE460U;
	}
	if (*(volatile uint32_t *)0x0FFFE464U != TRIM_VALUE_EMPTY) {
		*(volatile uint32_t *)0x5302C740U = *(volatile uint32_t *)0x0FFFE464U;
	}
	if (*(volatile uint32_t *)0x0FFFE468U != TRIM_VALUE_EMPTY) {
		*(volatile uint32_t *)0x5302C74CU = *(volatile uint32_t *)0x0FFFE468U;
	}
	if (*(volatile uint32_t *)0x0FFFE46CU != TRIM_VALUE_EMPTY) {
		*(volatile uint32_t *)0x5302C7D8U = *(volatile uint32_t *)0x0FFFE46CU;
	}
	if (*(volatile uint32_t *)0x0FFFE470U != TRIM_VALUE_EMPTY) {
		*(volatile uint32_t *)0x5302C840U = *(volatile uint32_t *)0x0FFFE470U;
	}
	if (*(volatile uint32_t *)0x0FFFE474U != TRIM_VALUE_EMPTY) {
		*(volatile uint32_t *)0x5302C844U = *(volatile uint32_t *)0x0FFFE474U;
	}
	if (*(volatile uint32_t *)0x0FFFE478U != TRIM_VALUE_EMPTY) {
		*(volatile uint32_t *)0x5302C848U = *(volatile uint32_t *)0x0FFFE478U;
	}
	if (*(volatile uint32_t *)0x0FFFE47CU != TRIM_VALUE_EMPTY) {
		*(volatile uint32_t *)0x5302C84CU = *(volatile uint32_t *)0x0FFFE47CU;
	}

	/* HMPAN-103 workaround */
	if ((*(volatile uint32_t *)0x5302C8A0U == 0x80000000U) ||
	    (*(volatile uint32_t *)0x5302C8A0U == 0x0058120EU)) {
		*(volatile uint32_t *)0x5302C8A0U = 0x0058090EU;
	}
	*(volatile uint32_t *)0x5302C8A4U = 0x00F8AA5FU;
	*(volatile uint32_t *)0x5302C7ACU = 0x8672827AU;
	*(volatile uint32_t *)0x5302C7B0U = 0x7E768672U;
	*(volatile uint32_t *)0x5302C7B4U = 0x0406007EU;

	err = timer_init();
	if (err) {
		return err;
	}

	err = gppi_init();
	if (err) {
		return err;
	}

	z_arm_irq_priority_set(DTM_RADIO_IRQn, 2, 0);
	irq_connect_dynamic(DTM_RADIO_IRQn, 2, radio_handler, NULL, 0);
	irq_enable(DTM_RADIO_IRQn);

	err = radio_init();
	if (err != 0) {
		return err;
	}

	dtm_inst.state = STATE_IDLE;
	dtm_inst.packet_len = 0U;
	dtm_inst.cte_info.iq_rep_cb = callback;
	return 0;
}

/* ============================================================================
 * Public DTM Setup & Test Control API (#163..#175)
 * ========================================================================== */

/* @mram 0x0E08BD94..0x0E08BD98 cat=163 */
DTM_NOIPA void dtm_setup_prepare(void)
{
	dtm_test_done();
}

/* @mram 0x0E08BD98..0x0E08BDBC cat=164 */
DTM_NOIPA int dtm_setup_reset(void)
{
	dtm_inst.packet_len = 0U;
	dtm_inst.radio_mode = NRF_RADIO_MODE_BLE_1MBIT;
	dtm_inst.packet_hdr_plen = NRF_RADIO_PREAMBLE_LENGTH_8BIT;
	g_dtm_freq_offset = 0U;

	return radio_init();
}

/* @mram 0x0E08BDBC..0x0E08BE3C cat=165 */
DTM_NOIPA int dtm_setup_set_phy(enum dtm_phy_ext phy)
{
	switch (phy) {
	case DTM_PHY_1M:
		dtm_inst.radio_mode = NRF_RADIO_MODE_BLE_1MBIT;
		dtm_inst.packet_hdr_plen = NRF_RADIO_PREAMBLE_LENGTH_8BIT;
		break;
	case DTM_PHY_2M:
		dtm_inst.radio_mode = NRF_RADIO_MODE_BLE_2MBIT;
		dtm_inst.packet_hdr_plen = NRF_RADIO_PREAMBLE_LENGTH_16BIT;
		break;
	case DTM_PHY_CODED_S8:
		dtm_inst.radio_mode = NRF_RADIO_MODE_BLE_LR125KBIT;
		dtm_inst.packet_hdr_plen = NRF_RADIO_PREAMBLE_LENGTH_LONG_RANGE;
		break;
	case DTM_PHY_CODED_S2:
		dtm_inst.radio_mode = NRF_RADIO_MODE_BLE_LR500KBIT;
		dtm_inst.packet_hdr_plen = NRF_RADIO_PREAMBLE_LENGTH_LONG_RANGE;
		break;
	case DTM_PHY_NRF_4M_BT_0_6:
		dtm_inst.radio_mode = NRF_RADIO_MODE_NRF_4MBIT_BT_0_6;
		dtm_inst.packet_hdr_plen = NRF_RADIO_PREAMBLE_LENGTH_16BIT;
		break;
	case DTM_PHY_NRF_4M_BT_0_4:
		dtm_inst.radio_mode = NRF_RADIO_MODE_NRF_4MBIT_BT_0_4;
		dtm_inst.packet_hdr_plen = NRF_RADIO_PREAMBLE_LENGTH_16BIT;
		break;
	default:
		return -EINVAL;
	}

	return radio_init();
}

/* @mram 0x0E08BE3C..0x0E08BE48 cat=166 */
DTM_NOIPA int dtm_setup_set_modulation(enum dtm_modulation modulation)
{
	if (modulation != DTM_MODULATION_STANDARD) {
		return -ENOTSUP;
	}
	return 0;
}

/* @mram 0x0E08BE48..0x0E08BE60 cat=167 */
DTM_NOIPA struct dtm_supp_features dtm_setup_read_features(void)
{
	return supported_features;
}

/* @mram 0x0E08BE60..0x0E08BE90 cat=168 */
DTM_NOIPA int dtm_setup_read_max_supported_value(enum dtm_max_supported parameter,
						  uint16_t *max_val)
{
	if (max_val == NULL) {
		return -EINVAL;
	}

	switch (parameter) {
	case DTM_MAX_SUPPORTED_TX_OCTETS:
		*max_val = NRF_MAX_PAYLOAD_OCTETS;
		break;
	case DTM_MAX_SUPPORTED_TX_TIME:
		*max_val = NRF_MAX_RX_TX_TIME;
		break;
	case DTM_MAX_SUPPORTED_RX_OCTETS:
		*max_val = NRF_MAX_PAYLOAD_OCTETS;
		break;
	case DTM_MAX_SUPPORTED_RX_TIME:
		*max_val = NRF_MAX_RX_TX_TIME;
		break;
	case DTM_MAX_SUPPORTED_CTE_LENGTH:
		return -ENOTSUP;
	default:
		return -EINVAL;
	}

	return 0;
}

/* @mram 0x0E08BE90..0x0E08BE9C cat=169 */
DTM_NOIPA int dtm_setup_set_cte_mode(enum dtm_cte_type type, uint8_t time)
{
	ARG_UNUSED(time);

	if (type != DTM_CTE_TYPE_NONE) {
		return -ENOTSUP;
	}
	return 0;
}

/* @mram 0x0E08BE9C..0x0E08BEA4 cat=170 */
DTM_NOIPA int dtm_setup_set_cte_slot(enum dtm_cte_slot_duration slot)
{
	ARG_UNUSED(slot);
	return -ENOTSUP;
}

/* @mram 0x0E08BEA4..0x0E08BEAC cat=171 */
DTM_NOIPA int dtm_setup_set_antenna_params(uint8_t count, uint8_t *pattern,
					    uint8_t pattern_len)
{
	ARG_UNUSED(count);
	ARG_UNUSED(pattern);
	ARG_UNUSED(pattern_len);
	return -ENOTSUP;
}

static inline int8_t dtm_radio_min_power_get(uint16_t frequency)
{
	ARG_UNUSED(frequency);

	return dtm_hw_radio_min_power_get();
}

static inline int8_t dtm_radio_max_power_get(uint16_t frequency)
{
	ARG_UNUSED(frequency);

	return dtm_hw_radio_max_power_get();
}

static inline int8_t dtm_radio_nearest_power_get(int8_t tx_power, uint16_t frequency)
{
	int8_t output_power = INT8_MAX;
	const size_t size = dtm_hw_radio_power_array_size_get();
	const int8_t *power = dtm_hw_radio_power_array_get();

	ARG_UNUSED(frequency);

	for (size_t i = 1; i < size; i++) {
		if (((int8_t) power[i]) > tx_power) {
			int8_t diff = abs((int8_t) power[i] - tx_power);

			if (diff < abs((int8_t) power[i - 1] - tx_power)) {
				output_power = power[i];
			} else {
				output_power = power[i - 1];
			}

			break;
		}
	}

	return output_power;
}

/* @mram 0x0E08BEAC..0x0E08BF68 cat=172 */
DTM_NOIPA struct dtm_tx_power dtm_setup_set_transmit_power(enum dtm_tx_power_request power,
							    int8_t val, uint8_t channel)
{
	uint16_t frequency = radio_frequency_get(channel);
	const int8_t tx_power_min = dtm_radio_min_power_get(frequency);
	const int8_t tx_power_max = dtm_radio_max_power_get(frequency);
	struct dtm_tx_power tmp = {
		.power = 0,
		.min = false,
		.max = false,
	};

	switch (power) {
	case DTM_TX_POWER_REQUEST_MIN:
		dtm_inst.txpower = tx_power_min;
		break;

	case DTM_TX_POWER_REQUEST_MAX:
		dtm_inst.txpower = tx_power_max;
		break;

	case DTM_TX_POWER_REQUEST_VAL:
		if (val <= tx_power_min) {
			dtm_inst.txpower = tx_power_min;
		} else if (val >= tx_power_max) {
			dtm_inst.txpower = tx_power_max;
		} else {
			dtm_inst.txpower = dtm_radio_nearest_power_get(val, frequency);
		}
		break;

	default:
		return tmp;
	}

	if (dtm_inst.txpower == tx_power_min) {
		tmp.min = true;
	} else if (dtm_inst.txpower == tx_power_max) {
		tmp.max = true;
	}

	tmp.power = dtm_inst.txpower;

	return tmp;
}

/* @mram 0x0E08BF68..0x0E08BFD8 cat=173 */
DTM_NOIPA int dtm_test_receive(uint8_t channel)
{
	if (channel > PHYS_CH_MAX) {
		if (channel == 0x3FU) {
			dtm_inst.current_pdu = dtm_inst.pdu;
			dtm_inst.phys_ch = g_dtm_last_rx_ch;
			dtm_inst.rx_pkt_count = 0U;
			g_dtm_freq_offset++;
		} else {
			return -EINVAL;
		}
	} else {
		dtm_inst.current_pdu = dtm_inst.pdu;
		dtm_inst.phys_ch = channel;
		dtm_inst.rx_pkt_count = 0U;
		g_dtm_last_rx_ch = channel;
	}

	memset(&dtm_inst.pdu, 0, sizeof(dtm_inst.pdu));
	radio_prepare(true);
	dtm_inst.state = STATE_RECEIVER_TEST;
	return 0;
}

static inline uint32_t dtm_packet_interval_calculate(uint32_t test_payload_length,
						     nrf_radio_mode_t mode)
{
	uint32_t test_packet_length;
	uint32_t overhead_bits = 0U;
	uint32_t i = 0U;
	uint32_t timeout = 0U;

	if (mode == NRF_RADIO_MODE_BLE_2MBIT) {
		overhead_bits = 88U;
	} else if (mode == NRF_RADIO_MODE_BLE_1MBIT) {
		overhead_bits = 80U;
	} else if (mode == NRF_RADIO_MODE_BLE_LR125KBIT) {
		overhead_bits = 720U;
	} else if (mode == NRF_RADIO_MODE_BLE_LR500KBIT) {
		overhead_bits = 462U;
	}

	test_packet_length = test_payload_length * 8U;

	if (mode == NRF_RADIO_MODE_BLE_LR125KBIT) {
		test_packet_length *= 8U;
	}
	if (mode == NRF_RADIO_MODE_BLE_LR500KBIT) {
		test_packet_length *= 2U;
	}

	test_packet_length += overhead_bits;
	if (mode == NRF_RADIO_MODE_BLE_2MBIT) {
		test_packet_length /= 2U;
	}

	if (dtm_inst.cte_info.mode != DTM_CTE_MODE_OFF) {
		test_packet_length += (uint32_t)mode;
		test_packet_length += (uint32_t)dtm_inst.cte_info.time * 8U;
	}

	do {
		i++;
		timeout = i * 625U;
	} while ((test_packet_length + 249U) > timeout);

	return timeout;
}

static inline bool dtm_set_txpower(uint32_t new_tx_power)
{
	int8_t new_power8 = (int8_t)(new_tx_power & 0xFFU);

	new_power8 = (new_power8 & 0x30) != 0 ?
		     (new_power8 | 0xC0) : new_power8;

	if (dtm_inst.state > STATE_IDLE) {
		return false;
	}

	if (!dtm_hw_radio_validate(new_power8, dtm_inst.radio_mode)) {
		return false;
	}

	dtm_inst.txpower = new_power8;

	return true;
}

static inline int dtm_vendor_specific_pkt(uint32_t vendor_cmd, uint32_t vendor_option)
{
	switch (vendor_cmd) {
	case CARRIER_TEST:
	case CARRIER_TEST_STUDIO:
		radio_prepare(false);
		nrf_radio_fast_ramp_up_enable_set(NRF_RADIO, false);
		nrf_radio_shorts_set(NRF_RADIO, NRF_RADIO_SHORT_READY_START_MASK);
		nrf_radio_task_trigger(NRF_RADIO, NRF_RADIO_TASK_TXEN);
		dtm_inst.state = STATE_CARRIER_TEST;
		break;

	case SET_TX_POWER:
		if (!dtm_set_txpower(vendor_option)) {
			return -EINVAL;
		}
		break;

	default:
		return -EINVAL;
	}

	return 0;
}

static inline void radio_ppi_configure(bool rx, uint32_t timer_short_mask)
{
	nrfx_gppi_channel_endpoints_setup(
		dtm_inst.ppi_radio_start,
		nrf_egu_event_address_get(DTM_EGU, DTM_EGU_EVENT),
		nrf_radio_task_address_get(NRF_RADIO,
					   rx ? NRF_RADIO_TASK_RXEN : NRF_RADIO_TASK_TXEN));
	atomic_set_bit(&dtm_inst.endpoint_state,
		       (rx ? ENDPOINT_EGU_RADIO_RX : ENDPOINT_EGU_RADIO_TX));

	nrfx_gppi_fork_endpoint_setup(
		dtm_inst.ppi_radio_start,
		nrf_timer_task_address_get(dtm_inst.timer.p_reg, NRF_TIMER_TASK_START));
	atomic_set_bit(&dtm_inst.endpoint_state, ENDPOINT_FORK_EGU_TIMER);

	nrfx_gppi_channels_enable(BIT(dtm_inst.ppi_radio_start));

	if (timer_short_mask) {
		nrf_timer_shorts_set(dtm_inst.timer.p_reg, timer_short_mask);
	}
}

static inline void radio_tx_ppi_reconfigure(void)
{
	if (nrfx_gppi_channel_check(dtm_inst.ppi_radio_start)) {
		nrfx_gppi_channels_disable(BIT(dtm_inst.ppi_radio_start));
	}

	endpoints_clear();

	nrfx_gppi_channel_endpoints_setup(
		dtm_inst.ppi_radio_start,
		nrf_timer_event_address_get(dtm_inst.timer.p_reg, NRF_TIMER_EVENT_COMPARE0),
		nrf_radio_task_address_get(NRF_RADIO, NRF_RADIO_TASK_TXEN));
	atomic_set_bit(&dtm_inst.endpoint_state, ENDPOINT_TIMER_RADIO_TX);
	nrfx_gppi_channels_enable(BIT(dtm_inst.ppi_radio_start));
}

/* @mram 0x0E08BFD8..0x0E08C33C cat=174 */
DTM_NOIPA int dtm_test_transmit(uint8_t channel, uint8_t length, enum dtm_packet pkt)
{
	uint8_t header_len;

	if (dtm_inst.state != STATE_IDLE) {
		return -EBUSY;
	}

	if (pkt == DTM_PACKET_FF_OR_VENDOR) {
		if (dtm_inst.radio_mode == NRF_RADIO_MODE_BLE_1MBIT ||
		    dtm_inst.radio_mode == NRF_RADIO_MODE_BLE_2MBIT ||
		    dtm_inst.radio_mode == NRF_RADIO_MODE_NRF_4MBIT_BT_0_6 ||
		    dtm_inst.radio_mode == NRF_RADIO_MODE_NRF_4MBIT_BT_0_4) {
			pkt = DTM_PACKET_VENDOR;
		} else {
			pkt = DTM_PACKET_FF;
		}
	}

	dtm_inst.packet_type = pkt;
	dtm_inst.packet_len = length;
	dtm_inst.phys_ch = channel;
	dtm_inst.current_pdu = dtm_inst.pdu;

	if (channel != 0x3FU) {
		g_dtm_last_tx_pkt = pkt;
		g_dtm_last_tx_ch = channel;
		g_dtm_last_tx_len = length;
	}
	if ((pkt != DTM_PACKET_VENDOR || channel == 0x3FU) && dtm_inst.phys_ch > PHYS_CH_MAX) {
		if (channel == 0x3FU) {
			dtm_inst.packet_type = g_dtm_last_tx_pkt;
			dtm_inst.phys_ch = g_dtm_last_tx_ch;
			dtm_inst.packet_len = g_dtm_last_tx_len;
			g_dtm_freq_offset++;
		} else {
			return -EINVAL;
		}
	}

	dtm_inst.rx_pkt_count = 0U;
	header_len = (dtm_inst.cte_info.mode != DTM_CTE_MODE_OFF) ?
		     DTM_HEADER_WITH_CTE_SIZE : DTM_HEADER_SIZE;
	dtm_inst.current_pdu->content[DTM_LENGTH_OFFSET] = (uint8_t)dtm_inst.packet_len;

	switch (dtm_inst.packet_type) {
	case DTM_PACKET_PRBS9:
		dtm_inst.current_pdu->content[DTM_HEADER_OFFSET] = DTM_PDU_TYPE_PRBS9;
		memcpy(dtm_inst.current_pdu->content + header_len,
		       dtm_prbs9_content, dtm_inst.packet_len);
		break;

	case DTM_PACKET_0F:
		dtm_inst.current_pdu->content[DTM_HEADER_OFFSET] = DTM_PDU_TYPE_0X0F;
		memset(dtm_inst.current_pdu->content + header_len,
		       RFPHY_TEST_0X0F_REF_PATTERN, dtm_inst.packet_len);
		break;

	case DTM_PACKET_55:
		dtm_inst.current_pdu->content[DTM_HEADER_OFFSET] = DTM_PDU_TYPE_0X55;
		memset(dtm_inst.current_pdu->content + header_len,
		       RFPHY_TEST_0X55_REF_PATTERN, dtm_inst.packet_len);
		break;

	case DTM_PACKET_PRBS15:
		dtm_inst.current_pdu->content[DTM_HEADER_OFFSET] = DTM_PDU_TYPE_PRBS15;
		memcpy(dtm_inst.current_pdu->content + header_len,
		       dtm_prbs15_content, dtm_inst.packet_len);
		break;

	case DTM_PACKET_FF:
		dtm_inst.current_pdu->content[DTM_HEADER_OFFSET] = DTM_PDU_TYPE_0XFF;
		memset(dtm_inst.current_pdu->content + header_len,
		       RFPHY_TEST_0XFF_REF_PATTERN, dtm_inst.packet_len);
		break;

	case DTM_PACKET_00:
		dtm_inst.current_pdu->content[DTM_HEADER_OFFSET] = DTM_PDU_TYPE_0X00;
		memset(dtm_inst.current_pdu->content + header_len,
		       RFPHY_TEST_0X00_REF_PATTERN, dtm_inst.packet_len);
		break;

	case DTM_PACKET_F0:
		dtm_inst.current_pdu->content[DTM_HEADER_OFFSET] = DTM_PDU_TYPE_0XF0;
		memset(dtm_inst.current_pdu->content + header_len,
		       RFPHY_TEST_0XF0_REF_PATTERN, dtm_inst.packet_len);
		break;

	case DTM_PACKET_AA:
		dtm_inst.current_pdu->content[DTM_HEADER_OFFSET] = DTM_PDU_TYPE_0XAA;
		memset(dtm_inst.current_pdu->content + header_len,
		       RFPHY_TEST_0XAA_REF_PATTERN, dtm_inst.packet_len);
		break;

	case DTM_PACKET_VENDOR:
		return dtm_vendor_specific_pkt(length, channel);

	default:
		return -EINVAL;
	}

	if (dtm_inst.cte_info.mode != DTM_CTE_MODE_OFF) {
		dtm_inst.current_pdu->content[DTM_HEADER_OFFSET] |= DTM_PKT_CP_BIT;
		dtm_inst.current_pdu->content[DTM_HEADER_CTEINFO_OFFSET] = dtm_inst.cte_info.info;
	}

	radio_prepare(false);

	nrfx_timer_extended_compare(&dtm_inst.timer, NRF_TIMER_CC_CHANNEL0,
				    dtm_packet_interval_calculate(dtm_inst.packet_len,
								  dtm_inst.radio_mode),
				    NRF_TIMER_SHORT_COMPARE0_CLEAR_MASK, false);

	radio_ppi_configure(false, 0);

	unsigned int key = irq_lock();

	nrf_egu_event_clear(DTM_EGU, DTM_EGU_EVENT);
	nrf_egu_task_trigger(DTM_EGU, DTM_EGU_TASK);

	radio_tx_ppi_reconfigure();

	irq_unlock(key);

	dtm_inst.state = STATE_TRANSMITTER_TEST;
	return 0;
}

/* @mram 0x0E08C33C..0x0E08C358 cat=175 */
DTM_NOIPA int dtm_test_end(uint16_t *pack_cnt)
{
	if (pack_cnt == NULL) {
		return -EINVAL;
	}

	*pack_cnt = dtm_inst.rx_pkt_count;
	dtm_test_done();
	return 0;
}

/* @mram 0x0E08B968..0x0E08BABC cat=160 */
__noinline static void radio_handler(const void *context)
{
	ARG_UNUSED(context);

	if (nrf_radio_event_check(NRF_RADIO, NRF_RADIO_EVENT_ADDRESS)) {
		nrf_radio_event_clear(NRF_RADIO, NRF_RADIO_EVENT_ADDRESS);
	}

	if (nrf_radio_event_check(NRF_RADIO, NRF_RADIO_EVENT_END)) {
		nrf_radio_event_clear(NRF_RADIO, NRF_RADIO_EVENT_END);
		NVIC_ClearPendingIRQ(DTM_RADIO_IRQn);

		if (dtm_inst.state == STATE_RECEIVER_TEST) {
			struct dtm_pdu *received_pdu = dtm_inst.current_pdu;
			uint32_t next_idx = (dtm_inst.current_pdu == dtm_inst.pdu) ? 1U : 0U;

			dtm_inst.current_pdu = &dtm_inst.pdu[next_idx];
			nrf_radio_packetptr_set(NRF_RADIO, dtm_inst.current_pdu);
			nrf_radio_task_trigger(NRF_RADIO, NRF_RADIO_TASK_RXEN);

			if (nrf_radio_crc_status_check(NRF_RADIO) &&
			    check_pdu(received_pdu)) {
				dtm_inst.rx_pkt_count++;
			}

			memset(received_pdu, 0, DTM_PDU_MAX_MEMORY_SIZE);
		}
	}

	if (nrf_radio_event_check(NRF_RADIO, NRF_RADIO_EVENT_READY)) {
		nrf_radio_event_clear(NRF_RADIO, NRF_RADIO_EVENT_READY);
	}

	ISR_DIRECT_PM();
}

#else /* !CONFIG_P723_FACTORY_DTM */

int dtm_init_default(void)
{
	return -ENOTSUP;
}

uint16_t dtm_tr_process_command(uint16_t cmd)
{
	ARG_UNUSED(cmd);
	return 0x0001U;
}

#endif /* CONFIG_P723_FACTORY_DTM */

