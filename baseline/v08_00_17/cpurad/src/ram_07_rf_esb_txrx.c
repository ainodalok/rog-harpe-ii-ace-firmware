/*
 * ASUS ROG Harpe II Ace (P723) — Nordic nRF54H20 (cpurad)
 * TU ram_07: 2.4 GHz 8K SpeedNova RF TX/RX Engine & TIMER022 Sync
 * (0x23008D64..0x2300983C, 12 functions)
 */

#include <errno.h>
#include <string.h>
#include "p723_unified.h"

/* ============================================================================
 * Constant Tables (.data1 @ 0x2300EC00 & .rodata @ 0x0E0B210C)
 * ============================================================================ */

/* 18x4 adaptive frequency-hopping channel sets: [3, 5+2k, 41+2k, 80] */
const uint8_t g_rf_channel_sets[18][4] = {
	{ 0x03U, 0x05U, 0x29U, 0x50U },
	{ 0x03U, 0x07U, 0x2BU, 0x50U },
	{ 0x03U, 0x09U, 0x2DU, 0x50U },
	{ 0x03U, 0x0BU, 0x2FU, 0x50U },
	{ 0x03U, 0x0DU, 0x31U, 0x50U },
	{ 0x03U, 0x0FU, 0x33U, 0x50U },
	{ 0x03U, 0x11U, 0x35U, 0x50U },
	{ 0x03U, 0x13U, 0x37U, 0x50U },
	{ 0x03U, 0x15U, 0x39U, 0x50U },
	{ 0x03U, 0x17U, 0x3BU, 0x50U },
	{ 0x03U, 0x19U, 0x3DU, 0x50U },
	{ 0x03U, 0x1BU, 0x3FU, 0x50U },
	{ 0x03U, 0x1DU, 0x41U, 0x50U },
	{ 0x03U, 0x1FU, 0x43U, 0x50U },
	{ 0x03U, 0x21U, 0x45U, 0x50U },
	{ 0x03U, 0x23U, 0x47U, 0x50U },
	{ 0x03U, 0x25U, 0x49U, 0x50U },
	{ 0x03U, 0x27U, 0x4BU, 0x50U },
};

/* Adaptive RF keepalive pacing tables (@ 0x2300EC48 & 0x2300EC54) */
static const uint32_t g_rf_idle_intervals[3] = { 1U, 10U, 100U };
static const uint32_t g_rf_idle_timeouts[2]  = { 250U, 1000U };

/* Default ESB configuration template (@ 0x0E0B210C, 20 B) */
static const struct esb_config __attribute__((section(".rodata"))) g_esb_default_cfg = {
	.protocol           = ESB_PROTOCOL_ESB_DPL,
	.mode               = ESB_MODE_PTX,
	.event_handler      = NULL,
	.bitrate            = ESB_BITRATE_2MBPS_BLE,
	.crc                = ESB_CRC_24BIT,
	.tx_output_power    = (enum esb_tx_power)0,
	.retransmit_delay   = 85U,
	.retransmit_count   = 2U,
	.tx_mode            = ESB_TXMODE_AUTO,
	.payload_length     = 32U,
	.selective_auto_ack = false,
	.use_fast_ramp_up   = true,
};

/* Initialized (.data) RF state (0x2300F9D8, 0x230109E2) */
uint32_t g_rf_ch_hop_limit = 4U;                /* 0x2300F9D8 */
uint8_t  g_rf_tx_ok_flag = 1U;                  /* 0x230109E2 */

/* Zero-initialized (.bss) RF state (LIFO order -> 0x23018AB4..0x23018BC6, 0x2301D8A7..B0) */
struct p723_rf_idle_ctx g_rf_idle_ctx;          /* 0x23013100 */
static struct esb_payload g_esb_rx_payload;     /* 0x23018B6C */
struct esb_payload g_esb_tx_payload;            /* 0x23018B10 */
struct p723_rf_pair_cfg g_rf_pair_cfg;          /* 0x23018AE0 */
uint32_t g_rf_poll_shift;                       /* 0x23018ADC */
uint32_t g_rf_sync_fail_cnt;                    /* 0x23018AD8 */
uint32_t g_rf_sync_wait_cnt;                    /* 0x23018AD4 */
uint32_t g_rf_link_timer_ms;                    /* 0x23018AD0 */
uint32_t g_rf_ch_sub_idx;                       /* 0x23018ACC */
uint32_t g_rf_dc_ms;                            /* 0x23018AC8 */
uint32_t g_rf_ch_hop_reset;                     /* 0x23018AC4 */
uint32_t g_rf_fail_cnt;                         /* 0x23018AC0 */
uint32_t g_rf_fail_limit;                       /* 0x23018ABC */
uint32_t g_rf_ch_set_idx;                       /* 0x23018AB8 */
uint32_t g_rf_tx_busy;                          /* 0x23018AB4 */

uint8_t  g_rf_esb_ready;                        /* 0x2301D8B0 */
uint8_t  g_timer022_running;                    /* 0x2301D8AF */
uint8_t  g_rf_sync_tx_pending;                  /* 0x2301D8AE */
uint8_t  g_rf_connected;                        /* 0x2301D8AD */
uint8_t  g_rf_sync_ready;                       /* 0x2301D8AC */
uint8_t  g_rf_sync_locked;                      /* 0x2301D8AB */
uint8_t  g_rf_ka_ack;                           /* 0x2301D8AA */
uint8_t  g_rf_sleep_flag;                       /* 0x2301D8A9 */
uint8_t  g_rf_idle_paused;                      /* 0x2301D8A8 */
uint8_t  g_rf_prev_btn;                         /* 0x2301D8A7 */

/* ============================================================================
 * 2.4 GHz SpeedNova RF & TIMER022 Sync (0x23008D64..0x2300983C)
 * ============================================================================ */

/* 0x23008D64 */
void timer022_rf_sync_init(void)
{
	IRQ_DIRECT_CONNECT(P723_TIMER022_IRQn, 3, timer022_direct_isr, 0);
	NVIC_ClearPendingIRQ((IRQn_Type)P723_TIMER022_IRQn);
	arch_irq_enable(P723_TIMER022_IRQn);

	P723_TIMER022->MODE &= ~3UL;
	P723_TIMER022->BITMODE &= ~3UL;
	P723_TIMER022->PRESCALER = 5U; /* 32 MHz / 2^5 = 1 MHz */
	P723_TIMER022->SHORTS = 1UL;   /* COMPARE0_CLEAR */
	P723_TIMER022->INTENSET = (1UL << 16);
	P723_TIMER022->EVENTS_COMPARE[0] = 0U;
	(void)P723_TIMER022->EVENTS_COMPARE[0];
	P723_TIMER022->TASKS_CLEAR = 1U;
}

/* 0x23008DC4 */
void timer022_rf_sync_start(uint32_t cc_us)
{
	P723_TIMER022->CC[0] = cc_us;
	P723_TIMER022->TASKS_START = 1U;
	g_timer022_running = 1U;
}

/* 0x23008DDC */
void timer022_rf_sync_stop(void)
{
	P723_TIMER022->TASKS_STOP = 1U;
	P723_TIMER022->EVENTS_COMPARE[0] = 0U;
	(void)P723_TIMER022->EVENTS_COMPARE[0];
	g_timer022_running = 0U;
}

/* Bitfield view of compressed SpeedNova pipe-3 header bytes (data[0..1]) */
typedef union {
	uint8_t raw;
	struct {
		uint8_t pkt_type : 2;
		uint8_t rsv2     : 1;
		uint8_t has_ts   : 1;
		uint8_t has_whl  : 1;
		uint8_t rsv5     : 1;
		uint8_t has_btn  : 1;
		uint8_t has_hid  : 1;
	} active;
	struct {
		uint8_t pkt_type : 2;
		uint8_t rsv2     : 1;
		uint8_t stage    : 5;
	} idle;
} p723_rf_hdr0_t;

typedef union {
	uint8_t raw;
	struct {
		uint8_t has_xy : 1;
		uint8_t len    : 5;
		uint8_t rsv    : 2;
	} b;
} p723_rf_hdr1_t;

/* 0x23008DFC */
typedef struct {
	int16_t dx;
	int16_t dy;
	uint8_t buttons;
	uint8_t flags_wheel;
	uint8_t rsv[2];
	uint8_t extra[32];
} p723_rf_in_aligned_t;

extern bool p723_is_8k_b(void) __asm__("main_sub_23003e34");

int rf_24g_encode_tx(const struct p723_rf_input_pkt *pkt_in, uint8_t pkt_len,
		     uint32_t trigger_sync)
{
	if (g_rf_esb_ready == 0U) {
		return 0;
	}
	__asm__("" : "+r"(pkt_in));
	uint32_t len_raw = pkt_len;
	__asm__("" : "+r"(len_raw));
	if (esb_tx_full()) {
		return -ENOMEM;
	}

	const uint8_t *raw_pkt = (const uint8_t *)pkt_in;
	const p723_rf_in_aligned_t *pkt = (const p723_rf_in_aligned_t *)(const void *)raw_pkt;

	g_esb_tx_payload.pipe = 3U;
	uint8_t *dst = g_esb_tx_payload.data;
	p723_rf_hdr0_t *h0 = (p723_rf_hdr0_t *)&dst[0];
	p723_rf_hdr1_t *h1 = (p723_rf_hdr1_t *)&dst[1];

	uint32_t extra_off = ((int8_t)pkt->flags_wheel >= 0) ? 8U : 10U;
	h0->raw = 0U;
	h1->raw = 0U;
	uint32_t pos = 2U;

	if ((int8_t)pkt->flags_wheel < 0) {
		h0->active.has_ts = 1U;
		if ((g_conn_mode & P723_CONN_RF24G) != 0U) {
			dst[2] = 0U;
			dst[3] = 0U;
		} else {
			dst[2] = ((const volatile uint8_t *)pkt)[8];
			dst[3] = ((const volatile uint8_t *)pkt)[9];
		}
		pos = 4U;
	}

	if ((pkt->flags_wheel & 0x3FU) != 0U) {
		h0->active.has_whl = 1U;
		dst[pos++] = (uint8_t)((int8_t)(pkt->flags_wheel << 2) >> 2);
	}

	if (g_rf_prev_btn != pkt->buttons) {
		h0->active.pkt_type = 1U;
		if (pkt->buttons != 0U) {
			h0->active.has_btn = 1U;
			dst[pos++] = pkt->buttons;
		}
		g_rf_prev_btn = pkt->buttons;
	} else if (pkt->buttons != 0U) {
		if (h0->raw != 0U ||
		    (int16_t)(pkt->dx | pkt->dy) != 0 ||
		    (uint8_t)len_raw > extra_off) {
			h0->active.has_btn = 1U;
			dst[pos++] = pkt->buttons;
		}
	}

	if ((int16_t)(pkt->dx | pkt->dy) != 0) {
		h1->b.has_xy = 1U;
		memcpy(&dst[pos], &pkt->dx, 4U);
		pos += 4U;
	}

	if (__builtin_expect_with_probability((pkt->flags_wheel & 0x40U) != 0U, 1, 0.499)) {
		h0->active.has_hid = 1U;
		uint8_t rid = raw_pkt[extra_off];

		switch (rid) {
		case 0xD0U: {
			dst[pos] = rid;
			dst[pos + 1U] = raw_pkt[extra_off + 1U];
			uint32_t base_out = pos + 2U;
			uint32_t out_pos = base_out;
			uint32_t key_cnt = 0U;
			const uint8_t *bm = &raw_pkt[extra_off + 1U];

			for (uint8_t bit_end = 8U; bit_end != 0xA0U; bit_end = (uint8_t)(bit_end + 8U)) {
				bm++;
				if (*bm != 0U) {
					uint8_t bit = (uint8_t)(bit_end - 8U);
					uint32_t mask = 1U;
					do {
						if ((*bm & mask) != 0U) {
							key_cnt++;
							if (key_cnt > 18U) {
								break;
							}
							dst[out_pos++] = bit;
						}
						bit++;
						mask <<= 1;
					} while (bit != bit_end);
				}
			}

			__asm__("" : "+l"(pos));
			if (key_cnt > 18U) {
				memcpy(&dst[base_out], &raw_pkt[extra_off + 2U], 19U);
				pos += 21U;
			} else if (key_cnt == 0U && dst[out_pos - 1U] == 0U) {
				pos = out_pos - 1U;
			} else {
				pos = out_pos;
			}
			break;
		}
		case 0xD8U:
			if (raw_pkt[extra_off + 1U] == 0x12U &&
			    raw_pkt[extra_off + 2U] == 0x01U &&
			    raw_pkt[extra_off + 3U] == 0x00U &&
			    raw_pkt[extra_off + 4U] == 0x00U) {
				dst[pos]      = 0xD8U;
				dst[pos + 1U] = 0xE0U;
				uint32_t p2 = pos + 2U;
				__asm__("" : "+l"(p2));
				dst[p2] = raw_pkt[extra_off + 5U];
				pos += 3U;
				break;
			}
			/* fallthrough */
		default: {
			uint32_t rem = (uint8_t)len_raw - extra_off;
			memcpy(&dst[pos], &raw_pkt[extra_off], rem);
			pos += rem;
			break;
		}
		}
	} else if ((len_raw & 0xFFU) > extra_off) {
		h0->active.pkt_type = 1U;
		uint32_t rem = (uint8_t)len_raw - extra_off;
		memcpy(&dst[pos], &raw_pkt[extra_off], rem);
		pos += rem;
	} else if (h1->b.has_xy != 0U) {
		for (int k = 0; k < 3; k++) {
			if (dst[pos - 1U] == 0U) {
				pos--;
			}
		}
	}

	if (h0->raw != 0U || h1->b.has_xy != 0U) {
		h0->active.pkt_type = 1U;
		h1->b.len = (uint8_t)pos;
		g_esb_tx_payload.length = (uint8_t)pos;
	} else {
		g_esb_tx_payload.length = 1U;
	}

	if (h0->active.pkt_type != 0U) {
		g_rf_idle_ctx.stage = 0U;
		g_rf_idle_ctx.idle_ticks = 0U;
		g_rf_idle_ctx.pace_cnt = 0U;
		g_rf_idle_paused = 0U;
	} else {
		if (g_rf_connected != 0U && g_rf_idle_paused == 0U) {
			g_rf_idle_ctx.idle_ticks++;
		}
		if (!esb_tx_empty() && g_rf_keep_fast_flag == 0U) {
			return 0;
		}
		uint8_t stage = g_rf_idle_ctx.stage;
		g_rf_idle_ctx.pace_cnt++;
		if (g_rf_idle_ctx.pace_cnt < (g_rf_idle_intervals[stage] << g_rf_poll_shift)) {
			return 0;
		}
		if (stage <= 1U &&
		    g_rf_idle_ctx.idle_ticks >= (g_rf_idle_timeouts[stage] << g_rf_poll_shift)) {
			stage++;
			g_rf_idle_ctx.stage = stage;
			g_rf_idle_ctx.idle_ticks = 0U;
			if ((g_sys_flags & P723_SYS_ZONE_MODE) != 0U || g_rf_keep_fast_flag != 0U) {
				if (stage == 2U) {
					stage = 1U;
					g_rf_idle_ctx.stage = 1U;
				}
				stage = 1U;
			}
		}
		g_rf_idle_ctx.pace_cnt = 0U;
		h0->idle.stage = stage;
	}

	int err;
	if (esb_get_sync_mode()) {
		err = esb_write_payload(&g_esb_tx_payload, false);
	} else {
		err = esb_write_payload(&g_esb_tx_payload, p723_is_8k_b());
	}
	if (err != 0) {
		return err;
	}

	if (esb_get_sync_mode()) {
		if (trigger_sync == 1U && g_rf_sync_ready != 0U &&
		    g_rf_sync_wait_cnt != 0U && esb_is_idle()) {
			(void)esb_set_retransmit_count(0U);
			err = esb_start_tx();
			if (err == 0) {
				g_rf_sync_tx_pending = 1U;
			}
			return err;
		}
		return 0;
	}

	if (p723_is_8k_b()) {
		return 0;
	}
	if (g_rf_tx_busy != 0U || !esb_is_idle()) {
		return -EBUSY;
	}

	if (main_sub_23003e48() != 0U) {
		(void)esb_set_retransmit_count(0U);
	} else if (__builtin_expect_with_probability(profiles_sub_23003e20() != 0U, 1, 0.80)) {
		(void)esb_set_retransmit_count(2U);
	} else {
		(void)esb_set_retransmit_count(5U);
	}

	err = esb_start_tx();
	if (err == 0) {
		g_rf_tx_busy = 1U;
	}
	return err;
}

/* 0x23009294 */
void rf_24g_idle_timer_tick(void)
{
	if (g_rf_link_timer_ms != 0U) {
		unsigned int key = irq_lock();
		if (g_rf_connected != 0U) {
			g_rf_link_timer_ms -= 10U;
			if (g_rf_link_timer_ms == 0U) {
				g_rf_connected = 0U;
				g_rf_idle_ctx.stage = 0U;
				g_rf_idle_ctx.idle_ticks = 0U;
				g_rf_idle_ctx.pace_cnt = 0U;
			}
		} else {
			g_rf_connected = 1U;
			g_rf_poll_update_req = 1U;
			pm_notify_resume((uint8_t)g_conn_mode);
		}
		irq_unlock(key);
	}
}

/* Volatile 32-bit bitfield view of g_sys_flags (matches orig bit-test codegen) */
typedef union {
	uint32_t raw;
	struct {
		uint32_t vbus         : 1;
		uint32_t rf           : 1;
		uint32_t ble          : 1;
		uint32_t chg          : 1;
		uint32_t rsv4         : 1;
		uint32_t pairing      : 1;
		uint32_t demo_mode    : 1;
		uint32_t usb_suspend  : 1;
		uint32_t rsv8_23      : 16;
		uint32_t host_sleep   : 1;
		uint32_t in_sleep     : 1;
		uint32_t rsv26_27     : 2;
		uint32_t rf_suspended : 1;
		uint32_t zone_mode    : 1;
		uint32_t sensor_norest: 1;
		uint32_t rsv31        : 1;
	} b;
} p723_rf_sf_t;
#define P723_RF_SF ((volatile p723_rf_sf_t *)&g_sys_flags)

/* 0x230092FC */
void rf_24g_esb_event_cb(const struct esb_evt *event)
{
	switch (event->evt_id) {
	case ESB_EVENT_TX_SUCCESS:
		g_rf_dc_ms = 0U;
		g_rf_fail_cnt = 0U;
		g_rf_tx_ok_flag = 1U;
		if (g_in_sleep_thread == 0U) {
			if (P723_RF_SF->b.pairing != 0U) {
				g_rf_link_timer_ms = 100U;
			} else {
				g_rf_link_timer_ms = 1000U;
			}
		}
		g_rf_tx_busy = 0U;
		g_rf_ka_ack = 1U;

		if (g_rf_sleep_flag != 0U) {
			esb_clock_release();
			return;
		}
		if (esb_get_sync_mode()) {
			return;
		}
		if (__builtin_expect_with_probability(main_sub_23003e48() != 0U, 1, 0.55)) {
			(void)esb_set_retransmit_count(0U);
		} else if (profiles_sub_23003e20() != 0U) {
			(void)esb_set_retransmit_count(2U);
		} else {
			(void)esb_set_retransmit_count(5U);
		}
		return;

	case ESB_EVENT_TX_FAILED:
		if (g_rf_pair_cfg.paired != 1U) {
			return;
		}
		if (esb_get_sync_mode()) {
			if (g_rf_sync_tx_pending == 0U) {
				g_rf_ch_sub_idx++;
				if (g_rf_ch_sub_idx >= g_rf_ch_hop_limit) {
					g_rf_ch_sub_idx = g_rf_ch_hop_reset;
				}
			}
		} else if (g_rf_sync_locked == 0U) {
			uint32_t limit;
			if (g_rf_tx_ok_flag != 0U) {
				if (__builtin_expect_with_probability(main_sub_23003e48() != 0U, 1, 0.78)) {
					limit = 20U;
				} else {
					limit = (profiles_sub_23003e20() == 0U) ? 3U : 6U;
				}
			} else {
				if (__builtin_expect_with_probability(main_sub_23003e48() != 0U, 1, 0.78)) {
					limit = 10U;
				} else {
					limit = profiles_sub_23003e20() + 1U;
				}
			}
			g_rf_fail_limit = limit;
			g_rf_fail_cnt++;
			if (g_rf_fail_cnt >= limit) {
				g_rf_tx_ok_flag = 0U;
				g_rf_ch_sub_idx++;
				if (g_rf_ch_sub_idx > 3U) {
					g_rf_ch_sub_idx = 0U;
				}
				int err = esb_set_rf_channel(g_rf_channel_sets[g_rf_ch_set_idx][g_rf_ch_sub_idx]);
				if ((uint8_t)err != 0U) {
					return;
				}
				g_rf_fail_cnt = 0U;
			}
		}

		if (g_rf_sleep_flag != 0U) {
			if (__builtin_expect_with_probability(esb_is_idle(), 0, 0.55) && esb_flush_tx() == 0) {
				g_rf_tx_busy = 0U;
			}
			if (esb_get_sync_mode() && g_rf_dc_ms > 4999U) {
				g_rf_dc_ms = 0U;
				g_rf_sync_locked = 0U;
				esb_set_sync_mode(false);
				g_rf_sync_ready = 0U;
			}
			esb_clock_release();
			return;
		}

		if (__builtin_expect_with_probability(!esb_get_sync_mode(), 1, 0.80)) {
			if (g_rf_dc_ms > 199U) {
				g_rf_dc_ms = 0U;
			}
		} else {
			if (g_rf_dc_ms >= 1000U) {
				g_rf_dc_ms = 0U;
				g_rf_sync_locked = 0U;
				esb_set_sync_mode(false);
				P723_TIMER022->TASKS_STOP = 1U;
				P723_TIMER022->EVENTS_COMPARE[0] = 0U;
				(void)P723_TIMER022->EVENTS_COMPARE[0];
				g_timer022_running = 0U;
			} else {
				if (g_rf_dc_ms <= 29U && g_rf_sync_ready != 0U) {
					return;
				}
				g_rf_sync_ready = 0U;
				g_rf_sync_fail_cnt = 110U;
				(void)esb_set_retransmit_count(0U);
				P723_TIMER022->TASKS_CLEAR = 1U;
				(void)esb_start_tx();
				return;
			}
		}

		if (__builtin_expect_with_probability(main_sub_23003e48() != 0U, 1, 0.65)) {
			(void)esb_set_retransmit_count(0U);
		} else if (profiles_sub_23003e20() != 0U) {
			(void)esb_set_retransmit_count(2U);
		} else {
			(void)esb_set_retransmit_count(5U);
		}
		(void)esb_start_tx();
		return;

	case ESB_EVENT_RX_RECEIVED:
		while (esb_read_rx_payload(&g_esb_rx_payload) == 0) {
			uint8_t *d = g_esb_rx_payload.data;

			if (__builtin_expect_with_probability(d[0] == 'A', 1, 0.70)) {
				if (d[1] == 'M') {
					uint8_t len = g_esb_rx_payload.length;
					uint16_t calc = checksum16_sum(d, (uint32_t)(len - 2U));
					uint16_t rx_cs = (uint16_t)((uint16_t)d[len - 2U] |
								    ((uint16_t)g_esb_rx_payload.data[g_esb_rx_payload.length - 1U] << 8));
					if (calc == rx_cs) {
						if (len <= 8U) {
							uint8_t tmp[5] = { 0 };
							memcpy(tmp, &d[2], (size_t)(len - 4U));
							profiles_sub_23003854(tmp, 5U);
						} else {
							profiles_sub_23003854(&d[2], (uint8_t)(len - 4U));
						}
					}
				}
			} else {
				uint32_t len = g_esb_rx_payload.length;
				if (__builtin_expect_with_probability(d[0] == 'I', 1, 0.70)) {
					if (d[1] != 'N') {
						continue;
					}
					uint32_t d2 = d[2];
					if (len != d2) {
						continue;
					}
					if (__builtin_expect_with_probability(d[len - 1U] == checksum8_sum(d, len - 1U), 1, 0.45)) {
						if (d[3] == 0xD1U) {
							g_rf_idle_ctx.stage = 0U;
							g_rf_idle_ctx.idle_ticks = 0U;
							g_rf_idle_ctx.pace_cnt = 0U;
							pm_notify_suspend((uint8_t)g_conn_mode);
							if ((g_sys_flags & P723_SYS_HOST_SLEEP) != 0U) {
								g_rf_host_sleep_req = 1U;
							}
						} else if (d[3] == 0xD2U) {
							pm_notify_resume((uint8_t)g_conn_mode);
						}
						continue;
					}
				}
				if (d[0] == 0x55U && d[1] == 0xD5U && d[2] == 0x02U) {
					(void)checksum8_sum(d, len - 1U);
				}
			}
		}
		return;

	default:
		return;
	}
}

/* 0x23009664 */
int rf_24g_esb_init(void)
{
	int err = esb_clock_req();
	if (err != 0) {
		return err;
	}

	struct esb_config cfg = g_esb_default_cfg;
	cfg.event_handler = rf_24g_esb_event_cb;
	cfg.bitrate = esb_get_fast_switching() ? (enum esb_bitrate)9 : ESB_BITRATE_2MBPS_BLE;
	cfg.tx_output_power = (enum esb_tx_power)5;

	err = esb_init(&cfg);
	if (err != 0) {
		return err;
	}

	(void)rf_24g_set_chan_addr(1U);
	timer022_rf_sync_init();
	g_rf_esb_ready = 1U;
	{
		register int rv __asm__("r0");
		__asm__ volatile("" : "=r"(rv));
		return rv;
	}
}

/* 0x230096CC */
void rf_24g_clear_idle_flag(void)
{
	g_rf_connected = 0U;
}

/* 0x230096D8 */
void rf_24g_reset_idle_state(void)
{
	g_rf_idle_ctx.stage = 0U;
	g_rf_idle_ctx.idle_ticks = 0U;
	g_rf_idle_ctx.pace_cnt = 0U;
}

/* 0x230096E8 (Direct TIMER022 IRQ handler) */
void __attribute__((interrupt("IRQ"))) timer022_direct_isr(void)
{
	if ((P723_TIMER022->INTENSET & (1UL << 16)) != 0U &&
	    P723_TIMER022->EVENTS_COMPARE[0] != 0U) {
		P723_TIMER022->EVENTS_COMPARE[0] = 0U;
		(void)P723_TIMER022->EVENTS_COMPARE[0];
	}
	ISR_DIRECT_PM();
	ISR_DIRECT_FOOTER(1);
}

/* 0x23009720 */
int rf_24g_set_chan_addr(uint32_t reload_mram)
{
	uint8_t base_addr[4] = { 0x03U, 0x06U, 0x09U, 0x0CU };
	uint8_t prefixes[4]  = { 0xE2U, 0x00U, 0x00U, 0x00U };

	if (reload_mram != 0U) {
		if (mram_raw_read(P723_MRAM_RF_PAIR_ADDR, &g_rf_pair_cfg,
				  P723_MRAM_RF_PAIR_SIZE) == 0) {
			(void)checksum16_sum((const uint8_t *)&g_rf_pair_cfg, 0x2CU);
		}
	}

	uint8_t ch;
	if (g_rf_pair_cfg.paired == 1U) {
		uint8_t idx = (uint8_t)(g_rf_pair_cfg.ch_seed % 18U);
		g_rf_ch_set_idx = idx;
		ch = g_rf_channel_sets[idx][0];
		memcpy(base_addr, g_rf_pair_cfg.base_addr, 4U);
		memcpy(prefixes, g_rf_pair_cfg.prefixes, 4U);
	} else {
		ch = 8U;
	}

	if ((uint8_t)esb_set_rf_channel(ch) != 0U) {
		goto out;
	}
	if ((uint8_t)esb_set_base_address_0(base_addr) != 0U) {
		goto out;
	}
	if ((uint8_t)esb_set_base_address_1(base_addr) != 0U) {
		goto out;
	}
	(void)esb_set_prefixes(prefixes, 4U);
out:
	{
		register int rv __asm__("r0");
		__asm__ volatile("" : "=r"(rv));
		return rv;
	}
}

/* 0x230097C4 */
int rf_24g_send_in_cmd(uint8_t cmd)
{
	uint8_t frame[6];
	frame[0] = 0x02U;
	frame[1] = 'I';
	frame[2] = 'N';
	frame[3] = 0x06U;
	frame[4] = cmd;
	frame[5] = checksum8_sum(frame, 5U);

	g_esb_tx_payload.length = 6U;
	g_esb_tx_payload.pipe = 3U;
	memcpy(g_esb_tx_payload.data, frame, 6U);

	(void)esb_get_sync_mode();
	if (esb_write_payload(&g_esb_tx_payload, false) != 0) {
		goto out;
	}

	if (esb_get_sync_mode() && cmd <= 0xFDU) {
		goto out;
	}

	if (g_rf_tx_busy == 0U && esb_is_idle()) {
		if (esb_start_tx() == 0) {
			g_rf_tx_busy = 1U;
		}
	}
out:
	{
		register int rv __asm__("r0");
		__asm__ volatile("" : "=r"(rv));
		return rv;
	}
}

/* Exact zero-overhead ELF aliases for ASUS esb.c hooks (esb_asus.patch) */
extern uint8_t g_rf_sleep_stage __attribute__((alias("g_rf_idle_ctx")));
extern uint8_t g_rf_sleeping    __attribute__((alias("g_rf_sleep_flag")));
