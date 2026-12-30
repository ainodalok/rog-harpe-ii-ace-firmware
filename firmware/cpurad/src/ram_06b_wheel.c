/*
 * ASUS ROG Harpe II Ace (P723) — Nordic nRF54H20 (cpurad)
 * TU ram_06b: Quadrature Wheel & RF Pairing MRAM Helpers
 * (0x23008C1C..0x23008D64, 8 functions)
 */

#include <string.h>
#include "p723_unified.h"

/* Wheel state (LIFO -> 0x23018AA8..0x23018AB4, 0x2301D8A5..0x2301D8A7) */
uint32_t g_wheel_prev_state;                    /* 0x23018AB0 */
int32_t  g_wheel_delta;                         /* 0x23018AAC */
int32_t  g_wheel_accum;                         /* 0x23018AA8 */
uint8_t  g_wheel_sub_delta;                     /* 0x2301D8A6 */
uint8_t  g_wheel_sub_en;                        /* 0x2301D8A5 */

/* Half-step Ben Buxton 6-state Gray-code scroll FSM (TTC 13 mm 24-detent encoder:
 * detents rest on BOTH 00 and 11).
 * Verified hardware polarity on P0.1 (bit 1) | P0.0 (bit 0):
 *   Scroll UP (g_wheel_delta++): 00 -> 01 -> 11  and  11 -> 10 -> 00
 *   Scroll DN (g_wheel_delta--): 00 -> 10 -> 11  and  11 -> 01 -> 00
 */
#define WHEEL_DIR_UP     0x10U
#define WHEEL_DIR_DN     0x20U
#define WHEEL_DIR_MASK   0x30U
#define WHEEL_STATE_MASK 0x0FU

enum {
	S_START_00 = 0U, /* Resting at detent 00 */
	S_START_11 = 1U, /* Resting at detent 11 */
	S_CW_01    = 2U, /* Moving UP from 00 via 01 -> 11 */
	S_CW_10    = 3U, /* Moving UP from 11 via 10 -> 00 */
	S_CCW_10   = 4U, /* Moving DN from 00 via 10 -> 11 */
	S_CCW_01   = 5U, /* Moving DN from 11 via 01 -> 00 */
};

static uint8_t s_wheel_fsm_state;

static const uint8_t s_buxton_half[6][4] = {
	/* S_START_00 */ { S_START_00,                 S_CW_01,    S_CCW_10,   S_START_11                },
	/* S_START_11 */ { S_START_00,                 S_CCW_01,   S_CW_10,    S_START_11                },
	/* S_CW_01    */ { S_START_00,                 S_CW_01,    S_START_00, S_START_11 | WHEEL_DIR_UP },
	/* S_CW_10    */ { S_START_00 | WHEEL_DIR_UP,  S_START_11, S_CW_10,    S_START_11                },
	/* S_CCW_10   */ { S_START_00,                 S_START_00, S_CCW_10,   S_START_11 | WHEEL_DIR_DN },
	/* S_CCW_01   */ { S_START_00 | WHEEL_DIR_DN,  S_CCW_01,   S_START_11, S_START_11                },
};

/* 0x23008C1C */
P723_NOINLINE int32_t wheel_count_get(void)
{
	return g_wheel_delta;
}

/* ============================================================================
 * Quadrature Wheel & RF Pairing MRAM Helpers (0x23008C28..0x23008D64)
 * ============================================================================ */

P723_NOINLINE void wheel_fsm_resync(void)
{
	unsigned int key = irq_lock();
	uint32_t cur = P723_GPIO0->IN & 3UL;

	g_wheel_prev_state = cur;
	g_wheel_accum = 0;
	s_wheel_fsm_state = (cur == 3U) ? S_START_11 : S_START_00;
	irq_unlock(key);
}

/* 0x23008C28 */
P723_NOINLINE void wheel_gpio_init(void)
{
	wheel_fsm_resync();
}

/* 0x23008C48 */
P723_NOINLINE void wheel_count_reset(void)
{
	unsigned int key = irq_lock();
	g_wheel_delta = 0;
	irq_unlock(key);
}

/* Caller MUST hold irq_lock(). Runs purely in SRAM (safe from ISR and thread). */
static inline uint8_t wheel_quadrature_step_locked(void)
{
	uint32_t cur = P723_GPIO0->IN & 3UL;

	if (cur == g_wheel_prev_state) {
		return 0U;
	}
	g_wheel_prev_state = cur;

	uint8_t st = s_wheel_fsm_state;
	if (st >= 6U) {
		st = (cur == 3U) ? S_START_11 : S_START_00;
	}

	uint8_t next = s_buxton_half[st][cur];
	s_wheel_fsm_state = next & WHEEL_STATE_MASK;
	uint8_t emit = next & WHEEL_DIR_MASK;

	if (emit == WHEEL_DIR_UP) {
		g_wheel_delta++;
		if (g_wheel_sub_en != 0U) {
			g_wheel_sub_delta++;
		}
	} else if (emit == WHEEL_DIR_DN) {
		g_wheel_delta--;
		if (g_wheel_sub_en != 0U) {
			g_wheel_sub_delta--;
		}
	}

	return emit;
}

/* ISR-safe fast half-step Buxton FSM step (called from GPIOTE130 in 400 Hz BLE mode) */
P723_NOINLINE void wheel_quadrature_step_isr(void)
{
	unsigned int key = irq_lock();
	uint8_t emit = wheel_quadrature_step_locked();
	irq_unlock(key);

	if (emit != 0U) {
		mode_switch_sub_230063e4();
	}
}

/* 0x23008C54 */
P723_NOINLINE void wheel_quadrature_poll(void)
{
	unsigned int key = irq_lock();
	uint8_t emit = wheel_quadrature_step_locked();
	irq_unlock(key);

	if (emit != 0U) {
		mode_switch_sub_230063e4();
		led_idle_dim_notify_activity();
	}
}

/* 0x23008CEC */
void rf_flush_if_idle(void)
{
	if (esb_is_idle()) {
		if (esb_flush_tx() == 0) {
			g_rf_tx_busy = 0U;
		}
	}
}

/* 0x23008D08 */
int rf_pair_cfg_erase(void)
{
	return mram_raw_erase(P723_MRAM_RF_PAIR_ADDR, P723_MRAM_RF_PAIR_ERASE_SZ);
}

/* 0x23008D14 + 0x23008D1A */
int rf_pair_cfg_read(void *buf, uint32_t len)
{
	if (len == P723_MRAM_RF_PAIR_SIZE) {
		int err = mram_raw_read(P723_MRAM_RF_PAIR_ADDR, buf, len);
		if (err == 0) {
			return (int)checksum16_sum((const uint8_t *)buf, 0x2CU);
		}
		return err;
	}
	int ret;
	__asm__("" : "=r"(ret)); /* PRESERVED_ASUS_UB: original missing-return */
	return ret;
}

/* 0x23008D3C + 0x23008D42 */
int rf_pair_cfg_write(void *buf, uint32_t len)
{
	if (len != P723_MRAM_RF_PAIR_SIZE) {
		return (int)(uintptr_t)buf;
	}
	uint16_t csum = checksum16_sum((const uint8_t *)buf, 0x2CU);
	((struct p723_rf_pair_cfg *)buf)->checksum16 = csum;
	return mram_raw_write(P723_MRAM_RF_PAIR_ADDR, buf, len);
}
