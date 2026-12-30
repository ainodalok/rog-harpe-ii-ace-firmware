/*
 * ASUS ROG Harpe II Ace (P723) — Nordic nRF54H20 (cpurad)
 * TU ram_06b: Quadrature Wheel & RF Pairing MRAM Helpers
 * (0x23008C1C..0x23008D64, 8 functions)
 */

#include <string.h>
#include "p723_unified.h"

extern int p723_checksum16_sum_i(const uint8_t *buf, uint32_t len) __asm__("checksum16_sum");

/* Wheel state (LIFO -> 0x23018AA8..0x23018AB4, 0x2301D8A5..0x2301D8A7) */
uint32_t g_wheel_prev_state;                    /* 0x23018AB0 */
int32_t  g_wheel_delta;                         /* 0x23018AAC */
int32_t  g_wheel_accum;                         /* 0x23018AA8 */
uint8_t  g_wheel_sub_delta;                     /* 0x2301D8A6 */
uint8_t  g_wheel_sub_en;                        /* 0x2301D8A5 */

/* 0x23008C1C */
int32_t wheel_count_get(void)
{
	return g_wheel_delta;
}

/* ============================================================================
 * Quadrature Wheel & RF Pairing MRAM Helpers (0x23008C28..0x23008D64)
 * ============================================================================ */

/* 0x23008C28 */
void wheel_gpio_init(void)
{
	uint32_t b = P723_GPIO0->IN & 2UL;
	uint32_t a = P723_GPIO0->IN & 1UL;
	g_wheel_prev_state = b | a;
}

/* 0x23008C48 */
void wheel_count_reset(void)
{
	g_wheel_delta = 0;
}

/* P0.0/P0.1 quadrature state transition LUT (16 x int32 @ 0x2300EBC0) */
static const int32_t g_quadrature_lut[16] = {
	 0,  1, -1,  0,
	-1,  0,  0,  1,
	 1,  0,  0, -1,
	 0, -1,  1,  0
};

/* 0x23008C54 */
void wheel_quadrature_poll(void)
{
	uint32_t b = P723_GPIO0->IN & 2UL;
	uint32_t a = P723_GPIO0->IN & 1UL;
	uint32_t cur = b | a;

	if (g_wheel_prev_state != cur) {
		g_wheel_accum += g_quadrature_lut[(g_wheel_prev_state << 2) | cur];
		g_wheel_prev_state = cur;

		/* Detent check: states 0 (0b00) and 3 (0b11) => (0x09 >> cur) & 1 */
		if (cur == 0U || cur == 3U) {
			if (g_wheel_accum > 0) {
				g_wheel_delta++;
				if (g_wheel_sub_en != 0U) {
					g_wheel_sub_delta++;
				}
			} else if (g_wheel_accum < 0) {
				g_wheel_delta--;
				if (g_wheel_sub_en != 0U) {
					g_wheel_sub_delta--;
				}
			}
			mode_switch_sub_230063e4();
			g_wheel_accum = 0;
		}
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
			return p723_checksum16_sum_i((const uint8_t *)buf, 0x2CU);
		}
		return err;
	}
	int ret;
	__asm__("" : "=r"(ret));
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
