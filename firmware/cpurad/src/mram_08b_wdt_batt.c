/*
 * ASUS ROG Harpe II Ace (P723) — Nordic nRF54H20 (cpurad)
 * TU mram_08b: WDT010 Watchdog & Battery SoC/MRAM Helpers
 * (0x0E08B5D4..0x0E08B72C + align8 0x0E0869A0..0x0E086B54, 11 functions)
 */

#include <string.h>
#include <zephyr/kernel.h>
#include <zephyr/irq.h>
#include <hal/nrf_wdt.h>
#include "p723_unified.h"

/* Initialized (.data) battery ADC calibration scalar */
uint16_t g_batt_adc_cal = 0x0200U;              /* 0x230109D8 (512) */

/* Zero-initialized (.bss) battery state (forward order -> 0x23019CD4..E0, 0x2301D8BA..BC) */
uint16_t __aligned(4) g_batt_mv;                /* 0x23019CD4 */
int32_t         g_batt_debounce_cnt;            /* 0x23019CD8 */
int32_t         g_batt_poll_div;                /* 0x23019CDC */
uint8_t         g_batt_pct;                     /* 0x2301D8BA */
uint8_t         g_batt_warn_pct;                /* 0x2301D8BB */
static uint8_t  g_batt_3v_cnt;

static uint8_t batt_ocv_pct_from_mv(uint16_t mv);

/* @mram 0x0E08B5D4..0x0E08B610 cat=146 */
ISR_DIRECT_DECLARE(wdt010_isr)
{
	NRF_WDT_Type *wdt = (NRF_WDT_Type *)P723_WDT010_BASE;

	if (wdt->EVENTS_TIMEOUT != 0U) {
		wdt->EVENTS_TIMEOUT = 0U;
		(void)wdt->EVENTS_TIMEOUT;
		main_sub_23003f5c("WDT!!!");
	}
	ISR_DIRECT_PM();
	return 1;
}

/* @mram 0x0E08B610..0x0E08B658 cat=147 */
void wdt010_init_2s(void)
{
	NRF_WDT_Type *wdt = (NRF_WDT_Type *)P723_WDT010_BASE;

	wdt->CONFIG = 1U;
	wdt->CRV = 0x28000U; /* 5.0 s @ 32768 Hz (163840 ticks) */
	IRQ_DIRECT_CONNECT(P723_WDT010_IRQn, 4, wdt010_isr, 0);
	NVIC_ClearPendingIRQ((IRQn_Type)P723_WDT010_IRQn);
	arch_irq_enable(P723_WDT010_IRQn);
	wdt->RREN |= 1U;
	wdt->INTENSET = 1U;
	wdt->TASKS_START = 1U;
}

/* @mram 0x0E08B658..0x0E08B66C cat=148 */
void wdt010_feed(void)
{
	NRF_WDT_Type *wdt = (NRF_WDT_Type *)P723_WDT010_BASE;

	wdt->RR[0] = P723_WDT_RR_RELOAD_VAL;
}

/* ============================================================================
 * Battery MRAM Helpers (#149..#154, 0x0E08B66C..0x0E08B72C)
 * ========================================================================== */

/* @mram 0x0E08B66C..0x0E08B690 cat=149 */
void batt_load_pct(void)
{
	uint8_t raw = 0xFFU;

	mram_read_batt_pct(&raw);

	/* Boot OCV resync when on battery if MRAM is blank/invalid or drifted > 20% */
	if (!p723_sf_test(P723_SF_BIT_VBUS)) {
		uint16_t mv = g_batt_mv;

		if (mv <= 500U) {
			mv = saadc_read_avg_10_mv();
			g_batt_mv = mv;
		}

		if (mv > 500U) {
			uint8_t ocv_pct = batt_ocv_pct_from_mv(mv);
			int32_t delta = (int32_t)raw - (int32_t)ocv_pct;

			if ((raw > 100U) || (delta > 20) || (delta < -20)) {
				g_batt_pct = ocv_pct;
				mram_write_batt_pct(ocv_pct);
				return;
			}
		}
	}

	if (raw >= 100U) {
		raw = 100U;
	}
	g_batt_pct = raw;
}

/* @mram 0x0E08B690..0x0E08B6AC cat=150 */
P723_NOINLINE uint32_t batt_check_3v_cutoff(void)
{
	uint16_t mv = saadc_read_avg_10_mv();

	g_batt_mv = mv;
	return (mv <= 2999U) ? 0U : 1U;
}

/* @mram 0x0E08B6AC..0x0E08B6BC cat=151 */
void batt_set_low_warn(uint8_t pct)
{
	if (pct >= 100U) {
		pct = 100U;
	}
	g_batt_warn_pct = pct;
}

/* @mram 0x0E08B6BC..0x0E08B6E4 cat=152 */
uint32_t batt_is_charging(void)
{
	if (!p723_sf_test(P723_SF_BIT_VBUS) && !p723_sf_test(P723_SF_BIT_CHARGING)) {
		return 0U;
	}
	return (g_batt_pct > 99U) ? 0U : 1U;
}

/* @mram 0x0E08B6E4..0x0E08B708 cat=153 */
uint32_t batt_read_cutoff_flag(void)
{
	uint32_t buf[4] = { 0U, 0U, 0U, 0U };

	mram_raw_read(P723_MRAM_CUTOFF_MAGIC_ADDR, buf, 16U);
	return buf[0];
}

/* @mram 0x0E08B708..0x0E08B72C cat=154 */
void batt_write_cutoff_flag(uint32_t val)
{
	uint32_t buf[4] = { val, 0U, 0U, 0U };

	mram_raw_write(P723_MRAM_CUTOFF_MAGIC_ADDR, buf, 16U);
}

/* ============================================================================
 * 8-Byte Aligned Battery mV & State-of-Charge Gauge (0x0E0869A0..0x0E086B54)
 * ========================================================================== */

/* Battery Discharge / Charge 100-entry Voltage LUTs (after wdt010_isr "WDT!!!" -> 0x0E0B2E78, 0x0E0B2F40) */
static const uint16_t batt_discharge_lut[100] = {
	0x0BB8, 0x0C87, 0x0D26, 0x0D84, 0x0DC8, 0x0DFD, 0x0E28, 0x0E48,
	0x0E56, 0x0E5C, 0x0E5E, 0x0E60, 0x0E62, 0x0E63, 0x0E64, 0x0E68,
	0x0E70, 0x0E76, 0x0E7C, 0x0E81, 0x0E86, 0x0E8C, 0x0E90, 0x0E94,
	0x0E97, 0x0E9A, 0x0E9E, 0x0EA2, 0x0EA5, 0x0EA9, 0x0EAD, 0x0EB1,
	0x0EB4, 0x0EB8, 0x0EBB, 0x0EBF, 0x0EC2, 0x0EC5, 0x0EC8, 0x0ECB,
	0x0ECF, 0x0ED2, 0x0ED5, 0x0ED8, 0x0EDC, 0x0EDF, 0x0EE3, 0x0EE7,
	0x0EEB, 0x0EEF, 0x0EF3, 0x0EF7, 0x0EFC, 0x0F00, 0x0F05, 0x0F0A,
	0x0F10, 0x0F15, 0x0F1B, 0x0F21, 0x0F28, 0x0F2E, 0x0F36, 0x0F3E,
	0x0F47, 0x0F51, 0x0F5B, 0x0F65, 0x0F6E, 0x0F76, 0x0F7C, 0x0F80,
	0x0F86, 0x0F8F, 0x0F99, 0x0FA7, 0x0FB6, 0x0FC6, 0x0FD1, 0x0FD7,
	0x0FDC, 0x0FE4, 0x0FED, 0x0FF6, 0x1000, 0x100A, 0x1014, 0x101E,
	0x1028, 0x1032, 0x103C, 0x1046, 0x1050, 0x105A, 0x1065, 0x106F,
	0x107A, 0x1084, 0x108F, 0x109A,
};

static const uint16_t batt_charge_lut[100] = {
	0x0DD7, 0x0E6E, 0x0EB9, 0x0EEE, 0x0F13, 0x0F28, 0x0F2F, 0x0F34,
	0x0F3A, 0x0F40, 0x0F46, 0x0F4C, 0x0F53, 0x0F5A, 0x0F61, 0x0F67,
	0x0F6E, 0x0F75, 0x0F7B, 0x0F80, 0x0F85, 0x0F8A, 0x0F8E, 0x0F92,
	0x0F95, 0x0F98, 0x0F9C, 0x0F9F, 0x0FA2, 0x0FA5, 0x0FA8, 0x0FAB,
	0x0FAE, 0x0FB1, 0x0FB4, 0x0FB7, 0x0FBB, 0x0FBE, 0x0FC1, 0x0FC5,
	0x0FC8, 0x0FCC, 0x0FCF, 0x0FD3, 0x0FD7, 0x0FDB, 0x0FDF, 0x0FE3,
	0x0FE7, 0x0FEB, 0x0FF0, 0x0FF4, 0x0FF9, 0x0FFE, 0x1004, 0x1009,
	0x100E, 0x1014, 0x1019, 0x101F, 0x1025, 0x102B, 0x1031, 0x1037,
	0x103E, 0x1045, 0x104B, 0x1053, 0x105A, 0x1063, 0x106C, 0x1075,
	0x107F, 0x108A, 0x1095, 0x109F, 0x10AA, 0x10B4, 0x10BF, 0x10C9,
	0x10CC, 0x10CC, 0x10CC, 0x10CC, 0x10CC, 0x10CC, 0x10CC, 0x10CC,
	0x10CC, 0x10CC, 0x10CC, 0x10CC, 0x10CC, 0x10CC, 0x10CC, 0x10CC,
	0x10CC, 0x10CC, 0x10CC, 0x10CC,
};

static uint8_t batt_ocv_pct_from_mv(uint16_t mv)
{
	uint8_t pct = 0U;

	while ((pct < 100U) && (mv > batt_discharge_lut[pct])) {
		pct++;
	}
	return pct;
}

/* @mram 0x0E0869A0..0x0E0869E8 cat=premain_1 */
uint32_t batt_read_mv(uint32_t use_cal)
{
	uint32_t raw = battery_adc_sub_230001a0(0U);
	uint32_t scale;

	if (use_cal != 0U) {
		/* Exact integer equivalent of (double)g_batt_adc_cal * 155.648 (19456 / 125) */
		scale = ((uint32_t)g_batt_adc_cal * 19456U) / 125U;
	} else {
		scale = 0x0001374BU;
	}

	return (uint32_t)(((uint64_t)raw * (uint64_t)scale) >> 16);
}

/* @mram 0x0E0869E8..0x0E086B54 cat=premain_2 */
void batt_update_soc(int32_t tick_inc)
{
	int32_t acc = g_batt_poll_div + tick_inc;

	if (acc <= 4) {
		g_batt_poll_div = acc;
		return;
	}

	g_batt_poll_div = 0;

	uint8_t orig_pct = g_batt_pct;
	uint32_t cur_pct = orig_pct;

	if (cur_pct >= 100U) {
		cur_pct = 100U;
	}

	uint16_t mv = (uint16_t)batt_read_mv(1U);
	uint32_t mv_r0 = mv;

	g_batt_mv = mv;

	if (!p723_sf_test(P723_SF_BIT_VBUS) && !p723_sf_test(P723_SF_BIT_CHARGING)) {
		/*
		 * Unconditional 3.0 V deep-discharge cutoff (6 consecutive 5 s ticks = 30 s)
		 * independent of g_batt_pct; > 500 mV floor guards against 0 mV ADC glitches.
		 */
		if (!p723_sf_test(P723_SF_BIT_CUTOFF_DIAG)) {
			if ((mv_r0 > 500U) && (mv_r0 < 3000U)) {
				g_batt_3v_cnt++;
				if (g_batt_3v_cnt >= 6U) {
					uint32_t buf[4];

					g_batt_pct = 0U;
					mram_write_batt_pct(0U);
					memset(buf, 0, sizeof(buf));
					buf[0] = P723_MAGIC_DEADC0DE;
					mram_raw_write(P723_MRAM_CUTOFF_MAGIC_ADDR, buf, 16U);
					p723_mark_intentional_reboot();
					sys_reboot_cold();
				}
			} else {
				g_batt_3v_cnt = 0U;
			}
		} else {
			g_batt_3v_cnt = 0U;
		}

		if (orig_pct != 0U) {
			uint32_t prev_pct = cur_pct - 1U;
			if ((mv > 500U) && (mv <= batt_discharge_lut[prev_pct])) {
				if (++g_batt_debounce_cnt > 5) {
					cur_pct = prev_pct;
					g_batt_debounce_cnt = 0;
					uint32_t tmp_p = prev_pct;
					uint32_t wp = g_batt_warn_pct;
					if (wp == tmp_p) {
						uint32_t p1 = tmp_p;
						if (p1 != 0U) {
							profiles_sub_230037bc((uint8_t)p1);
						}
					}
				}
			} else {
				g_batt_debounce_cnt = 0;
			}
		} else {
			cur_pct = 0U;
		}
	} else {
		g_batt_3v_cnt = 0U;

		if (orig_pct > 99U) {
			cur_pct = 100U;
		} else if (orig_pct > 69U) {
			if (mv >= 4150U) {
				if (++g_batt_debounce_cnt > 21) {
					g_batt_debounce_cnt = 0;
					cur_pct++;
					if (cur_pct == 100U) {
						profiles_sub_230037bc(100U);
						cur_pct = 100U;
					}
				}
			} else {
				g_batt_debounce_cnt = 0;
			}
		} else if (mv >= batt_charge_lut[cur_pct]) {
			int32_t c = g_batt_debounce_cnt + 1;

			if (c > 5) {
				c = 0;
				cur_pct++;
			}
			g_batt_debounce_cnt = c;
		} else {
			g_batt_debounce_cnt = 0;
		}
	}

	if (g_batt_pct != cur_pct) {
		g_batt_pct = (uint8_t)cur_pct;
		mram_write_batt_pct((uint8_t)cur_pct);
	}
}
