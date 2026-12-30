/*
 * P723 (ASUS ROG Harpe II Ace, Nordic nRF54H20 cpurad)
 * PWM133 RGB Hardware Driver & Poll Divider (MRAM Application Region)
 *
 * Covers catalog entries #104..#108 (0x0E08AB0C..0x0E08AD68).
 */

#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include <zephyr/kernel.h>
#include <nrf.h>
#include "p723_unified.h"

struct p723_pwm_rgb32 {
	uint32_t r;
	uint32_t g;
	uint32_t b;
};

struct p723_sys_flags_bits {
	uint32_t vbus : 1;         /* bit 0 */
	uint32_t rf_link : 1;      /* bit 1 */
	uint32_t ble_link : 1;     /* bit 2 */
	uint32_t charging : 1;     /* bit 3 */
	uint32_t chord_lock : 1;   /* bit 4 */
	uint32_t pair_led : 1;     /* bit 5 */
	uint32_t demo_mode : 1;    /* bit 6 */
	uint32_t usb_active : 1;   /* bit 7 */
	uint32_t fast_charge : 1;  /* bit 8 */
	uint32_t rsv9 : 1;         /* bit 9 */
	uint32_t cutoff_dis : 1;   /* bit 10 */
	uint32_t rsv11 : 1;        /* bit 11 */
	uint32_t led_ev_lock : 1;  /* bit 12 */
	uint32_t sleep_lock : 1;   /* bit 13 */
	uint32_t rsv14_24 : 11;    /* bits 14..24 */
	uint32_t led_chg_hold : 1; /* bit 25 */
	uint32_t rsv26 : 1;        /* bit 26 */
	uint32_t led_ev_lock2 : 1; /* bit 27 */
	uint32_t rsv28_31 : 4;     /* bits 28..31 */
};

#define SYS_FLAGS (*(volatile struct p723_sys_flags_bits *)&g_sys_flags)

P723_DMA_RAM3X uint16_t     g_pwm133_dma[4];            /* 0x2FC13004 */
struct p723_pwm133_ctx      g_pwm133_ctx = {            /* 0x2300F9D0 (8 B) */
	.reg       = (NRF_PWM_Type *)P723_PWM133_BASE,
	.reserved0 = 0U,
};
static int32_t              g_led_poll_div;             /* 0x23018A94 */
static uint32_t             g_pwm_gain_b;               /* 0x23018A98 */
static uint32_t             g_pwm_gain_g;               /* 0x23018A9C */
static uint32_t             g_pwm_gain_r;               /* 0x23018AA0 */
static uint32_t             g_pwm_scale;                /* 0x23018AA4 */
static uint8_t              g_pwm_running;              /* 0x2301D8A3 */
static uint8_t              g_pwm_inited;               /* 0x2301D8A4 */

/* ============================================================================
 * PWM133 RGB Hardware Driver & Poll Divider (#104..#108)
 * ========================================================================== */

/* @mram 0x0E08AB0C..0x0E08AB24 cat=104 */
__attribute__((noipa)) static void led_copy_pwm_channels(struct p723_pwm_rgb32 in,
							 struct p723_pwm_rgb32 *out)
{
	*out = in;
}

/* @mram 0x0E08AB24..0x0E08AB98 cat=105 */
__noinline uint8_t led_check_wake_allowed(void)
{
	if (g_led_wake_flag == 0U) {
		if ((SYS_FLAGS.vbus != 0U) &&
		    (g_batt_pct > 99U) &&
		    (g_profiles_ram[g_sys_cfg.active_profile].led_full_charge_en == 0U)) {
			if (unlikely((g_conn_mode & P723_CONN_MODE_USB) != 0U)) {
				uint8_t u = (uint8_t)(((*(volatile uint32_t *)&g_sys_flags) >> 7) & 1U);

				if (u == 0U) {
					return 0U;
				}
			}
			if ((g_conn_mode & P723_CONN_MODE_RF) != 0U) {
				if (g_rf_connected_flag != 0U) {
					g_led_wake_flag = 1U;
					return 1U;
				}
				return 0U;
			}
		}
		g_led_wake_flag = 1U;
	}
	return 1U;
}

/* @mram 0x0E08AB98..0x0E08AC1C cat=106 */
__noinline void pwm133_init_rgb(void)
{
	NRF_PWM_Type *pwm = g_pwm133_ctx.reg;

	pwm->PSEL.OUT[0] = 0x27U; /* P1.7 (Red)   */
	pwm->PSEL.OUT[1] = 0x28U; /* P1.8 (Green) */
	pwm->PSEL.OUT[2] = 0x29U; /* P1.9 (Blue)  */
	pwm->PSEL.OUT[3] = 0xFFFFFFFFU;

	pwm->PRESCALER = 7U;
	pwm->MODE = 0U;
	pwm->COUNTERTOP = 0xFDU;
	pwm->DECODER = 2U;

	g_pwm_scale = 90U;
	g_pwm_gain_r = 197U;
	g_pwm_gain_g = 166U;
	g_pwm_gain_b = 255U;
	g_pwm_inited = 1U;
	g_pwm_running = 0U;
}

/* @mram 0x0E08AC1C..0x0E08AC44 cat=107 */
__noinline void pwm133_stop_rgb(void)
{
	NRF_PWM_Type *pwm = g_pwm133_ctx.reg;

	pwm->TASKS_STOP = 1U;
	g_pwm_inited = 0U;
	g_pwm_running = 0U;
	pwm->ENABLE = 0U;
}

/* @mram 0x0E08AC44..0x0E08AD4C cat=107 */
__noinline void pwm133_set_rgb(const struct p723_rgb *rgb)
{
	struct p723_pwm_rgb32 duty;
	struct p723_pwm_rgb32 scaled;

	if (g_pwm_inited == 0U) {
		pwm133_init_rgb();
		return;
	}

	scaled.r = ((uint32_t)rgb->r * (g_pwm_scale * g_pwm_gain_r)) >> 16;
	scaled.g = ((uint32_t)rgb->g * (g_pwm_scale * g_pwm_gain_g)) >> 16;
	scaled.b = ((uint32_t)rgb->b * (g_pwm_scale * g_pwm_gain_b)) >> 16;
	led_copy_pwm_channels(scaled, &duty);

	if ((duty.r != 0U) || (duty.g != 0U) || (duty.b != 0U)) {
		if (g_pwm_running == 0U) {
			NRF_PWM_Type *pwm;

			((NRF_GPIO_Type *)P723_GPIO1_BASE)->OUTSET = P723_LED_RAIL_PIN_MASK;
			g_pwm_running = 1U;
			pwm = g_pwm133_ctx.reg;

			pwm->DMA.SEQ[1].PTR = (uint32_t)(uintptr_t)g_pwm133_dma;
			pwm->DMA.SEQ[1].MAXCNT = 8U;
			pwm->SEQ[1].REFRESH = 0U;
			pwm->SEQ[1].ENDDELAY = 0U;
			pwm->LOOP = 1U;
			pwm->SHORTS = 8U;
			pwm->EVENTS_STOPPED = 0U;
			(void)pwm->EVENTS_STOPPED;
			pwm->ENABLE = 1U;
			pwm->TASKS_DMA.SEQ[1].START = 1U;
		}

		g_pwm133_dma[0] = (uint16_t)(duty.r | 0x8000U);
		g_pwm133_dma[1] = (uint16_t)(duty.g | 0x8000U);
		g_pwm133_dma[2] = (uint16_t)(duty.b | 0x8000U);
	} else {
		if (g_pwm_running != 0U) {
			NRF_PWM_Type *pwm;

			((NRF_GPIO_Type *)P723_GPIO1_BASE)->OUTCLR = P723_LED_RAIL_PIN_MASK;
			g_pwm_inited = 0U;
			g_pwm_running = 0U;
			pwm = g_pwm133_ctx.reg;
			pwm->TASKS_STOP = 1U;
			pwm->ENABLE = 0U;
		}
	}
}

/* @mram 0x0E08AD4C..0x0E08AD68 cat=108 */
__noinline void led_poll_16ms_div(void)
{
	g_led_poll_div++;
	if (g_led_poll_div > 15) {
		g_led_poll_div = 0;
		led_battery_status_update();
	}
}
