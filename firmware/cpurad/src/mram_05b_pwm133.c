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

#define P723_PIN_CNF_MASK       0xFFFCF0F0UL
#define P723_PIN_CNF_OUT_DIS    0x00000003UL
#define P723_RGB_PIN_MASK       (BIT(7) | BIT(8) | BIT(9))

/* @mram 0x0E08AB24..0x0E08AB98 cat=105 */
__noinline uint8_t led_check_wake_allowed(void)
{
	if ((g_led_ctx != NULL) &&
	    (g_led_ctx->event_active != 0U) &&
	    (g_led_ctx->event_mode == P723_LED_EV_BATT_GAUGE)) {
		return 1U;
	}
	if (g_led_wake_flag == 0U) {
		uint8_t prof = g_sys_cfg.active_profile;

		if (prof >= P723_NUM_PROFILES) {
			prof = 0U;
		}
		if (p723_sf_test(P723_SF_BIT_VBUS) &&
		    (g_batt_pct > 99U) &&
		    (g_profiles_ram[prof].led_full_charge_en == 0U)) {
			if (unlikely((g_conn_mode & P723_CONN_MODE_USB) != 0U)) {
				if (!p723_sf_test(P723_SF_BIT_USB_SUSPEND)) {
					pwm133_set_rgb(&g_color_off);
					return 0U;
				}
			}
			if ((g_conn_mode & P723_CONN_MODE_RF) != 0U) {
				if (g_rf_connected_flag != 0U) {
					g_led_wake_flag = 1U;
					return 1U;
				}
				pwm133_set_rgb(&g_color_off);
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
	NRF_GPIO_Type *p1 = P723_GPIO1;
	NRF_PWM_Type *pwm = g_pwm133_ctx.reg;

	/* Restore P1.7/P1.8/P1.9 to OUTPUT LOW (LEDs active-high -> OFF) after sleep park */
	p1->OUTCLR = P723_RGB_PIN_MASK;
	p1->PIN_CNF[7] = (p1->PIN_CNF[7] & P723_PIN_CNF_MASK) | P723_PIN_CNF_OUT_DIS;
	p1->PIN_CNF[8] = (p1->PIN_CNF[8] & P723_PIN_CNF_MASK) | P723_PIN_CNF_OUT_DIS;
	p1->PIN_CNF[9] = (p1->PIN_CNF[9] & P723_PIN_CNF_MASK) | P723_PIN_CNF_OUT_DIS;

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
	led_idle_dim_notify_activity();
}

/* @mram 0x0E08AC1C..0x0E08AC44 cat=107 */
__noinline void pwm133_stop_rgb(void)
{
	NRF_PWM_Type *pwm = g_pwm133_ctx.reg;

	pwm->SHORTS = 0UL;
	pwm->TASKS_STOP = 1UL;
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
	}

	scaled.r = ((uint32_t)rgb->r * (g_pwm_scale * g_pwm_gain_r)) >> 16;
	scaled.g = ((uint32_t)rgb->g * (g_pwm_scale * g_pwm_gain_g)) >> 16;
	scaled.b = ((uint32_t)rgb->b * (g_pwm_scale * g_pwm_gain_b)) >> 16;
	led_copy_pwm_channels(scaled, &duty);

	if ((duty.r != 0U) || (duty.g != 0U) || (duty.b != 0U)) {
		g_pwm133_dma[0] = (uint16_t)(duty.r | 0x8000U);
		g_pwm133_dma[1] = (uint16_t)(duty.g | 0x8000U);
		g_pwm133_dma[2] = (uint16_t)(duty.b | 0x8000U);
		g_pwm133_dma[3] = 0x8000U;
		__DMB();

		if (g_pwm_running == 0U) {
			NRF_PWM_Type *pwm = g_pwm133_ctx.reg;

			P723_GPIO1->OUTSET = P723_LED_RAIL_PIN_MASK;
			g_pwm_running = 1U;

			pwm->DMA.SEQ[1].PTR = (uint32_t)(uintptr_t)g_pwm133_dma;
			pwm->DMA.SEQ[1].MAXCNT = 8U;
			pwm->SEQ[1].REFRESH = 0U;
			pwm->SEQ[1].ENDDELAY = 0U;
			pwm->LOOP = 1U;
			pwm->SHORTS = 8U;
			pwm->EVENTS_STOPPED = 0U;
			(void)pwm->EVENTS_STOPPED;
			pwm->ENABLE = 1U;
			pwm->TASKS_DMA.SEQ[1].START = 1UL;
		}
	} else {
		P723_GPIO1->OUTCLR = P723_LED_RAIL_PIN_MASK;
		if (g_pwm_running != 0U) {
			NRF_PWM_Type *pwm = g_pwm133_ctx.reg;

			g_pwm_running = 0U;
			pwm->SHORTS = 0UL;
			pwm->TASKS_STOP = 1UL;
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
