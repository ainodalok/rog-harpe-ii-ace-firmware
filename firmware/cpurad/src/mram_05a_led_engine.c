/*
 * P723 (ASUS ROG Harpe II Ace, Nordic nRF54H20 cpurad)
 * LED Effects Engine & PWM133 RGB Driver (MRAM Application Region)
 *
 * Covers catalog entries #81..#108 (0x0E089A94..0x0E08AD68).
 */

#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include <zephyr/kernel.h>
#include <nrf.h>
#include "p723_unified.h"

/* ============================================================================
 * Module Constants & Static State
 * ========================================================================== */

struct p723_pwm_rgb32 {
	uint32_t r;
	uint32_t g;
	uint32_t b;
};

const p723_rgb_t g_ble_slot_colors[3] = {
	{ 0xFFU, 0x00U, 0x00U },
	{ 0xFFU, 0x00U, 0xFFU },
	{ 0x00U, 0x00U, 0xFFU },
};
const p723_rgb_t g_poll_rate_colors[7] = {
	{ 0x40U, 0x00U, 0x00U },
	{ 0x40U, 0x00U, 0x40U },
	{ 0x00U, 0x00U, 0x40U },
	{ 0x00U, 0x40U, 0x00U },
	{ 0xFFU, 0xFFU, 0x00U },
	{ 0x00U, 0xFFU, 0xFFU },
	{ 0xFFU, 0xFFU, 0xFFU },
};
const p723_rgb_t g_lod_colors[4] = {
	{ 0x40U, 0x00U, 0x00U },
	{ 0x00U, 0x00U, 0x40U },
	{ 0x40U, 0x00U, 0x40U },
	{ 0x00U, 0x40U, 0x00U },
};
const p723_rgb_t g_color_rapid_red = { 0x40U, 0x00U, 0x00U }; /* 0x0E0B2C84 */
const p723_rgb_t g_color_magenta   = { 0xFFU, 0x00U, 0xFFU }; /* 0x0E0B2C88 */
const p723_rgb_t g_color_zone_blue = { 0x00U, 0x00U, 0xFFU }; /* 0x0E0B2C8C */
const p723_rgb_t g_color_rst_green = { 0x00U, 0xFFU, 0x00U }; /* 0x0E0B2C90 */
const p723_rgb_t g_color_rst_red   = { 0xFFU, 0x00U, 0x00U }; /* 0x0E0B2C94 */
const p723_rgb_t g_color_off       = { 0x00U, 0x00U, 0x00U }; /* 0x0E0B2C98 */
#define g_rgb_low_warn g_color_rapid_red
#define g_rgb_magenta  g_color_magenta
#define g_rgb_blue     g_color_zone_blue
#define g_rgb_green    g_color_rst_green
#define g_rgb_red      g_color_rst_red
#define g_rgb_black    g_color_off

/* Initialized (.data) LED engine globals (forward order -> 0x2300F974..0x2300F97C) */
static uint32_t             g_led_batt_state = 1U;             /* 0x2300F974 */
const p723_rgb_t           *g_profile_colors_ptr = g_poll_rate_colors; /* 0x2300F978 */

/* Zero-initialized (.bss) LED engine state (forward order -> 0x230130E0, 0x23018170..D4, 0x2301D88A..8D) */
static uint32_t __aligned(8) g_led_timers[4];                  /* 0x230130E0 */
static uint32_t             g_led_chg_timer;                   /* 0x23018170 */
static struct p723_rgb      g_led_direct_rgb;                  /* 0x23018174 */
static struct p723_rgb      g_led_out_rgb;                     /* 0x23018178 */
static struct p723_led_ctx  g_led_ctx_buf;                     /* 0x2301817C */
struct p723_led_ctx        *g_led_ctx;                         /* 0x230181D0 */
static uint8_t              g_led_rainbow_div;                 /* 0x2301D88A */
static uint8_t              g_led_ev_lock;                     /* 0x2301D88B */
static uint8_t              g_led_chg_done;                    /* 0x2301D88C */
uint8_t                     g_led_wake_flag;                   /* 0x2301D88D */

/* Battery-only RGB idle auto-dim state (25 s stationary on battery -> PWM/P1.3 off) */
static volatile uint16_t    s_led_idle_dim_ms;
static volatile uint8_t     s_led_idle_dimmed;
static volatile uint8_t     s_led_idle_restore;

void led_idle_dim_notify_activity(void)
{
	unsigned int key = irq_lock();

	s_led_idle_dim_ms = 0U;
	if (s_led_idle_dimmed != 0U) {
		s_led_idle_dimmed = 0U;
		s_led_idle_restore = 1U;
	}
	irq_unlock(key);
}

/* @mram 0x0E089A94..0x0E089B50 cat=81 */
__attribute__((noipa)) struct p723_rgb led_hsv_to_rgb(struct p723_hsv hsv)
{
	struct p723_rgb rgb;
	uint8_t region;
	uint8_t remainder;
	uint8_t p;
	uint8_t q;
	uint8_t t;

	if (hsv.s == 0U) {
		rgb.r = hsv.v;
		rgb.g = hsv.v;
		rgb.b = hsv.v;
		return rgb;
	}

	region = hsv.h / 43;
	remainder = (uint8_t)((hsv.h - (region * 43)) * 6);

	p = (uint8_t)((hsv.v * (255 - hsv.s)) >> 8);
	q = (uint8_t)((hsv.v * (255 - ((hsv.s * remainder) >> 8))) >> 8);
	t = (uint8_t)((hsv.v * (255 - ((hsv.s * (255 - remainder)) >> 8))) >> 8);

	switch (region) {
	case 0:
		rgb.r = hsv.v;
		rgb.g = t;
		rgb.b = p;
		break;
	case 1:
		rgb.r = q;
		rgb.g = hsv.v;
		rgb.b = p;
		break;
	case 2:
		rgb.r = p;
		rgb.g = hsv.v;
		rgb.b = t;
		break;
	case 3:
		rgb.r = p;
		rgb.g = q;
		rgb.b = hsv.v;
		break;
	case 4:
		rgb.r = t;
		rgb.g = p;
		rgb.b = hsv.v;
		break;
	default:
		rgb.r = hsv.v;
		rgb.g = p;
		rgb.b = q;
		break;
	}

	return rgb;
}

/* @mram 0x0E089B50..0x0E089BB0 cat=81 */
__noinline static void led_reactive_clear(void)
{
	if (g_led_ctx->zone_mode == 3U) {
		if (g_led_ctx->effect[3] == 4U) {
			g_led_ctx->reactive_rgb[3] = g_rgb_black;
			g_led_ctx->event_step = 64U;
		}
	} else {
		bool any_reactive = false;

		if (g_led_ctx->effect[0] == 4U) {
			g_led_ctx->reactive_rgb[0] = g_rgb_black;
			any_reactive = true;
		}
		if (g_led_ctx->effect[1] == 4U) {
			g_led_ctx->reactive_rgb[1] = g_rgb_black;
			any_reactive = true;
		}
		if (g_led_ctx->effect[2] == 4U) {
			g_led_ctx->reactive_rgb[2] = g_rgb_black;
			any_reactive = true;
		}
		if (any_reactive) {
			g_led_ctx->event_step = 64U;
		}
	}
}

/* @mram 0x0E089BB0..0x0E089C3C cat=82 */
__noinline static void led_charge_timeout_tick(void)
{
	uint8_t prof = g_sys_cfg.active_profile;

	if (prof >= P723_NUM_PROFILES) {
		prof = 0U;
	}

	if (p723_sf_test(P723_SF_BIT_IN_SLEEP)) {
		g_led_ctx->event_active = 1U;
	} else if (p723_sf_test(P723_SF_BIT_VBUS) &&
		   ((((g_conn_mode & P723_CONN_MODE_USB) != 0U) &&
		     !p723_sf_test(P723_SF_BIT_USB_SUSPEND)) ||
		    (g_led_chg_timer < 0x178U)) &&
		   ((g_batt_pct <= 99U) ||
		    (g_profiles_ram[prof].led_full_charge_en != 0U))) {
		g_led_chg_timer++;
	} else {
		g_led_ctx->event_active = 0U;
		g_led_chg_done = 1U;
		if ((g_batt_pct > 99U) && (g_profiles_ram[prof].led_full_charge_en == 0U)) {
			*g_led_ctx->out_rgb = g_rgb_black;
		}
	}
}

/* @mram 0x0E089C3C..0x0E089CBC cat=82 */
__noinline static void led_breathe_step_override(struct p723_led_ctx *ctx)
{
	uint8_t step = ctx->override_step;
	uint8_t next = (uint8_t)(step + 1U);
	uint16_t scale;
	struct p723_rgb out;

	if (step <= 0x5DU) {
		if (step <= 0x3FU) {
			scale = (uint16_t)((64U - step) << 2);
		} else {
			scale = 0U;
		}
	} else if (step <= 0xBBU) {
		uint8_t s2 = (uint8_t)(step - 0x5EU);

		if (s2 <= 0x3FU) {
			uint32_t a = (uint16_t)((64U - s2) << 2);
			uint32_t b = 256U - a;

			scale = (uint16_t)b;
		} else {
			scale = 256U;
		}
	} else {
		scale = 256U;
	}

	if (next > 0xBBU) {
		next = 0U;
	}

	ctx->override_step = next;
	out.r = (uint8_t)(((int)ctx->override_rgb.r * (int)scale) >> 8);
	out.g = (uint8_t)(((int)ctx->override_rgb.g * (int)scale) >> 8);
	out.b = (uint8_t)(((int)ctx->override_rgb.b * (int)scale) >> 8);
	*ctx->out_rgb = out;
}

/* @mram 0x0E089CBC..0x0E089D14 cat=82 */
__noinline static void led_override_tick(struct p723_led_ctx *ctx)
{
	switch (ctx->override_mode) {
	case 1U:
		if (g_led_timers[3] >= 2000U) {
			ctx->override_mode = 0U;
			g_led_timers[3] = 0U;
			g_led_ctx->override_active = 0U;
			*g_led_ctx->out_rgb = g_rgb_black;
			led_reactive_clear();
		} else if ((g_led_timers[3] & 2U) != 0U) {
			led_breathe_step_override(ctx);
		}
		break;

	case 2U:
		if (g_led_timers[3] > 1U) {
			g_led_timers[3] = 0U;
			led_breathe_step_override(ctx);
		}
		break;

	default:
		break;
	}
}

/* @mram 0x0E089D14..0x0E089DA0 cat=83 */
__noinline static struct p723_rgb led_breathe_step_zone(struct p723_led_ctx *ctx,
							uint8_t zone)
{
	uint8_t step = ctx->breathe_step[zone];
	uint8_t next = (uint8_t)(step + 1U);
	uint16_t scale = 256U;
	struct p723_rgb out;

	if (step <= 0x5DU) {
		if (step <= 0x3FU) {
			scale = (uint16_t)((64U - step) << 2);
		} else {
			scale = 0U;
		}
	} else {
		if (step <= 0xBBU) {
			uint8_t s2 = (uint8_t)(step - 0x5EU);

			if (s2 <= 0x3FU) {
				uint32_t a = (uint16_t)((64U - s2) << 2);
				uint32_t b = 256U - a;

				scale = (uint16_t)b;
				goto done;
			}
		}
		if ((next > 0xBBU)) {
			next = 0U;
		}
	}

done:
	ctx->breathe_step[zone] = next;
	out.r = (uint8_t)(((int)ctx->base_rgb[zone].r * (int)scale) >> 8);
	out.g = (uint8_t)(((int)ctx->base_rgb[zone].g * (int)scale) >> 8);
	out.b = (uint8_t)(((int)ctx->base_rgb[zone].b * (int)scale) >> 8);
	return out;
}

/* ============================================================================
 * Main Zone Effect State Machine & Initialization (#84..#91)
 * ========================================================================== */

/* @mram 0x0E089DA0..0x0E08A04C cat=84 */
__noinline void led_effect_sm(struct p723_led_ctx *ctx, uint8_t zone)
{
	struct p723_rgb rgb;

	switch (ctx->effect[zone]) {
	case 0U: /* Static */
		if (g_led_timers[zone] > 29U) {
			struct p723_rgb c0;

			g_led_timers[zone] = 0U;
			c0 = ctx->base_rgb[zone];
			if (unlikely(zone == 0U) || (zone == 3U)) {
				*ctx->out_rgb = c0;
			}
		}
		break;

	case 1U: /* Breathing */
		if (g_led_timers[zone] > 29U) {
			g_led_timers[zone] = 0U;
			rgb = led_breathe_step_zone(ctx, zone);
			if (unlikely(zone == 0U) || (zone == 3U)) {
				*ctx->out_rgb = rgb;
			}
		}
		break;

	case 2U: /* Color cycle (HSV rainbow) */
		if (g_led_timers[zone] > 30U) {
			g_led_timers[zone] = 0U;
			if (zone == 3U) {
				g_led_rainbow_div++;
				if ((g_led_rainbow_div <= 3U)) {
					struct p723_rgb rgb;

					ctx->hsv[3].s = 0xFFU;
					ctx->hsv[3].v = (uint8_t)((ctx->brightness[3] * 255) >> 7);
					rgb = led_hsv_to_rgb(ctx->hsv[3]);
					ctx->hsv[3].h++;
					*ctx->out_rgb = rgb;
				} else if ((g_led_rainbow_div == 4U)) {
					g_led_timers[3] = 30U;
				} else {
					struct p723_rgb rgb;

					ctx->hsv[3].s = 0xFFU;
					ctx->hsv[3].v = (uint8_t)((ctx->brightness[3] * 255) >> 7);
					rgb = led_hsv_to_rgb(ctx->hsv[3]);
					g_led_rainbow_div = 0U;
					ctx->hsv[3].h++;
					*ctx->out_rgb = rgb;
				}
			} else {
				struct p723_rgb rgb;

				ctx->hsv[zone].s = 0xFFU;
				ctx->hsv[zone].v = (uint8_t)((ctx->brightness[zone] * 255) >> 7);
				rgb = led_hsv_to_rgb(ctx->hsv[zone]);
				ctx->hsv[zone].h++;
				if (zone == 0U) {
					struct p723_rgb *out = ctx->out_rgb;

					out->b = rgb.b;
					memcpy(out, &rgb, 2U);
				}
			}
		}
		break;

	case 4U: /* Reactive fade (non-linear quadratic gamma from base_rgb) */
		if (g_led_timers[zone] > 34U) {
			uint32_t gamma = 0U;

			g_led_timers[zone] = 0U;

			if ((ctx->reactive_rgb[zone].r | ctx->reactive_rgb[zone].g |
			     ctx->reactive_rgb[zone].b) == 0U) {
				ctx->event_step = 64U;
			} else if (ctx->event_step < 64U) {
				uint32_t scale = (uint32_t)(64U - ctx->event_step) << 2;

				gamma = (scale * scale) >> 8;
				ctx->event_step = (uint8_t)(ctx->event_step + 1U);
			}

			rgb.r = (uint8_t)(((uint32_t)ctx->base_rgb[zone].r * gamma) >> 8);
			rgb.g = (uint8_t)(((uint32_t)ctx->base_rgb[zone].g * gamma) >> 8);
			rgb.b = (uint8_t)(((uint32_t)ctx->base_rgb[zone].b * gamma) >> 8);
			if (gamma == 0U) {
				ctx->reactive_rgb[zone] = g_rgb_black;
			}

			if (unlikely(zone == 0U) || (zone == 3U)) {
				*ctx->out_rgb = rgb;
			}
		}
		break;

	case 6U: /* Battery level breathing */
		if ((g_led_timers[zone] > 29U)) {
			uint8_t r = 0U;
			uint8_t g = 0U;
			uint8_t b = 0U;
			uint8_t bri;

			g_led_timers[zone] = 0U;
			if ((g_batt_pct > 79U)) {
				g = 0xFFU;
			} else if (g_batt_pct <= 20U) {
				r = 0xFFU;
			} else {
				b = 0xFFU;
			}

			bri = g_led_ctx->brightness[zone];
			g_led_ctx->base_rgb[zone].r = (uint8_t)((bri * r) >> 7);
			g_led_ctx->base_rgb[zone].g = (uint8_t)((bri * g) >> 7);
			g_led_ctx->base_rgb[zone].b = (uint8_t)((bri * b) >> 7);

			rgb = led_breathe_step_zone(ctx, zone);
			if (unlikely(zone == 0U) || (zone == 3U)) {
				*ctx->out_rgb = rgb;
			}
		}
		break;

	case 0xF0U: /* Off */
		if (g_led_timers[zone] > 99U) {
			g_led_timers[zone] = 0U;
			*g_led_ctx->out_rgb = g_rgb_black;
		}
		break;

	case 0xFDU: /* Direct RGB (Aura Sync) */
		*ctx->out_rgb = g_led_direct_rgb;
		break;

	default:
		break;
	}
}

/* @mram 0x0E08A04C..0x0E08A0F4 cat=85 */
__noinline void led_engine_init(void)
{
	struct p723_led_ctx *ctx = &g_led_ctx_buf;

	g_led_ctx = ctx;
	ctx->out_rgb = &g_led_out_rgb;
	ctx->zone_mode = 3U;

	for (uint32_t i = 0U; i < 4U; i++) {
		ctx->brightness[i] = 0U;
		ctx->speed[i] = 1U;
		ctx->dir[i] = 0U;
		ctx->extra[i] = 1U;
		ctx->hsv[i].h = 0U;
		ctx->hsv[i].s = 0xFFU;
		ctx->hsv[i].v = 0xFFU;
	}

	ctx->effect[3] = 0U;
	ctx->base_rgb[3] = g_rgb_black;
	ctx->reactive_rgb[3] = g_rgb_black;
	s_led_idle_dim_ms = 0U;
	s_led_idle_dimmed = 0U;
	s_led_idle_restore = 0U;

	batt_set_low_warn(20U);

	if (p723_sf_test(P723_SF_BIT_PAIRING)) {
		switch (g_conn_mode & P723_CONN_MODE_BLE) {
		case 1U:
			ctx = g_led_ctx;
			ctx->event_active = 1U;
			ctx->event_mode = 1U;
			ctx->event_step = 0U;
			ctx->event_rgb.r = 0U;
			ctx->event_rgb.g = 0U;
			ctx->event_rgb.b = 0xFFU;
			*ctx->out_rgb = g_rgb_black;
			g_led_timers[0] = 0U;
			g_led_timers[1] = 0U;
			g_led_timers[2] = 0U;
			g_led_timers[3] = 0U;
			break;
		default:
			break;
		}
	}
}

/* @mram 0x0E08A0F4..0x0E08A134 cat=86 */
__noinline void led_reactive_trigger(void)
{
	led_idle_dim_notify_activity();
	if (g_led_ctx->event_active == 0U) {
		for (int i = 0; i < 4; i++) {
			if (g_led_ctx->effect[i] == 4U) {
				g_led_ctx->reactive_rgb[i] = g_led_ctx->base_rgb[i];
				g_led_ctx->event_step = 0U;
			}
		}
	}
}

/* @mram 0x0E08A134..0x0E08A184 cat=87 */
__noinline void led_set_pairing_mode(uint8_t mode, uint8_t is_green)
{
	struct p723_led_ctx *ctx = g_led_ctx;
	uint8_t b = 0xFFU;
	uint8_t g = 0U;

	if (is_green == 1U) {
		b = 0U;
		g = 0xFFU;
	}

	ctx->event_active = 1U;
	ctx->event_mode = mode;
	ctx->event_step = 0U;
	ctx->event_rgb.r = 0U;
	ctx->event_rgb.g = g;
	ctx->event_rgb.b = b;
	*ctx->out_rgb = g_rgb_black;
	memset(g_led_timers, 0, sizeof(g_led_timers));
}

/* @mram 0x0E08A184..0x0E08A1E0 cat=88 */
__noinline void led_set_connected_flash(void)
{
	uint8_t b = 0U;
	uint8_t g = 0xFFU;
	struct p723_rgb *out;

	if (g_led_ctx == NULL) {
		return;
	}

	if ((g_conn_mode & P723_CONN_MODE_BLE) != 0U) {
		b = 0xFFU;
		g = 0U;
	}

	g_led_ctx->event_step = 0U;
	g_led_timers[0] = 0U;
	g_led_timers[1] = 0U;
	g_led_timers[2] = 0U;
	g_led_timers[3] = 0U;
	g_led_pair_timer = 0U;

	out = g_led_ctx->out_rgb;
	out->r = 0U;
	out->g = g;
	out->b = b;
	g_led_ctx->event_mode = 10U;
	g_led_ctx->event_active = 1U;
}

/* @mram 0x0E08A1E0..0x0E08A228 cat=89 */
__noinline void led_set_direct_rgb(uint8_t zone, const struct p723_rgb *rgb)
{
	uint8_t eff = g_led_ctx->effect[3];

	if (unlikely(eff == 0xFCU)) {
		return;
	}

	if (unlikely(eff != 0xFDU) || (g_led_ctx->zone_mode != 3U)) {
		g_led_ctx->zone_mode = 3U;
		g_led_ctx->effect[3] = 0xFDU;
		g_led_direct_rgb = g_rgb_black;
	}

	if (zone == 0U) {
		g_led_direct_rgb = *rgb;
	}
}

/* @mram 0x0E08A228..0x0E08A28C cat=90 */
__noinline void led_set_override_mode(uint8_t mode, struct p723_rgb rgb)
{
	struct p723_led_ctx *ctx = g_led_ctx;

	if (ctx->override_mode != mode) {
		ctx->override_step = 0U;
		g_led_timers[0] = 0U;
		g_led_timers[1] = 0U;
		g_led_timers[2] = 0U;
		g_led_timers[3] = 0U;
	}

	ctx->override_mode = mode;
	ctx->override_rgb = rgb;
	ctx->override_active = (mode != 0U);

	if (likely(mode == 0U)) {
		g_led_timers[0] = 0U;
		g_led_timers[1] = 0U;
		g_led_timers[2] = 0U;
		g_led_timers[3] = 0U;
		*ctx->out_rgb = g_rgb_black;
		led_reactive_clear();
	}
}

/* @mram 0x0E08A28C..0x0E08A2A0 cat=91 */
__noinline void led_clear_event_active(void)
{
	if (g_led_ctx != NULL) {
		g_led_ctx->event_active = 0U;
		g_led_ctx->event_prio_lock = 0U;
	}
}

/* ============================================================================
 * Event / Status Indicator State Machine (#92..#103)
 * ========================================================================== */

/* @mram 0x0E08A2A0..0x0E08A390 cat=92 */
__noinline void led_set_event_mode(uint8_t mode, struct p723_rgb rgb)
{
	struct p723_led_ctx *ctx = g_led_ctx;

	switch (mode) {
	case 13U:
		g_led_ev_lock = 1U;
		break;
	case 14U:
		g_led_ev_lock = 1U;
		break;
	case 11U:
	case 12U:
		p723_sf_set(P723_SF_BIT_FACTORY_LOCK2);
		break;
	case 4U:
	case P723_LED_EV_BATT_GAUGE:
		p723_sf_set(P723_SF_BIT_LED_EV_LOCK);
		break;
	case 9U:
		ctx->event_prio_lock = 1U;
		break;
	default:
		p723_sf_clear(P723_SF_BIT_LED_EV_LOCK);
		p723_sf_clear(P723_SF_BIT_FACTORY_LOCK2);
		g_led_ev_lock = 0U;
		ctx->event_prio_lock = 0U;
		break;
	}

	ctx->event_mode = mode;
	ctx->event_rgb = rgb;
	g_led_timers[0] = 0U;
	g_led_timers[1] = 0U;
	g_led_timers[2] = 0U;
	g_led_timers[3] = 0U;
	ctx->event_step = 0U;
	ctx->event_active = (mode != 0U);

	if (mode != 0U) {
		return;
	}

	*ctx->out_rgb = g_rgb_black;
	led_reactive_clear();
}

/* @mram 0x0E08A390..0x0E08A6E8 cat=92,93,94 */
__noinline static void led_event_effect_tick(struct p723_led_ctx *ctx)
{
	switch (ctx->event_mode) {
	case 1U: /* Pairing blink (500 ms) */
		if (g_led_timers[3] >= 500U) {
			uint8_t step = (uint8_t)(ctx->event_step + 1U);

			ctx->event_step = step;
			g_led_timers[3] = 0U;
			if (((step & 1U) != 0U)) {
				*ctx->out_rgb = ctx->event_rgb;
			} else {
				*ctx->out_rgb = g_rgb_black;
			}
		}
		break;

	case 2U: /* Charging breathe / full-charge solid green */
		if (g_led_timers[3] > 29U) {
			g_led_timers[3] = 0U;
			if ((g_batt_pct > 99U)) {
				uint8_t prof = g_sys_cfg.active_profile;
				struct p723_rgb *_out = g_led_ctx->out_rgb;

				if (prof >= P723_NUM_PROFILES) {
					prof = 0U;
				}
				if ((g_profiles_ram[prof].led_full_charge_en == 0U)) {
					*_out = g_rgb_black;
				} else {
					*_out = g_rgb_green;
				}
			} else {
				uint8_t step = ctx->event_step;
				uint8_t next = (uint8_t)(step + 1U);
				uint16_t scale = 256U;
				struct p723_rgb out;

				if (step <= 0x5DU) {
					if (step <= 0x3FU) {
						scale = (uint16_t)((64U - step) << 2);
					} else {
						scale = 0U;
					}
				} else {
					if (step <= 0xBBU) {
						uint8_t s2 = (uint8_t)(step - 0x5EU);

						if ((s2 <= 0x3FU)) {
							uint32_t a = (uint16_t)((64U - s2) << 2);
							uint32_t b = 256U - a;

							scale = (uint16_t)b;
							goto c2_done;
						}
					}
					if ((next > 0xBBU)) {
						next = 0U;
					}
				}
c2_done:
				ctx->event_step = next;
				out.r = (uint8_t)(((int)ctx->event_rgb.r * (int)scale) >> 8);
				out.g = (uint8_t)(((int)ctx->event_rgb.g * (int)scale) >> 8);
				out.b = (uint8_t)(((int)ctx->event_rgb.b * (int)scale) >> 8);
				*ctx->out_rgb = out;
			}
		}
		break;

	case 3U: /* Low-battery warning flash */
		if ((g_led_timers[3] == 750U)) {
			uint8_t step = (uint8_t)(ctx->event_step + 1U);

			ctx->event_step = step;
			if ((step & 1U) != 0U) {
				*ctx->out_rgb = g_led_ctx->event_rgb;
			} else {
				*ctx->out_rgb = g_rgb_black;
			}
		} else if (g_led_timers[3] >= 1000U) {
			uint8_t step = (uint8_t)(ctx->event_step + 1U);

			ctx->event_step = step;
			g_led_timers[3] = 0U;
			if (((step & 1U) != 0U)) {
				*ctx->out_rgb = g_led_ctx->event_rgb;
			} else {
				*ctx->out_rgb = g_rgb_black;
			}
		}
		break;

	case 4U: /* 1-blink confirmation (1000 ms) */
		if (g_led_timers[3] == 1U) {
			struct p723_rgb _c = ctx->event_rgb;
			*ctx->out_rgb = _c;
		} else if (g_led_timers[3] == 750U) {
			*ctx->out_rgb = g_rgb_black;
		} else if (g_led_timers[3] == 1000U) {
			led_set_event_mode(0U, g_rgb_black);
		}
		break;

	case 5U: /* Solid event color */
	{
		struct p723_rgb _c = ctx->event_rgb;
		*ctx->out_rgb = _c;
		break;
	}

	case 6U: /* Solid event color */
	{
		struct p723_rgb _c = ctx->event_rgb;
		*ctx->out_rgb = _c;
		break;
	}

	case 7U: /* Solid event color */
	{
		struct p723_rgb _c = ctx->event_rgb;
		*ctx->out_rgb = _c;
		break;
	}

	case 8U: /* Live meter mode */
		if ((ctx->event_step > 29U)) {
			struct p723_rgb _c = ctx->meter_rgb;

			ctx->event_step = 0U;
			*ctx->out_rgb = _c;
		} else {
			ctx->event_step++;
		}
		break;

	case 9U: /* Deferred BLE slot switch commit after 1000 ms (zero-reboot) */
		if ((g_led_timers[3] >= 1000U)) {
			ctx->event_prio_lock = 0U;
			ctx->event_active = 0U;
			ctx->event_mode = 0U;
			ctx->event_step = 0U;
			*ctx->out_rgb = g_rgb_black;
			g_led_timers[0] = 0U;
			g_led_timers[1] = 0U;
			g_led_timers[2] = 0U;
			g_led_timers[3] = 0U;
			p723_sf_clear(P723_SF_BIT_LED_EV_LOCK);
			p723_sf_clear(P723_SF_BIT_FACTORY_LOCK2);
			g_led_ev_lock = 0U;
			ble_slot_switch_commit();
		} else {
			struct p723_rgb _c = ctx->event_rgb;
			*ctx->out_rgb = _c;
		}
		break;

	case 10U: /* Connected solid indicator (3000 ms) */
	{
		uint8_t active_id = g_bt_active_id;
		bool ble_unbonded = ((g_conn_mode & P723_CONN_MODE_BLE) != 0U) &&
				    ((active_id >= P723_BLE_ID_COUNT) ||
				     (g_bt_bonded_flags[active_id] == 0U));

		if ((g_led_timers[3] > 2999U) || ble_unbonded) {
			p723_sf_clear(P723_SF_BIT_PAIRING);
			g_led_ctx->event_active = 0U;
			g_led_ctx->event_step = 0U;
			*g_led_ctx->out_rgb = g_rgb_black;
			g_led_timers[0] = 0U;
			g_led_timers[1] = 0U;
			g_led_timers[2] = 0U;
			g_led_timers[3] = 0U;
			if ((g_batt_pct <= g_batt_warn_pct) && (g_batt_warn_pct != 0U)) {
				p723_sf_clear(P723_SF_BIT_LED_EV_LOCK);
				p723_sf_clear(P723_SF_BIT_FACTORY_LOCK2);
				g_led_ev_lock = 0U;
				g_led_ctx->event_rgb = g_rgb_low_warn;
				g_led_ctx->event_mode = 3U;
				g_led_ctx->event_step = 0U;
				g_led_ctx->event_active = 1U;
			}
		}
		break;
	}

	case 11U: /* Continuous blink (750 ms / 1000 ms) */
		if ((g_led_timers[3] == 1U) ||
		    (g_led_timers[3] == 750U)) {
			uint8_t step = (uint8_t)(ctx->event_step + 1U);

			ctx->event_step = step;
			if ((step & 1U) != 0U) {
				*ctx->out_rgb = g_led_ctx->event_rgb;
			} else {
				*ctx->out_rgb = g_rgb_black;
			}
		} else if (g_led_timers[3] >= 1000U) {
			g_led_timers[3] = 0U;
		}
		break;

	case 12U: /* 2-blink confirmation + sleep readiness check */
		if ((g_led_timers[3] == 1U)) {
			struct p723_rgb _c = ctx->event_rgb;
			*ctx->out_rgb = _c;
		} else if (g_led_timers[3] == 750U) {
			*ctx->out_rgb = g_rgb_black;
		} else if (g_led_timers[3] == 1000U) {
			struct p723_rgb _c = ctx->event_rgb;
			*ctx->out_rgb = _c;
		} else if (g_led_timers[3] == 1750U) {
			*ctx->out_rgb = g_rgb_black;
		} else if (g_led_timers[3] == 2000U) {
			led_set_event_mode(0U, g_rgb_black);
			if (buttons_wheel_sub_23004a4c() != 0) {
				pm_init_state();
			}
		}
		break;

	case 13U:
	case 14U: /* 3-blink confirmation (3000 ms) */
		if (g_led_timers[3] == 1U) {
			struct p723_rgb _c = ctx->event_rgb;
			*ctx->out_rgb = _c;
		} else if (g_led_timers[3] == 750U) {
			*ctx->out_rgb = g_rgb_black;
		} else if (g_led_timers[3] == 1000U) {
			struct p723_rgb _c = ctx->event_rgb;
			*ctx->out_rgb = _c;
		} else if (g_led_timers[3] == 1750U) {
			*ctx->out_rgb = g_rgb_black;
		} else if (g_led_timers[3] == 2000U) {
			struct p723_rgb _c = ctx->event_rgb;
			*ctx->out_rgb = _c;
		} else if (g_led_timers[3] == 2750U) {
			*ctx->out_rgb = g_rgb_black;
		} else if (g_led_timers[3] == 3000U) {
			led_set_event_mode(0U, g_rgb_black);
		}
		break;

	case P723_LED_EV_BATT_GAUGE: /* Instant Battery % HSV Gauge (200 ms in + 1300 ms solid + 300 ms out) */
	{
		uint32_t t = g_led_timers[3];

		if (t >= 1800U) {
			led_set_event_mode(0U, g_rgb_black);
		} else if (t < 200U) {
			struct p723_rgb out;

			out.r = (uint8_t)(((uint32_t)ctx->event_rgb.r * t) / 200U);
			out.g = (uint8_t)(((uint32_t)ctx->event_rgb.g * t) / 200U);
			out.b = (uint8_t)(((uint32_t)ctx->event_rgb.b * t) / 200U);
			*ctx->out_rgb = out;
		} else if (t < 1500U) {
			struct p723_rgb _c = ctx->event_rgb;

			*ctx->out_rgb = _c;
		} else {
			uint32_t rem = 1800U - t;
			struct p723_rgb out;

			out.r = (uint8_t)(((uint32_t)ctx->event_rgb.r * rem) / 300U);
			out.g = (uint8_t)(((uint32_t)ctx->event_rgb.g * rem) / 300U);
			out.b = (uint8_t)(((uint32_t)ctx->event_rgb.b * rem) / 300U);
			*ctx->out_rgb = out;
		}
		break;
	}

	default:
		break;
	}
}

void led_trigger_batt_gauge(void)
{
	struct p723_led_ctx *ctx = g_led_ctx;

	if (ctx == NULL) {
		return;
	}
	if ((ctx->event_prio_lock != 0U) ||
	    p723_sf_test(P723_SF_BIT_PAIRING) ||
	    p723_sf_test(P723_SF_BIT_FACTORY_LOCK2) ||
	    p723_sf_test(P723_SF_BIT_DPI_SLEEP_LCK)) {
		return;
	}

	uint8_t pct = g_batt_pct;
	if (pct > 100U) {
		pct = 100U;
	}

	/* led_hsv_to_rgb uses 0..255 hue (region = h / 43):
	 *   0% -> h =  0 (  0 deg = Pure Red)
	 *  50% -> h = 43 ( 60 deg = Pure Yellow)
	 * 100% -> h = 86 (120 deg = Pure Green)
	 */
	struct p723_hsv hsv = {
		.h = (uint8_t)(((uint32_t)pct * 86U + 50U) / 100U),
		.s = 0xFFU,
		.v = 0xFFU,
	};
	struct p723_rgb rgb = led_hsv_to_rgb(hsv);

	led_idle_dim_notify_activity();
	led_set_event_mode(P723_LED_EV_BATT_GAUGE, rgb);
}

/* @mram 0x0E08A6E8..0x0E08A760 cat=95 */
__noinline void led_engine_tick(struct p723_led_ctx *ctx)
{
	if (ctx == NULL) {
		return;
	}

	for (uint32_t i = 0U; i < 4U; i++) {
		g_led_timers[i]++;
	}

	/* Battery-only 25 s RGB idle auto-dim (never dims events, charging, Aura Sync, or USB) */
	bool on_battery = ((g_conn_mode & P723_CONN_USB) == 0U) &&
			  !batt_is_charging() &&
			  !p723_sf_test(P723_SF_BIT_VBUS);
	uint8_t active_eff = (ctx->zone_mode == 3U) ? ctx->effect[3] : ctx->effect[0];
	bool ambient_dimmable = on_battery &&
				(ctx->event_active == 0U) &&
				(ctx->event_prio_lock == 0U) &&
				(ctx->override_active == 0U) &&
				(active_eff != 0xFDU) &&
				(active_eff != 0xF0U);

	uint8_t do_restore = 0U;
	unsigned int key = irq_lock();
	if (!ambient_dimmable) {
		if (s_led_idle_dimmed != 0U) {
			do_restore = 1U;
		}
		s_led_idle_dim_ms = 0U;
		s_led_idle_dimmed = 0U;
	} else {
		if (s_led_idle_dim_ms < 25000U) {
			s_led_idle_dim_ms++;
		}
		if (s_led_idle_dim_ms >= 25000U) {
			s_led_idle_dimmed = 1U;
		}
	}
	if (s_led_idle_restore != 0U) {
		s_led_idle_restore = 0U;
		do_restore = 1U;
	}
	uint8_t is_dimmed = s_led_idle_dimmed;
	irq_unlock(key);

	if ((do_restore != 0U) &&
	    (ctx->event_active == 0U) &&
	    (ctx->event_prio_lock == 0U) &&
	    (ctx->override_active == 0U)) {
		g_led_timers[0] = 35U;
		g_led_timers[1] = 35U;
		g_led_timers[2] = 35U;
		g_led_timers[3] = 35U;
	}

	if (ctx->event_prio_lock != 0U) {
		led_event_effect_tick(ctx);
	} else if (ctx->override_active != 0U) {
		if (ctx->event_active != 0U) {
			switch (ctx->event_mode) {
			case 1U:
			case 4U:
			case 8U:
			case 11U:
			case 12U:
			case 13U:
			case 14U:
			case P723_LED_EV_BATT_GAUGE:
				ctx->override_active = 0U;
				led_event_effect_tick(ctx);
				break;
			default:
				led_override_tick(ctx);
				break;
			}
		} else {
			led_override_tick(ctx);
		}
	} else if (ctx->event_active != 0U) {
		led_event_effect_tick(ctx);
	} else if (is_dimmed != 0U) {
		*ctx->out_rgb = g_rgb_black;
	} else if (ctx->zone_mode == 3U) {
		led_effect_sm(ctx, 3U);
	} else {
		led_effect_sm(ctx, 0U);
		led_effect_sm(ctx, 1U);
		led_effect_sm(ctx, 2U);
	}
}

/* @mram 0x0E08A760..0x0E08A78C cat=96 */
__noinline void led_enter_meter_mode(struct p723_rgb rgb)
{
	struct p723_led_ctx *ctx = g_led_ctx;

	ctx->event_rgb = rgb;
	ctx->event_active = 1U;
	ctx->event_mode = 8U;
	ctx->event_step = 0U;
}

/* @mram 0x0E08A78C..0x0E08A800 cat=97 */
__noinline void led_set_meter_value(uint32_t val, uint32_t max_val)
{
	struct p723_led_ctx *ctx = g_led_ctx;

	if ((max_val == 0U) || (ctx == NULL)) {
		return;
	}

	if ((ctx->event_active != 0U) && (ctx->event_mode == 8U)) {
		struct p723_hsv hsv;
		uint8_t hue;

		if (val >= max_val) {
			hue = 0U;
		} else if (val == 0U) {
			hue = 0xABU;
		} else {
			uint32_t scaled = (val * (0x2AC00U / max_val)) >> 10;
			uint8_t clamped = (uint8_t)(scaled & 0xFFU);

			if (clamped >= 0xABU) {
				clamped = 0xABU;
			}
			hue = (uint8_t)(0xABU - clamped);
		}

		hsv.h = hue;
		hsv.s = 0xFFU;
		hsv.v = 0xFFU;
		ctx->meter_rgb = led_hsv_to_rgb(hsv);
	}
}

/* @mram 0x0E08A800..0x0E08A8D8 cat=98 */
__noinline void led_apply_zone_cfg(uint8_t zone, p723_led_cfg_t cfg)
{
	if ((zone >= 4U) || (g_led_ctx == NULL)) {
		return;
	}

	uint32_t idx = (zone < 3U) ? zone : 0U;
	const struct p723_led_zone_cfg *zc = &cfg.zone_cfg[idx];
	uint8_t bri;

	g_led_ctx->zone_mode = cfg.zone_mode;
	bri = (uint8_t)(((uint32_t)zc->brightness_pct << 7) / 100U);

	g_led_ctx->effect[zone] = zc->effect;
	g_led_ctx->brightness[zone] = bri;
	g_led_ctx->base_rgb[zone].r = (uint8_t)((bri * zc->r) >> 7);
	g_led_ctx->base_rgb[zone].g = (uint8_t)((bri * zc->g) >> 7);
	g_led_ctx->base_rgb[zone].b = (uint8_t)((bri * zc->b) >> 7);
	g_led_ctx->extra[zone] = zc->extra;
	g_led_ctx->speed[zone] = zc->speed;
	g_led_ctx->dir[zone] = zc->dir;

	for (int i = 0; i < 4; i++) {
		g_led_ctx->breathe_step[i] = 0U;
		g_led_ctx->hsv[i].h = 0U;
	}

	if (g_led_ctx->event_active == 0U) {
		g_led_timers[0] = 0U;
		g_led_timers[1] = 0U;
		g_led_timers[2] = 0U;
		g_led_timers[3] = 0U;
	}

	if ((g_led_ctx->zone_mode == 3U) && (g_led_ctx->effect[3] == 0xF0U)) {
		*g_led_ctx->out_rgb = g_rgb_black;
	}
	led_idle_dim_notify_activity();
}

/* @mram 0x0E08A8D8..0x0E08A8E4 cat=99 */
__noinline uint8_t led_is_chg_done(void)
{
	return g_led_chg_done;
}

/* @mram 0x0E08A8E4..0x0E08A8F4 cat=100 */
__noinline uint8_t led_get_sync_breathe_step(void)
{
	return g_led_ctx->breathe_step[3];
}

/* @mram 0x0E08A8F4..0x0E08A904 cat=101 */
__noinline void led_set_sync_breathe_step(uint8_t step)
{
	g_led_ctx->breathe_step[3] = step;
}

/* @mram 0x0E08A904..0x0E08A914 cat=102 */
__noinline uint8_t led_get_sync_hue(void)
{
	return g_led_ctx->hsv[3].h;
}

/* @mram 0x0E08A914..0x0E08A924 cat=103 */
__noinline void led_set_sync_hue(uint8_t hue)
{
	g_led_ctx->hsv[3].h = hue;
}

/* @mram 0x0E08A924..0x0E08AB0C cat=103 */
__noinline void led_battery_status_update(void)
{
	uint8_t pct = g_batt_pct;
	uint32_t prev_state = g_led_batt_state;

	/* Reset charge-LED timer when unplugged so live BLE replugs show the 6 s breathe */
	if (!p723_sf_test(P723_SF_BIT_VBUS)) {
		g_led_chg_timer = 0U;
		g_led_chg_done = 0U;
	}

	if (p723_sf_test(P723_SF_BIT_CUTOFF_DIAG) ||
	    p723_sf_test(P723_SF_BIT_DEMO_OPT_TEST) ||
	    p723_sf_test(P723_SF_BIT_LED_EV_LOCK) ||
	    p723_sf_test(P723_SF_BIT_DPI_SLEEP_LCK) ||
	    p723_sf_test(P723_SF_BIT_PAIRING) ||
	    p723_sf_test(P723_SF_BIT_FACTORY_LOCK2) ||
	    (g_led_ev_lock != 0U) ||
	    (g_led_ctx->event_prio_lock != 0U) ||
	    (((g_conn_mode & P723_CONN_MODE_USB) != 0U) &&
	     !p723_sf_test(P723_SF_BIT_IN_SLEEP) &&
	     (g_led_chg_done != 0U))) {
		g_led_batt_state = 0xFFU;
	} else if (p723_sf_test(P723_SF_BIT_VBUS)) {
		if (pct > 20U) {
			if (p723_sf_test(P723_SF_BIT_BATT_FULL)) {
				g_led_batt_state = 2U;
				if (prev_state != 2U) {
					led_set_event_mode(2U, g_rgb_magenta);
				}
			} else if (p723_sf_test(P723_SF_BIT_VBUS)) {
				if (pct > 79U) {
					g_led_batt_state = 3U;
					if (prev_state != 3U) {
						led_set_event_mode(2U, g_rgb_green);
					}
				} else {
					g_led_batt_state = 4U;
					if (prev_state != 4U) {
						led_set_event_mode(2U, g_rgb_blue);
					}
				}
			} else {
				g_led_batt_state = 14U;
			}
		} else {
			g_led_batt_state = 6U;
			if (prev_state != 6U) {
				if (p723_sf_test(P723_SF_BIT_BATT_FULL)) {
					led_set_event_mode(2U, g_rgb_magenta);
				} else if (p723_sf_test(P723_SF_BIT_VBUS)) {
					led_set_event_mode(2U, g_rgb_red);
				} else {
					g_led_batt_state = 7U;
				}
			}
		}
		led_charge_timeout_tick();
	} else if (p723_sf_test(P723_SF_BIT_CHARGING)) {
		if (pct > 79U) {
			g_led_batt_state = 8U;
			if (prev_state != 8U) {
				g_led_timers[0] = 0U;
				g_led_timers[1] = 0U;
				g_led_timers[2] = 0U;
				g_led_timers[3] = 0U;
				g_led_ctx->event_active = 0U;
			}
		} else if (pct > 49U) {
			g_led_batt_state = 10U;
			if (prev_state != 10U) {
				led_set_event_mode(2U, g_rgb_green);
			}
		} else if (pct > 20U) {
			g_led_batt_state = 11U;
			if (prev_state != 11U) {
				led_set_event_mode(2U, g_rgb_blue);
			}
		} else {
			g_led_batt_state = 12U;
			if (prev_state != 12U) {
				led_set_event_mode(2U, g_rgb_red);
			}
		}
	} else {
		uint8_t warn = g_batt_warn_pct;

		if ((pct <= warn) && (warn != 0U)) {
			g_led_batt_state = 13U;
			if (prev_state != 13U) {
				led_set_event_mode(3U, g_rgb_low_warn);
			}
		} else {
			g_led_batt_state = 14U;
			if (prev_state != 14U) {
				g_led_ctx->event_active = 0U;
				g_led_timers[0] = 0U;
				g_led_timers[1] = 0U;
				g_led_timers[2] = 0U;
				g_led_timers[3] = 0U;
			}
		}
	}

	pwm133_set_rgb(&g_led_out_rgb);
}

