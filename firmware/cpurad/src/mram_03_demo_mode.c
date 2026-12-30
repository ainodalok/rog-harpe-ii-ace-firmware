/*
 * ASUS ROG Harpe II Ace (P723) — Nordic nRF54H20 (cpurad)
 * TU mram_03: ASUS Retail Demo Mode State Machine
 * (0x0E088F58..0x0E08912C, 6 functions)
 */

#include <zephyr/kernel.h>
#include "p723_unified.h"

#if CONFIG_P723_RETAIL_DEMO_MODE

typedef struct {
	uint32_t motion : 1;
	uint32_t tx : 1;
	uint32_t cmd : 1;
	uint32_t rsv3_31 : 29;
} p723_demo_act_bf_t;

#define DEMO_ACT_VAL (*(volatile uint32_t *)&g_demo_ctx.activity_flags)
#define DEMO_ACT_BF  (*(volatile p723_demo_act_bf_t *)&g_demo_ctx.activity_flags)

struct p723_demo_ctx g_demo_ctx;                /* 0x230180A4 */

/* ============================================================================
 * ASUS Retail Demo Mode (#49..#54, 0x0E088F58..0x0E08912C)
 * ========================================================================== */

/* @mram 0x0E088F58..0x0E089014 cat=49 */
void demo_boot_check(void)
{
	uint16_t val;

	mram_read_misc_item(1U, &val);
	if (val == 0xFFU) {
		val = 0U;
		mram_write_misc_item(5U, &val);
	}

	p723_sf_assign(P723_SF_BIT_DEMO_OPT_TEST, (val & 1U) != 0U);

	uint32_t hold_ms = 0U;

	while (1) {
		optical_strobe_13us_start(1U);
		buttons_wheel_sub_23004c10();

		uint8_t s0 = g_optical_state[0];
		uint8_t s1 = g_optical_state[1];

		if (!p723_sf_test(P723_SF_BIT_VBUS) || s0 == 0U || s1 == 0U) {
			break;
		}

		hold_ms++;
		delay_ms_busy(1U);
		if (hold_ms == 3000U) {
			break;
		}
	}

	if (hold_ms >= 2999U) {
		bool dm = !p723_sf_test(P723_SF_BIT_DEMO_OPT_TEST);

		p723_sf_assign(P723_SF_BIT_DEMO_OPT_TEST, dm);
		val = dm ? 1U : 0U;
		mram_write_misc_item(1U, &val);
	}

	main_sub_23003e84(p723_sf_test(P723_SF_BIT_DEMO_OPT_TEST) ? 1U : 0U);
	main_sub_23003f5c("=demo");
}

/* @mram 0x0E089014..0x0E089038 cat=50 */
void demo_init(void)
{
	if (!p723_sf_test(P723_SF_BIT_DEMO_OPT_TEST)) {
		return;
	}

	profiles_sub_230035b0();
	g_demo_ctx.active = 0U;
	g_demo_ctx.activity_flags = 0U;
	g_demo_ctx.idle_ticks = 0U;
}

/* @mram 0x0E089038..0x0E089058 cat=51 */
uint32_t demo_is_active_mark_tx(void)
{
	uint32_t en = p723_sf_test(P723_SF_BIT_DEMO_OPT_TEST) ? 1U : 0U;

	if (en != 0U) {
		g_demo_ctx.activity_flags |= BIT(1);
	}
	return en;
}

/* @mram 0x0E089058..0x0E08907C cat=52 */
void demo_on_cmd(uint8_t cmd)
{
	if (!p723_sf_test(P723_SF_BIT_DEMO_OPT_TEST)) {
		return;
	}
	if (cmd == 0x12U || cmd == 0xFDU) {
		return;
	}
	g_demo_ctx.activity_flags |= BIT(2);
}

/* @mram 0x0E08907C..0x0E0890BC cat=53 */
void demo_on_motion(const struct p723_motion_pkt *pkt)
{
	if (!p723_sf_test(P723_SF_BIT_DEMO_OPT_TEST)) {
		return;
	}

	if (g_demo_ctx.last_buttons != pkt->buttons ||
	    (pkt->wheel_flags & 0x3FU) != 0U ||
	    pkt->dx != 0 ||
	    pkt->dy != 0) {
		g_demo_ctx.activity_flags |= BIT(0);
		g_demo_ctx.last_buttons = pkt->buttons;
	}
}

static void demo_check_activate(void);

/* @mram 0x0E0890BC..0x0E08912C cat=54 */
void demo_tick(void)
{
	if (!p723_sf_test(P723_SF_BIT_DEMO_OPT_TEST)) {
		return;
	}

	if (g_demo_ctx.active != 0U) {
		if ((DEMO_ACT_VAL == 0U)) {
			g_demo_ctx.idle_ticks++;
			if ((g_demo_ctx.idle_ticks > 29U)) {
				profiles_sub_230035b0();
				g_demo_ctx.active = 0U;
				DEMO_ACT_VAL = 0U;
				g_demo_ctx.idle_ticks = 0U;
				main_sub_23003f5c("DM_U");
			}
		} else {
			DEMO_ACT_VAL = 0U;
			g_demo_ctx.idle_ticks = 1U;
		}
	} else {
		demo_check_activate();
	}
}

static void demo_check_activate(void)
{
	if (DEMO_ACT_BF.tx || DEMO_ACT_BF.cmd) {
		g_demo_ctx.active = 1U;
		main_sub_23003e84((uint8_t)DEMO_ACT_VAL);
		main_sub_23003f5c("=DM_A");
	}
	DEMO_ACT_VAL = 0U;
}

#else /* !CONFIG_P723_RETAIL_DEMO_MODE */

void demo_boot_check(void)
{
}

void demo_init(void)
{
}

uint32_t demo_is_active_mark_tx(void)
{
	return 0U;
}

void demo_on_cmd(uint8_t cmd)
{
	ARG_UNUSED(cmd);
}

void demo_on_motion(const struct p723_motion_pkt *pkt)
{
	ARG_UNUSED(pkt);
}

void demo_tick(void)
{
}

#endif /* CONFIG_P723_RETAIL_DEMO_MODE */
