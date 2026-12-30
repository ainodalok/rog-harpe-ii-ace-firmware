/*
 * ASUS ROG Harpe II Ace (P723) — Nordic nRF54H20 (cpurad)
 * TU mram_03: ASUS Retail Demo Mode State Machine
 * (0x0E088F58..0x0E08912C, 6 functions)
 */

#include <zephyr/kernel.h>
#include "p723_unified.h"

typedef struct {
	uint32_t vbus : 1;
	uint32_t rf_link : 1;
	uint32_t ble_link : 1;
	uint32_t charging : 1;
	uint32_t chord_lock : 1;
	uint32_t pairing : 1;
	uint32_t demo_mode : 1;
	uint32_t rsv7_31 : 25;
} p723_demo_sys_flags_bf_t;

#define SYS_FLAGS (*(volatile p723_demo_sys_flags_bf_t *)&g_sys_flags)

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

	SYS_FLAGS.demo_mode = val;

	uint32_t hold_ms = 0U;

	while (1) {
		optical_strobe_13us_start(1U);
		buttons_wheel_sub_23004c10();

		uint8_t s0 = g_optical_state[0];
		uint8_t s1 = g_optical_state[1];

		if (!SYS_FLAGS.vbus || s0 == 0U || s1 == 0U) {
			break;
		}

		hold_ms++;
		delay_ms_busy(1U);
		if (hold_ms == 3000U) {
			break;
		}
	}

	if (hold_ms >= 2999U) {
		if (SYS_FLAGS.demo_mode) {
			SYS_FLAGS.demo_mode = 0U;
		} else {
			SYS_FLAGS.demo_mode = 1U;
		}
		val = SYS_FLAGS.demo_mode;
		mram_write_misc_item(1U, &val);
	}

	main_sub_23003e84(SYS_FLAGS.demo_mode);
	main_sub_23003f5c("=demo");
}

/* @mram 0x0E089014..0x0E089038 cat=50 */
void demo_init(void)
{
	if ((g_sys_flags & P723_FLAG_DEMO_MODE) == 0U) {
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
	uint32_t en = (g_sys_flags >> 6) & 1U;

	if (en != 0U) {
		g_demo_ctx.activity_flags |= BIT(1);
	}
	return en;
}

/* @mram 0x0E089058..0x0E08907C cat=52 */
void demo_on_cmd(uint8_t cmd)
{
	if ((g_sys_flags & P723_FLAG_DEMO_MODE) == 0U) {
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
	if (!SYS_FLAGS.demo_mode) {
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
	if (!SYS_FLAGS.demo_mode) {
		return;
	}

	if (g_demo_ctx.active != 0U) {
		if (__builtin_expect(DEMO_ACT_VAL == 0U, 1)) {
			g_demo_ctx.idle_ticks++;
			if (__builtin_expect(g_demo_ctx.idle_ticks > 29U, 1)) {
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
