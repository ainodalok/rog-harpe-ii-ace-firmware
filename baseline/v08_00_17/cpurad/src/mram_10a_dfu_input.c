/*
 * P723 (ASUS ROG Harpe II Ace, nRF54H20 cpurad)
 * DFU-Mode Mouse Sensor & Button Input Scanner (#184..#185, 0x0E08C6C8..0x0E08C88C)
 */

#include <zephyr/kernel.h>
#include <hal/nrf_gpio.h>
#include "p723_unified.h"

extern int dfu_hid1_send_report(const uint8_t *buf, uint32_t len);

/* DFU Button Pin Table (0x0E0B335C, after CSWTCH.51 @ 0x0E0B3334 under default -O2) */
static const uint32_t dfu_btn_pins[6] = { 4U, 5U, 6U, 3U, 2U, 7U };

typedef struct {
	uint8_t btns;
	int8_t  dx;
	int8_t  dy;
	int8_t  wheel;
} dfu_mouse_pkt_t;

#define DFU_MOUSE_PKT (*(volatile dfu_mouse_pkt_t *)g_dfu_mouse_pkt)

/* LIFO reverse .bss -> 0x2301A4F8..0x2301A514, 0x2301D8D4 */
static uint8_t g_dfu_btn_cnt[8];       /* 0x2301A50C */
static uint8_t g_dfu_btn_debounced[8]; /* 0x2301A504 */
static uint8_t g_dfu_btn_raw[8];       /* 0x2301A4FC */
static uint8_t g_dfu_mouse_pkt[4];     /* 0x2301A4F8 */
static uint8_t g_dfu_btn_dirty;        /* 0x2301D8D4 */

/* @mram 0x0E08C6C8..0x0E08C78C cat=184 */
__noinline void dfu_mouse_sensor_send(void)
{
	int32_t cur_x = g_sensor_cur_x;
	int32_t prev_x = g_sensor_prev_x;
	int32_t cur_y = g_sensor_cur_y;
	int32_t prev_y = g_sensor_prev_y;

	g_sensor_prev_x = (int16_t)cur_x;
	g_sensor_prev_y = (int16_t)cur_y;

	int32_t dx = cur_x - prev_x;
	int32_t dy = cur_y - prev_y;

	if (dx < -127) {
		dx = -127;
	}
	if (dy < -127) {
		dy = -127;
	}
	if (dx > 127) {
		dx = 127;
	}
	if (dy > 127) {
		dy = 127;
	}

	DFU_MOUSE_PKT.dx = (int8_t)dx;
	DFU_MOUSE_PKT.dy = (int8_t)dy;

	int8_t wheel = (int8_t)wheel_count_get();

	wheel_count_reset();
	DFU_MOUSE_PKT.wheel = wheel;

	DFU_MOUSE_PKT.btns = (uint8_t)(g_dfu_btn_debounced[0] |
				       (g_dfu_btn_debounced[1] << 1) |
				       (g_dfu_btn_debounced[2] << 2) |
				       (g_dfu_btn_debounced[3] << 3) |
				       (g_dfu_btn_debounced[4] << 4));

	if (DFU_MOUSE_PKT.dx != 0 || DFU_MOUSE_PKT.dy != 0) {
		if (dfu_hid1_send_report(g_dfu_mouse_pkt, 4U) != 0) {
			g_dfu_btn_dirty = 0U;
		}
	} else if (DFU_MOUSE_PKT.wheel != 0 || g_dfu_btn_dirty != 0U) {
		if (dfu_hid1_send_report(g_dfu_mouse_pkt, 4U) != 0) {
			g_dfu_btn_dirty = 0U;
		}
	}
}

/* @mram 0x0E08C78C..0x0E08C88C cat=185 */
__noinline void dfu_buttons_scan(void)
{
	register NRF_GPIO_Type *p1 __asm__("r4") = NRF_P1;

	p1->OUTSET = (1UL << 4);
	p1->OUTSET = (1UL << 5);
	delay_us_busy(15U);
	__asm__ volatile("" : "+r"(p1) : : "memory");

	g_optical_state[0] = (uint8_t)(!nrf_gpio_pin_read(NRF_GPIO_PIN_MAP(0, 4)));
	g_optical_state[1] = (uint8_t)(!nrf_gpio_pin_read(NRF_GPIO_PIN_MAP(0, 5)));

	p1->OUTCLR = (1UL << 5);
	p1->OUTCLR = (1UL << 4);

	for (uint32_t i = 0U; i < 6U; i++) {
		uint8_t state;

		if (i == 0U) {
			state = g_optical_state[0];
		} else if (__builtin_expect_with_probability(i == 1U, 0, 0.61)) {
			state = g_optical_state[1];
		} else {
			state = (uint8_t)(!nrf_gpio_pin_read(dfu_btn_pins[i]));
		}

		if (__builtin_expect_with_probability(g_dfu_btn_raw[i] == state, 1, 0.45)) {
			if (__builtin_expect_with_probability(g_dfu_btn_cnt[i] != 0U, 1, 0.90)) {
				g_dfu_btn_cnt[i]--;
				if (__builtin_expect_with_probability(g_dfu_btn_cnt[i] == 0U, 1, 0.90)) {
					g_dfu_btn_debounced[i] = state;
					g_dfu_btn_dirty = 1U;
					continue;
				}
			}
			continue;
		}
		g_dfu_btn_raw[i] = state;
		g_dfu_btn_cnt[i] = 19U;
	}
}

