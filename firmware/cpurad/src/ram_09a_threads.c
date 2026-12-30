/*
 * ASUS ROG Harpe II Ace (P723) — Nordic nRF54H20 (cpurad)
 * TU ram_09a: App Threads & 8K Polling Scheduler (0x23009BEC..0x2300A154)
 */

#include <errno.h>
#include <string.h>
#include "p723_unified.h"

/* Shared scheduler / RF Micro-Nap / BLE click-flush globals */
volatile uint32_t g_poll_step_8k = 8U;          /* 125 us units: 1/2/4/8/16/20 */
volatile uint8_t  g_rf_micronap_active;
volatile uint8_t  g_rf_stage1_acked;
volatile uint8_t  g_btn_edge_ble_flush;

/* File-local RF Micro-Nap & GRTC clock resync state */
static uint8_t          s_timer_in_micronap;
static volatile uint8_t s_resync_hk_clock;

/* Zero-initialized (.bss, LIFO -> 0x23013110..0x23013438) */
static struct k_thread g_poll_thread;           /* 0x230133A0 */
static struct k_timer  g_poll_timer;            /* 0x23013368 */
static struct k_thread g_sleep_thread;          /* 0x230132D0 */
static struct k_timer  g_sleep_timer;           /* 0x23013298 */
static struct k_thread g_chg_thread;            /* 0x23013200 */
static struct k_timer  g_chg_timer;             /* 0x230131C8 */
struct k_work_q g_app_workq;                    /* 0x23013110 */

/* Zero-initialized (.bss, LIFO -> 0x23018BD4..0x23018C2C, 0x2301D8B6) */
static struct k_event g_poll_event;             /* 0x23018C20 */
static struct k_event g_sleep_event;            /* 0x23018C14 */
static struct k_event g_chg_event;              /* 0x23018C08 */
static uint32_t g_poll_5ms_cnt;                 /* 0x23018C04 */
static uint32_t g_poll_10ms_cnt;                /* 0x23018C00 */
static uint32_t g_poll_100ms_cnt;               /* 0x23018BFC */
static uint32_t g_poll_1s_cnt;                  /* 0x23018BF8 */
uint32_t g_poll_rate_shift;                     /* 0x23018BF4 */
uint32_t g_btn_scan_div;                        /* 0x23018BF0 */
static uint32_t g_ble_poll_step;                /* 0x23018BEC */
static uint32_t g_ble_poll_accum;               /* 0x23018BE8 */
static struct k_work g_temp_monitor_work;       /* 0x23018BD8 */

uint8_t g_ble_report_ready;                     /* 0x2301D8B6 */

/* Thread stacks (.noinit, LIFO -> workq 0x2301DDB0, chg 0x2301E1B0, sleep 0x2301E5B0, poll 0x230205B0) */
static K_THREAD_STACK_DEFINE(g_poll_stack,  0x2000); /* 0x230205B0 */
static K_THREAD_STACK_DEFINE(g_sleep_stack, 0x2000); /* 0x2301E5B0 */
static K_THREAD_STACK_DEFINE(g_chg_stack,   0x400);  /* 0x2301E1B0 */
static K_THREAD_STACK_DEFINE(g_workq_stack, 0x400);  /* 0x2301DDB0 */

/* 0x23009BEC */
void thread_charge_monitor(void *p1, void *p2, void *p3)
{
	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	k_event_init(&g_chg_event);
	k_timer_init(&g_chg_timer, charge_timer_cb, NULL);
	k_timer_start(&g_chg_timer, K_USEC(500000), K_USEC(500000));

	for (;;) {
		(void)k_event_wait(&g_chg_event, 1U, false, K_FOREVER);
		(void)k_event_set(&g_chg_event, 0U);
		mode_sw_pullup_opt();
		dbg_uart_poll_tx();
	}
}

/* 0x23009C50 */
void charge_monitor_thread_start(void)
{
	k_thread_create(&g_chg_thread, g_chg_stack, K_THREAD_STACK_SIZEOF(g_chg_stack),
			thread_charge_monitor, NULL, NULL, NULL, 2, 0, K_NO_WAIT);
}

/* 0x23009C88 */
void charge_timer_cb(struct k_timer *timer)
{
	ARG_UNUSED(timer);
	k_event_post(&g_chg_event, 1U);
}

/* 0x23009C94 */
void sleep_mgr_enter(uint32_t period_ms)
{
	k_timer_stop(&g_poll_timer);
	(void)k_event_set(&g_poll_event, 0U);
	{
		unsigned int key = irq_lock();

		g_rf_micronap_active = 0U;
		s_timer_in_micronap = 0U;
		g_rf_stage1_acked = 0U;
		g_btn_edge_ble_flush = 0U;
		irq_unlock(key);
	}
	k_wakeup(&g_sleep_thread);
	k_timer_start(&g_sleep_timer, K_MSEC(period_ms), K_MSEC(period_ms));
	k_sleep(K_FOREVER);
	/* Re-sync GRTC housekeeping epoch on wake so sleep duration never floods dt_ms */
	s_resync_hk_clock = 1U;
}

/* 0x23009CD8 */
void sleep_mgr_exit(void)
{
	k_timer_stop(&g_sleep_timer);
	(void)k_event_set(&g_sleep_event, 0U);
	g_sleep_sensor_rest = 0U;
	k_wakeup(&g_poll_thread);
	k_sleep(K_FOREVER);
}

/* Safe thread-context handoff for esb_clock_release() from EGU020_IRQn */
void sleep_request_esb_clk_release(void)
{
	k_event_post(&g_sleep_event, BIT(1));
}

/* 0x23009D10 */
void app_threads_start(void)
{
	k_event_init(&g_poll_event);
	k_event_init(&g_sleep_event);
	k_thread_create(&g_poll_thread, g_poll_stack, K_THREAD_STACK_SIZEOF(g_poll_stack),
			thread_8k_polling, NULL, NULL, NULL, 2, 0, K_NO_WAIT);
	k_thread_create(&g_sleep_thread, g_sleep_stack, K_THREAD_STACK_SIZEOF(g_sleep_stack),
			thread_sleep_mgr, NULL, NULL, NULL, 2, 0, K_NO_WAIT);
	k_work_queue_init(&g_app_workq);
	k_work_queue_start(&g_app_workq, g_workq_stack, K_THREAD_STACK_SIZEOF(g_workq_stack),
			   3, NULL);
}

/* 0x23009D90 */
void polling_timer_apply_current_rate(void)
{
	uint32_t rate = profiles_sub_23000810();
	if (g_poll_timer.expiry_fn != NULL) {
		polling_timer_set_rate(rate);
	}
}

/* Instant < 50 us wake-snap from P2.10 MOTION GPIOTE130 ISR */
void polling_micronap_wake_isr(void)
{
	if (g_rf_micronap_active != 0U) {
		g_rf_micronap_active = 0U;
		k_event_post(&g_poll_event, 4U);
	}
}

static void polling_micronap_exit(void)
{
	bool was_micronap = false;
	unsigned int key = irq_lock();

	if ((g_rf_micronap_active != 0U) || (s_timer_in_micronap != 0U)) {
		was_micronap = true;
		g_rf_micronap_active = 0U;
		s_timer_in_micronap = 0U;
	}
	irq_unlock(key);

	if (was_micronap) {
		motion_gpiote_micronap_ctrl(0U);
		polling_timer_apply_current_rate();
	}
}

static void polling_micronap_enter(void)
{
	unsigned int key = irq_lock();

	g_rf_micronap_active = 1U;
	s_timer_in_micronap = 1U;
	g_poll_step_8k = 16U;
	irq_unlock(key);

	k_timer_stop(&g_poll_timer);
	k_timer_start(&g_poll_timer, K_USEC(2000), K_USEC(2000));
	motion_gpiote_micronap_ctrl(1U);

	/* Close level-vs-edge race if P2.10 MOTION or RF failure fired while arming */
	if (((P723_GPIO2->IN & P723_P2_MOTION_BIT) == 0U) ||
	    (g_rf_micronap_active == 0U) ||
	    (g_rf_stage1_acked == 0U)) {
		polling_micronap_exit();
	}
}

static bool polling_micronap_allowed(void)
{
	/* Safety constraints: 2 ms (500 Hz) tier only, strictly disabled in Zone Mode,
	 * gated on dongle ACK of idle keepalive (0x08/0x10), zero active motion/buttons/sleep.
	 */
	return ((g_conn_mode & P723_CONN_RF24G) != 0U) &&
	       (g_rf_connected != 0U) &&
	       (g_in_sleep_thread == 0U) &&
	       !p723_sf_test(P723_SF_BIT_ZONE_MODE) &&
	       !p723_sf_test(P723_SF_BIT_PAIRING) &&
	       (g_rf_keep_fast_flag == 0U) &&
	       (g_rf_idle_ctx.stage >= 1U) &&
	       (g_rf_stage1_acked != 0U) &&
	       (g_btn_deb_busy == 0U) &&
	       (g_btn_mask == 0U) &&
	       (g_burst_state.mode == 0U) &&
	       (g_rf_test_flag != P723_RF_TEST_MAGIC) &&
	       ((g_sensor_flags & P723_SFLAG_CAL_ACTIVE) == 0U) &&
	       (g_sensor_active_cnt == 0U) &&
	       (g_sensor_lift_flag == 0U) &&
	       ((P723_GPIO2->IN & P723_P2_MOTION_BIT) != 0U) &&
	       ((g_pm_state == 1U) || (g_pm_countdown == 0));
}

/* 0x23009DAC */
void thread_8k_polling(void *p1, void *p2, void *p3)
{
	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	static bool boot_healthy_marked;
	uint32_t healthy_1s_cnt = 0U;

	k_event_init(&g_poll_event);
	k_timer_init(&g_poll_timer, poll_timer_cb, NULL);
	k_work_init(&g_temp_monitor_work, temp_monitor_work_cb);
	polling_timer_apply_current_rate();

	uint32_t last_hk_us = k_cycle_get_32();

	for (;;) {
		wdt010_feed();
		(void)k_event_wait(&g_poll_event, 7U, false, K_FOREVER);
		uint32_t ev = k_event_set(&g_poll_event, 0U);

		if (s_resync_hk_clock != 0U) {
			s_resync_hk_clock = 0U;
			last_hk_us = k_cycle_get_32();
		}

		/* Instant < 50 us wake-snap if MOTION ISR or RF state cleared Micro-Nap */
		if ((s_timer_in_micronap != 0U) &&
		    ((g_rf_micronap_active == 0U) || !polling_micronap_allowed())) {
			polling_micronap_exit();
		}

		/* Unified 1 MHz GRTC real-time dt_ms engine (immune to 2.0 ms / 2.5 ms poll rates) */
		uint32_t now_us = k_cycle_get_32();
		uint32_t elapsed_us = now_us - last_hk_us;
		uint32_t dt_ms = 0U;

		if (elapsed_us >= 1000U) {
			dt_ms = elapsed_us / 1000U;
			if (dt_ms > 20U) {
				dt_ms = 20U;
				last_hk_us = now_us;
			} else {
				last_hk_us += dt_ms * 1000U;
			}
			rf_24g_idle_timer_tick_ms(dt_ms);
		}

		if ((ev & 4U) != 0U) {
			if ((g_conn_mode & 7U) == P723_CONN_BLE) {
				uint32_t ble_target = (uint32_t)profiles_sub_23000810();

				/* Sync default BLE pacing (64 = 8 ms / 125 Hz) to exact 7.5 ms
				 * (60 * 125 us = 7.500 ms -> 133.33 Hz). At 400 Hz (2.5 ms,
				 * g_poll_step_8k = 20), 20 -> 40 -> 60 hits 7.500 ms with zero jitter.
				 */
				if ((ble_target == 0U) || (ble_target >= 64U)) {
					ble_target = 60U;
				}
				g_ble_poll_accum += g_ble_poll_step;
				if (g_ble_poll_accum >= ble_target) {
					g_ble_report_ready = 1U;
					g_ble_poll_accum -= ble_target;
					if (g_ble_poll_accum >= ble_target) {
						g_ble_poll_accum = 0U;
					}
				}
			}

			/* Run sensor_poll_scale_xy() BEFORE buttons_scan_debounce():
			 * (a) 0-tick fresh g_sensor_lift_flag (g_opt_deb_en),
			 * (b) hides 13 us optical strobe wait behind 12 us SPI burst -> 0 us spin,
			 * (c) fixes DPI clutch/cycle async burst-drop race.
			 */
			optical_strobe_13us_start(0U);
			sensor_frame_capture(0U);
			wheel_quadrature_poll();
			sensor_poll_scale_xy();
			buttons_scan_debounce(g_debounce_ticks, g_poll_step_8k);

			/* Single-threaded BLE Click-Flush (0 mA, zero race) */
			if (g_btn_edge_ble_flush != 0U) {
				g_btn_edge_ble_flush = 0U;
				if (((g_conn_mode & 7U) == P723_CONN_BLE) &&
				    (ble_hids_can_flush_click() != 0U)) {
					g_ble_report_ready = 1U;
					g_ble_poll_accum = 0U;
				}
			}

			mode_switch_sub_23006014();

			if ((g_conn_mode & P723_CONN_USB) != 0U) {
				macro_playback((int32_t)profiles_sub_23000810());
				buttons_wheel_sub_23005054();
			}
		}

		/* Advance 1 kHz / 5 ms / 10 ms / 100 ms / 1 s housekeeping by exact dt_ms */
		for (uint32_t m = 0U; m < dt_ms; m++) {
			saadc_status_check();
			buttons_wheel_sub_230059f8();
			armoury_crate_cmd_dispatch();
			if (led_check_wake_allowed() != 0U) {
				led_engine_tick(g_led_ctx);
				led_poll_16ms_div();
			}
			profiles_sub_23003ca0();
			profiles_sub_23003520();
			ble_link_ready_tick();
			ble_backup_tick();
			ble_bas_periodic_notify(g_batt_pct);
			system_enter_sleep();

			if (s_resync_hk_clock != 0U) {
				s_resync_hk_clock = 0U;
				last_hk_us = k_cycle_get_32();
				break;
			}

			g_poll_5ms_cnt++;
			if (g_poll_5ms_cnt <= 4U) {
				continue;
			}
			g_poll_5ms_cnt = 0U;

			g_poll_10ms_cnt++;
			if ((g_poll_10ms_cnt & 1U) != 0U) {
				dbg_uart_poll_tx();
				mode_sw_pullup_opt();
				continue;
			}

			g_poll_10ms_cnt = 0U;
			g_poll_100ms_cnt++;
			if (g_poll_100ms_cnt <= 9U) {
				continue;
			}
			g_poll_100ms_cnt = 0U;

			buttons_combo_dpi_pair();
			idle_state_handler();
			saadc_offset_cal(1U);
			pair_timeout_poll();
			rf_rate_update_poll();

			g_poll_1s_cnt++;
			if (g_poll_1s_cnt > 9U) {
				g_poll_1s_cnt = 0U;
				if (!boot_healthy_marked) {
					healthy_1s_cnt++;
					if (healthy_1s_cnt >= 5U) {
						boot_healthy_marked = true;
						p723_mark_boot_healthy();
					}
				}
				batt_update_soc(1U);
				power_saving_zone_check();
#if CONFIG_P723_RETAIL_DEMO_MODE
				demo_tick();
#endif
				k_work_submit_to_queue(&g_app_workq, &g_temp_monitor_work);
				wdt010_feed();
			}
		}

		/* ACK-gated 2 ms (500 Hz) idle-only RF Micro-Nap transition */
		if (polling_micronap_allowed()) {
			if (s_timer_in_micronap == 0U) {
				polling_micronap_enter();
			}
		} else if (s_timer_in_micronap != 0U) {
			polling_micronap_exit();
		}
	}
}

/* 0x23009F7C */
void poll_timer_cb(struct k_timer *timer)
{
	ARG_UNUSED(timer);
	k_event_post(&g_poll_event, 4U);
}

/* 0x23009FB4 */
void polling_timer_update_if_active(uint32_t rate_div)
{
	if (g_poll_timer.expiry_fn != NULL) {
		polling_timer_set_rate(rate_div);
	}
}

/* 0x23009FC4 */
void polling_timer_set_rate(uint32_t rate_div)
{
	k_timer_stop(&g_poll_timer);

	bool was_micronap = false;
	{
		unsigned int key = irq_lock();

		if ((g_rf_micronap_active != 0U) || (s_timer_in_micronap != 0U)) {
			was_micronap = true;
			g_rf_micronap_active = 0U;
			s_timer_in_micronap = 0U;
		}
		irq_unlock(key);
	}
	if (was_micronap) {
		motion_gpiote_micronap_ctrl(0U);
	}

	if ((g_conn_mode & P723_CONN_BLE) != 0U) {
		/* 400 Hz (2.5 ms) BLE active polling (exact 1/3 of 7.5 ms CI)
		 * + GPIOTE130 quadrature wheel interrupts for zero-aliasing scrolling.
		 */
		g_poll_step_8k  = 20U;
		g_ble_poll_step = 20U;
		g_rf_poll_shift = 0U;
		wheel_gpiote_ble_ctrl(1U);
		k_timer_start(&g_poll_timer, K_USEC(2500), K_USEC(2500));
		return;
	}

	wheel_gpiote_ble_ctrl(0U);

	switch (rate_div) {
	case 1U:
		g_poll_step_8k  = 1U;
		g_ble_poll_step = 1U;
		g_rf_poll_shift = 3U;
		k_timer_start(&g_poll_timer, K_USEC(125), K_USEC(125));
		break;
	case 2U:
		g_poll_step_8k  = 2U;
		g_ble_poll_step = 2U;
		g_rf_poll_shift = 2U;
		k_timer_start(&g_poll_timer, K_USEC(250), K_USEC(250));
		break;
	case 4U:
		g_poll_step_8k  = 4U;
		g_ble_poll_step = 4U;
		g_rf_poll_shift = 1U;
		k_timer_start(&g_poll_timer, K_USEC(500), K_USEC(500));
		break;
	default:
		g_poll_step_8k  = 8U;
		g_ble_poll_step = 8U;
		g_rf_poll_shift = 0U;
		k_timer_start(&g_poll_timer, K_USEC(1000), K_USEC(1000));
		break;
	}
}

/* 0x2300A08C */
void sleep_timer_set_100ms(void)
{
	k_timer_stop(&g_sleep_timer);
	k_timer_start(&g_sleep_timer, K_USEC(100000), K_USEC(100000));
}

/* 0x2300A0B8 */
void sleep_timer_set_1ms(void)
{
	k_timer_stop(&g_sleep_timer);
	k_timer_start(&g_sleep_timer, K_USEC(1000), K_USEC(1000));
}

/* 0x2300A0E0 */
void thread_sleep_mgr(void *p1, void *p2, void *p3)
{
	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	k_timer_init(&g_sleep_timer, sleep_timer_cb, NULL);
	k_sleep(K_FOREVER);

	for (;;) {
		(void)k_event_wait(&g_sleep_event, BIT(0) | BIT(1), false, K_FOREVER);
		uint32_t ev = k_event_set(&g_sleep_event, 0U);

		/* Deferred ESB HFXO/radio clock release from EGU020_IRQn */
		if ((ev & BIT(1)) != 0U) {
			if ((g_rf_sleep_flag != 0U) && esb_is_idle()) {
				esb_clock_release();
			}
		}

		if ((ev & BIT(0)) != 0U) {
			if (g_dfu_in_progress == 0U) {
				system_exit_sleep();
			} else {
				wdt010_feed();
			}
		}
	}
}

/* 0x2300A144 */
void sleep_timer_cb(struct k_timer *timer)
{
	ARG_UNUSED(timer);
	k_event_post(&g_sleep_event, 1U);
}

/* 0x2300A150 */
void temp_monitor_work_cb(struct k_work *work)
{
	ARG_UNUSED(work);
	temp_nrfs_monitor();
}

