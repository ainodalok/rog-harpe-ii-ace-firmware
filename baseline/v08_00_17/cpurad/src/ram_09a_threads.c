/*
 * ASUS ROG Harpe II Ace (P723) — Nordic nRF54H20 (cpurad)
 * TU ram_09a: App Threads & 8K Polling Scheduler (0x23009BEC..0x2300A154)
 */

#include <errno.h>
#include <string.h>
#include "p723_unified.h"

/* File-local bitfield views matching original volatile/non-volatile struct idioms */
typedef union {
	uint32_t raw;
	struct {
		uint32_t vbus          : 1;  /* bit 0 */
		uint32_t rf            : 1;  /* bit 1 */
		uint32_t ble           : 1;  /* bit 2 */
		uint32_t chg           : 1;  /* bit 3 */
		uint32_t rsv4          : 1;  /* bit 4 */
		uint32_t pairing       : 1;  /* bit 5 */
		uint32_t demo_mode     : 1;  /* bit 6 */
		uint32_t usb_suspend   : 1;  /* bit 7 */
		uint32_t rsv8_23       : 16; /* bits 8..23 */
		uint32_t host_sleep    : 1;  /* bit 24 */
		uint32_t in_sleep      : 1;  /* bit 25 */
		uint32_t rsv26_27      : 2;  /* bits 26..27 */
		uint32_t rf_suspended  : 1;  /* bit 28 */
		uint32_t zone_mode     : 1;  /* bit 29 */
		uint32_t sensor_norest : 1;  /* bit 30 */
		uint32_t rsv31         : 1;  /* bit 31 */
	} b;
} p723_sys_flags_bf_t;

typedef union {
	uint32_t raw;
	struct {
		uint32_t ble : 1; /* bit 0 */
		uint32_t rf  : 1; /* bit 1 */
		uint32_t usb : 1; /* bit 2 */
		uint32_t rsv : 29;
	} b;
} p723_conn_mode_bf_t;

typedef union {
	uint32_t raw;
	struct {
		uint32_t wake0 : 1; /* bit 0 */
		uint32_t wake1 : 1; /* bit 1 */
		uint32_t rsv   : 30;
	} b;
} p723_wake_flags_bf_t;

#define P723_SF   ((volatile p723_sys_flags_bf_t *)&g_sys_flags)
#define P723_CM   ((volatile p723_conn_mode_bf_t *)&g_conn_mode)
#define P723_WF   ((volatile p723_wake_flags_bf_t *)&g_wake_evt_flags)

static inline uint32_t p723_gpio_read_pin(const NRF_GPIO_Type *reg, uint32_t pin)
{
	return (reg->IN >> pin) & 1UL;
}

/* Initialized (.data) scheduler global */
static uint32_t g_poll_subdiv = 8U;             /* 0x2300F9E4 */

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
static uint32_t g_poll_subtick_cnt;             /* 0x23018BD4 */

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
		uint32_t ev = k_event_wait(&g_chg_event, 1U, false, K_FOREVER);
		k_event_set_masked(&g_chg_event, 0U, ev);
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
	k_wakeup(&g_sleep_thread);
	k_timer_start(&g_sleep_timer, K_MSEC(period_ms), K_MSEC(period_ms));
	k_sleep(K_FOREVER);
}

/* 0x23009CD8 */
void sleep_mgr_exit(void)
{
	k_timer_stop(&g_sleep_timer);
	k_wakeup(&g_poll_thread);
	uint32_t rate = profiles_sub_23000810();
	if (g_poll_timer.expiry_fn != NULL) {
		polling_timer_set_rate(rate);
	}
	k_sleep(K_FOREVER);
}

/* 0x23009D10 */
void app_threads_start(void)
{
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

/* 0x23009DAC */
void thread_8k_polling(void *p1, void *p2, void *p3)
{
	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	k_event_init(&g_poll_event);
	k_timer_init(&g_poll_timer, poll_timer_cb, NULL);
	polling_timer_apply_current_rate();

	for (;;) {
		uint32_t ev = k_event_wait(&g_poll_event, 7U, false, K_FOREVER);
		k_event_set_masked(&g_poll_event, 0U, ev);

		if (__builtin_expect_with_probability((ev & 4U) != 0U, 0, 0.65)) {
			if ((g_conn_mode & 7U) == P723_CONN_BLE) {
				g_ble_poll_accum += g_ble_poll_step;
				if ((int32_t)profiles_sub_23000810() <= (int32_t)g_ble_poll_accum) {
					g_ble_report_ready = 1U;
					g_ble_poll_accum = 0U;
				}
			}

			optical_strobe_13us_start(0U);
			sensor_frame_capture(0U);
			wheel_quadrature_poll();
			buttons_scan_debounce(g_btn_scan_div, 1U);
			sensor_poll_scale_xy();
			mode_switch_sub_23006014();

			if ((g_conn_mode & P723_CONN_USB) != 0U) {
				macro_playback((int32_t)profiles_sub_23000810());
				buttons_wheel_sub_23005054();
			}
		}

		if ((ev & 1U) == 0U) {
			continue;
		}

		/* 1 kHz background house-keeping */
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

		g_poll_5ms_cnt++;
		if (g_poll_5ms_cnt <= 4U) {
			continue;
		}
		g_poll_5ms_cnt = 0U;

		g_poll_10ms_cnt++;
		if ((g_poll_10ms_cnt & 1U) != 0U) {
			dbg_uart_poll_tx();
			mode_sw_pullup_opt();
			rf_24g_idle_timer_tick();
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
			batt_update_soc(1U);
			power_saving_zone_check();
			demo_tick();
			main_sub_23003eb8('S');
			k_work_init(&g_temp_monitor_work, temp_monitor_work_cb);
			k_work_submit_to_queue(&g_app_workq, &g_temp_monitor_work);
			wdt010_feed();
		}
	}
}

/* 0x23009F7C */
void poll_timer_cb(struct k_timer *timer)
{
	ARG_UNUSED(timer);
	g_poll_subtick_cnt++;
	if ((int32_t)g_poll_subtick_cnt >= (int32_t)g_poll_subdiv) {
		k_event_post(&g_poll_event, 5U);
		g_poll_subtick_cnt = 0U;
	} else {
		k_event_post(&g_poll_event, 4U);
	}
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
	switch (rate_div) {
	case 2U: {
		k_timer_start(&g_poll_timer, K_USEC(250), K_USEC(250));
		register uint32_t r1 __asm__("r1") = 4U;
		register uint32_t r2 __asm__("r2") = rate_div;
		register uint32_t *p_sub __asm__("r3") = &g_poll_subdiv;
		register uint32_t *p_step __asm__("r0") = &g_ble_poll_step;
		__asm__ volatile("/*2*/" : "+r"(r1), "+r"(r2), "+r"(p_sub), "+r"(p_step));
		*p_step = rate_div;
		*p_sub  = r1;
		g_rf_poll_shift = r2;
		break;
	}
	case 4U: {
		k_timer_start(&g_poll_timer, K_USEC(500), K_USEC(500));
		register uint32_t r1 __asm__("r1") = 2U;
		register uint32_t r2 __asm__("r2") = 1U;
		register uint32_t *p_sub __asm__("r3") = &g_poll_subdiv;
		register uint32_t *p_step __asm__("r0") = &g_ble_poll_step;
		__asm__ volatile("/*4*/" : "+r"(r1), "+r"(r2), "+r"(p_sub), "+r"(p_step));
		*p_step = rate_div;
		*p_sub  = r1;
		g_rf_poll_shift = r2;
		break;
	}
	case 1U: {
		k_timer_start(&g_poll_timer, K_USEC(125), K_USEC(125));
		register uint32_t r1 __asm__("r1") = 8U;
		register uint32_t r2 __asm__("r2") = 3U;
		register uint32_t *p_sub __asm__("r3") = &g_poll_subdiv;
		register uint32_t *p_step __asm__("r0") = &g_ble_poll_step;
		__asm__ volatile("/*1*/" : "+r"(r1), "+r"(r2), "+r"(p_sub), "+r"(p_step));
		*p_step = rate_div;
		*p_sub  = r1;
		g_rf_poll_shift = r2;
		break;
	}
	default:
		k_timer_start(&g_poll_timer, K_USEC(1000), K_USEC(1000));
		g_poll_subdiv   = 1U;
		g_ble_poll_step = 8U;
		g_rf_poll_shift = 0U;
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

	k_event_init(&g_sleep_event);
	k_timer_init(&g_sleep_timer, sleep_timer_cb, NULL);
	k_sleep(K_FOREVER);

	for (;;) {
		uint32_t ev = k_event_wait(&g_sleep_event, 1U, false, K_FOREVER);
		k_event_set_masked(&g_sleep_event, 0U, ev);
		if (g_dfu_in_progress == 0U) {
			system_exit_sleep();
		} else {
			wdt010_feed();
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

