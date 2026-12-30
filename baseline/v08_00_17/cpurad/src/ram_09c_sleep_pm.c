/*
 * ASUS ROG Harpe II Ace (P723) — Nordic nRF54H20 (cpurad)
 * TU ram_09c: Sleep Power Management, Mode Switch, SUIT Version & ESB Clock
 * (0x2300A190..0x2300B170)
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

/* Initialized (.data) PM state */
uint8_t  g_pm_state = 1U;                       /* 0x230109E4 */

/* Zero-initialized (.bss, LIFO -> 0x23019CE0..0x23019D08, 0x2301D866, 0x2301D8BC..C5) */
uint32_t                g_pair_timeout_cnt;     /* 0x23019D04 */
int32_t                 g_pm_countdown;         /* 0x23019D00 */
struct p723_sleep_ctx   g_sleep_ctx;            /* 0x23019CE8 */
uint32_t                g_mode_sw_debounce_cnt; /* 0x23019CE4 */
uint32_t                g_rf_dc_5s_cnt;         /* 0x23019CE0 */
uint16_t                g_usb_last_soffn;       /* 0x2301D866 */
uint8_t                 g_esb_clk_on;           /* 0x2301D8C4 */
uint8_t                 g_rf_host_sleep_req;    /* 0x2301D8C3 */
uint8_t                 g_in_sleep_thread;      /* 0x2301D8C2 */
uint8_t                 g_sleep_sensor_reinit;  /* 0x2301D8C1 */
uint8_t                 g_sleep_sensor_rest;    /* 0x2301D8C0 */
uint8_t                 g_rf_rate_update_req;   /* 0x2301D8BF */
uint8_t                 g_rf_poll_update_req;   /* 0x2301D8BE */
uint8_t                 g_sleep_usb_powered;    /* 0x2301D8BD */
uint8_t                 g_sleep_wake_flag;      /* 0x2301D8BC */

/* 0x2300A190 */
void rf_rate_update_poll(void)
{
	if (*(volatile uint8_t *)&g_rf_rate_update_req != 0U ||
	    *(volatile uint8_t *)&g_rf_poll_update_req != 0U) {
		g_rf_rate_update_req = 0U;
		g_rf_poll_update_req = 0U;
		mode_switch_sub_23006478(profiles_sub_23000810());
	}
}

/* ============================================================================
 * Sleep Power Management & Mode Switch (0x2300A1C0..0x2300AD04)
 * ============================================================================ */

static inline uint16_t usbhs_get_soffn_if_active(void)
{
	if (usb_get_ch9_state() == 2U) {
		return P723_USBHS_SOFFN();
	}
	return 0U;
}

/* 0x2300A1C0 */
void system_enter_sleep(void)
{
	if ((g_conn_mode & P723_CONN_RF24G) != 0U) {
		if (P723_SF->b.pairing != 0U || P723_SF->b.rf_suspended != 0U) {
			return;
		}
		unsigned int key = irq_lock();
		g_rf_dc_ms++;
		irq_unlock(key);

		if (g_rf_connected == 0U) {
			g_rf_dc_5s_cnt++;
			if ((int32_t)g_rf_dc_5s_cnt > 4999) {
				g_rf_dc_5s_cnt = 0U;
				main_sub_23003f5c("RF_5s_DC");
				pm_notify_suspend((uint8_t)g_conn_mode);
			}
		} else {
			g_rf_dc_5s_cnt = 0U;
		}
	} else if ((g_conn_mode & P723_CONN_BLE) == 0U) {
		if ((g_conn_mode & P723_CONN_USB) == 0U) {
			return;
		}
		if (P723_SF->b.usb_suspend == 0U) {
			if (P723_SF->b.demo_mode != 0U) {
				P723_SF->b.usb_suspend = 1U;
				g_pm_state = 1U;
				g_pm_countdown = 1;
				main_sub_23003f5c("USB_Demo_Mode");
			} else if (usb_get_ch9_state() == 2U &&
				   usb_get_ch9_state() == 2U &&
				   P723_USBHS_SOFFN() != 0U &&
				   ((usb_get_ch9_state() == 2U) ? P723_USBHS_SOFFN() : 0U) != g_usb_last_soffn) {
				P723_SF->b.usb_suspend = 1U;
				g_pm_state = 1U;
				g_pm_countdown = 50;
				main_sub_23003f5c("USB_PM_Ct");
			}
		}
	}

	if (g_pm_countdown > 0) {
		unsigned int key = irq_lock();
		g_pm_countdown--;
		irq_unlock(key);

		if ((g_conn_mode & P723_CONN_USB) != 0U) {
			if ((usb_get_ch9_state() == 2U &&
			     P723_USBHS_SOFFN() != 0U &&
			     g_usb_last_soffn != usbhs_get_soffn_if_active()) ||
			    P723_SF->b.demo_mode != 0U) {
				g_pm_state = 1U;
				g_pm_countdown = 0;
				main_sub_23003f5c("USB_PM_Rs");
			}
		}

		if (g_pm_countdown == 0) {
			switch (g_pm_state) {
			case 1U:
				if (g_sleep_wake_flag != 0U) {
					g_sleep_wake_flag = 0U;
					if ((g_conn_mode & P723_CONN_USB) != 0U) {
						g_sleep_sensor_reinit = 1U;
						g_sensor_vtable.set_rest_disable(1U, 1U);
						g_sleep_sensor_reinit = 0U;
					}
				}
				P723_SF->b.in_sleep = 0U;
				if (led_is_chg_done() != 0U) {
					led_clear_event_active();
				}
				main_sub_23003f5c("PM_Rn");
				break;

			case 0U:
			case 2U:
			case 5U:
				if (P723_SF->b.demo_mode != 0U) {
					return;
				}
				main_sub_23003e84(g_pm_state);
				main_sub_23003f5c("=Enter sleep");

				{
					uint8_t usb_pwr = (uint8_t)(P723_SF->raw & P723_SYS_VBUS);
					if (usb_pwr == 0U) {
						usb_pwr = (uint8_t)P723_SF->b.chg;
					}
					g_sleep_usb_powered = usb_pwr;
				}
				if ((g_conn_mode & P723_CONN_RF24G) != 0U) {
					rf_24g_clear_idle_flag();
				}

				P723_SF->b.in_sleep = 1U;
				memset(&g_sleep_ctx, 0, sizeof(g_sleep_ctx));
				g_wheel_delta = 0;

				key = irq_lock();
				g_optical_motion_flag = 0U;
				irq_unlock(key);

				buttons_wheel_sub_23004b64(1U);

				if (__builtin_expect_with_probability((g_conn_mode & P723_CONN_BLE) != 0U, 0, 0.75) ||
				    __builtin_expect_with_probability(P723_SF->b.host_sleep != 0U, 0, 0.75)) {
					g_sensor_vtable.set_rest_disable(1U, 0U);
				} else {
					g_sensor_vtable.set_rest_disable(1U, 0U);
					g_sleep_sensor_rest = 1U;
				}

				buttons_wheel_sub_23004fc0();

				if (g_sleep_usb_powered != 0U) {
					g_sleep_ctx.period_ms = 1U;
				} else {
					g_sleep_ctx.period_ms = 100U;
					pwm133_stop_rgb();
					buttons_wheel_sub_23004a58();
					P723_GPIO1->OUTCLR = (1UL << 3);
				}

				if ((g_conn_mode & P723_CONN_RF24G) != 0U) {
					g_rf_host_sleep_req = 0U;
					g_rf_sleep_flag = 1U;
					timer022_rf_sync_stop();
					if (esb_get_sync_mode()) {
						g_rf_sync_ready = 0U;
						g_rf_sync_fail_cnt = 110U;
					}
					rf_24g_reset_idle_state();
				} else if ((g_conn_mode & P723_CONN_BLE) != 0U) {
					g_ble_sleep_flag = 0U;
					ble_notify_dpi_change();
					ble_adv_ctrl(2U);
				}

				g_in_sleep_thread = 1U;
				sleep_mgr_enter(g_sleep_ctx.period_ms);
				g_in_sleep_thread = 0U;

				if ((g_conn_mode & P723_CONN_RF24G) != 0U) {
					g_rf_sleep_flag = 0U;
				}
				buttons_wheel_sub_23005008();

				if (g_sleep_usb_powered == 0U) {
					pwm133_init_rgb();
				}

				if ((g_conn_mode & P723_CONN_RF24G) != 0U) {
					if (esb_get_sync_mode()) {
						timer022_rf_sync_start(450U);
						g_rf_sync_ready = 0U;
						g_rf_sync_fail_cnt = 110U;
					}
					(void)P723_SF->raw;
					if (P723_SF->b.zone_mode != 0U) {
						g_sensor_vtable.set_rest_disable(1U, 1U);
						g_sensor_vtable.set_rest_disable(0U, 1U);
					} else if (P723_SF->b.sensor_norest == 0U) {
						g_sensor_vtable.set_rest_disable(1U, 1U);
					}
				} else if ((g_conn_mode & P723_CONN_BLE) != 0U) {
					g_ble_sleep_flag = 1U;
					ble_notify_dpi_change();
					g_sensor_vtable.set_rest_disable(1U, 1U);
					ble_adv_ctrl(1U);
				}

				P723_SF->b.host_sleep = 0U;
				mode_switch_sub_230063e4();
				g_sleep_wake_flag = 1U;
				main_sub_23003f5c("Wake-up");
				break;

			case 3U:
			case 4U:
				if ((g_conn_mode & P723_CONN_USB) == 0U) {
					return;
				}
				if (g_usb_last_soffn != usbhs_get_soffn_if_active()) {
					g_pm_state = 3U;
					g_pm_countdown = 100;
					g_usb_last_soffn = usbhs_get_soffn_if_active();
					main_sub_23003f5c("PM_nNRs");
				} else {
					g_pm_state = 2U;
					g_pm_countdown = 50;
					g_usb_last_soffn = usbhs_get_soffn_if_active();
					main_sub_23003f5c("PM_nRs");
				}
				break;

			default:
				break;
			}
		}
	}
}

/* 0x2300A694 */
void system_exit_sleep(void)
{
	register uint8_t *sr __asm__("r6") = &g_sleep_sensor_rest;
	__asm__("" : "+r"(sr));
	register uint32_t el __asm__("r3") = g_sleep_ctx.elapsed_ms;
	register uint32_t per __asm__("r1") = g_sleep_ctx.period_ms;
	register uint32_t sr0 __asm__("r2") = *sr;
	__asm__("" : "+r"(el), "+r"(per), "+r"(sr0));
	el += per;
	g_sleep_ctx.elapsed_ms = el;

	if (sr0 != 0U &&
	    p723_gpio_read_pin(P723_GPIO2, 10U) == 0U) {
		uint8_t burst_tmp[6];
		sensor_spi_pwr_ctrl(1U);
		P723_GPIO2->OUTCLR = P723_P2_CS_BIT;
		sensor_motion_burst(burst_tmp, 6U);
		P723_GPIO2->OUTSET = P723_P2_CS_BIT;
		sensor_spi_pwr_ctrl(0U);
	}

	if (*(volatile uint32_t *)&g_optical_motion_flag == 0U) {
		(void)P723_WF->raw;
	}
	unsigned int key = irq_lock();
	P723_WF->b.wake1 = 0U;
	irq_unlock(key);

	if ((g_conn_mode & P723_CONN_RF24G) != 0U) {
		g_sleep_ctx.rf_ka_ms += g_sleep_ctx.period_ms;
		if (g_sleep_ctx.rf_ka_ms == 500U) {
			if (g_sleep_usb_powered == 0U) {
				sleep_timer_set_1ms();
				g_sleep_ctx.period_ms = 1U;
			}
			temp_nrfs_monitor();
			g_rf_ka_ack = 0U;
			rf_flush_if_idle();
			(void)esb_set_retransmit_count(esb_get_sync_mode() ? 2U : 0U);
			(void)rf_24g_send_in_cmd(
				(uint8_t)(0xFFU ^ P723_SF->b.host_sleep));
		} else if ((int32_t)g_sleep_ctx.rf_ka_ms > 500) {
			rf_flush_if_idle();
			if (g_rf_ka_ack == 0U && (int32_t)g_sleep_ctx.rf_ka_ms < 510) {
				(void)esb_set_retransmit_count(esb_get_sync_mode() ? 2U : 0U);
				(void)rf_24g_send_in_cmd(
					(uint8_t)(0xFFU ^ P723_SF->b.host_sleep));
			} else {
				g_sleep_ctx.rf_ka_ms = 0U;
				if (*(volatile uint8_t *)&g_sleep_usb_powered == 0U) {
					sleep_timer_set_100ms();
					g_sleep_ctx.period_ms = 100U;
					__asm__("" :: "r"(&g_pm_state));
				}
			}
		}
	} else if ((g_conn_mode & P723_CONN_USB) != 0U) {
		if (usb_get_ch9_state() == 2U &&
		    P723_USBHS_SOFFN() != 0U &&
		    g_usb_last_soffn != usbhs_get_soffn_if_active()) {
			g_pm_state = 3U;
			g_pm_countdown = 50;
			g_usb_last_soffn = usbhs_get_soffn_if_active();
		} else {
			g_pm_state = 2U;
		}
	}

	if ((g_pm_state & 0xFDU) == 1U) {
		sleep_mgr_exit();
		return;
	}

	if (g_sleep_usb_powered != 0U) {
		led_engine_tick(g_led_ctx);
		led_poll_16ms_div();
	}

	if (__builtin_expect_with_probability((int32_t)g_sleep_ctx.elapsed_ms > 99, 0, 0.78)) {
		g_sleep_ctx.elapsed_ms = 0U;
		key = irq_lock();
		g_rf_dc_ms += 100U;
		irq_unlock(key);

		wdt010_feed();
		dbg_uart_poll_tx();
		mode_sw_pullup_opt();

		if (g_rf_host_sleep_req != 0U) {
			g_rf_host_sleep_req = 0U;
			P723_SF->b.host_sleep = 0U;
			buttons_wheel_sub_23005038();
			g_sensor_vtable.set_rest_disable(1U, 0U);
			*sr = 1U;
		}

		saadc_offset_cal(0U);
		saadc_status_check();

		g_sleep_ctx.batt_tick_ms += 100U;
		if ((int32_t)g_sleep_ctx.batt_tick_ms > 4999) {
			g_sleep_ctx.batt_tick_ms = 0U;
			batt_update_soc(5U);
		}
	}

	wheel_quadrature_poll();
	optical_strobe_13us_start(1U);
	buttons_scan_debounce(1U, 1U);

	if (*sr != 0U &&
	    p723_gpio_read_pin(P723_GPIO2, 10U) == 0U) {
		uint8_t burst_tmp[6];
		sensor_spi_pwr_ctrl(1U);
		P723_GPIO2->OUTCLR = P723_P2_CS_BIT;
		sensor_motion_burst(burst_tmp, 6U);
		P723_GPIO2->OUTSET = P723_P2_CS_BIT;
		sensor_spi_pwr_ctrl(0U);
	}

	if ((*(volatile uint32_t *)&g_optical_motion_flag | (uint32_t)g_wheel_delta) == 0U &&
	    __builtin_expect_with_probability(*(volatile uint32_t *)&g_btn_mask == 0U, 0, 0.75)) {
		if (__builtin_expect((g_conn_mode & P723_CONN_BLE) == 0U, 0) && P723_SF->b.host_sleep == 0U) {
			return;
		}
		if ((P723_GPIO2->IN & P723_P2_MOTION_BIT) != 0U && P723_WF->b.wake0 == 0U) {
			return;
		}
	}

	if ((g_conn_mode & (P723_CONN_RF24G | P723_CONN_USB)) != 0U) {
		g_rf_sleep_flag = 0U;
		pm_wake_host((uint8_t)g_conn_mode);
	} else {
		pm_notify_resume((uint8_t)g_conn_mode);
	}

	main_sub_23003e84((uint8_t)*(volatile uint32_t *)&g_optical_motion_flag);
	main_sub_23003e84(P723_WF->b.wake0);
	main_sub_23003e84((uint8_t)*(volatile uint32_t *)&g_btn_mask);
	main_sub_23003e84((uint8_t)!p723_gpio_read_pin(P723_GPIO2, 10U));
	main_sub_23003e84((uint8_t)g_wheel_delta);
	main_sub_23003f5c("=Sleep_EXIT");
	sleep_mgr_exit();
}

P723_ALWAYS_INLINE void delay_ms_busy_core(uint16_t ms)
{
	while (ms != 0U) {
		uint32_t start = k_cycle_get_32();
		for (;;) {
			uint32_t now = k_cycle_get_32();
			if (now >= start) {
				if (now - start >= 1000U) {
					break;
				}
			} else {
				if ((0xFFFFFFFFUL - start + now) >= 1000U) {
					break;
				}
			}
		}
		ms--;
		wdt010_feed();
	}
}

/* 0x2300A9FC */
void mode_sw_pullup_opt(void)
{
	uint32_t sw_rf   = P723_SF->b.rf;
	uint32_t sw_ble  = P723_SF->b.ble;
	uint32_t sw_vbus = P723_SF->b.vbus;

	if (sw_rf == !p723_gpio_read_pin(P723_GPIO0, 10U) &&
	    sw_ble == !p723_gpio_read_pin(P723_GPIO0, 11U) &&
	    sw_vbus == !p723_gpio_read_pin(P723_GPIO2, 3U)) {
		g_mode_sw_debounce_cnt = 0U;
		return;
	}

	g_mode_sw_debounce_cnt++;
	if ((int32_t)g_mode_sw_debounce_cnt <= 9) {
		return;
	}

	dbg_uart_poll_tx();
	delay_ms_busy_core(10U);
	if ((g_conn_mode & P723_CONN_BLE) != 0U) {
		ble_disconnect_wait();
	}
	sys_arch_reboot(0);
}

/* 0x2300AACC */
int suit_get_sdfw_version(uint32_t *out_ver)
{
	suit_ssf_manifest_class_info_t supp;
	suit_semver_raw_t raw_ver;
	suit_version_t ver;
	unsigned int seq = 0U;

	int err = suit_get_supported_manifest_info(SUIT_MANIFEST_SEC_SDFW, &supp);
	if (err != 0) {
		return err;
	}

	err = suit_get_installed_manifest_info(&supp.class_id, &seq, &raw_ver, NULL, NULL, NULL);
	if (err != 0 || raw_ver.len == 0U) {
		return err;
	}

	err = suit_metadata_version_from_array(&ver, raw_ver.raw, raw_ver.len);
	if (err != 0) {
		return err;
	}

	union {
		uint32_t raw;
		struct {
			uint32_t major    : 8;
			uint32_t minor_lo : 8;
			uint32_t patch    : 8;
			uint32_t minor_hi : 8;
		} b;
	} packed;

	register uint32_t rv __asm__("r0") = (uint32_t)err;
	packed.raw = rv;
	packed.b.major    = (uint32_t)ver.major;
	packed.b.minor_lo = (uint32_t)ver.minor;
	packed.b.patch    = (uint32_t)ver.patch;
	packed.b.minor_hi = (uint32_t)(ver.minor >> 8);
	rv = packed.raw;
	__asm__ volatile("" : "+r"(rv));
	*out_ver = rv;
	return (int)rv;
}

/* 0x2300AB2C */
void mode_switch_poll(void)
{
	uint32_t last_vbus = 0U;
	uint32_t stable = 0U;

	do {
		uint16_t ms = 10U;
		while (ms != 0U) {
			register uint32_t start __asm__("r5") = k_cycle_get_32();
			__asm__("" : "+r"(start));
			for (;;) {
				uint32_t now = k_cycle_get_32();
				if (now >= start) {
					if (now - start >= 1000U) {
						break;
					}
				} else {
					if ((0xFFFFFFFFUL - start + now) >= 1000U) {
						break;
					}
				}
			}
			ms--;
			wdt010_feed();
		}
		uint32_t vbus = !p723_gpio_read_pin(P723_GPIO2, 3U);
		if (vbus == last_vbus) {
			stable++;
		} else {
			last_vbus = !p723_gpio_read_pin(P723_GPIO2, 3U);
			stable = 1U;
		}
	} while (stable != 10U);

	volatile p723_sys_flags_bf_t *sf = P723_SF;
	sf->b.vbus = !p723_gpio_read_pin(P723_GPIO2, 3U);
	sf->b.rf   = !p723_gpio_read_pin(P723_GPIO0, 10U);
	sf->b.ble  = !p723_gpio_read_pin(P723_GPIO0, 11U);
	sf->b.chg  = 0U;

	if (sf->b.rf != 0U) {
		g_conn_mode |= P723_CONN_RF24G;
	} else if (sf->b.ble != 0U) {
		g_conn_mode |= P723_CONN_BLE;
	} else if (sf->b.vbus != 0U) {
		g_conn_mode |= P723_CONN_USB;
	}

	/* Disable pull-ups on active switch pins when unplugged to save leakage */
	if (sf->b.vbus == 0U) {
		if (sf->b.rf == 1U) {
			P723_GPIO0->PIN_CNF[10] &= 0xFFFCF0F0UL;
		}
		if (sf->b.ble == 1U) {
			P723_GPIO0->PIN_CNF[11] &= 0xFFFCF0F0UL;
		}
	}
}

/* 0x2300AC58 */
void delay_ms_busy(uint16_t ms)
{
	delay_ms_busy_core(ms);
}

/* 0x2300ACA0 */
void delay_us_busy(uint32_t us)
{
	uint32_t ticks = (us * (uint32_t)sys_clock_hw_cycles_per_sec()) / 1000000U;
	uint32_t start = k_cycle_get_32();
	for (;;) {
		uint32_t now = k_cycle_get_32();
		if (now >= start) {
			if (now - start >= ticks) {
				break;
			}
		} else {
			if ((0xFFFFFFFFUL - start + now) >= ticks) {
				break;
			}
		}
	}
}

/* 0x2300ACDC */
void sys_reboot_cold(void)
{
	if ((g_conn_mode & P723_CONN_BLE) != 0U) {
		ble_disconnect_wait();
	}
	sys_arch_reboot(0);
}

/* ============================================================================
 * Host PM Helpers, DPI Adjust, Checksums, Die-Temp & ESB Clock (0x2300AD04..0x2300B170)
 * ============================================================================ */

/* 0x2300AD04 */
void pm_wake_host(uint8_t conn_mode)
{
	wdt010_feed();
	switch (conn_mode) {
	case P723_CONN_RF24G:
		(void)rf_24g_send_in_cmd(0xD3U);
		if (P723_SF->b.host_sleep != 0U) {
			g_pm_state = 1U;
			g_pm_countdown = 1;
		} else {
			g_pm_state = 2U;
			g_pm_countdown = 5000;
		}
		break;

	case P723_CONN_USB:
		if (g_pm_state == 2U) {
			if (usb_can_remote_wakeup() != 0U &&
			    P723_SF->b.usb_suspend != 0U) {
				if (usb_get_ch9_state() == 2U &&
				    P723_USBHS_SOFFN() != 0U &&
				    g_usb_last_soffn != usbhs_get_soffn_if_active()) {
					g_pm_state = 2U;
					g_pm_countdown = 50;
				} else {
					g_pm_state = 4U;
					g_pm_countdown = 100;
					usb_remote_wakeup();
				}
			} else {
				g_pm_state = 4U;
				g_pm_countdown = 100;
			}
			g_usb_last_soffn = usbhs_get_soffn_if_active();
		}
		break;

	default:
		break;
	}
}

/* 0x2300ADDC */
void pm_notify_resume(uint8_t conn_mode)
{
	switch (conn_mode) {
	case P723_CONN_BLE:
		g_pm_state = 1U;
		g_pm_countdown = 1;
		break;

	case P723_CONN_RF24G:
		if (g_pm_state != 1U) {
			g_pm_state = 1U;
			g_pm_countdown = 1;
		}
		break;

	case P723_CONN_USB:
		g_pm_state = 3U;
		g_pm_countdown = 100;
		g_usb_last_soffn = usbhs_get_soffn_if_active();
		break;

	default:
		break;
	}
}

/* 0x2300AE40 */
void pm_notify_suspend(uint8_t conn_mode)
{
	if (conn_mode <= P723_CONN_RF24G) {
		if (conn_mode != 0U) {
			g_pm_state = 5U;
			g_pm_countdown = 50;
		}
	} else if (conn_mode == P723_CONN_USB) {
		if (g_pm_state != 0U && P723_SF->b.demo_mode == 0U) {
			g_pm_state = 5U;
			g_pm_countdown = 50;
		}
		g_usb_last_soffn = usbhs_get_soffn_if_active();
	}
}

/* 0x2300AEA4 */
void dpi_step_adjust(int16_t delta)
{
	if (delta == 0) {
		return;
	}
	register uint16_t next __asm__("r0") = (uint16_t)((uint16_t)delta + g_sys_cfg.dpi_x);
	__asm__("" : "+r"(next));
	uint16_t clamped;
	if ((int16_t)next <= 0) {
		clamped = 1U;
	} else if ((uint32_t)next > g_dpi_max_step) {
		clamped = (uint16_t)g_dpi_max_step;
	} else {
		clamped = next;
	}
	g_sys_cfg.dpi_x = clamped;
	g_sys_cfg.dpi_y = clamped;
	uint16_t step_arg = (uint16_t)(clamped + 1U);
	g_sensor_vtable.set_dpi_xy(step_arg, step_arg);
	led_set_meter_value(clamped, g_dpi_max_led_step);
}

/* 0x2300AF04 */
void pair_timeout_start(void)
{
	P723_SF->b.pairing = 1U;
	g_pair_timeout_cnt = 601U; /* 0x259 (~60s at 100ms tick) */
}

/* 0x2300AF20 */
void pair_timeout_poll(void)
{
	if (P723_SF->b.pairing == 0U || g_pair_timeout_cnt == 0U) {
		return;
	}
	g_pair_timeout_cnt--;
	if (g_pair_timeout_cnt == 0U) {
		led_set_connected_flash();
		uint32_t cm = g_conn_mode;
		if ((cm & P723_CONN_RF24G) == 0U) {
			if ((cm & P723_CONN_BLE) == 0U) {
				main_sub_23003f5c("PTO");
				return;
			}
			ble_on_adv_timeout();
		}
		main_sub_23003f5c("PTO");
	}
}

/* 0x2300AF68 + 0x2300AF82 */
void pm_init_state(void)
{
	if ((g_conn_mode & P723_CONN_RF24G) != 0U) {
		g_pm_state = 0U;
		g_pm_countdown = 5000;
	} else if ((g_conn_mode & P723_CONN_BLE) != 0U) {
		g_pm_state = 1U;
		g_pm_countdown = 0;
	} else if ((g_conn_mode & P723_CONN_USB) != 0U) {
		g_pm_state = 0U;
		P723_SF->b.usb_suspend = 0U;
		uint16_t soffn = 0U;
		if (usb_get_ch9_state() == 2U) {
			soffn = P723_USBHS_SOFFN();
		}
		g_usb_last_soffn = soffn;
		g_pm_countdown = 500;
	}
}

/* 0x2300AFE0 */
uint16_t checksum16_sum(const uint8_t *buf, uint32_t len)
{
	uint16_t sum = 0U;
	for (uint32_t i = 0U; i < len; i++) {
		sum = (uint16_t)(sum + buf[i]);
	}
	return sum;
}

/* 0x2300AFFC */
uint8_t checksum8_sum(const uint8_t *buf, uint32_t len)
{
	uint8_t sum = 0U;
	for (uint32_t i = 0U; i < len; i++) {
		sum = (uint8_t)(sum + buf[i]);
	}
	return sum;
}

/* 0x2300B018 */
void temp_nrfs_monitor(void)
{
	const struct device *temp_dev = DEVICE_DT_GET(DT_NODELABEL(temp_nrfs));
	const struct device *mbox_dev = DEVICE_DT_GET(DT_NODELABEL(cpusys_vevif));
	int32_t sum_c_x100 = 0;

	for (int i = 0; i < 5; i++) {
		struct sensor_value val;
		(void)sensor_sample_fetch_chan(temp_dev, SENSOR_CHAN_DIE_TEMP);
		(void)sensor_channel_get(temp_dev, SENSOR_CHAN_DIE_TEMP, &val);
		sum_c_x100 += val.val1 * 100 + val.val2 / 10000;
	}

	if (atomic_get(&g_low_temp_mode) == 0 && sum_c_x100 <= 5499) {
		if (mbox_send(mbox_dev, 20U, NULL) == 0) {
			k_busy_wait(40U);
			atomic_set(&g_low_temp_mode, 1);
		}
	} else if (sum_c_x100 > 5499 && atomic_get(&g_low_temp_mode) == 1) {
		if (mbox_send(mbox_dev, 21U, NULL) == 0) {
			k_busy_wait(100U);
			atomic_set(&g_low_temp_mode, 0);
		}
	}
}

/* 0x2300B0F4 */
int esb_clock_req(void)
{
	if (g_esb_clk_on != 0U) {
		return 0;
	}

	struct onoff_client cli;
	sys_notify_init_spinwait(&cli.notify);
	(void)nrf_clock_control_request(g_hfxo_clk_dev, NULL, &cli);

	int res = 0;
	while (sys_notify_fetch_result(&cli.notify, &res) == -EAGAIN) {
	}

	if (res == 0) {
		P723_RADIO_CLK->CONFIG_EN = 1U;
		P723_RADIO_CLK->TASKS_START = 1U;
		g_esb_clk_on = 1U;
	}
	return res;
}

/* 0x2300B140 */
void esb_clock_release(void)
{
	register uint32_t on __asm__("r0") = g_esb_clk_on;
	__asm__ volatile("" : "+r"(on));
	if (on == 0U) {
		return;
	}
	P723_RADIO_CLK->TASKS_STOP = 1U;
	P723_RADIO_CLK->CONFIG_EN = 0U;
	(void)nrf_clock_control_release(g_hfxo_clk_dev, NULL);
	g_esb_clk_on = 0U;
}

/* Exact zero-overhead ELF alias for ASUS esb.c hook (esb_asus.patch) */
extern uint8_t g_rf_reinit_req  __attribute__((alias("g_rf_rate_update_req")));
