/*
 * ASUS ROG Harpe II Ace (P723) — Nordic nRF54H20 (cpurad)
 * TU mram_01: Application Entry Point (0x0E087934..0x0E087A64, 1 function)
 */

#include <string.h>
#include <zephyr/kernel.h>
#include <zephyr/drivers/hwinfo.h>
#include <zephyr/fatal.h>
#include <zephyr/irq.h>
#include <zephyr/sys/reboot.h>
#include <hal/nrf_gpio.h>
#include "p723_unified.h"

/* Reserve exact 0x46 B preallocated region in DMA_RAM21 (dmm_regions[0].dt_allc = 0x2F89C046) */
static uint8_t __attribute__((section("DMA_RAM21"), used)) g_p723_dma_ram21_rsv[0x46];

/* Persistent __noinit crash-loop protection context (survives warm/WDT/fault resets) */
__noinit struct p723_crash_ctx g_p723_crash_ctx;

void p723_mark_intentional_reboot(void)
{
	g_p723_crash_ctx.magic = P723_CRASH_CTX_MAGIC;
	g_p723_crash_ctx.count = 0U;
	g_p723_crash_ctx.inv_count = ~0U;
	g_p723_crash_ctx.intentional_magic = P723_INTENTIONAL_RBT_MAGIC;
	__DSB();
}

void p723_mark_boot_healthy(void)
{
	g_p723_crash_ctx.magic = P723_CRASH_CTX_MAGIC;
	g_p723_crash_ctx.count = 0U;
	g_p723_crash_ctx.inv_count = ~0U;
	g_p723_crash_ctx.intentional_magic = 0U;
	__DSB();
}

void k_sys_fatal_error_handler(unsigned int reason, const struct arch_esf *esf)
{
	ARG_UNUSED(reason);
	ARG_UNUSED(esf);

	(void)irq_lock();

	if (g_p723_crash_ctx.magic != P723_CRASH_CTX_MAGIC ||
	    g_p723_crash_ctx.inv_count != ~g_p723_crash_ctx.count) {
		g_p723_crash_ctx.magic = P723_CRASH_CTX_MAGIC;
		g_p723_crash_ctx.count = 0U;
	}
	g_p723_crash_ctx.intentional_magic = 0U;
	if (g_p723_crash_ctx.count < 0xFFU) {
		g_p723_crash_ctx.count++;
	}
	g_p723_crash_ctx.inv_count = ~g_p723_crash_ctx.count;
	__DSB();

	/* Pure CPU NOP delay (~50 ms) that cannot fault even if clocks/GRTC failed */
	for (volatile uint32_t i = 0U; i < 400000U; i++) {
		__NOP();
	}

	sys_arch_reboot(SYS_REBOOT_COLD);
	for (;;) {
		__NOP();
	}
}

static void enter_dfu_mode(bool minimal_failsafe)
{
	p723_mark_boot_healthy();
	dfu_usb_init();
	buttons_gpio_init();
	wheel_gpio_init();
	if (!minimal_failsafe) {
		g_sensor_vtable.init_alt();
	}
	mram_open_fa0_dfu();
	dfu_thread_spawn();
	main_sub_23003f5c(minimal_failsafe ? "=BL_FS" : "=BL");
}

/* ============================================================================
 * Application Entry Point (0x0E087934..0x0E087A64)
 * ========================================================================== */

/* @mram 0x0E087934..0x0E087A64 cat=1 */
int main(void)
{
	dbg_uart_init();

	/*
	 * Early Hardware DFU Failsafe (runs BEFORE any fa2_user MRAM, SAADC,
	 * sensor, or switch polling).
	 * VBUS is P2.3 active-LOW; Middle = P0.6 & DPI = P0.8 (mechanical, active-LOW).
	 */
	P723_GPIO2->PIN_CNF[3] &= 0xFFFCF0F0UL; /* Input, connect, no pull */
	__DSB();
	delay_us_busy(10U);

	bool vbus_present = (((P723_GPIO2->IN >> 3) & 1UL) == 0UL);

	if (vbus_present) {
		P723_GPIO0->PIN_CNF[6] = (P723_GPIO0->PIN_CNF[6] & 0xFFFCF0F0UL) | 0x0CUL;
		P723_GPIO0->PIN_CNF[8] = (P723_GPIO0->PIN_CNF[8] & 0xFFFCF0F0UL) | 0x0CUL;
		__DSB();
		delay_us_busy(10U);

		bool failsafe_held = true;
		for (uint32_t ms = 0U; ms < 50U; ms++) {
			if ((((P723_GPIO2->IN >> 3) & 1UL) != 0UL) ||
			    ((P723_GPIO0->IN & (BIT(6) | BIT(8))) != 0UL)) {
				failsafe_held = false;
				break;
			}
			delay_us_busy(1000U);
		}

		if (failsafe_held) {
			p723_mark_boot_healthy();
			enter_dfu_mode(true);
			return 0;
		}
	}

	/*
	 * Crash-Loop Auto-DFU Protection (runs BEFORE fa2_user MRAM / peripherals).
	 */
	uint32_t reset_cause = 0U;

	(void)hwinfo_get_reset_cause(&reset_cause);
	(void)hwinfo_clear_reset_cause();

	bool ctx_valid = (g_p723_crash_ctx.magic == P723_CRASH_CTX_MAGIC) &&
			 (g_p723_crash_ctx.inv_count == ~g_p723_crash_ctx.count);

	if (!ctx_valid ||
	    ((reset_cause & (RESET_POR | RESET_PIN | RESET_BROWNOUT)) != 0U) ||
	    (g_p723_crash_ctx.intentional_magic == P723_INTENTIONAL_RBT_MAGIC)) {
		p723_mark_boot_healthy();
	} else {
		if (g_p723_crash_ctx.count < 0xFFU) {
			g_p723_crash_ctx.count++;
		}
		g_p723_crash_ctx.inv_count = ~g_p723_crash_ctx.count;
		__DSB();

		if ((g_p723_crash_ctx.count >= P723_CRASH_LOOP_THRESHOLD) && vbus_present) {
			p723_mark_boot_healthy();
			enter_dfu_mode(true);
			return 0;
		}
	}

	mram_open_fa2_user();

	/*
	 * Enter USB DFU (0x1C6A) if bootloader magic was requested, or if DFU staging
	 * is corrupt while on VBUS. Never trap battery-only boots in USB DFU.
	 */
	if (dfu_read_mram_check() != 0 ||
	    (vbus_present && dfu_verify_checksum_ex(P723_MRAM_DFU_SIZE, true, false) != 0)) {
		enter_dfu_mode(false);
		return 0;
	}

	gpiote130_wakeup_init();
	mode_switch_poll();
	mram_read_misc_item(6U, &g_batt_adc_cal);

	bool on_vbus = p723_sf_test(P723_SF_BIT_VBUS) ||
		       p723_sf_test(P723_SF_BIT_CHARGING);
	uint32_t batt_ok = batt_check_3v_cutoff();
	bool low_batt_locked = false;

	if (on_vbus) {
		/* Clear latched 3V cutoff only when powered by VBUS / charging */
		if (batt_read_cutoff_flag() != 0U) {
			batt_write_cutoff_flag(0U);
		}
	} else if (batt_ok == 0U ||
		   batt_read_cutoff_flag() == P723_MAGIC_DEADC0DE) {
		low_batt_locked = true;
	}

	/*
	 * Power-off slider (g_conn_mode == 0) or low-battery cutoff on battery:
	 * do NOT start WDT010, sensor, or LED engine (prevents WDT bootloop in OFF).
	 */
	if (low_batt_locked || (g_conn_mode & P723_CONN_MASK) == 0U) {
		p723_mark_boot_healthy();
		((NRF_GPIO_Type *)P723_GPIO1_BASE)->OUTCLR = P723_LED_RAIL_PIN_MASK;
		charge_monitor_thread_start();
		return 0;
	}

	enter_bootloader_magic();
#if CONFIG_P723_RETAIL_DEMO_MODE
	demo_boot_check();
#endif
	wdt010_init_2s();

	/*
	 * Smart Auto-USB Override in 2.4 GHz RF mode:
	 * When slider is in RF24G and VBUS is present, probe for a live USB host
	 * before initializing Zone Mode, profiles, sensor, and LEDs.
	 * - PC/laptop USB host configures usbd: switch to wired USB (usbd stays enabled).
	 * - Dumb wall charger / powerbank: usbd is shut down cleanly and we stay in
	 *   2.4 GHz RF mode with g_rf_on_dumb_charger=1 (zero-reboot charger unplug).
	 */
	bool usb_already_inited = false;
	g_rf_on_dumb_charger = 0U;

	if (((g_conn_mode & P723_CONN_MODE_RF) != 0U) && p723_sf_test(P723_SF_BIT_VBUS)) {
		wdt010_feed();
		if (usb_probe_host_present(1000U)) {
			g_conn_mode = P723_CONN_MODE_USB;
			usb_already_inited = true;
		} else {
			g_conn_mode = P723_CONN_MODE_RF;
			g_rf_on_dumb_charger = 1U;
		}
		wdt010_feed();
	}

	batt_load_pct();
	led_engine_init();
	wheel_gpio_init();
	g_sensor_vtable.init_normal();
	zone_mode_toggle();
	profiles_sub_23000a90();
#if CONFIG_P723_RETAIL_DEMO_MODE
	demo_init();
#endif

	if ((g_conn_mode & P723_CONN_MODE_USB) != 0U) {
		main_sub_23003f5c("=USB");
		if (!usb_already_inited) {
			usb_hid_normal_init();
			usb_usbd_enable();
		}
	} else if (likely((g_conn_mode & P723_CONN_MODE_RF) != 0U)) {
		main_sub_23003f5c("=RF");
		temp_nrfs_monitor();
		rf_24g_esb_init();
	} else if ((g_conn_mode & P723_CONN_MODE_BLE) != 0U) {
		main_sub_23003f5c("=BLE");
		ble_subsystem_init();
	} else {
		((NRF_GPIO_Type *)P723_GPIO1_BASE)->OUTCLR = P723_LED_RAIL_PIN_MASK;
		charge_monitor_thread_start();
		return 0;
	}

	app_threads_start();
	return 0;
}
