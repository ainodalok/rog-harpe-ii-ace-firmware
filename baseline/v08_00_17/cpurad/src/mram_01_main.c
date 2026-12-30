/*
 * ASUS ROG Harpe II Ace (P723) — Nordic nRF54H20 (cpurad)
 * TU mram_01: Application Entry Point (0x0E087934..0x0E087A64, 1 function)
 */

#include <string.h>
#include <zephyr/kernel.h>
#include <hal/nrf_gpio.h>
#include "p723_unified.h"

typedef struct {
	uint32_t vbus : 1;
	uint32_t rf_link : 1;
	uint32_t ble_link : 1;
	uint32_t charging : 1;
	uint32_t chord_lock : 1;
	uint32_t pairing : 1;
	uint32_t demo_mode : 1;
	uint32_t usb_active : 1;
	uint32_t batt_full : 1;
	uint32_t rsv9 : 1;
	uint32_t cutoff_dis : 1;
	uint32_t rsv11_31 : 21;
} p723_sys_flags_bf_t;

#define SYS_FLAGS (*(volatile p723_sys_flags_bf_t *)&g_sys_flags)

/* Reserve exact 0x46 B preallocated region in DMA_RAM21 (dmm_regions[0].dt_allc = 0x2F89C046) */
static uint8_t __attribute__((section("DMA_RAM21"), used)) g_p723_dma_ram21_rsv[0x46];

/* ============================================================================
 * Application Entry Point (0x0E087934..0x0E087A64)
 * ========================================================================== */

/* @mram 0x0E087934..0x0E087A64 cat=1 */
int main(void)
{
	dbg_uart_init();
	mram_open_fa2_user();

	if (dfu_read_mram_check() != 0 ||
	    dfu_verify_checksum(P723_MRAM_DFU_SIZE) != 0) {
		dfu_usb_init();
		buttons_gpio_init();
		wheel_gpio_init();
		g_sensor_vtable.init_alt();
		mram_open_fa0_dfu();
		dfu_thread_spawn();
		main_sub_23003f5c("=BL");
		return 0;
	}

	mram_open_fa2_user();
	gpiote130_wakeup_init();
	mode_switch_poll();
	mram_read_misc_item(6U, &g_batt_adc_cal);

	uint32_t batt_ok = batt_check_3v_cutoff();
	int mode_kind = 0;

	if (SYS_FLAGS.vbus || SYS_FLAGS.charging) {
		__asm__ volatile("");
	} else if (batt_ok == 0U) {
		mode_kind = 2;
	} else if (batt_read_cutoff_flag() == P723_MAGIC_DEADC0DE) {
		mode_kind = 1;
	}

	if (mode_kind == 0) {
		batt_write_cutoff_flag(0U);
		enter_bootloader_magic();
		demo_boot_check();
		wdt010_init_2s();
		batt_load_pct();
		led_engine_init();
		wheel_gpio_init();
		g_sensor_vtable.init_normal();
		zone_mode_toggle();
		profiles_sub_23000a90();
		demo_init();
	}

	if ((mode_kind == 0) && ((g_conn_mode & P723_CONN_MODE_USB) != 0U)) {
		main_sub_23003f5c("=USB");
		usb_hid_normal_init();
		usb_usbd_enable();
	} else if ((mode_kind == 1) &&
		   (batt_write_cutoff_flag(0U), ((g_conn_mode & P723_CONN_MODE_USB) != 0U))) {
		main_sub_23003f5c("=USB");
		usb_hid_normal_init();
		usb_usbd_enable();
	} else if ((mode_kind == 0) && likely((g_conn_mode & P723_CONN_MODE_RF) != 0U)) {
		main_sub_23003f5c("=RF");
		temp_nrfs_monitor();
		rf_24g_esb_init();
	} else if ((mode_kind == 2) && ((g_conn_mode & P723_CONN_MODE_USB) != 0U)) {
		main_sub_23003f5c("=USB");
		usb_hid_normal_init();
		usb_usbd_enable();
	} else if ((mode_kind == 0) && ((g_conn_mode & P723_CONN_MODE_BLE) != 0U)) {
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
