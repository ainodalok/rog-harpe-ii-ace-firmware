/*
 * P723 (ASUS ROG Harpe II Ace, nRF54H20 cpurad)
 * Deterministic ARM Thumb-2 long-branch veneers: MRAM (text) -> RAM (.ram_text_reloc)
 * 47 symbolic veneers matching orig_cpurad.bin VA order (0x0E0B1980..0x0E0B1AF8).
 */

	.syntax unified
	.thumb
	.section .vfp11_veneer, "ax", %progbits
	.balign 4

.macro P723_MRAM_VENEER sym
	.global __p723_mv_\sym
	.type __p723_mv_\sym, %function
	.thumb_func
__p723_mv_\sym:
	.inst.w 0xf85ff000
	.word \sym
.endm

	P723_MRAM_VENEER buttons_wheel_sub_23004a4c /*  0: 0x0e0b1980 -> 0x23004a4c */
	P723_MRAM_VENEER wheel_count_reset /*  1: 0x0e0b1988 -> 0x23008c48 */
	P723_MRAM_VENEER saadc_read_avg_10_mv /*  2: 0x0e0b1990 -> 0x230001ac */
	P723_MRAM_VENEER delay_ms_busy /*  3: 0x0e0b1998 -> 0x2300ac58 */
	P723_MRAM_VENEER delay_us_busy /*  4: 0x0e0b19a0 -> 0x2300aca0 */
	P723_MRAM_VENEER main_sub_23003ebc /*  5: 0x0e0b19a8 -> 0x23003ebc */
	P723_MRAM_VENEER nrfx_spim_init /*  6: 0x0e0b19b0 -> 0x2300d128 */
	P723_MRAM_VENEER profiles_sub_230035b0 /*  7: 0x0e0b19b8 -> 0x230035b0 */
	P723_MRAM_VENEER sys_reboot_cold /*  8: 0x0e0b19c0 -> 0x2300acdc */
	P723_MRAM_VENEER nrfx_grtc_init /*  9: 0x0e0b19c8 -> 0x2300ce14 */
	P723_MRAM_VENEER zone_mode_toggle /* 10: 0x0e0b19d0 -> 0x23005f84 */
	P723_MRAM_VENEER gpiote130_wakeup_init /* 11: 0x0e0b19d8 -> 0x23004860 */
	P723_MRAM_VENEER main_sub_23003f7c /* 12: 0x0e0b19e0 -> 0x23003f7c */
	P723_MRAM_VENEER nrfx_busy_wait /* 13: 0x0e0b19e8 -> 0x2300cd84 */
	P723_MRAM_VENEER pm_notify_suspend /* 14: 0x0e0b19f0 -> 0x2300ae40 */
	P723_MRAM_VENEER enter_bootloader_magic /* 15: 0x0e0b19f8 -> 0x23005e2c */
	P723_MRAM_VENEER temp_nrfs_monitor /* 16: 0x0e0b1a00 -> 0x2300b018 */
	P723_MRAM_VENEER wheel_count_get /* 17: 0x0e0b1a08 -> 0x23008c1c */
	P723_MRAM_VENEER buttons_wheel_sub_23004c10 /* 18: 0x0e0b1a10 -> 0x23004c10 */
	P723_MRAM_VENEER nrfx_spim_xfer /* 19: 0x0e0b1a18 -> 0x2300d39c */
	P723_MRAM_VENEER buttons_gpio_init /* 20: 0x0e0b1a20 -> 0x23003fd4 */
	P723_MRAM_VENEER main_sub_23003eb8 /* 21: 0x0e0b1a28 -> 0x23003eb8 */
	P723_MRAM_VENEER wheel_gpio_init /* 22: 0x0e0b1a30 -> 0x23008c28 */
	P723_MRAM_VENEER pm_init_state /* 23: 0x0e0b1a38 -> 0x2300af68 */
	P723_MRAM_VENEER nrfx_grtc_channel_alloc /* 24: 0x0e0b1a40 -> 0x2300ce08 */
	P723_MRAM_VENEER pair_timeout_start /* 25: 0x0e0b1a48 -> 0x2300af04 */
	P723_MRAM_VENEER charge_monitor_thread_start /* 26: 0x0e0b1a50 -> 0x23009c50 */
	P723_MRAM_VENEER profiles_sub_23003854 /* 27: 0x0e0b1a58 -> 0x23003854 */
	P723_MRAM_VENEER optical_strobe_13us_start /* 28: 0x0e0b1a60 -> 0x23004a9c */
	P723_MRAM_VENEER rf_24g_esb_init /* 29: 0x0e0b1a68 -> 0x23009664 */
	P723_MRAM_VENEER buttons_wheel_sub_23005b24 /* 30: 0x0e0b1a70 -> 0x23005b24 */
	P723_MRAM_VENEER app_threads_start /* 31: 0x0e0b1a78 -> 0x23009d10 */
	P723_MRAM_VENEER battery_adc_sub_230001a0 /* 32: 0x0e0b1a80 -> 0x230001a0 */
	P723_MRAM_VENEER mode_switch_poll /* 33: 0x0e0b1a88 -> 0x2300ab2c */
	P723_MRAM_VENEER nrfx_flag32_free /* 34: 0x0e0b1a90 -> 0x2300cd30 */
	P723_MRAM_VENEER sensor_poll_raw_burst /* 35: 0x0e0b1a98 -> 0x23006b74 */
	P723_MRAM_VENEER nrfx_spim_uninit /* 36: 0x0e0b1aa0 -> 0x2300d1b0 */
	P723_MRAM_VENEER nrfx_grtc_syscounter_get /* 37: 0x0e0b1aa8 -> 0x2300d02c */
	P723_MRAM_VENEER nrfx_grtc_syscounter_cc_absolute_set /* 38: 0x0e0b1ab0 -> 0x2300cf84 */
	P723_MRAM_VENEER profiles_sub_23000a90 /* 39: 0x0e0b1ab8 -> 0x23000a90 */
	P723_MRAM_VENEER profiles_sub_23000300 /* 40: 0x0e0b1ac0 -> 0x23000300 */
	P723_MRAM_VENEER profiles_sub_230037bc /* 41: 0x0e0b1ac8 -> 0x230037bc */
	P723_MRAM_VENEER main_sub_23003e84 /* 42: 0x0e0b1ad0 -> 0x23003e84 */
	P723_MRAM_VENEER nrfx_flag32_alloc /* 43: 0x0e0b1ad8 -> 0x2300ccf0 */
	P723_MRAM_VENEER pm_notify_resume /* 44: 0x0e0b1ae0 -> 0x2300addc */
	P723_MRAM_VENEER wheel_quadrature_poll /* 45: 0x0e0b1ae8 -> 0x23008c54 */
	P723_MRAM_VENEER main_sub_23003f5c /* 46: 0x0e0b1af0 -> 0x23003f5c */
