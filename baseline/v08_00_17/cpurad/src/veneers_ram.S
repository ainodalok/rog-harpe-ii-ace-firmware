/*
 * P723 (ASUS ROG Harpe II Ace, nRF54H20 cpurad)
 * Deterministic ARM Thumb-2 long-branch veneers: RAM (.ram_text_reloc) -> MRAM (text)
 * 139 symbolic veneers matching orig_cpurad.bin VA order (0x2300D9D8..0x2300DE30).
 */

	.syntax unified
	.thumb
	.section .p723_veneers_ram, "ax", %progbits
	.balign 4

.macro P723_RAM_VENEER sym
	.global __p723_rv_\sym
	.type __p723_rv_\sym, %function
	.thumb_func
__p723_rv_\sym:
	.inst.w 0xf85ff000
	.word \sym
.endm

	P723_RAM_VENEER mram_write_batt_pct /*   0: 0x2300d9d8 -> 0x0e0897bc */
	P723_RAM_VENEER uarte137_uninit /*   1: 0x2300d9e0 -> 0x0e08ae94 */
	P723_RAM_VENEER mram_read_misc_item /*   2: 0x2300d9e8 -> 0x0e0898a4 */
	P723_RAM_VENEER usb_get_ch9_state /*   3: 0x2300d9f0 -> 0x0e08b470 */
	P723_RAM_VENEER memcpy /*   4: 0x2300d9f8 -> 0x0e0b180c */
	P723_RAM_VENEER mram_erase_region /*   5: 0x2300da00 -> 0x0e0894d0 */
	P723_RAM_VENEER z_impl_k_event_set_masked /*   6: 0x2300da08 -> 0x0e0b0adc */
	P723_RAM_VENEER mram_read_profile_dpi /*   7: 0x2300da10 -> 0x0e08976c */
	P723_RAM_VENEER usb_remote_wakeup /*   8: 0x2300da18 -> 0x0e08b38c */
	P723_RAM_VENEER mram_write_profile_dpi /*   9: 0x2300da20 -> 0x0e089724 */
	P723_RAM_VENEER led_reactive_trigger /*  10: 0x2300da28 -> 0x0e08a0f4 */
	P723_RAM_VENEER ble_enable_mac_rng_mode /*  11: 0x2300da30 -> 0x0e088d88 */
	P723_RAM_VENEER mram_write_active_slot /*  12: 0x2300da38 -> 0x0e08954c */
	P723_RAM_VENEER nrfx_saadc_simple_mode_set /*  13: 0x2300da40 -> 0x0e0aa3bc */
	P723_RAM_VENEER k_work_queue_start /*  14: 0x2300da48 -> 0x0e0af040 */
	P723_RAM_VENEER mram_write_profiles_blob /*  15: 0x2300da50 -> 0x0e089a00 */
	P723_RAM_VENEER z_impl_k_timer_start /*  16: 0x2300da58 -> 0x0e0b07d4 */
	P723_RAM_VENEER ble_load_active_slot_idx /*  17: 0x2300da60 -> 0x0e088300 */
	P723_RAM_VENEER z_impl_k_event_wait /*  18: 0x2300da68 -> 0x0e0b0ae8 */
	P723_RAM_VENEER nrfx_gpiote_input_configure /*  19: 0x2300da70 -> 0x0e0a9638 */
	P723_RAM_VENEER mram_read_extra_cfg /*  20: 0x2300da78 -> 0x0e089a6c */
	P723_RAM_VENEER nrfx_saadc_offset_calibrate /*  21: 0x2300da80 -> 0x0e0aa6b4 */
	P723_RAM_VENEER suit_get_supported_manifest_info /*  22: 0x2300da88 -> 0x0e0a8f64 */
	P723_RAM_VENEER arch_irq_enable /*  23: 0x2300da90 -> 0x0e094360 */
	P723_RAM_VENEER k_timer_init /*  24: 0x2300da98 -> 0x0e0b07b4 */
	P723_RAM_VENEER mram_write_extra_cfg /*  25: 0x2300daa0 -> 0x0e089a4c */
	P723_RAM_VENEER led_set_sync_breathe_step /*  26: 0x2300daa8 -> 0x0e08a8f4 */
	P723_RAM_VENEER led_clear_event_active /*  27: 0x2300dab0 -> 0x0e08a28c */
	P723_RAM_VENEER __aeabi_d2f /*  28: 0x2300dab8 -> 0x0e0813c0 */
	P723_RAM_VENEER led_set_sync_hue /*  29: 0x2300dac0 -> 0x0e08a914 */
	P723_RAM_VENEER z_impl_k_thread_create /*  30: 0x2300dac8 -> 0x0e0af4a4 */
	P723_RAM_VENEER ble_adv_ctrl /*  31: 0x2300dad0 -> 0x0e088298 */
	P723_RAM_VENEER batt_set_low_warn /*  32: 0x2300dad8 -> 0x0e08b6ac */
	P723_RAM_VENEER nrfx_saadc_buffer_set /*  33: 0x2300dae0 -> 0x0e0aa430 */
	P723_RAM_VENEER __aeabi_fmul /*  34: 0x2300dae8 -> 0x0e08167c */
	P723_RAM_VENEER dbg_uart_putc /*  35: 0x2300daf0 -> 0x0e08b4a8 */
	P723_RAM_VENEER demo_on_cmd /*  36: 0x2300daf8 -> 0x0e089058 */
	P723_RAM_VENEER nrfx_saadc_channels_configured_get /*  37: 0x2300db00 -> 0x0e0aa354 */
	P723_RAM_VENEER nrfx_saadc_init /*  38: 0x2300db08 -> 0x0e0aa1dc */
	P723_RAM_VENEER dtm_tr_process_command /*  39: 0x2300db10 -> 0x0e08c3ac */
	P723_RAM_VENEER nrfx_gpiote_trigger_disable /*  40: 0x2300db18 -> 0x0e0a9b80 */
	P723_RAM_VENEER ble_get_slot_key2 /*  41: 0x2300db20 -> 0x0e088864 */
	P723_RAM_VENEER mram_raw_read /*  42: 0x2300db28 -> 0x0e089258 */
	P723_RAM_VENEER sys_arch_reboot /*  43: 0x2300db30 -> 0x0e094210 */
	P723_RAM_VENEER led_poll_16ms_div /*  44: 0x2300db38 -> 0x0e08ad4c */
	P723_RAM_VENEER wdt010_feed /*  45: 0x2300db40 -> 0x0e08b658 */
	P723_RAM_VENEER led_set_override_mode /*  46: 0x2300db48 -> 0x0e08a228 */
	P723_RAM_VENEER ble_vendor_notify_fff2 /*  47: 0x2300db50 -> 0x0e088924 */
	P723_RAM_VENEER sys_clock_cycle_get_32 /*  48: 0x2300db58 -> 0x0e0a771c */
	P723_RAM_VENEER __aeabi_f2iz /*  49: 0x2300db60 -> 0x0e08191c */
	P723_RAM_VENEER batt_read_mv /*  50: 0x2300db68 -> 0x0e0869a0 */
	P723_RAM_VENEER nrfx_saadc_mode_trigger /*  51: 0x2300db70 -> 0x0e0aa4d0 */
	P723_RAM_VENEER arch_irq_connect_dynamic /*  52: 0x2300db78 -> 0x0e094400 */
	P723_RAM_VENEER nrfx_gpiote_in_is_set /*  53: 0x2300db80 -> 0x0e0a960c */
	P723_RAM_VENEER suit_metadata_version_from_array /*  54: 0x2300db88 -> 0x0e0a9044 */
	P723_RAM_VENEER memcmp /*  55: 0x2300db90 -> 0x0e0b1872 */
	P723_RAM_VENEER __aeabi_f2uiz /*  56: 0x2300db98 -> 0x0e081968 */
	P723_RAM_VENEER mram_raw_erase /*  57: 0x2300dba0 -> 0x0e089220 */
	P723_RAM_VENEER nrfx_saadc_channels_deconfig /*  58: 0x2300dba8 -> 0x0e0aa360 */
	P723_RAM_VENEER suit_get_installed_manifest_info /*  59: 0x2300dbb0 -> 0x0e0a8e68 */
	P723_RAM_VENEER dbg_uart_read_buf /*  60: 0x2300dbb8 -> 0x0e08b540 */
	P723_RAM_VENEER z_impl_k_event_post /*  61: 0x2300dbc0 -> 0x0e0b0acc */
	P723_RAM_VENEER z_impl_k_timer_stop /*  62: 0x2300dbc8 -> 0x0e0b0848 */
	P723_RAM_VENEER z_impl_k_wakeup /*  63: 0x2300dbd0 -> 0x0e0afdf4 */
	P723_RAM_VENEER led_get_sync_breathe_step /*  64: 0x2300dbd8 -> 0x0e08a8e4 */
	P723_RAM_VENEER nrfx_gpiote_trigger_enable /*  65: 0x2300dbe0 -> 0x0e0a9aa4 */
	P723_RAM_VENEER batt_update_soc /*  66: 0x2300dbe8 -> 0x0e0869e8 */
	P723_RAM_VENEER led_set_direct_rgb /*  67: 0x2300dbf0 -> 0x0e08a1e0 */
	P723_RAM_VENEER led_get_sync_hue /*  68: 0x2300dbf8 -> 0x0e08a904 */
	P723_RAM_VENEER ble_backup_tick /*  69: 0x2300dc00 -> 0x0e088568 */
	P723_RAM_VENEER mpsl_fem_lna_configuration_clear /*  70: 0x2300dc08 -> 0x0e07ef14 */
	P723_RAM_VENEER mpsl_fem_pa_configuration_clear /*  71: 0x2300dc10 -> 0x0e07ef08 */
	P723_RAM_VENEER mpsl_fem_disable /*  72: 0x2300dc18 -> 0x0e07eee4 */
	P723_RAM_VENEER nrfx_saadc_uninit /*  73: 0x2300dc20 -> 0x0e0aa2a8 */
	P723_RAM_VENEER pwm133_init_rgb /*  74: 0x2300dc28 -> 0x0e08ab98 */
	P723_RAM_VENEER pwm133_stop_rgb /*  75: 0x2300dc30 -> 0x0e08ac1c */
	P723_RAM_VENEER z_impl_k_busy_wait /*  76: 0x2300dc38 -> 0x0e0add94 */
	P723_RAM_VENEER mram_write_meta_flag /*  77: 0x2300dc40 -> 0x0e089938 */
	P723_RAM_VENEER ble_link_ready_tick /*  78: 0x2300dc48 -> 0x0e08846c */
	P723_RAM_VENEER led_set_pairing_mode /*  79: 0x2300dc50 -> 0x0e08a134 */
	P723_RAM_VENEER k_work_queue_init /*  80: 0x2300dc58 -> 0x0e0af034 */
	P723_RAM_VENEER nrfx_timer_init /*  81: 0x2300dc60 -> 0x0e0aac58 */
	P723_RAM_VENEER mpsl_fem_deactivate_now /*  82: 0x2300dc68 -> 0x0e07ef20 */
	P723_RAM_VENEER mram_read_profiles_blob /*  83: 0x2300dc70 -> 0x0e089a20 */
	P723_RAM_VENEER dtm_init_default /*  84: 0x2300dc78 -> 0x0e08c6c0 */
	P723_RAM_VENEER sqrt /*  85: 0x2300dc80 -> 0x0e0b1614 */
	P723_RAM_VENEER z_arm_int_exit /*  86: 0x2300dc88 -> 0x0e093e8c */
	P723_RAM_VENEER batt_is_charging /*  87: 0x2300dc90 -> 0x0e08b6bc */
	P723_RAM_VENEER mram_raw_write /*  88: 0x2300dc98 -> 0x0e08928c */
	P723_RAM_VENEER led_set_event_mode /*  89: 0x2300dca0 -> 0x0e08a2a0 */
	P723_RAM_VENEER led_set_meter_value /*  90: 0x2300dca8 -> 0x0e08a78c */
	P723_RAM_VENEER led_apply_zone_cfg /*  91: 0x2300dcb0 -> 0x0e08a800 */
	P723_RAM_VENEER ble_notify_dpi_change /*  92: 0x2300dcb8 -> 0x0e088ba4 */
	P723_RAM_VENEER nrfx_gpiote_init /*  93: 0x2300dcc0 -> 0x0e0a99d0 */
	P723_RAM_VENEER __aeabi_fadd /*  94: 0x2300dcc8 -> 0x0e08146c */
	P723_RAM_VENEER dbg_uart_poll_tx /*  95: 0x2300dcd0 -> 0x0e08b5ac */
	P723_RAM_VENEER led_check_wake_allowed /*  96: 0x2300dcd8 -> 0x0e08ab24 */
	P723_RAM_VENEER z_impl_k_event_init /*  97: 0x2300dce0 -> 0x0e0b0ac0 */
	P723_RAM_VENEER ble_disconnect_wait /*  98: 0x2300dce8 -> 0x0e088428 */
	P723_RAM_VENEER __aeabi_ui2d /*  99: 0x2300dcf0 -> 0x0e080e68 */
	P723_RAM_VENEER uarte137_init /* 100: 0x2300dcf8 -> 0x0e08adf0 */
	P723_RAM_VENEER k_work_init /* 101: 0x2300dd00 -> 0x0e0aee54 */
	P723_RAM_VENEER memset /* 102: 0x2300dd08 -> 0x0e0b185a */
	P723_RAM_VENEER z_impl_k_sleep /* 103: 0x2300dd10 -> 0x0e0afdbc */
	P723_RAM_VENEER mram_write_misc_item /* 104: 0x2300dd18 -> 0x0e08980c */
	P723_RAM_VENEER nrfx_timer_uninit /* 105: 0x2300dd20 -> 0x0e0aacac */
	P723_RAM_VENEER nrfx_timer_compare /* 106: 0x2300dd28 -> 0x0e0aad24 */
	P723_RAM_VENEER led_is_chg_done /* 107: 0x2300dd30 -> 0x0e08a8d8 */
	P723_RAM_VENEER demo_tick /* 108: 0x2300dd38 -> 0x0e0890bc */
	P723_RAM_VENEER __aeabi_ui2f /* 109: 0x2300dd40 -> 0x0e0815cc */
	P723_RAM_VENEER led_engine_tick /* 110: 0x2300dd48 -> 0x0e08a6e8 */
	P723_RAM_VENEER mpsl_fem_pa_configuration_set /* 111: 0x2300dd50 -> 0x0e07eef0 */
	P723_RAM_VENEER z_arm_irq_priority_set /* 112: 0x2300dd58 -> 0x0e0943a4 */
	P723_RAM_VENEER usb_usbd_shutdown /* 113: 0x2300dd60 -> 0x0e08b458 */
	P723_RAM_VENEER printk /* 114: 0x2300dd68 -> 0x0e08d48c */
	P723_RAM_VENEER __aeabi_i2f /* 115: 0x2300dd70 -> 0x0e0815d4 */
	P723_RAM_VENEER ble_send_hid_packet /* 116: 0x2300dd78 -> 0x0e088bd8 */
	P723_RAM_VENEER ble_slot_load_mram /* 117: 0x2300dd80 -> 0x0e08831c */
	P723_RAM_VENEER ble_unpair_and_reset /* 118: 0x2300dd88 -> 0x0e08838c */
	P723_RAM_VENEER usb_hid0_send_vendor /* 119: 0x2300dd90 -> 0x0e08af80 */
	P723_RAM_VENEER demo_on_motion /* 120: 0x2300dd98 -> 0x0e08907c */
	P723_RAM_VENEER led_enter_meter_mode /* 121: 0x2300dda0 -> 0x0e08a760 */
	P723_RAM_VENEER mpsl_fem_lna_configuration_set /* 122: 0x2300dda8 -> 0x0e07eefc */
	P723_RAM_VENEER ble_get_slot_mac /* 123: 0x2300ddb0 -> 0x0e0887b8 */
	P723_RAM_VENEER ble_get_slot_key1 /* 124: 0x2300ddb8 -> 0x0e08880c */
	P723_RAM_VENEER _arch_isr_direct_pm /* 125: 0x2300ddc0 -> 0x0e0943e0 */
	P723_RAM_VENEER led_set_connected_flash /* 126: 0x2300ddc8 -> 0x0e08a184 */
	P723_RAM_VENEER nrfx_saadc_channel_config /* 127: 0x2300ddd0 -> 0x0e0aa328 */
	P723_RAM_VENEER usb_can_remote_wakeup /* 128: 0x2300ddd8 -> 0x0e08b398 */
	P723_RAM_VENEER mram_read_meta_flag /* 129: 0x2300dde0 -> 0x0e08999c */
	P723_RAM_VENEER usb_hid1_send_mouse /* 130: 0x2300dde8 -> 0x0e08b018 */
	P723_RAM_VENEER k_work_submit_to_queue /* 131: 0x2300ddf0 -> 0x0e0aeea8 */
	P723_RAM_VENEER usb_hid2_send_kbd /* 132: 0x2300ddf8 -> 0x0e08b0b8 */
	P723_RAM_VENEER __aeabi_fsub /* 133: 0x2300de00 -> 0x0e081468 */
	P723_RAM_VENEER arch_irq_disable /* 134: 0x2300de08 -> 0x0e09437c */
	P723_RAM_VENEER nrfx_timer_021_irq_handler /* 135: 0x2300de10 -> 0x0e0aadcc */
	P723_RAM_VENEER ble_bas_periodic_notify /* 136: 0x2300de18 -> 0x0e088a04 */
	P723_RAM_VENEER ble_on_adv_timeout /* 137: 0x2300de20 -> 0x0e08876c */
	P723_RAM_VENEER __aeabi_fdiv /* 138: 0x2300de28 -> 0x0e0817e4 */
