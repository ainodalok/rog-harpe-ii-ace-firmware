cmake_minimum_required(VERSION 3.20.0)
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(p723_cpurad_full)

zephyr_include_directories(
    src
    ${ZEPHYR_NRF_MODULE_DIR}/subsys/suit/memory_layout/include
    ${ZEPHYR_NRF_MODULE_DIR}/subsys/suit/envelope_info/include
)
target_include_directories(app BEFORE PRIVATE src/esb)

# Match ASUS west-based __FILE__ prefix (WEST_TOPDIR/zephyr/...) in BT_ASSERT strings
zephyr_compile_options(-fmacro-prefix-map=${ZEPHYR_BASE}=WEST_TOPDIR/zephyr)

# Exact 26 translation units matching orig_cpurad.bin MRAM_APP text, .rodata,
# .data, .bss, DMA_RAM3x_RAD, and .noinit link order simultaneously.
target_sources(app PRIVATE
    src/ram_01_adc_battery.c
    src/ram_02_profiles_hid.c
    src/mram_01_main.c
    src/mram_02a_ble_code.c
    src/mram_02b_ble_data.c
    src/mram_03_demo_mode.c
    src/ram_03_utils_crc_log.c
    src/ram_04_buttons_keymap.c
    src/mram_04_mram_storage.c
    src/mram_05a_led_engine.c
    src/ram_05_mode_switch.c
    src/ram_06a_sensor.c
    src/mram_05b_pwm133.c
    src/ram_06b_wheel.c
    src/ram_07_rf_esb_txrx.c
    src/ram_08_spim131.c
    src/ram_09a_threads.c
    src/mram_06_uarte_dbg.c
    src/mram_07_usb_hid.c
    src/mram_08a_dbg_uart.c
    src/ram_09b_sys_state.c
    src/mram_08b_wdt_batt.c
    src/ram_09c_sleep_pm.c
    src/esb/esb.c
    src/esb/esb_dppi.c
    src/mram_09a_dtm.c
    src/mram_09b_dtm_hw.c
    src/mram_09c_dtm_twowire.c
    src/mram_10a_dfu_input.c
    src/mram_10b_dfu_hid.c
    src/mram_10c_dfu_core.c
    src/veneers_ram.S
    src/veneers_mram.S
)

# Exact ESB configuration macros (compiled inside libapp.a just like orig_cpurad.bin)
target_compile_definitions(app PRIVATE
    CONFIG_ESB=1
    CONFIG_ESB_MAX_PAYLOAD_LENGTH=85
    CONFIG_ESB_TX_FIFO_SIZE=8
    CONFIG_ESB_RX_FIFO_SIZE=8
    CONFIG_ESB_PIPE_COUNT=8
    CONFIG_ESB_RADIO_IRQ_PRIORITY=0
    CONFIG_ESB_EVENT_IRQ_PRIORITY=1
    CONFIG_ESB_DYNAMIC_INTERRUPTS=1
    CONFIG_ESB_SYS_TIMER_INSTANCE=21
    CONFIG_ESB_SYS_TIMER_INSTANCE_LEADING_ZERO=1
    CONFIG_ESB_FAST_CHANNEL_SWITCHING=1
    CONFIG_ESB_LOG_LEVEL=0
)

# Keep esb.c byte-copy loops in RAM_TEXT without GCC synthesizing MRAM memcpy calls
set_source_files_properties(src/esb/esb.c PROPERTIES COMPILE_OPTIONS "-fno-builtin-memcpy")

# Preserve exact ascending orig_cpurad.bin VA order for MRAM_APP functions and globals
set_source_files_properties(
    src/mram_01_main.c
    src/mram_02a_ble_code.c
    src/mram_03_demo_mode.c
    src/mram_04_mram_storage.c
    src/mram_05a_led_engine.c
    src/mram_05b_pwm133.c
    src/mram_06_uarte_dbg.c
    src/mram_08a_dbg_uart.c
    src/mram_08b_wdt_batt.c
    src/mram_10b_dfu_hid.c
    src/mram_10c_dfu_core.c
    PROPERTIES COMPILE_OPTIONS "-fno-toplevel-reorder"
)

# Relocate hot-path code & rodata into SRAM (0x23000000), matching orig_cpurad.bin
# Exact ascending orig_cpurad.bin VA order:
#   ram_01..ram_09c -> esb.c -> esb_dppi.c -> nrfx_{dppi,flag32,glue,grtc,spim}
if(CONFIG_CODE_DATA_RELOCATION)
    zephyr_code_relocate(FILES src/ram_01_adc_battery.c    LOCATION RAM_TEXT)
    zephyr_code_relocate(FILES src/ram_01_adc_battery.c    LOCATION RAM_RODATA)
    zephyr_code_relocate(FILES src/ram_02_profiles_hid.c   LOCATION RAM_TEXT)
    zephyr_code_relocate(FILES src/ram_02_profiles_hid.c   LOCATION RAM_RODATA)
    zephyr_code_relocate(FILES src/ram_03_utils_crc_log.c  LOCATION RAM_TEXT)
    zephyr_code_relocate(FILES src/ram_03_utils_crc_log.c  LOCATION RAM_RODATA)
    zephyr_code_relocate(FILES src/ram_04_buttons_keymap.c LOCATION RAM_TEXT)
    zephyr_code_relocate(FILES src/ram_04_buttons_keymap.c LOCATION RAM_RODATA)
    zephyr_code_relocate(FILES src/ram_05_mode_switch.c    LOCATION RAM_TEXT)
    zephyr_code_relocate(FILES src/ram_05_mode_switch.c    LOCATION RAM_RODATA)
    zephyr_code_relocate(FILES src/ram_06a_sensor.c        LOCATION RAM_TEXT)
    zephyr_code_relocate(FILES src/ram_06a_sensor.c        LOCATION RAM_RODATA)
    zephyr_code_relocate(FILES src/ram_06b_wheel.c         LOCATION RAM_TEXT)
    zephyr_code_relocate(FILES src/ram_06b_wheel.c         LOCATION RAM_RODATA)
    zephyr_code_relocate(FILES src/ram_07_rf_esb_txrx.c    LOCATION RAM_TEXT)
    zephyr_code_relocate(FILES src/ram_07_rf_esb_txrx.c    LOCATION RAM_RODATA)
    zephyr_code_relocate(FILES src/ram_08_spim131.c        LOCATION RAM_TEXT)
    zephyr_code_relocate(FILES src/ram_08_spim131.c        LOCATION RAM_RODATA)
    zephyr_code_relocate(FILES src/ram_09a_threads.c       LOCATION RAM_TEXT)
    zephyr_code_relocate(FILES src/ram_09a_threads.c       LOCATION RAM_RODATA)
    zephyr_code_relocate(FILES src/ram_09b_sys_state.c     LOCATION RAM_TEXT)
    zephyr_code_relocate(FILES src/ram_09b_sys_state.c     LOCATION RAM_RODATA)
    zephyr_code_relocate(FILES src/ram_09c_sleep_pm.c      LOCATION RAM_TEXT)
    zephyr_code_relocate(FILES src/ram_09c_sleep_pm.c      LOCATION RAM_RODATA)

    zephyr_code_relocate(FILES src/esb/esb.c               LOCATION RAM_TEXT   NOKEEP)
    zephyr_code_relocate(FILES src/esb/esb.c               LOCATION RAM_RODATA NOKEEP)
    zephyr_code_relocate(FILES src/esb/esb_dppi.c          LOCATION RAM_TEXT   NOKEEP)
    zephyr_code_relocate(FILES src/esb/esb_dppi.c          LOCATION RAM_RODATA NOKEEP)

    zephyr_code_relocate(FILES ${ZEPHYR_HAL_NORDIC_MODULE_DIR}/nrfx/drivers/src/nrfx_dppi.c            LOCATION RAM_TEXT   NOKEEP)
    zephyr_code_relocate(FILES ${ZEPHYR_HAL_NORDIC_MODULE_DIR}/nrfx/helpers/nrfx_flag32_allocator.c    LOCATION RAM_TEXT   NOKEEP)
    zephyr_code_relocate(FILES ${ZEPHYR_BASE}/modules/hal_nordic/nrfx/nrfx_glue.c                      LOCATION RAM_TEXT   NOKEEP)
    zephyr_code_relocate(FILES ${ZEPHYR_HAL_NORDIC_MODULE_DIR}/nrfx/drivers/src/nrfx_grtc.c            LOCATION RAM_TEXT   NOKEEP)
    zephyr_code_relocate(FILES ${ZEPHYR_HAL_NORDIC_MODULE_DIR}/nrfx/drivers/src/nrfx_spim.c            LOCATION RAM_TEXT   NOKEEP)
    zephyr_code_relocate(FILES ${ZEPHYR_HAL_NORDIC_MODULE_DIR}/nrfx/drivers/src/nrfx_spim.c            LOCATION RAM_RODATA NOKEEP)

    # Restore exact orig_cpurad.bin TU & VA order inside generated linker_relocate.ld
    add_custom_target(p723_order_reloc_ld
        COMMAND ${PYTHON_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/scripts/order_reloc_ld.py
                --ld "${ZEPHYR_BINARY_DIR}/include/generated/linker_relocate.ld"
                --dict "${ZEPHYR_BINARY_DIR}/relocation_dict.txt"
                --src-dir "${CMAKE_CURRENT_SOURCE_DIR}/src"
        DEPENDS code_relocation_source_lib
        COMMENT "Ordering .ram_text_reloc and .ram_rodata_reloc to match orig_cpurad.bin VA layout"
    )
    add_dependencies(linker_zephyr_prebuilt_script_target p723_order_reloc_ld)
    add_dependencies(linker_zephyr_final_script_target p723_order_reloc_ld)

    # Retarget cross-boundary Thumb-2 calls to deterministic symbolic veneers before link
    add_custom_target(p723_retarget_veneers
        COMMAND ${PYTHON_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/scripts/retarget_veneers.py
                --build-dir "${CMAKE_BINARY_DIR}"
                --dict "${ZEPHYR_BINARY_DIR}/relocation_dict.txt"
                --map "${CMAKE_CURRENT_SOURCE_DIR}/scripts/veneer_map.json"
                --ar "${CMAKE_AR}"
                --ranlib "${CMAKE_RANLIB}"
        DEPENDS app modules__hal_nordic__nrfx drivers__spi drivers__timer code_relocation_source_lib
        COMMENT "Retargeting cross-boundary calls to deterministic RAM/MRAM veneers"
    )
    add_dependencies(zephyr_pre0 p723_retarget_veneers)
    add_dependencies(zephyr_final p723_retarget_veneers)
endif()
