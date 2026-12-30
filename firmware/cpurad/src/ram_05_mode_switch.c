/*
 * ASUS ROG Harpe II Ace (P723) — Nordic nRF54H20 (cpurad)
 * TU ram_05: Bootloader Entry, Idle/Zone Mode Switch & RF/USB Input Pump
 * (0x23005E2C..0x230065E0, 10 functions)
 */

#include "p723_unified.h"

/* Initialized (.data) mode-switch / polling-rate globals (LIFO -> 0x2300F97C, 0x230109DE..DF) */
uint32_t g_poll_timer_reload = 50U;                  /* 0x2300F97C */
uint8_t  g_is_8k_flag        = 1U;                   /* 0x230109DF */
uint8_t  g_rf_rate_cache     = 1U;                   /* 0x230109DE */

/* Zero-initialized (.bss) input/HID pump, circle-test & RF command ring state (LIFO order) */
p723_burst_state_t __aligned(8) g_burst_state;       /* 0x230130F0 */
p723_mouse_pkt8_t   g_live_mouse_pkt;                /* 0x230184E0 */
p723_mouse_pkt_t    g_usb_mouse_pkt;                 /* 0x230184D4 */
uint8_t             g_usb_boot_pkt[4];               /* 0x230184D0 */
uint8_t __aligned(4) g_hid_kbd_buf[20];              /* 0x230184BC */
uint8_t __aligned(4) g_hid_consumer_buf[4];          /* 0x230184B8 */
uint32_t            g_hid_pending;                   /* 0x230184B4 */
int32_t             g_rf_cmd_wr;                     /* 0x230184B0 */
int32_t             g_rf_cmd_rd;                     /* 0x230184AC */
p723_rf_cmd_slot_t  g_rf_cmd_ring[5];                /* 0x23018364 */
uint32_t            g_rapid_fire_mode;               /* 0x23018360 */
uint32_t            g_rapid_fire_intv[3];            /* 0x23018354 */
uint8_t __aligned(4) g_usb_mouse_dirty;              /* 0x23018350 */
p723_xy_ring_t      g_xy_ring[16];                   /* 0x23018310 */
int32_t             g_xy_ring_wr;                    /* 0x2301830C */
int32_t             g_xy_ring_rd;                    /* 0x23018308 */
p723_usb_hid_slot_t g_usb_hid_q[5];                  /* 0x23018294 */
int32_t             g_poll_rate_idx;                 /* 0x23018290 */
uint32_t            g_burst_hold_ticks;              /* 0x2301828C */
uint32_t            g_usb_tx_stats[3];               /* 0x23018280 */
int32_t             g_idle_cnt;                      /* 0x2301827C */
int32_t             g_idle_div;                      /* 0x23018278 */
int32_t             g_idle_reload;                   /* 0x23018274 */
int32_t             g_circle_idx;                    /* 0x23018270 */
int32_t             g_circle_rem_x;                  /* 0x2301826C */
int32_t             g_circle_rem_y;                  /* 0x23018268 */
uint32_t            g_low_rate_accum;                /* 0x23018264 */
int32_t             g_usb_boot_tick;                 /* 0x23018260 */
int32_t             g_usb_idle_accum;                /* 0x2301825C */
uint8_t             g_usb_kbd_prev[24];              /* 0x23018244 */
uint8_t             g_live_btn_dummy[4];             /* 0x23018240 */
p723_tx_frame_t __aligned(4) g_tx_rf_frame;          /* 0x23018200 (hdr[8] + ext[64]) */
uint32_t            g_keymap_prev_state[9];          /* 0x230181DC */
int32_t             g_wheel_dir_hold;                /* 0x230181D8 */
uint32_t            g_wheel_rel_cnt;                 /* 0x230181D4 */
uint8_t             g_rf_cmd_busy;                   /* 0x2301D898 */
uint8_t             g_diag_extra_a;                  /* 0x2301D897 */
uint8_t             g_diag_extra_b;                  /* 0x2301D896 */
uint8_t             g_fn_layer_active;               /* 0x2301D895 */
uint8_t             g_usb_hid_q_wr;                  /* 0x2301D894 */
uint8_t             g_usb_hid_q_rd;                  /* 0x2301D893 */
uint8_t             g_ble_dpi_notify_val;            /* 0x2301D892 */
uint8_t             g_circle_test_en;                /* 0x2301D891 */
uint8_t             g_usb_btn_prev;                  /* 0x2301D890 */
uint8_t             g_usb_high_latency;              /* 0x2301D88F */
uint8_t             g_usb_consumer_prev;             /* 0x2301D88E */

/* Local volatile bitfield/scalar overlays matching orig_cpurad.bin codegen */
typedef struct {
    uint32_t kbd      : 1;
    uint32_t consumer : 1;
    uint32_t rsv      : 30;
} p723_hid_pending_bits_t;

typedef struct {
    uint8_t wheel   : 6;
    uint8_t has_cmd : 1;
    uint8_t rsv     : 1;
} p723_wheel_flags_bits_t;

typedef struct {
    uint8_t btns : 5;
    uint8_t rsv  : 3;
} p723_buttons_bits_t;

#define HID_PENDING_BITS ((volatile p723_hid_pending_bits_t *)(uintptr_t)&g_hid_pending)
#define LIVE_WF_BITS     ((p723_wheel_flags_bits_t *)(uintptr_t)&g_live_mouse_pkt.wheel_flags)
#define LIVE_BTN_BITS    ((p723_buttons_bits_t *)(uintptr_t)&g_live_mouse_pkt.buttons)
#define RF_CMD_RD        (*(volatile int32_t *)(uintptr_t)&g_rf_cmd_rd)
#define RF_CMD_WR        (*(volatile int32_t *)(uintptr_t)&g_rf_cmd_wr)
#define RF_CMD_BUSY      (*(volatile uint8_t *)(uintptr_t)&g_rf_cmd_busy)
#define IS_8K_FLAG_V     (*(volatile uint8_t *)(uintptr_t)&g_is_8k_flag)
#define DEBOUNCE_SHIFT_V (*(volatile uint32_t *)(uintptr_t)&g_debounce_shift)
#define CONN_MODE_V      (*(volatile uint32_t *)(uintptr_t)&g_conn_mode)

/* 0x23005E2C..0x23005ECC (160 B) */
void enter_bootloader_magic(void)
{
    int hold_ms = 0;

    for (int i = 0; i < 200; i++) {
        optical_strobe_13us_start(1U);
        buttons_wheel_sub_23004c10();

        uint8_t lmb = g_optical_state[0];
        uint8_t rmb = g_optical_state[1];
        if ((NRF_P0->IN & BIT(6)) != 0U) {
            return;
        }
        if (lmb == 0U || rmb == 0U) {
            return;
        }

        if ((NRF_P2->IN & BIT(3)) == 0U) {
            uint32_t magic[4] = { 0U, 0U, 0U, 0U };
            main_sub_23003f5c("=EN_BL");
            magic[0] = P723_BOOT_MAGIC_WORD;
            uint32_t err = mram_raw_write(P723_MRAM_BOOT_MAGIC_ADDR, magic, 16U);
            if (err != 0U) {
                main_sub_23003ebc(err);
                main_sub_23003f5c("=WR MGC CODE F");
            }
            p723_mark_intentional_reboot();
            sys_reboot_cold();
        } else {
            delay_ms_busy(1U);
            hold_ms++;
            if (hold_ms > 199) {
                return;
            }
        }
    }
}

/* 0x23005ECC..0x23005F84 (184 B) */
void idle_state_handler(void)
{
    uint32_t conn = g_conn_mode;
    if ((conn & P723_CONN_USB) == 0U) {
        if (p723_sf_test(P723_SF_BIT_IDLE_SLEEP)) {
            if (g_idle_cnt != 0) {
                p723_sf_clear(P723_SF_BIT_IDLE_SLEEP);
                main_sub_23003f5c("idle resume");
            }
        } else if (!p723_sf_test(P723_SF_BIT_CUTOFF_DIAG) &&
                   !p723_sf_test(P723_SF_BIT_DEMO_OPT_TEST) &&
                   !p723_sf_test(P723_SF_BIT_IDLE_DISABLE) &&
                   !p723_sf_test(P723_SF_BIT_PAIRING)) {
            int32_t cnt = g_idle_cnt;
            if (cnt != 0) {
                cnt--;
                g_idle_cnt = cnt;
                if (cnt <= 0) {
                    p723_sf_set(P723_SF_BIT_IDLE_SLEEP);
                    pm_notify_suspend((uint8_t)conn);
                    main_sub_23003f5c("enter idle");
                } else if ((conn & P723_CONN_MASK) == P723_CONN_BLE) {
                    if (cnt == 1) {
                        if (g_ble_idle_notified != 0U) {
                            g_ble_idle_notified = 0U;
                            profiles_sub_23000300(0U);
                        }
                    } else {
                        if (g_ble_idle_notified == 0U) {
                            g_ble_idle_notified = 1U;
                            profiles_sub_23000300(1U);
                        }
                    }
                }
            }
        }
    }
}

/* 0x23005F84..0x23005FD0 (76 B) */
void zone_mode_toggle(void)
{
    uint8_t val;

    mram_read_meta_flag(3U, &val);

    bool zm = ((g_conn_mode & P723_CONN_RF24G) != 0U) && ((val & 1U) != 0U);
    p723_sf_assign(P723_SF_BIT_ZONE_MODE, zm);

    main_sub_23003e84(p723_sf_test(P723_SF_BIT_ZONE_MODE) ? 1U : 0U);
    main_sub_23003f5c("=zone");
}

/* 0x23005FD0..0x23006014 (68 B) */
__attribute__((noinline))
uint8_t mode_switch_sub_23005fd0(uint8_t *dst)
{
    RF_CMD_RD++;
    if (RF_CMD_RD > 4) {
        RF_CMD_RD = 0;
    }

    uint8_t hdr = g_rf_cmd_ring[RF_CMD_RD].hdr;
    uint8_t len = hdr & 0x7FU;
    if (len <= 64U) {
        memcpy(dst, g_rf_cmd_ring[RF_CMD_RD].data, len);
    }
    return hdr;
}

/* 0x23006014..0x230062F0 (732 B) */
void mode_switch_sub_23006014(void)
{
    uint32_t conn = g_conn_mode & P723_CONN_MASK;

    if (conn == P723_CONN_RF24G || g_rf_test_flag == P723_RF_TEST_MAGIC) {
        if (esb_tx_full() != 0) {
            if (p723_sf_test(P723_SF_BIT_DPI_SLEEP_LCK)) {
                dpi_step_adjust((int16_t)g_wheel_delta);
                g_wheel_delta = 0;
            }
            return;
        }
    } else if (conn == P723_CONN_BLE) {
        if (g_ble_tx_ready == 0U || g_ble_connected == 0U) {
            return;
        }
        g_ble_tx_ready = 0U;
    }

    switch (g_circle_test_en) {
    case 0U:
        g_live_mouse_pkt.dx = g_sensor_dx;
        g_sensor_dx = 0;
        g_live_mouse_pkt.dy = g_sensor_dy;
        g_sensor_dy = 0;
        break;
    default: {
        int32_t idx = g_circle_idx;
        int32_t sx = g_circle_test_x[idx];
        int32_t sy = g_circle_test_y[idx];
        idx++;
        if (idx >= 1000) {
            idx = 0;
        }
        g_circle_idx = idx;

        int32_t div_x = g_circle_div_x;
        int32_t div_y = g_circle_div_y;
        int32_t acc_x = sx + g_circle_rem_x;
        int32_t acc_y = sy + g_circle_rem_y;
        int16_t out_x = (int16_t)(acc_x / div_x);
        int16_t out_y = (int16_t)(acc_y / div_y);
        g_circle_rem_x = acc_x - div_x * out_x;
        g_circle_rem_y = acc_y - div_y * out_y;

        g_sensor_dy = 0;
        g_live_mouse_pkt.dx = out_x;
        g_live_mouse_pkt.dy = out_y;
        g_sensor_dx = 0;
        break;
    }
    }

    g_live_mouse_pkt.wheel_flags &= 0x3FU;

    if (g_stats.stats_en != 0U) {
        profiles_sub_2300063c(g_live_mouse_pkt.dx, g_live_mouse_pkt.dy);
    }

    unsigned int wkey = irq_lock();
    int32_t wheel_snap = g_wheel_delta;
    g_wheel_delta = 0;
    irq_unlock(wkey);

    if (p723_sf_test(P723_SF_BIT_DPI_SLEEP_LCK)) {
        dpi_step_adjust((int16_t)wheel_snap);
    } else {
        keymap_hid_dispatch(NULL, &wheel_snap, NULL, 0U, 0U);
    }

    if (g_stats.live_btn_notify != 0U) {
        profiles_sub_23000cf8(NULL, &wheel_snap, g_live_btn_dummy);
    }

    if (p723_sf_test(P723_SF_BIT_CUTOFF_DIAG)) {
        profiles_sub_23000748(NULL, &wheel_snap, NULL);
    }

    g_live_mouse_pkt.buttons &= 0x1FU;

    demo_on_motion((const p723_mouse_pkt_t *)&g_live_mouse_pkt);
    memcpy(&g_tx_mouse_pkt, &g_live_mouse_pkt, 8U);

    if (HID_PENDING_BITS->kbd != 0U) {
        if ((g_conn_mode & P723_CONN_MASK) == P723_CONN_USB) {
            buttons_wheel_sub_23005184(0x14U, g_hid_kbd_buf, 0xD0U);
        } else {
            mode_switch_sub_230062f0(0x14U, g_hid_kbd_buf, 0xD0U);
        }
        HID_PENDING_BITS->kbd = 0U;
    }

    if (HID_PENDING_BITS->consumer != 0U) {
        if ((g_conn_mode & P723_CONN_MASK) == P723_CONN_USB) {
            buttons_wheel_sub_23005184(2U, g_hid_consumer_buf, 0xD6U);
        } else {
            mode_switch_sub_230062f0(2U, g_hid_consumer_buf, 0xD6U);
        }
        HID_PENDING_BITS->consumer = 0U;
    }

    uint8_t tx_len = 8U;
    unsigned int key = irq_lock();
    bool has_ext = (RF_CMD_WR != RF_CMD_RD && RF_CMD_BUSY == 0U);
    uint8_t hdr = 0U;
    if (has_ext) {
        hdr = mode_switch_sub_23005fd0(g_tx_ext_payload);
    }
    irq_unlock(key);
    if (has_ext) {
        uint8_t ext_len = hdr & 0x7FU;
        if (ext_len > sizeof(g_tx_rf_frame.ext)) {
            ext_len = (uint8_t)sizeof(g_tx_rf_frame.ext);
        }
        if ((hdr & 0x80U) != 0U) {
            LIVE_WF_BITS->has_cmd = 1U;
        }
        tx_len = (uint8_t)(ext_len + 8U);
    }

    g_tx_mouse_pkt.wheel_flags = g_live_mouse_pkt.wheel_flags;

    if (g_rf_test_flag == P723_RF_TEST_MAGIC) {
        rf_24g_encode_tx((const struct p723_rf_input_pkt *)&g_tx_rf_frame, tx_len, 0U);
    } else if ((g_conn_mode & P723_CONN_USB) != 0U) {
        buttons_wheel_sub_230051dc((const p723_mouse_pkt_t *)&g_tx_rf_frame);
    } else if ((g_conn_mode & P723_CONN_RF24G) != 0U) {
        rf_24g_encode_tx((const struct p723_rf_input_pkt *)&g_tx_rf_frame, tx_len, 0U);
    } else if ((g_conn_mode & P723_CONN_BLE) != 0U) {
        ble_send_hid_packet((const uint8_t *)&g_tx_rf_frame, tx_len);
    }

    LIVE_WF_BITS->wheel = 0U;
}

/* 0x230062F0..0x230063E4 (244 B) */
__attribute__((noinline))
int mode_switch_sub_230062f0(uint8_t len, const void *data, uint8_t cmd_tag)
{
    if (data == NULL) {
        return -1;
    }

    switch (cmd_tag) {
    case 0U:
        if (len > 64U) {
            return -1;
        }
        break;
    case 0xD0U:
    case 0xD3U:
    case 0xD4U:
    case 0xD6U:
    case 0xD8U:
    case 0xD9U:
        if (len > 63U) {
            return -1;
        }
        break;
    default:
        return -3;
    }

    unsigned int key = irq_lock();
    int32_t next_wr = (RF_CMD_WR >= 4) ? 0 : (RF_CMD_WR + 1);
    if (next_wr == RF_CMD_RD) {
        irq_unlock(key);
        return -2;
    }

    RF_CMD_BUSY = 1U;
    if (cmd_tag == 0U) {
        g_rf_cmd_ring[next_wr].hdr = len;
        memcpy(g_rf_cmd_ring[next_wr].data, data, len);
    } else {
        g_rf_cmd_ring[next_wr].hdr = (uint8_t)((len + 1U) | 0x80U);
        g_rf_cmd_ring[next_wr].data[0] = cmd_tag;
        memcpy(&g_rf_cmd_ring[next_wr].data[1], data, len);
    }
    RF_CMD_WR = next_wr;
    RF_CMD_BUSY = 0U;
    irq_unlock(key);

    if (cmd_tag == 0U) {
        uint8_t first = (len > 0U) ? ((const uint8_t *)data)[0] : 0U;
        if (first != 0xFDU) {
            main_sub_23003e84(first);
            main_sub_23003f5c("=ECMD");
        }
    } else {
        /* Suppress D8=ICMD log spam for per-click 0x12 0x01 live-button notifications
         * so g_dbg_ring[512] preserves real crash / RF / PM post-mortem logs. */
        const uint8_t *b = (const uint8_t *)data;
        bool is_live_btn = (cmd_tag == 0xD8U) && (len >= 2U) &&
                           (b[0] == 0x12U) && (b[1] == 0x01U);
        if (!is_live_btn) {
            main_sub_23003e84(cmd_tag);
            main_sub_23003f5c("=ICMD");
        }
    }

    return 0;
}

/* 0x230063E4..0x230063F8 (20 B) */
void mode_switch_sub_230063e4(void)
{
    g_idle_cnt = g_idle_reload;
    led_idle_dim_notify_activity();
}

/* 0x230063F8..0x23006464 (108 B) */
void mode_switch_sub_230063f8(int32_t timeout)
{
    uint32_t v;
    int32_t cnt_v;

    if (timeout != 0) {
        p723_sf_clear(P723_SF_BIT_IDLE_DISABLE);
        int32_t t0 = timeout;
        int32_t d = g_idle_div;
        if (d != 0) {
            cnt_v = t0 / d;
            v = (uint32_t)cnt_v;
        } else {
            cnt_v = t0;
            v = (uint32_t)t0;
        }
        *(uint32_t *)(uintptr_t)&g_idle_reload = v;
    } else {
        p723_sf_set(P723_SF_BIT_IDLE_DISABLE);
        *(uint32_t *)(uintptr_t)&g_idle_reload = 0xFFFFU;
        g_ble_idle_notified = 1U;
        v = 0xFFFFU;
        cnt_v = 0xFFFF;
    }

    g_idle_cnt = cnt_v;
    main_sub_23003f7c((uint16_t)v);
    main_sub_23003f5c("=IdleCnt");
}

/* 0x23006464..0x23006478 (20 B) */
void mode_switch_sub_23006464(int32_t enable)
{
    const void *p = (const void *)(uintptr_t)enable;
    g_idle_div = (p != NULL) ? 30 : 0;
}

/* 0x23006478..0x230065E0 (360 B) */
void mode_switch_sub_23006478(uint32_t rate_div)
{
    typedef void (*p723_set_ms_2arg_t)(uint32_t, uint32_t);
    uint8_t active_prof = g_sys_cfg.active_profile;
    if (active_prof >= P723_NUM_PROFILES) {
        active_prof = 0U;
    }

    if (p723_sf_test(P723_SF_BIT_POWER_SAVE)) {
        uint8_t ps_idx = g_profiles_ram[active_prof].power_save_poll_idx;
        if (ps_idx > 6U) {
            ps_idx = 0U;
        }
        uint32_t expected = (uint32_t)(64U >> ps_idx);
        uint32_t cur = rate_div;
        if (cur != expected) {
            return;
        }
    }

    if (esb_get_sync_mode() != 0) {
        if (rate_div < 8U) {
            rate_div = 8U;
        }
        g_poll_rate_idx = (int32_t)rate_div;
        g_is_8k_flag = 0U;
    } else {
        g_poll_rate_idx = (int32_t)rate_div;
        g_is_8k_flag = (uint8_t)(rate_div == 1U);
    }

    if (rate_div > 7U) {
        DEBOUNCE_SHIFT_V = 3U;
        g_poll_timer_reload = 50U;
    } else if (rate_div > 3U) {
        DEBOUNCE_SHIFT_V = 2U;
        g_poll_timer_reload = 25U;
    } else if (rate_div > 1U) {
        DEBOUNCE_SHIFT_V = 1U;
        g_poll_timer_reload = 12U;
    } else {
        DEBOUNCE_SHIFT_V = 0U;
        g_poll_timer_reload = 6U;
    }

    uint16_t deb_base = profiles_sub_230008a4();
    *(volatile uint32_t *)&g_debounce_ticks = (uint32_t)((int32_t)deb_base >> DEBOUNCE_SHIFT_V);

    if (p723_sf_test(P723_SF_BIT_ZONE_MODE)) {
        ((p723_set_ms_2arg_t)(uintptr_t)g_sensor_vtable.set_motion_sync)(0U, main_sub_23003e34());
    } else {
        uint8_t ms = (g_profiles_ram[active_prof].motion_sync != 0U) ? 1U : 0U;
        ((p723_set_ms_2arg_t)(uintptr_t)g_sensor_vtable.set_motion_sync)(ms, main_sub_23003e34());
    }

    uint8_t prev_mode = g_sensor_mode;
    if (g_poll_rate_idx > 7 && !p723_sf_test(P723_SF_BIT_ZONE_MODE)) {
        g_sensor_vtable.set_mode_hp(0U);
    } else {
        g_sensor_vtable.set_mode_cg();
    }

    /* SM_HP <-> SM_CG overwrites 23 Bank 0x18 regs — restore active profile
     * surface calibration & LOD whenever an actual sensor mode transition occurred. */
    if (g_sensor_mode != prev_mode) {
        const p723_profile_t *prof = &g_profiles_ram[active_prof];
        uint8_t cal_en = (prof->surf_cal_mode == 0xFFU) ? 0U : 1U;
        g_sensor_vtable.apply_surface_cal(cal_en, prof->surf_cal_p1,
                                          prof->surf_cal_p2, prof->surf_cal_p3);
        g_sensor_vtable.set_lod(prof->lod_level);
    }

    uint32_t is_rf = g_conn_mode & P723_CONN_RF24G;
    if ((is_rf != 0U)) {
        polling_timer_update_if_active(rate_div);
        uint32_t r = rate_div;
        if (r != 0U) {
            g_rf_rate_cache = (uint8_t)r;
        } else {
            r = g_rf_rate_cache;
        }
        uint8_t r8;
        r8 = (uint8_t)r;
        uint8_t pkt[2];
        *(volatile uint8_t *)&pkt[0] = r8;
        *(volatile uint8_t *)&pkt[1] = g_sys_cfg.rf_pairing_state;
        mode_switch_sub_230062f0(2U, pkt, 0xD9U);
    } else {
        polling_timer_update_if_active(rate_div);
    }
}
