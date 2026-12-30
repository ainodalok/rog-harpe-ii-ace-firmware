/*
 * ASUS ROG Harpe II Ace (P723) — Nordic nRF54H20 (cpurad)
 * TU ram_02: Onboard Profiles, DPI, Keymap & Armoury Crate HID Dispatcher
 * (0x230002B8..0x23003E34, 35 functions in strict ascending orig_cpurad.bin VA order)
 */

#include "p723_unified.h"

/* ============================================================================
 * Relocated RAM_RODATA Profile & Keymap LUTs (0x2300DE64..0x2300DF94)
 * ========================================================================== */

const uint8_t __aligned(4) g_default_surf_cal[6] = {
	0xFFU, 0xFFU, 0x00U, 0x00U, 0x00U, 0x00U,
};

const p723_rgb_t g_default_dpi_colors[4] = {
	{ 0xFFU, 0x00U, 0x00U },
	{ 0xFFU, 0x00U, 0xFFU },
	{ 0x00U, 0x00U, 0xFFU },
	{ 0x00U, 0xFFU, 0x00U },
};

const p723_sys_cfg_t g_default_sys_cfg = {
	.fw_ver_lo        = 0x0017U,
	.fw_ver_hi        = 0x0008U,
	.num_profiles     = 5U,
	.num_buttons      = 7U,
	.active_profile   = 0U,
	.active_dpi_stage = 2U,
	.active_dpi       = { 0x001FU, 0x001FU },
	.rf_pairing_state = 1U,
	.rsv              = { 0x01U, 0x00U, 0x00U },
};

const uint8_t g_default_led_profiles[5][9] = {
	{ 0x03U, 0x02U, 0x32U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U },
	{ 0x03U, 0x01U, 0x32U, 0xFFU, 0x00U, 0xFFU, 0x00U, 0x00U, 0x00U },
	{ 0x03U, 0x00U, 0x32U, 0x00U, 0x00U, 0xFFU, 0x00U, 0x00U, 0x00U },
	{ 0x03U, 0x01U, 0x32U, 0x00U, 0xFFU, 0x00U, 0x00U, 0x00U, 0x00U },
	{ 0x03U, 0x04U, 0x32U, 0xFFU, 0xFFU, 0x00U, 0x00U, 0x00U, 0x00U },
};

const uint16_t g_default_keymap[5][9] = {
	{ 0x01F0U, 0x01F1U, 0x01F2U, 0x01E4U, 0x01E5U, 0x01E6U, 0x01E0U, 0x01E8U, 0x01E9U },
	{ 0x01F0U, 0x01F1U, 0x01F2U, 0x01E4U, 0x01E5U, 0x01E6U, 0x01E0U, 0x01E8U, 0x01E9U },
	{ 0x01F0U, 0x01F1U, 0x01F2U, 0x01E4U, 0x01E5U, 0x01E6U, 0x01E0U, 0x01E8U, 0x01E9U },
	{ 0x01F0U, 0x01F1U, 0x01F2U, 0x01E4U, 0x01E5U, 0x01E6U, 0x01E0U, 0x01E8U, 0x01E9U },
	{ 0x01F0U, 0x01F1U, 0x01F2U, 0x01E4U, 0x01E5U, 0x01E6U, 0x01E0U, 0x01E8U, 0x01E9U },
};

const uint8_t g_default_dpi_block[44] = {
	0x07U, 0x00U, 0x07U, 0x00U, 0x0FU, 0x00U, 0x0FU, 0x00U, 0x1FU, 0x00U, 0x1FU, 0x00U, 0x3FU, 0x00U, 0x3FU, 0x00U,
	0x63U, 0x06U, 0x02U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x04U, 0x00U, 0x01U, 0x00U,
	0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U,
};

const uint8_t __aligned(4) g_default_power_cfg[5] = {
	0x02U, 0x14U, 0x01U, 0x00U, 0x00U,
};

const uint8_t __aligned(4) g_default_zone_led_cfg[9] = {
	0x03U, 0xF0U, 0x32U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U,
};

const uint8_t __aligned(4) g_default_zone_dpi_poll[6] = {
	0x1FU, 0x00U, 0x1FU, 0x00U, 0x05U, 0x00U,
};

const uint16_t g_debounce_lut[8] = {
	0x0020U, 0x0040U, 0x0060U, 0x0080U, 0x00A0U, 0x00C0U, 0x00E0U, 0x0100U,
};

const uint16_t g_keymap_id_lut[9] = {
	0x01F0U, 0x01F1U, 0x01F2U, 0x01E4U, 0x01E5U, 0x01E6U, 0x01E0U, 0x01E8U, 0x01E9U,
};

const uint8_t g_polling_rate_lut[8] = {
	0x40U, 0x20U, 0x10U, 0x08U, 0x04U, 0x02U, 0x01U, 0x00U,
};

const uint16_t g_sleep_timeout_lut[5] = {
	0x0258U, 0x04B0U, 0x0708U, 0x0BB8U, 0x1770U,
};

/* ============================================================================
 * Zero-Initialized (.bss) Profile & HID Command Buffers (LIFO -> 0x23014DA0..0x23015168)
 * ========================================================================== */

p723_sys_cfg_t   g_sys_cfg;                          /* 0x23015158 */
uint8_t __attribute__((aligned(4))) g_hid_cmd_buf[64]; /* 0x23015118 */
atomic_t         g_hid_cmd_pending;
static atomic_t  g_hid_cmd_busy_nack;
p723_profile_t   g_profiles_ram[P723_NUM_PROFILES];  /* 0x23014E8C */
p723_zone_cfg_t  g_zone_cfg;                         /* 0x23014E4C */
p723_stats_t     g_stats;                            /* 0x23014E44 */
p723_cal_state_t g_cal_state;                        /* 0x23014E3C */
uint8_t __attribute__((aligned(4))) g_surf_resp_buf[60]; /* 0x23014E00 */
uint32_t         g_ble_prof_sw_cnt;                  /* 0x23014DFC */
uint8_t          g_hid_resp_buf[64];                 /* 0x23014DBC */
uint8_t          g_btn_live_cur[4];                  /* 0x23014DB8 */
uint16_t         __aligned(4) g_btn_live_prev;       /* 0x23014DB4 */
p723_diag_snap_t __attribute__((aligned(4))) g_diag_snap; /* 0x23014DA0 */
uint8_t          g_led_override_flag;                /* 0x2301D872 */
uint8_t          g_aura_sync_en;                     /* 0x2301D871 */
uint8_t          g_deep_sleep_req;                   /* 0x2301D870 */
uint8_t          g_ble_prof_sw_pending;              /* 0x2301D86F */
uint8_t          g_ble_prof_sw_target;               /* 0x2301D86E */

static inline uint8_t p723_active_profile_idx(void)
{
    uint8_t idx = g_sys_cfg.active_profile;
    if (idx >= P723_NUM_PROFILES) {
        idx = 0U;
        g_sys_cfg.active_profile = 0U;
    }
    return idx;
}

typedef struct {
    uint8_t rf_usb : 4;
    uint8_t rsv_hi : 4;
    uint8_t rsv_lo : 4;
    uint8_t ble    : 4;
} p723_poll_bf_t;

typedef struct {
    uint32_t ready      : 1;
    uint32_t cal_active : 1;
    uint32_t cal_pass   : 1;
    uint32_t cal_fail   : 1;
    uint32_t pid53      : 1;
    uint32_t rsv        : 27;
} p723_sensor_flags_bf_t;

extern volatile p723_sensor_flags_bf_t _bf_sensor_flags __asm__("g_sensor_flags");
#define SENSOR_FLAGS_BF (_bf_sensor_flags)

typedef struct {
    uint16_t x;
    uint16_t y;
} p723_dpi_xy_nat_t;

typedef struct {
    uint8_t mode;
    uint8_t zone[3][8];
    uint8_t pad;
} p723_led_cfg_nat_t;

typedef struct {
    uint16_t           checksum;            /* +0x00 */
    p723_led_cfg_nat_t led_cfg;             /* +0x02..+0x1B */
    uint16_t           keymap[2][9];        /* +0x1C..+0x3F */
    p723_dpi_xy_nat_t  dpi_stages[4];       /* +0x40..+0x4F */
    uint8_t            poll_rate_rf_usb;    /* +0x50 */
    uint8_t            poll_rate_ble;       /* +0x51 */
    uint16_t           debounce_idx;        /* +0x52 */
    uint16_t           angle_snap;          /* +0x54 */
    uint16_t           ripple_ctrl;         /* +0x56 */
    uint16_t           accel_x;             /* +0x58 */
    uint16_t           decel_y;             /* +0x5A */
    uint16_t           dpi_stage_count;     /* +0x5C */
    uint8_t            motion_sync;         /* +0x5E */
    p723_rgb_t         dpi_colors[4];       /* +0x5F..+0x6A */
    uint8_t            rsv_6b;              /* +0x6B */
    uint8_t            surf_cal_mode;       /* +0x6C */
    uint8_t            surf_cal_id;         /* +0x6D */
    uint8_t            lod_level;           /* +0x6E */
    uint8_t            surf_cal_p1;         /* +0x6F */
    uint8_t            surf_cal_p2;         /* +0x70 */
    uint8_t            surf_cal_p3;         /* +0x71 */
    uint8_t            sleep_timeout_idx;   /* +0x72 */
    uint8_t            low_batt_warn_pct;   /* +0x73 */
    uint8_t            led_power_save;      /* +0x74 */
    uint8_t            power_save_en;       /* +0x75 */
    uint8_t            power_save_poll_idx; /* +0x76 */
    uint8_t            rsv_77[11];          /* +0x77..+0x81 */
} p723_profile_nat_t;

_Static_assert(sizeof(p723_profile_nat_t) == sizeof(p723_profile_t), "profile size");

extern const uint8_t    _ro_default_surf_cal[6]        __asm__("g_default_surf_cal") __attribute__((aligned(4)));
extern const uint8_t    _ro_default_power_cfg[5]       __asm__("g_default_power_cfg") __attribute__((aligned(4)));
extern const uint8_t    _ro_default_zone_led_cfg[9]    __asm__("g_default_zone_led_cfg") __attribute__((aligned(4)));
extern const uint8_t    _ro_default_zone_dpi_poll[6]   __asm__("g_default_zone_dpi_poll") __attribute__((aligned(4)));

typedef struct {
    p723_rgb_t dpi_colors[4];
    uint8_t    pad[P723_PROFILE_STRIDE - 12U];
} p723_prof_colors_stride_t;

typedef struct {
    uint32_t ble   : 1;
    uint32_t rf24g : 1;
    uint32_t usb   : 1;
    uint32_t rsv   : 29;
} p723_conn_mode_bf_t;

extern volatile p723_conn_mode_bf_t _bf_conn_mode __asm__("g_conn_mode");
#define CONN_MODE (_bf_conn_mode)

typedef union {
    uint16_t raw16;
    struct {
        uint8_t btns     : 6;
        uint8_t wheel_up : 1;
        uint8_t wheel_dn : 1;
        uint8_t byte1;
    };
    uint8_t bytes[4];
} p723_btn_live_u;

/* Helper: inline 16-bit halfword sum + tag matching crc16_calc() inlined by GCC -O2 */
static inline uint16_t profile_checksum_inline(uint8_t slot_tag, const void *buf, uint16_t len)
{
    uint16_t sum = 0U;
    const uint16_t *p = (const uint16_t *)buf;
    for (uint16_t i = 0U; i < len / 2U; i++) {
        sum = (uint16_t)(sum + p[i]);
    }
    return (uint16_t)((sum & 0xFFF0U) | slot_tag);
}

#define MRAM_HWID_ADDR      0x0E19F000UL
#define MRAM_SN_ADDR        0x0E19F080UL
#define MRAM_FACTORY_ADDR   0x0E1A3680UL

static inline uint16_t hid_u16_at(const uint8_t *buf, size_t off)
{
    uint16_t v;
    memcpy(&v, buf + off, sizeof(v));
    return v;
}

typedef struct {
    uint16_t           checksum;
    p723_led_cfg_t     led_cfg;
    union {
        uint16_t u16;
        uint8_t  b[2];
    } keymap[2][9];
    p723_dpi_xy_t      dpi_stages[4];
    uint8_t            poll_rate_rf_usb;
    uint8_t            poll_rate_ble;
    uint16_t           debounce_idx;
    uint16_t           angle_snap;
    uint16_t           ripple_ctrl;
    uint16_t           accel_x;
    uint16_t           decel_y;
    uint16_t           dpi_stage_count;
    uint8_t            motion_sync;
    p723_rgb_t         dpi_colors[4];
    uint8_t            rsv_6b;
    uint8_t            surf_cal_mode;
    uint8_t            surf_cal_id;
    uint8_t            lod_level;
    uint8_t            surf_cal_p1;
    uint8_t            surf_cal_p2;
    uint8_t            surf_cal_p3;
    uint8_t            sleep_timeout_idx;
    uint8_t            low_batt_warn_pct;
    uint8_t            led_power_save;
    uint8_t            power_save_en;
    uint8_t            power_save_poll_idx;
    uint8_t            rsv_77[11];
} p723_prof_u_t;
_Static_assert(sizeof(p723_prof_u_t) == sizeof(p723_profile_t), "p723_prof_u_t size");
extern p723_prof_u_t _profs_u[P723_NUM_PROFILES] __asm__("g_profiles_ram");

static inline void hid_put_u16(uint8_t *buf, size_t off, uint16_t v)
{
    memcpy(buf + off, &v, sizeof(v));
}

static inline void hid_put_u32(uint8_t *buf, size_t off, uint32_t v)
{
    memcpy(buf + off, &v, sizeof(v));
}

static inline void vendor_notify_1b_inline(uint16_t id, uint8_t val)
{
    struct {
        uint8_t  cmd;
        uint8_t  sub;
        uint16_t id;
        uint8_t  data[16];
    } pkt = { 0x12U, 0x08U, id, { 0U } };

    pkt.data[0] = val;

    if ((g_conn_mode & P723_CONN_MASK) == P723_CONN_USB) {
        buttons_wheel_sub_23005184(5U, &pkt, 0xD8U);
    } else {
        mode_switch_sub_230062f0(5U, &pkt, 0xD8U);
    }
}

/* 0x230002B8..0x23000300 (72 B) */
void profile_save_cpi_cal(uint8_t poll_idx, uint16_t dpi_step)
{
    ((p723_poll_bf_t *)&g_zone_cfg.poll_rate_rf_usb)->rf_usb = poll_idx;
    g_zone_cfg.dpi.x = dpi_step;
    g_zone_cfg.dpi.y = dpi_step;
    g_zone_cfg.checksum = profile_checksum_inline(1U, &g_zone_cfg.led_cfg, 0x3EU);
    mram_write_extra_cfg(&g_zone_cfg);
}

/* =========================================================================
 * 0x23000300..0x2300034C (76 B) — Vendor BLE Idle / Awake Notification
 * ========================================================================= */
void profiles_sub_23000300(uint8_t status)
{
    vendor_notify_1b_inline(2U, status);
}

/* 0x2300034C..0x23000404 (184 B) */
void dpi_cycle_stage(void)
{
    uint8_t prof = p723_active_profile_idx();
    uint16_t max_stages = g_profiles_ram[prof].dpi_stage_count;
    if (max_stages == 0U || max_stages > 4U) {
        max_stages = 4U;
    }
    uint8_t stage = (uint8_t)(g_sys_cfg.active_dpi_stage + 1U);

    if (stage >= max_stages) {
        stage = 0U;
    }
    g_sys_cfg.active_dpi_stage = stage;

    p723_dpi_xy_t dpi;
    if (p723_sf_test(P723_SF_BIT_ZONE_MODE)) {
        dpi = g_zone_cfg.dpi;
    } else {
        dpi = g_profiles_ram[prof].dpi_stages[stage];
    }

    g_sys_cfg.active_dpi = dpi;
    g_sensor_vtable.set_dpi_xy((uint16_t)(dpi.x + 1U), (uint16_t)(dpi.y + 1U));

    uint32_t p_idx = prof;
    uint32_t s_idx = stage;
    uint32_t c_off = ((p_idx + (p_idx << 6)) << 1) + s_idx * 3U;
    const p723_rgb_t *col = (const p723_rgb_t *)((const uint8_t *)&g_profiles_ram[0].dpi_colors[0] + c_off);
    led_set_event_mode(4U, *col);

    mram_write_profile_dpi(&g_sys_cfg.active_profile, &g_sys_cfg.active_dpi_stage);

    uint8_t payload = g_sys_cfg.active_dpi_stage;
    vendor_notify_send(0x12U, 0x08U, 0U, &payload, 1U);
}

/* 0x23000404..0x230004F0 (236 B) */
void profiles_sub_23000404(void)
{
    uint8_t prof_idx = p723_active_profile_idx();
    p723_profile_t *p = &g_profiles_ram[prof_idx];
    uint8_t new_lod = (p->lod_level == 0U) ? 2U : 0U;
    p->lod_level = new_lod;

    uint8_t cal_en = (p->surf_cal_mode == 0xFFU) ? 0U : 1U;
    g_sensor_vtable.apply_surface_cal(cal_en, p->surf_cal_p1, p->surf_cal_p2, p->surf_cal_p3);
    g_sensor_vtable.set_lod(p->lod_level);

    led_set_event_mode(4U, g_lod_colors[p->lod_level & 3U]);

    for (uint32_t i = 1U; i <= P723_NUM_PROFILES; i++) {
        g_profiles_ram[i - 1U].checksum = profile_checksum_inline(i, &g_profiles_ram[i - 1U].led_cfg, 0x80U);
    }
    mram_write_profiles_blob(g_profiles_ram);

    vendor_notify_send(0x12U, 0x08U, 7U, &g_profiles_ram[prof_idx].lod_level, 1U);
}

/* 0x230004F0..0x230005FC (268 B) */
void power_saving_zone_check(void)
{
    uint32_t conn = g_conn_mode;
    if ((conn & P723_CONN_RF24G) == 0U) {
        return;
    }

    uint8_t prof_idx = p723_active_profile_idx();
    uint8_t enter_ps;
    if ((conn & P723_CONN_MASK) == P723_CONN_RF24G) {
        p723_profile_t *p = &g_profiles_ram[prof_idx];
        if (g_batt_pct <= p->low_batt_warn_pct &&
            p->power_save_en != 0U &&
            !p723_sf_test(P723_SF_BIT_ZONE_MODE)) {
            enter_ps = 1U;
        } else {
            enter_ps = 0U;
        }
    } else {
        enter_ps = 0U;
    }

    bool was_ps = p723_sf_test(P723_SF_BIT_POWER_SAVE);
    if (!was_ps && enter_ps == 1U) {
        p723_sf_set(P723_SF_BIT_POWER_SAVE);
        vendor_notify_send(0x12U, 0x08U, 0x0BU, &g_profiles_ram[prof_idx].power_save_en, 1U);
    } else if (was_ps && enter_ps == 0U) {
        /* Clear POWER_SAVE BEFORE mode_switch_sub_23006478() so it does not reject the restored rate */
        p723_sf_clear(P723_SF_BIT_POWER_SAVE);
        vendor_notify_send(0x12U, 0x08U, 0x0BU, &g_profiles_ram[prof_idx].power_save_en, 0U);
        mode_switch_sub_23006478(profiles_sub_23000810());
        g_sensor_vtable.set_rest_disable(1U, 1U);
    } else {
        p723_sf_assign(P723_SF_BIT_POWER_SAVE, enter_ps != 0U);
    }

    if (p723_sf_test(P723_SF_BIT_POWER_SAVE)) {
        uint8_t ps_idx = g_profiles_ram[prof_idx].power_save_poll_idx;
        if (ps_idx > 6U) {
            ps_idx = 0U;
        }
        uint8_t ps_rate = g_polling_rate_lut[ps_idx];
        if ((int32_t)ps_rate != g_poll_rate_idx) {
            mode_switch_sub_23006478(ps_rate);
            g_sensor_vtable.set_rest_disable(1U, 0U);
        }
    }
}

/* =========================================================================
 * 0x230005FC..0x2300063C (64 B) — Vendor DPI Stage Change Notification
 * ========================================================================= */
void vendor_notify_dpi_stage(uint8_t stage, uint16_t dpi_x, uint16_t dpi_y)
{
    uint8_t buf[5];

    buf[0] = stage;
    buf[1] = (uint8_t)(dpi_x & 0xFFU);
    buf[2] = (uint8_t)(dpi_x >> 8);
    buf[3] = (uint8_t)(dpi_y & 0xFFU);
    buf[4] = (uint8_t)(dpi_y >> 8);

    vendor_notify_send(0x12U, 0x08U, 5U, buf, 5U);
}

static uint32_t isqrt32(uint32_t n)
{
    if (n == 0U) {
        return 0U;
    }
    uint32_t res = 0U;
    uint32_t bit = 1UL << ((31U - (uint32_t)__builtin_clz(n)) & ~1U);

    while (bit != 0U) {
        if (n >= res + bit) {
            n -= res + bit;
            res = (res >> 1) + bit;
        } else {
            res >>= 1;
        }
        bit >>= 2;
    }
    return res;
}

/* 0x2300063C..0x23000680 (68 B) */
void profiles_sub_2300063c(int16_t dx, int16_t dy)
{
    if (g_stats.stats_en != 0U && (dx | dy) != 0) {
        uint32_t ax = (dx < 0) ? (uint32_t)(-(int32_t)dx) : (uint32_t)dx;
        uint32_t ay = (dy < 0) ? (uint32_t)(-(int32_t)dy) : (uint32_t)dy;
        uint32_t sq = ax * ax + ay * ay;
        g_stats.dist_accum = (uint16_t)(g_stats.dist_accum + isqrt32(sq));
    }
}

/* 0x23000680..0x23000748 (200 B) */
void profiles_sub_23000680(uint8_t enable, uint8_t notify)
{
    if (enable != 0U) {
        if (!p723_sf_test(P723_SF_BIT_ZONE_MODE)) {
            p723_sf_set(P723_SF_BIT_ZONE_MODE);
            profiles_sub_23003988(g_zone_cfg.led_cfg, 3U);
        }
    } else {
        if (p723_sf_test(P723_SF_BIT_ZONE_MODE)) {
            p723_sf_clear(P723_SF_BIT_ZONE_MODE);
            profiles_sub_23003988(g_profiles_ram[p723_active_profile_idx()].led_cfg, 3U);
        }
    }

    if (notify != 0U) {
        uint8_t z = p723_sf_test(P723_SF_BIT_ZONE_MODE) ? 1U : 0U;
        vendor_notify_send(0x12U, 0x08U, 0x0AU, &z, 1U);
    }
}

/* 0x23000748..0x230007E4 (156 B) */
void profiles_sub_23000748(const uint32_t *btn_arr, const int32_t *wheel, p723_diag_snap_t * restrict out)
{
    if (!p723_sf_test(P723_SF_BIT_CUTOFF_DIAG)) {
        return;
    }

    if (out != NULL) {
        *out = g_diag_snap;
        g_diag_snap.wheel_accum = 0;
        out->extra_a = g_diag_extra_a;
        out->extra_b = g_diag_extra_b;
    } else {
        if (wheel != NULL) {
            g_diag_snap.wheel_accum = (int8_t)(g_diag_snap.wheel_accum + (int8_t)(*wheel));
        }

        if (btn_arr != NULL) {
            struct { uint8_t b0, b1, b2, b3; } w;
            w.b0 = (uint8_t)btn_arr[0];
            w.b1 = (uint8_t)btn_arr[1];
            w.b2 = (uint8_t)btn_arr[2];
            w.b3 = (uint8_t)btn_arr[3];
            memcpy(g_diag_snap.btn, &w, 4U);
            g_diag_snap.btn[4] = (uint8_t)btn_arr[4];
            g_diag_snap.btn[5] = (uint8_t)btn_arr[5];
            g_diag_snap.btn[6] = (uint8_t)btn_arr[7];
            g_diag_snap.btn[7] = 0U;
            g_diag_snap.pad8 = 0U;
            g_diag_snap.extra_a = 0U;
            g_diag_snap.extra_b = 0U;
            g_diag_snap.btn_extra = (uint8_t)btn_arr[6];
            g_diag_snap.zero[0] = 0U;
            g_diag_snap.zero[1] = 0U;
            g_diag_snap.zero[2] = 0U;
            g_diag_snap.zero[3] = 0U;
        }
    }
}

/* 0x230007E4..0x23000810 (44 B) */
uint16_t keymap_lookup(uint8_t layer, uint8_t key_idx)
{
    if (layer >= 2U || key_idx >= P723_KEYS_PER_LAYER) {
        return 0x1FFU;
    }
    return g_profiles_ram[p723_active_profile_idx()].keymap[layer][key_idx];
}

/* 0x23000810..0x230008A4 (148 B) */
uint8_t profiles_sub_23000810(void)
{
    p723_poll_bf_t *poll_pair;
    uint8_t prof_idx = p723_active_profile_idx();
    bool zm = p723_sf_test(P723_SF_BIT_ZONE_MODE);

    if (!zm) {
        poll_pair = (p723_poll_bf_t *)&g_profiles_ram[prof_idx].poll_rate_rf_usb;
    } else {
        poll_pair = (p723_poll_bf_t *)&g_zone_cfg.poll_rate_rf_usb;
    }

    if (poll_pair->rf_usb > 6U || poll_pair->ble > 1U) {
        if (zm) {
            g_zone_cfg.poll_rate_rf_usb = 5U;
            g_zone_cfg.poll_rate_ble = 0U;
        } else {
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Waddress-of-packed-member"
            p723_profile_nat_t *p = (p723_profile_nat_t *)(void *)&g_profiles_ram[prof_idx];
#pragma GCC diagnostic pop
            p->poll_rate_rf_usb = 0x63U;
            p->poll_rate_ble = 0x06U;
        }
    }

    uint8_t rate;
    if (CONN_MODE.ble != 0U) {
        rate = g_polling_rate_lut[poll_pair->ble];
    } else {
        rate = g_polling_rate_lut[poll_pair->rf_usb];
    }
    return rate;
}

/* 0x230008A4..0x230008D8 (52 B) */
uint16_t profiles_sub_230008a4(void)
{
    p723_profile_t *p = &g_profiles_ram[p723_active_profile_idx()];
    uint16_t idx = p->debounce_idx;
    if (idx > 7U) {
        p->debounce_idx = 2U;
        return 0x60U;
    }
    return g_debounce_lut[idx];
}

/* 0x230008D8..0x23000954 (124 B) */
void profiles_sub_230008d8(void)
{
    uint16_t opt_val = 0U;
    uint8_t zone_val = 0U;

    wdt010_feed();

    if (p723_sf_test(P723_SF_BIT_DEMO_OPT_TEST)) {
        p723_sf_clear(P723_SF_BIT_DEMO_OPT_TEST);
        optical_cal_flag_set();
        mram_write_misc_item(5U, &opt_val);
    }

    mram_read_meta_flag(3U, (uint8_t *)&(zone_val));
    if (zone_val != 0U) {
        p723_sf_clear(P723_SF_BIT_ZONE_MODE);
        zone_val = 0U;
        mram_write_meta_flag(3U, (const uint8_t *)&(zone_val));
    }

    profiles_sub_230035b0();
    bt_slots_wipe_all();
    wdt010_feed();
    vendor_notify_send(0x12U, 0x08U, 8U, &zone_val, 1U);
}

/* 0x23000954..0x23000A90 (316 B) */
void profiles_sub_23000954(void)
{
    p723_poll_bf_t *poll_pair;
    uint32_t new_idx;
    uint8_t prof_idx = p723_active_profile_idx();
    bool zm = p723_sf_test(P723_SF_BIT_ZONE_MODE);

    if (!zm) {
        poll_pair = (p723_poll_bf_t *)&g_profiles_ram[prof_idx].poll_rate_rf_usb;
    } else {
        poll_pair = (p723_poll_bf_t *)&g_zone_cfg.poll_rate_rf_usb;
    }

    if ((g_conn_mode & P723_CONN_BLE) != 0U) {
        poll_pair->ble++;
        if (poll_pair->ble > 1U) {
            poll_pair->ble = 0U;
        }
        new_idx = poll_pair->ble;
    } else {
        if (zm) {
            poll_pair->rf_usb++;
            if (poll_pair->rf_usb > 6U) {
                poll_pair->rf_usb = 3U;
            }
        } else {
            poll_pair->rf_usb++;
            if (poll_pair->rf_usb > 6U) {
                poll_pair->rf_usb = 0U;
            }
        }
        new_idx = poll_pair->rf_usb;
    }

    mode_switch_sub_23006478(profiles_sub_23000810());
    led_set_event_mode(4U, g_poll_rate_colors[new_idx]);

    if (!zm) {
        for (uint8_t i = 0U; i < P723_NUM_PROFILES; i++) {
            g_profiles_ram[i].checksum = crc16_calc(i, &g_profiles_ram[i].led_cfg, 0x80U);
        }
        mram_write_profiles_blob(g_profiles_ram);
    } else {
        g_zone_cfg.checksum = crc16_calc(0U, &g_zone_cfg.led_cfg, 0x3EU);
        mram_write_extra_cfg(&g_zone_cfg);
    }

    vendor_notify_send(0x12U, 0x08U, 6U, &new_idx, 1U);
}

/* 0x23000A90..0x23000C88 (504 B) */
void profiles_sub_23000a90(void)
{
    int i;
    uint8_t dirty = 0U;
    g_sys_cfg = g_default_sys_cfg;

    mram_read_profile_dpi(&g_sys_cfg.active_profile, NULL);
    if (g_sys_cfg.active_profile > 4U) {
        g_sys_cfg.active_profile = 0U;
        mram_write_profile_dpi(&g_sys_cfg.active_profile, NULL);
    }

    mram_read_profile_dpi(&g_sys_cfg.active_profile, &g_sys_cfg.active_dpi_stage);
    mram_read_profiles_blob(g_profiles_ram);

    for (i = 0; i < (int)P723_NUM_PROFILES; i++) {
        p723_profile_t *p = &g_profiles_ram[i];
        if (p->checksum != profile_checksum_inline((uint8_t)(i + 1), &p->led_cfg, 0x80U)) {
            profile_init_defaults((uint8_t)i, p);
            dirty = 1U;
        }
        if (p->power_save_en == 0xFFU) {
            p->power_save_en = 0U;
            p->power_save_poll_idx = 0U;
            dirty = 1U;
        }
        if (p->power_save_poll_idx > 6U) {
            p->power_save_poll_idx = 0U;
            dirty = 1U;
        }
        for (int k = 0; k < (int)P723_KEYS_PER_LAYER; k++) {
            if (p->keymap[1][k] == 0xFFFFU) {
                p->keymap[1][k] = g_default_keymap[i][k];
                dirty = 1U;
            }
        }
        if (dirty != 0U) {
            p->checksum = profile_checksum_inline((uint8_t)(i + 1), &p->led_cfg, 0x80U);
        }
    }

    mram_read_extra_cfg(&g_zone_cfg);
    if (g_zone_cfg.checksum != profile_checksum_inline(1U, &g_zone_cfg.led_cfg, 0x3EU)) {
        uint8_t z = 0U;
        profiles_sub_23003dd4(&g_zone_cfg);
        g_zone_cfg.checksum = profile_checksum_inline(1U, &g_zone_cfg.led_cfg, 0x3EU);
        mram_write_meta_flag(3U, (const uint8_t *)&(z));
        mram_write_extra_cfg(&g_zone_cfg);
    }

    if (dirty != 0U) {
        mram_write_profiles_blob(g_profiles_ram);
        mram_write_meta_flag(1U, &g_sys_cfg.rf_pairing_state);
    } else {
        if ((g_conn_mode & (P723_CONN_RF24G | P723_CONN_USB)) != 0U) {
            mram_read_meta_flag(1U, &g_sys_cfg.rf_pairing_state);
        } else {
            g_sys_cfg.rf_pairing_state = 1U;
        }
    }

    if (p723_sf_test(P723_SF_BIT_ZONE_MODE)) {
        profiles_sub_23000680(1U, 1U);
    }

    profile_apply(g_sys_cfg.active_profile);
    g_stats.live_btn_notify = 1U;
}

/* =========================================================================
 * 0x23000C88..0x23000CDC (84 B) — Generic Vendor Notification Packet Sender
 * ========================================================================= */
__attribute__((noinline))
void vendor_notify_send(uint8_t cmd, uint8_t sub, uint16_t id,
                        const void *data, uint8_t len)
{
    struct {
        uint8_t  cmd;
        uint8_t  sub;
        uint16_t id;
        uint8_t  data[16];
    } pkt;

    if (len > sizeof(pkt.data)) {
        len = (uint8_t)sizeof(pkt.data);
    }
    memset(pkt.data, 0, sizeof(pkt.data));
    pkt.cmd = cmd;
    pkt.sub = sub;
    pkt.id = id;
    if (data != NULL && len > 0U) {
        memcpy(pkt.data, data, len);
    } else {
        len = 0U;
    }

    if ((g_conn_mode & P723_CONN_MASK) == P723_CONN_USB) {
        buttons_wheel_sub_23005184((uint8_t)(len + 4U), &pkt, 0xD8U);
    } else {
        mode_switch_sub_230062f0((uint8_t)(len + 4U), &pkt, 0xD8U);
    }
}

/* 0x23000CDC..0x23000CF8 (28 B) */
void click_counter_inc(uint32_t btn_idx)
{
    if (g_stats.stats_en != 0U && btn_idx <= 1U) {
        g_stats.click_cnt[btn_idx]++;
    }
}

/* 0x23000CF8..0x23000DB4 (188 B) */
void profiles_sub_23000cf8(const uint32_t *btn_arr, const int32_t *wheel, void *unused)
{
    (void)unused;

    /* Prevent BLE g_rf_cmd_ring[5] overflow & dropped key-ups when no client
     * has subscribed to vendor FFF4 notifications. */
    if ((g_conn_mode & P723_CONN_BLE) != 0U && ble_is_fff4_notify_en() == 0U) {
        return;
    }

    volatile p723_btn_live_u *cur = (volatile p723_btn_live_u *)g_btn_live_cur;
    volatile uint16_t *prev = (volatile uint16_t *)&g_btn_live_prev;

    if (wheel != NULL) {
        int32_t w = *wheel;
        if (w == 0) {
            cur->bytes[0] &= 0x3FU;
        } else {
            cur->wheel_up = (w > 0);
            cur->wheel_dn = (w < 0);
            vendor_notify_send(0x12U, 1U, (g_fn_layer_active != 0U), g_btn_live_cur, 3U);
        }
    }

    if (btn_arr != NULL) {
        cur->bytes[0] = (uint8_t)((btn_arr[0]) |
                                  (btn_arr[1] << 1) |
                                  (btn_arr[2] << 2) |
                                  (btn_arr[3] << 3) |
                                  (btn_arr[4] << 4) |
                                  (btn_arr[5] << 5));
        if (cur->raw16 != *prev) {
            *prev = cur->raw16;
            vendor_notify_send(0x12U, 1U, (g_fn_layer_active != 0U), g_btn_live_cur, 3U);
        }
    }
}

/* =========================================================================
 * 0x23000DB4..0x23003448 (9,876 B) — Armoury Crate & Factory Diagnostic
 * HID Command Dispatcher (0x12, 0x50, 0x51, 0x60, 0xB0, 0xFB, 0xFD, 0xFA)
 * ========================================================================= */
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wmaybe-uninitialized"
#define g_profiles_ram _profs_u
void armoury_crate_cmd_dispatch(void)
{
    if (atomic_get(&g_hid_cmd_pending) != 1) {
        if (atomic_get(&g_hid_cmd_pending) == 0 &&
            atomic_cas(&g_hid_cmd_busy_nack, 1, 0)) {
            polling_rate_apply(0xFFU, 0xAAU, 0U, NULL, 0U);
        }
        return;
    }
    __atomic_thread_fence(__ATOMIC_SEQ_CST);

    uint8_t *const cmd_buf = g_hid_cmd_buf;
    uint8_t *const payload = &g_hid_cmd_buf[4];
    union {
        uint32_t u32;
        uint16_t u16;
        int16_t  s16;
        uint8_t  b[4];
    } tmp;
    uint8_t cmd = cmd_buf[0];

    if (cmd == 0U) {
        atomic_set(&g_hid_cmd_pending, 0);
        if (atomic_cas(&g_hid_cmd_busy_nack, 1, 0)) {
            polling_rate_apply(0xFFU, 0xAAU, 0U, NULL, 0U);
        }
        return;
    }

    demo_on_cmd(cmd);

    switch (cmd) {

    /* ---------------------------------------------------------------------
     * 0x12: Query / Get Status, Profiles, Keymaps, LEDs, Battery, Zone Mode
     * --------------------------------------------------------------------- */
    case 0x12U: {
        uint8_t sub = cmd_buf[1];

        switch (sub) {
        case 0x02U:
            if (hid_u16_at(cmd_buf, 2U) == 0U) {
                if (g_stats.stats_en == 0U) {
                    polling_rate_apply(0xFFU, 0xAAU, 0U, NULL, 0U);
                } else {
                    polling_rate_apply(0x12U, 0x02U, 0U, &g_stats.click_cnt[0], 6U);
                    memset(&g_stats.click_cnt[0], 0, 6U);
                }
            }
            break;

        case 0x00U:
            switch (hid_u16_at(cmd_buf, 2U)) {
            case 0U: {
                uint8_t idx = p723_active_profile_idx();
                memcpy(g_surf_resp_buf, &g_sys_cfg, 8U);
                g_surf_resp_buf[7] = (uint8_t)(g_sys_cfg.active_dpi_stage + 1U);
                hid_put_u32(g_surf_resp_buf, 8U, 0x0000FFFFUL);
                hid_put_u16(g_surf_resp_buf, 12U, 0U);
                g_surf_resp_buf[14] = (uint8_t)g_profiles_ram[idx].dpi_stage_count;
                polling_rate_apply(0x12U, 0x00U, 0U, g_surf_resp_buf, 15U);
                break;
            }
            case 2U:
                if ((g_conn_mode & P723_CONN_BLE) == 0U) {
                    profiles_sub_23003970(0U);
                } else {
                    payload[0] = p723_sf_test(P723_SF_BIT_IDLE_SLEEP) ? 0U : 1U;
                    polling_rate_apply(0x12U, 0x00U, 2U, payload, 1U);
                }
                break;
            case 3U: {
                uint8_t chg = 0U;
                if (p723_sf_test(P723_SF_BIT_VBUS) || p723_sf_test(P723_SF_BIT_CHARGING)) {
                    chg = (uint8_t)((p723_sf_test(P723_SF_BIT_BATT_FULL) ? 1U : 0U) + 1U);
                }
                g_surf_resp_buf[0] = chg;
                polling_rate_apply(0x12U, 0x00U, 3U, g_surf_resp_buf, 1U);
                break;
            }
            case 12U:
                g_surf_resp_buf[0] = g_aura_sync_en;
                polling_rate_apply(0x12U, 0x00U, 12U, g_surf_resp_buf, 1U);
                break;
            case 7U:
                g_surf_resp_buf[0] = 0U;
                polling_rate_apply(0x12U, 0x00U, 7U, g_surf_resp_buf, 1U);
                break;
            case 8U:
                g_surf_resp_buf[0] = (g_led_ctx->effect[3] != 0xFCU) ? 1U : 0U;
                polling_rate_apply(0x12U, 0x00U, 8U, g_surf_resp_buf, 1U);
                break;
            case 9U:
                g_surf_resp_buf[0] = 0U;
                polling_rate_apply(0x12U, 0x00U, 9U, g_surf_resp_buf, 1U);
                break;
            case 11U:
                g_surf_resp_buf[0] = p723_sf_test(P723_SF_BIT_POWER_SAVE) ? 1U : 0U;
                polling_rate_apply(0x12U, 0x00U, 11U, g_surf_resp_buf, 1U);
                break;
            case 6U:
                g_surf_resp_buf[0] = g_sys_cfg.rf_pairing_state;
                polling_rate_apply(0x12U, 0x00U, 6U, g_surf_resp_buf, 1U);
                break;
            default:
                profiles_sub_23003970(0U);
                break;
            }
            break;

        case 0x03U: {
            uint16_t zone = hid_u16_at(cmd_buf, 2U);
            if (zone > 3U) {
                polling_rate_apply(0xFFU, 0xAAU, 0U, NULL, 0U);
                break;
            }
            if (zone == 3U) {
                zone = 0U;
            }
            uint8_t idx = p723_active_profile_idx();
            g_surf_resp_buf[0] = g_profiles_ram[idx].led_cfg.zone[zone][0];
            g_surf_resp_buf[1] = g_profiles_ram[idx].led_cfg.zone[zone][1];
            g_surf_resp_buf[2] = g_profiles_ram[idx].led_cfg.zone[zone][2];
            g_surf_resp_buf[3] = g_profiles_ram[idx].led_cfg.zone[zone][3];
            g_surf_resp_buf[4] = g_profiles_ram[idx].led_cfg.zone[zone][4];
            g_surf_resp_buf[8] = g_profiles_ram[idx].led_cfg.zone[zone][7];
            g_surf_resp_buf[5] = 0U;
            g_surf_resp_buf[6] = g_profiles_ram[idx].led_cfg.zone[zone][5];
            g_surf_resp_buf[7] = g_profiles_ram[idx].led_cfg.zone[zone][6];
            polling_rate_apply(0x12U, 0x03U, 0U, g_surf_resp_buf, 9U);
            break;
        }

        case 0x04U: {
            uint8_t idx = p723_active_profile_idx();
            switch (hid_u16_at(cmd_buf, 2U)) {
            case 4U:
                if (p723_sf_test(P723_SF_BIT_ZONE_MODE)) {
                    g_surf_resp_buf[0] = 0U;
                    polling_rate_apply(0x12U, 0x04U, 4U, g_surf_resp_buf, 1U);
                } else {
                    polling_rate_apply(0x12U, 0x04U, 4U,
                                       &g_profiles_ram[idx].motion_sync, 1U);
                }
                break;
            case 2U:
                polling_rate_apply(0x12U, 0x04U, 2U,
                                   &g_profiles_ram[idx].dpi_stages[0], 16U);
                break;
            case 0U:
                hid_put_u32(g_surf_resp_buf, 0U, 0xFFFFFFFFUL);
                hid_put_u32(g_surf_resp_buf, 4U, 0xFFFFFFFFUL);
                memcpy(&g_surf_resp_buf[8],
                       &g_profiles_ram[idx].poll_rate_rf_usb, 8U);
                polling_rate_apply(0x12U, 0x04U, 0U, g_surf_resp_buf, 16U);
                break;
            case 1U:
                polling_rate_apply(0x12U, 0x04U, 1U,
                                   &g_profiles_ram[idx].accel_x, 4U);
                break;
            case 3U:
                polling_rate_apply(0x12U, 0x04U, 3U,
                                   &g_profiles_ram[idx].dpi_colors[0], 12U);
                break;
            default:
                profiles_sub_23003970(0U);
                break;
            }
            break;
        }

        case 0x05U:
            switch (hid_u16_at(cmd_buf, 2U)) {
            case 0U: {
                uint8_t idx = p723_active_profile_idx();
                g_surf_resp_buf[0]  = _profs_u[idx].keymap[0][0].b[0];
                g_surf_resp_buf[1]  = _profs_u[idx].keymap[0][0].b[1];
                g_surf_resp_buf[2]  = _profs_u[idx].keymap[0][1].b[0];
                g_surf_resp_buf[3]  = _profs_u[idx].keymap[0][1].b[1];
                g_surf_resp_buf[4]  = _profs_u[idx].keymap[0][2].b[0];
                g_surf_resp_buf[5]  = _profs_u[idx].keymap[0][2].b[1];
                g_surf_resp_buf[6]  = _profs_u[idx].keymap[0][3].b[0];
                g_surf_resp_buf[7]  = _profs_u[idx].keymap[0][3].b[1];
                g_surf_resp_buf[8]  = _profs_u[idx].keymap[0][4].b[0];
                g_surf_resp_buf[9]  = _profs_u[idx].keymap[0][4].b[1];
                g_surf_resp_buf[10] = _profs_u[idx].keymap[0][5].b[0];
                g_surf_resp_buf[11] = _profs_u[idx].keymap[0][5].b[1];
                g_surf_resp_buf[12] = _profs_u[idx].keymap[0][7].b[0];
                g_surf_resp_buf[13] = _profs_u[idx].keymap[0][7].b[1];
                g_surf_resp_buf[14] = _profs_u[idx].keymap[0][8].b[0];
                g_surf_resp_buf[15] = _profs_u[idx].keymap[0][8].b[1];
                polling_rate_apply(0x12U, 0x05U, 0U, g_surf_resp_buf, 16U);
                break;
            }
            case 1U:
                memset(g_surf_resp_buf, 0xFF, 12U);
                polling_rate_apply(0x12U, 0x05U, 1U, g_surf_resp_buf, 12U);
                break;
            case 7U: {
                uint8_t idx = p723_active_profile_idx();
                g_surf_resp_buf[0]  = _profs_u[idx].keymap[1][0].b[0];
                g_surf_resp_buf[1]  = _profs_u[idx].keymap[1][0].b[1];
                g_surf_resp_buf[2]  = _profs_u[idx].keymap[1][1].b[0];
                g_surf_resp_buf[3]  = _profs_u[idx].keymap[1][1].b[1];
                g_surf_resp_buf[4]  = _profs_u[idx].keymap[1][2].b[0];
                g_surf_resp_buf[5]  = _profs_u[idx].keymap[1][2].b[1];
                g_surf_resp_buf[6]  = _profs_u[idx].keymap[1][3].b[0];
                g_surf_resp_buf[7]  = _profs_u[idx].keymap[1][3].b[1];
                g_surf_resp_buf[8]  = _profs_u[idx].keymap[1][4].b[0];
                g_surf_resp_buf[9]  = _profs_u[idx].keymap[1][4].b[1];
                g_surf_resp_buf[10] = _profs_u[idx].keymap[1][5].b[0];
                g_surf_resp_buf[11] = _profs_u[idx].keymap[1][5].b[1];
                g_surf_resp_buf[12] = _profs_u[idx].keymap[1][7].b[0];
                g_surf_resp_buf[13] = _profs_u[idx].keymap[1][7].b[1];
                g_surf_resp_buf[14] = _profs_u[idx].keymap[1][8].b[0];
                g_surf_resp_buf[15] = _profs_u[idx].keymap[1][8].b[1];
                polling_rate_apply(0x12U, 0x05U, 7U, g_surf_resp_buf, 16U);
                break;
            }
            default:
                polling_rate_apply(0xFFU, 0xAAU, 0U, NULL, 0U);
                break;
            }
            break;

        case 0x06U: {
            uint8_t idx = p723_active_profile_idx();
            uint8_t mode = g_profiles_ram[idx].surf_cal_mode;
            g_surf_resp_buf[0] = (mode == 0xFFU) ? 0U : 1U;
            g_surf_resp_buf[1] = mode;
            if (mode == 0U) {
                g_surf_resp_buf[2] = g_profiles_ram[idx].surf_cal_id;
            } else {
                g_surf_resp_buf[2] = 0xFFU;
            }
            g_surf_resp_buf[3] = g_profiles_ram[idx].lod_level;
            g_surf_resp_buf[4] = g_profiles_ram[idx].surf_cal_p1;
            g_surf_resp_buf[5] = g_profiles_ram[idx].surf_cal_p2;
            g_surf_resp_buf[6] = g_profiles_ram[idx].surf_cal_p3;
            polling_rate_apply(0x12U, 0x06U, 0U, g_surf_resp_buf, 7U);
            break;
        }

        case 0x07U: {
            uint8_t idx = p723_active_profile_idx();
            p723_prof_u_t *prof = &g_profiles_ram[idx];
            uint16_t mv = g_batt_mv;
            g_surf_resp_buf[0] = g_batt_pct;
            g_surf_resp_buf[1] = prof->sleep_timeout_idx;
            g_surf_resp_buf[2] = prof->low_batt_warn_pct;
            hid_put_u16(g_surf_resp_buf, 3U, mv);
            g_surf_resp_buf[5] = batt_is_charging();
            g_surf_resp_buf[6] = 0U;
            g_surf_resp_buf[7] = prof->led_power_save;
            polling_rate_apply(0x12U, 0x07U, 0U, g_surf_resp_buf, 8U);
            break;
        }

        case 0x10U:
            g_surf_resp_buf[0] = 0U;
            polling_rate_apply(0x12U, 0x10U, 0U, g_surf_resp_buf, 1U);
            break;

        case 0x11U:
            g_surf_resp_buf[0] = (g_rapid_fire_mode != 0U) ? 1U : 0U;
            polling_rate_apply(0x12U, 0x11U, 0U, g_surf_resp_buf, 1U);
            break;

        case 0x12U:
            switch (hid_u16_at(cmd_buf, 2U)) {
            case 0U:
                g_surf_resp_buf[0] = p723_sf_test(P723_SF_BIT_DEMO_OPT_TEST) ? 1U : 0U;
                polling_rate_apply(0x12U, 0x12U, 0U, g_surf_resp_buf, 1U);
                break;
            case 1U:
                mram_raw_read(MRAM_SN_ADDR, payload, 16U);
                polling_rate_apply(0x12U, 0x12U, 1U, payload, 14U);
                break;
            case 2U:
                mram_raw_read(MRAM_HWID_ADDR, payload, 16U);
                polling_rate_apply(0x12U, 0x12U, 2U, payload, 14U);
                break;
            case 3U:
                profiles_sub_23003970(0U);
                break;
            default:
                break;
            }
            break;

        case 0x14U:
            tmp.u16 = g_zone_cfg.dpi.x;
            payload[0] = p723_sf_test(P723_SF_BIT_ZONE_MODE) ? 1U : 0U;
            payload[1] = ((p723_poll_bf_t *)&g_zone_cfg.poll_rate_rf_usb)->rf_usb;
            payload[2] = tmp.b[0];
            payload[3] = tmp.b[1];
            polling_rate_apply(0x12U, 0x14U, 0U, payload, 4U);
            break;

        case 0x15U: {
            p723_prof_u_t *prof = &g_profiles_ram[p723_active_profile_idx()];
            payload[0] = prof->power_save_en;
            payload[1] = prof->power_save_poll_idx;
            polling_rate_apply(0x12U, 0x15U, 0U, payload, 2U);
            break;
        }

        case 0x17U:
            hid_put_u16(payload, 0U, 0x0050U);
            payload[2] = 1U;
            polling_rate_apply(0x12U, 0x17U, 0U, payload, 3U);
            break;

        case 0x01U:
            polling_rate_apply(0xFFU, 0xAAU, 0U, NULL, 0U);
            break;

        default:
            polling_rate_apply(0xFFU, 0xAAU, 0U, NULL, 0U);
            break;
        }
        break;
    }

    /* ---------------------------------------------------------------------
     * 0x50: Profile Switch, Save to MRAM, Factory Default & Profile Reset
     * --------------------------------------------------------------------- */
    case 0x50U: {
        uint8_t sub = cmd_buf[1];

        switch (sub) {
        case 0x05U:
            switch (hid_u16_at(cmd_buf, 2U)) {
            case 0U: {
                uint8_t idx = p723_active_profile_idx();
                profile_init_defaults(idx, (p723_profile_t *)&g_profiles_ram[idx]);
                profile_apply(idx);
                polling_rate_apply(0x50U, 0x05U, 0U, payload, 1U);
                break;
            }
            case 1U: {
                uint8_t idx = p723_active_profile_idx();
                g_profiles_ram[idx].led_cfg.mode = g_default_led_profiles[idx][0];
                memcpy(g_profiles_ram[idx].led_cfg.zone[0], &g_default_led_profiles[idx][1], 8U);
                memcpy(g_profiles_ram[idx].led_cfg.zone[1], &g_default_led_profiles[idx][1], 8U);
                memcpy(g_profiles_ram[idx].led_cfg.zone[2], &g_default_led_profiles[idx][1], 8U);
                profiles_sub_23003988(g_profiles_ram[idx].led_cfg, g_profiles_ram[idx].led_cfg.mode);
                polling_rate_apply(0x50U, 0x05U, 1U, payload, 1U);
                break;
            }
            default:
                polling_rate_apply(0xFFU, 0xAAU, 0U, NULL, 0U);
                break;
            }
            break;

        case 0x02U:
            if (cmd_buf[2] >= P723_NUM_PROFILES) {
                polling_rate_apply(0xFFU, 0xAAU, 0U, NULL, 0U);
                break;
            }
            profiles_sub_23003448(cmd_buf[2], 0U);
            polling_rate_apply(0x50U, 0x02U, g_sys_cfg.active_profile, payload, 1U);
            break;

        case 0x03U: {
            for (uint8_t i = 0U; i < P723_NUM_PROFILES; i++) {
                g_profiles_ram[i].checksum = crc16_calc(i, &g_profiles_ram[i].led_cfg, 0x80U);
            }
            mram_write_profiles_blob((p723_profile_t *)g_profiles_ram);
            mram_write_profile_dpi(&g_sys_cfg.active_profile, &g_sys_cfg.active_dpi_stage);
            polling_rate_apply(0x50U, 0x03U, 0U, payload, 1U);
            break;
        }

        case 0x04U: {
            uint8_t prev_pair = g_sys_cfg.rf_pairing_state;
            g_sys_cfg = g_default_sys_cfg;
            for (uint8_t p = 0U; p < P723_NUM_PROFILES; p++) {
                profile_init_defaults(p, (p723_profile_t *)&g_profiles_ram[p]);
                g_profiles_ram[p].checksum = crc16_calc(p, &g_profiles_ram[p].led_cfg, 0x80U);
            }
            profiles_sub_23003dd4(&g_zone_cfg);
            g_zone_cfg.checksum = crc16_calc(0U, &g_zone_cfg.led_cfg, 0x3EU);
            mram_write_profiles_blob((p723_profile_t *)g_profiles_ram);
            mram_write_extra_cfg(&g_zone_cfg);
            profile_apply(g_sys_cfg.active_profile);
            mram_write_profile_dpi(&g_sys_cfg.active_profile, NULL);
            if (g_sys_cfg.rf_pairing_state != prev_pair) {
                mram_write_meta_flag(1U, &g_sys_cfg.rf_pairing_state);
            }
            polling_rate_apply(0x50U, 0x04U, 0U, payload, 1U);
            break;
        }

        default:
            polling_rate_apply(0xFFU, 0xAAU, 0U, NULL, 0U);
            break;
        }
        break;
    }

    /* ---------------------------------------------------------------------
     * 0x51: Set Configuration (Keymap, LEDs, Aura Sync, DPI/Poll/Sensor,
     *       Surface Cal, Live Stats, Sleep/Power-Save, Zone Mode)
     * --------------------------------------------------------------------- */
    case 0x51U: {
        uint8_t sub = cmd_buf[1];

        switch (sub) {
        case 0x36U:
            if (hid_u16_at(cmd_buf, 2U) == 0U) {
                g_stats.live_btn_notify = payload[0];
                g_stats.stats_en = payload[1];
                polling_rate_apply(0x51U, 0x36U, 0U, payload, 2U);
            }
            break;

        case 0x41U: {
            bool v = (payload[0] != 0U);
            if (p723_sf_test(P723_SF_BIT_DEMO_OPT_TEST) != v) {
                p723_sf_assign(P723_SF_BIT_DEMO_OPT_TEST, v);
                uint16_t opt = v ? 1U : 0U;
                mram_write_misc_item(1U, &opt);
            }
            polling_rate_apply(0x51U, 0x41U, 0U, payload, 1U);
            break;
        }

        case 0x37U: {
            uint8_t slp = payload[0];
            uint8_t pi = p723_active_profile_idx();
            p723_prof_u_t *prof = &g_profiles_ram[pi];
            prof->low_batt_warn_pct = payload[2];
            prof->led_power_save = payload[4];
            prof->sleep_timeout_idx = slp;
            if (slp <= 4U) {
                mode_switch_sub_230063f8(g_sleep_timeout_lut[slp]);
            } else if (slp == 0xFFU) {
                mode_switch_sub_230063f8(0);
            }
            prof = &g_profiles_ram[pi];
            batt_set_low_warn(prof->low_batt_warn_pct);
            prof = &g_profiles_ram[pi];
            if (prof->led_power_save != 0U) {
                prof->led_power_save = 1U;
            }
            polling_rate_apply(0x51U, 0x37U, 0U, payload, 5U);
            break;
        }

        case 0x21U: {
            tmp.b[0] = payload[0];
            tmp.b[1] = payload[1];
            uint32_t idx;
            for (idx = 0U; idx < P723_KEYS_PER_LAYER; idx++) {
                if (g_keymap_id_lut[idx] == tmp.u16) {
                    buttons_wheel_sub_23005b98();
                    buttons_wheel_sub_23004bd0();
                    uint8_t pi = p723_active_profile_idx();
                    _profs_u[pi].keymap[0][idx].b[0] = payload[2];
                    _profs_u[pi].keymap[0][idx].b[1] = payload[3];
                    if (_profs_u[pi].keymap[0][idx].u16 != 0x00FDU) {
                        if (_profs_u[pi].keymap[1][idx].u16 == 0x00FDU) {
                            _profs_u[pi].keymap[1][idx].u16 = _profs_u[pi].keymap[0][idx].u16;
                        }
                    } else {
                        _profs_u[pi].keymap[1][idx].u16 = _profs_u[pi].keymap[0][idx].u16;
                    }
                    polling_rate_apply(0x51U, 0x21U, 0U, payload, 4U);
                    break;
                }
            }
            if (idx == P723_KEYS_PER_LAYER) {
                polling_rate_apply(0xFFU, 0xAAU, 0U, NULL, 0U);
            }
            break;
        }

        case 0x22U:
            tmp.b[0] = payload[0];
            tmp.b[1] = payload[1];
            buttons_wheel_sub_23005bd8(0U, tmp.u16);
            tmp.b[0] = payload[2];
            tmp.b[1] = payload[3];
            buttons_wheel_sub_23005bd8(1U, tmp.u16);
            tmp.b[0] = payload[4];
            tmp.b[1] = payload[5];
            buttons_wheel_sub_23005bd8(2U, tmp.u16);
            polling_rate_apply(0x51U, 0x22U, 0U, payload, 4U);
            break;

        case 0x43U: {
            if (payload[1] > 6U) {
                polling_rate_apply(0xFFU, 0xAAU, 0U, NULL, 0U);
                break;
            }
            p723_prof_u_t *prof = &g_profiles_ram[p723_active_profile_idx()];
            prof->power_save_en = payload[0];
            prof->power_save_poll_idx = payload[1];
            polling_rate_apply(0x51U, 0x43U, 0U, payload, 4U);
            break;
        }

        case 0x23U: {
            tmp.b[0] = payload[0];
            tmp.b[1] = payload[1];
            uint32_t idx;
            for (idx = 0U; idx < P723_KEYS_PER_LAYER; idx++) {
                if (g_keymap_id_lut[idx] == tmp.u16) {
                    buttons_wheel_sub_23005b98();
                    buttons_wheel_sub_23004bd0();
                    uint8_t pi = p723_active_profile_idx();
                    _profs_u[pi].keymap[1][idx].b[0] = payload[2];
                    _profs_u[pi].keymap[1][idx].b[1] = payload[3];
                    if (_profs_u[pi].keymap[1][idx].u16 != 0x00FDU) {
                        if (_profs_u[pi].keymap[0][idx].u16 == 0x00FDU) {
                            _profs_u[pi].keymap[0][idx].u16 = _profs_u[pi].keymap[1][idx].u16;
                        }
                    } else {
                        _profs_u[pi].keymap[0][idx].u16 = _profs_u[pi].keymap[1][idx].u16;
                    }
                    polling_rate_apply(0x51U, 0x23U, 0U, payload, 4U);
                    break;
                }
            }
            if (idx == P723_KEYS_PER_LAYER) {
                polling_rate_apply(0xFFU, 0xAAU, 0U, NULL, 0U);
            }
            break;
        }

        case 0x28U: {
            uint8_t zone = cmd_buf[2];
            uint32_t prof_idx = p723_active_profile_idx();
            if (zone > 3U) {
                polling_rate_apply(0xFFU, 0xAAU, 0U, NULL, 0U);
                break;
            }
            if (zone != 3U && (payload[0] == 3U || payload[0] == 5U)) {
                polling_rate_apply(0xFFU, 0xAAU, 0U, NULL, 0U);
                break;
            }
            g_profiles_ram[prof_idx].led_cfg.mode = zone;
            if (zone == 3U) {
                for (uint32_t z = 0U; z < 3U; z++) {
                    memcpy(g_profiles_ram[prof_idx].led_cfg.zone[z], payload, 8U);
                }
            } else {
                memcpy(g_profiles_ram[prof_idx].led_cfg.zone[zone], payload, 8U);
            }
            profiles_sub_23003988(g_profiles_ram[prof_idx].led_cfg, g_profiles_ram[prof_idx].led_cfg.mode);
            polling_rate_apply(0x51U, 0x28U, g_profiles_ram[prof_idx].led_cfg.mode,
                               payload, 8U);
            break;
        }

        case 0x30U:
            if (payload[0] != g_aura_sync_en) {
                g_aura_sync_en = !g_aura_sync_en;
                vendor_notify_send(0x12U, 0x08U, 0x0CU, &g_aura_sync_en, 1U);
                if (g_aura_sync_en == 0U) {
                    if (p723_sf_test(P723_SF_BIT_ZONE_MODE)) {
                        profiles_sub_23003988(g_zone_cfg.led_cfg, 3U);
                    } else {
                        uint8_t idx = p723_active_profile_idx();
                        profiles_sub_23003988(g_profiles_ram[idx].led_cfg, g_profiles_ram[idx].led_cfg.mode);
                    }
                }
            }
            polling_rate_apply(0x51U, 0x30U, hid_u16_at(cmd_buf, 2U), payload, 1U);
            break;

        case 0x31U: {
            uint16_t param = hid_u16_at(cmd_buf, 2U);
            uint8_t pi = p723_active_profile_idx();
            switch (param) {
            case 0U:
            case 1U:
            case 2U:
            case 3U: {
                int32_t idx = param;
                p723_prof_u_t *prof = &g_profiles_ram[pi];
                if (prof->dpi_stage_count <= idx) {
                    profiles_sub_23003970(1U);
                    break;
                }
                tmp.b[0] = payload[0];
                tmp.b[1] = payload[1];
                prof->dpi_stages[idx].x = tmp.u16;
                prof->dpi_stages[idx].y = tmp.u16;
                prof->dpi_colors[idx] = *(const p723_rgb_t *)&payload[2];
                if (g_sys_cfg.active_dpi_stage == idx && !p723_sf_test(P723_SF_BIT_ZONE_MODE)) {
                    p723_dpi_xy_t dpi = prof->dpi_stages[idx];
                    g_sys_cfg.active_dpi = dpi;
                    g_sensor_vtable.set_dpi_xy((uint16_t)(dpi.x + 1U),
                                               (uint16_t)(dpi.y + 1U));
                }
                polling_rate_apply(0x51U, 0x31U, hid_u16_at(cmd_buf, 2U), payload, 5U);
                break;
            }
            case 12U:
            case 13U:
            case 14U:
            case 15U: {
                uint32_t idx = param - 12U;
                p723_prof_u_t *prof = &g_profiles_ram[pi];
                if ((int32_t)prof->dpi_stage_count <= (int32_t)idx) {
                    profiles_sub_23003970(1U);
                    break;
                }
                uint16_t dx = hid_u16_at(payload, 0U);
                tmp.b[0] = payload[2];
                tmp.b[1] = payload[3];
                uint16_t dy = tmp.u16;
                prof->dpi_stages[idx].x = dx;
                prof->dpi_stages[idx].y = dy;
                prof->dpi_colors[idx] = *(const p723_rgb_t *)&payload[4];
                if (g_sys_cfg.active_dpi_stage == idx && !p723_sf_test(P723_SF_BIT_ZONE_MODE)) {
                    g_sys_cfg.active_dpi.x = dx;
                    g_sys_cfg.active_dpi.y = dy;
                    g_sensor_vtable.set_dpi_xy((uint16_t)(dx + 1U), (uint16_t)(dy + 1U));
                }
                polling_rate_apply(0x51U, 0x31U, hid_u16_at(cmd_buf, 2U), payload, 7U);
                break;
            }
            case 4U: {
                tmp.b[0] = payload[0];
                tmp.b[1] = payload[1];
                uint16_t rate = tmp.u16;
                p723_poll_bf_t *poll_ptr;
                bool zm = p723_sf_test(P723_SF_BIT_ZONE_MODE);
                if (zm) {
                    poll_ptr = (p723_poll_bf_t *)&g_zone_cfg.poll_rate_rf_usb;
                } else {
                    poll_ptr = (p723_poll_bf_t *)&g_profiles_ram[pi].poll_rate_rf_usb;
                }
                if ((g_conn_mode & P723_CONN_BLE) != 0U) {
                    if (rate > 1U) {
                        rate = 1U;
                    }
                    poll_ptr->ble = (uint8_t)rate;
                } else {
                    if (zm && rate < 3U) {
                        rate = 3U;
                    }
                    if (rate > 6U) {
                        rate = 6U;
                    }
                    poll_ptr->rf_usb = (uint8_t)rate;
                }
                mode_switch_sub_23006478(profiles_sub_23000810());
                main_sub_23003f7c(tmp.u16);
                main_sub_23003f5c("=PollingRate");
                polling_rate_apply(0x51U, 0x31U, 4U, payload, 2U);
                break;
            }
            case 5U: {
                tmp.b[0] = payload[0];
                tmp.b[1] = payload[1];
                uint16_t deb = tmp.u16;
                if (deb >= 7U) {
                    deb = 7U;
                }
                g_profiles_ram[pi].debounce_idx = deb;
                g_debounce_ticks = (uint32_t)((int32_t)profiles_sub_230008a4() >> g_debounce_shift);
                buttons_wheel_sub_23005e20((profiles_sub_23000810() >> 3) & 0xFFU);
                polling_rate_apply(0x51U, 0x31U, 5U, payload, 2U);
                break;
            }
            case 6U:
                tmp.b[0] = payload[0];
                tmp.b[1] = payload[1];
                g_profiles_ram[pi].angle_snap = tmp.u16;
                g_sensor_vtable.set_angle_snap((uint8_t)tmp.u16);
                polling_rate_apply(0x51U, 0x31U, 6U, payload, 2U);
                break;
            case 7U: {
                tmp.b[0] = payload[0];
                tmp.b[1] = payload[1];
                uint16_t acc = tmp.u16;
                if (acc >= 9U) {
                    acc = 9U;
                }
                g_profiles_ram[pi].accel_x = acc;
                g_dpi_accel_cfg.accel_hi_level = (uint8_t)acc;
                polling_rate_apply(0x51U, 0x31U, 7U, payload, 2U);
                break;
            }
            case 8U: {
                tmp.b[0] = payload[0];
                tmp.b[1] = payload[1];
                uint16_t dec = tmp.u16;
                if (dec >= 9U) {
                    dec = 9U;
                }
                g_profiles_ram[pi].decel_y = dec;
                g_dpi_accel_cfg.accel_lo_level = (uint8_t)dec;
                polling_rate_apply(0x51U, 0x31U, 8U, payload, 2U);
                break;
            }
            case 9U: {
                tmp.b[0] = payload[0];
                tmp.b[1] = payload[1];
                if (tmp.u16 == 0U) {
                    profiles_sub_23003970(0U);
                    break;
                }
                p723_prof_u_t *prof = &g_profiles_ram[pi];
                if (prof->dpi_stage_count < tmp.u16 || tmp.u16 > 4U) {
                    profiles_sub_23003970(0U);
                    break;
                }
                uint8_t idx = (uint8_t)(tmp.u16 - 1U);
                g_sys_cfg.active_dpi_stage = idx;
                if (!p723_sf_test(P723_SF_BIT_ZONE_MODE)) {
                    p723_dpi_xy_t dpi = prof->dpi_stages[idx];
                    g_sys_cfg.active_dpi = dpi;
                    g_sensor_vtable.set_dpi_xy((uint16_t)(dpi.x + 1U),
                                               (uint16_t)(dpi.y + 1U));
                }
                polling_rate_apply(0x51U, 0x31U, 9U, payload, 2U);
                break;
            }
            case 10U: {
                tmp.b[0] = payload[0];
                tmp.b[1] = payload[1];
                if ((uint16_t)(tmp.u16 - 1U) > 3U) {
                    profiles_sub_23003970(0U);
                    break;
                }
                p723_prof_u_t *prof = &g_profiles_ram[pi];
                prof->dpi_stage_count = tmp.u16;
                if (g_sys_cfg.active_dpi_stage >= tmp.u16) {
                    uint8_t idx = (uint8_t)(tmp.u16 - 1U);
                    g_sys_cfg.active_dpi_stage = idx;
                    if (!p723_sf_test(P723_SF_BIT_ZONE_MODE)) {
                        p723_dpi_xy_t dpi = prof->dpi_stages[idx];
                        g_sys_cfg.active_dpi = dpi;
                        g_sensor_vtable.set_dpi_xy((uint16_t)(dpi.x + 1U),
                                                   (uint16_t)(dpi.y + 1U));
                    }
                }
                polling_rate_apply(0x51U, 0x31U, 10U, payload, 2U);
                break;
            }
            case 11U:
                tmp.b[0] = payload[0];
                tmp.b[1] = payload[1];
                if ((int16_t)tmp.u16 < -30 || (int16_t)tmp.u16 > 30) {
                    profiles_sub_23003970(0U);
                    break;
                }
                g_profiles_ram[pi].ripple_ctrl = tmp.u16;
                g_sensor_vtable.set_angle_tune((uint8_t)tmp.u16);
                polling_rate_apply(0x51U, 0x31U, 11U, payload, 2U);
                break;
            case 18U: {
                if (payload[0] == 0U || payload[0] == 1U) {
                    g_profiles_ram[pi].motion_sync = payload[0];
                    void (*set_ms)(bool, bool) = (void (*)(bool, bool))g_sensor_vtable.set_motion_sync;
                    set_ms(payload[0], (g_poll_rate_idx == 1));
                    main_sub_23003e84(payload[0]);
                    main_sub_23003f5c("=MOTION");
                    polling_rate_apply(0x51U, 0x31U, 18U, payload, 2U);
                } else {
                    profiles_sub_23003970(0U);
                }
                break;
            }
            default:
                profiles_sub_23003970(0U);
                break;
            }
            break;
        }

        case 0x35U: {
            uint8_t pi = p723_active_profile_idx();
            switch (hid_u16_at(cmd_buf, 2U)) {
            case 0U: {
                p723_prof_u_t *prof = &g_profiles_ram[pi];
                prof->surf_cal_mode = 0U;
                prof->surf_cal_id = payload[0];
                prof->lod_level = payload[1];
                prof->surf_cal_p1 = payload[3];
                prof->surf_cal_p2 = payload[4];
                prof->surf_cal_p3 = payload[5];
                g_sensor_vtable.apply_surface_cal(1U, payload[3], payload[4], payload[5]);
                g_sensor_vtable.set_lod(prof->lod_level);

                g_surf_resp_buf[0] = prof->surf_cal_id;
                g_surf_resp_buf[1] = prof->lod_level;
                g_surf_resp_buf[2] = 1U;
                g_surf_resp_buf[3] = prof->surf_cal_p1;
                g_surf_resp_buf[4] = prof->surf_cal_p2;
                g_surf_resp_buf[5] = prof->surf_cal_p3;
                polling_rate_apply(0x51U, 0x35U, 0U, g_surf_resp_buf, 6U);
                break;
            }
            case 1U: {
                if (g_cal_state.state != 0U) {
                    profiles_sub_23003970(0U);
                    break;
                }
                p723_prof_u_t *prof = &g_profiles_ram[pi];
                prof->surf_cal_id = payload[0];
                prof->lod_level = (SENSOR_FLAGS_BF.pid53 == 0U) ? payload[1] : 0U;
                prof->surf_cal_mode = 1U;
                g_cal_state.delay_cnt = 0U;
                g_cal_state.state = 1U;
                SENSOR_FLAGS_BF.cal_pass = 0U;
                SENSOR_FLAGS_BF.cal_fail = 0U;
                SENSOR_FLAGS_BF.cal_active = 1U;
                g_surf_cal_req = 1U;
                break;
            }
            case 2U:
                profiles_sub_23003970(0U);
                break;
            case 0xFEU:
                if (payload[0] == 1U) {
                    g_sensor_vtable.set_mode_hp(1U);
                    if (g_sensor_mode == 1U) {
                        polling_rate_apply(0x51U, 0x35U, 0xFEU, g_surf_resp_buf, 1U);
                    } else {
                        profiles_sub_23003970(0U);
                    }
                } else {
                    g_sensor_vtable.set_mode_cg();
                    if (g_sensor_mode == 0U) {
                        polling_rate_apply(0x51U, 0x35U, 0xFEU, g_surf_resp_buf, 1U);
                    } else {
                        profiles_sub_23003970(0U);
                    }
                }
                break;
            case 0xFFU: {
                p723_prof_u_t *prof = &g_profiles_ram[pi];
                prof->surf_cal_mode = 0xFFU;
                prof->lod_level = payload[1];
                prof->surf_cal_id = 0xFFU;
                prof->surf_cal_p1 = 0U;
                prof->surf_cal_p2 = 0U;
                prof->surf_cal_p3 = 0U;
                g_sensor_vtable.apply_surface_cal(0U, 0U, 0U, 0U);
                g_sensor_vtable.set_lod(prof->lod_level);

                g_surf_resp_buf[0] = payload[0];
                g_surf_resp_buf[1] = prof->lod_level;
                hid_put_u32(g_surf_resp_buf, 2U, 1UL);
                polling_rate_apply(0x51U, 0x35U, 0xFFU, g_surf_resp_buf, 6U);
                break;
            }
            default:
                profiles_sub_23003970(0U);
                break;
            }
            break;
        }

        case 0x44U:
            if ((g_conn_mode & P723_CONN_RF24G) == 0U) {
                polling_rate_apply(0xFFU, 0xAAU, 0U, NULL, 0U);
                break;
            }
            if (payload[0] == 1U) {
                if (!p723_sf_test(P723_SF_BIT_ZONE_MODE)) {
                    led_set_event_mode(0x0DU, g_color_rst_red);
                }
                mram_write_meta_flag(3U, payload);
                profiles_sub_23000680(1U, 1U);

                tmp.b[0] = payload[2];
                tmp.b[1] = payload[3];
                ((p723_poll_bf_t *)&g_zone_cfg.poll_rate_rf_usb)->rf_usb = payload[1];
                g_zone_cfg.dpi.x = tmp.u16;
                g_zone_cfg.dpi.y = tmp.u16;
                g_zone_cfg.checksum = crc16_calc(0U, &g_zone_cfg.led_cfg, 0x3EU);
                mram_write_extra_cfg(&g_zone_cfg);
                profile_apply(p723_active_profile_idx());
            } else if (payload[0] == 0U && p723_sf_test(P723_SF_BIT_ZONE_MODE)) {
                led_set_event_mode(0x0EU, g_color_zone_blue);
                mram_write_meta_flag(3U, payload);
                profiles_sub_23000680(0U, 1U);
                tmp.b[0] = payload[2];
                tmp.b[1] = payload[3];
                profile_save_cpi_cal(payload[1], tmp.u16);
                profile_apply(p723_active_profile_idx());
            }
            polling_rate_apply(0x51U, 0x44U, 0U, payload, 4U);
            break;

        case 0x29U:
            if (g_aura_sync_en == 0U || p723_sf_test(P723_SF_BIT_ZONE_MODE)) {
                polling_rate_apply(0xFFU, 0xAAU, 0U, NULL, 0U);
                break;
            }
            if (hid_u16_at(cmd_buf, 2U) > 5U) {
                hid_put_u16(cmd_buf, 2U, 5U);
            }
            g_led_override_flag = 1U;
            for (int32_t i = 0; i < (int32_t)hid_u16_at(cmd_buf, 2U); i++) {
                led_set_direct_rgb((uint8_t)(payload[0] + i), (const struct p723_rgb *)&payload[1U + i * 3U]);
            }
            break;

        default:
            polling_rate_apply(0xFFU, 0xAAU, 0U, NULL, 0U);
            break;
        }
        break;
    }

    /* ---------------------------------------------------------------------
     * 0x60: LED Effect Speed / Direction Get & Set
     * --------------------------------------------------------------------- */
    case 0x60U: {
        uint8_t pi = p723_active_profile_idx();
        switch (cmd_buf[1]) {
        case 0U: {
            p723_prof_u_t *prof = &g_profiles_ram[pi];
            if (prof->led_cfg.mode != 3U) {
                polling_rate_apply(0xFFU, 0xAAU, 0U, NULL, 0U);
            } else {
                switch (prof->led_cfg.zone[0][0]) {
                case 1U:
                    g_surf_resp_buf[0] = led_get_sync_breathe_step();
                    polling_rate_apply(0x60U, 0U, 0U, g_surf_resp_buf, 1U);
                    break;
                case 2U:
                    g_surf_resp_buf[0] = led_get_sync_hue();
                    polling_rate_apply(0x60U, 0U, 0U, g_surf_resp_buf, 1U);
                    break;
                case 0U:
                    g_surf_resp_buf[0] = 0U;
                    polling_rate_apply(0x60U, 0U, 0U, g_surf_resp_buf, 1U);
                    break;
                default:
                    polling_rate_apply(0xFFU, 0xAAU, 0U, NULL, 0U);
                    break;
                }
            }
            break;
        }
        case 1U: {
            p723_prof_u_t *prof = &g_profiles_ram[pi];
            if (prof->led_cfg.mode != 3U) {
                polling_rate_apply(0xFFU, 0xAAU, 0U, NULL, 0U);
            } else {
                switch (prof->led_cfg.zone[0][0]) {
                case 1U:
                    led_set_sync_breathe_step(payload[0]);
                    polling_rate_apply(0x60U, 1U, 0U, payload, 1U);
                    break;
                case 2U:
                    led_set_sync_hue(payload[0]);
                    polling_rate_apply(0x60U, 1U, 0U, payload, 1U);
                    break;
                case 0U:
                    polling_rate_apply(0x60U, 1U, 0U, payload, 1U);
                    break;
                default:
                    polling_rate_apply(0xFFU, 0xAAU, 0U, NULL, 0U);
                    break;
                }
            }
            break;
        }
        default:
            polling_rate_apply(0xFFU, 0xAAU, 0U, NULL, 0U);
            break;
        }
        break;
    }

    /* ---------------------------------------------------------------------
     * 0xB0: Soft System Reset ("reset")
     * --------------------------------------------------------------------- */
    case 0xB0U:
        if (cmd_buf[1] == 0U &&
            hid_u16_at(cmd_buf, 2U) == 0U &&
            hid_u16_at(payload, 0U) == 0x6572U &&
            hid_u16_at(payload, 2U) == 0x6573U &&
            payload[4] == 't') {
            p723_mark_intentional_reboot();
            sys_reboot_cold();
        }
        break;

    /* ---------------------------------------------------------------------
     * 0xFB: No-Op / Clear Command Slot
     * --------------------------------------------------------------------- */
    case 0xFBU:
        break;

    /* ---------------------------------------------------------------------
     * 0xFA: Factory Diagnostic & Manufacturing Calibration Protocol (USB-only)
     * --------------------------------------------------------------------- */
    case 0xFAU: {
        if ((g_conn_mode & P723_CONN_USB) == 0U) {
            polling_rate_apply(0xFFU, 0xAAU, 0U, NULL, 0U);
            break;
        }
        if (p723_sf_test(P723_SF_BIT_CUTOFF_DIAG)) {
        uint8_t tmp8;

        switch (cmd_buf[1]) {
        case 0x0FU:
            switch (hid_u16_at(cmd_buf, 2U)) {
            case 0U:
#if CONFIG_P723_FACTORY_WRITE_ENABLE
                mram_raw_erase(MRAM_FACTORY_ADDR, 0x10U);
                tmp.u16 = checksum16_sum(payload, 2U);
                memcpy(&payload[2], tmp.b, 2U);
                memset(&payload[4], 0xFF, 12U);
                mram_raw_write(MRAM_FACTORY_ADDR, payload, 16U);
                polling_rate_apply(0xFAU, 0x0FU, 0U, payload, 2U);
#else
                profiles_sub_23003970(0x10U);
#endif
                break;
            case 1U:
                mram_raw_read(MRAM_FACTORY_ADDR, payload, 4U);
                polling_rate_apply(0xFAU, 0x0FU, 1U, payload, 4U);
                break;
            default:
                profiles_sub_23003970(0U);
                break;
            }
            break;

        case 0x03U:
            switch (hid_u16_at(cmd_buf, 2U)) {
            case 0U: {
                typedef uint8_t v2u8 __attribute__((vector_size(2)));
                v2u8 h = { SENSOR_FLAGS_BF.ready, g_sensor_mode_b1 };
                *(v2u8 *)g_surf_resp_buf = h;
                g_surf_resp_buf[2] = 1U;
                g_surf_resp_buf[3] = (uint8_t)((p723_sf_test(P723_SF_BIT_VBUS) ? 1U : 0U) |
                                               ((p723_sf_test(P723_SF_BIT_SW_RF) ? 1U : 0U) << 1) |
                                               ((p723_sf_test(P723_SF_BIT_SW_BLE) ? 1U : 0U) << 2) |
                                               ((p723_sf_test(P723_SF_BIT_CHARGING) ? 1U : 0U) << 3));
                g_surf_resp_buf[4] = SENSOR_FLAGS_BF.pid53;
                g_surf_resp_buf[5] = 0U;
                polling_rate_apply(0xFAU, 3U, 0U, g_surf_resp_buf, 6U);
                break;
            }
            case 7U: {
                uint32_t mv = hid_u16_at(payload, 0U);
                uint32_t raw_mv = batt_read_mv(0U);
                if (raw_mv == 0U) {
                    profiles_sub_23003970(0U);
                    break;
                }
                uint32_t cal = (mv << 9) / raw_mv;
                if ((cal - 0x100U) > 0x300U) {
                    profiles_sub_23003970(0U);
                    break;
                }
                g_batt_adc_cal = (uint16_t)cal;
                polling_rate_apply(0xFAU, 3U, 7U, payload, 2U);
                break;
            }
            case 8U:
                mram_write_misc_item(6U, &g_batt_adc_cal);
                polling_rate_apply(0xFAU, 3U, 8U, payload, 2U);
                break;
            case 9U:
                mram_read_misc_item(6U, payload);
                polling_rate_apply(0xFAU, 3U, 9U, payload, 2U);
                break;
            case 10U:
                g_batt_adc_cal = 0x200U;
                mram_write_misc_item(6U, &g_batt_adc_cal);
                polling_rate_apply(0xFAU, 3U, 10U, payload, 2U);
                break;
            default:
                profiles_sub_23003970(0U);
                break;
            }
            break;

        case 0x01U:
            switch (hid_u16_at(cmd_buf, 2U)) {
            case 0U: {
                uint8_t idx = p723_active_profile_idx();
                g_profiles_ram[idx].led_cfg.mode = 3U;
                for (uint32_t z = 0U; z < 3U; z++) {
                    g_profiles_ram[idx].led_cfg.zone[z][0] = 0U;
                    g_profiles_ram[idx].led_cfg.zone[z][1] = 0x64U;
                    g_profiles_ram[idx].led_cfg.zone[z][2] = payload[0];
                    g_profiles_ram[idx].led_cfg.zone[z][3] = payload[1];
                    g_profiles_ram[idx].led_cfg.zone[z][4] = payload[2];
                }
                profiles_sub_23003988(g_profiles_ram[idx].led_cfg, 3U);
                polling_rate_apply(0xFAU, 1U, 0U, payload, 3U);
                break;
            }
            default:
                profiles_sub_23003970(0U);
                break;
            }
            break;

        case 0x02U:
            if (hid_u16_at(cmd_buf, 2U) == 2U) {
                NRF_P1->OUTCLR = BIT(4);
                NRF_P1->OUTCLR = BIT(5);
                delay_ms_busy(1U);
                optical_latency_test(&payload[1]);
                polling_rate_apply(0xFAU, 2U, hid_u16_at(cmd_buf, 2U), payload, 3U);
            } else {
                profiles_sub_23000748(NULL, NULL, (p723_diag_snap_t *)g_surf_resp_buf);
                polling_rate_apply(0xFAU, 2U, 0U, g_surf_resp_buf, 17U);
            }
            break;

        case 0x20U:
            switch (hid_u16_at(cmd_buf, 2U)) {
            case 0U:
                if (payload[0] == 1U) {
#if CONFIG_P723_FACTORY_WRITE_ENABLE
                    if (!p723_sf_test(P723_SF_BIT_PAIR_TEST)) {
                        profiles_sub_23003970(0x10U);
                    } else if (payload[1] == 'C' &&
                               hid_u16_at(payload, 2U) == 0x454CU &&
                               hid_u16_at(payload, 4U) == 0x5241U) {
                        esb_set_fast_switching(0U);
                        rf_pair_cfg_erase();
                        polling_rate_apply(0xFAU, 0x20U, 0U, payload, 6U);
                    } else {
                        profiles_sub_23003970(0x15U);
                    }
#else
                    profiles_sub_23003970(0x10U);
#endif
                } else if (payload[0] == 2U) {
                    bt_slots_wipe_all();
                    polling_rate_apply(0xFAU, 0x20U, 0U, payload, 1U);
                } else {
                    profiles_sub_23003970(0U);
                }
                break;

            case 2U:
                if (hid_u16_at(payload, 0U) == 0x4552U &&
                    hid_u16_at(payload, 2U) == 0x4441U) {
                    rf_pair_cfg_read(payload, 0x30U);
                    polling_rate_apply(0xFAU, 0x20U, 2U, payload, 0x30U);
                } else {
                    profiles_sub_23003970(0x16U);
                }
                break;

            case 3U:
#if CONFIG_P723_FACTORY_WRITE_ENABLE
                if (!p723_sf_test(P723_SF_BIT_PAIR_TEST)) {
                    profiles_sub_23003970(0x10U);
                } else if (hid_u16_at(payload, 0U) == 0x5257U &&
                           hid_u16_at(payload, 2U) == 0x5449U &&
                           payload[4] == 'E') {
                    rf_pair_cfg_write(&payload[5], 0x30U);
                    polling_rate_apply(0xFAU, 0x20U, 3U, payload, 0x35U);
                } else {
                    profiles_sub_23003970(0x17U);
                }
#else
                profiles_sub_23003970(0x10U);
#endif
                break;

            case 4U:
                if (!p723_sf_test(P723_SF_BIT_PAIR_TEST)) {
                    profiles_sub_23003970(0x10U);
                } else if (hid_u16_at(payload, 0U) == 0x4E45U &&
                           hid_u16_at(payload, 2U) == 0x525FU &&
                           payload[4] == 'F') {
                    polling_rate_apply(0xFAU, 0x20U, 4U, payload, 5U);
                    rf_24g_esb_init();
                    g_rf_test_flag = P723_RF_TEST_MAGIC;
                } else {
                    profiles_sub_23003970(0x18U);
                }
                break;

            case 5U:
                if (!p723_sf_test(P723_SF_BIT_PAIR_TEST)) {
                    profiles_sub_23003970(0x10U);
                } else if (hid_u16_at(payload, 0U) == 0x564CU &&
                           hid_u16_at(payload, 2U) == 0x525FU &&
                           payload[4] == 'F') {
                    g_rf_test_flag = 0U;
                    polling_rate_apply(0xFAU, 0x20U, 5U, payload, 5U);
                    g_cal_state.state = 3U;
                    g_cal_state.delay_cnt = 20U;
                } else {
                    profiles_sub_23003970(0x18U);
                }
                break;

            case 6U:
                if (!p723_sf_test(P723_SF_BIT_PAIR_TEST)) {
                    profiles_sub_23003970(0x10U);
                } else if (hid_u16_at(payload, 0U) == 0x4556U &&
                           hid_u16_at(payload, 2U) == 0x4952U &&
                           hid_u16_at(payload, 4U) == 0x5946U) {
                    rf_pair_cfg_read(payload, 0x30U);
                    mram_raw_read(MRAM_SN_ADDR, &payload[12], 16U);
                    hid_put_u16(payload, 28U, 0x6B01U);
                    payload[30] = 0x1CU;
                    polling_rate_apply(0xFAU, 0x20U, 6U, payload, 0x1FU);
                } else {
                    profiles_sub_23003970(0x1AU);
                }
                break;

            case 7U:
                if (hid_u16_at(payload, 0U) == 0x4E45U &&
                    hid_u16_at(payload, 2U) == 0x505FU &&
                    hid_u16_at(payload, 4U) == 0x4941U &&
                    payload[6] == 'R') {
                    p723_sf_set(P723_SF_BIT_PAIR_TEST);
                    polling_rate_apply(0xFAU, 0x20U, 7U, payload, 7U);
                } else {
                    profiles_sub_23003970(0x10U);
                }
                break;

            case 8U:
                if (hid_u16_at(payload, 0U) == 0x4944U &&
                    hid_u16_at(payload, 2U) == 0x5F53U &&
                    hid_u16_at(payload, 4U) == 0x4150U &&
                    hid_u16_at(payload, 6U) == 0x5249U) {
                    p723_sf_clear(P723_SF_BIT_PAIR_TEST);
                    polling_rate_apply(0xFAU, 0x20U, 8U, payload, 8U);
                } else {
                    profiles_sub_23003970(0x10U);
                }
                break;

            default:
                profiles_sub_23003970(0U);
                break;
            }
            break;

        case 0x06U: {
            uint8_t prev_pair = g_sys_cfg.rf_pairing_state;
            wdt010_feed();
            g_sys_cfg = g_default_sys_cfg;
            if ((g_conn_mode & P723_CONN_RF24G) != 0U) {
                delay_us_busy(0xFAU);
            }
            for (uint8_t p = 0U; p < P723_NUM_PROFILES; p++) {
                profile_init_defaults(p, (p723_profile_t *)&g_profiles_ram[p]);
                g_profiles_ram[p].checksum = crc16_calc(p, &g_profiles_ram[p].led_cfg, 0x80U);
            }
            profiles_sub_23003dd4(&g_zone_cfg);
            g_zone_cfg.checksum = crc16_calc(0U, &g_zone_cfg.led_cfg, 0x3EU);
            profile_apply(g_sys_cfg.active_profile);
            mram_write_profile_dpi(&g_sys_cfg.active_profile, NULL);
            mram_write_profiles_blob((p723_profile_t *)g_profiles_ram);
            mram_write_extra_cfg(&g_zone_cfg);
            bt_slots_wipe_all();
            wdt010_feed();
            if (p723_sf_test(P723_SF_BIT_DEMO_OPT_TEST)) {
                p723_sf_clear(P723_SF_BIT_DEMO_OPT_TEST);
                tmp.u16 = 0U;
                mram_write_misc_item(1U, &tmp.u16);
            }
            mram_read_meta_flag(3U, &tmp8);
            if (tmp8 != 0U) {
                tmp8 = 0U;
                mram_write_meta_flag(3U, &tmp8);
            }
            g_batt_pct = 30U;
            mram_write_batt_pct(30U);
            if (g_sys_cfg.rf_pairing_state != prev_pair) {
                mram_write_meta_flag(1U, &g_sys_cfg.rf_pairing_state);
            }
            if ((g_conn_mode & P723_CONN_RF24G) != 0U) {
                delay_us_busy(0xFAU);
            }
            polling_rate_apply(0xFAU, 6U, 0U, payload, 1U);
            break;
        }

        case 0x0CU:
            switch (hid_u16_at(cmd_buf, 2U)) {
            case 16U:
                payload[0] = g_sensor_id_byte;
                polling_rate_apply(0xFAU, 0x0CU, 16U, payload, 1U);
                break;
            case 0U: {
                tmp.b[0] = payload[0];
                tmp.b[1] = payload[1];
                uint32_t max_step = (g_sensor_cal_ref / 50U) - 1U;
                if (tmp.u16 > max_step) {
                    tmp.u16 = (uint16_t)max_step;
                }
                p723_prof_u_t *prof = &g_profiles_ram[p723_active_profile_idx()];
                for (uint32_t s = 0U; s < 4U; s++) {
                    prof->dpi_stages[s].x = tmp.u16;
                    prof->dpi_stages[s].y = tmp.u16;
                }
                uint8_t stg = (g_sys_cfg.active_dpi_stage < 4U) ? g_sys_cfg.active_dpi_stage : 0U;
                p723_dpi_xy_t dpi = prof->dpi_stages[stg];
                g_sys_cfg.active_dpi = dpi;
                g_sensor_vtable.set_dpi_xy((uint16_t)(dpi.x + 1U),
                                           (uint16_t)(dpi.y + 1U));
                polling_rate_apply(0xFAU, 0x0CU, 0U, payload, 2U);
                break;
            }
            case 1U:
                mram_write_misc_item(3U, payload);
                if (sensor_load_cpi_cal(0U) != 0) {
                    profiles_sub_23003970(1U);
                } else {
                    polling_rate_apply(0xFAU, 0x0CU, 1U, payload, 2U);
                }
                break;
            case 2U:
                mram_write_misc_item(4U, payload);
                if (sensor_load_cpi_cal(1U) != 0) {
                    profiles_sub_23003970(1U);
                } else {
                    polling_rate_apply(0xFAU, 0x0CU, 2U, payload, 2U);
                }
                break;
            case 3U:
                mram_read_misc_item(3U, g_surf_resp_buf);
                polling_rate_apply(0xFAU, 0x0CU, 3U, g_surf_resp_buf, 2U);
                break;
            case 4U:
                mram_read_misc_item(4U, g_surf_resp_buf);
                polling_rate_apply(0xFAU, 0x0CU, 4U, g_surf_resp_buf, 2U);
                break;
            case 5U:
                tmp.u16 = (uint16_t)g_sensor_cal_ref;
                mram_write_misc_item(3U, &tmp.u16);
                sensor_load_cpi_cal(0U);
                polling_rate_apply(0xFAU, 0x0CU, 5U, payload, 2U);
                break;
            case 6U:
                tmp.u16 = (uint16_t)g_sensor_cal_ref;
                mram_write_misc_item(4U, &tmp.u16);
                sensor_load_cpi_cal(1U);
                polling_rate_apply(0xFAU, 0x0CU, 6U, payload, 2U);
                break;
            case 7U:
                g_sensor_spi_unlock = (payload[0] != 0U) ? 1U : 0U;
                polling_rate_apply(0xFAU, 0x0CU, 7U, payload, 1U);
                break;
            case 8U:
                if (g_sensor_spi_unlock == 0U) {
                    profiles_sub_23003970(1U);
                } else {
                    sensor_spi_pwr_ctrl(1U);
                    sensor_write_reg(payload[0], payload[1]);
                    sensor_spi_pwr_ctrl(0U);
                    polling_rate_apply(0xFAU, 0x0CU, 8U, payload, 2U);
                }
                break;
            case 9U:
                if (g_sensor_spi_unlock == 0U) {
                    profiles_sub_23003970(1U);
                } else {
                    sensor_spi_pwr_ctrl(1U);
                    payload[1] = sensor_read_reg(payload[0]);
                    sensor_spi_pwr_ctrl(0U);
                    polling_rate_apply(0xFAU, 0x0CU, 9U, payload, 2U);
                }
                break;
            case 10U:
                if (g_sensor_spi_unlock == 0U) {
                    profiles_sub_23003970(1U);
                } else {
                    tmp.b[0] = payload[0];
                    tmp.b[1] = payload[1];
                    sensor_spi_pwr_ctrl(1U);
                    sensor_write_reg_banked(tmp.u16, payload[2]);
                    sensor_spi_pwr_ctrl(0U);
                    polling_rate_apply(0xFAU, 0x0CU, 10U, payload, 3U);
                }
                break;
            case 11U:
                if (g_sensor_spi_unlock == 0U) {
                    profiles_sub_23003970(1U);
                } else {
                    tmp.b[0] = payload[0];
                    tmp.b[1] = payload[1];
                    sensor_spi_pwr_ctrl(1U);
                    payload[2] = sensor_read_reg_banked(tmp.u16);
                    sensor_spi_pwr_ctrl(0U);
                    polling_rate_apply(0xFAU, 0x0CU, 11U, payload, 3U);
                }
                break;
            case 12U:
                g_sensor_vtable.raw_frame_grab();
                polling_rate_apply(0xFAU, 0x0CU, 12U, payload, 0U);
                break;
            case 13U: {
                tmp.b[0] = payload[0];
                tmp.b[1] = payload[1];
                uint32_t req_len = payload[2];
                if (req_len > 57U ||
                    tmp.u16 >= sizeof(g_sensor_raw_frame) ||
                    ((uint32_t)tmp.u16 + req_len) > sizeof(g_sensor_raw_frame)) {
                    profiles_sub_23003970(1U);
                } else {
                    g_sensor_vtable.raw_frame_read(tmp.u16, req_len, &payload[3]);
                    polling_rate_apply(0xFAU, 0x0CU, 13U, payload, (uint8_t)(req_len + 3U));
                }
                break;
            }
            case 14U:
                g_usb_tx_stats[0] = 0U;
                g_usb_tx_stats[1] = 0U;
                g_usb_tx_stats[2] = 0U;
                polling_rate_apply(0xFAU, 0x0CU, 14U, payload, 0U);
                break;
            case 15U:
                memcpy(payload, g_usb_tx_stats, 12U);
                polling_rate_apply(0xFAU, 0x0CU, 15U, payload, 12U);
                break;
            default:
                profiles_sub_23003970(0U);
                break;
            }
            break;

        case 0x04U:
            switch (hid_u16_at(cmd_buf, 2U)) {
            case 10U: {
                uint8_t slot = payload[0];
                if ((uint8_t)(slot - 1U) > 2U) {
                    slot = 0U;
                }
                ble_load_active_slot_idx();
                ble_slot_load_mram();
                const uint8_t *key = ble_get_slot_key1(slot);
                if (key != NULL) {
                    memcpy(g_surf_resp_buf, key, 16U);
                } else {
                    memset(g_surf_resp_buf, 0, 16U);
                }
                polling_rate_apply(0xFAU, 4U, 10U, g_surf_resp_buf, 16U);
                break;
            }
            case 4U: {
                uint8_t slot = payload[0];
                if ((uint8_t)(slot - 1U) > 2U) {
                    slot = 0U;
                }
                ble_load_active_slot_idx();
                ble_slot_load_mram();
                const uint8_t *key = ble_get_slot_key2(slot);
                if (key != NULL) {
                    memcpy(g_surf_resp_buf, key, 16U);
                } else {
                    memset(g_surf_resp_buf, 0, 16U);
                }
                polling_rate_apply(0xFAU, 4U, 4U, g_surf_resp_buf, 16U);
                break;
            }
            case 9U:
                /* Neutered irreversible MAC RNG mode trigger: clean no-op ACK */
                payload[0] = 0U;
                polling_rate_apply(0xFAU, 4U, 9U, payload, 1U);
                break;
            case 0U: {
                memcpy(g_surf_resp_buf, &g_sys_cfg, 8U);
                g_surf_resp_buf[7] = (uint8_t)(g_sys_cfg.active_dpi_stage + 1U);
                hid_put_u16(g_surf_resp_buf, 8U, g_sys_cfg.active_dpi.x);
                polling_rate_apply(0xFAU, 4U, 0U, g_surf_resp_buf, 10U);
                break;
            }
            case 1U: {
                uint8_t slot = payload[0];
                if ((uint8_t)(slot - 1U) > 2U) {
                    slot = 0U;
                }
                ble_load_active_slot_idx();
                ble_slot_load_mram();
                const uint8_t *mac = ble_get_slot_mac(slot);
                if (mac != NULL) {
                    memcpy(g_surf_resp_buf, mac, 6U);
                } else {
                    memset(g_surf_resp_buf, 0, 6U);
                }
                polling_rate_apply(0xFAU, 4U, 1U, g_surf_resp_buf, 6U);
                break;
            }
            case 2U:
                hid_put_u32(g_surf_resp_buf, 0U, 0x00010001UL);
                polling_rate_apply(0xFAU, 4U, 2U, g_surf_resp_buf, 4U);
                break;
            case 3U:
                hid_put_u16(g_surf_resp_buf, 0U, 0xFFFFU);
                polling_rate_apply(0xFAU, 4U, 3U, g_surf_resp_buf, 2U);
                break;
            case 11U: {
                uint32_t sdfw_ver = 0U;
                (void)suit_get_sdfw_version(&sdfw_ver);
                hid_put_u32(g_surf_resp_buf, 0U, sdfw_ver);
                polling_rate_apply(0xFAU, 4U, 11U, g_surf_resp_buf, 4U);
                break;
            }
            default:
                profiles_sub_23003970(0U);
                break;
            }
            break;

        case 0x0DU:
            switch (hid_u16_at(cmd_buf, 2U)) {
            case 0U:
                payload[0] = 1U;
                polling_rate_apply(0xFAU, 0x0DU, 0U, payload, 1U);
                break;
            case 1U:
                tmp.u16 = 0U;
                memcpy(payload, tmp.b, 2U);
                payload[2] = (uint8_t)((NRF_P2->IN >> 2) & 1U);
                polling_rate_apply(0xFAU, 0x0DU, 1U, payload, 3U);
                break;
            default:
                profiles_sub_23003970(0U);
                break;
            }
            break;

        case 0x0EU:
            switch (hid_u16_at(cmd_buf, 2U)) {
            case 0U:
#if CONFIG_P723_FACTORY_WRITE_ENABLE
                if (!p723_sf_test(P723_SF_BIT_PAIR_TEST)) {
                    profiles_sub_23003970(0x10U);
                    break;
                }
                mram_raw_erase(MRAM_SN_ADDR, 0x80U);
                tmp.u16 = checksum16_sum(payload, 12U);
                memcpy(&payload[12], tmp.b, 2U);
                hid_put_u16(payload, 14U, 0U);
                mram_raw_write(MRAM_SN_ADDR, payload, 16U);
                polling_rate_apply(0xFAU, 0x0EU, 0U, payload, 12U);
#else
                profiles_sub_23003970(0x10U);
#endif
                break;
            case 3U:
#if CONFIG_P723_FACTORY_WRITE_ENABLE
                mram_raw_erase(MRAM_HWID_ADDR, 0x80U);
                tmp.u16 = checksum16_sum(payload, 12U);
                memcpy(&payload[12], tmp.b, 2U);
                hid_put_u16(payload, 14U, 0U);
                mram_raw_write(MRAM_HWID_ADDR, payload, 16U);
                polling_rate_apply(0xFAU, 0x0EU, 3U, payload, 12U);
#else
                profiles_sub_23003970(0x10U);
#endif
                break;
            case 4U:
                mram_raw_read(MRAM_HWID_ADDR, payload, 16U);
                polling_rate_apply(0xFAU, 0x0EU, 4U, payload, 14U);
                break;
            case 1U:
            case 2U:
                mram_raw_read(MRAM_SN_ADDR, payload, 16U);
                polling_rate_apply(0xFAU, 0x0EU, hid_u16_at(cmd_buf, 2U), payload, 14U);
                break;
            default:
                profiles_sub_23003970(0U);
                break;
            }
            break;

        case 0x30U:
            switch (hid_u16_at(cmd_buf, 2U)) {
            case 1U: {
                uint16_t mv = g_batt_mv;
                g_surf_resp_buf[0] = g_batt_pct;
                hid_put_u16(g_surf_resp_buf, 1U, mv);
                g_surf_resp_buf[3] = (uint8_t)((NRF_P2->IN >> 2) & 1U);
                polling_rate_apply(0xFAU, 0x30U, 1U, g_surf_resp_buf, 4U);
                break;
            }

            case 0U:
                g_deep_sleep_req = 1U;
                g_sensor_vtable.shutdown();
                pwm133_stop_rgb();
                NRF_P1->OUTCLR = BIT(3);
                saadc_disable_idle();
                buttons_wheel_sub_23004a58();
                if ((g_conn_mode & P723_CONN_RF24G) != 0U) {
                    timer022_rf_sync_stop();
                } else if ((g_conn_mode & P723_CONN_BLE) != 0U) {
                    g_ble_idle_notified = 0U;
                    ble_notify_dpi_change();
                    ble_adv_ctrl(2U);
                } else {
                    usb_usbd_shutdown();
                }
                sleep_mgr_enter(100U);
                break;

            case 2U:
                if (payload[0] > 100U) {
                    profiles_sub_23003970(0U);
                    break;
                }
                g_batt_pct = payload[0];
                mram_write_batt_pct(payload[0]);
                polling_rate_apply(0xFAU, 0x30U, 2U, payload, 1U);
                break;

            case 3U: {
                uint8_t pi = p723_active_profile_idx();
                p723_prof_u_t *prof = &g_profiles_ram[pi];
                if (prof->sleep_timeout_idx <= 4U) {
                    mode_switch_sub_23006464((payload[0] != 0U) ? 1 : 0);
                    uint8_t sidx = prof->sleep_timeout_idx;
                    mode_switch_sub_230063f8(g_sleep_timeout_lut[sidx]);
                }
                polling_rate_apply(0xFAU, 0x30U, 3U, payload, 1U);
                break;
            }
            default:
                profiles_sub_23003970(0U);
                break;
            }
            break;

        case 0x23U:
            switch (hid_u16_at(cmd_buf, 2U)) {
            case 2U:
#if CONFIG_P723_FACTORY_DTM
                if ((g_conn_mode & P723_CONN_USB) == P723_CONN_USB) {
                    if (hid_u16_at(payload, 0U) != 0x4445U) {
                        profiles_sub_23003970(0U);
                        break;
                    }
                    if (hid_u16_at(payload, 2U) == 0x4D54U) {
                        if (dtm_init_default() == 0) {
                            polling_rate_apply(0xFAU, 0x23U, 2U, payload, 4U);
                        } else {
                            profiles_sub_23003970(0U);
                        }
                        break;
                    }
                }
#endif
                profiles_sub_23003970(0U);
                break;
            case 0U:
                hid_put_u32(payload, 0U, 0x00080017UL);
                polling_rate_apply(0xFAU, 0x23U, 0U, payload, 4U);
                break;
            case 1U:
                payload[0] = 1U;
                polling_rate_apply(0xFAU, 0x23U, 1U, payload, 1U);
                break;
            case 3U: {
#if CONFIG_P723_FACTORY_DTM
                uint16_t raw = hid_u16_at(payload, 0U);
                tmp.u16 = dtm_tr_process_command(__builtin_bswap16(raw));
                polling_rate_apply(0xFAU, 0x23U, 3U, &tmp.u16, 2U);
#else
                profiles_sub_23003970(0U);
#endif
                break;
            }
            default:
                profiles_sub_23003970(0U);
                break;
            }
            break;

        case 0x00U:
            if (hid_u16_at(cmd_buf, 2U) != 0xA5D3U) {
                p723_sf_clear(P723_SF_BIT_CUTOFF_DIAG);
                p723_sf_clear(P723_SF_BIT_PAIR_TEST);
            }
            polling_rate_apply(0xFAU, 0U, 0xA5D3U, payload, 1U);
            break;

        case 0x40U:
            if (hid_u16_at(cmd_buf, 2U) == 0U) {
                main_sub_23003f5c("RATE_TEST");
                g_circle_test_en = (payload[0] != 0U) ? 1U : 0U;
                polling_rate_apply(0xFAU, 0x40U, 0U, payload, 1U);
            } else {
                polling_rate_apply(0xFFU, 0xAAU, 0U, NULL, 0U);
            }
            break;

        default:
            polling_rate_apply(0xFFU, 0xAAU, 0U, NULL, 0U);
            break;
        }
        } else {
            uint8_t sub = cmd_buf[1];
            if (sub != 0U) {
                polling_rate_apply(0xFFU, 0xAAU, 0U, NULL, 0U);
            } else {
                uint16_t param = hid_u16_at(cmd_buf, 2U);
                if (param != 0xA5D3U) {
                    polling_rate_apply(0xFFU, 0xAAU, 0U, NULL, 0U);
                } else {
                    p723_sf_set(P723_SF_BIT_CUTOFF_DIAG);
                    led_clear_event_active();
                    polling_rate_apply(cmd, sub, param, &cmd_buf[4], 1U);
                }
            }
        }
        break;
    }

    /* ---------------------------------------------------------------------
     * 0xFD: DFU / OTA Bridge (0xA0..0xA1) & Debug UART Control (0xA2)
     * --------------------------------------------------------------------- */
    case 0xFDU: {
        switch (cmd_buf[1]) {
        case 0xA0U:
        case 0xA1U: {
            uint8_t rlen;
            if ((g_conn_mode & P723_CONN_RF24G) != 0U) {
                rlen = dbg_uart_read_buf(payload, 0x10U);
            } else {
                rlen = dbg_uart_read_buf(payload, 0x3CU);
            }
            polling_rate_apply(0xFDU, cmd_buf[1], 0U, payload, rlen);
            break;
        }
        case 0xA2U: {
            uint8_t en = payload[0];
            if (g_uart_dbg_en != en) {
                g_uart_dbg_en = en;
                if (en == 1U) {
                    uarte137_init(&g_uarte137_inst);
                } else {
                    uarte137_uninit(&g_uarte137_inst);
                }
            }
            polling_rate_apply(0xFDU, 0xA2U, 0U, payload, 1U);
            break;
        }
        default:
            polling_rate_apply(0xFFU, 0xAAU, 0U, NULL, 0U);
            break;
        }
        break;
    }

    default:
        polling_rate_apply(0xFFU, 0xAAU, 0U, NULL, 0U);
        break;
    }

    cmd_buf[0] = 0U;
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
    atomic_set(&g_hid_cmd_pending, 0);

    if (atomic_cas(&g_hid_cmd_busy_nack, 1, 0)) {
        polling_rate_apply(0xFFU, 0xAAU, 0U, NULL, 0U);
    }
}
#undef g_profiles_ram
#pragma GCC diagnostic pop

/* 0x23003448..0x23003520 (216 B) */
void profiles_sub_23003448(uint8_t prof_idx, uint8_t from_btn)
{
    if (prof_idx >= P723_NUM_PROFILES) {
        return;
    }

    if (g_sys_cfg.active_profile == prof_idx) {
        return;
    }

    if (from_btn != 0U && (g_conn_mode & P723_CONN_BLE) != 0U && g_ble_prof_sw_pending != 0U) {
        return;
    }

    buttons_wheel_sub_23004bd0();
    if (from_btn == 0U) {
        if (p723_sf_test(P723_SF_BIT_ZONE_MODE)) {
            mram_write_profile_dpi(&g_sys_cfg.active_profile, &g_sys_cfg.active_dpi_stage);
        }
    } else {
        mram_write_profile_dpi(&g_sys_cfg.active_profile, &g_sys_cfg.active_dpi_stage);
        if ((g_conn_mode & P723_CONN_BLE) != 0U) {
            g_ble_prof_sw_target = prof_idx;
            g_ble_prof_sw_pending = 1U;
            g_ble_prof_sw_cnt = 0U;
            return;
        }
    }
    g_sys_cfg.active_profile = prof_idx;
    mram_read_profile_dpi(&g_sys_cfg.active_profile, &g_sys_cfg.active_dpi_stage);
    profile_apply(g_sys_cfg.active_profile);
    if (!p723_sf_test(P723_SF_BIT_ZONE_MODE)) {
        mram_write_profile_dpi(&g_sys_cfg.active_profile, NULL);
    }
    if (from_btn != 0U) {
        vendor_notify_send(0x12U, 0x08U, 1U, &g_sys_cfg.active_profile, 1U);
    }
}

/* 0x23003520..0x230035B0 (144 B) */
void profiles_sub_23003520(void)
{
    if ((g_conn_mode & P723_CONN_BLE) != 0U) {
        if (g_ble_prof_sw_pending != 0U) {
            if (++g_ble_prof_sw_cnt > 100U) {
                if (g_ble_prof_sw_target >= P723_NUM_PROFILES) {
                    g_ble_prof_sw_pending = 0U;
                    return;
                }
                g_sys_cfg.active_profile = g_ble_prof_sw_target;
                mram_read_profile_dpi(&g_sys_cfg.active_profile, &g_sys_cfg.active_dpi_stage);
                profile_apply(g_sys_cfg.active_profile);
                mram_write_profile_dpi(&g_sys_cfg.active_profile, NULL);
                vendor_notify_send(0x12U, 0x08U, 1U, &g_sys_cfg.active_profile, 1U);
                led_set_event_mode(4U, g_profile_colors_ptr[g_sys_cfg.active_profile]);
                g_ble_prof_sw_pending = 0U;
            }
        }
    }
}

/* 0x230035B0..0x23003678 (200 B) */
void profiles_sub_230035b0(void)
{
    uint8_t prev_rf_state = g_sys_cfg.rf_pairing_state;

    g_sys_cfg = g_default_sys_cfg;

    for (uint8_t i = 0U; i < P723_NUM_PROFILES; i++) {
        profile_init_defaults(i, &g_profiles_ram[i]);
    }

    profiles_sub_23003dd4(&g_zone_cfg);
    profile_apply(g_sys_cfg.active_profile);
    mram_write_profile_dpi(&g_sys_cfg.active_profile, NULL);

    for (uint8_t i = 0U; i < P723_NUM_PROFILES; i++) {
        g_profiles_ram[i].checksum = crc16_calc(i, &g_profiles_ram[i].led_cfg, 0x80U);
    }
    g_zone_cfg.checksum = crc16_calc(0U, &g_zone_cfg.led_cfg, 0x3EU);

    mram_write_profiles_blob(g_profiles_ram);
    mram_write_extra_cfg(&g_zone_cfg);

    if (g_sys_cfg.rf_pairing_state != prev_rf_state) {
        mram_write_meta_flag(1U, &g_sys_cfg.rf_pairing_state);
    }
}

/* 0x23003678..0x230037BC (324 B) */
void profile_apply(uint8_t prof_idx)
{
    buttons_wheel_sub_23005b98();

    if (prof_idx >= P723_NUM_PROFILES) {
        prof_idx = 0U;
    }
    uint8_t cur_prof = p723_active_profile_idx();
    uint16_t max_stages = g_profiles_ram[cur_prof].dpi_stage_count;
    if (max_stages == 0U || max_stages > 4U) {
        max_stages = 4U;
        g_profiles_ram[cur_prof].dpi_stage_count = 4U;
    }
    if (g_sys_cfg.active_dpi_stage >= max_stages) {
        g_sys_cfg.active_dpi_stage = (uint8_t)(max_stages - 1U);
    }

    bool zm = p723_sf_test(P723_SF_BIT_ZONE_MODE);
    p723_dpi_xy_t dpi;
    if (!zm) {
        dpi = g_profiles_ram[cur_prof].dpi_stages[g_sys_cfg.active_dpi_stage];
    } else {
        dpi = g_zone_cfg.dpi;
    }
    g_sys_cfg.active_dpi = dpi;

    mode_switch_sub_23006478(profiles_sub_23000810());
    zone_mode_apply(&g_profiles_ram[prof_idx], g_sys_cfg.active_dpi);
    buttons_wheel_sub_23005e20((uint32_t)(profiles_sub_23000810() >> 3));

    if (zm) {
        profiles_sub_23003988(g_zone_cfg.led_cfg, 3U);
    } else {
        profiles_sub_23003988(g_profiles_ram[prof_idx].led_cfg, 3U);
    }

    uint8_t sleep_idx = g_profiles_ram[prof_idx].sleep_timeout_idx;
    if (sleep_idx <= 4U) {
        mode_switch_sub_230063f8((int32_t)g_sleep_timeout_lut[sleep_idx]);
    } else if (sleep_idx == 0xFFU) {
        mode_switch_sub_230063f8(0);
    }

    batt_set_low_warn(g_profiles_ram[cur_prof].low_batt_warn_pct);

    p723_profile_t *ap = &g_profiles_ram[cur_prof];
    if (ap->led_power_save > 1U) {
        ap->led_power_save = 1U;
    }
}

/* =========================================================================
 * 0x230037BC..0x23003808 (76 B) — Vendor Profile Change Notification
 * ========================================================================= */
void profiles_sub_230037bc(uint8_t val)
{
    vendor_notify_1b_inline(3U, val);
}

/* =========================================================================
 * 0x23003808..0x23003854 (76 B) — Vendor Polling-Rate / Zone Notification
 * ========================================================================= */
void profiles_sub_23003808(uint8_t val)
{
    vendor_notify_1b_inline(4U, val);
}

/* =========================================================================
 * 0x23003854..0x230038E4 (144 B) — Incoming HID Vendor Command Enqueue
 * Safe to invoke from USB thread, BT RX thread, or Prio-1 ESB RX ISR:
 * uses atomic_cas() handoff and defers busy/invalid NACK to thread context.
 * ========================================================================= */
void profiles_sub_23003854(const uint8_t *data, uint32_t len)
{
    if (data == NULL || len < 4U) {
        atomic_set(&g_hid_cmd_busy_nack, 1);
        return;
    }

    if (!atomic_cas(&g_hid_cmd_pending, 0, 2)) {
        atomic_set(&g_hid_cmd_busy_nack, 1);
        return;
    }

    uint32_t copy_len = (len > sizeof(g_hid_cmd_buf)) ? sizeof(g_hid_cmd_buf) : len;
    memcpy(g_hid_cmd_buf, data, copy_len);
    if (copy_len < sizeof(g_hid_cmd_buf)) {
        memset(&g_hid_cmd_buf[copy_len], 0, sizeof(g_hid_cmd_buf) - copy_len);
    }

    __atomic_thread_fence(__ATOMIC_SEQ_CST);
    atomic_set(&g_hid_cmd_pending, 1);
}

/* =========================================================================
 * 0x230038E4..0x23003970 (140 B) — 64-Byte HID Response Packet Formatter & TX
 * (Named `polling_rate_apply` in module_catalog.json; actual function is the
 * universal HID vendor/diagnostic response packet builder & transport sender)
 * ========================================================================= */
__attribute__((noinline))
void polling_rate_apply(uint8_t cmd, uint8_t sub, uint16_t param,
                        const void *data, uint8_t len)
{
    if (len > (uint8_t)(sizeof(g_hid_resp_buf) - 4U)) {
        len = (uint8_t)(sizeof(g_hid_resp_buf) - 4U);
    }

    g_hid_resp_buf[0] = cmd;
    g_hid_resp_buf[1] = sub;
    hid_put_u16(g_hid_resp_buf, 2U, param);
    if (data != NULL && len > 0U) {
        memcpy(&g_hid_resp_buf[4], data, len);
    } else {
        len = 0U;
    }
    if (len < (uint8_t)(sizeof(g_hid_resp_buf) - 4U)) {
        memset(&g_hid_resp_buf[4U + len], 0, (sizeof(g_hid_resp_buf) - 4U) - len);
    }

    if (g_rf_test_flag == P723_RF_TEST_MAGIC) {
        mode_switch_sub_230062f0((uint8_t)(len + 4U), g_hid_resp_buf, 0U);
        return;
    }

    if ((g_conn_mode & P723_CONN_USB) != 0U) {
        usb_hid0_send_vendor(g_hid_resp_buf, 0x40U);
    } else if ((g_conn_mode & P723_CONN_RF24G) != 0U) {
        mode_switch_sub_230062f0((uint8_t)(len + 4U), g_hid_resp_buf, 0U);
    } else {
        ble_vendor_notify_fff2(g_hid_resp_buf, 0x40U);
    }
}

/* =========================================================================
 * 0x23003970..0x23003988 (24 B) — HID Protocol Error / NACK Helper
 * ========================================================================= */
__attribute__((noinline))
void profiles_sub_23003970(uint16_t err_code)
{
    polling_rate_apply(0xFFU, 0xAAU, err_code, NULL, 0U);
}

/* 0x23003988..0x23003A3C (180 B) */
__attribute__((noinline))
void profiles_sub_23003988(p723_led_cfg_t cfg, uint8_t zone_idx)
{
    if (g_cal_state.state == 0U && g_led_ctx->effect[3] != 0xFCU) {
        if (zone_idx == 3U) {
            g_led_override_flag = 0U;
            led_apply_zone_cfg(0U, cfg);
            led_apply_zone_cfg(1U, cfg);
            led_apply_zone_cfg(2U, cfg);
            led_apply_zone_cfg(3U, cfg);
        } else {
            g_led_override_flag = 0U;
            led_apply_zone_cfg(zone_idx, cfg);
        }
    }
}

/* 0x23003A3C..0x23003B4C (272 B) */
void profile_init_defaults(uint8_t prof_idx, p723_profile_t *prof)
{
    if (prof_idx >= P723_NUM_PROFILES || prof == NULL) {
        return;
    }

    prof->led_cfg.mode = g_default_led_profiles[prof_idx][0];
    memcpy(prof->led_cfg.zone[0], &g_default_led_profiles[prof_idx][1], 8U);
    memcpy(prof->led_cfg.zone[1], &g_default_led_profiles[prof_idx][1], 8U);
    memcpy(prof->led_cfg.zone[2], &g_default_led_profiles[prof_idx][1], 8U);

    buttons_wheel_sub_23005b98();
    buttons_wheel_sub_23004bd0();

    memcpy(prof->keymap[0], g_default_keymap[prof_idx], 18U);
    memcpy(prof->keymap[1], g_default_keymap[prof_idx], 18U);
    memcpy(&prof->dpi_stages[0], g_default_dpi_block, 32U);
    memcpy(prof->dpi_colors, g_default_dpi_colors, 12U);
    memcpy(&prof->surf_cal_mode, _ro_default_surf_cal, 6U);
    memcpy(&prof->sleep_timeout_idx, _ro_default_power_cfg, 5U);

    g_sys_cfg.active_dpi_stage = 2U;
    mram_write_profile_dpi(&prof_idx, &g_sys_cfg.active_dpi_stage);
}

/* 0x23003B4C..0x23003C50 (260 B) */
void zone_mode_apply(p723_profile_t *prof_arg, p723_dpi_xy_t dpi)
{
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Waddress-of-packed-member"
    p723_profile_nat_t *prof = (p723_profile_nat_t *)(void *)prof_arg;
#pragma GCC diagnostic pop
    g_sensor_vtable.set_dpi_xy((uint16_t)(dpi.x + 1U), (uint16_t)(dpi.y + 1U));
    g_sensor_vtable.set_angle_snap((uint8_t)prof->angle_snap);
    g_sensor_vtable.set_angle_tune((uint8_t)prof->ripple_ctrl);

    uint16_t ax = prof->accel_x;
    if (ax > 9U) {
        ax = 9U;
        prof->accel_x = ax;
    }
    g_dpi_accel_cfg.accel_hi_level = (uint8_t)ax;

    uint16_t dy = prof->decel_y;
    if (dy > 9U) {
        dy = 9U;
        prof->decel_y = dy;
    }
    g_dpi_accel_cfg.accel_lo_level = (uint8_t)dy;

    uint32_t is_8k = (g_poll_rate_idx == 1) ? 1U : 0U;
    void (*set_ms)(uint32_t, uint32_t) = (void (*)(uint32_t, uint32_t))g_sensor_vtable.set_motion_sync;
    bool zm = p723_sf_test(P723_SF_BIT_ZONE_MODE);
    if (zm) {
        set_ms(0U, is_8k);
    } else {
        uint8_t ms = (g_profiles_ram[p723_active_profile_idx()].motion_sync != 0U) ? 1U : 0U;
        set_ms(ms, is_8k);
    }

    if (g_poll_rate_idx > 7 && !zm) {
        g_sensor_vtable.set_mode_hp(0U);
    } else {
        g_sensor_vtable.set_mode_cg();
    }

    uint8_t cal_en = (prof->surf_cal_mode == 0xFFU) ? 0U : 1U;
    g_sensor_vtable.apply_surface_cal(cal_en, prof->surf_cal_p1, prof->surf_cal_p2, prof->surf_cal_p3);
    g_sensor_vtable.set_lod(prof->lod_level);

    if (zm) {
        g_sensor_vtable.set_rest_disable(1U, 1U);
        g_sensor_vtable.set_rest_disable(0U, 1U);
    }
}

/* 0x23003C50..0x23003CA0 (80 B) */
void profiles_sub_23003c50(uint8_t clutch_active)
{
    if (p723_sf_test(P723_SF_BIT_ZONE_MODE)) {
        return;
    }

    if (clutch_active != 0U) {
        p723_profile_t *p = &g_profiles_ram[p723_active_profile_idx()];
        g_sensor_vtable.set_dpi_xy((uint16_t)(p->dpi_stages[0].x + 1U),
                                   (uint16_t)(p->dpi_stages[0].y + 1U));
    } else {
        g_sensor_vtable.set_dpi_xy((uint16_t)(g_sys_cfg.active_dpi.x + 1U),
                                   (uint16_t)(g_sys_cfg.active_dpi.y + 1U));
    }
}

typedef struct __attribute__((packed)) {
    uint8_t mode, id, lod, p1, p2, p3;
} p723_surf6_t;

typedef struct __attribute__((packed)) {
    uint16_t       checksum;
    p723_led_cfg_t led_cfg;
    uint16_t       keymap[2][9];
    p723_dpi_xy_t  dpi_stages[4];
    uint8_t        poll_rate_rf_usb;
    uint8_t        poll_rate_ble;
    uint16_t       debounce_idx;
    uint16_t       angle_snap;
    uint16_t       ripple_ctrl;
    uint16_t       accel_x;
    uint16_t       decel_y;
    uint16_t       dpi_stage_count;
    uint8_t        motion_sync;
    p723_rgb_t     dpi_colors[4];
    uint8_t        rsv_6b;
    p723_surf6_t   surf;
    uint8_t        rest[16];
} p723_prof_s_t;

extern p723_prof_s_t _profs_s[P723_NUM_PROFILES] __asm__("g_profiles_ram");
extern const p723_surf6_t _ro_default_surf6 __asm__("g_default_surf_cal") __attribute__((aligned(4)));

/* 0x23003CA0..0x23003DD4 (308 B) */
void profiles_sub_23003ca0(void)
{
    uint8_t st = g_cal_state.state;
    if (st != 0U) {
        switch (st) {
        case 1U:
            if (SENSOR_FLAGS_BF.cal_active == 0U) {
                uint8_t pi = p723_active_profile_idx();
                p723_prof_s_t *p = &_profs_s[pi];
                g_surf_resp_buf[0] = p->surf.id;
                g_surf_resp_buf[1] = p->surf.lod;
                uint8_t ok = SENSOR_FLAGS_BF.cal_pass;
                if (ok != 0U) {
                    p->surf.p1 = g_sensor_surf_result[0];
                    p->surf.p2 = g_sensor_surf_result[1];
                    p->surf.p3 = g_sensor_surf_result[2];
                    uint8_t cal_en = (p->surf.mode == 0xFFU) ? 0U : 1U;
                    g_sensor_vtable.apply_surface_cal(cal_en, p->surf.p1, p->surf.p2, p->surf.p3);
                    g_sensor_vtable.set_lod(p->surf.lod);
                    g_surf_resp_buf[2] = st;
                    g_surf_resp_buf[3] = p->surf.p1;
                    g_surf_resp_buf[4] = p->surf.p2;
                    g_surf_resp_buf[5] = p->surf.p3;
                } else {
                    p->surf = _ro_default_surf6;
                    g_sensor_vtable.apply_surface_cal(ok, ok, ok, ok);
                    g_sensor_vtable.set_lod(p->surf.lod);
                    g_surf_resp_buf[2] = 0xFAU;
                    g_surf_resp_buf[3] = ok;
                    g_surf_resp_buf[4] = ok;
                    g_surf_resp_buf[5] = ok;
                }
                polling_rate_apply(0x51U, 0x35U, 1U, g_surf_resp_buf, 6U);
                g_cal_state.state = 0U;
            }
            break;

        case 3U:
            if (g_cal_state.delay_cnt != 0U) {
                g_cal_state.delay_cnt--;
                if (g_cal_state.delay_cnt == 0U) {
                    g_cal_state.state = 0U;
                    p723_mark_intentional_reboot();
                    sys_reboot_cold();
                }
            }
            break;

        default:
            break;
        }
    }
}

/* 0x23003DD4..0x23003E20 (76 B) */
void profiles_sub_23003dd4(p723_zone_cfg_t *cfg)
{
    cfg->led_cfg.mode = 3U;
    memcpy(cfg->led_cfg.zone[0], &_ro_default_zone_led_cfg[1], 8U);
    memcpy(cfg->led_cfg.zone[1], &_ro_default_zone_led_cfg[1], 8U);
    memcpy(cfg->led_cfg.zone[2], &_ro_default_zone_led_cfg[1], 8U);

    buttons_wheel_sub_23004bd0();

    memcpy(&cfg->dpi, _ro_default_zone_dpi_poll, 6U);
    memset(cfg->rsv, 0, sizeof(cfg->rsv));
}

/* 0x23003E20..0x23003E34 (20 B) */
uint32_t profiles_sub_23003e20(void)
{
    return (g_poll_rate_idx == 4) ? 1U : 0U;
}
