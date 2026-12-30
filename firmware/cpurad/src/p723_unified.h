/*
 * ============================================================================
 * ASUS ROG Harpe II Ace (P723) — Nordic nRF54H20 Radio Core (cpurad)
 * Unified Application Header (MRAM + RAMFUNC Core + RAMFUNC Sensor/8K RF + ESB)
 *
 * Target: NCS v3.0.0-preview1 / Zephyr v4.0.99 (arm-zephyr-eabi-gcc 12.2.0 -O2)
 * Firmware Baseline: P723_MOUSE_V08_00_17 (orig_cpurad.bin, 333,652 B)
 * ============================================================================
 */

#ifndef P723_UNIFIED_H_
#define P723_UNIFIED_H_

#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/clock_control.h>
#include <zephyr/drivers/clock_control/nrf_clock_control.h>
#include <zephyr/drivers/mbox.h>
#include <zephyr/drivers/sensor.h>
#include <zephyr/irq.h>
#include <zephyr/kernel.h>
#include <zephyr/storage/flash_map.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/sys/onoff.h>
#include <zephyr/sys/reboot.h>
#include <zephyr/bluetooth/addr.h>
#include <zephyr/bluetooth/conn.h>

#include <hal/nrf_gpio.h>
#include <hal/nrf_saadc.h>
#include <hal/nrf_spim.h>
#include <hal/nrf_timer.h>
#include <nrfx_gpiote.h>
#include <nrfx_saadc.h>
#include <nrfx_spim.h>
#include <nrfx_uarte.h>
#include <esb.h>
#include <sdfw/sdfw_services/suit_service.h>
#include <suit_metadata.h>

#ifdef __cplusplus
extern "C" {
#endif

#define P723_NOINLINE      __attribute__((noinline))
#define P723_ALWAYS_INLINE static inline __attribute__((always_inline))
#define P723_DMA_RAM3X     __attribute__((section("DMA_RAM3x_RAD")))

/* ============================================================================
 * 0. Custom Firmware Feature Gates
 * ========================================================================== */

#ifndef CONFIG_P723_RETAIL_DEMO_MODE
#define CONFIG_P723_RETAIL_DEMO_MODE      0
#endif

#ifndef CONFIG_P723_FACTORY_DTM
#define CONFIG_P723_FACTORY_DTM           0
#endif

#ifndef CONFIG_P723_FACTORY_WRITE_ENABLE
#define CONFIG_P723_FACTORY_WRITE_ENABLE  0
#endif

/* Native multi-host BLE identity pool: id 0 default unused, ids 1..4 = 3 slots + 1 spare */
#define P723_BLE_ID_COUNT                 5U
#define P723_BLE_SLOT_COUNT               3U

/* Crash-loop protection persistent __noinit context (nRF54H20 has no GPREGRET) */
#define P723_CRASH_CTX_MAGIC              0x50373233U /* "P723" */
#define P723_INTENTIONAL_RBT_MAGIC        0x4F4B5242U /* "OKRB" */
#define P723_CRASH_LOOP_THRESHOLD         3U

struct p723_crash_ctx {
	uint32_t magic;
	uint32_t count;
	uint32_t inv_count;
	uint32_t intentional_magic;
};

extern struct p723_crash_ctx g_p723_crash_ctx;

/* ============================================================================
 * 1. MRAM Partition, Storage & Peripheral MMIO Constants
 * ========================================================================== */

#define P723_MRAM_DFU_BASE          0x0E100000U
#define P723_MRAM_DFU_SIZE          0x0009D000U
#define P723_MRAM_DFU_SUIT_LEN      0x0009C000U
#define P723_MRAM_DFU_LOCAL_OFF     0x00100000U

#define P723_MRAM_NVS_BASE          0x0E19D000U
#define P723_MRAM_NVS_SIZE          0x00002000U

#define P723_MRAM_USER_BASE         0x0E19F000U
#define P723_MRAM_RF_PAIR_ADDR      0x0E19F100UL
#define P723_MRAM_RF_PAIR_ERASE_SZ  0x80UL
#define P723_MRAM_RF_PAIR_SIZE      0x30U

#define P723_MRAM_BLE_SLOT0_ADDR    0x0E1A2580U
#define P723_MRAM_BLE_SLOT1_ADDR    0x0E1A2980U
#define P723_MRAM_BLE_SLOT2_ADDR    0x0E1A2D80U
#define P723_MRAM_BLE_SLOT3_ADDR    0x0E1A3180U
#define P723_MRAM_BLE_SLOT_SIZE     0x00000400U
#define P723_MRAM_BLE_SLOTS_TOTAL   0x00001000U

#define P723_MRAM_ACTIVE_SLOT_ADDR  0x0E1A3580U
#define P723_MRAM_MAC_RNG_ADDR      0x0E1A3590U
#define P723_MRAM_BOOT_MAGIC_ADDR   0x0E1A3600U
#define P723_MRAM_UNPAIR_MAGIC_ADDR 0x0E1A3610U
#define P723_MRAM_CUTOFF_MAGIC_ADDR 0x0E1A3620U
#define P723_MRAM_META_BLOCK_ADDR   0x0E1A36A0U
#define P723_MRAM_BATT_PCT_ADDR     0x0E1A36D0U
#define P723_MRAM_PROFILES_ADDR     0x0E1A36E0U
#define P723_MRAM_MISC_ITEMS_ADDR   0x0E1A3C80U
#define P723_MRAM_EXTRA_CFG_ADDR    0x0E1A3C90U

#define P723_MAGIC_BOOTLOADER       0xEFBEADDEU
#define P723_BOOT_MAGIC_WORD        0xEFBEADDEUL
#define P723_MAGIC_DEADC0DE         0xDEADC0DEU
#define P723_RF_TEST_MAGIC          0xDEADBEEFUL

#define P723_FA_ID_DFU              0U
#define P723_FA_ID_NVS              1U
#define P723_FA_ID_USER             2U

/* nRF54H20 Peripheral Register Bases */
#define P723_GPIO0_BASE             0x5F938000UL
#define P723_GPIO1_BASE             0x5F938200UL
#define P723_GPIO2_BASE             0x5F938400UL
#define P723_TIMER132_BASE          0x5F9B2000UL
#define P723_SPIM133_BASE           0x5F9B6000UL
#define P723_PWM133_BASE            0x5F9D4000UL
#define P723_UARTE137_BASE          0x5F9D6000UL
#define P723_RADIO_CLK_BASE         0x5300E000UL
#define P723_WDT010_BASE            0x53013000UL
#define P723_LRCCONF010_BASE        0x5301E000UL
#define P723_TIMER020_BASE          0x53025000UL
#define P723_TIMER022_BASE          0x5302A000UL
#define P723_RADIO_BASE             0x5302C000UL
#define P723_USBHS_BASE             0x2F700000UL
#define P723_FICR_BASE              0x0FFFE000UL

#define P723_GPIO0                  ((NRF_GPIO_Type *)P723_GPIO0_BASE)
#define P723_GPIO1                  ((NRF_GPIO_Type *)P723_GPIO1_BASE)
#define P723_GPIO2                  ((NRF_GPIO_Type *)P723_GPIO2_BASE)
#define P723_TIMER132               ((NRF_TIMER_Type *)P723_TIMER132_BASE)
#define P723_TIMER022               ((NRF_TIMER_Type *)P723_TIMER022_BASE)
#define P723_SPIM133                ((NRF_SPIM_Type *)P723_SPIM133_BASE)

#define P723_WDT010_IRQn            19U
#define P723_TIMER020_IRQn          40U
#define P723_TIMER022_IRQn          42U
#define P723_RADIO_IRQn             44U
#define P723_TIMER132_IRQn          434U
#define P723_SPIM133_IRQn           438U
#define P723_UARTE137_IRQn          470U

#define P723_WDT_RR_RELOAD_VAL      0x6E524635U
#define P723_LED_RAIL_PIN_MASK      BIT(3)  /* P1.3 */
#define P723_OPT_LMB_STROBE_MASK    BIT(4)  /* P1.4 */
#define P723_OPT_RMB_STROBE_MASK    BIT(5)  /* P1.5 */

#define P723_P2_VBUS_BIT            (1UL << 3)
#define P723_P2_CS_BIT              (1UL << 6)
#define P723_P2_RESET_BIT           (1UL << 9)
#define P723_P2_MOTION_BIT          (1UL << 10)

#define P723_USBHS_DSTS_REG         (*(volatile uint32_t *)(P723_USBHS_BASE + 0x808UL))
#define P723_USBHS_SOFFN()          ((uint16_t)((P723_USBHS_DSTS_REG >> 8) & 0x3FFFU))

typedef struct {
	volatile uint32_t TASKS_START;      /* +0x000 */
	uint32_t _rsv0[7];
	volatile uint32_t TASKS_STOP;       /* +0x020 */
	uint32_t _rsv1[263];
	volatile uint32_t CONFIG_EN;        /* +0x440 */
} p723_radio_clk_t;

#define P723_RADIO_CLK              ((p723_radio_clk_t *)P723_RADIO_CLK_BASE)

/* g_conn_mode (0x23019CB0) bits */
#define P723_CONN_BLE               BIT(0)
#define P723_CONN_RF24G             BIT(1)
#define P723_CONN_USB               BIT(2)
#define P723_CONN_MASK              0x07U
#define P723_CONN_MODE_BLE          P723_CONN_BLE
#define P723_CONN_MODE_RF           P723_CONN_RF24G
#define P723_CONN_MODE_USB          P723_CONN_USB

/* g_sys_flags canonical atomic bit indices (shared aliases kept on identical bits) */
enum p723_sys_flag_bit {
	P723_SF_BIT_VBUS          = 0,  /* VBUS present */
	P723_SF_BIT_SW_RF         = 1,  /* RF mode / switch */
	P723_SF_BIT_SW_BLE        = 2,  /* BLE mode / switch */
	P723_SF_BIT_CHARGING      = 3,  /* Charging state */
	P723_SF_BIT_CHORD_LOCK    = 4,  /* Button chord active lock */
	P723_SF_BIT_PAIRING       = 5,  /* Pairing active / pair LED */
	P723_SF_BIT_DEMO_OPT_TEST = 6,  /* Demo mode / optical test (shared bit 6) */
	P723_SF_BIT_USB_SUSPEND   = 7,  /* USB active / suspend (shared bit 7) */
	P723_SF_BIT_BATT_FULL     = 8,  /* Fast charge / battery full (shared bit 8) */
	P723_SF_BIT_CUTOFF_DIAG   = 10, /* Cutoff disabled / diag snap (shared bit 10) */
	P723_SF_BIT_LED_EV_LOCK   = 12, /* LED event lock */
	P723_SF_BIT_DPI_SLEEP_LCK = 13, /* DPI scroll / sleep lock (shared bit 13) */
	P723_SF_BIT_PAIR_TEST     = 17, /* Pair test */
	P723_SF_BIT_IDLE_DISABLE  = 23, /* Disable idle sleep */
	P723_SF_BIT_IDLE_SLEEP    = 24, /* Idle sleep / host sleep (shared bit 24) */
	P723_SF_BIT_IN_SLEEP      = 25, /* In sleep / LED chg hold (shared bit 25) */
	P723_SF_BIT_FACTORY_LOCK2 = 27, /* Factory busy / LED ev lock2 (shared bit 27) */
	P723_SF_BIT_RF_SUSPENDED  = 28, /* RF host suspended */
	P723_SF_BIT_ZONE_MODE     = 29, /* Zone Mode active */
	P723_SF_BIT_POWER_SAVE    = 30, /* Power save / sensor no-rest (shared bit 30) */
};

#define P723_FLAG_VBUS              BIT(P723_SF_BIT_VBUS)
#define P723_FLAG_RF_LINK           BIT(P723_SF_BIT_SW_RF)
#define P723_FLAG_SW_RF             BIT(P723_SF_BIT_SW_RF)
#define P723_FLAG_BLE_LINK          BIT(P723_SF_BIT_SW_BLE)
#define P723_FLAG_SW_BLE            BIT(P723_SF_BIT_SW_BLE)
#define P723_FLAG_CHARGING          BIT(P723_SF_BIT_CHARGING)
#define P723_FLAG_CHORD_LOCK        BIT(P723_SF_BIT_CHORD_LOCK)
#define P723_FLAG_PAIR_LED          BIT(P723_SF_BIT_PAIRING)
#define P723_FLAG_PAIRING           BIT(P723_SF_BIT_PAIRING)
#define P723_FLAG_DEMO_MODE         BIT(P723_SF_BIT_DEMO_OPT_TEST)
#define P723_FLAG_OPT_TEST          BIT(P723_SF_BIT_DEMO_OPT_TEST)
#define P723_FLAG_USB_ACTIVE        BIT(P723_SF_BIT_USB_SUSPEND)
#define P723_FLAG_FAST_CHARGE       BIT(P723_SF_BIT_BATT_FULL)
#define P723_FLAG_BATT_FULL         BIT(P723_SF_BIT_BATT_FULL)
#define P723_FLAG_CUTOFF_DIS        BIT(P723_SF_BIT_CUTOFF_DIAG)
#define P723_FLAG_DIAG_SNAP         BIT(P723_SF_BIT_CUTOFF_DIAG)
#define P723_FLAG_LED_EV_LOCK       BIT(P723_SF_BIT_LED_EV_LOCK)
#define P723_FLAG_SLEEP_LOCK        BIT(P723_SF_BIT_DPI_SLEEP_LCK)
#define P723_FLAG_DPI_SCROLL        BIT(P723_SF_BIT_DPI_SLEEP_LCK)
#define P723_FLAG_PAIR_TEST         BIT(P723_SF_BIT_PAIR_TEST)
#define P723_FLAG_IDLE_DISABLE      BIT(P723_SF_BIT_IDLE_DISABLE)
#define P723_FLAG_IDLE_SLEEP        BIT(P723_SF_BIT_IDLE_SLEEP)
#define P723_FLAG_LED_CHG_HOLD      BIT(P723_SF_BIT_IN_SLEEP)
#define P723_FLAG_LED_EV_LOCK2      BIT(P723_SF_BIT_FACTORY_LOCK2)
#define P723_FLAG_FACTORY_BUSY      BIT(P723_SF_BIT_FACTORY_LOCK2)
#define P723_FLAG_ZONE_MODE         BIT(P723_SF_BIT_ZONE_MODE)
#define P723_FLAG_POWER_SAVE        BIT(P723_SF_BIT_POWER_SAVE)

#define P723_SYS_VBUS               BIT(P723_SF_BIT_VBUS)
#define P723_SYS_SW_RF              BIT(P723_SF_BIT_SW_RF)
#define P723_SYS_SW_BLE             BIT(P723_SF_BIT_SW_BLE)
#define P723_SYS_CHARGING           BIT(P723_SF_BIT_CHARGING)
#define P723_SYS_PAIRING            BIT(P723_SF_BIT_PAIRING)
#define P723_SYS_DEMO_MODE          BIT(P723_SF_BIT_DEMO_OPT_TEST)
#define P723_SYS_USB_SUSPEND        BIT(P723_SF_BIT_USB_SUSPEND)
#define P723_SYS_HOST_SLEEP         BIT(P723_SF_BIT_IDLE_SLEEP)
#define P723_SYS_IN_SLEEP           BIT(P723_SF_BIT_IN_SLEEP)
#define P723_SYS_RF_SUSPENDED       BIT(P723_SF_BIT_RF_SUSPENDED)
#define P723_SYS_ZONE_MODE          BIT(P723_SF_BIT_ZONE_MODE)
#define P723_SYS_SENSOR_NOREST      BIT(P723_SF_BIT_POWER_SAVE)

/* Hardware button bitmasks in g_btn_mask (0x23018110) */
#define BTN_MASK_LMB                0x01U
#define BTN_MASK_RMB                0x02U
#define BTN_MASK_MID                0x04U
#define BTN_MASK_BACK               0x08U
#define BTN_MASK_FWD                0x10U
#define BTN_MASK_DPI                0x20U
#define BTN_MASK_PAIR               0x80U

#define BTN_CHORD_PROFILE_NEXT      (BTN_MASK_DPI | BTN_MASK_MID)
#define BTN_CHORD_FACTORY_RST       (BTN_MASK_DPI | BTN_MASK_MID | BTN_MASK_RMB | BTN_MASK_LMB)
#define BTN_CHORD_ZONE_TOGGLE       (BTN_MASK_DPI | BTN_MASK_FWD | BTN_MASK_BACK)
#define BTN_CHORD_POLL_CYCLE        (BTN_MASK_PAIR | BTN_MASK_BACK)
#define BTN_CHORD_LOD_TOGGLE        (BTN_MASK_PAIR | BTN_MASK_FWD)

#define P723_NUM_PROFILES           5U
#define P723_PROFILE_STRIDE         0x82U
#define P723_ZONE_CFG_SIZE          0x40U
#define P723_KEYS_PER_LAYER         9U

/* Sensor modes & flags */
enum p723_sensor_mode {
	P723_SENSOR_MODE_CG     = 0,
	P723_SENSOR_MODE_HP     = 1,
	P723_SENSOR_MODE_LP     = 2,
	P723_SENSOR_MODE_OFFICE = 3,
	P723_SENSOR_MODE_OFF    = 4,
};

#define P723_SFLAG_READY            (1UL << 0)
#define P723_SFLAG_CAL_ACTIVE       (1UL << 1)
#define P723_SFLAG_CAL_PASS         (1UL << 2)
#define P723_SFLAG_CAL_FAIL         (1UL << 3)
#define P723_SFLAG_PID53            (1UL << 4)

/* ============================================================================
 * 2. Unified Verified Data Structures (Exact Binary Layout)
 * ========================================================================== */

typedef struct p723_rgb {
	uint8_t r;
	uint8_t g;
	uint8_t b;
} p723_rgb_t;

typedef struct p723_hsv {
	uint8_t h;
	uint8_t s;
	uint8_t v;
} p723_hsv_t;

struct p723_led_zone_cfg {
	uint8_t effect;
	uint8_t brightness_pct;
	uint8_t r;
	uint8_t g;
	uint8_t b;
	uint8_t speed;
	uint8_t dir;
	uint8_t extra;
};

/* 26-byte LED config block (+0x02..+0x1B in profile & zone_cfg) */
typedef struct __attribute__((packed)) p723_led_profile_cfg {
	union {
		uint8_t mode;
		uint8_t zone_mode;
	};
	union {
		uint8_t                  zone[3][8];
		struct p723_led_zone_cfg zone_cfg[3];
	};
	uint8_t pad;
} p723_led_cfg_t;

typedef struct __attribute__((packed)) {
	uint16_t x;
	uint16_t y;
} p723_dpi_xy_t;

/* Onboard Profile Structure — exact 0x82 (130) bytes @ 0x23014E8C[5] */
typedef struct __attribute__((packed)) {
	uint16_t       checksum;            /* +0x00 */
	p723_led_cfg_t led_cfg;             /* +0x02..+0x1B (26 B) */
	uint16_t       keymap[2][9];        /* +0x1C..+0x3F (36 B) */
	p723_dpi_xy_t  dpi_stages[4];       /* +0x40..+0x4F (16 B) */
	uint8_t        poll_rate_rf_usb;    /* +0x50 */
	uint8_t        poll_rate_ble;       /* +0x51 */
	uint16_t       debounce_idx;        /* +0x52 */
	uint16_t       angle_snap;          /* +0x54 */
	uint16_t       ripple_ctrl;         /* +0x56 */
	uint16_t       accel_x;             /* +0x58 */
	uint16_t       decel_y;             /* +0x5A */
	uint16_t       dpi_stage_count;     /* +0x5C */
	uint8_t        motion_sync;         /* +0x5E */
	p723_rgb_t     dpi_colors[4];       /* +0x5F..+0x6A */
	uint8_t        rsv_6b;              /* +0x6B */
	uint8_t        surf_cal_mode;       /* +0x6C */
	uint8_t        surf_cal_id;         /* +0x6D */
	union {
		uint8_t lod_level;          /* +0x6E */
		uint8_t surface_cal_disable;
	};
	uint8_t        surf_cal_p1;         /* +0x6F */
	uint8_t        surf_cal_p2;         /* +0x70 */
	uint8_t        surf_cal_p3;         /* +0x71 */
	uint8_t        sleep_timeout_idx;   /* +0x72 */
	uint8_t        low_batt_warn_pct;   /* +0x73 */
	union {
		uint8_t led_power_save;     /* +0x74 */
		uint8_t led_full_charge_en;
	};
	uint8_t        power_save_en;       /* +0x75 */
	uint8_t        power_save_poll_idx; /* +0x76 */
	uint8_t        rsv_77[11];          /* +0x77..+0x81 */
} p723_profile_t;

/* Zone Mode Config Record — exact 0x40 (64) bytes @ 0x23014E4C */
typedef struct __attribute__((packed)) {
	uint16_t       checksum;            /* +0x00 */
	p723_led_cfg_t led_cfg;             /* +0x02..+0x1B */
	p723_dpi_xy_t  dpi;                 /* +0x1C..+0x1F */
	uint8_t        poll_rate_rf_usb;    /* +0x20 */
	uint8_t        poll_rate_ble;       /* +0x21 */
	uint8_t        rsv[30];             /* +0x22..+0x3F */
} p723_zone_cfg_t;

/* Global System Config Block — exact 16 bytes @ 0x23015158 */
typedef struct __attribute__((packed)) p723_sys_cfg {
	uint16_t       fw_ver_lo;           /* +0x00 */
	uint16_t       fw_ver_hi;           /* +0x02 */
	uint8_t        num_profiles;        /* +0x04 */
	uint8_t        num_buttons;         /* +0x05 */
	uint8_t        active_profile;      /* +0x06 */
	uint8_t        active_dpi_stage;    /* +0x07 */
	union {
		p723_dpi_xy_t active_dpi;   /* +0x08..+0x0B */
		struct __attribute__((packed)) {
			uint16_t dpi_x;
			uint16_t dpi_y;
		};
	};
	uint8_t        rf_pairing_state;    /* +0x0C */
	uint8_t        rsv[3];              /* +0x0D..+0x0F */
} p723_sys_cfg_t;

/* PixArt AimPoint Pro Sensor Driver VTable — exact 19 slots @ 0x2300F980 */
struct p723_sensor_ops {
	void (*init_normal)(void);                                                        /* +0x00 */
	void (*init_alt)(void);                                                           /* +0x04 */
	void (*raw_frame_grab)(void);                                                     /* +0x08 */
	void (*raw_frame_read)(uint32_t off, uint32_t len, void *dst);                    /* +0x0C */
	void (*set_motion_sync)(uint32_t enable);                                         /* +0x10 */
	void (*shutdown)(void);                                                           /* +0x14 */
	void (*soft_reset)(void);                                                         /* +0x18 */
	void (*set_rest_disable)(uint32_t enable, uint32_t timing_mode);                  /* +0x1C */
	void (*set_angle_snap)(uint32_t enable);                                          /* +0x20 */
	void (*set_angle_tune)(uint8_t angle);                                            /* +0x24 */
	void (*set_dpi_xy)(uint32_t dpi_x_idx, uint32_t dpi_y_idx);                       /* +0x28 */
	void (*apply_surface_cal)(uint32_t enable, uint8_t r7b, uint8_t r7c, uint8_t r7d);/* +0x2C */
	void (*set_lod)(uint32_t lod_mode);                                               /* +0x30 */
	void (*set_ripple_ctrl)(uint32_t enable);                                         /* +0x34 */
	void (*surface_cal_step)(void);                                                   /* +0x38 */
	void (*set_mode_hp)(uint32_t force);                                              /* +0x3C */
	void (*set_mode_cg)(void);                                                        /* +0x40 */
	void (*set_mode_lp)(void);                                                        /* +0x44 */
	void (*set_mode_office)(void);                                                    /* +0x48 */
};

/* Compact mouse motion packet (11 B for USB, 8 B for live/tx) */
typedef struct __attribute__((packed)) p723_motion_pkt {
	int16_t dx;
	int16_t dy;
	uint8_t buttons;
	uint8_t wheel_flags;
	uint8_t tail[5];
} p723_mouse_pkt_t;

typedef struct __attribute__((packed)) p723_motion_pkt8 {
	int16_t dx;
	int16_t dy;
	uint8_t buttons;
	uint8_t wheel_flags;
	uint8_t tail[2];
} p723_mouse_pkt8_t;

struct __attribute__((packed)) p723_rf_input_pkt {
	int16_t dx;
	int16_t dy;
	uint8_t buttons;
	int8_t  flags_wheel;
	uint8_t rsv[2];
	uint8_t extra[32];
};

struct p723_demo_ctx {
	uint32_t idle_ticks;
	uint8_t  active;
	uint8_t  pad[3];
	uint32_t last_buttons;
	uint32_t activity_flags;
};

struct p723_mram_meta {
	uint8_t  reserved0[8];
	uint8_t  dpi_stage[5];
	uint8_t  flags0;
	uint8_t  flags1;
	uint8_t  pad_block[2];
	uint8_t  reserved1[7];
	uint32_t batt_pct;
	uint16_t demo_flag;
	uint16_t item3_val;
	uint16_t item4_val;
	uint16_t item2_vals[4];
	uint16_t batt_adc_cal;
};

struct p723_led_ctx {
	uint8_t          zone_mode;
	uint8_t          effect[4];
	uint8_t          brightness[4];
	struct p723_rgb  base_rgb[4];
	uint8_t          speed[4];
	uint8_t          dir[4];
	uint8_t          extra[4];
	uint8_t          breathe_step[4];
	struct p723_hsv  hsv[4];
	struct p723_rgb  reactive_rgb[4];
	uint8_t          event_active;
	uint8_t          event_prio_lock;
	uint8_t          event_mode;
	uint8_t          event_step;
	struct p723_rgb  event_rgb;
	struct p723_rgb  meter_rgb;
	uint8_t          override_active;
	uint8_t          override_mode;
	uint8_t          override_step;
	struct p723_rgb  override_rgb;
	uint8_t          pad[3];
	struct p723_rgb *out_rgb;
};

struct p723_pwm133_ctx {
	NRF_PWM_Type *reg;
	uint32_t      reserved0;
};

struct p723_dfu_ctx {
	uint32_t addr;
	uint8_t  wr_buf[0x1000];
	uint8_t  rd_buf[0x1000];
	uint8_t  op_cmd;
	uint8_t  err_code;
	uint16_t op_len;
	uint8_t  status_flags;
	uint8_t  dbg_param;
};

struct p723_dfu_mailbox {
	uint32_t reserved[4];
	uint32_t pending_op;
};

typedef struct __attribute__((packed)) {
	uint8_t hdr;
	uint8_t data[64];
} p723_rf_cmd_slot_t;

typedef struct __attribute__((packed)) {
	uint8_t tag;
	uint8_t len;
	uint8_t data[21];
} p723_usb_hid_slot_t;

typedef struct {
	int16_t dx;
	int16_t dy;
} p723_xy_ring_t;

typedef struct {
	uint32_t mode;
	uint32_t btn_mask;
	uint32_t phase;
	uint32_t tick;
} p723_burst_state_t;

typedef struct __attribute__((packed)) {
	uint8_t  live_btn_notify;
	uint8_t  stats_en;
	uint16_t click_cnt[2];
	uint16_t dist_accum;
} p723_stats_t;

typedef struct __attribute__((packed)) {
	uint8_t  state;
	uint8_t  pad[3];
	uint16_t delay_cnt;
} p723_cal_state_t;

typedef struct __attribute__((packed)) {
	uint8_t  btn[8];
	uint8_t  pad8;
	int8_t   wheel_accum;
	uint8_t  extra_a;
	uint8_t  extra_b;
	uint8_t  btn_extra;
	uint8_t  zero[4];
} p723_diag_snap_t;

struct p723_dpi_accel_cfg {
	uint16_t active_dpi;
	uint8_t  accel_hi_level;
	uint8_t  accel_lo_level;
	int32_t  accum_x;
	int32_t  accum_y;
};

struct p723_motion_burst {
	uint8_t motion;
	uint8_t observation;
	int16_t delta_x;
	int16_t delta_y;
} __packed;

struct p723_rf_pair_cfg {
	uint8_t  paired;
	uint8_t  ch_seed;
	uint8_t  rsv[2];
	uint8_t  base_addr[4];
	uint8_t  prefixes[4];
	uint8_t  payload[0x20];
	uint16_t checksum16;
	uint16_t pad;
};

struct p723_rf_idle_ctx {
	uint8_t  stage;
	uint8_t  pad[3];
	uint32_t idle_ticks;
	uint32_t pace_cnt;
};

struct p723_sleep_ctx {
	uint32_t rsv0;
	uint32_t elapsed_ms;
	uint32_t rsv8;
	uint32_t batt_tick_ms;
	uint32_t period_ms;
	uint32_t rf_ka_ms;
};

struct p723_suit_supported_info {
	uint8_t raw[0x11];
	uint8_t uuid[0x13];
};

struct p723_suit_semver_raw {
	int32_t  raw[5];
	uint32_t len;
};

struct p723_suit_version {
	int32_t type;
	int32_t major;
	int32_t minor;
	int32_t patch;
	int32_t pre_release;
};

/* ============================================================================
 * 3. Canonical Shared RAM Globals, DMA Buffers & Read-Only Lookup Tables
 * ========================================================================== */

/* DMA RAM3x buffers (0x2FC13000..) */
extern int16_t  g_saadc_dma[2];             /* 0x2FC13000 */
extern uint16_t g_pwm133_dma[4];            /* 0x2FC13004 */
extern uint8_t  g_spim131_rx[576];          /* 0x2FC1300C (in ram_08_spim131.c) */
extern uint8_t  g_spim131_tx[12];           /* 0x2FC1324C (in ram_08_spim131.c) */
extern uint8_t  g_uarte137_tx_dma[64];      /* 0x2FC13258 */

/* RAM_RODATA Lookup Tables (0x2300DE64..0x2300EC48) */
extern const uint8_t        g_default_surf_cal[6];       /* 0x2300DE64 */
extern const p723_rgb_t     g_default_dpi_colors[4];     /* 0x2300DE6C */
extern const p723_sys_cfg_t g_default_sys_cfg;           /* 0x2300DE78 */
extern const uint8_t        g_default_led_profiles[5][9];/* 0x2300DE88 */
extern const uint16_t       g_default_keymap[5][9];      /* 0x2300DEB8 */
extern const uint8_t        g_default_dpi_block[44];     /* 0x2300DF14 */
extern const uint8_t        g_default_power_cfg[5];      /* 0x2300DF40 */
extern const uint8_t        g_default_zone_led_cfg[9];   /* 0x2300DF48 */
#define g_default_zone_led  (&g_default_zone_led_cfg[1]) /* 0x2300DF49 */
extern const uint8_t        g_default_zone_dpi_poll[6];  /* 0x2300DF54 */
extern const uint16_t       g_debounce_lut[8];           /* 0x2300DF5C */
extern const uint16_t       g_keymap_id_lut[9];          /* 0x2300DF6C */
extern const uint8_t        g_polling_rate_lut[8];       /* 0x2300DF80 */
extern const uint16_t       g_sleep_timeout_lut[5];      /* 0x2300DF88 */
extern const nrfx_gpiote_t  g_gpiote130_inst;            /* 0x2300DF94 */
extern const int8_t         g_circle_test_x[1000];       /* 0x2300DF9C */
extern const int8_t         g_circle_test_y[1000];       /* 0x2300E384 */
extern const uint8_t        g_zero_buf_20[20];           /* 0x2300E76C */
extern const uint8_t        g_rf_channel_sets[18][4];    /* 0x2300EC00 */

/* MRAM .rodata Color Palettes & Peripheral Instances (0x0E0B2C54..0x0E0B2CD0) */
extern const p723_rgb_t     g_ble_slot_colors[3];        /* 0x0E0B2C54 */
extern const p723_rgb_t     g_poll_rate_colors[7];       /* 0x0E0B2C60 */
extern const p723_rgb_t     g_lod_colors[4];             /* 0x0E0B2C78 */
extern const p723_rgb_t     g_color_rapid_red;           /* 0x0E0B2C84 */
extern const p723_rgb_t     g_color_magenta;             /* 0x0E0B2C88 */
extern const p723_rgb_t     g_color_zone_blue;           /* 0x0E0B2C8C */
extern const p723_rgb_t     g_color_rst_green;           /* 0x0E0B2C90 */
extern const p723_rgb_t     g_color_rst_red;             /* 0x0E0B2C94 */
extern const p723_rgb_t     g_color_off;                 /* 0x0E0B2C98 */
extern const nrfx_uarte_t   g_uarte137_inst;             /* 0x0E0B2CC8 */

/* Shared Initialized (.data) & Zero-Initialized (.bss) RAM Globals */
extern uint32_t                   g_saadc_tick_cnt;      /* 0x2300F6A8 */
extern nrfx_saadc_channel_t       g_saadc_ch0_cfg;       /* 0x2300F6AC */
extern const p723_rgb_t          *g_profile_colors_ptr;  /* 0x2300F978 */
extern uint32_t                   g_poll_timer_reload;   /* 0x2300F97C */
extern struct p723_sensor_ops       g_sensor_vtable;     /* 0x2300F980 (.data) */
extern uint32_t                   g_surface_cal_state;   /* 0x2300F9CC */
extern struct p723_pwm133_ctx     g_pwm133_ctx;          /* 0x2300F9D0 */
extern uint16_t                   g_batt_adc_cal;        /* 0x230109D8 */
extern uint8_t                    g_bas_batt_level;      /* 0x230109DA */
extern uint8_t                    g_bt_active_id;        /* 0x230109DB */
extern uint8_t                    g_circle_div_y;        /* 0x230109DC */
extern uint8_t                    g_circle_div_x;        /* 0x230109DD */
extern uint8_t                    g_rf_rate_cache;       /* 0x230109DE */
extern uint8_t                    g_is_8k_flag;          /* 0x230109DF */
extern uint8_t                    g_sensor_mode;         /* 0x230109E0 */
extern uint8_t                    g_sensor_mode_b1;      /* 0x230109E1 */
extern uint8_t                    g_usb_hid1_protocol;   /* 0x230109E3 */
extern uint8_t                    g_pm_state;            /* 0x230109E4 */

extern p723_burst_state_t         g_burst_state;         /* 0x230130F0 */
extern struct p723_rf_idle_ctx    g_rf_idle_ctx;         /* 0x23013100 */
extern struct k_work_q            g_app_workq;           /* 0x23013110 */

extern uint32_t                   g_saadc_ch_cnt;        /* 0x23014D88 */
extern uint16_t                  *g_saadc_out_ptr;       /* 0x23014D8C */
extern uint16_t                   g_saadc_results[8];    /* 0x23014D90 */
extern p723_diag_snap_t           g_diag_snap;           /* 0x23014DA0 */
extern uint16_t                   g_btn_live_prev;       /* 0x23014DB4 */
extern uint8_t                    g_btn_live_cur[4];     /* 0x23014DB8 */
extern uint8_t                    g_hid_resp_buf[64];    /* 0x23014DBC */
extern uint32_t                   g_ble_prof_sw_cnt;     /* 0x23014DFC */
extern uint8_t                    g_surf_resp_buf[60];   /* 0x23014E00 */
extern p723_cal_state_t           g_cal_state;           /* 0x23014E3C */
extern p723_stats_t               g_stats;               /* 0x23014E44 */
extern p723_zone_cfg_t            g_zone_cfg;            /* 0x23014E4C */
extern p723_profile_t             g_profiles_ram[P723_NUM_PROFILES]; /* 0x23014E8C */
extern uint8_t                    g_hid_cmd_buf[64];     /* 0x23015118 */
extern atomic_t                   g_hid_cmd_pending;
extern p723_sys_cfg_t             g_sys_cfg;             /* 0x23015158 */
extern uint8_t                    g_bt_bonded_flags[P723_BLE_ID_COUNT];
extern uint8_t                    g_ble_slot_bt_id[P723_BLE_SLOT_COUNT];

extern struct p723_demo_ctx       g_demo_ctx;            /* 0x230180A4 */
extern uint32_t                   g_factory_rst_state;   /* 0x230180B4 */
extern uint32_t                   g_btn_deb_cnt[8];      /* 0x230180B8 */
extern uint32_t                   g_btn_scan_bit;        /* 0x230180D8 */
extern uint32_t                   g_btn_scan_idx;        /* 0x230180DC */
extern uint32_t                   g_btn_scan_step;       /* 0x230180E0 */
extern uint32_t                   g_btn_raw_diff;        /* 0x230180E4 */
extern uint32_t                   g_btn_raw_prev;        /* 0x230180E8 */
extern uint32_t                   g_btn_deb_diff;        /* 0x230180EC */
extern uint32_t                   g_btn_deb_busy;        /* 0x230180F0 */
extern uint32_t                   g_btn_stable_mask;     /* 0x230180F4 */
extern uint32_t                   g_btn_raw_cur;         /* 0x230180F8 */
extern volatile uint32_t          g_optical_isr_done;    /* 0x230180FC */
extern volatile uint8_t           g_optical_state[8];    /* 0x23018100 */
extern uint32_t                   g_wake_evt_flags;      /* 0x23018108 */
extern uint32_t                   g_btn_virtual_mask;    /* 0x2301810C */
extern uint32_t                   g_btn_mask;            /* 0x23018110 */
extern uint32_t                   g_btn_array[8];        /* 0x23018114 */
extern struct p723_mram_meta      g_mram_meta;           /* 0x23018134 */
extern const struct flash_area   *g_mram_fa0_dfu;
extern const struct flash_area   *g_mram_fa1_nvs;        /* 0x23018168 */
extern const struct flash_area   *g_mram_fa2_user;       /* 0x2301816C */
extern struct p723_led_ctx       *g_led_ctx;             /* 0x230181D0 */
extern uint32_t                   g_wheel_rel_cnt;       /* 0x230181D4 */
extern int32_t                    g_wheel_dir_hold;      /* 0x230181D8 */
extern uint32_t                   g_keymap_prev_state[9];/* 0x230181DC */
typedef struct __attribute__((packed)) {
	p723_mouse_pkt8_t hdr;
	uint8_t           ext[64];
} p723_tx_frame_t;

extern p723_tx_frame_t            g_tx_rf_frame;
#define g_tx_mouse_pkt            (g_tx_rf_frame.hdr)
#define g_tx_ext_payload          (g_tx_rf_frame.ext)
extern uint8_t                    g_live_btn_dummy[4];   /* 0x23018240 */
extern uint8_t                    g_usb_kbd_prev[24];    /* 0x23018244 */
extern int32_t                    g_usb_idle_accum;      /* 0x2301825C */
extern int32_t                    g_usb_boot_tick;       /* 0x23018260 */
extern uint32_t                   g_low_rate_accum;      /* 0x23018264 */
extern int32_t                    g_circle_rem_y;        /* 0x23018268 */
extern int32_t                    g_circle_rem_x;        /* 0x2301826C */
extern int32_t                    g_circle_idx;          /* 0x23018270 */
extern int32_t                    g_idle_reload;         /* 0x23018274 */
extern int32_t                    g_idle_div;            /* 0x23018278 */
extern int32_t                    g_idle_cnt;            /* 0x2301827C */
extern uint32_t                   g_usb_tx_stats[3];     /* 0x23018280 */
extern uint32_t                   g_burst_hold_ticks;    /* 0x2301828C */
extern int32_t                    g_poll_rate_idx;       /* 0x23018290 */
extern p723_usb_hid_slot_t        g_usb_hid_q[5];        /* 0x23018294 */
extern int32_t                    g_xy_ring_rd;          /* 0x23018308 */
extern int32_t                    g_xy_ring_wr;          /* 0x2301830C */
extern p723_xy_ring_t             g_xy_ring[16];         /* 0x23018310 */
extern uint8_t                    g_usb_mouse_dirty;     /* 0x23018350 */
extern uint32_t                   g_rapid_fire_intv[3];  /* 0x23018354 */
extern uint32_t                   g_rapid_fire_mode;     /* 0x23018360 */
extern p723_rf_cmd_slot_t         g_rf_cmd_ring[5];      /* 0x23018364 */
extern int32_t                    g_rf_cmd_rd;           /* 0x230184AC */
extern int32_t                    g_rf_cmd_wr;           /* 0x230184B0 */
extern uint32_t                   g_hid_pending;         /* 0x230184B4 */
extern uint8_t                    g_hid_consumer_buf[4]; /* 0x230184B8 */
extern uint8_t                    g_hid_kbd_buf[20];     /* 0x230184BC */
extern uint8_t                    g_usb_boot_pkt[4];     /* 0x230184D0 */
extern p723_mouse_pkt_t           g_usb_mouse_pkt;       /* 0x230184D4 */
extern p723_mouse_pkt8_t          g_live_mouse_pkt;      /* 0x230184E0 */

/* Sensor & Wheel globals (owned by ram_06_sensor_wheel.c / ram_08_spim131.c) */
extern nrfx_spim_t                g_spim131_ctx;
extern uint16_t                   g_sensor_dpi_step;     /* 0x230109D4 */
extern uint32_t                   g_sensor_idle_zero_cnt;
extern uint32_t                   g_sensor_move_wake_cnt;
extern uint32_t                   g_sensor_obs_err_cnt;
extern uint32_t                   g_sensor_cal_div_cnt;
extern uint32_t                   g_sensor_busy_timeout_cnt;
extern uint32_t                   g_dpi_max_step;        /* 0x230184FC */
extern uint32_t                   g_dpi_max_led_step;    /* 0x23018500 */
extern int64_t                    g_dpi_scale_y_q28;
extern int64_t                    g_dpi_scale_x_q28;
extern uint32_t                   g_sensor_sro_cnt;      /* 0x2301850C */
extern struct p723_dpi_accel_cfg  g_dpi_accel_cfg;       /* 0x23018510 */
extern uint32_t                   g_sensor_flags;        /* 0x2301851C */
extern int16_t                    g_sensor_prev_y;       /* 0x23018520 */
extern int16_t                    g_sensor_accum_dy;     /* 0x23018524 */
extern int16_t                    g_sensor_prev_x;       /* 0x23018528 */
extern int16_t                    g_sensor_accum_dx;     /* 0x2301852C */
extern int64_t                    g_dpi_resid_y_q28;
extern int64_t                    g_dpi_resid_x_q28;
extern uint32_t                   g_sensor_mot_cnt;      /* 0x23018538 */
extern uint32_t                   g_sensor_lift_cnt;     /* 0x2301853C */
extern struct p723_motion_burst   g_sensor_burst;        /* 0x23018540 */
extern uint32_t                   g_sensor_active_cnt;   /* 0x23018548 */
extern uint32_t                   g_cpi_cal_target;      /* 0x23018574 */
extern uint8_t                    g_cal_result_regs[4];  /* 0x23018580 */
extern uint8_t                    g_sensor_raw_frame[1296];
extern int32_t                    g_wheel_accum;         /* 0x23018AA8 */
extern int32_t                    g_wheel_delta;         /* 0x23018AAC */
extern uint32_t                   g_wheel_prev_state;    /* 0x23018AB0 */
extern uint8_t                    g_sensor_run_bit;      /* 0x2301D899 */
extern volatile uint8_t           g_sensor_busy;         /* 0x2301D89A */
extern uint8_t                    g_sensor_mot_flag;     /* 0x2301D89B */
extern uint8_t                    g_sensor_suspend;      /* 0x2301D89C */
extern uint8_t                    g_sensor_lift_flag;    /* 0x2301D89D */
extern uint8_t                    g_sensor_async_pending;/* 0x2301D89E */
extern uint8_t                    g_sensor_saved_r40;    /* 0x2301D89F */
extern uint8_t                    g_sensor_cg_hi_active; /* 0x2301D8A0 */
extern uint8_t                    g_sensor_spi_en;       /* 0x2301D8A1 */
extern volatile uint8_t           g_timer132_tick;       /* 0x2301D8A2 */
extern uint8_t                    g_wheel_sub_en;        /* 0x2301D8A5 */
extern uint8_t                    g_wheel_sub_delta;     /* 0x2301D8A6 */

/* RF / Scheduler / PM globals (owned by ram_07_rf_esb_txrx.c / ram_09_threads_sleep.c) */
extern uint32_t                   g_rf_tx_busy;
extern uint32_t                   g_rf_ch_set_idx;
extern uint32_t                   g_rf_fail_limit;
extern uint32_t                   g_rf_fail_cnt;
extern uint32_t                   g_rf_ch_hop_reset;
extern uint32_t                   g_rf_dc_ms;
extern uint32_t                   g_rf_ch_sub_idx;
extern uint32_t                   g_rf_link_timer_ms;
extern uint32_t                   g_rf_sync_wait_cnt;
extern uint32_t                   g_rf_sync_fail_cnt;
extern uint32_t                   g_rf_poll_shift;
extern uint32_t                   g_rf_ch_hop_limit;
extern struct p723_rf_pair_cfg    g_rf_pair_cfg;         /* 0x23018AE0 */
extern uint32_t                   g_btn_scan_div;        /* 0x23018BF0 */
extern uint32_t                   g_poll_rate_shift;     /* 0x23018BF4 */
extern uint32_t                   g_macro_active_slot[3];/* 0x23019C44 */
extern uint32_t                   g_macro_slot_tbl[8][3];/* 0x23019C50 */
extern uint32_t                   g_conn_mode;           /* 0x23019CB0 */
extern atomic_t                   g_sys_flags;           /* 0x23019CB4 */

P723_ALWAYS_INLINE bool p723_sf_test(enum p723_sys_flag_bit bit)
{
	return atomic_test_bit(&g_sys_flags, (int)bit);
}

P723_ALWAYS_INLINE void p723_sf_set(enum p723_sys_flag_bit bit)
{
	atomic_set_bit(&g_sys_flags, (int)bit);
}

P723_ALWAYS_INLINE void p723_sf_clear(enum p723_sys_flag_bit bit)
{
	atomic_clear_bit(&g_sys_flags, (int)bit);
}

P723_ALWAYS_INLINE void p723_sf_assign(enum p723_sys_flag_bit bit, bool val)
{
	if (val) {
		atomic_set_bit(&g_sys_flags, (int)bit);
	} else {
		atomic_clear_bit(&g_sys_flags, (int)bit);
	}
}

P723_ALWAYS_INLINE uint32_t p723_sf_get_raw(void)
{
	return (uint32_t)atomic_get(&g_sys_flags);
}
extern struct p723_dfu_mailbox    g_dfu_mailbox;         /* 0x23019CB8 */
extern uint32_t                   g_ble_unpair_magic;    /* 0x23019CCC */
extern uint32_t                   g_rf_test_flag;        /* 0x23019CD0 */
extern uint16_t                   g_batt_mv;             /* 0x23019CD4 */
extern int32_t                    g_batt_debounce_cnt;   /* 0x23019CD8 */
extern int32_t                    g_batt_poll_div;       /* 0x23019CDC */
extern uint32_t                   g_rf_dc_5s_cnt;        /* 0x23019CE0 */
extern uint32_t                   g_mode_sw_debounce_cnt;/* 0x23019CE4 */
extern struct p723_sleep_ctx      g_sleep_ctx;           /* 0x23019CE8 */
extern int32_t                    g_pm_countdown;        /* 0x23019D00 */
extern uint32_t                   g_pair_timeout_cnt;    /* 0x23019D04 */
extern uint16_t                   g_usb_boot_retry;      /* 0x2301D864 */
extern uint16_t                   g_usb_last_soffn;      /* 0x2301D866 */
extern volatile uint8_t           g_saadc_pending;       /* 0x2301D86A */
extern volatile uint8_t           g_saadc_busy;          /* 0x2301D86B */
extern uint8_t                    g_saadc_disabled;      /* 0x2301D86C */
extern uint8_t                    g_saadc_inited;        /* 0x2301D86D */
extern uint8_t                    g_ble_prof_sw_target;  /* 0x2301D86E */
extern uint8_t                    g_ble_prof_sw_pending; /* 0x2301D86F */
extern uint8_t                    g_deep_sleep_req;      /* 0x2301D870 */
extern uint8_t                    g_aura_sync_en;        /* 0x2301D871 */
extern uint8_t                    g_led_override_flag;   /* 0x2301D872 */
extern uint8_t                    g_ble_link_ready;      /* 0x2301D875 */
extern uint8_t                    g_ble_unpair_flag;     /* 0x2301D877 */
extern uint8_t                    g_ble_slot_idx;        /* 0x2301D87E */
extern uint8_t                    g_ble_mac_rng_mode;    /* 0x2301D87F */
extern uint8_t                    g_chord_rst_released;  /* 0x2301D880 */
extern uint8_t                    g_chord_prof_lock;     /* 0x2301D881 */
extern uint8_t                    g_chord_hold_cnt;      /* 0x2301D882 */
extern uint8_t                    g_pair_hold_cnt;       /* 0x2301D883 */
extern uint8_t                    g_chord_pair_lock;     /* 0x2301D884 */
extern uint8_t                    g_btn_changed_flag;    /* 0x2301D885 */
extern uint8_t                    g_optical_cal_flag;    /* 0x2301D886 */
extern uint8_t                    g_optical_irq_mode;    /* 0x2301D887 */
extern uint8_t                    g_mram_mac_rng_cache;  /* 0x2301D888 */
extern uint8_t                    g_mram_slot_cache;     /* 0x2301D889 */
extern uint8_t                    g_led_wake_flag;       /* 0x2301D88D */
extern const struct device       *g_hfxo_clk_dev;        /* 0x2300FB9C */
extern atomic_t                   g_low_temp_mode;       /* 0x2301A444 */
extern uint8_t                    g_usb_consumer_prev;   /* 0x2301D88E */
extern uint8_t                    g_usb_high_latency;    /* 0x2301D88F */
extern uint8_t                    g_usb_btn_prev;        /* 0x2301D890 */
extern uint8_t                    g_circle_test_en;      /* 0x2301D891 */
extern uint8_t                    g_ble_dpi_notify_val;  /* 0x2301D892 */
extern uint8_t                    g_usb_hid_q_rd;        /* 0x2301D893 */
extern uint8_t                    g_usb_hid_q_wr;        /* 0x2301D894 */
extern uint8_t                    g_fn_layer_active;     /* 0x2301D895 */
extern uint8_t                    g_diag_extra_b;        /* 0x2301D896 */
extern uint8_t                    g_diag_extra_a;        /* 0x2301D897 */
extern uint8_t                    g_rf_cmd_busy;         /* 0x2301D898 */
extern uint8_t                    g_rf_tx_ok_flag;       /* 0x230109E2 */
extern uint8_t                    g_rf_prev_btn;         /* 0x2301D8A7 */
extern uint8_t                    g_rf_idle_paused;      /* 0x2301D8A8 */
extern uint8_t                    g_rf_sleep_flag;       /* 0x2301D8A9 */
extern uint8_t                    g_rf_ka_ack;           /* 0x2301D8AA */
extern uint8_t                    g_rf_sync_locked;      /* 0x2301D8AB */
extern uint8_t                    g_rf_sync_ready;       /* 0x2301D8AC */
extern uint8_t                    g_rf_connected;        /* 0x2301D8AD */
extern uint8_t                    g_rf_sync_tx_pending;  /* 0x2301D8AE */
extern uint8_t                    g_timer022_running;    /* 0x2301D8AF */
extern uint8_t                    g_rf_esb_ready;        /* 0x2301D8B0 */
extern uint8_t                    g_ble_report_ready;    /* 0x2301D8B6 */
extern volatile uint8_t           g_uarte137_tx_busy;    /* 0x2301D8B7 */
extern uint8_t                    g_usb_normal_mode;     /* 0x2301D8B8 */
extern uint8_t                    g_dbg_uart_enabled;    /* 0x2301D8B9 */
extern uint8_t                    g_batt_pct;            /* 0x2301D8BA */
extern uint8_t                    g_batt_warn_pct;       /* 0x2301D8BB */
extern uint8_t                    g_sleep_wake_flag;     /* 0x2301D8BC */
extern uint8_t                    g_sleep_usb_powered;   /* 0x2301D8BD */
extern uint8_t                    g_rf_poll_update_req;  /* 0x2301D8BE */
extern uint8_t                    g_rf_rate_update_req;  /* 0x2301D8BF */
extern uint8_t                    g_sleep_sensor_rest;   /* 0x2301D8C0 */
extern uint8_t                    g_sleep_sensor_reinit; /* 0x2301D8C1 */
extern uint8_t                    g_in_sleep_thread;     /* 0x2301D8C2 */
extern uint8_t                    g_rf_host_sleep_req;   /* 0x2301D8C3 */
extern uint8_t                    g_esb_clk_on;          /* 0x2301D8C4 */
extern uint8_t                    g_rf_on_dumb_charger;
extern volatile uint8_t           g_sleep_btn_wake;
extern volatile uint32_t          g_usb_sof_cnt;

/* Canonical same-address aliases (zero extra RAM, exact single backing symbol) */
#define g_surf_cal_req          g_surface_cal_state
#define g_usb_report_mode       g_usb_hid1_protocol
#define g_usb_ready_flag        g_pm_state
#define g_factory_mode_flag     g_pm_state
#define g_optical_wake_flags    g_wake_evt_flags
#define g_optical_motion_flag   g_btn_virtual_mask
#define g_sensor_max_dpi        g_dpi_max_led_step
#define g_sensor_cal_status     g_sensor_flags
#define g_sensor_cur_y          g_sensor_accum_dy
#define g_sensor_dy             g_sensor_accum_dy
#define g_sensor_cur_x          g_sensor_accum_dx
#define g_sensor_dx             g_sensor_accum_dx
#define g_sensor_motion_cnt     g_sensor_mot_cnt
#define g_sensor_cal_ref        g_cpi_cal_target
#define g_sensor_surf_result    g_cal_result_regs
#define g_debounce_ticks        g_btn_scan_div
#define g_debounce_shift        g_poll_rate_shift
#define g_led_pair_timer        g_pair_timeout_cnt
#define g_dfu_in_progress       g_deep_sleep_req
#define g_rf_keep_fast_flag     g_led_override_flag
#define g_ble_connected         g_ble_link_ready
#define g_ble_pair_blocked      g_ble_unpair_flag
#define g_ble_slot_status       g_ble_mac_rng_mode
#define g_ble_idle_notified     g_ble_dpi_notify_val
#define g_ble_sleep_flag        g_ble_dpi_notify_val
#define g_sensor_id_byte        g_sensor_run_bit
#define g_sensor_motion_flag    g_sensor_mot_flag
#define g_sensor_spi_unlock     g_sensor_suspend
#define g_opt_deb_en            g_sensor_lift_flag
#define g_rf_connected_flag     g_rf_connected
#define g_ble_tx_ready          g_ble_report_ready
#define g_uart_dbg_en           g_dbg_uart_enabled
#define g_opt_deb_bypass        g_in_sleep_thread

/* ============================================================================
 * 4. Zephyr / ARM Arch & SUIT Low-Level Externs
 * ========================================================================== */

extern void z_arm_irq_priority_set(unsigned int irq, unsigned int prio, uint32_t flags);
extern void _arch_isr_direct_pm(void);
extern void z_arm_int_exit(void);
extern void sys_arch_reboot(int type);

/* ============================================================================
 * 5. Cross-Module Function Prototypes (All 19 Application Translation Units)
 * ========================================================================== */

/* --- MRAM: mram_01_main.c / mram_03_demo_mode.c / mram_06_uarte_dbg.c / mram_08_wdt_power.c --- */
void     p723_mark_intentional_reboot(void);
void     p723_mark_boot_healthy(void);
uint32_t batt_read_mv(uint32_t use_cal);
void     batt_update_soc(int32_t tick_inc);
void     demo_boot_check(void);
void     demo_init(void);
uint32_t demo_is_active_mark_tx(void);
void     demo_on_cmd(uint8_t cmd);
void     demo_on_motion(const struct p723_motion_pkt *pkt);
void     demo_tick(void);
int      p723_bt_rand_wrap(void *buf, size_t len);
int      uarte137_tx_start(const nrfx_uarte_t *inst, const uint8_t *buf, uint32_t len);
int      uarte137_init(const nrfx_uarte_t *inst);
void     uarte137_uninit(const nrfx_uarte_t *inst);
void     dbg_uart_init(void);
void     dbg_uart_putc(uint8_t ch);
void     dbg_uart_kick_tx(void);
uint8_t  dbg_uart_read_buf(uint8_t *dst, uint32_t max_len);
void     dbg_uart_poll_tx(void);
void     wdt010_init_2s(void);
void     wdt010_feed(void);
void     batt_load_pct(void);
uint32_t batt_check_3v_cutoff(void);
void     batt_set_low_warn(uint8_t pct);
uint32_t batt_is_charging(void);
uint32_t batt_read_cutoff_flag(void);
void     batt_write_cutoff_flag(uint32_t val);

/* --- MRAM: mram_04_mram_storage.c --- */
uint8_t  mram_is_blank(uint32_t addr, uint16_t len, uint8_t is_nvs);
uint32_t mram_raw_erase(uint32_t addr, uint32_t len);
uint32_t mram_raw_read(uint32_t addr, void *dst, uint32_t len);
uint32_t mram_raw_write(uint32_t addr, const void *src, uint16_t len);
void     mram_open_fa2_user(void);
void     mram_open_fa1_nvs(void);
void     mram_open_fa0_dfu(void);
void     mram_erase_region(uint32_t addr, uint32_t len, uint8_t is_nvs);
uint32_t mram_write_active_slot(const uint8_t *slot);
void     mram_read_active_slot(uint8_t *slot);
uint32_t mram_write_ble_slot_map(uint8_t active_slot, const uint8_t slot_bt_id[P723_BLE_SLOT_COUNT]);
void     mram_read_ble_slot_map(uint8_t *active_slot, uint8_t slot_bt_id[P723_BLE_SLOT_COUNT]);
uint32_t mram_write_mac_rng_mode(const uint8_t *mode);
void     mram_read_mac_rng_mode(uint8_t *mode);
uint32_t mram_write_ble_slot(uint32_t addr, const uint8_t *buf, uint8_t is_nvs);
uint32_t mram_read_ble_slot(uint32_t addr, uint8_t *buf, uint32_t len, uint8_t is_nvs);
void     mram_write_profile_dpi(const uint8_t *prof, const uint8_t *dpi);
void     mram_read_profile_dpi(uint8_t *prof, uint8_t *dpi);
uint32_t mram_write_batt_pct(uint8_t pct);
void     mram_read_batt_pct(uint8_t *pct);
void     mram_write_misc_item(uint8_t item_id, const void *val);
void     mram_read_misc_item(uint8_t item_id, void *val);
void     mram_write_meta_flag(uint8_t flag_id, const uint8_t *val);
void     mram_read_meta_flag(uint8_t flag_id, uint8_t *val);
void     mram_write_profiles_blob(const void *buf);
void     mram_read_profiles_blob(void *buf);
void     mram_write_extra_cfg(const void *buf);
void     mram_read_extra_cfg(void *buf);

/* --- MRAM: mram_02_ble_slots.c --- */
void     ble_adv_ctrl(uint8_t mode);
void     ble_load_active_slot_idx(void);
void     ble_slot_load_mram(void);
void     ble_unpair_and_reset(void);
void     ble_wipe_all_bonds(void);
void     ble_start_cancelable_pair(void);
void     ble_disconnect_wait(void);
void     ble_link_ready_tick(void);
void     ble_backup_tick(void);
void     ble_slot_restore_nvs(void);
void     ble_slot_switch_commit(void);
void     ble_on_adv_timeout(void);
uint8_t *ble_get_slot_mac(uint8_t slot);
uint8_t *ble_get_slot_key1(uint8_t slot);
uint8_t *ble_get_slot_key2(uint8_t slot);
uint8_t  ble_vendor_notify_fff2(const uint8_t *data, uint8_t len);
uint8_t  ble_vendor_notify_fff4(const uint8_t *data, uint8_t len);
uint8_t  ble_bas_periodic_notify(uint8_t level);
uint8_t  ble_hids_send_mouse_report(const uint8_t *buf, uint8_t len);
void     ble_notify_dpi_change(void);
void     ble_send_hid_packet(const uint8_t *pkt, uint8_t len);
void     ble_enable_mac_rng_mode(void);
void     ble_subsystem_init(void);

/* --- MRAM: mram_05_led_pwm.c --- */
void     led_engine_init(void);
void     led_reactive_trigger(void);
void     led_set_pairing_mode(uint8_t mode, uint8_t is_green);
void     led_set_connected_flash(void);
void     led_set_direct_rgb(uint8_t zone, const struct p723_rgb *rgb);
void     led_set_override_mode(uint8_t mode, struct p723_rgb rgb);
void     led_clear_event_active(void);
void     led_set_event_mode(uint8_t mode, struct p723_rgb rgb);
void     led_engine_tick(struct p723_led_ctx *ctx);
void     led_enter_meter_mode(struct p723_rgb rgb);
void     led_set_meter_value(uint32_t val, uint32_t max_val);
void     led_apply_zone_cfg(uint8_t zone, p723_led_cfg_t cfg);
uint8_t  led_is_chg_done(void);
uint8_t  led_get_sync_breathe_step(void);
void     led_set_sync_breathe_step(uint8_t step);
uint8_t  led_get_sync_hue(void);
void     led_set_sync_hue(uint8_t hue);
uint8_t  led_check_wake_allowed(void);
void     led_battery_status_update(void);
void     pwm133_init_rgb(void);
void     pwm133_stop_rgb(void);
void     pwm133_set_rgb(const struct p723_rgb *rgb);
void     led_poll_16ms_div(void);

/* --- MRAM: mram_07_usb_hid.c --- */
int      usb_hid0_send_vendor(const uint8_t *data, uint32_t len);
int      usb_hid1_send_mouse(const uint8_t *data, uint32_t len);
int      usb_hid2_send_kbd(const uint8_t *data, uint32_t len);
void     usb_enter_bootloader(void);
void     usb_usbd_enable(void);
void     usbhs_stack_init(void);
int      usb_remote_wakeup(void);
bool     usb_can_remote_wakeup(void);
void     usb_hid_normal_init(void);
bool     usb_probe_host_present(uint32_t timeout_ms);
void     usb_set_pid(uint16_t pid);
void     usb_usbd_shutdown(void);
uint8_t  usb_get_ch9_state(void);

/* --- MRAM: mram_10_dfu_usb.c --- */
uint8_t *suit_plat_mem_nvm_ptr_get(uintptr_t offset);
void     dfu_usb_init(void);
int      dfu_read_mram_check(void);
void     dfu_thread_spawn(void);
int      dfu_verify_checksum(uint32_t total_size);
int      dfu_verify_checksum_ex(uint32_t total_size, bool allow_blank, bool require_cbor_tag);

/* --- MRAM: mram_09_rf_dtm.c --- */
int      dtm_init_default(void);
uint16_t dtm_tr_process_command(uint16_t cmd);

/* --- RAMFUNC Core: ram_01_adc_battery.c --- */
int      saadc_sample_start(uint8_t nonblocking);
void     saadc_status_check(void);
void     saadc_offset_cal(uint8_t nonblocking);
void     saadc_disable_idle(void);
uint16_t battery_adc_sub_230001a0(uint32_t idx);
uint16_t saadc_read_avg_10_mv(void);
void     saadc_done_cb(nrfx_saadc_evt_t const *p_event);

/* --- RAMFUNC Core: ram_02_profiles_hid.c (profiles) --- */
void     profile_save_cpi_cal(uint8_t poll_idx, uint16_t dpi_step);
void     dpi_cycle_stage(void);
void     profiles_sub_23000404(void);
void     power_saving_zone_check(void);
void     profiles_sub_2300063c(int16_t dx, int16_t dy);
void     profiles_sub_23000680(uint8_t enable, uint8_t notify);
void     profiles_sub_23000748(const uint32_t *btn_arr, const int32_t *wheel, p723_diag_snap_t *out);
uint16_t keymap_lookup(uint8_t layer, uint8_t key_idx);
uint8_t  profiles_sub_23000810(void);
uint16_t profiles_sub_230008a4(void);
void     profiles_sub_230008d8(void);
void     profiles_sub_23000954(void);
void     profiles_sub_23000a90(void);
void     click_counter_inc(uint32_t btn_idx);
void     profiles_sub_23000cf8(const uint32_t *btn_arr, const int32_t *wheel, void *unused);
void     profiles_sub_23003448(uint8_t prof_idx, uint8_t from_btn);
void     profiles_sub_23003520(void);
void     profiles_sub_230035b0(void);
void     profile_apply(uint8_t prof_idx);
void     profiles_sub_23003988(p723_led_cfg_t cfg, uint8_t zone_idx);
void     profile_init_defaults(uint8_t prof_idx, p723_profile_t *prof);
void     zone_mode_apply(p723_profile_t *prof, p723_dpi_xy_t dpi);
void     profiles_sub_23003c50(uint8_t clutch_active);
void     profiles_sub_23003ca0(void);
void     profiles_sub_23003dd4(p723_zone_cfg_t *cfg);
uint32_t profiles_sub_23003e20(void);

/* --- RAMFUNC Core: ram_02_profiles_hid.c (HID dispatch) --- */
void     profiles_sub_23000300(uint8_t status);
void     vendor_notify_dpi_stage(uint8_t stage, uint16_t dpi_x, uint16_t dpi_y);
void     vendor_notify_send(uint8_t cmd, uint8_t sub, uint16_t id, const void *data, uint8_t len);
void     armoury_crate_cmd_dispatch(void);
void     profiles_sub_230037bc(uint8_t val);
void     profiles_sub_23003808(uint8_t val);
void     profiles_sub_23003854(const uint8_t *data, uint32_t len);
void     polling_rate_apply(uint8_t cmd, uint8_t sub, uint16_t param, const void *data, uint8_t len);
void     profiles_sub_23003970(uint16_t err_code);

/* --- RAMFUNC Core: ram_04_buttons_keymap.c --- */
void     buttons_gpio_init(void);
void     buttons_combo_dpi_pair(void);
void     optical_latency_test(uint8_t out_us[2]);
void     buttons_wheel_sub_230047c8(nrfx_gpiote_pin_t pin, nrfx_gpiote_trigger_t trigger, void *ctx);
void     buttons_wheel_sub_230047cc(nrfx_gpiote_pin_t pin, nrfx_gpiote_trigger_t trigger, void *ctx);
void     buttons_wheel_sub_23004810(nrfx_gpiote_pin_t pin, nrfx_gpiote_trigger_t trigger, void *ctx);
void     gpiote130_wakeup_init(void);
uint8_t  buttons_wheel_sub_23004a4c(void);
void     buttons_wheel_sub_23004a58(void);
void     optical_strobe_13us_start(uint8_t sync_delay);
void     optical_cal_flag_set(void);
void     timer130_optical_isr(void);
void     buttons_wheel_sub_23004b64(uint8_t enable);
void     buttons_wheel_sub_23004bd0(void);
void     buttons_wheel_sub_23004c10(void);
void     buttons_scan_debounce(uint32_t deb_ticks, uint32_t step);
void     buttons_wheel_sub_23004fc0(void);
void     buttons_wheel_sub_23005008(void);
void     buttons_wheel_sub_23005038(void);
void     buttons_wheel_sub_23005044(void);
void     buttons_wheel_sub_23005054(void);
int      buttons_wheel_sub_23005184(uint8_t len, const void *data, uint8_t tag);
void     buttons_wheel_sub_230051dc(const p723_mouse_pkt_t *pkt);
void     keymap_hid_dispatch(const uint32_t *btn_arr, const int32_t *wheel, const int32_t *wheel_h,
			     uint8_t reset_all, uint8_t skip_fn);
void     buttons_wheel_sub_230059f8(void);
void     buttons_wheel_sub_23005b24(uint32_t dt);
void     buttons_wheel_sub_23005b98(void);
void     buttons_wheel_sub_23005bd8(uint32_t btn_idx, uint32_t interval);
void     macro_playback(int32_t dt);
void     buttons_wheel_sub_23005e20(uint32_t ticks);

/* --- RAMFUNC Core: ram_03_utils_crc_log.c / ram_05_mode_switch.c --- */
uint32_t main_sub_23003e34(void);
uint32_t main_sub_23003e48(void);
uint16_t crc16_calc(uint8_t slot_idx, const void *buf, uint32_t len);
void     main_sub_23003e84(uint8_t val);
void     main_sub_23003eb8(uint8_t ch);
void     main_sub_23003ebc(uint32_t val);
void     main_sub_23003f5c(const char *s);
void     main_sub_23003f7c(uint16_t val);
void     enter_bootloader_magic(void);
void     idle_state_handler(void);
void     zone_mode_toggle(void);
uint8_t  mode_switch_sub_23005fd0(uint8_t *dst);
void     mode_switch_sub_23006014(void);
int      mode_switch_sub_230062f0(uint8_t len, const void *data, uint8_t cmd_tag);
void     mode_switch_sub_230063e4(void);
void     mode_switch_sub_230063f8(int32_t timeout);
void     mode_switch_sub_23006464(int32_t enable);
void     mode_switch_sub_23006478(uint32_t rate_div);

/* --- RAMFUNC Sensor & SPIM131: ram_06_sensor_wheel.c / ram_08_spim131.c --- */
P723_NOINLINE void     sensor_drain_async_burst(void);
P723_NOINLINE void     sensor_write_reg(uint8_t reg, uint8_t val);
P723_NOINLINE void     sensor_spi_pwr_ctrl(uint32_t enable);
P723_NOINLINE void     sensor_motion_burst(void *rx_buf, uint32_t len);
P723_NOINLINE int32_t  sensor_accel_scale(int32_t delta, uint32_t hi_lvl, uint32_t lo_lvl);
P723_NOINLINE void     sensor_poll_scale_xy(void);
P723_NOINLINE void     sensor_frame_capture(uint32_t force_wake);
P723_NOINLINE uint8_t  sensor_read_reg(uint8_t reg);
P723_NOINLINE void     sensor_poll_raw_burst(void);
P723_NOINLINE uint8_t  sensor_read_reg_banked(uint16_t bank_reg);
P723_NOINLINE void     sensor_write_reg_table(const uint8_t *tbl, uint32_t pairs);
P723_NOINLINE void     sensor_write_reg_banked(uint16_t bank_reg, uint8_t val);
P723_NOINLINE void     sensor_init_alt_202w(void);
P723_NOINLINE void     sensor_init_normal_199w(void);
P723_NOINLINE void     sensor_set_angle_snap(uint32_t enable);
P723_NOINLINE void     sensor_set_mode_cg(void);
P723_NOINLINE void     sensor_shutdown(void);
P723_NOINLINE void     sensor_soft_reset(void);
P723_NOINLINE void     sensor_set_mode_hp(uint32_t force);
P723_NOINLINE void     sensor_surface_cal_start(void);
P723_NOINLINE void     sensor_set_mode_lp(void);
P723_NOINLINE void     sensor_set_mode_office(void);
P723_NOINLINE void     sensor_raw_frame_grab(void);
P723_NOINLINE void     sensor_raw_frame_read(uint32_t off, uint32_t len, void *dst);
P723_NOINLINE void     sensor_set_rest_disable(uint32_t enable, uint32_t timing_mode);
P723_NOINLINE void     sensor_set_rest_timings(uint32_t slow_mode);
P723_NOINLINE void     sensor_set_lod(uint32_t lod_mode);
P723_NOINLINE void     sensor_set_angle_tune(uint8_t angle);
P723_NOINLINE void     sensor_set_dpi_xy(uint32_t dpi_x_idx, uint32_t dpi_y_idx);
P723_NOINLINE void     sensor_set_motion_sync(uint32_t enable);
P723_NOINLINE void     sensor_set_ripple_ctrl(uint32_t enable);
P723_NOINLINE void     sensor_apply_surface_cal(uint32_t enable, uint8_t r7b, uint8_t r7c, uint8_t r7d);
void                   timer132_direct_isr(void);
P723_NOINLINE uint32_t sensor_load_cpi_cal(uint32_t axis);
P723_NOINLINE void     timer132_wait_1ms(void);
P723_NOINLINE int32_t  wheel_count_get(void);
P723_NOINLINE void     wheel_gpio_init(void);
P723_NOINLINE void     wheel_count_reset(void);
P723_NOINLINE void     wheel_quadrature_poll(void);
P723_NOINLINE void     rf_flush_if_idle(void);
P723_NOINLINE int      rf_pair_cfg_erase(void);
P723_NOINLINE int      rf_pair_cfg_read(void *buf, uint32_t len);
P723_NOINLINE int      rf_pair_cfg_write(void *buf, uint32_t len);
P723_NOINLINE uint8_t  spim131_is_busy(const nrfx_spim_t *inst);
P723_NOINLINE uint8_t  spim131_xfer_rx_active(const nrfx_spim_t *inst);
P723_NOINLINE void     spim131_uninit(void);
P723_NOINLINE void     spim131_xfer_rx(void);
P723_NOINLINE void     spim131_init_8mhz(void);
P723_NOINLINE int      spim131_tx_rx_sync(const nrfx_spim_t *inst, const void *tx_buf,
					  void *rx_buf, uint32_t rx_len);
P723_NOINLINE int      spim131_tx_rx_async(const nrfx_spim_t *inst, const void *tx_buf,
					   void *rx_buf, uint32_t rx_len);
P723_NOINLINE int      spim131_tx_sync(const nrfx_spim_t *inst, const void *tx_buf, uint32_t tx_len);

/* --- RAMFUNC 8K RF / Scheduler / PM: ram_07_rf_esb_txrx.c / ram_09_threads_sleep.c --- */
P723_NOINLINE void     timer022_rf_sync_init(void);
P723_NOINLINE void     timer022_rf_sync_start(uint32_t cc_us);
P723_NOINLINE void     timer022_rf_sync_stop(void);
P723_NOINLINE int      rf_24g_encode_tx(const struct p723_rf_input_pkt *pkt, uint8_t pkt_len, uint32_t trigger_sync);
P723_NOINLINE void     rf_24g_idle_timer_tick(void);
P723_NOINLINE void     rf_24g_esb_event_cb(const struct esb_evt *event);
P723_NOINLINE int      rf_24g_esb_init(void);
P723_NOINLINE void     rf_24g_clear_idle_flag(void);
P723_NOINLINE void     rf_24g_reset_idle_state(void);
void                   timer022_direct_isr(void);
P723_NOINLINE int      rf_24g_set_chan_addr(uint32_t reload_mram);
P723_NOINLINE int      rf_24g_send_in_cmd(uint8_t cmd);
void                   thread_charge_monitor(void *p1, void *p2, void *p3);
P723_NOINLINE void     charge_monitor_thread_start(void);
void                   charge_timer_cb(struct k_timer *timer);
P723_NOINLINE void     sleep_mgr_enter(uint32_t period_ms);
P723_NOINLINE void     sleep_mgr_exit(void);
P723_NOINLINE void     sleep_request_esb_clk_release(void);
P723_NOINLINE void     app_threads_start(void);
P723_NOINLINE void     polling_timer_apply_current_rate(void);
void                   thread_8k_polling(void *p1, void *p2, void *p3);
void                   poll_timer_cb(struct k_timer *timer);
P723_NOINLINE void     polling_timer_update_if_active(uint32_t rate_div);
P723_NOINLINE void     polling_timer_set_rate(uint32_t rate_div);
P723_NOINLINE void     sleep_timer_set_100ms(void);
P723_NOINLINE void     sleep_timer_set_1ms(void);
void                   thread_sleep_mgr(void *p1, void *p2, void *p3);
void                   sleep_timer_cb(struct k_timer *timer);
void                   temp_monitor_work_cb(struct k_work *work);
P723_NOINLINE void     bt_slots_wipe_all(void);
P723_NOINLINE void     rf_rate_update_poll(void);
P723_NOINLINE void     system_enter_sleep(void);
P723_NOINLINE void     system_exit_sleep(void);
P723_NOINLINE void     mode_sw_pullup_opt(void);
P723_NOINLINE int      suit_get_sdfw_version(uint32_t *out_ver);
P723_NOINLINE void     mode_switch_poll(void);
P723_NOINLINE void     delay_ms_busy(uint16_t ms);
P723_NOINLINE void     delay_us_busy(uint32_t us);
P723_NOINLINE void     sys_reboot_cold(void);
P723_NOINLINE void     pm_wake_host(uint8_t conn_mode);
P723_NOINLINE void     pm_notify_resume(uint8_t conn_mode);
P723_NOINLINE void     pm_notify_suspend(uint8_t conn_mode);
P723_NOINLINE void     dpi_step_adjust(int16_t delta);
P723_NOINLINE void     pair_timeout_start(void);
P723_NOINLINE void     pair_timeout_poll(void);
P723_NOINLINE void     pm_init_state(void);
P723_NOINLINE uint16_t checksum16_sum(const uint8_t *buf, uint32_t len);
P723_NOINLINE uint8_t  checksum8_sum(const uint8_t *buf, uint32_t len);
P723_NOINLINE void     temp_nrfs_monitor(void);
P723_NOINLINE int      esb_clock_req(void);
P723_NOINLINE void     esb_clock_release(void);

/* --- Scheduler, Wheel FSM, RF Micro-Nap & Battery Gauge Interfaces --- */
#define P723_LED_EV_BATT_GAUGE  15U

extern volatile uint32_t g_poll_step_8k;
extern volatile uint8_t  g_rf_micronap_active;
extern volatile uint8_t  g_rf_stage1_acked;
extern volatile uint8_t  g_btn_edge_ble_flush;

P723_NOINLINE void     wheel_fsm_resync(void);
P723_NOINLINE void     wheel_quadrature_step_isr(void);
void                   wheel_gpiote_ble_ctrl(uint8_t enable);
void                   motion_gpiote_micronap_ctrl(uint8_t enable);
void                   polling_micronap_wake_isr(void);
P723_NOINLINE void     rf_24g_idle_timer_tick_ms(uint32_t dt_ms);
uint8_t                ble_hids_can_flush_click(void);
uint8_t                ble_is_fff4_notify_en(void);
void                   led_trigger_batt_gauge(void);
void                   led_idle_dim_notify_activity(void);

#ifdef __cplusplus
}
#endif

#endif /* P723_UNIFIED_H_ */
