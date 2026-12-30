/*
 * ASUS ROG Harpe II Ace (P723) — Nordic nRF54H20 (cpurad)
 * TU ram_06: AimPoint Pro Optical Sensor (PID 0x53), Quadrature Wheel & RF Pair Storage
 * (0x230065E0..0x23008D64, 42 functions)
 */

#include <string.h>
#include "p723_unified.h"

/* ============================================================================
 * Sensor Mode Register Tables (.data1 @ 0x2300E7D4..0x2300EC00)
 * ============================================================================ */

static const int8_t g_accel_tbl_hi[10] = {
	16, 17, 19, 20, 22, 24, 25, 27, 28, 30
};

static const int8_t g_accel_tbl_lo[10] = {
	16, 15, 14, 13, 12, 12, 11, 10, 9, 8
};

/* ============================================================================
 * Sensor, Wheel & SPIM133 RAM State Globals
 * ============================================================================ */

/* Placed in .data (LIFO -> g_sensor_vtable @ 0x2300F980, g_surface_cal_state @ 0x2300F9CC) */
uint32_t g_surface_cal_state = 1U;              /* 0x2300F9CC */
struct p723_sensor_ops g_sensor_vtable = {
	.init_normal      = sensor_init_normal_199w,
	.init_alt         = sensor_init_alt_202w,
	.raw_frame_grab   = sensor_raw_frame_grab,
	.raw_frame_read   = sensor_raw_frame_read,
	.set_motion_sync  = sensor_set_motion_sync,
	.shutdown         = sensor_shutdown,
	.soft_reset       = sensor_soft_reset,
	.set_rest_disable = sensor_set_rest_disable,
	.set_angle_snap   = sensor_set_angle_snap,
	.set_angle_tune   = sensor_set_angle_tune,
	.set_dpi_xy       = sensor_set_dpi_xy,
	.apply_surface_cal = sensor_apply_surface_cal,
	.set_lod          = sensor_set_lod,
	.set_ripple_ctrl  = sensor_set_ripple_ctrl,
	.surface_cal_step = sensor_surface_cal_start,
	.set_mode_hp      = sensor_set_mode_hp,
	.set_mode_cg      = sensor_set_mode_cg,
	.set_mode_lp      = sensor_set_mode_lp,
	.set_mode_office  = sensor_set_mode_office,
};

uint16_t g_sensor_dpi_step = 0x0063U;           /* 0x230109D4 */
uint8_t  g_sensor_mode_b1 = 1U;                 /* 0x230109E1 */
uint8_t  g_sensor_mode = P723_SENSOR_MODE_OFF;  /* 0x230109E0 */

/* Zero-initialized (.bss) sensor state (LIFO order -> 0x230184E8..0x23018A94) */
uint8_t  g_sensor_raw_frame[1296];              /* 0x23018584 */
uint8_t  g_cal_result_regs[4];                  /* 0x23018580 */
static uint32_t g_cpi_cal_x;                    /* 0x2301857C */
static uint32_t g_cpi_cal_y;                    /* 0x23018578 */
uint32_t g_cpi_cal_target;                      /* 0x23018574 */
static uint32_t g_cpi_native_max;               /* 0x23018570 */
static uint32_t g_cpi_cal_max;                  /* 0x2301856C */
static uint32_t g_cpi_cal_min;                  /* 0x23018568 */
static uint32_t g_cpi_default_x;                /* 0x23018564 */
static uint32_t g_cpi_default_y;                /* 0x23018560 */
static uint32_t g_sensor_init_retries;          /* 0x2301855C */
static uint8_t  g_cal_saved_dpi_x[2];           /* 0x23018558 */
static uint8_t  g_cal_saved_dpi_y[2];           /* 0x23018554 */
static int16_t __aligned(4) g_cal_dist_x;       /* 0x23018550 */
static int16_t __aligned(4) g_cal_dist_y;       /* 0x2301854C */
uint32_t g_sensor_active_cnt;                   /* 0x23018548 */
struct p723_motion_burst g_sensor_burst;        /* 0x23018540 */
uint32_t g_sensor_lift_cnt;                     /* 0x2301853C */
uint32_t g_sensor_mot_cnt;                      /* 0x23018538 */
float    g_dpi_resid_x;                         /* 0x23018534 */
float    g_dpi_resid_y;                         /* 0x23018530 */
int16_t  __aligned(4) g_sensor_accum_dx;        /* 0x2301852C */
int16_t  __aligned(4) g_sensor_prev_x;          /* 0x23018528 */
int16_t  __aligned(4) g_sensor_accum_dy;        /* 0x23018524 */
int16_t  __aligned(4) g_sensor_prev_y;          /* 0x23018520 */
uint32_t g_sensor_flags;                        /* 0x2301851C */
struct p723_dpi_accel_cfg g_dpi_accel_cfg;      /* 0x23018510 */
uint32_t g_sensor_sro_cnt;                      /* 0x2301850C */
float    g_dpi_scale_x;                         /* 0x23018508 */
float    g_dpi_scale_y;                         /* 0x23018504 */
uint32_t g_dpi_max_led_step;                    /* 0x23018500 */
uint32_t g_dpi_max_step;                        /* 0x230184FC */
uint32_t g_sensor_busy_timeout_cnt;             /* 0x230184F8 */
uint32_t g_sensor_cal_div_cnt;                  /* 0x230184F4 */
uint32_t g_sensor_obs_err_cnt;                  /* 0x230184F0 */
uint32_t g_sensor_move_wake_cnt;                /* 0x230184EC */
uint32_t g_sensor_idle_zero_cnt;                /* 0x230184E8 */

/* 2-byte aligned (.bss, LIFO -> 0x2301D85C..0x2301D860) */
static uint16_t g_cal_retry_cnt;                /* 0x2301D85E */
static uint16_t g_cal_step_ticks;               /* 0x2301D85C */

/* 1-byte aligned (.bss, LIFO -> 0x2301D899..0x2301D8A3) */
volatile uint8_t g_timer132_tick;               /* 0x2301D8A2 */
uint8_t  g_sensor_spi_en;                       /* 0x2301D8A1 */
uint8_t  g_sensor_cg_hi_active;                 /* 0x2301D8A0 */
uint8_t  g_sensor_saved_r40;                    /* 0x2301D89F */
uint8_t  g_sensor_async_pending;                /* 0x2301D89E */
uint8_t  g_sensor_lift_flag;                    /* 0x2301D89D */
uint8_t  g_sensor_suspend;                      /* 0x2301D89C */
uint8_t  g_sensor_mot_flag;                     /* 0x2301D89B */
volatile uint8_t g_sensor_busy;                 /* 0x2301D89A */
uint8_t  g_sensor_run_bit;                      /* 0x2301D899 */

/* ============================================================================
 * Internal Static Helpers (inlined into init / mode / rest functions)
 * ============================================================================ */

typedef struct __attribute__((may_alias)) {
	uint32_t ready      : 1;
	uint32_t cal_active : 1;
	uint32_t cal_pass   : 1;
	uint32_t cal_fail   : 1;
	uint32_t pid53      : 1;
	uint32_t rsv        : 27;
} sensor_flags_bits_t;

#define SFLAGS ((sensor_flags_bits_t *)&g_sensor_flags)
#define SFLAGS_VB ((volatile sensor_flags_bits_t *)&g_sensor_flags)
#define SFLAGS_V (*(volatile uint32_t *)&g_sensor_flags)

extern int p723_checksum16_sum_i(const uint8_t *buf, uint32_t len) __asm__("checksum16_sum");

static inline void sensor_disable_rest_mode(void)
{
	if (g_sensor_busy) {
		return;
	}
	g_sensor_busy = 1U;
	sensor_spi_pwr_ctrl(1U);
	sensor_write_reg(0x7FU, 0x00U);
	uint8_t r40 = sensor_read_reg(0x40U);
	sensor_write_reg(0x40U, (uint8_t)(r40 | 0x80U));
	sensor_spi_pwr_ctrl(0U);
	g_sensor_busy = 0U;
}

static inline void sensor_enable_rest_mode(void)
{
	if (g_sensor_busy) {
		return;
	}
	g_sensor_busy = 1U;
	sensor_spi_pwr_ctrl(1U);
	sensor_write_reg(0x7FU, 0x00U);
	uint8_t r40 = sensor_read_reg(0x40U);
	sensor_write_reg(0x40U, (uint8_t)(r40 & 0x7FU));
	sensor_spi_pwr_ctrl(0U);
	g_sensor_busy = 0U;
}

/* Complete 189-step PixArt AimPoint Pro (PID 0x53) banked init sequence */
P723_ALWAYS_INLINE void sensor_load_pid53_init_regs(void)
{
	sensor_write_reg(0x7FU, 0x07U);
	sensor_write_reg(0x40U, 0x41U);
	sensor_write_reg(0x41U, 0x0FU);
	sensor_write_reg(0x42U, 0x28U);
	sensor_write_reg(0x43U, 0x00U);
	sensor_write_reg(0x4AU, 0x08U);
	sensor_write_reg(0x51U, 0x16U);
	sensor_write_reg(0x53U, 0x04U);
	sensor_write_reg(0x7FU, 0x00U);
	delay_ms_busy(1U);

	sensor_write_reg(0x7FU, 0x0EU);
	sensor_write_reg(0x55U, 0xFCU);
	sensor_write_reg(0x56U, 0xFFU);

	sensor_write_reg(0x7FU, 0x01U);
	sensor_write_reg(0x43U, 0xF8U);
	sensor_write_reg(0x55U, 0x28U);
	sensor_write_reg(0x57U, 0x1AU);
	sensor_write_reg(0x5AU, 0x20U);
	sensor_write_reg(0x5BU, 0x0CU);

	sensor_write_reg(0x7FU, 0x05U);
	sensor_write_reg(0x46U, 0x1BU);
	sensor_write_reg(0x5FU, 0x90U);
	sensor_write_reg(0x61U, 0x31U);
	sensor_write_reg(0x6DU, 0xB8U);
	sensor_write_reg(0x6EU, 0xCFU);

	sensor_write_reg(0x7FU, 0x06U);
	sensor_write_reg(0x6BU, 0x20U);
	sensor_write_reg(0x6DU, 0x8FU);
	sensor_write_reg(0x44U, 0x23U);
	sensor_write_reg(0x46U, 0xB9U);
	sensor_write_reg(0x53U, 0x03U);
	sensor_write_reg(0x61U, 0x00U);
	sensor_write_reg(0x63U, 0x00U);

	sensor_write_reg(0x7FU, 0x08U);
	sensor_write_reg(0x63U, 0x08U);
	sensor_write_reg(0x6DU, 0x68U);
	sensor_write_reg(0x75U, 0x2CU);
	sensor_write_reg(0x79U, 0xC8U);
	sensor_write_reg(0x7AU, 0x10U);
	sensor_write_reg(0x7CU, 0x34U);

	sensor_write_reg(0x7FU, 0x09U);
	sensor_write_reg(0x73U, 0x0CU);

	sensor_write_reg(0x7FU, 0x0AU);
	sensor_write_reg(0x48U, 0x80U);
	sensor_write_reg(0x50U, 0x25U);
	sensor_write_reg(0x52U, 0x40U);
	sensor_write_reg(0x53U, 0x1FU);
	sensor_write_reg(0x56U, 0x90U);
	sensor_write_reg(0x57U, 0x01U);
	sensor_write_reg(0x4FU, 0xD0U);
	sensor_write_reg(0x59U, 0x3FU);

	sensor_write_reg(0x7FU, 0x0CU);
	sensor_write_reg(0x4EU, 0x0AU);
	sensor_write_reg(0x48U, 0x0AU);
	sensor_write_reg(0x42U, 0x00U);
	sensor_write_reg(0x4CU, 0x4FU);
	sensor_write_reg(0x54U, 0x1AU);
	sensor_write_reg(0x61U, 0x18U);
	sensor_write_reg(0x62U, 0x18U);

	sensor_write_reg(0x7FU, 0x0DU);
	sensor_write_reg(0x50U, 0x66U);
	sensor_write_reg(0x5AU, 0x47U);
	sensor_write_reg(0x5BU, 0x66U);
	sensor_write_reg(0x5CU, 0xCBU);
	sensor_write_reg(0x5DU, 0x6CU);
	sensor_write_reg(0x71U, 0xDCU);
	sensor_write_reg(0x70U, 0x07U);
	sensor_write_reg(0x73U, 0x16U);
	sensor_write_reg(0x72U, 0x08U);
	sensor_write_reg(0x75U, 0xDCU);
	sensor_write_reg(0x74U, 0x07U);
	sensor_write_reg(0x77U, 0x16U);
	sensor_write_reg(0x76U, 0x08U);

	sensor_write_reg(0x7FU, 0x10U);
	sensor_write_reg(0x42U, 0x1CU);
	sensor_write_reg(0x43U, 0xD0U);
	sensor_write_reg(0x45U, 0x11U);
	sensor_write_reg(0x46U, 0x20U);
	sensor_write_reg(0x48U, 0x0AU);
	sensor_write_reg(0x49U, 0x0FU);
	sensor_write_reg(0x4BU, 0x09U);
	sensor_write_reg(0x4CU, 0xC4U);

	sensor_write_reg(0x7FU, 0x14U);
	sensor_write_reg(0x43U, 0x73U);
	sensor_write_reg(0x52U, 0x19U);
	sensor_write_reg(0x62U, 0x14U);
	sensor_write_reg(0x63U, 0x04U);
	sensor_write_reg(0x65U, 0x81U);
	sensor_write_reg(0x53U, 0x50U);
	sensor_write_reg(0x54U, 0xD8U);

	sensor_write_reg(0x7FU, 0x15U);
	sensor_write_reg(0x41U, 0xA2U);
	sensor_write_reg(0x4CU, 0x04U);
	sensor_write_reg(0x56U, 0x28U);
	sensor_write_reg(0x6FU, 0x28U);
	sensor_write_reg(0x70U, 0x04U);
	sensor_write_reg(0x71U, 0x04U);
	sensor_write_reg(0x77U, 0x02U);
	sensor_write_reg(0x7DU, 0x10U);
	sensor_write_reg(0x45U, 0xF4U);
	sensor_write_reg(0x47U, 0x44U);
	sensor_write_reg(0x4BU, 0x12U);

	sensor_write_reg(0x7FU, 0x16U);
	sensor_write_reg(0x57U, 0x43U);
	sensor_write_reg(0x58U, 0x43U);
	sensor_write_reg(0x59U, 0x43U);
	sensor_write_reg(0x5AU, 0x43U);
	sensor_write_reg(0x5DU, 0x32U);
	sensor_write_reg(0x5EU, 0x32U);
	sensor_write_reg(0x69U, 0x1EU);
	sensor_write_reg(0x6AU, 0x22U);
	sensor_write_reg(0x6BU, 0x22U);
	sensor_write_reg(0x6CU, 0x22U);
	sensor_write_reg(0x6DU, 0x22U);
	sensor_write_reg(0x6EU, 0x18U);
	sensor_write_reg(0x6FU, 0x18U);
	sensor_write_reg(0x70U, 0x18U);
	sensor_write_reg(0x71U, 0x18U);
	sensor_write_reg(0x73U, 0x00U);
	sensor_write_reg(0x74U, 0xDAU);
	sensor_write_reg(0x75U, 0xBEU);
	sensor_write_reg(0x78U, 0x0EU);

	sensor_write_reg(0x7FU, 0x18U);
	sensor_write_reg(0x41U, 0x02U);
	sensor_write_reg(0x43U, 0x80U);
	sensor_write_reg(0x44U, 0x1FU);
	sensor_write_reg(0x45U, 0x01U);
	sensor_write_reg(0x46U, 0x82U);
	sensor_write_reg(0x48U, 0x65U);
	sensor_write_reg(0x4BU, 0x00U);
	sensor_write_reg(0x4CU, 0x2CU);
	sensor_write_reg(0x4DU, 0x38U);
	sensor_write_reg(0x4EU, 0x32U);
	sensor_write_reg(0x4FU, 0x7FU);
	sensor_write_reg(0x50U, 0x34U);
	sensor_write_reg(0x51U, 0x54U);
	sensor_write_reg(0x52U, 0x38U);
	sensor_write_reg(0x54U, 0x02U);
	sensor_write_reg(0x5BU, 0x1EU);
	sensor_write_reg(0x5CU, 0x60U);
	sensor_write_reg(0x5DU, 0x06U);
	sensor_write_reg(0x5EU, 0x02U);
	sensor_write_reg(0x5FU, 0x48U);
	sensor_write_reg(0x60U, 0x44U);
	sensor_write_reg(0x61U, 0x1CU);
	sensor_write_reg(0x62U, 0x60U);
	sensor_write_reg(0x63U, 0xFFU);
	sensor_write_reg(0x64U, 0x00U);
	sensor_write_reg(0x65U, 0x75U);
	sensor_write_reg(0x67U, 0x4CU);
	sensor_write_reg(0x69U, 0x85U);
	sensor_write_reg(0x6BU, 0x60U);
	sensor_write_reg(0x6DU, 0xF5U);
	sensor_write_reg(0x6EU, 0x06U);
	sensor_write_reg(0x6FU, 0x06U);
	sensor_write_reg(0x70U, 0x22U);
	sensor_write_reg(0x71U, 0xF2U);
	sensor_write_reg(0x72U, 0xF6U);
	sensor_write_reg(0x76U, 0x00U);
	sensor_write_reg(0x77U, 0x32U);
	sensor_write_reg(0x78U, 0x88U);
	sensor_write_reg(0x79U, 0xCCU);
	sensor_write_reg(0x7AU, 0x00U);
	sensor_write_reg(0x7EU, 0xB0U);

	sensor_write_reg(0x7FU, 0x19U);
	sensor_write_reg(0x40U, 0x43U);
	sensor_write_reg(0x41U, 0x32U);
	sensor_write_reg(0x44U, 0x32U);
	sensor_write_reg(0x46U, 0xE6U);
	sensor_write_reg(0x4BU, 0x01U);
	sensor_write_reg(0x4CU, 0x01U);
	sensor_write_reg(0x52U, 0x15U);
	sensor_write_reg(0x53U, 0x12U);
	sensor_write_reg(0x54U, 0x23U);
	sensor_write_reg(0x56U, 0x78U);
	sensor_write_reg(0x5FU, 0x7FU);
	sensor_write_reg(0x6EU, 0x8FU);

	sensor_write_reg(0x7FU, 0x00U);
	sensor_write_reg(0x5BU, 0x40U);
	sensor_write_reg(0x47U, 0x01U);
	sensor_write_reg(0x57U, 0x20U);
	sensor_write_reg(0x64U, 0x08U);
	sensor_write_reg(0x65U, 0x07U);
	sensor_write_reg(0x7FU, 0x07U);
	sensor_write_reg(0x40U, 0x40U);
	sensor_write_reg(0x7FU, 0x00U);
	sensor_write_reg(0x40U, 0x80U);
	sensor_write_reg(0x55U, 0x02U);
	sensor_write_reg(0x23U, 0x70U);
}

/* ============================================================================
 * Optical Sensor Core Functions (0x230065E0..0x23008C28)
 * ============================================================================ */

/* 0x230065E0 */
void sensor_write_reg(uint8_t reg, uint8_t val)
{
	g_spim131_tx[0] = (uint8_t)(reg | 0x80U);
	g_spim131_tx[1] = val;
	P723_GPIO2->OUTCLR = P723_P2_CS_BIT;
	spim131_tx_sync(&g_spim131_ctx, g_spim131_tx, 2U);
	P723_GPIO2->OUTSET = P723_P2_CS_BIT;
}

/* 0x23006610 */
void sensor_spi_pwr_ctrl(uint32_t enable)
{
	if (enable != 0U) {
		if (g_sensor_spi_en == 0U) {
			spim131_init_8mhz();
		}
	} else {
		if (g_sensor_spi_en == 0U) {
			spim131_uninit();
		}
	}
}

/* 0x2300662C */
void sensor_motion_burst(void *rx_buf, uint32_t len)
{
	g_spim131_tx[0] = 0x16U;
	P723_GPIO2->OUTCLR = P723_P2_CS_BIT;
	spim131_tx_rx_sync(&g_spim131_ctx, g_spim131_tx, rx_buf, len);
	P723_GPIO2->OUTSET = P723_P2_CS_BIT;
}

/* 0x23006658 */
int32_t sensor_accel_scale(int32_t delta, uint32_t hi_lvl, uint32_t lo_lvl)
{
	uint32_t poll_hz;
	uint32_t is_8k = main_sub_23003e34();
	int32_t abs_d = (delta < 0) ? -delta : delta;
	uint16_t abs_u16 = (uint16_t)abs_d;

	if (is_8k != 0U) {
		poll_hz = 8000U;
	} else {
		uint32_t div = (profiles_sub_23000810() >> 1) & 0xFFU;
		poll_hz = 4000U / div;
	}

	uint32_t ref = (400U * (uint32_t)g_dpi_accel_cfg.active_dpi) / poll_hz;
	uint16_t lo_thr = (uint16_t)(ref / 3U);

	if (abs_u16 < lo_thr) {
		int16_t step = (int16_t)(ref / (lo_lvl + 1U));
		uint32_t idx = (uint8_t)(abs_d / (int32_t)step);
		if (idx > lo_lvl) {
			idx = lo_lvl;
		}
		int8_t v = ((const int8_t * volatile)g_accel_tbl_lo)[(uint8_t)(lo_lvl - idx)];
		return delta * (int32_t)v;
	}

	uint32_t hi_thr32 = (ref * 2U) / 3U;
	uint16_t hi_thr = (uint16_t)hi_thr32;
	if (__builtin_expect_with_probability(abs_u16 > hi_thr, 1, 0.5)) {
		int16_t step = (int16_t)((ref - hi_thr) / (hi_lvl + 1U));
		uint32_t idx = (uint8_t)((abs_d - (int32_t)hi_thr) / (int32_t)step);
		if (idx >= hi_lvl) {
			idx = hi_lvl;
		}
		return delta * (int32_t)g_accel_tbl_hi[idx];
	}

	return delta;
}

/* 0x23006720 */
void sensor_poll_scale_xy(void)
{
	if ((SFLAGS_V & P723_SFLAG_READY) == 0U ||
	    g_sensor_suspend != 0U || g_sensor_busy != 0U) {
		return;
	}

	if ((SFLAGS_V & P723_SFLAG_CAL_ACTIVE) != 0U) {
		int32_t cnt = (int32_t)g_sensor_cal_div_cnt + 1;
		int32_t lim = 8 >> (int32_t)g_poll_rate_shift;
		*(volatile uint32_t *)&g_sensor_cal_div_cnt = (uint32_t)cnt;
		if (cnt >= lim) {
			g_sensor_cal_div_cnt = 0U;
			g_sensor_vtable.surface_cal_step();
		}
		return;
	}

	if (g_sensor_active_cnt == 0U || g_sensor_async_pending == 0U) {
		return;
	}

	while (spim131_is_busy(&g_spim131_ctx) != 0U) {
		if (spim131_xfer_rx_active(&g_spim131_ctx) != 0U) {
			break;
		}
		if (g_spim131_ctx.p_reg->EVENTS_END != 0U) {
			spim131_xfer_rx();
		}
	}

	g_sensor_async_pending = 0U;
	g_sensor_run_bit = (g_sensor_burst.motion >> 2) & 1U;

	if ((g_sensor_burst.motion & 0x08U) != 0U) {
		g_sensor_lift_flag = 1U;
		g_sensor_lift_cnt = (uint32_t)(400 >> (int32_t)g_poll_rate_shift);
	} else if (g_sensor_lift_cnt != 0U) {
		g_sensor_lift_cnt--;
		if (g_sensor_lift_cnt == 0U) {
			g_sensor_lift_flag = 0U;
		}
	}

	if ((g_sensor_burst.motion & 0x80U) != 0U) {
		if (g_sensor_mot_cnt != 0U) {
			g_sensor_mot_cnt = 0U;
		}
		uint8_t obs = g_sensor_burst.observation;
		__asm__ volatile("" : : "l"(obs));
		__asm__ volatile("" : : "l"(obs));
		if (obs != 0xB7U && obs != 0xBFU) {
			int32_t cnt = (int32_t)g_sensor_obs_err_cnt + 1;
			int32_t lim = 4000 >> (int32_t)g_poll_rate_shift;
			*(volatile uint32_t *)&g_sensor_obs_err_cnt = (uint32_t)cnt;
			if (cnt >= lim) {
				main_sub_23003e84(obs);
				main_sub_23003f5c("=OBS");
				delay_ms_busy(50U);
				dbg_uart_poll_tx();
				delay_ms_busy(50U);
				sys_reboot_cold();
			} else {
				g_sensor_obs_err_cnt = 0U;
			}
		}
	} else {
		if (g_sensor_mot_cnt != 0U) {
			g_sensor_mot_cnt--;
			if (g_sensor_mot_cnt != 0U) {
				g_sensor_mot_flag = 1U;
			}
		}
	}

	if ((g_sensor_burst.motion & 0x20U) == 0U) {
		main_sub_23003e84(g_sensor_burst.motion);
		main_sub_23003f5c("=SRO");
		delay_ms_busy(50U);
		dbg_uart_poll_tx();
		delay_ms_busy(50U);
		sys_reboot_cold();
	}

	float fx, fy;
	if ((g_sensor_burst.motion & 0x80U) != 0U) {
		const uint8_t *b = (const uint8_t *)&g_sensor_burst;
		uint16_t ux = (uint16_t)(((uint16_t)b[3] << 8) | b[2]);
		uint16_t uy = (uint16_t)(((uint16_t)b[5] << 8) | b[4]);
		__asm__("" : "+r"(uy));
		g_sensor_sro_cnt = 0U;
		fx = (float)(int16_t)ux;
		fy = (float)(int16_t)uy;
	} else {
		if (g_sensor_sro_cnt <= 9U) {
			g_sensor_sro_cnt++;
		}
		fx = 0.0f;
		fy = 0.0f;
	}

	float sx = fx * g_dpi_scale_x + g_dpi_resid_x;
	int16_t ix = (int16_t)(int32_t)sx;
	g_dpi_resid_x = sx - (float)ix;

	float sy = fy * g_dpi_scale_y + g_dpi_resid_y;
	int16_t iy = (int16_t)(int32_t)sy;
	g_dpi_resid_y = sy - (float)iy;

	if (*(uint16_t *)&g_dpi_accel_cfg.accel_hi_level != 0U) {
		g_dpi_accel_cfg.accum_x += sensor_accel_scale(
			ix, g_dpi_accel_cfg.accel_hi_level, g_dpi_accel_cfg.accel_lo_level);
		g_dpi_accel_cfg.accum_y += sensor_accel_scale(
			iy, g_dpi_accel_cfg.accel_hi_level, g_dpi_accel_cfg.accel_lo_level);
		ix = (int16_t)(g_dpi_accel_cfg.accum_x / 16);
		iy = (int16_t)(g_dpi_accel_cfg.accum_y / 16);
		g_dpi_accel_cfg.accum_x -= (int32_t)ix * 16;
		g_dpi_accel_cfg.accum_y -= (int32_t)iy * 16;
	}

	g_sensor_accum_dx = (int16_t)(g_sensor_accum_dx + ix);
	g_sensor_accum_dy = (int16_t)(g_sensor_accum_dy + iy);

	if ((int16_t)(ix | iy) == 0) {
		int32_t cnt = (int32_t)g_sensor_idle_zero_cnt + 1;
		*(volatile uint32_t *)&g_sensor_idle_zero_cnt = (uint32_t)cnt;
		if (cnt > 39) {
			g_sensor_idle_zero_cnt = 0U;
			g_sensor_move_wake_cnt = 0U;
		}
	} else {
		int32_t cnt = (int32_t)g_sensor_move_wake_cnt + 1;
		if (cnt > 4) {
			g_sensor_move_wake_cnt = 0U;
			g_sensor_idle_zero_cnt = 0U;
			mode_switch_sub_230063e4();
			return;
		}
		g_sensor_move_wake_cnt = (uint32_t)cnt;
	}
}

/* 0x23006A18 */
void sensor_frame_capture(uint32_t force_wake)
{
	if ((g_sensor_flags & P723_SFLAG_CAL_ACTIVE) != 0U || g_sensor_suspend != 0U) {
		return;
	}

	if (g_sensor_busy != 0U) {
		g_sensor_busy_timeout_cnt++;
		if (g_sensor_busy_timeout_cnt >= (uint32_t)(800 >> (int32_t)g_poll_rate_shift)) {
			g_sensor_busy = 0U;
			main_sub_23003f5c("FCSB");
		}
		return;
	}

	g_sensor_busy_timeout_cnt = 0U;

	if ((g_conn_mode & P723_CONN_USB) != 0U) {
		if (g_sensor_spi_en == 0U) {
			spim131_init_8mhz();
			g_sensor_active_cnt = (uint32_t)(160 >> (int32_t)g_poll_rate_shift);
		}
	} else {
		if ((P723_GPIO2->IN & P723_P2_MOTION_BIT) == 0U ||
		    g_sensor_lift_flag != 0U || force_wake == 1U) {
			if (g_sensor_spi_en == 0U) {
				spim131_init_8mhz();
			}
			g_sensor_spi_en = 1U;
			g_sensor_active_cnt = (uint32_t)(160 >> (int32_t)g_poll_rate_shift);
		} else if (force_wake == 0U) {
			if (g_sensor_active_cnt == 0U) {
				return;
			}
			g_sensor_active_cnt--;
			if (g_sensor_active_cnt == 0U) {
				buttons_wheel_sub_23005044();
				if (g_sensor_spi_en == 0U) {
					spim131_uninit();
				}
				g_sensor_spi_en = 0U;
				return;
			}
		}
	}

	P723_GPIO2->OUTCLR = P723_P2_CS_BIT;
	g_spim131_tx[0] = 0x16U;
	P723_GPIO2->OUTCLR = P723_P2_CS_BIT;
	spim131_tx_rx_async(&g_spim131_ctx, g_spim131_tx, &g_sensor_burst, 6U);
	g_sensor_async_pending = 1U;
}

/* 0x23006B38 */
uint8_t sensor_read_reg(uint8_t reg)
{
	uint8_t val = 0U;
	g_spim131_tx[0] = reg;
	P723_GPIO2->OUTCLR = P723_P2_CS_BIT;
	spim131_tx_rx_sync(&g_spim131_ctx, g_spim131_tx, &val, 1U);
	P723_GPIO2->OUTSET = P723_P2_CS_BIT;
	return val;
}

/* 0x23006B74 + 0x23006B7E */
void sensor_poll_raw_burst(void)
{
	if ((g_sensor_flags & P723_SFLAG_READY) == 0U) {
		return;
	}
	uint8_t buf[6];
	P723_GPIO2->OUTCLR = P723_P2_CS_BIT;
	buf[0] = 0x16U;
	g_spim131_tx[0] = 0x16U;
	P723_GPIO2->OUTCLR = P723_P2_CS_BIT;
	spim131_tx_rx_sync(&g_spim131_ctx, g_spim131_tx, buf, 6U);
	P723_GPIO2->OUTSET = P723_P2_CS_BIT;
	P723_GPIO2->OUTSET = P723_P2_CS_BIT;

	if ((int8_t)buf[0] < 0) {
		uint16_t ax = (uint16_t)g_sensor_accum_dx;
		uint16_t ay = (uint16_t)g_sensor_accum_dy;
		uint16_t dx = (uint16_t)(((uint16_t)buf[3] << 8) | buf[2]);
		uint16_t dy = (uint16_t)(((uint16_t)buf[5] << 8) | buf[4]);
		g_sensor_accum_dx = (int16_t)(ax + dx);
		g_sensor_accum_dy = (int16_t)(ay + dy);
		return;
	}
}

/* 0x23006BE8 */
uint8_t sensor_read_reg_banked(uint16_t bank_reg)
{
	union {
		uint16_t u16;
		struct {
			uint8_t reg;
			uint8_t bank;
		};
	} br = { bank_reg };

	g_spim131_tx[0] = 0xFFU;
	g_spim131_tx[1] = br.bank;
	P723_GPIO2->OUTCLR = P723_P2_CS_BIT;
	spim131_tx_sync(&g_spim131_ctx, g_spim131_tx, 2U);
	P723_GPIO2->OUTSET = P723_P2_CS_BIT;

	uint8_t ret;
	{
		uint8_t val = 0U;
		g_spim131_tx[0] = br.reg;
		P723_GPIO2->OUTCLR = P723_P2_CS_BIT;
		spim131_tx_rx_sync(&g_spim131_ctx, g_spim131_tx, &val, 1U);
		P723_GPIO2->OUTSET = P723_P2_CS_BIT;
		ret = val;
	}

	g_spim131_tx[0] = 0xFFU;
	g_spim131_tx[1] = 0x00U;
	P723_GPIO2->OUTCLR = P723_P2_CS_BIT;
	spim131_tx_sync(&g_spim131_ctx, g_spim131_tx, 2U);
	P723_GPIO2->OUTSET = P723_P2_CS_BIT;

	return ret;
}

/* 0x23006C5C */
void sensor_write_reg_table(const uint8_t *tbl, uint32_t pairs)
{
	if (pairs > 0xFFFFU) {
		__builtin_unreachable();
	}
	if (g_sensor_spi_en == 0U) {
		spim131_init_8mhz();
	}
	for (uint32_t i = 0U; i < pairs; i++) {
		uint8_t reg = tbl[i * 2U];
		uint8_t val = tbl[i * 2U + 1U];
		g_spim131_tx[0] = (uint8_t)(reg | 0x80U);
		g_spim131_tx[1] = val;
		P723_GPIO2->OUTCLR = P723_P2_CS_BIT;
		spim131_tx_sync(&g_spim131_ctx, g_spim131_tx, 2U);
		P723_GPIO2->OUTSET = P723_P2_CS_BIT;
	}
	if (g_sensor_spi_en == 0U) {
		spim131_uninit();
	}
}

/* 0x23006CC8 */
void sensor_write_reg_banked(uint16_t bank_reg, uint8_t val)
{
	union {
		uint16_t u16;
		struct {
			uint8_t reg;
			uint8_t bank;
		};
	} br = { bank_reg };

	g_spim131_tx[0] = 0xFFU;
	g_spim131_tx[1] = br.bank;
	P723_GPIO2->OUTCLR = P723_P2_CS_BIT;
	spim131_tx_sync(&g_spim131_ctx, g_spim131_tx, 2U);
	P723_GPIO2->OUTSET = P723_P2_CS_BIT;

	g_spim131_tx[0] = (uint8_t)(br.reg | 0x80U);
	g_spim131_tx[1] = val;
	P723_GPIO2->OUTCLR = P723_P2_CS_BIT;
	spim131_tx_sync(&g_spim131_ctx, g_spim131_tx, 2U);
	P723_GPIO2->OUTSET = P723_P2_CS_BIT;

	g_spim131_tx[0] = 0xFFU;
	g_spim131_tx[1] = 0x00U;
	P723_GPIO2->OUTCLR = P723_P2_CS_BIT;
	spim131_tx_sync(&g_spim131_ctx, g_spim131_tx, 2U);
	P723_GPIO2->OUTSET = P723_P2_CS_BIT;
}

/* 0x23006D30 */
void sensor_init_alt_202w(void)
{
	P723_GPIO2->OUTCLR = P723_P2_CS_BIT;
	delay_us_busy(100U);
	P723_GPIO2->OUTSET = P723_P2_CS_BIT;
	wdt010_feed();
	delay_ms_busy(50U);
	spim131_init_8mhz();

	P723_GPIO2->OUTSET = P723_P2_CS_BIT;
	delay_ms_busy(2U);
	P723_GPIO2->OUTCLR = P723_P2_CS_BIT;
	delay_ms_busy(2U);

	sensor_write_reg(0x3AU, 0x5AU);
	delay_ms_busy(5U);

	uint32_t tries;
	uint8_t pid = 0U;
	for (tries = 0U; tries < 5U; tries++) {
		pid = sensor_read_reg(0x00U);
		if (pid == 0x51U || pid == 0x53U) {
			break;
		}
		P723_GPIO2->OUTCLR = P723_P2_RESET_BIT;
		delay_ms_busy(1U);
		P723_GPIO2->OUTSET = P723_P2_RESET_BIT;
		delay_ms_busy(100U);
	}
	if (tries == 5U) {
		sensor_spi_pwr_ctrl(0U);
		main_sub_23003f5c("SIE");
		return;
	}
	if (pid == 0x53U) {
		SFLAGS_V |= P723_SFLAG_PID53;
	}

	uint16_t outer = 5U;
	do {
		if ((SFLAGS_V & P723_SFLAG_PID53) != 0U) {
			sensor_load_pid53_init_regs();
		}
		sensor_write_reg(0x22U, 0x01U);
		delay_ms_busy(1U);
		timer132_wait_1ms();
		g_timer132_tick = 0U;

		uint16_t poll;
		for (poll = 0U; poll < 60U; poll++) {
			while (g_timer132_tick == 0U) {
			}
			__disable_irq();
			g_timer132_tick = 0U;
			__enable_irq();
			if (sensor_read_reg(0x6CU) == 0x80U) {
				break;
			}
		}

		P723_TIMER132->TASKS_STOP = 1U;
		if (poll < 60U) {
			if ((SFLAGS_V & P723_SFLAG_PID53) != 0U) {
				delay_ms_busy(5U);
				sensor_write_reg(0x22U, 0x00U);
				sensor_write_reg(0x55U, 0x00U);
				sensor_write_reg(0x40U, 0x00U);
				sensor_write_reg(0x68U, 0x01U);
			}
			break;
		}
		outer--;
	} while (outer != 0U);

	sensor_write_reg(0x68U, 0x01U);
	if (__builtin_expect_with_probability(g_sensor_busy == 0U, 0, 0.72)) {
		g_sensor_busy = 1U;
		sensor_spi_pwr_ctrl(1U);
		sensor_write_reg(0x7FU, 0x00U);
		uint8_t r40 = sensor_read_reg(0x40U);
		sensor_write_reg(0x40U, (uint8_t)(r40 | 0x80U));
		sensor_spi_pwr_ctrl(0U);
		g_sensor_busy = 0U;
	}

	sensor_spi_pwr_ctrl(1U);
	sensor_write_reg(0x48U, 0x1FU);
	sensor_write_reg(0x49U, 0x00U);
	sensor_write_reg(0x4AU, 0x1FU);
	sensor_write_reg(0x4BU, 0x00U);
	sensor_write_reg(0x47U, 0x01U);
	(void)sensor_read_reg(0x02U);
	(void)sensor_read_reg(0x03U);
	(void)sensor_read_reg(0x04U);
	(void)sensor_read_reg(0x05U);
	(void)sensor_read_reg(0x06U);
	SFLAGS_V |= P723_SFLAG_READY;
}

/* SM_CG High-DPI >= 7000 (90 reg/val pairs = 180 B @ 0x2300E808) */
static const uint8_t g_sensor_tbl_sm_cg_hi[180] = {
	0x7F, 0x05, 0x43, 0x64, 0x44, 0x05, 0x49, 0x20,
	0x51, 0x40, 0x53, 0x40, 0x55, 0xFB, 0x5B, 0xFB,
	0x5F, 0x80, 0x61, 0x31, 0x6D, 0xA7, 0x6E, 0xCD,
	0x7B, 0x50, 0x7F, 0x06, 0x53, 0x02, 0x62, 0x02,
	0x7A, 0x03, 0x6B, 0x20, 0x6D, 0x98, 0x6E, 0x80,
	0x6F, 0x07, 0x7F, 0x07, 0x42, 0x14, 0x43, 0x00,
	0x7F, 0x09, 0x40, 0x03, 0x43, 0x23, 0x44, 0x98,
	0x47, 0x18, 0x4F, 0x00, 0x51, 0x11, 0x55, 0x54,
	0x56, 0x54, 0x59, 0x20, 0x5A, 0x20, 0x73, 0x0E,
	0x7F, 0x0A, 0x4A, 0x14, 0x7F, 0x19, 0x41, 0x32,
	0x47, 0x24, 0x4B, 0x02, 0x4C, 0x02, 0x7F, 0x0C,
	0x4A, 0x20, 0x4B, 0x1F, 0x4C, 0x5C, 0x4D, 0x90,
	0x50, 0x14, 0x51, 0x15, 0x53, 0x1E, 0x55, 0x02,
	0x62, 0x02, 0x7F, 0x14, 0x62, 0x14, 0x7F, 0x18,
	0x48, 0x55, 0x50, 0x18, 0x51, 0x40, 0x52, 0x20,
	0x53, 0x38, 0x55, 0x68, 0x61, 0x0A, 0x62, 0x1A,
	0x63, 0x48, 0x64, 0x40, 0x70, 0x22, 0x71, 0x88,
	0x72, 0x88, 0x77, 0x22, 0x79, 0xCB, 0x4C, 0x20,
	0x4D, 0x30, 0x4E, 0x28, 0x5A, 0x30, 0x5B, 0x24,
	0x5D, 0x02, 0x5E, 0x01, 0x6D, 0x85, 0x6E, 0x0C,
	0x6F, 0x0A, 0x7F, 0x00, 0x4F, 0x95, 0x4E, 0x00,
	0x52, 0x95, 0x51, 0x00, 0x47, 0x01, 0x47, 0x01,
	0x54, 0x55, 0x5A, 0x80
};

/* SM_CG Low-DPI <= 6950 (89 reg/val pairs = 178 B @ 0x2300E8BC) */
static const uint8_t g_sensor_tbl_sm_cg_lo[178] = {
	0x7F, 0x05, 0x43, 0x64, 0x44, 0x05, 0x49, 0x20,
	0x51, 0x40, 0x53, 0x40, 0x55, 0xFB, 0x5B, 0xFB,
	0x5F, 0x90, 0x61, 0x31, 0x6D, 0xB8, 0x6E, 0xCF,
	0x7B, 0x50, 0x7F, 0x06, 0x53, 0x03, 0x62, 0x02,
	0x7A, 0x03, 0x6B, 0x20, 0x6D, 0x8F, 0x6E, 0x70,
	0x6F, 0x07, 0x7F, 0x07, 0x42, 0x14, 0x43, 0x00,
	0x7F, 0x09, 0x40, 0x01, 0x43, 0x23, 0x44, 0x88,
	0x47, 0x00, 0x4F, 0x0C, 0x51, 0x04, 0x55, 0x3F,
	0x56, 0x3F, 0x59, 0x0F, 0x5A, 0x0F, 0x73, 0x0C,
	0x7F, 0x0A, 0x4A, 0x14, 0x7F, 0x19, 0x41, 0x32,
	0x47, 0x24, 0x4B, 0x02, 0x4C, 0x02, 0x7F, 0x0C,
	0x4A, 0x20, 0x4B, 0x1F, 0x4C, 0x5C, 0x4D, 0x90,
	0x50, 0x14, 0x51, 0x15, 0x53, 0x1E, 0x55, 0x02,
	0x62, 0x02, 0x7F, 0x14, 0x62, 0x14, 0x7F, 0x18,
	0x48, 0x55, 0x50, 0x18, 0x51, 0x40, 0x52, 0x20,
	0x53, 0x38, 0x55, 0x68, 0x61, 0x0A, 0x62, 0x1A,
	0x63, 0x48, 0x64, 0x40, 0x70, 0x22, 0x71, 0x88,
	0x72, 0x88, 0x77, 0x22, 0x79, 0xCB, 0x4C, 0x20,
	0x4D, 0x30, 0x4E, 0x28, 0x5A, 0x30, 0x5B, 0x24,
	0x5D, 0x02, 0x5E, 0x01, 0x6D, 0x85, 0x6E, 0x0C,
	0x6F, 0x0A, 0x7F, 0x00, 0x4F, 0x4F, 0x4E, 0x00,
	0x52, 0x4F, 0x51, 0x00, 0x47, 0x01, 0x54, 0x55,
	0x5A, 0x80
};

/* SM_HP High Performance (91 reg/val pairs = 182 B @ 0x2300E970) */
static const uint8_t g_sensor_tbl_sm_hp[182] = {
	0x7F, 0x05, 0x43, 0xE4, 0x44, 0x05, 0x49, 0x10,
	0x51, 0x40, 0x53, 0x40, 0x55, 0xFB, 0x5B, 0xFB,
	0x5F, 0x90, 0x61, 0x31, 0x6D, 0xB8, 0x6E, 0xCF,
	0x7B, 0x10, 0x7F, 0x06, 0x53, 0x03, 0x62, 0x01,
	0x7A, 0x02, 0x6B, 0x20, 0x6D, 0x8F, 0x6E, 0x70,
	0x6F, 0x04, 0x7F, 0x07, 0x42, 0x28, 0x43, 0x00,
	0x7F, 0x09, 0x40, 0x01, 0x43, 0x13, 0x44, 0x88,
	0x47, 0x00, 0x4F, 0x0C, 0x51, 0x04, 0x55, 0x3F,
	0x56, 0x3F, 0x59, 0x0F, 0x5A, 0x0F, 0x73, 0x0C,
	0x7F, 0x0A, 0x4A, 0x14, 0x7F, 0x19, 0x41, 0x32,
	0x47, 0x12, 0x4B, 0x01, 0x4C, 0x01, 0x7F, 0x0C,
	0x4A, 0x1C, 0x4B, 0x14, 0x4C, 0x4F, 0x4D, 0x02,
	0x50, 0x00, 0x51, 0x01, 0x53, 0x16, 0x55, 0x10,
	0x62, 0x18, 0x7F, 0x14, 0x62, 0x14, 0x7F, 0x18,
	0x48, 0x65, 0x50, 0x34, 0x51, 0x54, 0x52, 0x38,
	0x53, 0x5F, 0x55, 0x7F, 0x61, 0x1C, 0x62, 0x60,
	0x63, 0xFF, 0x64, 0x00, 0x70, 0x22, 0x71, 0xF2,
	0x72, 0xF6, 0x77, 0x32, 0x79, 0xCC, 0x4C, 0x2C,
	0x4D, 0x38, 0x4E, 0x32, 0x5A, 0x30, 0x5B, 0x1E,
	0x5D, 0x06, 0x5E, 0x02, 0x6D, 0xF5, 0x6E, 0x06,
	0x6F, 0x06, 0x7F, 0x00, 0x4F, 0x4F, 0x4E, 0x00,
	0x52, 0x4F, 0x51, 0x00, 0x47, 0x01, 0x54, 0x53,
	0x5A, 0x80, 0x78, 0x01, 0x79, 0x9C
};

/* SM_LP Low Power (91 reg/val pairs = 182 B @ 0x2300EA28) */
static const uint8_t g_sensor_tbl_sm_lp[182] = {
	0x7F, 0x05, 0x43, 0xE4, 0x44, 0x05, 0x49, 0x10,
	0x51, 0x40, 0x53, 0x40, 0x55, 0xFC, 0x5B, 0xFC,
	0x5F, 0x90, 0x61, 0x3B, 0x6D, 0xB8, 0x6E, 0xDF,
	0x7B, 0x10, 0x7F, 0x06, 0x53, 0x03, 0x62, 0x01,
	0x7A, 0x02, 0x6B, 0x20, 0x6D, 0x8F, 0x6E, 0x70,
	0x6F, 0x04, 0x7F, 0x07, 0x42, 0x28, 0x43, 0x00,
	0x7F, 0x09, 0x40, 0x01, 0x43, 0x13, 0x44, 0x88,
	0x47, 0x00, 0x4F, 0x0C, 0x51, 0x04, 0x55, 0x3F,
	0x56, 0x3F, 0x59, 0x0F, 0x5A, 0x0F, 0x73, 0x0C,
	0x7F, 0x0A, 0x4A, 0x11, 0x7F, 0x19, 0x41, 0x32,
	0x47, 0x12, 0x4B, 0x01, 0x4C, 0x01, 0x7F, 0x0C,
	0x4A, 0x1C, 0x4B, 0x14, 0x4C, 0x4F, 0x4D, 0x02,
	0x50, 0x00, 0x51, 0x01, 0x53, 0x16, 0x55, 0x10,
	0x62, 0x18, 0x7F, 0x14, 0x62, 0x14, 0x7F, 0x18,
	0x48, 0x65, 0x50, 0x34, 0x51, 0x54, 0x52, 0x38,
	0x53, 0x5F, 0x55, 0x7F, 0x61, 0x1C, 0x62, 0x60,
	0x63, 0xFF, 0x64, 0x00, 0x70, 0x22, 0x71, 0xF2,
	0x72, 0xF6, 0x77, 0x32, 0x79, 0xCC, 0x4C, 0x2C,
	0x4D, 0x38, 0x4E, 0x32, 0x5A, 0x30, 0x5B, 0x1E,
	0x5D, 0x06, 0x5E, 0x02, 0x6D, 0xF5, 0x6E, 0x06,
	0x6F, 0x06, 0x7F, 0x00, 0x4F, 0x4F, 0x4E, 0x00,
	0x52, 0x4F, 0x51, 0x00, 0x47, 0x01, 0x54, 0x53,
	0x5A, 0x80, 0x78, 0x01, 0x79, 0x9C
};

/* SM_OFFICE Eco (91 reg/val pairs = 182 B @ 0x2300EAE0) */
static const uint8_t g_sensor_tbl_sm_office[182] = {
	0x7F, 0x05, 0x43, 0xE4, 0x44, 0x05, 0x49, 0x10,
	0x51, 0x28, 0x53, 0x30, 0x55, 0xFB, 0x5B, 0xFB,
	0x5F, 0x90, 0x61, 0x3B, 0x6D, 0xB8, 0x6E, 0xDF,
	0x7B, 0x10, 0x7F, 0x06, 0x53, 0x03, 0x62, 0x01,
	0x7A, 0x02, 0x6B, 0x20, 0x6D, 0x8F, 0x6E, 0x70,
	0x6F, 0x04, 0x7F, 0x07, 0x42, 0x28, 0x43, 0x00,
	0x7F, 0x09, 0x40, 0x01, 0x43, 0x13, 0x44, 0x88,
	0x47, 0x00, 0x4F, 0x0C, 0x51, 0x04, 0x55, 0x3F,
	0x56, 0x3F, 0x59, 0x0F, 0x5A, 0x0F, 0x73, 0x0C,
	0x7F, 0x0A, 0x4A, 0x14, 0x7F, 0x19, 0x41, 0x53,
	0x47, 0x64, 0x4B, 0x02, 0x4C, 0x02, 0x7F, 0x0C,
	0x4A, 0x1C, 0x4B, 0x14, 0x4C, 0x4F, 0x4D, 0x02,
	0x50, 0x00, 0x51, 0x01, 0x53, 0x16, 0x55, 0x10,
	0x62, 0x18, 0x7F, 0x14, 0x62, 0x14, 0x7F, 0x18,
	0x48, 0x65, 0x50, 0x34, 0x51, 0x54, 0x52, 0x38,
	0x53, 0x5F, 0x55, 0x7F, 0x61, 0x1C, 0x62, 0x60,
	0x63, 0xFF, 0x64, 0x00, 0x70, 0x22, 0x71, 0xF2,
	0x72, 0xF6, 0x77, 0x32, 0x79, 0xCC, 0x4C, 0x2C,
	0x4D, 0x38, 0x4E, 0x32, 0x5A, 0x30, 0x5B, 0x1E,
	0x5D, 0x06, 0x5E, 0x02, 0x6D, 0xF5, 0x6E, 0x06,
	0x6F, 0x06, 0x7F, 0x00, 0x4F, 0x4F, 0x4E, 0x00,
	0x52, 0x4F, 0x51, 0x00, 0x47, 0x01, 0x54, 0x52,
	0x5A, 0x80, 0x78, 0x0A, 0x79, 0x10
};

/* 0x230074F4 */
void sensor_init_normal_199w(void)
{
	wdt010_feed();
	g_sensor_init_retries++;
	g_dpi_resid_x = 0.0f;
	g_dpi_resid_y = 0.0f;
	g_sensor_spi_en = 0U;

	spim131_init_8mhz();
	delay_ms_busy(50U);
	P723_GPIO2->OUTSET = P723_P2_CS_BIT;
	delay_ms_busy(2U);
	P723_GPIO2->OUTCLR = P723_P2_CS_BIT;
	delay_ms_busy(2U);

	sensor_write_reg(0x3AU, 0x5AU);
	delay_ms_busy(5U);

	uint32_t tries;
	for (tries = 0U; tries < 5U; tries++) {
		uint8_t pid = sensor_read_reg(0x00U);
		if (pid == 0x51U) {
			break;
		}
		if (pid == 0x53U) {
			SFLAGS_V |= P723_SFLAG_PID53;
			break;
		}
		P723_GPIO2->OUTCLR = P723_P2_RESET_BIT;
		delay_ms_busy(1U);
		P723_GPIO2->OUTSET = P723_P2_RESET_BIT;
		delay_ms_busy(100U);
	}
	if (tries == 5U) {
		sensor_spi_pwr_ctrl(0U);
		main_sub_23003f5c("SIE");
		return;
	}

	if ((SFLAGS_V & P723_SFLAG_PID53) != 0U) {
		g_cpi_cal_target   = 30000U; /* 0x7530 */
		g_cpi_cal_max      = 33000U; /* 0x80E8 */
		g_cpi_cal_min      = 27000U; /* 0x6978 */
		g_cpi_default_x    = 30000U;
		g_cpi_default_y    = 30000U;
		g_dpi_max_led_step = 599U;   /* 0x257  */
		g_dpi_max_step     = 839U;   /* 0x347  */
		g_cpi_native_max   = 6950U;  /* 0x1B26 */
	}

	uint16_t outer = 5U;
	do {
		if ((SFLAGS_V & P723_SFLAG_PID53) != 0U) {
			sensor_load_pid53_init_regs();
		}
		sensor_write_reg(0x22U, 0x01U);
		delay_ms_busy(1U);
		timer132_wait_1ms();
		g_timer132_tick = 0U;

		uint16_t poll;
		for (poll = 0U; poll < 60U; poll++) {
			while (g_timer132_tick == 0U) {
			}
			__disable_irq();
			g_timer132_tick = 0U;
			__enable_irq();
			if (sensor_read_reg(0x6CU) == 0x80U) {
				break;
			}
		}

		P723_TIMER132->TASKS_STOP = 1U;
		if (poll < 60U) {
			if ((SFLAGS_V & P723_SFLAG_PID53) != 0U) {
				delay_ms_busy(5U);
				sensor_write_reg(0x22U, 0x00U);
				sensor_write_reg(0x55U, 0x00U);
				sensor_write_reg(0x40U, 0x00U);
				sensor_write_reg(0x68U, 0x01U);
			}
			break;
		}
		outer--;
	} while (outer != 0U);

	sensor_write_reg(0x68U, 0x01U);

	if ((g_conn_mode & P723_CONN_USB) == 0U) {
		if (__builtin_expect(g_sensor_busy == 0U, 1)) {
			sensor_set_rest_timings(1U);
		}
	} else {
		if (g_sensor_busy == 0U) {
			sensor_disable_rest_mode();
		}
	}

	sensor_spi_pwr_ctrl(0U);
	*(uint16_t *)&g_dpi_accel_cfg.accel_hi_level = 0U;
	(void)sensor_load_cpi_cal(0U);
	(void)sensor_load_cpi_cal(1U);

	sensor_spi_pwr_ctrl(1U);
	sensor_write_reg(0x15U, 0x00U);
	(void)sensor_read_reg(0x02U);
	(void)sensor_read_reg(0x03U);
	(void)sensor_read_reg(0x04U);
	(void)sensor_read_reg(0x05U);
	(void)sensor_read_reg(0x06U);
	sensor_write_reg(0x5BU, 0x40U);
	uint8_t check = sensor_read_reg(0x5BU);
	main_sub_23003e84(check);
	main_sub_23003f5c("=SAC");

	if (check != 0x40U) {
		main_sub_23003e84((uint8_t)g_sensor_init_retries);
		main_sub_23003f5c("=SIR");
		if ((int32_t)g_sensor_init_retries <= 4) {
			sensor_init_normal_199w();
			return;
		}
		delay_ms_busy(50U);
		dbg_uart_poll_tx();
		delay_ms_busy(50U);
		sys_reboot_cold();
	}

	sensor_spi_pwr_ctrl(0U);
	*(volatile uint8_t *)&g_sensor_mode = P723_SENSOR_MODE_HP;
	uint32_t fl = SFLAGS_V;
	*(volatile uint32_t *)&g_sensor_init_retries = 0U;
	SFLAGS_V = fl | P723_SFLAG_READY;
	g_sensor_busy = 0U;
}

/* 0x23007DD0 */
void sensor_set_angle_snap(uint32_t enable)
{
	if (g_sensor_busy != 0U) {
		return;
	}
	g_sensor_busy = 1U;
	sensor_spi_pwr_ctrl(1U);
	if ((g_sensor_flags & P723_SFLAG_PID53) != 0U) {
		if (enable != 0U) {
			enable = 0x0DU;
		}
	}
	extern void p723_sensor_write_reg_u32(uint8_t reg, uint32_t val) __asm__("sensor_write_reg");
	p723_sensor_write_reg_u32(0x56U, enable);
	sensor_spi_pwr_ctrl(0U);
	g_sensor_busy = 0U;
}

/* 0x23007E10 */
void sensor_set_mode_cg(void)
{
	if (g_sensor_busy != 0U || g_sensor_mode == P723_SENSOR_MODE_CG) {
		return;
	}
	g_sensor_busy = 1U;
	main_sub_23003f5c("SM_CG");
	sensor_spi_pwr_ctrl(1U);
	sensor_write_reg(0x7FU, 0x00U);
	sensor_write_reg(0x40U, 0x80U);
	sensor_write_reg(0x7FU, 0x07U);
	sensor_write_reg(0x40U, 0x41U);
	sensor_spi_pwr_ctrl(0U);

	if (SFLAGS_VB->pid53 == 1U) {
		goto cg_pid53;
	cg_pid53: __attribute__((hot));
		int32_t dpi = (int32_t)g_sensor_dpi_step * 50 + 50;
		if (dpi <= 6999) {
			goto cg_lo;
		}
		sensor_write_reg_table(g_sensor_tbl_sm_cg_hi, 90U);
		g_sensor_cg_hi_active = 1U;
		goto cg_after_tbl;
	cg_lo: __attribute__((cold));
		sensor_write_reg_table(g_sensor_tbl_sm_cg_lo, 89U);
		g_sensor_cg_hi_active = 0U;
	cg_after_tbl:
		sensor_spi_pwr_ctrl(1U);
		sensor_write_reg(0x7FU, 0x00U);
		uint8_t r40 = sensor_read_reg(0x40U);
		r40 &= 0x7FU;
		r40 |= 0x03U;
		sensor_write_reg(0x40U, r40);
		sensor_spi_pwr_ctrl(0U);
	}

	sensor_spi_pwr_ctrl(1U);
	sensor_write_reg(0x7FU, 0x07U);
	sensor_write_reg(0x40U, 0x40U);
	sensor_write_reg(0x7FU, 0x00U);
	sensor_spi_pwr_ctrl(0U);
	g_sensor_mode = P723_SENSOR_MODE_CG;
	g_sensor_busy = 0U;
}

/* 0x23007F08 */
void sensor_shutdown(void)
{
	if (g_sensor_busy != 0U) {
		return;
	}
	g_sensor_busy = 1U;
	wdt010_feed();
	sensor_spi_pwr_ctrl(1U);
	sensor_write_reg(0x3BU, 0xB6U);
	sensor_spi_pwr_ctrl(0U);
	g_sensor_mode = P723_SENSOR_MODE_OFF;
	SFLAGS_VB->ready = 0U;
	g_sensor_busy = 0U;
	delay_ms_busy(500U);
}

/* 0x23007F5C */
void sensor_soft_reset(void)
{
	if (g_sensor_busy != 0U) {
		return;
	}
	g_sensor_busy = 1U;
	wdt010_feed();
	sensor_spi_pwr_ctrl(1U);
	sensor_write_reg(0x3AU, 0x5AU);
	sensor_spi_pwr_ctrl(0U);
	g_sensor_busy = 0U;
	delay_ms_busy(100U);
}

/* 0x23007F98 */
void sensor_set_mode_hp(uint32_t force)
{
	if (g_sensor_busy != 0U) {
		return;
	}
	if (g_sensor_mode == P723_SENSOR_MODE_HP && force == 0U) {
		return;
	}
	g_sensor_busy = 1U;
	main_sub_23003f5c("SM_HP");
	sensor_spi_pwr_ctrl(1U);
	sensor_write_reg(0x7FU, 0x00U);
	sensor_write_reg(0x40U, 0x80U);
	sensor_write_reg(0x7FU, 0x07U);
	sensor_write_reg(0x40U, 0x41U);
	sensor_spi_pwr_ctrl(0U);

	if ((g_sensor_flags & P723_SFLAG_PID53) != 0U) {
		sensor_write_reg_table(g_sensor_tbl_sm_hp, 91U);
	}

	sensor_spi_pwr_ctrl(1U);
	sensor_write_reg(0x7FU, 0x00U);
	uint8_t r40 = sensor_read_reg(0x40U);
	sensor_write_reg(0x40U, (uint8_t)(r40 & 0xFCU));
	sensor_write_reg(0x7FU, 0x07U);
	sensor_write_reg(0x40U, 0x40U);
	sensor_write_reg(0x7FU, 0x00U);
	sensor_spi_pwr_ctrl(0U);
	g_sensor_mode = P723_SENSOR_MODE_HP;
	g_sensor_busy = 0U;
}

/* 0x23008054 */
void sensor_surface_cal_start(void)
{
	struct p723_motion_burst burst = { 0 };

	sensor_spi_pwr_ctrl(1U);
	switch (g_surface_cal_state) {
	case 1U:
		if ((SFLAGS_V & P723_SFLAG_PID53) != 0U) {
			sensor_set_mode_hp(0U);
			sensor_spi_pwr_ctrl(1U);
		}
		g_cal_saved_dpi_x[0] = sensor_read_reg(0x48U);
		g_cal_saved_dpi_x[1] = sensor_read_reg(0x49U);
		g_cal_saved_dpi_y[0] = sensor_read_reg(0x4AU);
		g_cal_saved_dpi_y[1] = sensor_read_reg(0x4BU);
		g_cal_retry_cnt = 0U;
		g_surface_cal_state = 2U;
		break;

	case 2U:
		sensor_write_reg(0x48U, 0x13U);
		sensor_write_reg(0x49U, 0x00U);
		sensor_write_reg(0x4AU, 0x13U);
		sensor_write_reg(0x4BU, 0x00U);
		sensor_write_reg(0x47U, 0x01U);
		if ((SFLAGS_V & P723_SFLAG_PID53) != 0U) {
			g_sensor_saved_r40 = sensor_read_reg(0x40U);
			sensor_write_reg(0x7FU, 0x00U);
			sensor_write_reg(0x40U, 0x80U);
			sensor_write_reg(0x7FU, 0x18U);
			sensor_write_reg(0x47U, 0x27U);
			sensor_write_reg(0x7AU, 0x00U);
			sensor_write_reg(0x41U, 0x01U);
			sensor_write_reg(0x43U, 0x01U);
			sensor_write_reg(0x59U, 0xA4U);
		}
		g_cal_step_ticks = 0U;
		g_cal_dist_x = 0;
		g_cal_dist_y = 0;
		g_surface_cal_state = 3U;
		break;

	case 3U: {
		sensor_motion_burst(&burst, 6U);
		uint32_t dx = (uint32_t)((burst.delta_x < 0) ? -burst.delta_x : burst.delta_x);
		int16_t *py = &g_cal_dist_y;
		__asm__("" : "+r"(py) : "r"(dx));
		g_cal_dist_x = (int16_t)(dx + (uint32_t)(uint16_t)g_cal_dist_x);
		*py += (burst.delta_y < 0) ? -burst.delta_y : burst.delta_y;
		if (g_cal_dist_x > 20000 && *py > 20000) {
			g_surface_cal_state = 4U;
			g_cal_step_ticks = 1U;
			break;
		}
		g_cal_step_ticks++;
		if (g_cal_step_ticks > 10000U) {
			if ((SFLAGS_V & P723_SFLAG_PID53) != 0U) {
				sensor_write_reg(0x7FU, 0x18U);
				sensor_write_reg(0x59U, 0xA6U);
				sensor_write_reg(0x47U, 0x21U);
				sensor_write_reg(0x40U, 0x00U);
				sensor_write_reg(0x7FU, 0x00U);
				sensor_write_reg(0x40U, g_sensor_saved_r40);
			}
			SFLAGS_V |= P723_SFLAG_CAL_FAIL;
			g_surface_cal_state = 6U;
		}
		break;
	}

	case 4U:
		if ((SFLAGS_V & P723_SFLAG_PID53) != 0U) {
			g_cal_result_regs[0] = sensor_read_reg(0x7BU);
			g_cal_result_regs[1] = sensor_read_reg(0x7CU);
			g_cal_result_regs[2] = sensor_read_reg(0x7DU);
			delay_ms_busy(2U);
			sensor_write_reg(0x7FU, 0x18U);
			sensor_write_reg(0x59U, 0xA6U);
			sensor_write_reg(0x47U, 0x21U);
			sensor_write_reg(0x40U, 0x00U);
			sensor_write_reg(0x7FU, 0x00U);
			sensor_write_reg(0x40U, g_sensor_saved_r40);
			SFLAGS_V |= P723_SFLAG_CAL_PASS;
			g_surface_cal_state = 6U;
		}
		break;

	case 5U:
		sensor_write_reg(0x4EU, 0x08U);
		sensor_write_reg(0x7FU, 0x05U);
		sensor_write_reg(0x43U, 0xE4U);
		sensor_write_reg(0x7FU, 0x00U);
		sensor_write_reg(0x40U, g_sensor_saved_r40);
		if (g_cal_retry_cnt > 9U) {
			SFLAGS_V |= P723_SFLAG_CAL_FAIL;
			*(volatile uint32_t *)&g_surface_cal_state = 6U;
		} else {
			g_cal_retry_cnt++;
			g_surface_cal_state = 2U;
		}
		break;

	case 6U:
		sensor_write_reg(0x48U, g_cal_saved_dpi_x[0]);
		sensor_write_reg(0x49U, g_cal_saved_dpi_x[1]);
		sensor_write_reg(0x4AU, g_cal_saved_dpi_y[0]);
		sensor_write_reg(0x4BU, g_cal_saved_dpi_y[1]);
		sensor_write_reg(0x47U, 0x01U);
		if ((SFLAGS_V & P723_SFLAG_PID53) != 0U) {
			if ((int32_t)g_poll_rate_idx > 7) {
				sensor_set_mode_hp(0U);
			} else {
				sensor_set_mode_cg();
			}
		}
		((volatile sensor_flags_bits_t *)&g_sensor_flags)->cal_active = 0U;
		g_surface_cal_state = 0U;
		break;

	default:
		break;
	}
	sensor_spi_pwr_ctrl(0U);
}

/* 0x23008360 */
void sensor_set_mode_lp(void)
{
	if (g_sensor_busy != 0U || g_sensor_mode == P723_SENSOR_MODE_LP) {
		return;
	}
	g_sensor_busy = 1U;
	if ((g_sensor_flags & P723_SFLAG_PID53) != 0U) {
		sensor_write_reg_table(g_sensor_tbl_sm_lp, 91U);
	}
	sensor_spi_pwr_ctrl(1U);
	uint8_t r40 = sensor_read_reg(0x40U);
	sensor_write_reg(0x40U, (uint8_t)((r40 & 0xFCU) | 0x01U));
	sensor_spi_pwr_ctrl(0U);
	g_sensor_mode = P723_SENSOR_MODE_LP;
	g_sensor_busy = 0U;
}

/* 0x230083C4 */
void sensor_set_mode_office(void)
{
	if (g_sensor_busy != 0U || g_sensor_mode == P723_SENSOR_MODE_OFFICE) {
		return;
	}
	g_sensor_busy = 1U;
	if ((g_sensor_flags & P723_SFLAG_PID53) != 0U) {
		sensor_write_reg_table(g_sensor_tbl_sm_office, 91U);
	}
	sensor_spi_pwr_ctrl(1U);
	uint8_t r40 = sensor_read_reg(0x40U);
	sensor_write_reg(0x40U, (uint8_t)((r40 & 0xFCU) | 0x02U));
	sensor_spi_pwr_ctrl(0U);
	g_sensor_mode = P723_SENSOR_MODE_OFFICE;
	g_sensor_busy = 0U;
}

/* 0x23008428 */
void sensor_raw_frame_grab(void)
{
	if (g_sensor_busy != 0U) {
		return;
	}
	g_sensor_busy = 1U;
	sensor_spi_pwr_ctrl(1U);
	sensor_write_reg(0x7FU, 0x00U);
	sensor_write_reg(0x55U, 0x04U);
	sensor_write_reg(0x40U, 0x80U);

	while ((sensor_read_reg(0x02U) & 0x03U) != 0U) {
	}

	sensor_write_reg(0x1AU, 0x81U);
	while ((sensor_read_reg(0x1AU) & 0x80U) == 0U) {
	}

	g_spim131_tx[0] = 0x1BU;
	P723_GPIO2->OUTCLR = P723_P2_CS_BIT;
	spim131_tx_rx_sync(&g_spim131_ctx, g_spim131_tx, g_sensor_raw_frame, 1296U);

	sensor_write_reg(0x40U, 0x00U);
	sensor_write_reg(0x55U, 0x00U);
	sensor_spi_pwr_ctrl(0U);
	g_sensor_busy = 0U;
}

/* 0x230084C0 */
void sensor_raw_frame_read(uint32_t off, uint32_t len, void *dst)
{
	memcpy(dst, &g_sensor_raw_frame[off], len);
}

/* 0x230084D4 */
void sensor_set_rest_disable(uint32_t enable, uint32_t timing_mode)
{
	if (g_sensor_busy != 0U) {
		return;
	}
	if (__builtin_expect_with_probability(enable != 0U, 1, 0.60)) {
		sensor_set_rest_timings(timing_mode);
	} else {
		sensor_disable_rest_mode();
	}
}

/* 0x23008524 */
void sensor_set_rest_timings(uint32_t slow_mode)
{
	if (slow_mode != 0U) {
		g_sensor_busy = 1U;
		sensor_spi_pwr_ctrl(1U);
		sensor_write_reg(0x7FU, 0x00U);
		sensor_write_reg(0x74U, 0x01U);
		sensor_write_reg(0x75U, 0xFFU);
		sensor_write_reg(0x78U, 0x01U);
		sensor_write_reg(0x77U, 0xFFU);
		sensor_write_reg(0x7DU, 0x0AU);
		sensor_write_reg(0x7AU, 0x01U);
		sensor_write_reg(0x79U, 0xFFU);
		sensor_write_reg(0x7CU, 0x01U);
		sensor_write_reg(0x7BU, 0xAEU);
		sensor_write_reg(0x7EU, 0x67U);
		sensor_spi_pwr_ctrl(0U);
		g_sensor_busy = 0U;
	} else {
		g_sensor_busy = 1U;
		sensor_spi_pwr_ctrl(1U);
		sensor_write_reg(0x7FU, 0x00U);
		sensor_write_reg(0x74U, 0x01U);
		sensor_write_reg(0x75U, 0x01U);
		sensor_write_reg(0x78U, 0x01U);
		sensor_write_reg(0x77U, 0x4FU);
		sensor_write_reg(0x7DU, 0x06U);
		sensor_write_reg(0x7AU, 0x01U);
		sensor_write_reg(0x79U, 0x01U);
		sensor_write_reg(0x7CU, 0x3FU);
		sensor_write_reg(0x7BU, 0x5EU);
		sensor_write_reg(0x7EU, 0x00U);
		sensor_spi_pwr_ctrl(0U);
		g_sensor_busy = 0U;
	}
	sensor_enable_rest_mode();
}

/* 0x2300864C */
void sensor_set_lod(uint32_t lod_mode)
{
	extern void p723_log_hex_u32(uint32_t v) __asm__("main_sub_23003e84");
	extern void p723_sensor_write_reg_banked_u32(uint16_t bank_reg, uint32_t val) __asm__("sensor_write_reg_banked");

	if (g_sensor_busy != 0U) {
		return;
	}
	g_sensor_busy = 1U;
	sensor_spi_pwr_ctrl(1U);

	if (lod_mode == 0U) {
		goto lod_0;
	} else if (lod_mode == 2U) {
		p723_log_hex_u32(lod_mode);
		main_sub_23003f5c("=SM_LOD");
		if (__builtin_expect((g_sensor_flags & P723_SFLAG_PID53) == 0U, 1)) {
			goto lod_done;
		}
		lod_mode = 0x8FU;
		goto lod_wr;
	}
	goto lod_done;

lod_0:
	p723_log_hex_u32(lod_mode);
	main_sub_23003f5c("=SM_LOD");
	if (__builtin_expect((g_sensor_flags & P723_SFLAG_PID53) == 0U, 0)) {
		goto lod_done;
	}
lod_wr:
	p723_sensor_write_reg_banked_u32(0x187AU, lod_mode);

lod_done:
	sensor_spi_pwr_ctrl(0U);
	g_sensor_busy = 0U;
}

/* 0x230086B8 */
void sensor_set_angle_tune(uint8_t angle)
{
	if (g_sensor_busy != 0U) {
		return;
	}
	g_sensor_busy = 1U;
	sensor_spi_pwr_ctrl(1U);
	if (__builtin_expect(angle != 0U, 0)) {
		sensor_write_reg_banked(0x0577U, angle);
		sensor_write_reg_banked(0x0578U, 0x80U);
	} else {
		sensor_write_reg_banked(0x0578U, 0x00U);
	}
	sensor_spi_pwr_ctrl(0U);
	g_sensor_busy = 0U;
}

/* 0x230086FC */
void sensor_set_dpi_xy(uint32_t dpi_x_idx, uint32_t dpi_y_idx)
{
	if (g_sensor_busy != 0U) {
		return;
	}
	g_dpi_accel_cfg.active_dpi = (uint16_t)(dpi_x_idx * 50U);
	g_sensor_busy = 1U;

	uint32_t hw_step = g_cpi_native_max / 50U;
	float denom;
	uint16_t reg_step;
	if (dpi_x_idx > hw_step || dpi_y_idx > hw_step) {
		hw_step = g_cpi_cal_target / 50U;
		denom = (float)(hw_step * 1000U);
		reg_step = (uint16_t)(hw_step - 1U);
		g_sensor_dpi_step = reg_step;
	} else {
		denom = (float)(hw_step * 1000U);
		reg_step = (uint16_t)(hw_step - 1U);
		g_sensor_dpi_step = reg_step;
	}

	g_dpi_scale_x = ((float)(int32_t)g_cpi_cal_x * (float)dpi_x_idx) / denom;
	g_dpi_scale_y = ((float)(int32_t)g_cpi_cal_y * (float)dpi_y_idx) / denom;

	sensor_spi_pwr_ctrl(1U);
	sensor_write_reg(0x48U, (uint8_t)(reg_step & 0xFFU));
	sensor_write_reg(0x49U, (uint8_t)(reg_step >> 8));
	sensor_write_reg(0x4AU, (uint8_t)(reg_step & 0xFFU));
	sensor_write_reg(0x4BU, (uint8_t)(reg_step >> 8));
	sensor_write_reg(0x47U, 0x01U);

	if (__builtin_expect(g_sensor_busy == 0U, 0)) {
		g_sensor_busy = 1U;
		sensor_spi_pwr_ctrl(1U);
		if (__builtin_expect((g_sensor_flags & P723_SFLAG_PID53) != 0U, 1)) {
			sensor_write_reg_banked(0x0D4FU, 0x80U);
		}
		sensor_spi_pwr_ctrl(0U);
		g_sensor_busy = 0U;
	}

	if ((g_sensor_flags & P723_SFLAG_PID53) != 0U &&
	    g_sensor_mode == P723_SENSOR_MODE_CG) {
		if (g_sensor_dpi_step > 138U) {
			if (__builtin_expect_with_probability(g_sensor_cg_hi_active != 0U, 0, 0.55)) {
				goto dpi_done;
			}
			g_sensor_cg_hi_active = 1U;
			sensor_write_reg_table(g_sensor_tbl_sm_cg_hi, 90U);
		} else {
			if (__builtin_expect_with_probability(g_sensor_cg_hi_active == 0U, 0, 0.70)) {
				goto dpi_done;
			}
			g_sensor_cg_hi_active = 0U;
			sensor_write_reg_table(g_sensor_tbl_sm_cg_lo, 89U);
		}
		sensor_spi_pwr_ctrl(1U);
		uint8_t r40 = sensor_read_reg(0x40U);
		sensor_write_reg(0x40U, (uint8_t)(r40 | 0x83U));
		sensor_spi_pwr_ctrl(0U);
	}

dpi_done:
	sensor_spi_pwr_ctrl(0U);
	g_sensor_busy = 0U;
}

/* 0x230088B0 */
void sensor_set_motion_sync(uint32_t enable)
{
	if (g_sensor_busy != 0U) {
		return;
	}
	g_sensor_busy = 1U;
	sensor_spi_pwr_ctrl(1U);
	sensor_write_reg(0x7FU, 0x0DU);
	if ((g_sensor_flags & P723_SFLAG_PID53) != 0U) {
		if (enable != 0U) {
			sensor_write_reg(0x48U, 0xFDU);
		} else {
			sensor_write_reg(0x48U, 0xFCU);
		}
	}
	sensor_write_reg(0x7FU, 0x00U);
	sensor_spi_pwr_ctrl(0U);
	g_sensor_busy = 0U;
}

/* 0x23008904 */
void sensor_set_ripple_ctrl(uint32_t enable)
{
	if (g_sensor_busy != 0U) {
		return;
	}
	g_sensor_busy = 1U;
	sensor_spi_pwr_ctrl(1U);
	if ((g_sensor_flags & P723_SFLAG_PID53) != 0U) {
		sensor_write_reg_banked(0x0D4FU, (enable != 0U) ? 0x82U : 0x80U);
	}
	sensor_spi_pwr_ctrl(0U);
	g_sensor_busy = 0U;
}

/* 0x23008944 */
void sensor_apply_surface_cal(uint32_t enable, uint8_t r7b, uint8_t r7c, uint8_t r7d)
{
	if (SFLAGS_VB->ready == 0U || g_sensor_busy != 0U) {
		return;
	}
	g_sensor_busy = 1U;
	sensor_spi_pwr_ctrl(1U);

	if (SFLAGS_VB->pid53 != 0U) {
		if (enable != 0U &&
		    g_profiles_ram[g_sys_cfg.active_profile].surface_cal_disable == 0U) {
			uint8_t saved_r40 = sensor_read_reg(0x40U);
			sensor_write_reg(0x40U, 0x80U);
			uint8_t mot;
			do {
				mot = sensor_read_reg(0x02U);
				delay_ms_busy(1U);
			} while (__builtin_expect_with_probability((mot & 0x03U) != 0U, 0, 0.20));

			sensor_write_reg(0x7FU, 0x18U);
			sensor_write_reg(0x7BU, r7b);
			sensor_write_reg(0x7CU, r7c);
			sensor_write_reg(0x7DU, r7d);
			sensor_write_reg(0x7AU, 0x00U);
			sensor_write_reg(0x41U, 0x01U);
			sensor_write_reg(0x43U, 0x01U);
			sensor_write_reg(0x59U, 0xA4U);
			sensor_write_reg(0x47U, 0x21U);
			sensor_write_reg(0x40U, 0x00U);
			delay_ms_busy(10U);
			sensor_write_reg(0x47U, 0x23U);
			sensor_write_reg(0x7FU, 0x00U);
			sensor_write_reg(0x40U, saved_r40);
		} else {
			sensor_write_reg(0x7FU, 0x18U);
			sensor_write_reg(0x40U, 0x83U);
			sensor_write_reg(0x41U, 0x02U);
			sensor_write_reg(0x43U, 0x80U);
			sensor_write_reg(0x59U, 0xA6U);
			sensor_write_reg(0x7AU, 0x00U);
			sensor_write_reg(0x47U, 0x21U);
			sensor_write_reg(0x7FU, 0x00U);
		}
	}

	sensor_spi_pwr_ctrl(0U);
	g_sensor_busy = 0U;
}

/* 0x23008A80 (Direct TIMER132 IRQ handler) */
void __attribute__((interrupt("IRQ"))) timer132_direct_isr(void)
{
	if ((P723_TIMER132->INTENSET & (1UL << 16)) != 0U &&
	    P723_TIMER132->EVENTS_COMPARE[0] != 0U) {
		P723_TIMER132->EVENTS_COMPARE[0] = 0U;
		(void)P723_TIMER132->EVENTS_COMPARE[0];
		g_timer132_tick = 1U;
	}
	ISR_DIRECT_PM();
	ISR_DIRECT_FOOTER(1);
}

/* 0x23008AC4 */
uint32_t sensor_load_cpi_cal(uint32_t axis)
{
	uint16_t raw = 0U;

	if (axis == 0U) {
		(void)mram_read_misc_item(3U, &raw);
		if ((uint32_t)raw < g_cpi_cal_min) {
			goto cpi_def_x;
		}
		if ((uint32_t)raw > g_cpi_cal_max) {
			goto cpi_def_x;
		}
		g_cpi_cal_x = (1000U * g_cpi_cal_target) / (uint32_t)raw;
		return 0U;
	cpi_def_x:
		raw = (uint16_t)g_cpi_default_x;
		(void)mram_write_misc_item(3U, &raw);
		g_cpi_cal_x = (1000U * g_cpi_cal_target) / g_cpi_default_x;
		return 1U;
	}

	(void)mram_read_misc_item(4U, &raw);
	if ((uint32_t)raw < g_cpi_cal_min) {
		goto cpi_def_y;
	}
	if ((uint32_t)raw > g_cpi_cal_max) {
		goto cpi_def_y;
	}
	g_cpi_cal_y = (1000U * g_cpi_cal_target) / (uint32_t)raw;
	return 0U;
cpi_def_y:
	raw = (uint16_t)g_cpi_default_y;
	(void)mram_write_misc_item(4U, &raw);
	g_cpi_cal_y = (1000U * g_cpi_cal_target) / g_cpi_default_y;
	return 1U;
}

/* 0x23008BAC */
void timer132_wait_1ms(void)
{
	IRQ_DIRECT_CONNECT(P723_TIMER132_IRQn, 3, timer132_direct_isr, 0);
	NVIC_ClearPendingIRQ((IRQn_Type)P723_TIMER132_IRQn);
	arch_irq_enable(P723_TIMER132_IRQn);

	P723_TIMER132->MODE &= ~3UL;
	P723_TIMER132->BITMODE &= ~3UL;
	P723_TIMER132->PRESCALER = 4U; /* 16 MHz / 2^4 = 1 MHz */
	P723_TIMER132->SHORTS = 1UL;   /* COMPARE0_CLEAR */
	P723_TIMER132->INTENSET = (1UL << 16);
	P723_TIMER132->EVENTS_COMPARE[0] = 0U;
	(void)P723_TIMER132->EVENTS_COMPARE[0];
	P723_TIMER132->TASKS_CLEAR = 1U;
	P723_TIMER132->CC[0] = 1000U;  /* 1 ms */
	P723_TIMER132->TASKS_START = 1U;
}

