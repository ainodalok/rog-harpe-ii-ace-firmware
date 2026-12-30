/*
 * ASUS ROG Harpe II Ace (P723) — Nordic nRF54H20 (cpurad)
 * TU ram_06: AimPoint Pro Optical Sensor (PID 0x53), Quadrature Wheel & RF Pair Storage
 * (0x230065E0..0x23008D64, 42 functions)
 */

#include <string.h>
#include "p723_unified.h"

/* Fixed-point Q4.28 scaling (zero soft-float in 8 kHz hot path, CONFIG_FPU=n) */
#define P723_Q28_SHIFT            28
#define P723_Q28_ONE              (1LL << P723_Q28_SHIFT)
#define P723_SRO_DEBOUNCE_TICKS   10U
#define P723_SRO_MAX_REINITS      3U

static inline uint32_t sensor_us_to_cycles(uint32_t us)
{
	uint32_t cyc = (uint32_t)(((uint64_t)us * (uint64_t)sys_clock_hw_cycles_per_sec()) / 1000000ULL);
	return (cyc != 0U) ? cyc : 1U;
}

static inline uint32_t sensor_poll_step_8k(void)
{
	uint32_t step = g_poll_step_8k;
	return (step != 0U) ? step : 1U;
}

static void sensor_init_normal_core(bool reboot_on_fail);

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
static uint32_t g_cal_dist_x;                   /* 0x23018550 (uint32_t prevents 32767 wrap) */
static uint32_t g_cal_dist_y;                   /* 0x2301854C */
uint32_t g_sensor_active_cnt;                   /* 0x23018548 */
struct p723_motion_burst g_sensor_burst;        /* 0x23018540 (TCM local — never DMA_RAM3x_RAD) */
uint32_t g_sensor_lift_cnt;                     /* 0x2301853C */
uint32_t g_sensor_mot_cnt;                      /* 0x23018538 */
int64_t  g_dpi_resid_x_q28;                     /* Q4.28 residual X */
int64_t  g_dpi_resid_y_q28;                     /* Q4.28 residual Y */
int16_t  __aligned(4) g_sensor_accum_dx;        /* 0x2301852C */
int16_t  __aligned(4) g_sensor_prev_x;          /* 0x23018528 */
int16_t  __aligned(4) g_sensor_accum_dy;        /* 0x23018524 */
int16_t  __aligned(4) g_sensor_prev_y;          /* 0x23018520 */
uint32_t g_sensor_flags;                        /* 0x2301851C */
struct p723_dpi_accel_cfg g_dpi_accel_cfg;      /* 0x23018510 */
uint32_t g_sensor_sro_cnt;                      /* 0x2301850C */
static uint8_t g_sensor_sro_reinit_cnt;
int64_t  g_dpi_scale_x_q28;                     /* Q4.28 scale X */
int64_t  g_dpi_scale_y_q28;                     /* Q4.28 scale Y */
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

static inline void sensor_disable_rest_mode(void)
{
	if (g_sensor_busy) {
		return;
	}
	g_sensor_busy = 1U;
	sensor_drain_async_burst();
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
	sensor_drain_async_burst();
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

/* Drain any in-flight async motion burst before sync register/cal access */
void sensor_drain_async_burst(void)
{
	if (g_sensor_async_pending == 0U && spim131_is_busy(&g_spim131_ctx) == 0U) {
		return;
	}

	uint32_t start = k_cycle_get_32();
	uint32_t limit = sensor_us_to_cycles(100U);

	while (spim131_is_busy(&g_spim131_ctx) != 0U) {
		if ((uint32_t)(k_cycle_get_32() - start) >= limit) {
			uint8_t was_en = g_sensor_spi_en;
			spim131_uninit();
			if (was_en != 0U) {
				spim131_init_8mhz();
			}
			break;
		}
	}

	__DMB();
	g_sensor_async_pending = 0U;
	P723_GPIO2->OUTSET = P723_P2_CS_BIT;
}

/* 0x230065E0 */
void sensor_write_reg(uint8_t reg, uint8_t val)
{
	sensor_drain_async_burst();
	g_spim131_tx[0] = (uint8_t)(reg | 0x80U);
	g_spim131_tx[1] = val;
	P723_GPIO2->OUTCLR = P723_P2_CS_BIT;
	(void)spim131_tx_sync(&g_spim131_ctx, g_spim131_tx, 2U);
	P723_GPIO2->OUTSET = P723_P2_CS_BIT;
	/* PixArt AimPoint Pro t_SWW / t_SWR >= 3 us (4 ticks on 1 MHz GRTC) */
	delay_us_busy(4U);
}

/* 0x23006610 */
void sensor_spi_pwr_ctrl(uint32_t enable)
{
	if (enable != 0U) {
		if (g_sensor_spi_en == 0U) {
			spim131_init_8mhz();
			g_sensor_spi_en = 1U;
		}
	} else {
		if (g_sensor_spi_en != 0U) {
			spim131_uninit();
			g_sensor_async_pending = 0U;
			g_sensor_spi_en = 0U;
		}
	}
}

/* 0x2300662C */
void sensor_motion_burst(void *rx_buf, uint32_t len)
{
	sensor_drain_async_burst();
	g_spim131_tx[0] = 0x16U;
	P723_GPIO2->OUTCLR = P723_P2_CS_BIT;
	(void)spim131_tx_rx_sync(&g_spim131_ctx, g_spim131_tx, rx_buf, len);
	P723_GPIO2->OUTSET = P723_P2_CS_BIT;
	delay_us_busy(2U);
}

/* 0x23006658 — Clean uint32_t accel/decel scaling (Q4: 16 == 1.0x) */
int32_t sensor_accel_scale(int32_t delta, uint32_t hi_lvl, uint32_t lo_lvl)
{
	if (delta == 0) {
		return 0;
	}

	if (hi_lvl > 9U) {
		hi_lvl = 9U;
	}
	if (lo_lvl > 9U) {
		lo_lvl = 9U;
	}

	uint32_t poll_hz;
	if (main_sub_23003e34() != 0U) {
		poll_hz = 8000U;
	} else {
		uint32_t rate_div = profiles_sub_23000810();
		poll_hz = (rate_div != 0U) ? (8000U / rate_div) : 1000U;
		if (poll_hz == 0U) {
			poll_hz = 1000U;
		}
	}

	uint32_t abs_d = (delta < 0) ? (uint32_t)(-(int64_t)delta) : (uint32_t)delta;
	uint32_t ref = (400U * (uint32_t)g_dpi_accel_cfg.active_dpi) / poll_hz;
	uint32_t lo_thr = ref / 3U;
	uint32_t hi_thr = (ref * 2U) / 3U;
	uint32_t scale = 16U; /* Mid-speed zone = 1.0x (16/16), fixing 16x velocity drop */

	if (lo_lvl > 0U && lo_thr > 0U && abs_d < lo_thr) {
		uint32_t idx = (abs_d * (lo_lvl + 1U)) / lo_thr;
		if (idx > lo_lvl) {
			idx = lo_lvl;
		}
		scale = (uint32_t)(uint8_t)g_accel_tbl_lo[lo_lvl - idx];
	} else if (hi_lvl > 0U && ref > hi_thr && abs_d > hi_thr) {
		uint32_t span = ref - hi_thr;
		uint32_t idx = ((abs_d - hi_thr) * (hi_lvl + 1U)) / span;
		if (idx > hi_lvl) {
			idx = hi_lvl;
		}
		scale = (uint32_t)(uint8_t)g_accel_tbl_hi[idx];
	}

	uint32_t mag = abs_d * scale;
	return (delta < 0) ? -(int32_t)mag : (int32_t)mag;
}

static void sensor_sro_soft_reinit(void)
{
	if (g_sensor_sro_reinit_cnt >= P723_SRO_MAX_REINITS) {
		if (g_sensor_sro_reinit_cnt == P723_SRO_MAX_REINITS) {
			g_sensor_sro_reinit_cnt++;
			main_sub_23003f5c("=SRF");
		}
		return;
	}

	g_sensor_sro_reinit_cnt++;
	wdt010_feed();
	SFLAGS_V &= ~P723_SFLAG_READY;
	g_sensor_async_pending = 0U;
	g_sensor_busy = 0U;
	g_dpi_resid_x_q28 = 0LL;
	g_dpi_resid_y_q28 = 0LL;
	g_dpi_accel_cfg.accum_x = 0;
	g_dpi_accel_cfg.accum_y = 0;

	sensor_init_normal_core(false);
	if ((SFLAGS_V & P723_SFLAG_READY) != 0U) {
		uint8_t prof = (g_sys_cfg.active_profile < P723_NUM_PROFILES) ?
			       g_sys_cfg.active_profile : 0U;
		zone_mode_apply(&g_profiles_ram[prof], g_sys_cfg.active_dpi);
	}
	wdt010_feed();
}

/* 0x23006720 */
void sensor_poll_scale_xy(void)
{
	if ((SFLAGS_V & P723_SFLAG_READY) == 0U ||
	    g_sensor_suspend != 0U || g_sensor_busy != 0U) {
		return;
	}

	uint32_t poll_step = sensor_poll_step_8k();

	if ((SFLAGS_V & P723_SFLAG_CAL_ACTIVE) != 0U) {
		uint32_t cnt = g_sensor_cal_div_cnt + poll_step;
		if (cnt >= 8U) { /* Exact 1.0 ms in 8 kHz (125 us) units */
			g_sensor_cal_div_cnt = 0U;
			g_sensor_vtable.surface_cal_step();
		} else {
			g_sensor_cal_div_cnt = cnt;
		}
		return;
	}

	if (g_sensor_active_cnt == 0U || g_sensor_async_pending == 0U) {
		return;
	}

	/* Bounded 100 us wait for async DMA ISR without interrupting active Phase-1 TX */
	uint32_t wait_start = k_cycle_get_32();
	uint32_t wait_limit = sensor_us_to_cycles(100U);
	while (spim131_is_busy(&g_spim131_ctx) != 0U) {
		if ((uint32_t)(k_cycle_get_32() - wait_start) >= wait_limit) {
			sensor_drain_async_burst();
			return;
		}
	}

	__DMB();
	g_sensor_async_pending = 0U;

	/*
	 * SROM Watchdog:
	 * Debounce 10 consecutive ticks with SROM bit (0x20) cleared, then trigger
	 * a bounded soft sensor re-init instead of blindly rebooting on a glitch.
	 */
	if ((g_sensor_burst.motion & 0x20U) == 0U) {
		g_sensor_sro_cnt++;
		if (g_sensor_sro_cnt >= P723_SRO_DEBOUNCE_TICKS) {
			main_sub_23003e84(g_sensor_burst.motion);
			main_sub_23003f5c("=SRO");
			g_sensor_sro_cnt = 0U;
			sensor_sro_soft_reinit();
		}
		return;
	}
	g_sensor_sro_cnt = 0U;
	g_sensor_sro_reinit_cnt = 0U;

	g_sensor_run_bit = (g_sensor_burst.motion >> 2) & 1U;

	if ((g_sensor_burst.motion & 0x08U) != 0U) {
		g_sensor_lift_flag = 1U;
		g_sensor_lift_cnt = 400U; /* Exact 50.0 ms in 8 kHz (125 us) units */
	} else if (g_sensor_lift_cnt != 0U) {
		if (g_sensor_lift_cnt > poll_step) {
			g_sensor_lift_cnt -= poll_step;
		} else {
			g_sensor_lift_cnt = 0U;
			g_sensor_lift_flag = 0U;
		}
	}

	int16_t raw_dx = 0;
	int16_t raw_dy = 0;

	if ((g_sensor_burst.motion & 0x80U) != 0U) {
		if (g_sensor_mot_cnt != 0U) {
			g_sensor_mot_cnt = 0U;
		}
		/* Observation register check is telemetry/soft warning only — never reboot */
		uint8_t obs = g_sensor_burst.observation;
		if (obs != 0xB7U && obs != 0xBFU) {
			if (g_sensor_obs_err_cnt < 0xFFFFFFFFU) {
				g_sensor_obs_err_cnt++;
			}
			if (g_sensor_obs_err_cnt == 1U || (g_sensor_obs_err_cnt & 0xFFU) == 0U) {
				main_sub_23003e84(obs);
				main_sub_23003f5c("=OBS");
			}
		}

		const uint8_t *b = (const uint8_t *)&g_sensor_burst;
		raw_dx = (int16_t)(uint16_t)(((uint16_t)b[3] << 8) | b[2]);
		raw_dy = (int16_t)(uint16_t)(((uint16_t)b[5] << 8) | b[4]);
	} else {
		if (g_sensor_mot_cnt != 0U) {
			g_sensor_mot_cnt--;
			if (g_sensor_mot_cnt != 0U) {
				g_sensor_mot_flag = 1U;
			}
		}
		/* Fall through to g_sensor_idle_zero_cnt++ so wireless idle sleep still triggers */
	}

	/* Exact int64_t Q4.28 scaling with symmetric truncation toward zero & int16 saturation */
	int64_t sx = (int64_t)raw_dx * g_dpi_scale_x_q28 + g_dpi_resid_x_q28;
	int64_t ix64 = (sx >= 0LL) ? (sx >> P723_Q28_SHIFT) : -((-sx) >> P723_Q28_SHIFT);
	g_dpi_resid_x_q28 = sx - (ix64 << P723_Q28_SHIFT);

	int64_t sy = (int64_t)raw_dy * g_dpi_scale_y_q28 + g_dpi_resid_y_q28;
	int64_t iy64 = (sy >= 0LL) ? (sy >> P723_Q28_SHIFT) : -((-sy) >> P723_Q28_SHIFT);
	g_dpi_resid_y_q28 = sy - (iy64 << P723_Q28_SHIFT);

	if (ix64 > 32767LL) {
		ix64 = 32767LL;
	} else if (ix64 < -32768LL) {
		ix64 = -32768LL;
	}
	if (iy64 > 32767LL) {
		iy64 = 32767LL;
	} else if (iy64 < -32768LL) {
		iy64 = -32768LL;
	}
	int16_t ix = (int16_t)ix64;
	int16_t iy = (int16_t)iy64;

	if (g_dpi_accel_cfg.accel_hi_level != 0U || g_dpi_accel_cfg.accel_lo_level != 0U) {
		g_dpi_accel_cfg.accum_x += sensor_accel_scale(
			ix, g_dpi_accel_cfg.accel_hi_level, g_dpi_accel_cfg.accel_lo_level);
		g_dpi_accel_cfg.accum_y += sensor_accel_scale(
			iy, g_dpi_accel_cfg.accel_hi_level, g_dpi_accel_cfg.accel_lo_level);
		int32_t ax = g_dpi_accel_cfg.accum_x / 16;
		int32_t ay = g_dpi_accel_cfg.accum_y / 16;
		g_dpi_accel_cfg.accum_x -= ax * 16;
		g_dpi_accel_cfg.accum_y -= ay * 16;
		if (ax > 32767) {
			ax = 32767;
		} else if (ax < -32768) {
			ax = -32768;
		}
		if (ay > 32767) {
			ay = 32767;
		} else if (ay < -32768) {
			ay = -32768;
		}
		ix = (int16_t)ax;
		iy = (int16_t)ay;
	}

	g_sensor_accum_dx = (int16_t)((uint16_t)g_sensor_accum_dx + (uint16_t)ix);
	g_sensor_accum_dy = (int16_t)((uint16_t)g_sensor_accum_dy + (uint16_t)iy);

	if ((int16_t)(ix | iy) == 0) {
		uint32_t cnt = g_sensor_idle_zero_cnt + poll_step;
		if (cnt >= 320U) { /* Exact 40.0 ms in 8 kHz (125 us) units */
			g_sensor_idle_zero_cnt = 0U;
			g_sensor_move_wake_cnt = 0U;
		} else {
			g_sensor_idle_zero_cnt = cnt;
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

	uint32_t poll_step = sensor_poll_step_8k();

	if (g_sensor_busy != 0U) {
		g_sensor_busy_timeout_cnt += poll_step;
		if (g_sensor_busy_timeout_cnt >= 800U) { /* Exact 100.0 ms in 8 kHz units */
			g_sensor_busy = 0U;
			g_sensor_busy_timeout_cnt = 0U;
			main_sub_23003f5c("FCSB");
		}
		return;
	}

	g_sensor_busy_timeout_cnt = 0U;

	if ((g_conn_mode & P723_CONN_USB) != 0U) {
		if (g_sensor_spi_en == 0U) {
			spim131_init_8mhz();
			g_sensor_spi_en = 1U;
			g_sensor_active_cnt = 160U; /* Exact 20.0 ms in 8 kHz (125 us) units */
		}
	} else {
		if ((P723_GPIO2->IN & P723_P2_MOTION_BIT) == 0U ||
		    g_sensor_lift_flag != 0U || force_wake == 1U) {
			if (g_sensor_spi_en == 0U) {
				spim131_init_8mhz();
				g_sensor_spi_en = 1U;
			}
			g_sensor_active_cnt = 160U; /* Exact 20.0 ms in 8 kHz (125 us) units */
		} else if (force_wake == 0U) {
			if (g_sensor_active_cnt == 0U) {
				return;
			}
			if (g_sensor_active_cnt > poll_step) {
				g_sensor_active_cnt -= poll_step;
			} else {
				g_sensor_active_cnt = 0U;
			}
			if (g_sensor_active_cnt == 0U) {
				buttons_wheel_sub_23005044();
				/* Power down SPIM133 on wireless idle (!= 0U) */
				if (g_sensor_spi_en != 0U) {
					spim131_uninit();
				}
				g_sensor_async_pending = 0U;
				g_sensor_spi_en = 0U;
				return;
			}
			if (g_sensor_spi_en == 0U) {
				spim131_init_8mhz();
				g_sensor_spi_en = 1U;
			}
		}
	}

	/* Never clobber an active DMA transfer; check async return code */
	if (spim131_is_busy(&g_spim131_ctx) != 0U) {
		return;
	}
	if (g_sensor_spi_en == 0U) {
		spim131_init_8mhz();
		g_sensor_spi_en = 1U;
	}

	g_spim131_tx[0] = 0x16U;
	P723_GPIO2->OUTCLR = P723_P2_CS_BIT;
	if (spim131_tx_rx_async(&g_spim131_ctx, g_spim131_tx, &g_sensor_burst, 6U) == 0) {
		g_sensor_async_pending = 1U;
	} else {
		P723_GPIO2->OUTSET = P723_P2_CS_BIT;
		g_sensor_async_pending = 0U;
	}
}

/* 0x23006B38 */
uint8_t sensor_read_reg(uint8_t reg)
{
	uint8_t val = 0U;
	sensor_drain_async_burst();
	g_spim131_tx[0] = (uint8_t)(reg & 0x7FU);
	P723_GPIO2->OUTCLR = P723_P2_CS_BIT;
	(void)spim131_tx_rx_sync(&g_spim131_ctx, g_spim131_tx, &val, 1U);
	P723_GPIO2->OUTSET = P723_P2_CS_BIT;
	delay_us_busy(2U);
	return val;
}

/* 0x23006B74 + 0x23006B7E */
void sensor_poll_raw_burst(void)
{
	if ((g_sensor_flags & P723_SFLAG_READY) == 0U) {
		return;
	}
	sensor_drain_async_burst();
	if (g_sensor_spi_en == 0U) {
		spim131_init_8mhz();
	}

	uint8_t buf[6] = { 0 };
	g_spim131_tx[0] = 0x16U;
	P723_GPIO2->OUTCLR = P723_P2_CS_BIT;
	int rc = spim131_tx_rx_sync(&g_spim131_ctx, g_spim131_tx, buf, 6U);
	P723_GPIO2->OUTSET = P723_P2_CS_BIT;
	delay_us_busy(2U);

	if (rc == 0 && (int8_t)buf[0] < 0) {
		uint16_t ax = (uint16_t)g_sensor_accum_dx;
		uint16_t ay = (uint16_t)g_sensor_accum_dy;
		uint16_t dx = (uint16_t)(((uint16_t)buf[3] << 8) | buf[2]);
		uint16_t dy = (uint16_t)(((uint16_t)buf[5] << 8) | buf[4]);
		g_sensor_accum_dx = (int16_t)(ax + dx);
		g_sensor_accum_dy = (int16_t)(ay + dy);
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

	sensor_write_reg(0x7FU, br.bank);
	uint8_t ret = sensor_read_reg(br.reg);
	sensor_write_reg(0x7FU, 0x00U);
	return ret;
}

/* 0x23006C5C */
void sensor_write_reg_table(const uint8_t *tbl, uint32_t pairs)
{
	if (tbl == NULL || pairs == 0U) {
		return;
	}
	if (pairs > 0xFFFFU) {
		__builtin_unreachable();
	}
	sensor_drain_async_burst();
	uint8_t was_en = g_sensor_spi_en;
	if (was_en == 0U) {
		spim131_init_8mhz();
	}
	for (uint32_t i = 0U; i < pairs; i++) {
		sensor_write_reg(tbl[i * 2U], tbl[i * 2U + 1U]);
	}
	if (was_en == 0U) {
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

	sensor_write_reg(0x7FU, br.bank);
	sensor_write_reg(br.reg, val);
	sensor_write_reg(0x7FU, 0x00U);
}

/* 0x23006D30 */
void sensor_init_alt_202w(void)
{
	sensor_drain_async_burst();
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
		wdt010_feed();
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
		wdt010_feed();
		if ((SFLAGS_V & P723_SFLAG_PID53) != 0U) {
			sensor_load_pid53_init_regs();
		}
		sensor_write_reg(0x22U, 0x01U);
		delay_ms_busy(1U);
		timer132_wait_1ms();
		g_timer132_tick = 0U;

		uint16_t poll;
		for (poll = 0U; poll < 60U; poll++) {
			uint32_t t_start = k_cycle_get_32();
			uint32_t t_lim = sensor_us_to_cycles(5000U);
			while (g_timer132_tick == 0U) {
				if ((uint32_t)(k_cycle_get_32() - t_start) >= t_lim) {
					break;
				}
			}
			unsigned int key = irq_lock();
			g_timer132_tick = 0U;
			irq_unlock(key);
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
	if ((g_sensor_busy == 0U)) {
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

static void sensor_init_normal_core(bool reboot_on_fail)
{
	sensor_drain_async_burst();

	for (uint32_t attempt = 0U; attempt < 5U; attempt++) {
		wdt010_feed();
		g_sensor_init_retries = attempt + 1U;
		g_dpi_resid_x_q28 = 0LL;
		g_dpi_resid_y_q28 = 0LL;
		g_sensor_busy = 0U;
		g_sensor_spi_en = 0U;

		spim131_init_8mhz();
		g_sensor_spi_en = 1U;
		delay_ms_busy(50U);
		P723_GPIO2->OUTSET = P723_P2_CS_BIT;
		delay_ms_busy(2U);
		P723_GPIO2->OUTCLR = P723_P2_CS_BIT;
		delay_ms_busy(2U);

		sensor_write_reg(0x3AU, 0x5AU);
		delay_ms_busy(5U);

		uint32_t tries;
		for (tries = 0U; tries < 5U; tries++) {
			wdt010_feed();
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
			wdt010_feed();
			if ((SFLAGS_V & P723_SFLAG_PID53) != 0U) {
				sensor_load_pid53_init_regs();
			}
			sensor_write_reg(0x22U, 0x01U);
			delay_ms_busy(1U);
			timer132_wait_1ms();
			g_timer132_tick = 0U;

			uint16_t poll;
			for (poll = 0U; poll < 60U; poll++) {
				uint32_t t_start = k_cycle_get_32();
				uint32_t t_lim = sensor_us_to_cycles(5000U);
				while (g_timer132_tick == 0U) {
					if ((uint32_t)(k_cycle_get_32() - t_start) >= t_lim) {
						break;
					}
				}
				unsigned int key = irq_lock();
				g_timer132_tick = 0U;
				irq_unlock(key);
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
					sensor_write_reg(0x40U,
							 ((g_conn_mode & P723_CONN_USB) != 0U) ? 0x80U : 0x00U);
					sensor_write_reg(0x68U, 0x01U);
				}
				break;
			}
			outer--;
		} while (outer != 0U);

		sensor_write_reg(0x68U, 0x01U);

		if ((g_conn_mode & P723_CONN_USB) == 0U) {
			if (g_sensor_busy == 0U) {
				sensor_set_rest_timings(1U);
			}
		} else {
			if (g_sensor_busy == 0U) {
				sensor_disable_rest_mode();
			}
		}

		sensor_spi_pwr_ctrl(0U);
		g_dpi_accel_cfg.accel_hi_level = 0U;
		g_dpi_accel_cfg.accel_lo_level = 0U;
		g_dpi_accel_cfg.accum_x = 0;
		g_dpi_accel_cfg.accum_y = 0;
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

		if (check == 0x40U) {
			sensor_spi_pwr_ctrl(0U);
			*(volatile uint8_t *)&g_sensor_mode = P723_SENSOR_MODE_HP;
			uint32_t fl = SFLAGS_V;
			*(volatile uint32_t *)&g_sensor_init_retries = 0U;
			SFLAGS_V = fl | P723_SFLAG_READY;
			g_sensor_busy = 0U;
			return;
		}

		main_sub_23003e84((uint8_t)g_sensor_init_retries);
		main_sub_23003f5c("=SIR");
		sensor_spi_pwr_ctrl(0U);
	}

	g_sensor_busy = 0U;
	if (reboot_on_fail) {
		delay_ms_busy(50U);
		dbg_uart_poll_tx();
		delay_ms_busy(50U);
		sys_reboot_cold();
	}
}

/* 0x230074F4 */
void sensor_init_normal_199w(void)
{
	sensor_init_normal_core(true);
}

/* 0x23007DD0 */
void sensor_set_angle_snap(uint32_t enable)
{
	if (g_sensor_busy != 0U) {
		return;
	}
	g_sensor_busy = 1U;
	sensor_drain_async_burst();
	sensor_spi_pwr_ctrl(1U);
	sensor_write_reg(0x7FU, 0x00U);
	if ((g_sensor_flags & P723_SFLAG_PID53) != 0U) {
		if (enable != 0U) {
			enable = 0x0DU;
		}
	}
	sensor_write_reg(0x56U, (uint8_t)enable);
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
	sensor_drain_async_burst();
	main_sub_23003f5c("SM_CG");
	sensor_spi_pwr_ctrl(1U);
	sensor_write_reg(0x7FU, 0x00U);
	uint8_t saved_r40 = sensor_read_reg(0x40U);
	sensor_write_reg(0x40U, 0x80U);
	sensor_write_reg(0x7FU, 0x07U);
	sensor_write_reg(0x40U, 0x41U);
	sensor_spi_pwr_ctrl(0U);

	if (SFLAGS_VB->pid53 == 1U) {
		int32_t dpi = (int32_t)g_sensor_dpi_step * 50 + 50;
		if (dpi <= 6999) {
			sensor_write_reg_table(g_sensor_tbl_sm_cg_lo, 89U);
			g_sensor_cg_hi_active = 0U;
		} else {
			sensor_write_reg_table(g_sensor_tbl_sm_cg_hi, 90U);
			g_sensor_cg_hi_active = 1U;
		}
		sensor_spi_pwr_ctrl(1U);
		sensor_write_reg(0x7FU, 0x00U);
		/* Preserve bit 7 (Zone Mode) and always enforce Rest disable on Wired USB */
		uint8_t rest_dis = (((saved_r40 & 0x80U) != 0U) ||
				    ((g_conn_mode & P723_CONN_USB) != 0U)) ? 0x80U : 0x00U;
		sensor_write_reg(0x40U, (uint8_t)(rest_dis | 0x03U));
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
	sensor_drain_async_burst();
	sensor_spi_pwr_ctrl(1U);
	sensor_write_reg(0x3BU, 0xB6U);
	/* Explicitly power down SPIM133 and park SPI pins on sensor shutdown */
	spim131_uninit();
	g_sensor_spi_en = 0U;
	g_sensor_mode = P723_SENSOR_MODE_OFF;
	SFLAGS_VB->ready = 0U;
	g_sensor_busy = 0U;
	delay_ms_busy(500U);
	wdt010_feed();
}

/* 0x23007F5C */
void sensor_soft_reset(void)
{
	if (g_sensor_busy != 0U) {
		return;
	}
	g_sensor_busy = 1U;
	wdt010_feed();
	sensor_drain_async_burst();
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
	sensor_drain_async_burst();
	main_sub_23003f5c("SM_HP");
	sensor_spi_pwr_ctrl(1U);
	sensor_write_reg(0x7FU, 0x00U);
	uint8_t saved_r40 = sensor_read_reg(0x40U);
	sensor_write_reg(0x40U, 0x80U);
	sensor_write_reg(0x7FU, 0x07U);
	sensor_write_reg(0x40U, 0x41U);
	sensor_spi_pwr_ctrl(0U);

	if ((g_sensor_flags & P723_SFLAG_PID53) != 0U) {
		sensor_write_reg_table(g_sensor_tbl_sm_hp, 91U);
	}

	sensor_spi_pwr_ctrl(1U);
	sensor_write_reg(0x7FU, 0x00U);
	/* Preserve bit 7 (Zone Mode) and always enforce Rest disable on Wired USB */
	uint8_t rest_dis = (((saved_r40 & 0x80U) != 0U) ||
			    ((g_conn_mode & P723_CONN_USB) != 0U)) ? 0x80U : 0x00U;
	sensor_write_reg(0x40U, rest_dis);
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

	sensor_drain_async_burst();
	sensor_spi_pwr_ctrl(1U);
	switch (g_surface_cal_state) {
	case 1U:
		if ((SFLAGS_V & P723_SFLAG_PID53) != 0U) {
			sensor_set_mode_hp(0U);
			sensor_spi_pwr_ctrl(1U);
		}
		sensor_write_reg(0x7FU, 0x00U);
		g_cal_saved_dpi_x[0] = sensor_read_reg(0x48U);
		g_cal_saved_dpi_x[1] = sensor_read_reg(0x49U);
		g_cal_saved_dpi_y[0] = sensor_read_reg(0x4AU);
		g_cal_saved_dpi_y[1] = sensor_read_reg(0x4BU);
		g_cal_retry_cnt = 0U;
		g_surface_cal_state = 2U;
		break;

	case 2U:
		sensor_write_reg(0x7FU, 0x00U);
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
		g_cal_dist_x = 0U;
		g_cal_dist_y = 0U;
		g_surface_cal_state = 3U;
		break;

	case 3U: {
		sensor_motion_burst(&burst, 6U);
		uint32_t dx = (burst.delta_x < 0) ? (uint32_t)(-(int32_t)burst.delta_x) : (uint32_t)burst.delta_x;
		uint32_t dy = (burst.delta_y < 0) ? (uint32_t)(-(int32_t)burst.delta_y) : (uint32_t)burst.delta_y;
		/* uint32_t saturating distance accumulation (fixes int16_t 32,767 wraparound) */
		if (g_cal_dist_x <= 0x7FFFFFFFU) {
			g_cal_dist_x += dx;
		}
		if (g_cal_dist_y <= 0x7FFFFFFFU) {
			g_cal_dist_y += dy;
		}
		if (g_cal_dist_x > 20000U && g_cal_dist_y > 20000U) {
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
			/* Explicitly select Bank 0x18 right before reading 0x7B/0x7C/0x7D */
			sensor_write_reg(0x7FU, 0x18U);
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
		sensor_write_reg(0x7FU, 0x00U);
		sensor_write_reg(0x48U, g_cal_saved_dpi_x[0]);
		sensor_write_reg(0x49U, g_cal_saved_dpi_x[1]);
		sensor_write_reg(0x4AU, g_cal_saved_dpi_y[0]);
		sensor_write_reg(0x4BU, g_cal_saved_dpi_y[1]);
		sensor_write_reg(0x47U, 0x01U);
		if ((SFLAGS_V & P723_SFLAG_PID53) != 0U) {
			if ((int32_t)g_poll_rate_idx > 7 &&
			    !p723_sf_test(P723_SF_BIT_ZONE_MODE)) {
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
	sensor_drain_async_burst();
	if ((g_sensor_flags & P723_SFLAG_PID53) != 0U) {
		sensor_write_reg_table(g_sensor_tbl_sm_lp, 91U);
	}
	sensor_spi_pwr_ctrl(1U);
	sensor_write_reg(0x7FU, 0x00U);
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
	sensor_drain_async_burst();
	if ((g_sensor_flags & P723_SFLAG_PID53) != 0U) {
		sensor_write_reg_table(g_sensor_tbl_sm_office, 91U);
	}
	sensor_spi_pwr_ctrl(1U);
	sensor_write_reg(0x7FU, 0x00U);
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
	sensor_drain_async_burst();
	sensor_spi_pwr_ctrl(1U);
	sensor_write_reg(0x7FU, 0x00U);
	uint8_t saved_r40 = sensor_read_reg(0x40U);
	sensor_write_reg(0x55U, 0x04U);
	sensor_write_reg(0x40U, 0x80U);

	/* Bounded 50 ms wait for frame-grab idle */
	bool ready = false;
	for (uint32_t ms = 0U; ms < 50U; ms++) {
		if ((sensor_read_reg(0x02U) & 0x03U) == 0U) {
			ready = true;
			break;
		}
		delay_ms_busy(1U);
	}

	if (ready) {
		sensor_write_reg(0x1AU, 0x81U);
		ready = false;
		for (uint32_t ms = 0U; ms < 50U; ms++) {
			if ((sensor_read_reg(0x1AU) & 0x80U) != 0U) {
				ready = true;
				break;
			}
			delay_ms_busy(1U);
		}
	}

	if (ready) {
		g_spim131_tx[0] = 0x1BU;
		P723_GPIO2->OUTCLR = P723_P2_CS_BIT;
		(void)spim131_tx_rx_sync(&g_spim131_ctx, g_spim131_tx, g_sensor_raw_frame, 1296U);
		/* Cleanly deassert CS and wait 5 us before register restore */
		P723_GPIO2->OUTSET = P723_P2_CS_BIT;
		delay_us_busy(5U);
	}

	/* Always restore saved_r40 even on timeout */
	sensor_write_reg(0x7FU, 0x00U);
	sensor_write_reg(0x40U, saved_r40);
	sensor_write_reg(0x55U, 0x00U);
	sensor_spi_pwr_ctrl(0U);
	g_sensor_busy = 0U;
}

/* 0x230084C0 */
void sensor_raw_frame_read(uint32_t off, uint32_t len, void *dst)
{
	if (dst == NULL || off >= sizeof(g_sensor_raw_frame)) {
		return;
	}
	if (len > sizeof(g_sensor_raw_frame) - off) {
		len = sizeof(g_sensor_raw_frame) - off;
	}
	memcpy(dst, &g_sensor_raw_frame[off], len);
}

/* 0x230084D4 */
void sensor_set_rest_disable(uint32_t enable, uint32_t timing_mode)
{
	if (g_sensor_busy != 0U) {
		return;
	}
	if ((enable != 0U)) {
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
		sensor_drain_async_burst();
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
		sensor_drain_async_burst();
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
	if (g_sensor_busy != 0U) {
		return;
	}
	g_sensor_busy = 1U;
	sensor_drain_async_burst();
	sensor_spi_pwr_ctrl(1U);

	if (lod_mode == 0U) {
		goto lod_0;
	} else if (lod_mode == 2U) {
		main_sub_23003e84((uint8_t)lod_mode);
		main_sub_23003f5c("=SM_LOD");
		if (((g_sensor_flags & P723_SFLAG_PID53) == 0U)) {
			goto lod_done;
		}
		lod_mode = 0x8FU;
		goto lod_wr;
	}
	goto lod_done;

lod_0:
	main_sub_23003e84((uint8_t)lod_mode);
	main_sub_23003f5c("=SM_LOD");
	if (((g_sensor_flags & P723_SFLAG_PID53) == 0U)) {
		goto lod_done;
	}
lod_wr:
	sensor_write_reg_banked(0x187AU, (uint8_t)lod_mode);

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
	sensor_drain_async_burst();
	sensor_spi_pwr_ctrl(1U);
	if ((angle != 0U)) {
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
	sensor_drain_async_burst();

	/* 3-tier HW DPI ladder (4,000 / 6,950 / 30,000 DPI; dpi_idx is 1-based: dpi = idx * 50).
	 *  - Tier 1 (<= 4,000 DPI, idx <= 80): HW 4,000 DPI (reg_step = 79 = 0x004F) — matches PAW3950
	 *    downshift register 1:1 and stays strictly below the > 5,000 DPI 2-frame smoothing threshold.
	 *  - Tier 2 (4,050..6,950 DPI, idx <= 139): HW 6,950 DPI (reg_step = 138 = 0x008A).
	 *  - Tier 3 (>= 7,000 DPI, idx >= 140): HW 30,000 DPI (reg_step = 599 = 0x0257), triggers SM_CG_HI. */
	uint32_t max_idx = (dpi_x_idx >= dpi_y_idx) ? dpi_x_idx : dpi_y_idx;
	uint32_t native_step = g_cpi_native_max / 50U;
	uint32_t hw_step;

	if (max_idx <= 80U && native_step >= 80U) {
		hw_step = 80U;
	} else if (max_idx <= native_step) {
		hw_step = native_step;
	} else {
		hw_step = g_cpi_cal_target / 50U;
	}
	if (hw_step == 0U) {
		hw_step = 1U;
	}
	uint16_t reg_step = (uint16_t)(hw_step - 1U);
	g_sensor_dpi_step = reg_step;

	/* Pure 64-bit Q4.28 scale factor (< 0.3 ppm accuracy across 50..42,000 DPI, zero float) */
	int64_t denom_i64 = (int64_t)hw_step * 1000LL;
	if (denom_i64 > 0LL) {
		int64_t num_x = (int64_t)g_cpi_cal_x * (int64_t)dpi_x_idx * P723_Q28_ONE;
		int64_t num_y = (int64_t)g_cpi_cal_y * (int64_t)dpi_y_idx * P723_Q28_ONE;
		g_dpi_scale_x_q28 = (num_x + (denom_i64 / 2LL)) / denom_i64;
		g_dpi_scale_y_q28 = (num_y + (denom_i64 / 2LL)) / denom_i64;
	} else {
		g_dpi_scale_x_q28 = P723_Q28_ONE;
		g_dpi_scale_y_q28 = P723_Q28_ONE;
	}
	g_dpi_resid_x_q28 = 0LL;
	g_dpi_resid_y_q28 = 0LL;

	sensor_spi_pwr_ctrl(1U);
	sensor_write_reg(0x7FU, 0x00U);
	sensor_write_reg(0x48U, (uint8_t)(reg_step & 0xFFU));
	sensor_write_reg(0x49U, (uint8_t)(reg_step >> 8));
	sensor_write_reg(0x4AU, (uint8_t)(reg_step & 0xFFU));
	sensor_write_reg(0x4BU, (uint8_t)(reg_step >> 8));
	sensor_write_reg(0x47U, 0x01U);

	/* Unused Ripple-Control disable block intentionally removed */

	if ((g_sensor_flags & P723_SFLAG_PID53) != 0U &&
	    g_sensor_mode == P723_SENSOR_MODE_CG) {
		if (g_sensor_dpi_step > 138U) {
			if ((g_sensor_cg_hi_active != 0U)) {
				goto dpi_done;
			}
			g_sensor_cg_hi_active = 1U;
			sensor_write_reg_table(g_sensor_tbl_sm_cg_hi, 90U);
		} else {
			if ((g_sensor_cg_hi_active == 0U)) {
				goto dpi_done;
			}
			g_sensor_cg_hi_active = 0U;
			sensor_write_reg_table(g_sensor_tbl_sm_cg_lo, 89U);
		}
		sensor_spi_pwr_ctrl(1U);
		sensor_write_reg(0x7FU, 0x00U);
		uint8_t r40 = sensor_read_reg(0x40U);
		/* Preserve bit 7 (Zone Mode) and always enforce Rest disable on Wired USB */
		uint8_t rest_dis = (((r40 & 0x80U) != 0U) ||
				    ((g_conn_mode & P723_CONN_USB) != 0U)) ? 0x80U : 0x00U;
		sensor_write_reg(0x40U, (uint8_t)(rest_dis | 0x03U));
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
	sensor_drain_async_burst();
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
	sensor_drain_async_burst();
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
	sensor_drain_async_burst();
	sensor_spi_pwr_ctrl(1U);

	if (SFLAGS_VB->pid53 != 0U) {
		uint8_t prof_idx = (g_sys_cfg.active_profile < P723_NUM_PROFILES) ?
				   g_sys_cfg.active_profile : 0U;
		if (enable != 0U &&
		    g_profiles_ram[prof_idx].surface_cal_disable == 0U) {
			sensor_write_reg(0x7FU, 0x00U);
			uint8_t saved_r40 = sensor_read_reg(0x40U);
			sensor_write_reg(0x40U, 0x80U);

			/* Bounded 50 ms wait (prevents infinite-loop WDT crash) */
			uint8_t mot = 0U;
			for (uint32_t ms = 0U; ms < 50U; ms++) {
				mot = sensor_read_reg(0x02U);
				if ((mot & 0x03U) == 0U) {
					break;
				}
				delay_ms_busy(1U);
			}

			if ((mot & 0x03U) == 0U) {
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
			}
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

