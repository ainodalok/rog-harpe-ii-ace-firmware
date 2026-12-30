/*
 * ASUS ROG Harpe II Ace (P723) — Nordic nRF54H20 (cpurad)
 * TU ram_04: Buttons, Optical Switch Strobe, GPIOTE Wake, Keymap & Macro Engine
 * (0x23003FD4..0x23005E2C, 30 functions)
 */

#include "p723_unified.h"

/* ============================================================================
 * Relocated RAM_RODATA: GPIOTE130, Circle-Test LUTs & Zero Buffer
 * (0x2300DF94..0x2300E780)
 * ========================================================================== */

const nrfx_gpiote_t g_gpiote130_inst = NRFX_GPIOTE_INSTANCE(130); /* 0x2300DF94 */

/* RATE_TEST 1000-point circle X/Y LUTs (0x2300DF9C / 0x2300E384) */
const int8_t g_circle_test_x[1000] = {
	  30,   30,   30,   30,   30,   30,   30,   30,   30,   30,   30,   30,   30,   30,   30,   30,
	  30,   30,   30,   30,   30,   30,   30,   30,   30,   30,   30,   30,   30,   30,   29,   29,
	  29,   29,   29,   29,   29,   29,   29,   29,   29,   29,   29,   29,   29,   29,   29,   29,
	  29,   29,   29,   28,   28,   28,   28,   28,   28,   28,   28,   28,   28,   28,   28,   28,
	  28,   28,   27,   27,   27,   27,   27,   27,   27,   27,   27,   27,   27,   27,   26,   26,
	  26,   26,   26,   26,   26,   26,   26,   26,   26,   25,   25,   25,   25,   25,   25,   25,
	  25,   25,   24,   24,   24,   24,   24,   24,   24,   24,   24,   23,   23,   23,   23,   23,
	  23,   23,   23,   23,   22,   22,   22,   22,   22,   22,   22,   21,   21,   21,   21,   21,
	  21,   21,   21,   20,   20,   20,   20,   20,   20,   20,   19,   19,   19,   19,   19,   19,
	  19,   18,   18,   18,   18,   18,   18,   17,   17,   17,   17,   17,   17,   17,   16,   16,
	  16,   16,   16,   16,   15,   15,   15,   15,   15,   15,   14,   14,   14,   14,   14,   14,
	  13,   13,   13,   13,   13,   13,   12,   12,   12,   12,   12,   12,   11,   11,   11,   11,
	  11,   11,   10,   10,   10,   10,   10,    9,    9,    9,    9,    9,    9,    8,    8,    8,
	   8,    8,    7,    7,    7,    7,    7,    7,    6,    6,    6,    6,    6,    5,    5,    5,
	   5,    5,    5,    4,    4,    4,    4,    4,    3,    3,    3,    3,    3,    2,    2,    2,
	   2,    2,    2,    1,    1,    1,    1,    1,    0,    0,    0,    0,    0,   -1,   -1,   -1,
	  -1,   -1,   -2,   -2,   -2,   -2,   -2,   -2,   -3,   -3,   -3,   -3,   -3,   -4,   -4,   -4,
	  -4,   -4,   -5,   -5,   -5,   -5,   -5,   -5,   -6,   -6,   -6,   -6,   -6,   -7,   -7,   -7,
	  -7,   -7,   -7,   -8,   -8,   -8,   -8,   -8,   -9,   -9,   -9,   -9,   -9,   -9,  -10,  -10,
	 -10,  -10,  -10,  -11,  -11,  -11,  -11,  -11,  -11,  -12,  -12,  -12,  -12,  -12,  -12,  -13,
	 -13,  -13,  -13,  -13,  -13,  -14,  -14,  -14,  -14,  -14,  -14,  -15,  -15,  -15,  -15,  -15,
	 -15,  -16,  -16,  -16,  -16,  -16,  -16,  -17,  -17,  -17,  -17,  -17,  -17,  -17,  -18,  -18,
	 -18,  -18,  -18,  -18,  -19,  -19,  -19,  -19,  -19,  -19,  -19,  -20,  -20,  -20,  -20,  -20,
	 -20,  -20,  -21,  -21,  -21,  -21,  -21,  -21,  -21,  -21,  -22,  -22,  -22,  -22,  -22,  -22,
	 -22,  -23,  -23,  -23,  -23,  -23,  -23,  -23,  -23,  -23,  -24,  -24,  -24,  -24,  -24,  -24,
	 -24,  -24,  -24,  -25,  -25,  -25,  -25,  -25,  -25,  -25,  -25,  -25,  -26,  -26,  -26,  -26,
	 -26,  -26,  -26,  -26,  -26,  -26,  -26,  -27,  -27,  -27,  -27,  -27,  -27,  -27,  -27,  -27,
	 -27,  -27,  -27,  -28,  -28,  -28,  -28,  -28,  -28,  -28,  -28,  -28,  -28,  -28,  -28,  -28,
	 -28,  -28,  -29,  -29,  -29,  -29,  -29,  -29,  -29,  -29,  -29,  -29,  -29,  -29,  -29,  -29,
	 -29,  -29,  -29,  -29,  -29,  -29,  -29,  -30,  -30,  -30,  -30,  -30,  -30,  -30,  -30,  -30,
	 -30,  -30,  -30,  -30,  -30,  -30,  -30,  -30,  -30,  -30,  -30,  -30,  -30,  -30,  -30,  -30,
	 -30,  -30,  -30,  -30,  -30,  -30,  -30,  -30,  -30,  -30,  -30,  -30,  -30,  -30,  -30,  -30,
	 -30,  -30,  -30,  -30,  -30,  -30,  -30,  -30,  -30,  -30,  -30,  -30,  -30,  -30,  -30,  -30,
	 -30,  -30,  -29,  -29,  -29,  -29,  -29,  -29,  -29,  -29,  -29,  -29,  -29,  -29,  -29,  -29,
	 -29,  -29,  -29,  -29,  -29,  -29,  -29,  -28,  -28,  -28,  -28,  -28,  -28,  -28,  -28,  -28,
	 -28,  -28,  -28,  -28,  -28,  -28,  -27,  -27,  -27,  -27,  -27,  -27,  -27,  -27,  -27,  -27,
	 -27,  -27,  -26,  -26,  -26,  -26,  -26,  -26,  -26,  -26,  -26,  -26,  -26,  -25,  -25,  -25,
	 -25,  -25,  -25,  -25,  -25,  -25,  -24,  -24,  -24,  -24,  -24,  -24,  -24,  -24,  -24,  -23,
	 -23,  -23,  -23,  -23,  -23,  -23,  -23,  -23,  -22,  -22,  -22,  -22,  -22,  -22,  -22,  -21,
	 -21,  -21,  -21,  -21,  -21,  -21,  -21,  -20,  -20,  -20,  -20,  -20,  -20,  -20,  -19,  -19,
	 -19,  -19,  -19,  -19,  -19,  -18,  -18,  -18,  -18,  -18,  -18,  -17,  -17,  -17,  -17,  -17,
	 -17,  -17,  -16,  -16,  -16,  -16,  -16,  -16,  -15,  -15,  -15,  -15,  -15,  -15,  -14,  -14,
	 -14,  -14,  -14,  -14,  -13,  -13,  -13,  -13,  -13,  -13,  -12,  -12,  -12,  -12,  -12,  -12,
	 -11,  -11,  -11,  -11,  -11,  -11,  -10,  -10,  -10,  -10,  -10,   -9,   -9,   -9,   -9,   -9,
	  -9,   -8,   -8,   -8,   -8,   -8,   -7,   -7,   -7,   -7,   -7,   -7,   -6,   -6,   -6,   -6,
	  -6,   -5,   -5,   -5,   -5,   -5,   -5,   -4,   -4,   -4,   -4,   -4,   -3,   -3,   -3,   -3,
	  -3,   -2,   -2,   -2,   -2,   -2,   -2,   -1,   -1,   -1,   -1,   -1,    0,    0,    0,    0,
	   0,    1,    1,    1,    1,    1,    2,    2,    2,    2,    2,    2,    3,    3,    3,    3,
	   3,    4,    4,    4,    4,    4,    5,    5,    5,    5,    5,    5,    6,    6,    6,    6,
	   6,    7,    7,    7,    7,    7,    7,    8,    8,    8,    8,    8,    9,    9,    9,    9,
	   9,    9,   10,   10,   10,   10,   10,   11,   11,   11,   11,   11,   11,   12,   12,   12,
	  12,   12,   12,   13,   13,   13,   13,   13,   13,   14,   14,   14,   14,   14,   14,   15,
	  15,   15,   15,   15,   15,   16,   16,   16,   16,   16,   16,   17,   17,   17,   17,   17,
	  17,   17,   18,   18,   18,   18,   18,   18,   19,   19,   19,   19,   19,   19,   19,   20,
	  20,   20,   20,   20,   20,   20,   21,   21,   21,   21,   21,   21,   21,   21,   22,   22,
	  22,   22,   22,   22,   22,   23,   23,   23,   23,   23,   23,   23,   23,   23,   24,   24,
	  24,   24,   24,   24,   24,   24,   24,   25,   25,   25,   25,   25,   25,   25,   25,   25,
	  26,   26,   26,   26,   26,   26,   26,   26,   26,   26,   26,   27,   27,   27,   27,   27,
	  27,   27,   27,   27,   27,   27,   27,   28,   28,   28,   28,   28,   28,   28,   28,   28,
	  28,   28,   28,   28,   28,   28,   29,   29,   29,   29,   29,   29,   29,   29,   29,   29,
	  29,   29,   29,   29,   29,   29,   29,   29,   29,   29,   29,   30,   30,   30,   30,   30,
	  30,   30,   30,   30,   30,   30,   30,   30,   30,   30,   30,   30,   30,   30,   30,   30,
	  30,   30,   30,   30,   30,   30,   30,   30,
};

const int8_t g_circle_test_y[1000] = {
	   0,    0,    0,    1,    1,    1,    1,    1,    2,    2,    2,    2,    2,    2,    3,    3,
	   3,    3,    3,    4,    4,    4,    4,    4,    5,    5,    5,    5,    5,    5,    6,    6,
	   6,    6,    6,    7,    7,    7,    7,    7,    7,    8,    8,    8,    8,    8,    9,    9,
	   9,    9,    9,    9,   10,   10,   10,   10,   10,   11,   11,   11,   11,   11,   11,   12,
	  12,   12,   12,   12,   12,   13,   13,   13,   13,   13,   13,   14,   14,   14,   14,   14,
	  14,   15,   15,   15,   15,   15,   15,   16,   16,   16,   16,   16,   16,   17,   17,   17,
	  17,   17,   17,   17,   18,   18,   18,   18,   18,   18,   19,   19,   19,   19,   19,   19,
	  19,   20,   20,   20,   20,   20,   20,   20,   21,   21,   21,   21,   21,   21,   21,   21,
	  22,   22,   22,   22,   22,   22,   22,   23,   23,   23,   23,   23,   23,   23,   23,   23,
	  24,   24,   24,   24,   24,   24,   24,   24,   24,   25,   25,   25,   25,   25,   25,   25,
	  25,   25,   26,   26,   26,   26,   26,   26,   26,   26,   26,   26,   26,   27,   27,   27,
	  27,   27,   27,   27,   27,   27,   27,   27,   27,   28,   28,   28,   28,   28,   28,   28,
	  28,   28,   28,   28,   28,   28,   28,   28,   29,   29,   29,   29,   29,   29,   29,   29,
	  29,   29,   29,   29,   29,   29,   29,   29,   29,   29,   29,   29,   29,   30,   30,   30,
	  30,   30,   30,   30,   30,   30,   30,   30,   30,   30,   30,   30,   30,   30,   30,   30,
	  30,   30,   30,   30,   30,   30,   30,   30,   30,   30,   30,   30,   30,   30,   30,   30,
	  30,   30,   30,   30,   30,   30,   30,   30,   30,   30,   30,   30,   30,   30,   30,   30,
	  30,   30,   30,   30,   30,   30,   30,   30,   29,   29,   29,   29,   29,   29,   29,   29,
	  29,   29,   29,   29,   29,   29,   29,   29,   29,   29,   29,   29,   29,   28,   28,   28,
	  28,   28,   28,   28,   28,   28,   28,   28,   28,   28,   28,   28,   27,   27,   27,   27,
	  27,   27,   27,   27,   27,   27,   27,   27,   26,   26,   26,   26,   26,   26,   26,   26,
	  26,   26,   26,   25,   25,   25,   25,   25,   25,   25,   25,   25,   24,   24,   24,   24,
	  24,   24,   24,   24,   24,   23,   23,   23,   23,   23,   23,   23,   23,   23,   22,   22,
	  22,   22,   22,   22,   22,   21,   21,   21,   21,   21,   21,   21,   21,   20,   20,   20,
	  20,   20,   20,   20,   19,   19,   19,   19,   19,   19,   19,   18,   18,   18,   18,   18,
	  18,   17,   17,   17,   17,   17,   17,   17,   16,   16,   16,   16,   16,   16,   15,   15,
	  15,   15,   15,   15,   14,   14,   14,   14,   14,   14,   13,   13,   13,   13,   13,   13,
	  12,   12,   12,   12,   12,   12,   11,   11,   11,   11,   11,   11,   10,   10,   10,   10,
	  10,    9,    9,    9,    9,    9,    9,    8,    8,    8,    8,    8,    7,    7,    7,    7,
	   7,    7,    6,    6,    6,    6,    6,    5,    5,    5,    5,    5,    5,    4,    4,    4,
	   4,    4,    3,    3,    3,    3,    3,    2,    2,    2,    2,    2,    2,    1,    1,    1,
	   1,    1,    0,    0,    0,    0,    0,   -1,   -1,   -1,   -1,   -1,   -2,   -2,   -2,   -2,
	  -2,   -2,   -3,   -3,   -3,   -3,   -3,   -4,   -4,   -4,   -4,   -4,   -5,   -5,   -5,   -5,
	  -5,   -5,   -6,   -6,   -6,   -6,   -6,   -7,   -7,   -7,   -7,   -7,   -7,   -8,   -8,   -8,
	  -8,   -8,   -9,   -9,   -9,   -9,   -9,   -9,  -10,  -10,  -10,  -10,  -10,  -11,  -11,  -11,
	 -11,  -11,  -11,  -12,  -12,  -12,  -12,  -12,  -12,  -13,  -13,  -13,  -13,  -13,  -13,  -14,
	 -14,  -14,  -14,  -14,  -14,  -15,  -15,  -15,  -15,  -15,  -15,  -16,  -16,  -16,  -16,  -16,
	 -16,  -17,  -17,  -17,  -17,  -17,  -17,  -17,  -18,  -18,  -18,  -18,  -18,  -18,  -19,  -19,
	 -19,  -19,  -19,  -19,  -19,  -20,  -20,  -20,  -20,  -20,  -20,  -20,  -21,  -21,  -21,  -21,
	 -21,  -21,  -21,  -21,  -22,  -22,  -22,  -22,  -22,  -22,  -22,  -23,  -23,  -23,  -23,  -23,
	 -23,  -23,  -23,  -23,  -24,  -24,  -24,  -24,  -24,  -24,  -24,  -24,  -24,  -25,  -25,  -25,
	 -25,  -25,  -25,  -25,  -25,  -25,  -26,  -26,  -26,  -26,  -26,  -26,  -26,  -26,  -26,  -26,
	 -26,  -27,  -27,  -27,  -27,  -27,  -27,  -27,  -27,  -27,  -27,  -27,  -27,  -28,  -28,  -28,
	 -28,  -28,  -28,  -28,  -28,  -28,  -28,  -28,  -28,  -28,  -28,  -28,  -29,  -29,  -29,  -29,
	 -29,  -29,  -29,  -29,  -29,  -29,  -29,  -29,  -29,  -29,  -29,  -29,  -29,  -29,  -29,  -29,
	 -29,  -30,  -30,  -30,  -30,  -30,  -30,  -30,  -30,  -30,  -30,  -30,  -30,  -30,  -30,  -30,
	 -30,  -30,  -30,  -30,  -30,  -30,  -30,  -30,  -30,  -30,  -30,  -30,  -30,  -30,  -30,  -30,
	 -30,  -30,  -30,  -30,  -30,  -30,  -30,  -30,  -30,  -30,  -30,  -30,  -30,  -30,  -30,  -30,
	 -30,  -30,  -30,  -30,  -30,  -30,  -30,  -30,  -30,  -30,  -30,  -30,  -29,  -29,  -29,  -29,
	 -29,  -29,  -29,  -29,  -29,  -29,  -29,  -29,  -29,  -29,  -29,  -29,  -29,  -29,  -29,  -29,
	 -29,  -28,  -28,  -28,  -28,  -28,  -28,  -28,  -28,  -28,  -28,  -28,  -28,  -28,  -28,  -28,
	 -27,  -27,  -27,  -27,  -27,  -27,  -27,  -27,  -27,  -27,  -27,  -27,  -26,  -26,  -26,  -26,
	 -26,  -26,  -26,  -26,  -26,  -26,  -26,  -25,  -25,  -25,  -25,  -25,  -25,  -25,  -25,  -25,
	 -24,  -24,  -24,  -24,  -24,  -24,  -24,  -24,  -24,  -23,  -23,  -23,  -23,  -23,  -23,  -23,
	 -23,  -23,  -22,  -22,  -22,  -22,  -22,  -22,  -22,  -21,  -21,  -21,  -21,  -21,  -21,  -21,
	 -21,  -20,  -20,  -20,  -20,  -20,  -20,  -20,  -19,  -19,  -19,  -19,  -19,  -19,  -19,  -18,
	 -18,  -18,  -18,  -18,  -18,  -17,  -17,  -17,  -17,  -17,  -17,  -17,  -16,  -16,  -16,  -16,
	 -16,  -16,  -15,  -15,  -15,  -15,  -15,  -15,  -14,  -14,  -14,  -14,  -14,  -14,  -13,  -13,
	 -13,  -13,  -13,  -13,  -12,  -12,  -12,  -12,  -12,  -12,  -11,  -11,  -11,  -11,  -11,  -11,
	 -10,  -10,  -10,  -10,  -10,   -9,   -9,   -9,   -9,   -9,   -9,   -8,   -8,   -8,   -8,   -8,
	  -7,   -7,   -7,   -7,   -7,   -7,   -6,   -6,   -6,   -6,   -6,   -5,   -5,   -5,   -5,   -5,
	  -5,   -4,   -4,   -4,   -4,   -4,   -3,   -3,   -3,   -3,   -3,   -2,   -2,   -2,   -2,   -2,
	  -2,   -1,   -1,   -1,   -1,   -1,    0,    0,
};

const uint8_t g_zero_buf_20[20] = { 0 };           /* 0x2300E76C */

/* Initialized (.data) globals (LIFO -> 0x230109DC..0x230109DD) */
uint8_t           g_circle_div_x = 15U;              /* 0x230109DD */
uint8_t           g_circle_div_y = 15U;              /* 0x230109DC */

/* Zero-initialized (.bss) button / chord / optical state (LIFO -> 0x230180B4..0x23018134) */
uint32_t          g_btn_array[8];                    /* 0x23018114 */
uint32_t          g_btn_mask;                        /* 0x23018110 */
uint32_t          g_btn_virtual_mask;                /* 0x2301810C */
uint32_t          g_wake_evt_flags;                  /* 0x23018108 */
volatile uint8_t  g_optical_state[8];                /* 0x23018100 */
volatile uint32_t g_optical_isr_done;                /* 0x230180FC */
uint32_t          g_btn_raw_cur;                     /* 0x230180F8 */
uint32_t          g_btn_stable_mask;                 /* 0x230180F4 */
uint32_t          g_btn_deb_busy;                    /* 0x230180F0 */
uint32_t          g_btn_deb_diff;                    /* 0x230180EC */
uint32_t          g_btn_raw_prev;                    /* 0x230180E8 */
uint32_t          g_btn_raw_diff;                    /* 0x230180E4 */
uint32_t          g_btn_scan_step;                   /* 0x230180E0 */
uint32_t          g_btn_scan_idx;                    /* 0x230180DC */
uint32_t          g_btn_scan_bit;                    /* 0x230180D8 */
uint32_t          g_btn_deb_cnt[8];                  /* 0x230180B8 */
uint32_t          g_factory_rst_state;               /* 0x230180B4 */
uint8_t           g_optical_irq_mode;                /* 0x2301D887 */
uint8_t           g_optical_cal_flag;                /* 0x2301D886 */
uint8_t           g_btn_changed_flag;                /* 0x2301D885 */
uint8_t           g_chord_pair_lock;                 /* 0x2301D884 */
uint8_t           g_pair_hold_cnt;                   /* 0x2301D883 */
uint8_t           g_chord_hold_cnt;                  /* 0x2301D882 */
uint8_t           g_chord_prof_lock;                 /* 0x2301D881 */
uint8_t           g_chord_rst_released;              /* 0x2301D880 */
static uint8_t    g_usb_sysctrl_prev;
static uint8_t    s_btn_deferred_mask;
static uint8_t    s_mmb_prev_state;
static uint32_t   s_mmb_scroll_guard_8k;
volatile uint8_t __attribute__((weak)) g_sleep_btn_wake;

#define BTN_CHORD_BATT_GAUGE (BTN_MASK_PAIR | BTN_MASK_DPI) /* 0xA0 */

#define PIN_CNF_MASK        0xFFFCF0F0U
#define PIN_CNF_OUT_DIS     0x00000003U
#define PIN_CNF_IN_PULLUP   0x0000000CU
#define PIN_CNF_DIS_NOPULL  0x00000002U

typedef union {
    uint32_t raw;
    struct {
        uint32_t motion   : 1;
        uint32_t wheel    : 1;
        uint32_t reserved : 30;
    };
} p723_wake_evt_u;

typedef struct __attribute__((packed)) {
    uint16_t dx;
    uint16_t dy;
    uint8_t  buttons;
    int8_t   wheel : 6;
    uint8_t  flags : 2;
    uint8_t  tail[2];
} p723_mouse_pkt_bf_t;
_Static_assert(sizeof(p723_mouse_pkt_bf_t) == sizeof(p723_mouse_pkt8_t), "p723_mouse_pkt_bf_t size");

static inline int16_t sat_s16(int32_t v)
{
    if (v > 32767) {
        return 32767;
    }
    if (v < -32768) {
        return -32768;
    }
    return (int16_t)v;
}

static void chord_unlock_all(void)
{
    p723_sf_clear(P723_SF_BIT_CHORD_LOCK);
    g_chord_pair_lock = 0U;
    g_chord_hold_cnt = 0U;
    g_pair_hold_cnt = 0U;
    g_chord_prof_lock = 0U;
    if (g_factory_rst_state == 1U) {
        if (p723_sf_test(P723_SF_BIT_PAIRING) && (g_conn_mode & P723_CONN_BLE) != 0U) {
            led_set_pairing_mode(1U, 0U);
        } else {
            led_set_event_mode(0U, g_color_off);
        }
    }
    g_factory_rst_state = 0U;
    g_chord_rst_released = 0U;
}

typedef union {
    uint8_t raw;
    struct {
        uint8_t b0          : 1;
        uint8_t btn_changed : 1;
        uint8_t reserved    : 6;
    };
} p723_usb_dirty_u;

#define WAKE_EVT_VOL    (*(volatile p723_wake_evt_u *)&g_wake_evt_flags)
#define BTN_MASK_VOL    (*(volatile uint32_t *)&g_btn_mask)
#define BTN_VIRT_VOL    (*(volatile uint32_t *)&g_btn_virtual_mask)
#define XY_RING_WR_VOL  (*(volatile int32_t *)&g_xy_ring_wr)
#define XY_RING_RD_VOL  (*(volatile int32_t *)&g_xy_ring_rd)
#define XY_RING_VOL     ((volatile p723_xy_ring_t *)g_xy_ring)
#define USB_PKT_VOL     (*(volatile p723_mouse_pkt_t *)&g_usb_mouse_pkt)
#define USB_PKT_DX_VOL  (*(volatile int16_t *)(volatile void *)&g_usb_mouse_pkt.dx)
#define USB_PKT_DY_VOL  (*(volatile int16_t *)(volatile void *)&g_usb_mouse_pkt.dy)
#define USB_PKT_DX_S16  ((int16_t)(*(volatile uint16_t *)(volatile void *)&g_usb_mouse_pkt.dx))
#define USB_PKT_DY_S16  ((int16_t)(*(volatile uint16_t *)(volatile void *)&g_usb_mouse_pkt.dy))
#define USB_PKT_TAIL    ((volatile uint8_t *)&g_usb_mouse_pkt + 6)
#define LIVE_PKT_BF     (*(p723_mouse_pkt_bf_t *)&g_live_mouse_pkt)
#define USB_PROTO_VOL   (*(volatile uint8_t *)&g_usb_report_mode)
#define USB_DIRTY_BF    (*(volatile p723_usb_dirty_u *)&g_usb_mouse_dirty)
#define BURST_STATE_A8  ((p723_burst_state_t *)__builtin_assume_aligned(&g_burst_state, 8))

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
    uint16_t           checksum;
    p723_led_cfg_nat_t led_cfg;
    uint16_t           keymap[2][9];
    p723_dpi_xy_nat_t  dpi_stages[4];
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
} p723_profile_nat_t;

extern p723_profile_nat_t _profiles_nat[P723_NUM_PROFILES] __asm__("g_profiles_ram");

extern p723_burst_state_t g_burst_state __attribute__((aligned(8)));

/* 0x23003FD4..0x23004090 (188 B) */
void buttons_gpio_init(void)
{
    NRF_P1->OUTCLR = BIT(4);
    NRF_P1->PIN_CNF[4] = (NRF_P1->PIN_CNF[4] & PIN_CNF_MASK) | PIN_CNF_OUT_DIS;

    NRF_P1->OUTCLR = BIT(5);
    NRF_P1->PIN_CNF[5] = (NRF_P1->PIN_CNF[5] & PIN_CNF_MASK) | PIN_CNF_OUT_DIS;

    NRF_P0->PIN_CNF[0] = (NRF_P0->PIN_CNF[0] & PIN_CNF_MASK) | PIN_CNF_IN_PULLUP;
    NRF_P0->PIN_CNF[1] = (NRF_P0->PIN_CNF[1] & PIN_CNF_MASK) | PIN_CNF_IN_PULLUP;
    NRF_P0->PIN_CNF[4] = (NRF_P0->PIN_CNF[4] & PIN_CNF_MASK) | PIN_CNF_IN_PULLUP;
    NRF_P0->PIN_CNF[5] = (NRF_P0->PIN_CNF[5] & PIN_CNF_MASK) | PIN_CNF_IN_PULLUP;
    NRF_P0->PIN_CNF[6] = (NRF_P0->PIN_CNF[6] & PIN_CNF_MASK) | PIN_CNF_IN_PULLUP;
    NRF_P0->PIN_CNF[3] = (NRF_P0->PIN_CNF[3] & PIN_CNF_MASK) | PIN_CNF_IN_PULLUP;
    NRF_P0->PIN_CNF[2] = (NRF_P0->PIN_CNF[2] & PIN_CNF_MASK) | PIN_CNF_IN_PULLUP;
    NRF_P0->PIN_CNF[8] = (NRF_P0->PIN_CNF[8] & PIN_CNF_MASK) | PIN_CNF_IN_PULLUP;
    NRF_P0->PIN_CNF[7] = (NRF_P0->PIN_CNF[7] & PIN_CNF_MASK) | PIN_CNF_IN_PULLUP;
}

/* 0x23004090..0x230046D4 (1604 B) */
void buttons_combo_dpi_pair(void)
{
    /* Pair / BLE 3-Host Slot / Battery % Gauge button (P0.7 = 0x80) across all modes */
    if (g_chord_pair_lock == 0U) {
        if (BTN_MASK_VOL == BTN_MASK_PAIR) {
            if (p723_sf_test(P723_SF_BIT_PAIRING)) {
                if ((g_conn_mode & P723_CONN_USB) == 0U) {
                    g_pair_hold_cnt++;
                }
            } else if (g_pair_hold_cnt <= 29U) {
                if ((g_conn_mode & P723_CONN_MASK) == P723_CONN_RF24G) {
                    buttons_wheel_sub_23005b98();
                }
                g_pair_hold_cnt++;
                if (g_pair_hold_cnt > 29U) {
                    if ((g_conn_mode & P723_CONN_RF24G) != 0U) {
                    } else if ((g_conn_mode & P723_CONN_BLE) != 0U) {
                        ble_start_cancelable_pair();
                    }
                }
            }
        } else if (BTN_MASK_VOL == 0U) {
            if ((g_conn_mode & P723_CONN_BLE) != 0U && g_pair_hold_cnt != 0U && g_ble_pair_blocked == 0U) {
                uint8_t next_slot = (uint8_t)(g_ble_slot_idx + 1U);
                g_ble_slot_idx = (next_slot >= 3U) ? 0U : next_slot;
                /* Cancel any expiring 60s pair timeout before starting LED mode 9 commit */
                p723_sf_clear(P723_SF_BIT_PAIRING);
                g_pair_timeout_cnt = 0U;
                mram_write_active_slot(&g_ble_slot_idx);
                led_set_event_mode(9U, g_ble_slot_colors[g_ble_slot_idx]);
            } else if ((g_conn_mode & (P723_CONN_RF24G | P723_CONN_USB)) != 0U &&
                       !p723_sf_test(P723_SF_BIT_PAIRING) &&
                       g_pair_hold_cnt >= 1U && g_pair_hold_cnt < 10U) {
                /* Short-tap PAIR (< 1.0 s) on release shows instant Battery % HSV gauge */
                led_trigger_batt_gauge();
            }
            g_ble_pair_blocked = 0U;
            g_pair_hold_cnt = 0U;
        }
    }

    if (p723_sf_test(P723_SF_BIT_PAIRING)) {
        if (g_factory_rst_state == 2U && !p723_sf_test(P723_SF_BIT_FACTORY_LOCK2)) {
            if ((g_conn_mode & P723_CONN_RF24G) != 0U) {
            } else if ((g_conn_mode & P723_CONN_BLE) != 0U) {
                led_set_pairing_mode(1U, 0U);
            }
            g_factory_rst_state = 3U;
        }

        if (BTN_MASK_VOL == 0U) {
            if (g_chord_pair_lock != 0U) {
                g_chord_pair_lock = 0U;
                g_pair_hold_cnt = 0U;
            }
            if (g_factory_rst_state == 1U) {
                if ((g_conn_mode & P723_CONN_RF24G) != 0U) {
                } else if ((g_conn_mode & P723_CONN_BLE) != 0U) {
                    led_set_pairing_mode(1U, 0U);
                }
                g_factory_rst_state = 0U;
                g_chord_hold_cnt = 0U;
            } else if (g_factory_rst_state == 3U) {
                g_factory_rst_state = 0U;
                g_chord_hold_cnt = 0U;
            }
        }

        if (BTN_MASK_VOL != BTN_CHORD_FACTORY_RST) {
            if (g_factory_rst_state == 1U) {
                if ((g_conn_mode & P723_CONN_RF24G) != 0U) {
                } else if ((g_conn_mode & P723_CONN_BLE) != 0U) {
                    led_set_pairing_mode(1U, 0U);
                }
                g_factory_rst_state = 0U;
                g_chord_hold_cnt = 0U;
            }
            return;
        }
    }

    if (p723_sf_test(P723_SF_BIT_CHORD_LOCK) && BTN_MASK_VOL == 0U) {
        chord_unlock_all();
    } else if (g_factory_rst_state == 1U && BTN_MASK_VOL != BTN_CHORD_FACTORY_RST) {
        g_chord_hold_cnt = 0U;
        led_set_event_mode(0U, g_color_off);
        g_factory_rst_state = 0U;
        g_chord_rst_released = 1U;
    } else if (g_chord_prof_lock != 0U && BTN_MASK_VOL != BTN_CHORD_PROFILE_NEXT) {
        g_chord_prof_lock = 0U;
        g_chord_hold_cnt = 0U;
    } else {
        switch (BTN_MASK_VOL) {
        case BTN_CHORD_FACTORY_RST: /* 0x27: LMB + RMB + MID + DPI = 3s Factory Reset */
            if (g_factory_mode_flag == 1U || p723_sf_test(P723_SF_BIT_DEMO_OPT_TEST)) {
                if (g_factory_rst_state == 0U) {
                    led_set_event_mode(0x0BU, g_color_rst_red);
                    g_factory_rst_state = 1U;
                }
                if (g_chord_hold_cnt <= 29U) {
                    g_chord_hold_cnt++;
                    if (g_chord_hold_cnt == 30U) {
                        profiles_sub_230008d8();
                        g_factory_rst_state = 2U;
                        led_set_event_mode(0x0CU, g_color_rst_green);
                    }
                }
                p723_sf_set(P723_SF_BIT_CHORD_LOCK);
            } else {
                g_chord_hold_cnt = 0U;
            }
            break;

        case BTN_MASK_DPI: /* 0x20: DPI-on-the-Scroll 3s hold */
            if (p723_sf_test(P723_SF_BIT_PAIRING) ||
                p723_sf_test(P723_SF_BIT_CUTOFF_DIAG) ||
                p723_sf_test(P723_SF_BIT_CHORD_LOCK)) {
                g_chord_hold_cnt = 0U;
                break;
            }
            if (g_chord_hold_cnt <= 29U) {
                g_chord_hold_cnt++;
                if (g_chord_hold_cnt == 30U) {
                    p723_sf_set(P723_SF_BIT_DPI_SLEEP_LCK);
                    uint32_t p_idx = g_sys_cfg.active_profile;
                    uint32_t s_idx = g_sys_cfg.active_dpi_stage;
                    if (p_idx >= P723_NUM_PROFILES) {
                        p_idx = 0U;
                    }
                    if (s_idx >= 4U) {
                        s_idx = 0U;
                    }
                    const p723_rgb_t *col = (const p723_rgb_t *)((const uint8_t *)&g_profiles_ram[0].dpi_colors[0]
                                            + ((p_idx + (p_idx << 6)) << 1) + s_idx * 3U);
                    p723_sf_set(P723_SF_BIT_CHORD_LOCK);
                    led_enter_meter_mode(*col);
                    led_set_meter_value((uint32_t)g_sys_cfg.active_dpi.x + 1U, g_sensor_max_dpi);
                    break;
                }
                if (p723_sf_test(P723_SF_BIT_DPI_SLEEP_LCK)) {
                    p723_sf_clear(P723_SF_BIT_DPI_SLEEP_LCK);
                    p723_sf_set(P723_SF_BIT_CHORD_LOCK);
                    bool zm = p723_sf_test(P723_SF_BIT_ZONE_MODE);
                    p723_dpi_xy_nat_t dpi = *(const p723_dpi_xy_nat_t *)&g_sys_cfg.active_dpi;
                    uint32_t p_idx = g_sys_cfg.active_profile;
                    uint32_t s_idx = g_sys_cfg.active_dpi_stage;
                    if (p_idx >= P723_NUM_PROFILES) {
                        p_idx = 0U;
                    }
                    if (s_idx >= 4U) {
                        s_idx = 0U;
                    }
                    if (zm) {
                        *(p723_dpi_xy_nat_t *)&g_zone_cfg.dpi = dpi;
                        g_zone_cfg.checksum = crc16_calc(0U, &g_zone_cfg.led_cfg, 0x3EU);
                        mram_write_extra_cfg(&g_zone_cfg);
                    } else {
                        _profiles_nat[p_idx].dpi_stages[s_idx] = dpi;
                        for (uint8_t i = 0U; i < P723_NUM_PROFILES; i++) {
                            _profiles_nat[i].checksum = crc16_calc(i, &_profiles_nat[i].led_cfg, 0x80U);
                        }
                        mram_write_profiles_blob(_profiles_nat);
                    }
                    const p723_rgb_t *col = (const p723_rgb_t *)((const uint8_t *)&g_profiles_ram[0].dpi_colors[0]
                                            + p_idx * P723_PROFILE_STRIDE + s_idx * 3U);
                    led_set_event_mode(4U, *col);
                    vendor_notify_dpi_stage(g_sys_cfg.active_dpi_stage, g_sys_cfg.active_dpi.x, g_sys_cfg.active_dpi.y);
                }
            }
            break;

        case BTN_CHORD_PROFILE_NEXT: /* 0x24: DPI + Middle = Next Profile */
            if (g_led_override_flag != 0U) {
                break;
            }
            if (*(volatile uint8_t *)&g_chord_rst_released != 0U) {
                break;
            }
            if (g_chord_prof_lock == 0U) {
                g_chord_prof_lock = 1U;
                if (g_sys_cfg.active_profile < g_sys_cfg.num_profiles - 1) {
                    profiles_sub_23003448((uint8_t)(g_sys_cfg.active_profile + 1U), 1U);
                } else {
                    profiles_sub_23003448(0U, 1U);
                }
                if ((g_conn_mode & P723_CONN_BLE) == 0U) {
                    led_set_event_mode(4U, g_profile_colors_ptr[g_sys_cfg.active_profile]);
                }
            }
            p723_sf_set(P723_SF_BIT_CHORD_LOCK);
            g_chord_hold_cnt = 0U;
            break;

        case BTN_CHORD_ZONE_TOGGLE: /* 0x38: DPI + BACK + FWD = 3s Zone Mode toggle */
            if (p723_sf_test(P723_SF_BIT_PAIRING) ||
                p723_sf_test(P723_SF_BIT_CUTOFF_DIAG) ||
                (g_conn_mode & P723_CONN_RF24G) == 0U) {
                g_chord_hold_cnt = 0U;
                break;
            }
            if (g_chord_hold_cnt <= 29U) {
                g_chord_hold_cnt++;
                if (g_chord_hold_cnt == 30U) {
                    p723_sf_set(P723_SF_BIT_CHORD_LOCK);
                    uint8_t z = 1U;
                    if (!p723_sf_test(P723_SF_BIT_ZONE_MODE)) {
                        led_set_event_mode(0x0DU, g_color_rst_red);
                        mram_write_meta_flag(3U, &z);
                        profiles_sub_23000680(1U, 1U);
                        profile_apply(g_sys_cfg.active_profile);
                    } else {
                        z = 0U;
                        led_set_event_mode(0x0EU, g_color_zone_blue);
                        mram_write_meta_flag(3U, &z);
                        profiles_sub_23000680(0U, 1U);
                        profile_apply(g_sys_cfg.active_profile);
                    }
                }
            }
            break;

        case BTN_CHORD_POLL_CYCLE: /* 0x88: PAIR + BACK = Cycle Polling Rate */
            if (g_chord_hold_cnt == 0U) {
                g_chord_hold_cnt = 1U;
                profiles_sub_23000954();
            }
            p723_sf_set(P723_SF_BIT_CHORD_LOCK);
            g_chord_pair_lock = 1U;
            break;

        case BTN_CHORD_LOD_TOGGLE: /* 0x90: PAIR + FWD = Toggle LOD 1mm/2mm */
            if (g_chord_hold_cnt == 0U) {
                g_chord_hold_cnt = 1U;
                profiles_sub_23000404();
            }
            p723_sf_set(P723_SF_BIT_CHORD_LOCK);
            g_chord_pair_lock = 1U;
            break;

        case BTN_CHORD_BATT_GAUGE: /* 0xA0: PAIR + DPI = Instant Battery % HSV Gauge (all modes) */
            if (g_chord_pair_lock == 0U) {
                led_trigger_batt_gauge();
            }
            g_chord_hold_cnt = 1U;
            p723_sf_set(P723_SF_BIT_CHORD_LOCK);
            g_chord_pair_lock = 1U;
            break;

        default:
            g_chord_hold_cnt = 0U;
            break;
        }
    }
}

/* 0x230046D4..0x230047C8 (244 B) */
void optical_latency_test(uint8_t out_us[2])
{
    uint8_t buf[2] = { 0xFFU, 0xFFU };

    unsigned int key = irq_lock();

    NRF_P1->OUTSET = BIT(4);
    NRF_P1->OUTSET = BIT(5);

    NRF_TIMER131->TASKS_STOP = 1U;
    NRF_TIMER131->TASKS_CLEAR = 1UL;
    NRF_TIMER131->EVENTS_COMPARE[0] = 0U;
    (void)NRF_TIMER131->EVENTS_COMPARE[0];
    NRF_TIMER131->CC[0] = 0xFFU;
    NRF_TIMER131->TASKS_START = 1U;

    do {
        if ((NRF_P0->IN & BIT(4)) == 0U && buf[0] == 0xFFU) {
            NRF_TIMER131->TASKS_CAPTURE[1] = 1U;
            buf[0] = (uint8_t)NRF_TIMER131->CC[1];
        }
        if ((NRF_P0->IN & BIT(5)) == 0U && buf[1] == 0xFFU) {
            NRF_TIMER131->TASKS_CAPTURE[1] = 1U;
            buf[1] = (uint8_t)NRF_TIMER131->CC[1];
        }
        if (buf[0] != 0xFFU && buf[1] != 0xFFU) {
            NRF_TIMER131->TASKS_STOP = 1U;
            break;
        }
    } while (NRF_TIMER131->EVENTS_COMPARE[0] == 0U);

    NRF_TIMER131->TASKS_STOP = 1U;
    NRF_TIMER131->EVENTS_COMPARE[0] = 0U;
    (void)NRF_TIMER131->EVENTS_COMPARE[0];
    NRF_TIMER131->TASKS_CLEAR = 1UL;
    NVIC_ClearPendingIRQ(TIMER131_IRQn);

    NRF_P1->OUTCLR = BIT(4);
    NRF_P1->OUTCLR = BIT(5);

    irq_unlock(key);

    memcpy(out_us, buf, sizeof(buf));
}

/* 0x230047C8..0x230047CC (4 B) */
void buttons_wheel_sub_230047c8(nrfx_gpiote_pin_t pin, nrfx_gpiote_trigger_t trigger, void *ctx)
{
    (void)trigger;
    (void)ctx;

    /* Sleep-mode mechanical button wake (Middle=P0.6, Back=P0.3, Fwd=P0.2, Pair=P0.7, DPI=P0.8).
     * Never touch g_btn_virtual_mask and ignore optical pins P0.4/P0.5 (polled via IR strobe).
     */
    if (g_in_sleep_thread != 0U &&
        (pin == 2U || pin == 3U || pin == 6U || pin == 7U || pin == 8U)) {
        g_sleep_btn_wake = 1U;
    }
}

/* 0x230047CC..0x23004810 (68 B) */
void buttons_wheel_sub_230047cc(nrfx_gpiote_pin_t pin, nrfx_gpiote_trigger_t trigger, void *ctx)
{
    (void)pin;
    (void)trigger;
    (void)ctx;

    if (g_in_sleep_thread == 0U && (g_conn_mode & P723_CONN_BLE) != 0U) {
        wheel_quadrature_step_isr();
        return;
    }

    WAKE_EVT_VOL.wheel |= !nrfx_gpiote_in_is_set(0U);
    WAKE_EVT_VOL.wheel |= !nrfx_gpiote_in_is_set(1U);
    if (g_in_sleep_thread != 0U) {
        g_sleep_btn_wake = 1U;
    }
}

/* 0x23004810..0x23004860 (80 B) */
void buttons_wheel_sub_23004810(nrfx_gpiote_pin_t pin, nrfx_gpiote_trigger_t trigger, void *ctx)
{
    (void)pin;
    (void)trigger;
    (void)ctx;

    if (!nrfx_gpiote_in_is_set(0x4AU)) {
        g_sensor_motion_flag = 1U;
        g_sensor_motion_cnt = 30U;
        if (g_rf_micronap_active != 0U) {
            nrfx_gpiote_trigger_disable(&g_gpiote130_inst, 0x4AU);
            polling_micronap_wake_isr();
            return;
        }
        if (g_factory_mode_flag == 1U) {
            nrfx_gpiote_trigger_disable(&g_gpiote130_inst, 0x4AU);
        } else {
            WAKE_EVT_VOL.motion |= 1U;
        }
    }
}

void motion_gpiote_micronap_ctrl(uint8_t enable)
{
    if (enable != 0U) {
        nrfx_gpiote_trigger_enable(&g_gpiote130_inst, 0x4AU, true);
    } else {
        nrfx_gpiote_trigger_disable(&g_gpiote130_inst, 0x4AU);
    }
}

void wheel_gpiote_ble_ctrl(uint8_t enable)
{
    if (enable != 0U) {
        nrfx_gpiote_trigger_enable(&g_gpiote130_inst, 0U, true);
        nrfx_gpiote_trigger_enable(&g_gpiote130_inst, 1U, true);
    } else {
        nrfx_gpiote_trigger_disable(&g_gpiote130_inst, 0U);
        nrfx_gpiote_trigger_disable(&g_gpiote130_inst, 1U);
    }
}

/* 0x23004860..0x23004A4C (492 B) */
void gpiote130_wakeup_init(void)
{
    IRQ_CONNECT(GPIOTE130_IRQn, 4, nrfx_isr, nrfx_gpiote_130_irq_handler, 0);
    nrfx_gpiote_init(&g_gpiote130_inst, 4U);

    nrf_gpio_pin_pull_t pull_btn = NRF_GPIO_PIN_PULLUP;
    nrfx_gpiote_trigger_config_t trig_btn = {
        .trigger = NRFX_GPIOTE_TRIGGER_HITOLO,
        .p_in_channel = NULL,
    };
    nrfx_gpiote_handler_config_t hdl_btn = {
        .handler = buttons_wheel_sub_230047c8,
        .p_context = NULL,
    };
    nrfx_gpiote_input_pin_config_t cfg_btn = {
        .p_pull_config = &pull_btn,
        .p_trigger_config = &trig_btn,
        .p_handler_config = &hdl_btn,
    };

    nrf_gpio_pin_pull_t pull_mot = NRF_GPIO_PIN_PULLUP;
    nrfx_gpiote_trigger_config_t trig_mot = {
        .trigger = NRFX_GPIOTE_TRIGGER_HITOLO,
        .p_in_channel = NULL,
    };
    nrfx_gpiote_handler_config_t hdl_mot = {
        .handler = buttons_wheel_sub_23004810,
        .p_context = NULL,
    };
    nrfx_gpiote_input_pin_config_t cfg_mot = {
        .p_pull_config = &pull_mot,
        .p_trigger_config = &trig_mot,
        .p_handler_config = &hdl_mot,
    };

    nrf_gpio_pin_pull_t pull_whl = NRF_GPIO_PIN_NOPULL;
    nrfx_gpiote_trigger_config_t trig_whl = {
        .trigger = NRFX_GPIOTE_TRIGGER_TOGGLE,
        .p_in_channel = NULL,
    };
    nrfx_gpiote_handler_config_t hdl_whl = {
        .handler = buttons_wheel_sub_230047cc,
        .p_context = NULL,
    };
    nrfx_gpiote_input_pin_config_t cfg_whl = {
        .p_pull_config = &pull_whl,
        .p_trigger_config = &trig_whl,
        .p_handler_config = &hdl_whl,
    };

    /* Mode switch P0.11 (BLE) and P0.10 (RF) */
    NRF_P0->PIN_CNF[11] = (NRF_P0->PIN_CNF[11] & PIN_CNF_MASK) | PIN_CNF_IN_PULLUP;
    NRF_P0->PIN_CNF[10] = (NRF_P0->PIN_CNF[10] & PIN_CNF_MASK) | PIN_CNF_IN_PULLUP;

    /* RGB LED power rail P1.3 & optical IR emitters P1.4, P1.5 */
    NRF_P1->OUTCLR = BIT(3);
    NRF_P1->PIN_CNF[3] = (NRF_P1->PIN_CNF[3] & PIN_CNF_MASK) | PIN_CNF_OUT_DIS;
    NRF_P1->OUTCLR = BIT(4);
    NRF_P1->PIN_CNF[4] = (NRF_P1->PIN_CNF[4] & PIN_CNF_MASK) | PIN_CNF_OUT_DIS;
    NRF_P1->OUTCLR = BIT(5);
    NRF_P1->PIN_CNF[5] = (NRF_P1->PIN_CNF[5] & PIN_CNF_MASK) | PIN_CNF_OUT_DIS;

    /* TIMER131 (IRQ 419 = 0x1A3) 1 MHz optical strobe timer setup */
    IRQ_DIRECT_CONNECT(TIMER131_IRQn, 3, timer130_optical_isr, 0);
    NVIC_ClearPendingIRQ(TIMER131_IRQn);
    arch_irq_enable(TIMER131_IRQn);

    NRF_TIMER131->MODE &= ~3U;
    NRF_TIMER131->BITMODE &= ~3U;
    NRF_TIMER131->PRESCALER = 4U;
    NRF_TIMER131->SHORTS |= (BIT(0) | BIT(16));
    NRF_TIMER131->INTENSET = BIT(16);
    NRF_TIMER131->EVENTS_COMPARE[0] = 0U;
    (void)NRF_TIMER131->EVENTS_COMPARE[0];
    NRF_TIMER131->TASKS_CLEAR = 1U;

    /* Configure wheel A/B and buttons on GPIOTE130 */
    nrfx_gpiote_input_configure(&g_gpiote130_inst, 0U, &cfg_whl);
    nrfx_gpiote_input_configure(&g_gpiote130_inst, 1U, &cfg_whl);
    nrfx_gpiote_input_configure(&g_gpiote130_inst, 4U, &cfg_btn);
    nrfx_gpiote_input_configure(&g_gpiote130_inst, 5U, &cfg_btn);
    nrfx_gpiote_input_configure(&g_gpiote130_inst, 6U, &cfg_btn);
    nrfx_gpiote_input_configure(&g_gpiote130_inst, 3U, &cfg_btn);
    nrfx_gpiote_input_configure(&g_gpiote130_inst, 2U, &cfg_btn);
    nrfx_gpiote_input_configure(&g_gpiote130_inst, 8U, &cfg_btn);
    nrfx_gpiote_input_configure(&g_gpiote130_inst, 7U, &cfg_btn);

    /* Port 2: CHG_STAT P2.2, VBUS P2.3, SENSOR_NRESET P2.9 high, MOTION P2.10 (0x4A) */
    NRF_P2->PIN_CNF[2] &= PIN_CNF_MASK;
    NRF_P2->PIN_CNF[3] &= PIN_CNF_MASK;
    NRF_P2->PIN_CNF[9] = (NRF_P2->PIN_CNF[9] & PIN_CNF_MASK) | PIN_CNF_OUT_DIS;
    NRF_P2->OUTSET = BIT(9);
    nrfx_gpiote_input_configure(&g_gpiote130_inst, 0x4AU, &cfg_mot);
}

/* 0x23004A4C..0x23004A58 (12 B) */
uint8_t buttons_wheel_sub_23004a4c(void)
{
    return g_optical_cal_flag;
}

/* 0x23004A58..0x23004A9C (68 B) */
void buttons_wheel_sub_23004a58(void)
{
    NRF_P1->OUTCLR = BIT(7);
    NRF_P1->PIN_CNF[7] = (NRF_P1->PIN_CNF[7] & PIN_CNF_MASK) | PIN_CNF_DIS_NOPULL;

    NRF_P1->OUTCLR = BIT(8);
    NRF_P1->PIN_CNF[8] = (NRF_P1->PIN_CNF[8] & PIN_CNF_MASK) | PIN_CNF_DIS_NOPULL;

    NRF_P1->OUTCLR = BIT(9);
    NRF_P1->PIN_CNF[9] = (NRF_P1->PIN_CNF[9] & PIN_CNF_MASK) | PIN_CNF_DIS_NOPULL;
}

/* 0x23004A9C..0x23004AD4 (56 B) */
void optical_strobe_13us_start(uint8_t sync_delay)
{
    NRF_P1->OUTSET = BIT(4);
    NRF_P1->OUTSET = BIT(5);

    if (sync_delay != 0U) {
        delay_us_busy(15U);
        return;
    }

    NRF_TIMER131->TASKS_STOP = 1U;
    NRF_TIMER131->TASKS_CLEAR = 1UL;
    NRF_TIMER131->EVENTS_COMPARE[0] = 0U;
    (void)NRF_TIMER131->EVENTS_COMPARE[0];
    NVIC_ClearPendingIRQ(TIMER131_IRQn);
    (void)__atomic_fetch_and(&g_optical_isr_done, ~1U, __ATOMIC_SEQ_CST);

    g_optical_irq_mode = 1U;
    NRF_TIMER131->CC[0] = 13U;
    NRF_TIMER131->TASKS_START = 1U;
}

/* 0x23004AD4..0x23004AE0 (12 B) */
void optical_cal_flag_set(void)
{
    g_optical_cal_flag = 1U;
}

/* 0x23004AE0..0x23004B64 (132 B) — Direct ISR for TIMER131 (IRQ 419) */
void __attribute__((interrupt("IRQ"))) timer130_optical_isr(void)
{
    if ((NRF_TIMER131->INTENSET & BIT(16)) != 0U && NRF_TIMER131->EVENTS_COMPARE[0] != 0U) {
        NRF_TIMER131->EVENTS_COMPARE[0] = 0U;
        (void)NRF_TIMER131->EVENTS_COMPARE[0];

        g_optical_state[0] = (uint8_t)((~(NRF_P0->IN >> 4)) & 1U);
        g_optical_state[1] = (uint8_t)((~(NRF_P0->IN >> 5)) & 1U);

        NRF_P1->OUTCLR = BIT(4);
        NRF_P1->OUTCLR = BIT(5);

        __atomic_fetch_or(&g_optical_isr_done, 1U, __ATOMIC_SEQ_CST);
    }

    _arch_isr_direct_pm();
    z_arm_int_exit();
}

/* 0x23004B64..0x23004BD0 (108 B) */
void buttons_wheel_sub_23004b64(uint8_t enable)
{
    if (enable != 0U) {
        nrfx_gpiote_trigger_enable(&g_gpiote130_inst, 4U, true);
        nrfx_gpiote_trigger_enable(&g_gpiote130_inst, 5U, true);
        nrfx_gpiote_trigger_enable(&g_gpiote130_inst, 6U, true);
        nrfx_gpiote_trigger_enable(&g_gpiote130_inst, 3U, true);
        nrfx_gpiote_trigger_enable(&g_gpiote130_inst, 2U, true);
    } else {
        nrfx_gpiote_trigger_disable(&g_gpiote130_inst, 4U);
        nrfx_gpiote_trigger_disable(&g_gpiote130_inst, 5U);
        nrfx_gpiote_trigger_disable(&g_gpiote130_inst, 6U);
        nrfx_gpiote_trigger_disable(&g_gpiote130_inst, 3U);
        nrfx_gpiote_trigger_disable(&g_gpiote130_inst, 2U);
    }
}

/* 0x23004BD0..0x23004C10 (64 B) */
void buttons_wheel_sub_23004bd0(void)
{
    uint32_t zeros[8];
    int32_t zero_w;

    memset(zeros, 0, sizeof(zeros));
    zero_w = 0;
    keymap_hid_dispatch(zeros, NULL, NULL, 0U, 0U);
    keymap_hid_dispatch(NULL, &zero_w, NULL, 0U, 0U);
    keymap_hid_dispatch(NULL, NULL, &zero_w, 0U, 0U);
}

/* 0x23004C10..0x23004C74 (100 B) */
void buttons_wheel_sub_23004c10(void)
{
    if (g_optical_irq_mode != 0U) {
        g_optical_irq_mode = 0U;
        while ((__atomic_fetch_and(&g_optical_isr_done, ~1U, __ATOMIC_SEQ_CST) & 1U) == 0U) {
        }
    } else {
        g_optical_state[0] = (uint8_t)((~(NRF_P0->IN >> 4)) & 1U);
        g_optical_state[1] = (uint8_t)((~(NRF_P0->IN >> 5)) & 1U);
        NRF_P1->OUTCLR = BIT(4);
        NRF_P1->OUTCLR = BIT(5);
    }
}

/* 0x23004C74..0x23004FC0 (844 B) */
void buttons_scan_debounce(uint32_t deb_ticks, uint32_t step)
{
    buttons_wheel_sub_23004c10();

    uint32_t dec_step;
    if (g_in_sleep_thread != 0U) {
        dec_step = (step != 0U) ? step : 1U;
    } else {
        dec_step = (g_poll_step_8k != 0U) ? g_poll_step_8k
                                          : ((step != 0U) ? step : 1U);
    }

    if (s_mmb_scroll_guard_8k != 0U) {
        if (s_mmb_scroll_guard_8k > dec_step) {
            s_mmb_scroll_guard_8k -= dec_step;
        } else {
            s_mmb_scroll_guard_8k = 0U;
        }
    }

    uint16_t hw = (uint16_t)((uint32_t)g_optical_state[0]
        | ((uint32_t)g_optical_state[1] << 1)
        | (((~(NRF_P0->IN >> 6)) << 2) & BTN_MASK_MID)
        | (((~(NRF_P0->IN >> 3)) << 3) & BTN_MASK_BACK)
        | (((~(NRF_P0->IN >> 2)) << 4) & BTN_MASK_FWD)
        | (((~(NRF_P0->IN >> 8)) << 5) & BTN_MASK_DPI)
        | (((~(NRF_P0->IN >> 7)) << 7) & BTN_MASK_PAIR));
    uint32_t raw = (uint32_t)hw | g_btn_virtual_mask;

    uint32_t deb_diff = (g_btn_stable_mask ^ raw) & ~g_btn_deb_busy;
    uint32_t raw_diff = g_btn_raw_prev ^ raw;

    g_btn_raw_diff = raw_diff;
    g_btn_deb_diff = deb_diff;
    g_btn_raw_cur = raw;

    if ((raw_diff | deb_diff) != 0U) {
        g_btn_raw_prev = raw;
    } else if (g_btn_deb_busy == 0U) {
        if (s_mmb_scroll_guard_8k != 0U) {
            unsigned int wkey = irq_lock();
            g_wheel_delta = 0;
            irq_unlock(wkey);
        }
        return;
    }

    /* Exact 8 kHz (125 us) timers across 8k/4k/2k/1k/2ms Micro-Nap/400Hz BLE */
    uint32_t mech_ticks;
    uint32_t opt_ticks;
    uint32_t slam_ticks;
    if (g_in_sleep_thread != 0U) {
        mech_ticks = (deb_ticks != 0U) ? deb_ticks : 1U;
        opt_ticks  = 1U;
        slam_ticks = 1U;
    } else {
        uint32_t base_8k = (uint32_t)profiles_sub_230008a4();
        mech_ticks = (base_8k >= 32U) ? base_8k : 32U; /* 4..32 ms (12 ms default) */
        opt_ticks  = base_8k >> 2;                     /* 1..8 ms (3 ms default) */
        if (opt_ticks < 8U) {
            opt_ticks = 8U;
        }
        slam_ticks = 48U;                              /* exact 6.0 ms */
    }

    g_btn_scan_step = dec_step;
    g_btn_changed_flag = 0U;
    g_btn_scan_idx = 0U;
    g_btn_scan_bit = 1U;

    while ((int32_t)g_btn_scan_idx <= 7) {
        uint32_t idx = g_btn_scan_idx;
        uint32_t bit = g_btn_scan_bit;

        if ((g_btn_deb_diff & bit) != 0U) {
            if (g_opt_deb_en == 0U || g_btn_array[idx] != 0U || g_opt_deb_bypass != 0U) {
                uint32_t pressed = ((g_btn_raw_cur & bit) != 0U) ? 1U : 0U;
                s_btn_deferred_mask &= (uint8_t)(~bit);
                g_btn_changed_flag = 1U;
                g_btn_array[idx] = pressed;
                g_btn_stable_mask = (g_btn_stable_mask & ~bit) | (pressed << idx);
                if (idx <= 4U && (g_conn_mode & P723_CONN_BLE) != 0U) {
                    g_btn_edge_ble_flush = 1U;
                }
                if (pressed != 0U) {
                    led_reactive_trigger();
                    click_counter_inc(g_btn_scan_idx);
                }
            } else {
                /* Post-lift press edge deferred (slam-click protection for all buttons 0..7) */
                s_btn_deferred_mask |= (uint8_t)bit;
            }
        }

        idx = g_btn_scan_idx;
        bit = g_btn_scan_bit;
        if ((g_btn_raw_diff & bit) != 0U) {
            g_btn_deb_busy |= bit;
            if ((s_btn_deferred_mask & (uint8_t)bit) != 0U) {
                /* Cap post-lift press defer to exact 6 ms (slam_ticks) for ALL buttons 0..7 */
                g_btn_deb_cnt[idx] = slam_ticks;
            } else if (idx <= 1U) {
                g_btn_deb_cnt[idx] = opt_ticks;
            } else {
                g_btn_deb_cnt[idx] = mech_ticks;
            }
        } else if (g_btn_deb_cnt[idx] != 0U) {
            if (g_btn_deb_cnt[idx] > g_btn_scan_step) {
                g_btn_deb_cnt[idx] -= g_btn_scan_step;
            } else {
                bool was_deferred = ((s_btn_deferred_mask & (uint8_t)bit) != 0U);
                g_btn_deb_cnt[idx] = 0U;
                g_btn_deb_busy &= ~bit;
                s_btn_deferred_mask &= (uint8_t)(~bit);
                if (g_opt_deb_en != 0U || was_deferred) {
                    uint32_t pressed = ((g_btn_raw_prev & bit) != 0U) ? 1U : 0U;
                    if (g_btn_array[idx] != pressed) {
                        g_btn_array[idx] = pressed;
                        g_btn_changed_flag = 1U;
                        g_btn_stable_mask = (g_btn_stable_mask & ~bit) | (pressed << idx);
                        if (idx <= 4U && (g_conn_mode & P723_CONN_BLE) != 0U) {
                            g_btn_edge_ble_flush = 1U;
                        }
                        if (pressed != 0U) {
                            led_reactive_trigger();
                            click_counter_inc(g_btn_scan_idx);
                        }
                    }
                }
            }
        }

        g_btn_scan_idx++;
        g_btn_scan_bit <<= 1;
    }

    /* 40 ms Middle-Click press/release edge scroll guard (never suppresses sustained MMB hold) */
    uint8_t cur_mmb = (g_btn_array[2] != 0U) ? 1U : 0U;
    if (cur_mmb != s_mmb_prev_state) {
        s_mmb_prev_state = cur_mmb;
        s_mmb_scroll_guard_8k = 320U; /* 320 * 125 us = 40.0 ms */
    }
    if (s_mmb_scroll_guard_8k != 0U) {
        unsigned int wkey = irq_lock();
        g_wheel_delta = 0;
        irq_unlock(wkey);
    }

    if (g_btn_changed_flag != 0U) {
        mode_switch_sub_230063e4();
        led_idle_dim_notify_activity();

        if (p723_sf_test(P723_SF_BIT_PAIRING) && (g_conn_mode & P723_CONN_RF24G) != 0U) {
            keymap_hid_dispatch(NULL, NULL, NULL, 1U, 0U);
            g_btn_mask = g_btn_array[0] | (g_btn_array[1] << 1) | (g_btn_array[2] << 2) |
                         (g_btn_array[3] << 3) | (g_btn_array[4] << 4) | (g_btn_array[5] << 5) |
                         (g_btn_array[7] << 7);
            return;
        }

        BTN_MASK_VOL = g_btn_array[0] | (g_btn_array[1] << 1) | (g_btn_array[2] << 2) |
                       (g_btn_array[3] << 3) | (g_btn_array[4] << 4) | (g_btn_array[5] << 5) |
                       (g_btn_array[7] << 7);
        uint32_t m1 = BTN_MASK_VOL;
        uint32_t m2 = BTN_MASK_VOL;
        uint8_t prev_fn = g_fn_layer_active;

        keymap_hid_dispatch(g_btn_array, NULL, NULL, 0U, 0U);

        if (prev_fn != 0U) {
            if (g_fn_layer_active != prev_fn) {
                keymap_hid_dispatch(NULL, NULL, NULL, 1U, 1U);
                keymap_hid_dispatch(g_btn_array, NULL, NULL, 0U, 1U);
            }
        } else if (g_fn_layer_active != 0U) {
            if ((m1 & (m2 - 1U)) == 0U) {
                keymap_hid_dispatch(NULL, NULL, NULL, 1U, 1U);
                keymap_hid_dispatch(g_btn_array, NULL, NULL, 0U, 1U);
            } else {
                g_fn_layer_active = 0U;
            }
        }

        if (g_stats.live_btn_notify != 0U) {
            profiles_sub_23000cf8(g_btn_array, NULL, NULL);
        }
        if (p723_sf_test(P723_SF_BIT_CUTOFF_DIAG)) {
            profiles_sub_23000748(g_btn_array, NULL, NULL);
        }
    }
}

/* 0x23004FC0..0x23005008 (72 B) */
void buttons_wheel_sub_23004fc0(void)
{
    WAKE_EVT_VOL.raw = 0U;
    if (p723_sf_test(P723_SF_BIT_IDLE_SLEEP)) {
        nrfx_gpiote_trigger_enable(&g_gpiote130_inst, 0x4AU, true);
    } else {
        nrfx_gpiote_trigger_disable(&g_gpiote130_inst, 0x4AU);
    }
    nrfx_gpiote_trigger_enable(&g_gpiote130_inst, 0U, true);
    nrfx_gpiote_trigger_enable(&g_gpiote130_inst, 1U, true);
}

/* 0x23005008..0x23005038 (48 B) */
void buttons_wheel_sub_23005008(void)
{
    nrfx_gpiote_trigger_enable(&g_gpiote130_inst, 0x4AU, true);
    nrfx_gpiote_trigger_disable(&g_gpiote130_inst, 0U);
    nrfx_gpiote_trigger_disable(&g_gpiote130_inst, 1U);
    g_wake_evt_flags = 0U;
}

/* 0x23005038..0x23005044 (12 B) */
void buttons_wheel_sub_23005038(void)
{
    nrfx_gpiote_trigger_disable(&g_gpiote130_inst, 0x4AU);
}

/* 0x23005044..0x23005054 (16 B) */
void buttons_wheel_sub_23005044(void)
{
    nrfx_gpiote_trigger_enable(&g_gpiote130_inst, 0x4AU, true);
}

/* 0x23005054..0x23005184 (304 B) */
void buttons_wheel_sub_23005054(void)
{
    if (g_usb_hid_q_wr != g_usb_hid_q_rd) {
        uint8_t pkt[21] = { 0 };
        int err = 0;
        bool advance_rd = true;
        uint8_t *kp = (uint8_t *)__builtin_assume_aligned(g_usb_kbd_prev, 4);
        p723_usb_hid_slot_t *slot = &g_usb_hid_q[g_usb_hid_q_rd];

        switch (slot->tag) {
        case 0xD0U:
            if (memcmp(kp, slot->data, 20U) != 0) {
                pkt[0] = 4U;
                memcpy(&pkt[1], slot->data, 20U);
                err = usb_hid2_send_kbd(pkt, 0x15U);
                if (err == 0) {
                    memcpy(kp, slot->data, 20U);
                }
            }
            break;
        case 0xD8U: {
            uint8_t copy_len = slot->len;
            if (copy_len > 20U) {
                copy_len = 20U;
            }
            pkt[0] = 3U;
            memcpy(&pkt[1], slot->data, copy_len);
            err = usb_hid2_send_kbd(pkt, 0x15U);
            break;
        }
        case 0xD6U: {
            uint8_t cons_val = slot->data[0];
            uint8_t sys_val = (slot->len >= 2U) ? slot->data[1] : g_usb_sysctrl_prev;

            if (cons_val != g_usb_consumer_prev) {
                pkt[0] = 1U;
                pkt[1] = cons_val;
                err = usb_hid2_send_kbd(pkt, 2U);
                if (err == 0) {
                    g_usb_consumer_prev = cons_val;
                    if (sys_val != g_usb_sysctrl_prev) {
                        /* Respect single-slot g_hid2_in_ready: send ID 2 on next tick */
                        advance_rd = false;
                    }
                }
            } else if (sys_val != g_usb_sysctrl_prev) {
                pkt[0] = 2U;
                pkt[1] = sys_val;
                err = usb_hid2_send_kbd(pkt, 2U);
                if (err == 0) {
                    g_usb_sysctrl_prev = sys_val;
                }
            }
            break;
        }
        default:
            /* Discard unknown tag so queue never stalls permanently */
            err = 0;
            break;
        }

        if (err == 0 && advance_rd) {
            g_usb_hid_q_rd++;
            if (g_usb_hid_q_rd > 4U) {
                g_usb_hid_q_rd = 0U;
            }
        }
    }
}

/* 0x23005184..0x230051DC (88 B) */
int buttons_wheel_sub_23005184(uint8_t len, const void *data, uint8_t tag)
{
    if (len > sizeof(g_usb_hid_q[0].data)) {
        len = (uint8_t)sizeof(g_usb_hid_q[0].data);
    }

    uint8_t next_wr = (g_usb_hid_q_wr >= 4U) ? 0U : (uint8_t)(g_usb_hid_q_wr + 1U);
    if (next_wr == g_usb_hid_q_rd) {
        return 0;
    }

    g_usb_hid_q[g_usb_hid_q_wr].tag = tag;
    g_usb_hid_q[g_usb_hid_q_wr].len = len;
    if (len > 0U && data != NULL) {
        memcpy(g_usb_hid_q[g_usb_hid_q_wr].data, data, len);
    }
    g_usb_hid_q_wr = next_wr;
    return 0;
}

/* 0x230051DC..0x230052B8 (220 B) */
void buttons_wheel_sub_230051dc(const p723_mouse_pkt_t *pkt)
{
    int8_t wheel = (int8_t)(pkt->wheel_flags & 0x3FU);
    if ((wheel & 0x20) != 0) {
        wheel |= (int8_t)0xC0;
    }

    if (g_usb_btn_prev != pkt->buttons) {
        g_usb_btn_prev = pkt->buttons;
        USB_DIRTY_BF.btn_changed = 1U;
        USB_PKT_VOL.buttons = pkt->buttons;
    }

    int32_t w_sum = (int32_t)(*(volatile int8_t *)&g_usb_mouse_pkt.wheel_flags) + (int32_t)wheel;
    if (w_sum > 127) {
        w_sum = 127;
    } else if (w_sum < -128) {
        w_sum = -128;
    }
    *(volatile int8_t *)&g_usb_mouse_pkt.wheel_flags = (int8_t)w_sum;

    g_usb_tx_stats[0] += (uint32_t)(int32_t)pkt->dx;
    g_usb_tx_stats[1] += (uint32_t)(int32_t)pkt->dy;

    unsigned int key = irq_lock();
    int32_t wr = XY_RING_WR_VOL;
    XY_RING_VOL[wr].dx = sat_s16((int32_t)XY_RING_VOL[wr].dx + (int32_t)pkt->dx);
    XY_RING_VOL[wr].dy = sat_s16((int32_t)XY_RING_VOL[wr].dy + (int32_t)pkt->dy);

    if (g_poll_rate_idx <= 8 &&
        (XY_RING_VOL[wr].dx != 0 || XY_RING_VOL[wr].dy != 0)) {
        int32_t next_wr = (wr >= 15) ? 0 : (wr + 1);
        if (next_wr != XY_RING_RD_VOL) {
            XY_RING_WR_VOL = next_wr;
        }
    }
    irq_unlock(key);
}

/* 0x230052B8..0x230059F8 (1856 B) */
typedef struct {
    int8_t mod;
    int8_t keys[19];
} p723_hid_kbd_rep_t;

typedef struct {
    uint32_t kbd  : 1;
    uint32_t cons : 1;
    uint32_t rsvd : 30;
} p723_hid_pending_bf_t;

#define HID_PENDING_BF (*(volatile p723_hid_pending_bf_t *)&g_hid_pending)

extern p723_hid_kbd_rep_t _hid_kbd_buf_a4 __asm__("g_hid_kbd_buf") __attribute__((aligned(4)));
extern int8_t _hid_cons_buf_a2[4] __asm__("g_hid_consumer_buf") __attribute__((aligned(2)));

void __attribute__((noipa)) keymap_hid_dispatch(const uint32_t *btn_arr, const int32_t *wheel, const int32_t *wheel_h,
                                                uint8_t reset_all, uint8_t skip_fn)
{
    if (reset_all != 0U) {
        memset(g_keymap_prev_state, 0, sizeof(g_keymap_prev_state));
        g_live_mouse_pkt.buttons = 0U;
        if (memcmp(&_hid_kbd_buf_a4, g_zero_buf_20, 20U) != 0) {
            memset(&_hid_kbd_buf_a4, 0, 20U);
            HID_PENDING_BF.kbd = 1U;
        }
        if (memcmp(_hid_cons_buf_a2, g_zero_buf_20, 2U) != 0) {
            HID_PENDING_BF.cons = 1U;
            memset(_hid_cons_buf_a2, 0, 2U);
        }
        return;
    }

    uint8_t layer = (uint8_t)(g_fn_layer_active != 0U);
    uint32_t start_idx = 0U;
    uint32_t end_idx = 6U;
    uint32_t state;

    if (btn_arr != NULL) {
        switch (g_btn_mask) {
        case BTN_CHORD_PROFILE_NEXT: /* 0x24 */
            p723_sf_set(P723_SF_BIT_CHORD_LOCK);
            break;
        case BTN_CHORD_FACTORY_RST:  /* 0x27 */
            p723_sf_set(P723_SF_BIT_CHORD_LOCK);
            break;
        case 0x28U:
            p723_sf_set(P723_SF_BIT_CHORD_LOCK);
            break;
        case 0x30U:
            p723_sf_set(P723_SF_BIT_CHORD_LOCK);
            break;
        case BTN_CHORD_ZONE_TOGGLE:  /* 0x38 */
            p723_sf_set(P723_SF_BIT_CHORD_LOCK);
            break;
        case BTN_CHORD_POLL_CYCLE:   /* 0x88 */
            p723_sf_set(P723_SF_BIT_CHORD_LOCK);
            break;
        case BTN_CHORD_LOD_TOGGLE:   /* 0x90 */
            p723_sf_set(P723_SF_BIT_CHORD_LOCK);
            break;
        case BTN_CHORD_BATT_GAUGE:   /* 0xA0: PAIR + DPI */
            p723_sf_set(P723_SF_BIT_CHORD_LOCK);
            break;
        default:
            break;
        }
    } else if (wheel != NULL) {
        int32_t w = *wheel;
        uint32_t step_8k = g_poll_step_8k;
        if (step_8k == 0U) {
            step_8k = 1U;
        }
        /* Defensive 40 ms Middle-Click edge scroll guard (covers async BLE wheel ISR) */
        if (s_mmb_scroll_guard_8k != 0U) {
            w = 0;
        }
        if (w > 31) {
            w = 31;
        } else if (w < -31) {
            w = -31;
        }

        const uint32_t rel_thresh_8k = 32U; /* exact 4.0 ms (in 125 us units) */
        const int32_t  hold_ticks_8k = 128; /* exact 16.0 ms (in 125 us units) */
        int32_t step_s = (int32_t)step_8k;

        if (w == 0) {
            if (g_wheel_dir_hold > 0) {
                g_wheel_dir_hold = (g_wheel_dir_hold > step_s) ? (g_wheel_dir_hold - step_s) : 0;
            } else if (g_wheel_dir_hold < 0) {
                g_wheel_dir_hold = (g_wheel_dir_hold < -step_s) ? (g_wheel_dir_hold + step_s) : 0;
            }
            /* Decoupled scroll-key release: only return early if no scroll-bound key is held;
             * otherwise fall through to do_w2 so key release occurs after exact 4.0 ms!
             */
            if (g_keymap_prev_state[7] == 0U && g_keymap_prev_state[8] == 0U) {
                return;
            }
        } else if (w > 0) {
            if (g_wheel_dir_hold < 0) {
                g_wheel_dir_hold = (g_wheel_dir_hold < -step_s) ? (g_wheel_dir_hold + step_s) : 0;
                if (g_keymap_prev_state[7] == 0U && g_keymap_prev_state[8] == 0U) {
                    return;
                }
                w = 0;
                goto do_w2;
            }
            g_wheel_dir_hold = hold_ticks_8k;
            led_reactive_trigger();
            led_idle_dim_notify_activity();
            if (keymap_lookup(layer, 7U) == 0x1E8U) {
                LIVE_PKT_BF.wheel = (int8_t)w;
                return;
            } else if (keymap_lookup(layer, 7U) == 0x1E9U) {
                LIVE_PKT_BF.wheel = (int8_t)(-w);
                return;
            } else {
                goto do_w2;
            }
        } else {
            if (g_wheel_dir_hold > 0) {
                g_wheel_dir_hold = (g_wheel_dir_hold > step_s) ? (g_wheel_dir_hold - step_s) : 0;
                if (g_keymap_prev_state[7] == 0U && g_keymap_prev_state[8] == 0U) {
                    return;
                }
                w = 0;
                goto do_w2;
            }
            g_wheel_dir_hold = -hold_ticks_8k;
            led_reactive_trigger();
            led_idle_dim_notify_activity();
            if (keymap_lookup(layer, 8U) == 0x1E8U) {
                LIVE_PKT_BF.wheel = (int8_t)(-w);
                return;
            } else if (keymap_lookup(layer, 8U) == 0x1E9U) {
                LIVE_PKT_BF.wheel = (int8_t)w;
                return;
            } else {
                goto do_w2;
            }
        }

do_w2:;
        int32_t w2 = w;
        if (w2 == 0) {
            if (g_keymap_prev_state[7] != 0U) {
                g_wheel_rel_cnt += step_8k;
                if (g_wheel_rel_cnt < rel_thresh_8k) {
                    return;
                }
                g_wheel_rel_cnt = 0U;
                start_idx = 7U;
            } else if (g_keymap_prev_state[8] != 0U) {
                g_wheel_rel_cnt += step_8k;
                if (g_wheel_rel_cnt < rel_thresh_8k) {
                    return;
                }
                g_wheel_rel_cnt = 0U;
                start_idx = 8U;
            } else {
                return;
            }
        } else {
            g_wheel_rel_cnt = 0U;
            if (w2 > 0) {
                start_idx = 7U;
            } else {
                start_idx = 8U;
            }
        }
        end_idx = start_idx;
        state = (uint32_t)(w2 != 0);
    } else {
        return;
    }

    if (p723_sf_test(P723_SF_BIT_CHORD_LOCK)) {
        if (g_live_mouse_pkt.buttons != 0U) {
            g_live_mouse_pkt.buttons = 0U;
        }
        if (memcmp(&_hid_kbd_buf_a4, g_zero_buf_20, 20U) != 0) {
            HID_PENDING_BF.kbd = 1U;
            memset(&_hid_kbd_buf_a4, 0, 20U);
        }
        if (memcmp(_hid_cons_buf_a2, g_zero_buf_20, 2U) != 0) {
            memset(_hid_cons_buf_a2, 0, 2U);
            HID_PENDING_BF.cons = 1U;
        }
    }

    p723_burst_state_t *bs = BURST_STATE_A8;
    p723_hid_kbd_rep_t *kbd = &_hid_kbd_buf_a4;
    int8_t *cons = _hid_cons_buf_a2;

    for (uint32_t i = start_idx; i <= end_idx; i++) {
        int32_t code = keymap_lookup(layer, (uint8_t)i);
        if (btn_arr != NULL) {
            state = (uint32_t)(btn_arr[i] != 0U);
        } else if (wheel_h != NULL) {
            state = (uint32_t)(*wheel_h == (int32_t)(i - 0xFEU));
        }

        if (p723_sf_test(P723_SF_BIT_CHORD_LOCK)) {
            state = 0U;
        }

        if (code != 0x1FF && g_keymap_prev_state[i] != state) {
            if (code >= 0x1E0 && code <= 0x1F2) {
                switch (code) {
                case 0x1E1: /* Mouse Button 4 (Back) */
                    if (state != 0U) {
                        g_live_mouse_pkt.buttons |= BIT(3);
                    } else {
                        g_live_mouse_pkt.buttons &= ~BIT(3);
                    }
                    break;

                case 0x1E4: /* Mouse Button 4 (Back, alt) */
                    if (state != 0U) {
                        g_live_mouse_pkt.buttons |= BIT(3);
                    } else {
                        g_live_mouse_pkt.buttons &= ~BIT(3);
                    }
                    break;

                case 0x1E2: /* Mouse Button 5 (Forward) */
                    if (state != 0U) {
                        g_live_mouse_pkt.buttons |= BIT(4);
                    } else {
                        g_live_mouse_pkt.buttons &= ~BIT(4);
                    }
                    break;

                case 0x1E5: /* Mouse Button 5 (Forward, alt) */
                    if (state != 0U) {
                        g_live_mouse_pkt.buttons |= BIT(4);
                    } else {
                        g_live_mouse_pkt.buttons &= ~BIT(4);
                    }
                    break;

                case 0x1E6: /* DPI Stage Cycle */
                    if (state == 0U &&
                        !p723_sf_test(P723_SF_BIT_DPI_SLEEP_LCK) &&
                        !p723_sf_test(P723_SF_BIT_ZONE_MODE) &&
                        !p723_sf_test(P723_SF_BIT_CHORD_LOCK)) {
                        dpi_cycle_stage();
                    }
                    break;

                case 0x1E7: /* DPI Clutch / Sniper */
                    if (!p723_sf_test(P723_SF_BIT_DPI_SLEEP_LCK)) {
                        profiles_sub_23003c50((uint8_t)state);
                    }
                    break;

                case 0x1E8: /* Scroll Up */
                    if (state != 0U) {
                        LIVE_PKT_BF.wheel++;
                    }
                    break;

                case 0x1E3: /* Double-click LMB */
                    if (state != 0U) {
                        bs->mode = 1U;
                        bs->btn_mask = 1U;
                        bs->phase = 0U;
                        bs->tick = 0U;
                    }
                    break;

                case 0x1F2: /* Middle Click */
                    if (state != 0U) {
                        g_live_mouse_pkt.buttons |= BIT(2);
                        if (g_rapid_fire_mode != 0U && g_rapid_fire_intv[2] != 0U) {
                            g_live_mouse_pkt.buttons |= (uint8_t)bs->btn_mask;
                            bs->mode = 2U;
                            bs->btn_mask = 4U;
                            bs->phase = 0U;
                            bs->tick = 0U;
                        }
                    } else {
                        g_live_mouse_pkt.buttons &= ~BIT(2);
                        if (bs->mode == 2U) {
                            bs->btn_mask &= ~BIT(2);
                        }
                    }
                    break;

                case 0x1F1: /* RMB */
                    if (state != 0U) {
                        g_live_mouse_pkt.buttons |= BIT(1);
                        if (g_rapid_fire_mode != 0U && g_rapid_fire_intv[1] != 0U) {
                            g_live_mouse_pkt.buttons |= (uint8_t)bs->btn_mask;
                            bs->mode = 2U;
                            bs->btn_mask = 2U;
                            bs->phase = 0U;
                            bs->tick = 0U;
                        }
                    } else {
                        g_live_mouse_pkt.buttons &= ~BIT(1);
                        if (bs->mode == 2U) {
                            bs->btn_mask &= ~BIT(1);
                        }
                    }
                    break;

                case 0x1E9: /* Scroll Down */
                    if (state != 0U) {
                        LIVE_PKT_BF.wheel--;
                    }
                    break;

                case 0x1F0: /* LMB */
                    if (state != 0U) {
                        g_live_mouse_pkt.buttons |= BIT(0);
                        if ((g_conn_mode & (P723_CONN_RF24G | P723_CONN_USB)) != 0U &&
                            *(const uint64_t *)g_macro_active_slot == 0ULL &&
                            i <= 4U) {
                            memcpy(g_macro_active_slot, g_macro_slot_tbl[i], 12U);
                        }
                        if (g_rapid_fire_mode != 0U && g_rapid_fire_intv[0] != 0U) {
                            g_live_mouse_pkt.buttons |= (uint8_t)bs->btn_mask;
                            bs->mode = 2U;
                            bs->btn_mask = 1U;
                            bs->phase = 0U;
                            bs->tick = 0U;
                        }
                    } else {
                        g_live_mouse_pkt.buttons &= ~BIT(0);
                        if (bs->mode == 2U) {
                            bs->btn_mask &= ~BIT(0);
                        }
                    }
                    break;

                default:
                    break;
                }
            } else if (code >= 0x1D0 && code <= 0x1DB) {
                if (code >= 0x1D0 && code <= 0x1D7) {
                    int8_t bit = (int8_t)(1U << (code & 0x0F));
                    if (state != 0U) {
                        cons[1] |= bit;
                    } else {
                        cons[1] &= (int8_t)(~bit);
                    }
                    g_hid_pending |= BIT(1);
                }
            } else if (code >= 4 && code <= 0x91) {
                int8_t bit = (int8_t)(1U << (code & 7));
                if (state != 0U) {
                    kbd->keys[(uint32_t)code >> 3] |= bit;
                } else {
                    kbd->keys[(uint32_t)code >> 3] &= (int8_t)(~bit);
                }
                g_hid_pending |= BIT(0);
            } else if (code >= 0xE0 && code <= 0xE7) {
                int8_t bit = (int8_t)(1U << (code & 7));
                if (state != 0U) {
                    kbd->mod |= bit;
                } else {
                    kbd->mod &= (int8_t)(~bit);
                }
                g_hid_pending |= BIT(0);
            } else if (code >= 0xF0 && code <= 0xF6) {
                int8_t bit = (int8_t)(1U << (code & 7));
                if (state != 0U) {
                    cons[0] |= bit;
                } else {
                    cons[0] &= (int8_t)(~bit);
                }
                g_hid_pending |= BIT(1);
            } else {
                switch (code) {
                case 0x1C0:
                    if (state != 0U) {
                        if (g_rapid_fire_mode == 0U) {
                            g_rapid_fire_mode = 1U;
                            profiles_sub_23003808(1U);
                            led_set_override_mode(1U, g_color_rapid_red);
                        } else if (g_rapid_fire_mode != 2U) {
                            g_rapid_fire_mode = 0U;
                            if (bs->mode == 2U) {
                                bs->btn_mask = 0U;
                            }
                            profiles_sub_23003808(0U);
                            led_set_override_mode(0U, g_color_off);
                        }
                    }
                    break;
                case 0x1C1:
                    if (state != 0U) {
                        if (g_rapid_fire_mode == 0U) {
                            g_rapid_fire_mode = 2U;
                            led_set_override_mode(1U, g_color_rapid_red);
                        }
                    } else if (g_rapid_fire_mode != 1U) {
                        g_rapid_fire_mode = 0U;
                        if (bs->mode == 2U) {
                            bs->btn_mask = 0U;
                        }
                        led_set_override_mode(0U, g_color_off);
                    }
                    break;
                case 0xFD:
                    if (skip_fn == 0U && g_fn_layer_active != state) {
                        g_fn_layer_active = (uint8_t)state;
                    }
                    break;
                default:
                    break;
                }
            }
        }

        g_keymap_prev_state[i] = state;
    }

    /* Release chord_lock immediately once all buttons are released (eliminates 100 ms blackout),
     * resetting all 6 chord sub-locks after button state transitions have been processed.
     */
    if (btn_arr != NULL && g_btn_mask == 0U && p723_sf_test(P723_SF_BIT_CHORD_LOCK)) {
        chord_unlock_all();
    }
}

/* 0x230059F8..0x23005B24 (300 B) */
void buttons_wheel_sub_230059f8(void)
{
    if (g_burst_state.mode != 0U) {
        switch (g_burst_state.mode) {
        case 1U:
            switch (g_burst_state.phase) {
            case 0U:
                g_live_mouse_pkt.buttons |= (uint8_t)g_burst_state.btn_mask;
                if (g_burst_state.tick++ >= g_burst_hold_ticks) {
                    g_burst_state.phase = 1U;
                    g_burst_state.tick = 0U;
                }
                break;
            case 1U:
                g_live_mouse_pkt.buttons &= (uint8_t)(~g_burst_state.btn_mask);
                if (g_burst_state.tick++ >= g_burst_hold_ticks) {
                    g_burst_state.phase = 2U;
                    g_burst_state.tick = 0U;
                }
                break;
            case 2U:
                g_live_mouse_pkt.buttons |= (uint8_t)g_burst_state.btn_mask;
                if (g_burst_state.tick++ >= g_burst_hold_ticks) {
                    g_burst_state.phase = 3U;
                    g_burst_state.tick = 0U;
                }
                break;
            case 3U:
                g_live_mouse_pkt.buttons &= (uint8_t)(~g_burst_state.btn_mask);
                g_burst_state.mode = 0U;
                g_burst_state.phase = 0U;
                g_burst_state.tick = 0U;
                break;
            default:
                break;
            }
            break;

        case 2U:
            if (g_rapid_fire_mode != 0U && g_burst_state.btn_mask != 0U) {
                switch (g_burst_state.phase) {
                case 0U:
                    g_burst_state.phase = 1U;
                    g_burst_state.tick = 0U;
                    g_live_mouse_pkt.buttons |= (uint8_t)g_burst_state.btn_mask;
                    break;
                case 1U:
                    g_burst_state.phase = 2U;
                    g_burst_state.tick = 0U;
                    g_live_mouse_pkt.buttons &= (uint8_t)(~g_burst_state.btn_mask);
                    break;
                case 2U:
                    if (g_rapid_fire_intv[g_burst_state.btn_mask >> 1] != 0U) {
                        if (++g_burst_state.tick >= g_rapid_fire_intv[g_burst_state.btn_mask >> 1]) {
                            g_burst_state.phase = 0U;
                            g_burst_state.tick = 0U;
                        }
                    }
                    break;
                default:
                    break;
                }
            } else {
                g_burst_state.phase = 0U;
                g_burst_state.tick = 0U;
                g_burst_state.mode = 0U;
            }
            break;

        default:
            break;
        }
    }
}

/* 0x23005B24..0x23005B98 (116 B) */
void buttons_wheel_sub_23005b24(uint32_t dt)
{
    if (g_poll_rate_idx <= 8) {
        return;
    }

    unsigned int key = irq_lock();
    g_low_rate_accum += dt;
    if (g_low_rate_accum >= (uint32_t)g_poll_rate_idx) {
        g_low_rate_accum = 0U;
        int32_t wr = XY_RING_WR_VOL;
        if (XY_RING_VOL[wr].dx != 0 || XY_RING_VOL[wr].dy != 0) {
            int32_t next_wr = (wr >= 15) ? 0 : (wr + 1);
            if (next_wr != XY_RING_RD_VOL) {
                XY_RING_WR_VOL = next_wr;
            }
        }
    }
    irq_unlock(key);
}

/* 0x23005B98..0x23005BD8 (64 B) */
void __attribute__((noipa)) buttons_wheel_sub_23005b98(void)
{
    if (g_rapid_fire_mode != 0U) {
        g_rapid_fire_mode = 0U;
        led_set_override_mode(0U, g_color_off);
        p723_burst_state_t *bs = BURST_STATE_A8;
        bs->mode = 0U;
        bs->btn_mask = 0U;
        bs->phase = 0U;
        bs->tick = 0U;
    }
}

/* 0x23005BD8..0x23005BE4 (12 B) */
void buttons_wheel_sub_23005bd8(uint32_t btn_idx, uint32_t interval)
{
    g_rapid_fire_intv[btn_idx] = interval;
}

/* 0x23005BE4..0x23005E20 (572 B) */
void macro_playback(int32_t dt)
{
    if (XY_RING_WR_VOL == XY_RING_RD_VOL &&
        USB_PKT_DX_S16 == 0 &&
        USB_PKT_DY_S16 == 0 &&
        USB_PKT_VOL.wheel_flags == 0U &&
        !USB_DIRTY_BF.btn_changed &&
        g_usb_boot_tick == 0 &&
        g_usb_boot_retry != 2U) {
        return;
    }

    /* Coalesce ALL queued g_xy_ring[16] slots atomically under irq_lock() with int16 saturation.
     * Eliminates SOF-vs-thread race, double/triple-pop delta drops, and latency tail.
     */
    unsigned int key = irq_lock();
    int32_t acc_x = (int32_t)USB_PKT_DX_S16;
    int32_t acc_y = (int32_t)USB_PKT_DY_S16;
    int32_t rd = XY_RING_RD_VOL;
    int32_t wr = XY_RING_WR_VOL;
    while (rd != wr) {
        acc_x += (int32_t)XY_RING_VOL[rd].dx;
        acc_y += (int32_t)XY_RING_VOL[rd].dy;
        XY_RING_VOL[rd].dx = 0;
        XY_RING_VOL[rd].dy = 0;
        rd = (rd >= 15) ? 0 : (rd + 1);
    }
    XY_RING_RD_VOL = rd;
    int16_t cur_dx = sat_s16(acc_x);
    int16_t cur_dy = sat_s16(acc_y);
    USB_PKT_DX_VOL = cur_dx;
    USB_PKT_DY_VOL = cur_dy;
    irq_unlock(key);

    int tx_err = -1;
    if (USB_PROTO_VOL == 0U) {
        g_usb_boot_tick += dt;
        if (g_usb_boot_tick > 63) {
            g_usb_boot_tick = 0;
            g_usb_boot_pkt[0] = USB_PKT_VOL.buttons & 7U;

            int8_t bx = (cur_dx > 127) ? 127 : ((cur_dx < -127) ? -127 : (int8_t)cur_dx);
            int8_t by = (cur_dy > 127) ? 127 : ((cur_dy < -127) ? -127 : (int8_t)cur_dy);
            *(int8_t *)&g_usb_boot_pkt[1] = bx;
            *(int8_t *)&g_usb_boot_pkt[2] = by;

            tx_err = usb_hid1_send_mouse(g_usb_boot_pkt, 3U);
            g_usb_boot_retry = 0U;

            if (tx_err == 0) {
                g_usb_high_latency = (uint8_t)(g_usb_idle_accum > 47);
                USB_PKT_DX_VOL = (int16_t)(cur_dx - (int16_t)bx);
                USB_PKT_DY_VOL = (int16_t)(cur_dy - (int16_t)by);
                USB_PKT_VOL.wheel_flags = 0U;
                g_usb_idle_accum = 0;
                USB_DIRTY_BF.btn_changed = 0U;
            }
        } else {
            g_usb_boot_retry = 0U;
        }
    } else {
        g_usb_boot_tick = 0;
        USB_PKT_TAIL[0] = 0x02U;
        USB_PKT_TAIL[1] = 0x69U;
        USB_PKT_TAIL[2] = 0x1CU;
        USB_PKT_TAIL[3] = 0x00U;
        USB_PKT_TAIL[4] = 0x00U;

        tx_err = usb_hid1_send_mouse((const uint8_t *)&g_usb_mouse_pkt, 11U);
        if (tx_err != 0) {
            g_usb_tx_stats[2]++;
        } else {
            g_usb_high_latency = (uint8_t)(g_usb_idle_accum > 47);
            USB_PKT_DX_VOL = 0;
            USB_PKT_DY_VOL = 0;
            USB_PKT_VOL.wheel_flags = 0U;
            g_usb_idle_accum = 0;
            USB_DIRTY_BF.btn_changed = 0U;
        }
    }

    if (tx_err == 2) {
        if (g_usb_idle_accum < 100000) {
            g_usb_idle_accum += dt;
        }
    }
}

/* 0x23005E20..0x23005E2C (12 B) */
void buttons_wheel_sub_23005e20(uint32_t ticks)
{
    g_burst_hold_ticks = ticks;
}
