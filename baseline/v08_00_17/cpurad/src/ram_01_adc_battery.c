/*
 * ASUS ROG Harpe II Ace (P723) — Nordic nRF54H20 (cpurad)
 * TU ram_01: Battery SAADC Driver (0x23000000..0x230002B8, 7 functions)
 *
 * SAADC Ch0 on P1.1 (AIN1, pin_p=0x21), 12-bit, GAIN=1/2, TACQ=0x13F,
 * EasyDMA buffer at 0x2FC13000, 10-sample average mV conversion.
 */

#include "p723_unified.h"

/* EasyDMA buffer in DMA_RAM3x_RAD (0x2FC13000) */
P723_DMA_RAM3X int16_t g_saadc_dma[2];

/* Initialized (.data) SAADC state (LIFO order -> 0x2300F6A8..0x2300F6C0) */
nrfx_saadc_channel_t g_saadc_ch0_cfg =
	NRFX_SAADC_DEFAULT_CHANNEL_SE(NRF_PIN_PORT_TO_PIN_NUMBER(1, 1), 0); /* 0x2300F6AC */
uint32_t g_saadc_tick_cnt = 50U;               /* 0x2300F6A8 */

/* Zero-initialized (.bss) SAADC state (LIFO order -> 0x23014D88, 0x2301D86A..0x2301D86D) */
uint16_t         g_saadc_results[8];           /* 0x23014D90 */
uint16_t        *g_saadc_out_ptr;              /* 0x23014D8C */
uint32_t         g_saadc_ch_cnt;               /* 0x23014D88 */
uint8_t          g_saadc_inited;               /* 0x2301D86D */
uint8_t          g_saadc_disabled;             /* 0x2301D86C */
volatile uint8_t g_saadc_busy;                 /* 0x2301D86B */
volatile uint8_t g_saadc_pending;              /* 0x2301D86A */

/* 0x23000000..0x23000060 (96 B) */
int saadc_sample_start(uint8_t nonblocking)
{
    uint32_t ch_mask = nrfx_saadc_channels_configured_get();
    nrfx_err_t err = nrfx_saadc_simple_mode_set(
        ch_mask,
        NRF_SAADC_RESOLUTION_12BIT,
        NRF_SAADC_OVERSAMPLE_DISABLED,
        saadc_done_cb);

    if (err == NRFX_SUCCESS) {
        err = nrfx_saadc_buffer_set(g_saadc_dma, (uint16_t)g_saadc_ch_cnt);
        if (err == NRFX_SUCCESS) {
            g_saadc_busy = 1U;
            if (nrfx_saadc_mode_trigger() != NRFX_SUCCESS) {
                g_saadc_busy = 0U;
            }
        }
    }

    if (nonblocking == 0U) {
        while (g_saadc_busy != 0U) {
        }
    }

    return 0;
}

/* Non-volatile accessor for g_saadc_pending (matches orig_cpurad.bin codegen) */
#define SAADC_PENDING (*(uint8_t *)(uintptr_t)&g_saadc_pending)

/* 0x23000060..0x230000B8 (88 B) */
void saadc_status_check(void)
{
    if (SAADC_PENDING != 0U) {
        if (g_saadc_busy == 0U) {
            SAADC_PENDING = 0U;
            uint32_t mask = nrfx_saadc_channels_configured_get();
            if (nrfx_saadc_channels_deconfig(mask) == NRFX_SUCCESS) {
                g_saadc_ch_cnt = 0U;
            }

            NRF_SAADC->ENABLE = 0U;
            g_saadc_disabled = 1U;
        }
    }
}

/* 0x230000B8..0x23000188 (208 B) */
void saadc_offset_cal(uint8_t nonblocking)
{
    if (SAADC_PENDING == 0U) {
        g_saadc_tick_cnt++;
        if (g_saadc_tick_cnt >= 50U) {
            g_saadc_tick_cnt = 0U;

            if (g_saadc_inited == 0U) {
                IRQ_CONNECT(SAADC_IRQn, 5, nrfx_saadc_irq_handler, NULL, 0);
                nrfx_saadc_init(5U);
                nrfx_saadc_offset_calibrate(NULL);
                nrfx_saadc_channels_deconfig(0xFFU);
                g_saadc_inited = 1U;
                g_saadc_disabled = 0U;
            } else if (g_saadc_disabled != 0U) {
                g_saadc_ch0_cfg.channel_index = 0U;
                g_saadc_ch0_cfg.pin_p = (nrf_saadc_input_t)0x21U;
                __asm__("" ::: "memory");
                g_saadc_ch0_cfg.channel_config.acq_time = (nrf_saadc_acqtime_t)0x13FU;
                __asm__("" ::: "memory");
                g_saadc_ch0_cfg.channel_config.gain = (nrf_saadc_gain_t)4U;
                if (nrfx_saadc_channel_config(&g_saadc_ch0_cfg) == NRFX_SUCCESS) {
                    g_saadc_out_ptr = &g_saadc_results[0];
                    g_saadc_ch_cnt++;
                }
                NRF_SAADC->ENABLE = 1U;
                g_saadc_disabled = 0U;
            }

            SAADC_PENDING = 1U;
            if (__builtin_expect_with_probability(g_saadc_busy == 0U, 0, 0.80)) {
                if (saadc_sample_start(nonblocking) != 0) {
                    SAADC_PENDING = 0U;
                }
            } else {
                SAADC_PENDING = 0U;
            }
        }
    }
}

/* 0x23000188..0x230001A0 (24 B) */
void saadc_disable_idle(void)
{
    if (g_saadc_inited != 0U) {
        nrfx_saadc_uninit();
        g_saadc_inited = 0U;
    }
}

/* 0x230001A0..0x230001AC (12 B) */
uint16_t battery_adc_sub_230001a0(uint32_t idx)
{
    return g_saadc_results[idx];
}

/* 0x230001AC..0x23000288 (220 B) */
uint16_t saadc_read_avg_10_mv(void)
{
    if (g_saadc_inited == 0U) {
        z_arm_irq_priority_set(SAADC_IRQn, 5U, 0U);
        nrfx_saadc_init(5U);
        nrfx_saadc_offset_calibrate(NULL);
        nrfx_saadc_channels_deconfig(0xFFU);

        g_saadc_inited = 1U;
        g_saadc_disabled = 0U;
        g_saadc_ch0_cfg.channel_index = 0U;
        g_saadc_ch0_cfg.pin_p = (nrf_saadc_input_t)0x21U;
        g_saadc_ch0_cfg.channel_config.acq_time = (nrf_saadc_acqtime_t)0x13FU;
        g_saadc_ch0_cfg.channel_config.gain = (nrf_saadc_gain_t)4U;

        if (nrfx_saadc_channel_config(&g_saadc_ch0_cfg) == NRFX_SUCCESS) {
            g_saadc_out_ptr = &g_saadc_results[0];
            g_saadc_ch_cnt++;
        }
    } else if (g_saadc_disabled != 0U) {
        NRF_SAADC->ENABLE = 1U;
        g_saadc_disabled = 0U;
    }

    uint32_t sum = 0U;
    for (uint32_t i = 10U; i != 0U; i--) {
        if (g_saadc_busy == 0U) {
            saadc_sample_start(0U);
        }
        sum += batt_read_mv(1U);
    }

    NRF_SAADC->ENABLE = 0U;
    g_saadc_disabled = 1U;

    return (uint16_t)(sum / 10U);
}

/* 0x23000288..0x230002B8 (48 B) */
void saadc_done_cb(nrfx_saadc_evt_t const *p_event)
{
    if (p_event->type == NRFX_SAADC_EVT_DONE) {
        g_saadc_busy = 0U;
        if (g_saadc_ch_cnt != 0U) {
            int16_t val = g_saadc_dma[0];
            if (val < 0) {
                val = 0;
            }
            *g_saadc_out_ptr = (uint16_t)val;
        }
    }
}
