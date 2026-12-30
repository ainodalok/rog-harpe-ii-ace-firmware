/*
 * ASUS ROG Harpe II Ace (P723) — Nordic nRF54H20 (cpurad)
 * TU ram_01: Battery SAADC Driver (0x23000000..0x230002B8, 7 functions)
 *
 * SAADC Ch0 on P1.1 (AIN1, pin_p=0x21), 12-bit, GAIN=1/2, TACQ=0x13F,
 * EasyDMA buffer at 0x2FC13000, 10-sample average mV conversion.
 */

#include <errno.h>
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
static uint32_t  g_saadc_start_cyc;
uint8_t          g_saadc_inited;               /* 0x2301D86D */
uint8_t          g_saadc_disabled;             /* 0x2301D86C */
volatile uint8_t g_saadc_busy;                 /* 0x2301D86B */
volatile uint8_t g_saadc_pending;              /* 0x2301D86A */

static int saadc_err_to_errno(nrfx_err_t err)
{
    switch (err) {
    case NRFX_SUCCESS:
        return 0;
    case NRFX_ERROR_BUSY:
        return -EBUSY;
    case NRFX_ERROR_INVALID_PARAM:
    case NRFX_ERROR_INVALID_LENGTH:
    case NRFX_ERROR_INVALID_ADDR:
    case NRFX_ERROR_NULL:
        return -EINVAL;
    case NRFX_ERROR_TIMEOUT:
        return -ETIMEDOUT;
    case NRFX_ERROR_NO_MEM:
        return -ENOMEM;
    default:
        return -EIO;
    }
}

static nrfx_err_t saadc_ensure_ch0_configured(void)
{
    if ((nrfx_saadc_channels_configured_get() & BIT(0)) == 0U) {
        g_saadc_ch0_cfg.channel_index = 0U;
        g_saadc_ch0_cfg.pin_p = (nrf_saadc_input_t)0x21U;
        g_saadc_ch0_cfg.channel_config.acq_time = (nrf_saadc_acqtime_t)0x13FU;
        g_saadc_ch0_cfg.channel_config.gain = (nrf_saadc_gain_t)4U;
        nrfx_err_t err = nrfx_saadc_channel_config(&g_saadc_ch0_cfg);
        if (err != NRFX_SUCCESS) {
            return err;
        }
    }

    g_saadc_out_ptr = &g_saadc_results[0];
    g_saadc_ch_cnt = 1U;
    return NRFX_SUCCESS;
}

/* 0x23000000..0x23000060 (96 B) */
int saadc_sample_start(uint8_t nonblocking)
{
    uint32_t ch_mask = nrfx_saadc_channels_configured_get();

    if ((ch_mask & BIT(0)) == 0U) {
        return -EINVAL;
    }

    nrfx_err_t err = nrfx_saadc_simple_mode_set(
        BIT(0),
        NRF_SAADC_RESOLUTION_12BIT,
        NRF_SAADC_OVERSAMPLE_DISABLED,
        saadc_done_cb);
    if (err != NRFX_SUCCESS) {
        return saadc_err_to_errno(err);
    }

    err = nrfx_saadc_buffer_set(g_saadc_dma, 1U);
    if (err != NRFX_SUCCESS) {
        return saadc_err_to_errno(err);
    }

    uint32_t start_cyc = k_cycle_get_32();
    g_saadc_start_cyc = start_cyc;
    g_saadc_busy = 1U;

    err = nrfx_saadc_mode_trigger();
    if (err != NRFX_SUCCESS) {
        g_saadc_busy = 0U;
        return saadc_err_to_errno(err);
    }

    if (nonblocking == 0U) {
        uint32_t timeout_cyc = k_ms_to_cyc_ceil32(10U);

        while (g_saadc_busy != 0U) {
            if ((uint32_t)(k_cycle_get_32() - start_cyc) >= timeout_cyc) {
                nrfx_saadc_abort();
                g_saadc_busy = 0U;
                g_saadc_pending = 0U;
                return -ETIMEDOUT;
            }
        }
    }

    return 0;
}

/* 0x23000060..0x230000B8 (88 B) */
void saadc_status_check(void)
{
    if (g_saadc_pending != 0U) {
        if (g_saadc_busy != 0U) {
            uint32_t timeout_cyc = k_ms_to_cyc_ceil32(10U);

            if ((uint32_t)(k_cycle_get_32() - g_saadc_start_cyc) < timeout_cyc) {
                return;
            }
            nrfx_saadc_abort();
            g_saadc_busy = 0U;
        }

        g_saadc_pending = 0U;
        uint32_t mask = nrfx_saadc_channels_configured_get();
        if ((mask != 0U) && (nrfx_saadc_channels_deconfig(mask) == NRFX_SUCCESS)) {
            g_saadc_ch_cnt = 0U;
        }

        NRF_SAADC->ENABLE = 0U;
        g_saadc_disabled = 1U;
    }
}

/* 0x230000B8..0x23000188 (208 B) */
void saadc_offset_cal(uint8_t nonblocking)
{
    if (g_saadc_pending == 0U) {
        g_saadc_tick_cnt++;
        if (g_saadc_tick_cnt >= 50U) {
            g_saadc_tick_cnt = 0U;

            if (g_saadc_inited == 0U) {
                IRQ_CONNECT(SAADC_IRQn, 5, nrfx_saadc_irq_handler, NULL, 0);
                nrfx_err_t err = nrfx_saadc_init(5U);
                if ((err != NRFX_SUCCESS) && (err != NRFX_ERROR_ALREADY)) {
                    return;
                }
                (void)nrfx_saadc_offset_calibrate(NULL);
                (void)nrfx_saadc_channels_deconfig(0xFFU);
                g_saadc_inited = 1U;
                g_saadc_disabled = 0U;
            }

            if (saadc_ensure_ch0_configured() != NRFX_SUCCESS) {
                return;
            }

            if (g_saadc_disabled != 0U) {
                NRF_SAADC->ENABLE = 1U;
                g_saadc_disabled = 0U;
            }

            g_saadc_pending = 1U;
            if (g_saadc_busy == 0U) {
                if (saadc_sample_start(nonblocking) != 0) {
                    g_saadc_pending = 0U;
                }
            } else {
                g_saadc_pending = 0U;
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
        g_saadc_disabled = 0U;
        g_saadc_busy = 0U;
        g_saadc_pending = 0U;
        g_saadc_ch_cnt = 0U;
    }
}

/* 0x230001A0..0x230001AC (12 B) */
uint16_t battery_adc_sub_230001a0(uint32_t idx)
{
    if (idx >= ARRAY_SIZE(g_saadc_results)) {
        return 0U;
    }
    return g_saadc_results[idx];
}

/* 0x230001AC..0x23000288 (220 B) */
uint16_t saadc_read_avg_10_mv(void)
{
    if (g_saadc_inited == 0U) {
        z_arm_irq_priority_set(SAADC_IRQn, 5U, 0U);
        nrfx_err_t err = nrfx_saadc_init(5U);
        if ((err != NRFX_SUCCESS) && (err != NRFX_ERROR_ALREADY)) {
            return 0U;
        }
        (void)nrfx_saadc_offset_calibrate(NULL);
        (void)nrfx_saadc_channels_deconfig(0xFFU);

        g_saadc_inited = 1U;
        g_saadc_disabled = 0U;
    }

    if (saadc_ensure_ch0_configured() != NRFX_SUCCESS) {
        NRF_SAADC->ENABLE = 0U;
        g_saadc_disabled = 1U;
        return 0U;
    }

    if (g_saadc_disabled != 0U) {
        NRF_SAADC->ENABLE = 1U;
        g_saadc_disabled = 0U;
    }

    uint32_t sum = 0U;
    uint32_t valid = 0U;
    for (uint32_t i = 10U; i != 0U; i--) {
        if (g_saadc_busy == 0U) {
            if (saadc_sample_start(0U) != 0) {
                break;
            }
            sum += batt_read_mv(1U);
            valid++;
        }
    }

    NRF_SAADC->ENABLE = 0U;
    g_saadc_disabled = 1U;

    return (valid != 0U) ? (uint16_t)(sum / valid) : 0U;
}

/* 0x23000288..0x230002B8 (48 B) */
void saadc_done_cb(nrfx_saadc_evt_t const *p_event)
{
    if (p_event->type == NRFX_SAADC_EVT_DONE) {
        if ((g_saadc_ch_cnt != 0U) && (g_saadc_out_ptr != NULL) &&
            (p_event->data.done.size > 0U)) {
            int16_t val = g_saadc_dma[0];
            if (val < 0) {
                val = 0;
            }
            *g_saadc_out_ptr = (uint16_t)val;
        }
        g_saadc_busy = 0U;
    }
}
