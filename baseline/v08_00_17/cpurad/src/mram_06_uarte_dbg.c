/*
 * ASUS ROG Harpe II Ace (P723) — Nordic nRF54H20 (cpurad)
 * TU mram_06: BT Rand Wrapper & Debug UARTE137 Low-Level Driver
 * (0x0E08AD68..0x0E08AEC8, 5 functions)
 */

#include <string.h>
#include <zephyr/kernel.h>
#include <zephyr/irq.h>
#include <zephyr/drivers/pinctrl.h>
#include <zephyr/bluetooth/crypto.h>
#include <nrfx_uarte.h>
#include <hal/nrf_uarte.h>
#include "p723_unified.h"

/* EasyDMA buffer in DMA_RAM3x_RAD (0x2FC13258) */
P723_DMA_RAM3X uint8_t g_uarte137_tx_dma[64];   /* 0x2FC13258 */

/* ============================================================================
 * Debug UARTE137 Instance, Pinctrl & Ring Buffer State
 * (forward order under -fno-toplevel-reorder -> uarte137_pcfg @ 0x0E0B2CBC,
 *  g_uarte137_inst @ 0x0E0B2CC8)
 * ========================================================================== */
static const pinctrl_soc_pin_t uarte137_pins_default[] = {
	0x00020045U,
	0x01000644U,
};

static const pinctrl_soc_pin_t uarte137_pins_sleep[] = {
	0x00028045U,
	0x01008044U,
};

static const struct pinctrl_state uarte137_pinctrl_states[] = {
	{
		.pins = uarte137_pins_default,
		.pin_cnt = ARRAY_SIZE(uarte137_pins_default),
		.id = PINCTRL_STATE_DEFAULT,
	},
	{
		.pins = uarte137_pins_sleep,
		.pin_cnt = ARRAY_SIZE(uarte137_pins_sleep),
		.id = PINCTRL_STATE_SLEEP,
	},
};

static const struct pinctrl_dev_config uarte137_pcfg = {
	.reg = P723_UARTE137_BASE,
	.states = uarte137_pinctrl_states,
	.state_cnt = ARRAY_SIZE(uarte137_pinctrl_states),
};

const nrfx_uarte_t g_uarte137_inst = {
	.p_reg = (NRF_UARTE_Type *)P723_UARTE137_BASE,
	.drv_inst_idx = 1U,
};

uint8_t g_uarte137_tx_busy;                     /* 0x2301D8B7 */

/* ============================================================================
 * BT Rand Wrapper & UARTE137 Low-Level Driver (#109..#113, 0x0E08AD68..0x0E08AEC8)
 * ========================================================================== */

/* @mram 0x0E08AD68..0x0E08AD6C cat=109 */
int p723_bt_rand_wrap(void *buf, size_t len)
{
	return bt_rand(buf, len);
}

/* @mram 0x0E08AD6C..0x0E08AD8C cat=109 */
void uarte137_isr(void)
{
	NRF_UARTE_Type *reg = (NRF_UARTE_Type *)P723_UARTE137_BASE;

	if (reg->EVENTS_DMA.TX.END != 0U) {
		reg->EVENTS_DMA.TX.END = 0U;
		(void)reg->EVENTS_DMA.TX.END;
		g_uarte137_tx_busy = 0U;
	}
}

/* @mram 0x0E08AD8C..0x0E08ADF0 cat=110 */
P723_NOINLINE int uarte137_tx_start(const nrfx_uarte_t *inst, const uint8_t *buf, uint32_t len)
{
	NRF_UARTE_Type *reg = inst->p_reg;
	int ret = 1;

	if ((reg->ENABLE & 0x08U) != 0U) {
		if (inst == &g_uarte137_inst) {
			if (g_uarte137_tx_busy != 0U) {
				return 2;
			}
			if (len > 0x40U && buf != g_uarte137_tx_dma) {
				return 1;
			}
			g_uarte137_tx_busy = 1U;
		}

		if (buf != NULL) {
			reg->DMA.TX.PTR = (uint32_t)(uintptr_t)buf;
			reg->DMA.TX.MAXCNT = len;
			reg = inst->p_reg;
		}

		reg->ENABLE = 0x08U;
		inst->p_reg->TASKS_DMA.TX.START = 1U;
		ret = 0;
	}

	return ret;
}

/* @mram 0x0E08ADF0..0x0E08AE94 cat=111,112 */
int uarte137_init(const nrfx_uarte_t *inst)
{
	if (inst != &g_uarte137_inst) {
		return 1;
	}

	nrfx_uarte_config_t cfg;
	NRF_UARTE_Type *reg = (NRF_UARTE_Type *)P723_UARTE137_BASE;

	memset(&cfg, 0, sizeof(cfg));
	cfg.txd_pin = 0x45U;
	cfg.rxd_pin = NRF_UARTE_PSEL_DISCONNECTED;
	cfg.rts_pin = NRF_UARTE_PSEL_DISCONNECTED;
	cfg.cts_pin = NRF_UARTE_PSEL_DISCONNECTED;
	cfg.baudrate = (nrf_uarte_baudrate_t)0x01D60000U; /* 115200 */
	cfg.interrupt_priority = 7U;

	arch_irq_enable(P723_UARTE137_IRQn);
	reg->INTENSET = BIT(26); /* DMA.TX.END */
	IRQ_DIRECT_CONNECT(P723_UARTE137_IRQn, 5, uarte137_isr, 0);

	(void)pinctrl_apply_state(&uarte137_pcfg, PINCTRL_STATE_DEFAULT);

	int ret = 1;

	if (nrfx_uarte_init(&g_uarte137_inst, &cfg, NULL) == NRFX_SUCCESS) {
		reg->ENABLE = 0x08U;
		ret = 0;
	}
	return ret;
}

static inline int uarte137_is_busy(const nrfx_uarte_t *inst)
{
	if (inst == &g_uarte137_inst) {
		return g_uarte137_tx_busy;
	}
	return 0;
}

/* @mram 0x0E08AE94..0x0E08AEC8 cat=113 */
void uarte137_uninit(const nrfx_uarte_t *inst)
{
	uint32_t retries = 10U;

	while (uarte137_is_busy(inst) != 0) {
		delay_ms_busy(1U);
		if (--retries == 0U) {
			break;
		}
	}

	nrfx_uarte_uninit(inst);
}
