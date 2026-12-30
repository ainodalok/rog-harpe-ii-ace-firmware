/*
 * ASUS ROG Harpe II Ace (P723) — Nordic nRF54H20 (cpurad)
 * TU ram_08: SPIM133 Low-Level 8 MHz EasyDMA Driver
 * (0x2300983C..0x23009BEC, 8 functions)
 */

#include <string.h>
#include "p723_unified.h"

/* EasyDMA buffers in DMA_RAM3x_RAD (GCC emits in reverse order -> rx @ 0x2FC1300C, tx @ 0x2FC1324C) */
P723_DMA_RAM3X uint8_t g_spim131_tx[12];        /* 0x2FC1324C */
P723_DMA_RAM3X uint8_t g_spim131_rx[576];       /* 0x2FC1300C */

/* Initialized (.data) SPIM133 instance (0x2300F9DC) */
nrfx_spim_t g_spim131_ctx = {
	.p_reg = P723_SPIM133,
	.drv_inst_idx = 0,
};

/* Zero-initialized (.bss) SPIM133 transfer state (LIFO -> 0x23018BC8, 0x2301D8B1..0x2301D8B5) */
uint8_t                 *g_spim131_rx_dst;       /* 0x23018BD0 */
static volatile uint32_t g_spim131_rx_chunk;     /* 0x23018BCC */
static volatile uint32_t g_spim131_rx_rem;       /* 0x23018BC8 */
static volatile uint8_t  g_spim131_busy;         /* 0x2301D8B5 */
static uint8_t           g_spim131_cs_auto_hi;   /* 0x2301D8B4 */
static volatile uint8_t  g_spim131_rx_active;    /* 0x2301D8B3 */
static volatile uint8_t  g_spim131_rx_first;     /* 0x2301D8B2 */
static volatile uint8_t  g_spim131_inited;       /* 0x2301D8B1 */

static inline uint8_t spim131_busy_poll(const nrfx_spim_t *inst)
{
	if (inst == &g_spim131_ctx) {
		return g_spim131_busy;
	}
	return 0U;
}

/* ============================================================================
 * SPIM133 Low-Level EasyDMA Driver (0x2300983C..0x23009BEC)
 * ============================================================================ */

/* 0x2300983C */
uint8_t spim131_is_busy(const nrfx_spim_t *inst)
{
	if (inst == &g_spim131_ctx) {
		return g_spim131_busy;
	}
	return 0U;
}

/* 0x23009854 */
uint8_t spim131_xfer_rx_active(const nrfx_spim_t *inst)
{
	if (inst == &g_spim131_ctx) {
		return g_spim131_rx_active;
	}
	return 0U;
}

/* 0x2300986C */
void spim131_uninit(void)
{
	nrfx_spim_uninit(&g_spim131_ctx);
	g_spim131_inited = 0U;

	/* Park P2.1 (SCK), P2.8 (MOSI), P2.7 (MISO) as disconnected input */
	P723_GPIO2->OUTCLR = (1UL << 1);
	P723_GPIO2->PIN_CNF[1] = (P723_GPIO2->PIN_CNF[1] & 0xFFFCF0F0UL) | 2UL;
	P723_GPIO2->OUTCLR = (1UL << 8);
	P723_GPIO2->PIN_CNF[8] = (P723_GPIO2->PIN_CNF[8] & 0xFFFCF0F0UL) | 2UL;
	P723_GPIO2->PIN_CNF[7] = (P723_GPIO2->PIN_CNF[7] & 0xFFFCF0F0UL) | 2UL;
}

/* 0x230098C8 */
void spim131_xfer_rx(void)
{
	NRF_SPIM_Type *p_reg = g_spim131_ctx.p_reg;

	p_reg->EVENTS_END = 0U;
	(void)p_reg->EVENTS_END;

	if (g_spim131_rx_active == 0U) {
		g_spim131_busy = 0U;
		if (g_spim131_cs_auto_hi != 0U) {
			P723_GPIO2->OUTSET = P723_P2_CS_BIT;
		}
		if (g_spim131_rx_chunk != 0U) {
			memcpy(g_spim131_rx_dst, g_spim131_rx, g_spim131_rx_chunk);
			g_spim131_rx_chunk = 0U;
		}
	} else {
		if (g_spim131_rx_first == 0U) {
			memcpy(g_spim131_rx_dst, g_spim131_rx, g_spim131_rx_chunk);
			g_spim131_rx_dst += g_spim131_rx_chunk;
			p_reg = g_spim131_ctx.p_reg;
		} else {
			g_spim131_rx_first = 0U;
		}

		if (g_spim131_rx_rem > 576U) {
			g_spim131_rx_chunk = 576U;
			g_spim131_rx_rem -= 576U;
		} else {
			g_spim131_rx_chunk = g_spim131_rx_rem;
			g_spim131_rx_rem = 0U;
		}

		p_reg->DMA.TX.MAXCNT = 0U;
		p_reg->DMA.RX.MAXCNT = g_spim131_rx_chunk;
		if (g_spim131_rx_rem == 0U) {
			g_spim131_rx_active = 0U;
		}
		p_reg->TASKS_START = 1U;
	}
}

/* 0x23009990 */
void spim131_init_8mhz(void)
{
	nrfx_spim_config_t cfg = { 0 };

	cfg.sck_pin       = 0x41U; /* P2.1 */
	cfg.mosi_pin      = 0x48U; /* P2.8 */
	cfg.miso_pin      = 0x47U; /* P2.7 */
	cfg.ss_pin        = NRF_SPIM_PIN_NOT_CONNECTED;
	cfg.irq_priority  = 3U;
	cfg.frequency     = 8000000UL;
	cfg.mode          = NRF_SPIM_MODE_3;
	cfg.rx_delay      = 1U;
	cfg.skip_gpio_cfg = true;
	cfg.skip_psel_cfg = true;

	arch_irq_enable(P723_SPIM133_IRQn);
	IRQ_DIRECT_CONNECT(P723_SPIM133_IRQn, 3, spim131_xfer_rx, 0);

	/* Configure P2.6 CS high, P2.1 SCK, P2.8 MOSI, P2.7 MISO high-drive */
	P723_GPIO2->OUTSET = P723_P2_CS_BIT;
	P723_GPIO2->PIN_CNF[6] = (P723_GPIO2->PIN_CNF[6] & 0xFFFCF0F0UL) | 3UL;
	P723_GPIO2->PIN_CNF[1] = (P723_GPIO2->PIN_CNF[1] & 0xFFFCF0F0UL) | 0x501UL;
	P723_GPIO2->PIN_CNF[8] = (P723_GPIO2->PIN_CNF[8] & 0xFFFCF0F0UL) | 0x503UL;
	P723_GPIO2->PIN_CNF[7] = (P723_GPIO2->PIN_CNF[7] & 0xFFFCF0F0UL) | 0x500UL;

	if (g_spim131_inited == 0U) {
		(void)nrfx_spim_init(&g_spim131_ctx, &cfg, NULL, NULL);
		g_spim131_inited = 1U;
	}

	NRF_SPIM_Type *p_reg = g_spim131_ctx.p_reg;
	p_reg->ENABLE = SPIM_ENABLE_ENABLE_Enabled;
	p_reg->INTENSET = SPIM_INTENSET_END_Msk;
	p_reg->EVENTS_END = 0U;
	(void)p_reg->EVENTS_END;
	p_reg->DMA.TX.PTR = (uint32_t)g_spim131_tx;
	p_reg->DMA.RX.PTR = (uint32_t)g_spim131_rx;
}

/* 0x23009A84 */
int spim131_tx_rx_sync(const nrfx_spim_t *inst, const void *tx_buf,
		       void *rx_buf, uint32_t rx_len)
{
	g_spim131_rx_dst = (uint8_t *)rx_buf;
	g_spim131_rx_rem = rx_len;

	if (inst == &g_spim131_ctx) {
		g_spim131_cs_auto_hi = 0U;
	}
	g_spim131_rx_active = 1U;
	g_spim131_rx_first = 1U;

	if (inst == &g_spim131_ctx) {
		if (g_spim131_busy != 0U) {
			return 2;
		}
		if (tx_buf != NULL) {
			inst->p_reg->DMA.TX.MAXCNT = 1U;
			inst->p_reg->DMA.RX.MAXCNT = 0U;
		} else {
			inst->p_reg->DMA.RX.MAXCNT = 1U;
			inst->p_reg->DMA.TX.MAXCNT = 0U;
		}
		g_spim131_busy = 1U;
	}

	inst->p_reg->TASKS_START = 1U;
	while (spim131_busy_poll(inst) != 0U) {
	}
	return 0;
}

/* 0x23009B10 */
int spim131_tx_rx_async(const nrfx_spim_t *inst, const void *tx_buf,
			void *rx_buf, uint32_t rx_len)
{
	g_spim131_rx_dst = (uint8_t *)rx_buf;
	g_spim131_rx_rem = rx_len;

	if (inst == &g_spim131_ctx) {
		g_spim131_cs_auto_hi = 1U;
	}
	g_spim131_rx_active = 1U;
	g_spim131_rx_first = 1U;

	if (inst == &g_spim131_ctx) {
		if (g_spim131_busy != 0U) {
			return 2;
		}
		if (tx_buf != NULL) {
			inst->p_reg->DMA.TX.MAXCNT = 1U;
			inst->p_reg->DMA.RX.MAXCNT = 0U;
		} else {
			inst->p_reg->DMA.RX.MAXCNT = 1U;
			inst->p_reg->DMA.TX.MAXCNT = 0U;
		}
		g_spim131_busy = 1U;
	}

	inst->p_reg->TASKS_START = 1U;
	return 0;
}

/* 0x23009B8C */
int spim131_tx_sync(const nrfx_spim_t *inst, const void *tx_buf, uint32_t tx_len)
{
	if (inst == &g_spim131_ctx) {
		g_spim131_cs_auto_hi = 0U;
		if (g_spim131_busy != 0U) {
			return 2;
		}
		if (tx_buf != NULL) {
			inst->p_reg->DMA.TX.MAXCNT = tx_len;
			inst->p_reg->DMA.RX.MAXCNT = 0U;
		} else {
			inst->p_reg->DMA.RX.MAXCNT = tx_len;
			inst->p_reg->DMA.TX.MAXCNT = 0U;
		}
		g_spim131_busy = 1U;
	}

	inst->p_reg->TASKS_START = 1U;
	while (spim131_busy_poll(inst) != 0U) {
	}
	return 0;
}
