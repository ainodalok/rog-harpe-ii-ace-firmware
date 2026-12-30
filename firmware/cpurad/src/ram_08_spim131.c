/*
 * ASUS ROG Harpe II Ace (P723) — Nordic nRF54H20 (cpurad)
 * TU ram_08: SPIM133 Low-Level 8 MHz EasyDMA Driver
 * (0x2300983C..0x23009BEC, 8 functions)
 *
 * SPIM133 sensor driver invariants:
 *  - Manual GPIO P2.6 CS control is strictly preserved (HW CSN NEVER enabled).
 *  - Glitch-free pin parking on uninit: CS=HIGH, SCK=HIGH (Mode 3 CPOL=1),
 *    MOSI=LOW as driven outputs; SPIM133->ENABLE = 0UL to save idle/sleep power.
 *  - Zero DMA global overwrite races, __DMB()-ordered busy=0 completion after
 *    RX copy & CS deassert, PixArt t_SRAD >= 2 us between address TX and RX,
 *    and bounded timeouts on every synchronous wait.
 */

#include <errno.h>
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

/* Zero-initialized (.bss) SPIM133 transfer state */
uint8_t                 *g_spim131_rx_dst;       /* 0x23018BD0 */
static volatile uint32_t g_spim131_rx_chunk;     /* 0x23018BCC */
static volatile uint32_t g_spim131_rx_rem;       /* 0x23018BC8 */
static volatile uint8_t  g_spim131_busy;         /* 0x2301D8B5 */
static volatile uint8_t  g_spim131_cs_auto_hi;   /* 0x2301D8B4 */
static volatile uint8_t  g_spim131_rx_active;    /* 0x2301D8B3 */
static volatile uint8_t  g_spim131_rx_first;     /* 0x2301D8B2 */
static volatile uint8_t  g_spim131_inited;       /* 0x2301D8B1 */

static inline uint32_t spim131_us_to_cycles(uint32_t us)
{
	uint32_t cyc = (uint32_t)(((uint64_t)us * (uint64_t)sys_clock_hw_cycles_per_sec()) / 1000000ULL);
	return (cyc != 0U) ? cyc : 1U;
}

static inline uint8_t spim131_busy_poll(const nrfx_spim_t *inst)
{
	if (inst == &g_spim131_ctx) {
		return g_spim131_busy;
	}
	return 0U;
}

static void spim131_abort_stuck(NRF_SPIM_Type *p_reg)
{
	unsigned int key = irq_lock();

	p_reg->INTENCLR = SPIM_INTENSET_END_Msk;
	p_reg->EVENTS_STOPPED = 0U;
	p_reg->TASKS_STOP = 1U;
	__DSB();
	irq_unlock(key);

	uint32_t start = k_cycle_get_32();
	uint32_t limit = spim131_us_to_cycles(50U);

	while (p_reg->EVENTS_STOPPED == 0U) {
		if ((uint32_t)(k_cycle_get_32() - start) >= limit) {
			break;
		}
	}

	key = irq_lock();
	p_reg->EVENTS_END = 0U;
	p_reg->EVENTS_STOPPED = 0U;
	(void)p_reg->EVENTS_END;
	g_spim131_rx_active = 0U;
	g_spim131_rx_first = 0U;
	g_spim131_rx_chunk = 0U;
	g_spim131_rx_rem = 0U;
	if (g_spim131_cs_auto_hi != 0U) {
		P723_GPIO2->OUTSET = P723_P2_CS_BIT;
	}
	__DMB();
	g_spim131_busy = 0U;
	if (p_reg->ENABLE != 0UL) {
		p_reg->INTENSET = SPIM_INTENSET_END_Msk;
	}
	irq_unlock(key);
}

static int spim131_wait_done(const nrfx_spim_t *inst, uint32_t timeout_us)
{
	uint32_t start = k_cycle_get_32();
	uint32_t limit = spim131_us_to_cycles(timeout_us);

	while (spim131_busy_poll(inst) != 0U) {
		if ((uint32_t)(k_cycle_get_32() - start) >= limit) {
			spim131_abort_stuck(inst->p_reg);
			return -ETIMEDOUT;
		}
	}
	return 0;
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
	NRF_SPIM_Type *p_reg = g_spim131_ctx.p_reg;

	/* Wait (bounded ~100 us) for any in-flight DMA transfer, aborting via TASKS_STOP if stuck */
	if (g_spim131_inited != 0U && p_reg->ENABLE != 0UL) {
		if (g_spim131_busy != 0U) {
			(void)spim131_wait_done(&g_spim131_ctx, 100U);
		}
		p_reg->INTENCLR = 0xFFFFFFFFUL;
		p_reg->EVENTS_END = 0U;
		p_reg->EVENTS_STOPPED = 0U;
		(void)p_reg->EVENTS_END;
	} else {
		p_reg->INTENCLR = 0xFFFFFFFFUL;
	}

	irq_disable(P723_SPIM133_IRQn);
	NVIC_ClearPendingIRQ((IRQn_Type)P723_SPIM133_IRQn);

	/*
	 * Pin-parking sequence:
	 * Pre-load GPIO output latches & driven-output PIN_CNF BEFORE disabling SPIM133
	 * so handoff is glitch-free with zero CMOS leakage on the live optical sensor:
	 *   P2.6 (CS)   = HIGH (driven output, sensor deselected)
	 *   P2.1 (SCK)  = HIGH (driven output, SPI Mode 3 CPOL=1 idle state)
	 *   P2.8 (MOSI) = LOW  (driven output, never floating input)
	 *   P2.7 (MISO) = disconnected input (sensor tri-states MISO when CS=HIGH)
	 */
	P723_GPIO2->OUTSET = P723_P2_CS_BIT | BIT(1);
	P723_GPIO2->OUTCLR = BIT(8);
	__DSB();
	P723_GPIO2->PIN_CNF[6] = (P723_GPIO2->PIN_CNF[6] & 0xFFFCF0F0UL) | 3UL;
	P723_GPIO2->PIN_CNF[1] = (P723_GPIO2->PIN_CNF[1] & 0xFFFCF0F0UL) | 3UL;
	P723_GPIO2->PIN_CNF[8] = (P723_GPIO2->PIN_CNF[8] & 0xFFFCF0F0UL) | 3UL;
	P723_GPIO2->PIN_CNF[7] = (P723_GPIO2->PIN_CNF[7] & 0xFFFCF0F0UL) | 2UL;
	__DSB();

	/* Power down SPIM133 peripheral (saves real idle & sleep current) */
	p_reg->ENABLE = 0UL;
	(void)p_reg->ENABLE;
	__DSB();

	if (g_spim131_inited != 0U) {
		nrfx_spim_uninit(&g_spim131_ctx);
		g_spim131_inited = 0U;
	}

	g_spim131_busy       = 0U;
	g_spim131_rx_active  = 0U;
	g_spim131_rx_first   = 0U;
	g_spim131_rx_chunk   = 0U;
	g_spim131_rx_rem     = 0U;
	g_spim131_cs_auto_hi = 0U;
	g_sensor_spi_en      = 0U;
}

/* 0x230098C8 */
void spim131_xfer_rx(void)
{
	NRF_SPIM_Type *p_reg = g_spim131_ctx.p_reg;

	p_reg->EVENTS_END = 0U;
	(void)p_reg->EVENTS_END;

	if (g_spim131_busy == 0U) {
		return;
	}

	if (g_spim131_rx_active == 0U) {
		/* Copy RX data and raise CS BEFORE clearing busy (with __DMB()) */
		if (g_spim131_rx_chunk != 0U && g_spim131_rx_dst != NULL) {
			__DMB();
			memcpy(g_spim131_rx_dst, g_spim131_rx, g_spim131_rx_chunk);
			g_spim131_rx_chunk = 0U;
		}
		if (g_spim131_cs_auto_hi != 0U) {
			P723_GPIO2->OUTSET = P723_P2_CS_BIT;
		}
		__DMB();
		g_spim131_busy = 0U;
	} else {
		if (g_spim131_rx_first == 0U) {
			if (g_spim131_rx_chunk != 0U && g_spim131_rx_dst != NULL) {
				__DMB();
				memcpy(g_spim131_rx_dst, g_spim131_rx, g_spim131_rx_chunk);
				g_spim131_rx_dst += g_spim131_rx_chunk;
			}
		} else {
			g_spim131_rx_first = 0U;
			/* PixArt AimPoint Pro t_SRAD / t_SRAD_MOTBR >= 2 us (3 ticks on 1 MHz GRTC) */
			delay_us_busy(3U);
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
		__DMB();
		p_reg->TASKS_START = 1U;
	}
}

/* 0x23009990 */
void spim131_init_8mhz(void)
{
	NRF_SPIM_Type *p_reg = g_spim131_ctx.p_reg;
	nrfx_spim_config_t cfg = { 0 };

	/*
	 * Hardware CSN must NOT be enabled on SPIM133:
	 * Manual GPIO P2.6 CS is required for 2-phase register reads, 6B burst,
	 * and 1296B multi-chunk raw frame grab.
	 */
	cfg.sck_pin       = 0x41U; /* P2.1 */
	cfg.mosi_pin      = 0x48U; /* P2.8 */
	cfg.miso_pin      = 0x47U; /* P2.7 */
	cfg.ss_pin        = NRF_SPIM_PIN_NOT_CONNECTED;
	cfg.irq_priority  = 3U;
	cfg.orc           = 0x00U;
	cfg.frequency     = 8000000UL;
	cfg.mode          = NRF_SPIM_MODE_3;
	cfg.bit_order     = NRF_SPIM_BIT_ORDER_MSB_FIRST;
	cfg.miso_pull     = NRF_GPIO_PIN_NOPULL;
#if NRFX_CHECK(NRFX_SPIM_EXTENDED_ENABLED)
	cfg.dcx_pin       = NRF_SPIM_PIN_NOT_CONNECTED;
	cfg.rx_delay      = 1U;
	cfg.use_hw_ss     = false;
	cfg.ss_duration   = NRF_SPIM_CSNDUR_DEFAULT;
#endif
	cfg.skip_gpio_cfg = true;
	cfg.skip_psel_cfg = false;

	/* Disable IRQ and SPIM133 cleanly before pin setup & nrfx_spim_init() */
	irq_disable(P723_SPIM133_IRQn);
	p_reg->INTENCLR = 0xFFFFFFFFUL;
	p_reg->ENABLE = 0UL;
	(void)p_reg->ENABLE;
	__DSB();

	/*
	 * Set CS (P2.6)=HIGH, SCK (P2.1)=HIGH, MOSI (P2.8)=LOW BEFORE
	 * configuring output direction so zero glitch pulse occurs on SCK/CS.
	 */
	P723_GPIO2->OUTSET = P723_P2_CS_BIT | BIT(1);
	P723_GPIO2->OUTCLR = BIT(8);
	__DSB();
	P723_GPIO2->PIN_CNF[6] = (P723_GPIO2->PIN_CNF[6] & 0xFFFCF0F0UL) | 3UL;
	P723_GPIO2->PIN_CNF[1] = (P723_GPIO2->PIN_CNF[1] & 0xFFFCF0F0UL) | 0x501UL;
	P723_GPIO2->PIN_CNF[8] = (P723_GPIO2->PIN_CNF[8] & 0xFFFCF0F0UL) | 0x503UL;
	P723_GPIO2->PIN_CNF[7] = (P723_GPIO2->PIN_CNF[7] & 0xFFFCF0F0UL) | 0x500UL;
	__DSB();

	if (g_spim131_inited == 0U) {
		(void)nrfx_spim_init(&g_spim131_ctx, &cfg, NULL, NULL);
		g_spim131_inited = 1U;
	} else {
		(void)nrfx_spim_reconfigure(&g_spim131_ctx, &cfg);
	}

	g_spim131_busy       = 0U;
	g_spim131_rx_active  = 0U;
	g_spim131_rx_first   = 0U;
	g_spim131_rx_chunk   = 0U;
	g_spim131_rx_rem     = 0U;
	g_spim131_cs_auto_hi = 0U;

	/* Connect ISR and configure DMA/events BEFORE enabling SPIM IRQ */
	IRQ_DIRECT_CONNECT(P723_SPIM133_IRQn, 3, spim131_xfer_rx, 0);
	p_reg->DMA.TX.PTR = (uint32_t)g_spim131_tx;
	p_reg->DMA.RX.PTR = (uint32_t)g_spim131_rx;
	p_reg->EVENTS_END = 0U;
	p_reg->EVENTS_STOPPED = 0U;
	(void)p_reg->EVENTS_END;
	p_reg->ENABLE = SPIM_ENABLE_ENABLE_Enabled;
	p_reg->INTENSET = SPIM_INTENSET_END_Msk;
	NVIC_ClearPendingIRQ((IRQn_Type)P723_SPIM133_IRQn);
	arch_irq_enable(P723_SPIM133_IRQn);

	/* Mark SPI enabled so USB 8 kHz loop does not re-init 8,000x/s */
	g_sensor_spi_en = 1U;
}

/* 0x23009A84 */
int spim131_tx_rx_sync(const nrfx_spim_t *inst, const void *tx_buf,
		       void *rx_buf, uint32_t rx_len)
{
	if (inst != &g_spim131_ctx || rx_buf == NULL || rx_len == 0U) {
		return -EINVAL;
	}

	NRF_SPIM_Type *p_reg = inst->p_reg;
	if (g_spim131_inited == 0U || p_reg->ENABLE == 0UL) {
		return -EIO;
	}

	/* Wait for any prior transfer BEFORE touching DMA/state globals */
	if (g_spim131_busy != 0U) {
		int rc = spim131_wait_done(inst, 100U);
		if (rc != 0) {
			return rc;
		}
	}

	unsigned int key = irq_lock();
	if (g_spim131_busy != 0U) {
		irq_unlock(key);
		return 2;
	}

	g_spim131_rx_dst     = (uint8_t *)rx_buf;
	g_spim131_rx_rem     = rx_len;
	g_spim131_rx_chunk   = 0U;
	g_spim131_cs_auto_hi = 0U;
	g_spim131_rx_active  = 1U;
	g_spim131_rx_first   = 1U;
	g_spim131_busy       = 1U;

	if (tx_buf != NULL) {
		if (tx_buf != (const void *)g_spim131_tx) {
			g_spim131_tx[0] = *(const uint8_t *)tx_buf;
		}
		p_reg->DMA.TX.MAXCNT = 1U;
		p_reg->DMA.RX.MAXCNT = 0U;
	} else {
		p_reg->DMA.RX.MAXCNT = 1U;
		p_reg->DMA.TX.MAXCNT = 0U;
	}

	p_reg->EVENTS_END = 0U;
	(void)p_reg->EVENTS_END;
	__DMB();
	p_reg->TASKS_START = 1U;
	irq_unlock(key);

	/* Bounded timeout: 100 us for reg/burst reads; scaled for 1296B raw frame grab (~1.3 ms @ 8 MHz) */
	uint32_t timeout_us = (rx_len <= 32U) ? 100U : (100U + (rx_len * 2U));
	return spim131_wait_done(inst, timeout_us);
}

/* 0x23009B10 */
int spim131_tx_rx_async(const nrfx_spim_t *inst, const void *tx_buf,
			void *rx_buf, uint32_t rx_len)
{
	if (inst != &g_spim131_ctx || rx_buf == NULL || rx_len == 0U) {
		return -EINVAL;
	}

	NRF_SPIM_Type *p_reg = inst->p_reg;
	if (g_spim131_inited == 0U || p_reg->ENABLE == 0UL) {
		return -EIO;
	}

	unsigned int key = irq_lock();
	/* Never overwrite DMA/state globals while previous transfer is busy */
	if (g_spim131_busy != 0U) {
		irq_unlock(key);
		return 2;
	}

	g_spim131_rx_dst     = (uint8_t *)rx_buf;
	g_spim131_rx_rem     = rx_len;
	g_spim131_rx_chunk   = 0U;
	g_spim131_cs_auto_hi = 1U;
	g_spim131_rx_active  = 1U;
	g_spim131_rx_first   = 1U;
	g_spim131_busy       = 1U;

	if (tx_buf != NULL) {
		if (tx_buf != (const void *)g_spim131_tx) {
			g_spim131_tx[0] = *(const uint8_t *)tx_buf;
		}
		p_reg->DMA.TX.MAXCNT = 1U;
		p_reg->DMA.RX.MAXCNT = 0U;
	} else {
		p_reg->DMA.RX.MAXCNT = 1U;
		p_reg->DMA.TX.MAXCNT = 0U;
	}

	p_reg->EVENTS_END = 0U;
	(void)p_reg->EVENTS_END;
	__DMB();
	p_reg->TASKS_START = 1U;
	irq_unlock(key);
	return 0;
}

/* 0x23009B8C */
int spim131_tx_sync(const nrfx_spim_t *inst, const void *tx_buf, uint32_t tx_len)
{
	if (inst != &g_spim131_ctx || tx_len == 0U) {
		return -EINVAL;
	}
	if (tx_buf != NULL && tx_len > sizeof(g_spim131_tx)) {
		return -EINVAL;
	}
	if (tx_buf == NULL && tx_len > sizeof(g_spim131_rx)) {
		return -EINVAL;
	}

	NRF_SPIM_Type *p_reg = inst->p_reg;
	if (g_spim131_inited == 0U || p_reg->ENABLE == 0UL) {
		return -EIO;
	}

	/* Wait for any prior transfer BEFORE touching DMA/state globals */
	if (g_spim131_busy != 0U) {
		int rc = spim131_wait_done(inst, 100U);
		if (rc != 0) {
			return rc;
		}
	}

	unsigned int key = irq_lock();
	if (g_spim131_busy != 0U) {
		irq_unlock(key);
		return 2;
	}

	g_spim131_rx_dst     = NULL;
	g_spim131_rx_rem     = 0U;
	g_spim131_rx_chunk   = 0U;
	g_spim131_cs_auto_hi = 0U;
	g_spim131_rx_active  = 0U;
	g_spim131_rx_first   = 0U;
	g_spim131_busy       = 1U;

	if (tx_buf != NULL) {
		if (tx_buf != (const void *)g_spim131_tx) {
			memcpy(g_spim131_tx, tx_buf, tx_len);
		}
		p_reg->DMA.TX.MAXCNT = tx_len;
		p_reg->DMA.RX.MAXCNT = 0U;
	} else {
		p_reg->DMA.RX.MAXCNT = tx_len;
		p_reg->DMA.TX.MAXCNT = 0U;
	}

	p_reg->EVENTS_END = 0U;
	(void)p_reg->EVENTS_END;
	__DMB();
	p_reg->TASKS_START = 1U;
	irq_unlock(key);

	return spim131_wait_done(inst, 100U);
}
