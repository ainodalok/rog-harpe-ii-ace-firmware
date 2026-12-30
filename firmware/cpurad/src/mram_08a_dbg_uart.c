/*
 * ASUS ROG Harpe II Ace (P723) — Nordic nRF54H20 (cpurad)
 * TU mram_08a: Debug UART Ring Buffer (0x0E08B47C..0x0E08B5D4, 5 functions)
 */

#include <string.h>
#include <zephyr/kernel.h>
#include "p723_unified.h"

#define P723_DBG_RING_SIZE  0x200U
#define P723_DBG_RING_MASK  (P723_DBG_RING_SIZE - 1U)

static uint8_t    g_dbg_ring[P723_DBG_RING_SIZE];
volatile uint16_t g_dbg_ring_rd;                /* 0x2301D860 */
volatile uint16_t g_dbg_ring_wr;                /* 0x2301D862 */
uint8_t           g_dbg_uart_enabled;           /* 0x2301D8B9 */

/* @mram 0x0E08B47C..0x0E08B4A8 cat=143 */
void dbg_uart_init(void)
{
	unsigned int key = irq_lock();

	g_dbg_ring_wr = 0U;
	g_dbg_ring_rd = 0U;
	irq_unlock(key);

	if (g_dbg_uart_enabled == 1U) {
		uarte137_init(&g_uarte137_inst);
	}
}

/* @mram 0x0E08B4A8..0x0E08B4E8 cat=144 */
void dbg_uart_putc(uint8_t ch)
{
	unsigned int key = irq_lock();
	uint16_t wr = g_dbg_ring_wr;
	uint16_t next = (uint16_t)((wr + 1U) & P723_DBG_RING_MASK);

	g_dbg_ring[wr] = ch;
	g_dbg_ring_wr = next;
	if (next == g_dbg_ring_rd) {
		g_dbg_ring_rd = (uint16_t)((g_dbg_ring_rd + 1U) & P723_DBG_RING_MASK);
	}
	irq_unlock(key);
}

/* @mram 0x0E08B4E8..0x0E08B540 cat=144 */
__noinline void dbg_uart_kick_tx(void)
{
	if (g_uarte137_tx_busy != 0U) {
		return;
	}

	unsigned int key = irq_lock();
	uint16_t wr = g_dbg_ring_wr;
	uint16_t rd = g_dbg_ring_rd;

	if (wr == rd) {
		irq_unlock(key);
		return;
	}

	uint32_t len = (wr > rd) ? (uint32_t)(wr - rd) : (P723_DBG_RING_SIZE - (uint32_t)rd);

	if (len > sizeof(g_uarte137_tx_dma)) {
		len = sizeof(g_uarte137_tx_dma);
	}

	memcpy(g_uarte137_tx_dma, &g_dbg_ring[rd], len);
	if (uarte137_tx_start(&g_uarte137_inst, g_uarte137_tx_dma, len) == 0) {
		g_dbg_ring_rd = (uint16_t)((rd + len) & P723_DBG_RING_MASK);
	}
	irq_unlock(key);
}

/* @mram 0x0E08B540..0x0E08B5AC cat=145 */
uint8_t dbg_uart_read_buf(uint8_t *dst, uint32_t max_len)
{
	if (dst == NULL || max_len == 0U) {
		return 0U;
	}

	if (g_dbg_uart_enabled == 1U) {
		g_dbg_uart_enabled = 0U;
		uarte137_uninit(&g_uarte137_inst);
	}

	if (max_len > 255U) {
		max_len = 255U;
	}

	unsigned int key = irq_lock();
	uint16_t wr = g_dbg_ring_wr;
	uint16_t rd = g_dbg_ring_rd;

	if (wr == rd) {
		irq_unlock(key);
		return 0U;
	}

	uint32_t avail = (wr > rd) ? (uint32_t)(wr - rd) : (P723_DBG_RING_SIZE - (uint32_t)rd);
	uint32_t n = (max_len >= avail) ? avail : max_len;

	memcpy(dst, &g_dbg_ring[rd], n);
	g_dbg_ring_rd = (uint16_t)((rd + n) & P723_DBG_RING_MASK);
	irq_unlock(key);

	return (uint8_t)n;
}

/* @mram 0x0E08B5AC..0x0E08B5D4 cat=146 */
void dbg_uart_poll_tx(void)
{
	if (g_dbg_uart_enabled == 1U) {
		if (g_dbg_ring_wr != g_dbg_ring_rd) {
			dbg_uart_kick_tx();
		}
	}
}

