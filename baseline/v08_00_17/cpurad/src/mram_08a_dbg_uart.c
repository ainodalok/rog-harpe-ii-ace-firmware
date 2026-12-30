/*
 * ASUS ROG Harpe II Ace (P723) — Nordic nRF54H20 (cpurad)
 * TU mram_08a: Debug UART Ring Buffer (0x0E08B47C..0x0E08B5D4, 5 functions)
 */

#include <string.h>
#include <zephyr/kernel.h>
#include "p723_unified.h"

static uint8_t  g_dbg_ring[0x1000];             /* 0x23018C44 */
uint16_t        g_dbg_ring_rd;                  /* 0x2301D860 */
uint16_t        g_dbg_ring_wr;                  /* 0x2301D862 */
uint8_t         g_dbg_uart_enabled;             /* 0x2301D8B9 */

/* @mram 0x0E08B47C..0x0E08B4A8 cat=143 */
void dbg_uart_init(void)
{
	uint8_t en = g_dbg_uart_enabled;

	g_dbg_ring_wr = 0U;
	g_dbg_ring_rd = 0U;
	if (en == 1U) {
		uarte137_init(&g_uarte137_inst);
	}
}

/* @mram 0x0E08B4A8..0x0E08B4E8 cat=144 */
void dbg_uart_putc(uint8_t ch)
{
	uint16_t wr = g_dbg_ring_wr;
	uint16_t rd = g_dbg_ring_rd;
	int32_t diff = (int32_t)wr - (int32_t)rd;

	if (diff == -1 || diff > 0x0FFE) {
		return;
	}

	uint16_t next = (uint16_t)(wr + 1U);

	if (next >= 0x1000U) {
		next = 0U;
	}
	g_dbg_ring_wr = next;
	g_dbg_ring[wr] = ch;
}

/* @mram 0x0E08B4E8..0x0E08B540 cat=144 */
__noinline void dbg_uart_kick_tx(void)
{
	uint16_t wr = g_dbg_ring_wr;
	uint16_t rd = g_dbg_ring_rd;
	int32_t len = (wr > rd) ? ((int32_t)wr - (int32_t)rd) : (0x1000 - (int32_t)rd);

	if (len >= 0x40) {
		len = 0x40;
	}

	memcpy(g_uarte137_tx_dma, &g_dbg_ring[rd], (size_t)len);
	if (uarte137_tx_start(&g_uarte137_inst, g_uarte137_tx_dma, (uint32_t)len) == 0) {
		uint16_t next = (uint16_t)(g_dbg_ring_rd + (uint16_t)len);

		if (next < 0x1000U) {
			g_dbg_ring_rd = next;
		} else {
			g_dbg_ring_rd = 0U;
		}
	}
}

/* @mram 0x0E08B540..0x0E08B5AC cat=145 */
uint8_t dbg_uart_read_buf(uint8_t *dst, uint32_t max_len)
{
	if (g_dbg_uart_enabled == 1U) {
		g_dbg_uart_enabled = 0U;
		uarte137_uninit(&g_uarte137_inst);
	}

	uint16_t wr = g_dbg_ring_wr;
	uint16_t rd = g_dbg_ring_rd;

	if (wr == rd) {
		return 0U;
	}

	int32_t avail = (wr > rd) ? ((int32_t)wr - (int32_t)rd) : (0x1000 - (int32_t)rd);
	int32_t n = ((int32_t)max_len >= avail) ? avail : (int32_t)max_len;

	memcpy(dst, &g_dbg_ring[rd], (size_t)n);

	uint16_t next = (uint16_t)(g_dbg_ring_rd + (uint16_t)n);

	if (next >= 0x1000U) {
		next = 0U;
	}
	g_dbg_ring_rd = next;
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

