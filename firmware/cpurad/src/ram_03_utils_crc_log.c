/*
 * ASUS ROG Harpe II Ace (P723) — Nordic nRF54H20 (cpurad)
 * TU ram_03: Polling-Rate Predicates, CRC16 & Debug Hex/String Logger
 * (0x23003E34..0x23003FD4, 8 functions)
 */

#include "p723_unified.h"

/* 0x23003E34..0x23003E48 (20 B) */
__attribute__((noinline))
uint32_t main_sub_23003e34(void)
{
    return (g_poll_rate_idx == 1) ? 1U : 0U;
}

/* 0x23003E48..0x23003E5C (20 B) */
uint32_t main_sub_23003e48(void)
{
    return (g_poll_rate_idx >= 1 && g_poll_rate_idx <= 2) ? 1U : 0U;
}

/* 0x23003E5C..0x23003E84 (40 B) */
uint16_t crc16_calc(uint8_t slot_idx, const void *buf, uint32_t len)
{
    uint16_t sum = 0U;
    const uint8_t *p = (const uint8_t *)buf;

    if (p != NULL) {
        uint32_t even_len = len & ~1U;
        for (uint32_t i = 0U; i < even_len; i += 2U) {
            uint16_t w;
            memcpy(&w, p + i, sizeof(w));
            sum = (uint16_t)(sum + w);
        }
        if ((len & 1U) != 0U) {
            sum = (uint16_t)(sum + (uint16_t)p[even_len]);
        }
    }

    return (uint16_t)((sum & 0xFFF0U) | (uint16_t)(((uint32_t)slot_idx + 1U) & 0x0FU));
}

static inline void dbg_put_hex_byte(uint8_t val)
{
    uint8_t hi = val >> 4;
    uint8_t lo = val & 0x0FU;

    dbg_uart_putc((hi > 9U) ? (uint8_t)(hi + 0x37U) : (uint8_t)(hi + 0x30U));
    dbg_uart_putc((lo > 9U) ? (uint8_t)(lo + 0x37U) : (uint8_t)(lo + 0x30U));
}

/* 0x23003E84..0x23003EB8 (52 B) */
__attribute__((noinline))
void main_sub_23003e84(uint8_t val)
{
    uint8_t hi = val >> 4;
    uint8_t lo = val & 0x0FU;

    dbg_uart_putc((hi > 9U) ? (uint8_t)(hi + 0x37U) : (uint8_t)(hi + 0x30U));
    dbg_uart_putc((lo > 9U) ? (uint8_t)(lo + 0x37U) : (uint8_t)(lo + 0x30U));
    dbg_uart_putc(',');
}

/* 0x23003EB8..0x23003EBC (4 B) */
void main_sub_23003eb8(uint8_t ch)
{
    dbg_uart_putc(ch);
}

/* 0x23003EBC..0x23003F5C (160 B) */
__attribute__((noinline))
void main_sub_23003ebc(uint32_t val)
{
    dbg_put_hex_byte((uint8_t)(val >> 24));
    dbg_put_hex_byte((uint8_t)(val >> 16));
    dbg_put_hex_byte((uint8_t)(val >> 8));
    dbg_put_hex_byte((uint8_t)val);
    dbg_uart_putc(',');
}

/* 0x23003F5C..0x23003F7C (32 B) */
__attribute__((noinline))
void main_sub_23003f5c(const char *s)
{
    while (*s != '\0') {
        dbg_uart_putc((uint8_t)*s++);
    }
    dbg_uart_putc('\n');
}

/* 0x23003F7C..0x23003FD4 (88 B) */
__attribute__((noinline))
void main_sub_23003f7c(uint16_t val)
{
    uint32_t hi_src = val;
    uint8_t hi = (uint8_t)((hi_src >> 12) & 0x0FU);
    uint8_t lo = (uint8_t)((val >> 8) & 0x0FU);

    dbg_uart_putc((hi > 9U) ? (uint8_t)(hi + 0x37U) : (uint8_t)(hi + 0x30U));
    dbg_uart_putc((lo > 9U) ? (uint8_t)(lo + 0x37U) : (uint8_t)(lo + 0x30U));
    dbg_put_hex_byte((uint8_t)val);
    dbg_uart_putc(',');
}
