/*
 * ASUS ROG Harpe II Ace (P723) — Nordic nRF54H20 (cpurad)
 * TU ram_09b: Global System State & BT Slot Wipe (0x2300A154..0x2300A190)
 */

#include <string.h>
#include "p723_unified.h"

/* Global system state (.bss, LIFO -> 0x23019C44..0x23019CD4, 0x2301D864) */
uint32_t                g_rf_test_flag;         /* 0x23019CD0 */
uint32_t                g_ble_unpair_magic;     /* 0x23019CCC */
struct p723_dfu_mailbox g_dfu_mailbox;          /* 0x23019CB8 */
uint32_t                g_sys_flags;            /* 0x23019CB4 */
uint32_t                g_conn_mode;            /* 0x23019CB0 */
uint32_t                g_macro_slot_tbl[8][3]; /* 0x23019C50 */
uint32_t                g_macro_active_slot[3]; /* 0x23019C44 */
uint16_t                g_usb_boot_retry;       /* 0x2301D864 */

/* 0x2300A154 */
void bt_slots_wipe_all(void)
{
	g_ble_slot_idx = 0U;
	mram_write_active_slot(&g_ble_slot_idx);
	for (int i = 0; i < 4; i++) {
		static const uint32_t __attribute__((section(".rodata"))) slot_addrs[4] = {
			0x0E1A2580UL, 0x0E1A2980UL, 0x0E1A2D80UL, 0x0E1A3180UL
		};
		uint32_t local_addrs[4];
		memcpy(local_addrs, slot_addrs, sizeof(local_addrs));
		(void)mram_erase_region(local_addrs[i], 0x400U, 0U);
	}
}

