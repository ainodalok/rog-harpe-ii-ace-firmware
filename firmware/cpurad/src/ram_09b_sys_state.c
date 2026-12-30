/*
 * ASUS ROG Harpe II Ace (P723) — Nordic nRF54H20 (cpurad)
 * TU ram_09b: Global System State & Mode-Split Safe BT Slot Wipe
 */

#include <string.h>
#include "p723_unified.h"

/* Global system state (.bss) */
uint32_t                g_rf_test_flag;         /* 0x23019CD0 */
uint32_t                g_ble_unpair_magic;     /* 0x23019CCC */
struct p723_dfu_mailbox g_dfu_mailbox;          /* 0x23019CB8 */
atomic_t                g_sys_flags;            /* 0x23019CB4 */
uint32_t                g_conn_mode;            /* 0x23019CB0 */
uint32_t                g_macro_slot_tbl[8][3]; /* 0x23019C50 */
uint32_t                g_macro_active_slot[3]; /* 0x23019C44 */
uint16_t                g_usb_boot_retry;       /* 0x2301D864 */
uint8_t                 g_rf_on_dumb_charger;
volatile uint8_t        g_sleep_btn_wake;
volatile uint32_t       g_usb_sof_cnt;

/* Mode-split safe BLE bond wipe:
 * - In BLE mode, Zephyr Settings/NVS is mounted on 0x0E19D000; delegate to
 *   ble_wipe_all_bonds() so bonds/IDs are cleared safely via Zephyr BT APIs.
 * - In USB / 2.4 GHz RF mode, BLE/NVS is NOT mounted; open fa1 first, erase
 *   both NVS and legacy shadow regions, and reset persisted slot map to {0,{1,2,3}}.
 */
void bt_slots_wipe_all(void)
{
	if ((g_conn_mode & P723_CONN_BLE) != 0U) {
		ble_wipe_all_bonds();
		return;
	}

	static const uint8_t default_ids[P723_BLE_SLOT_COUNT] = { 1U, 2U, 3U };

	mram_open_fa1_nvs();
	if (g_mram_fa1_nvs != NULL) {
		mram_erase_region(P723_MRAM_NVS_BASE, P723_MRAM_NVS_SIZE, 1U);
	}

	/* Clean legacy stock shadow region (0x0E1A2580..0x0E1A357F) so no stale bytes linger */
	mram_erase_region(P723_MRAM_BLE_SLOT0_ADDR, P723_MRAM_BLE_SLOTS_TOTAL, 0U);

	g_ble_slot_idx = 0U;
	memcpy(g_ble_slot_bt_id, default_ids, sizeof(default_ids));
	(void)mram_write_ble_slot_map(0U, default_ids);
}
