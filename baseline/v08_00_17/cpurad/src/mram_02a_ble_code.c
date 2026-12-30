/*
 * P723 (ASUS ROG Harpe II Ace, Nordic nRF54H20 cpurad)
 * Bluetooth LE GATT (HIDS/BAS/DIS/Vendor 0xFFF0), Advertising & 3-Slot Bond Manager
 *
 * Covers catalog entries #2..#48 (0x0E087A64..0x0E088F58).
 */

#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <sys/time.h>
#include <zephyr/kernel.h>
#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/conn.h>
#include <zephyr/bluetooth/gatt.h>
#include <zephyr/bluetooth/hci.h>
#include <zephyr/bluetooth/uuid.h>
#include <zephyr/settings/settings.h>
#include <bluetooth/services/hids.h>
#include "p723_unified.h"
#include "p723_ble_int.h"

/* ============================================================================
 * GATT & Connection Callbacks (#2..#14)
 * ========================================================================== */

/* @mram 0x0E087A64..0x0E087A68 cat=2 */
__noinline void ble_conn_le_param_updated_cb(struct bt_conn *conn,
						    struct bt_conn_le_phy_info *param)
{
	ARG_UNUSED(conn);
	ARG_UNUSED(param);
}

/* @mram 0x0E087A68..0x0E087A7C cat=3 */
__noinline void ble_vendor_fff2_ccc_cfg_changed(const struct bt_gatt_attr *attr,
						       uint16_t value)
{
	ARG_UNUSED(attr);
	g_ble_fff2_notify_en = (value == BT_GATT_CCC_NOTIFY) ? 1U : 0U;
}

/* @mram 0x0E087A7C..0x0E087A90 cat=4 */
__noinline void ble_vendor_fff4_ccc_cfg_changed(const struct bt_gatt_attr *attr,
						       uint16_t value)
{
	ARG_UNUSED(attr);
	g_ble_fff4_notify_en = (value == BT_GATT_CCC_NOTIFY) ? 1U : 0U;
}

/* @mram 0x0E087A90..0x0E087AA4 cat=5 */
__noinline void ble_bas_ccc_cfg_changed(const struct bt_gatt_attr *attr,
					       uint16_t value)
{
	ARG_UNUSED(attr);
	g_ble_bas_notify_en = (value == BT_GATT_CCC_NOTIFY) ? 1U : 0U;
}

/* @mram 0x0E087AA4..0x0E087AC0 cat=6 */
__noinline ssize_t ble_vendor_read_cb(struct bt_conn *conn,
					     const struct bt_gatt_attr *attr,
					     void *buf, uint16_t len, uint16_t offset)
{
	return bt_gatt_attr_read(conn, attr, buf, len, offset, attr->user_data, 20U);
}

/* @mram 0x0E087AC0..0x0E087AE0 cat=7 */
__noinline ssize_t ble_dis_read_pnp_id(struct bt_conn *conn,
					      const struct bt_gatt_attr *attr,
					      void *buf, uint16_t len, uint16_t offset)
{
	return bt_gatt_attr_read(conn, attr, buf, len, offset,
				 g_ble_pnp_id, sizeof(g_ble_pnp_id));
}

/* @mram 0x0E087AE0..0x0E087B00 cat=8 */
__noinline ssize_t ble_bas_read_level(struct bt_conn *conn,
					     const struct bt_gatt_attr *attr,
					     void *buf, uint16_t len, uint16_t offset)
{
	return bt_gatt_attr_read(conn, attr, buf, len, offset,
				 &g_bas_batt_level, sizeof(g_bas_batt_level));
}

/* @mram 0x0E087B00..0x0E087B3C cat=9 */
__noinline ssize_t ble_dis_read_str(struct bt_conn *conn,
					   const struct bt_gatt_attr *attr,
					   void *buf, uint16_t len, uint16_t offset)
{
	const char *str = attr->user_data;

	return bt_gatt_attr_read(conn, attr, buf, len, offset, str, (uint16_t)strlen(str));
}

/* @mram 0x0E087B3C..0x0E087BCC cat=10 */
__noinline void ble_adv_schedule(uint8_t mode)
{
	if (mode != 4U) {
		g_adv_int_min = 0x28U;
		g_adv_int_max = 0x78U;
	} else {
		g_adv_int_min = 0xA0U;
		g_adv_int_max = 0xF0U;
	}

	if (bt_le_filter_accept_list_clear() != 0) {
		return;
	}

	uint8_t id = g_bt_active_id;

	if (g_bt_bonded_flags[id] == 0U) {
		pair_timeout_start();
		led_set_pairing_mode(1U, 0U);
		k_work_submit(&g_ble_adv_work);
	} else {
		if (bt_le_filter_accept_list_add(&g_bt_bonded_addrs[id]) != 0) {
			return;
		}
		k_msgq_purge(&g_ble_adv_msgq);
		if (k_msgq_put(&g_ble_adv_msgq, &g_bt_bonded_addrs[g_bt_active_id],
			       K_NO_WAIT) == 0) {
			k_work_submit(&g_ble_adv_work);
		}
	}
}

/* @mram 0x0E087BCC..0x0E087BD8 cat=11 */
__noinline void ble_hids_cp_evt_handler(enum bt_hids_cp_evt evt)
{
	if (evt == BT_HIDS_CP_EVT_HOST_SUSP) {
		pm_notify_suspend(1U);
	}
}

/* @mram 0x0E087BD8..0x0E087C00 cat=12,13 */
__noinline ssize_t ble_vendor_write_cb(struct bt_conn *conn,
					      const struct bt_gatt_attr *attr,
					      const void *buf, uint16_t len,
					      uint16_t offset, uint8_t flags)
{
	ARG_UNUSED(conn);
	ARG_UNUSED(attr);
	ARG_UNUSED(offset);
	ARG_UNUSED(flags);

	if (len > 20U) {
		return 0;
	}

	memcpy(g_ble_vendor_rx_buf, buf, len);
	profiles_sub_23003854(g_ble_vendor_rx_buf, 20U);
	return len;
}

/* @mram 0x0E087C00..0x0E087C34 cat=14 */
__noinline void ble_hids_notify_evt_handler(enum bt_hids_notify_evt evt)
{
	switch (evt) {
	case BT_HIDS_CCCD_EVT_NOTIFY_ENABLED:
		atomic_set_bit(&g_ble_hids_flags, 0);
		break;
	case BT_HIDS_CCCD_EVT_NOTIFY_DISABLED:
		atomic_clear_bit(&g_ble_hids_flags, 0);
		break;
	default:
		break;
	}
}

/* ============================================================================
 * Address Generation, BAS Notify, Advertising & Lifecycle Callbacks (#15..#23)
 * ========================================================================== */

/* @mram 0x0E087C34..0x0E087C88 cat=15 */
__noinline void ble_gen_static_addr(bt_addr_le_t *addr, uint8_t use_rand)
{
	addr->type = BT_ADDR_LE_RANDOM;

	if (use_rand != 0U) {
		for (int i = 0; i < 6; i++) {
			int r0 = rand();
			int r1 = rand();
			int r2 = rand();

			addr->a.val[i] = (uint8_t)(r0 ^ (r1 >> 7) ^ (r2 << 3));
		}
	} else {
		p723_bt_rand_wrap(addr->a.val, 6U);
	}

	addr->a.val[5] |= 0xC0U;
}

/* @mram 0x0E087C88..0x0E087CD4 cat=16 */
__noinline void ble_bas_notify_level(uint8_t level)
{
	if (level > 100U) {
		return;
	}

	g_bas_batt_level = level;
	if (g_ble_bas_notify_en == 0U) {
		return;
	}

	(void)bt_gatt_notify(g_ble_conn, &attr_g_ble_bas_svc[1],
			     &g_bas_batt_level, sizeof(g_bas_batt_level));
}

/* @mram 0x0E087CD4..0x0E087E98 cat=17 */
__noinline void ble_adv_work_handler(struct k_work *work)
{
	struct bt_le_adv_param adv_param;
	bt_addr_le_t addr;

	ARG_UNUSED(work);

	if (!k_msgq_get(&g_ble_adv_msgq, &addr, K_NO_WAIT)) {
		char addr_buf[BT_ADDR_LE_STR_LEN];
		int err;

		if (g_ble_adv_active) {
			err = bt_le_adv_stop();
			if (!err) {
				g_ble_adv_active = false;
			}
		}

		adv_param = *BT_LE_ADV_CONN_DIR(&addr);
		adv_param.id = g_bt_active_id;
		adv_param.options |= BT_LE_ADV_OPT_DIR_ADDR_RPA;

		err = bt_le_adv_start(&adv_param, NULL, 0, NULL, 0);
		if (err) {
			return;
		}

		bt_addr_le_to_str(&addr, addr_buf, BT_ADDR_LE_STR_LEN);
	} else {
		int err;

		if (g_ble_adv_active) {
			return;
		}

		if (g_bt_bonded_flags[g_bt_active_id] != 0U) {
			adv_param = *BT_LE_ADV_CONN_FAST_1;
			adv_param.id = g_bt_active_id;
			adv_param.options |= BT_LE_ADV_OPT_FILTER_CONN;
			adv_param.interval_min = g_adv_int_min;
			adv_param.interval_max = g_adv_int_max;
			err = bt_le_adv_start(&adv_param, NULL, 0, NULL, 0);
			if (err != 0) {
				return;
			}
			g_ble_adv_active = true;
			return;
		} else {
			adv_param = *BT_LE_ADV_CONN_FAST_1;
			adv_param.id = g_bt_active_id;
			adv_param.interval_min = g_adv_int_min;
			adv_param.interval_max = g_adv_int_max;
			err = bt_le_adv_start(&adv_param, g_ble_ad, ARRAY_SIZE(g_ble_ad),
					      g_ble_sd, ARRAY_SIZE(g_ble_sd));
			if (err) {
				return;
			}
		}
	}

	g_ble_adv_active = true;
}

/* @mram 0x0E087E98..0x0E087F30 cat=18 */
__noinline void ble_security_changed_cb(struct bt_conn *conn,
					       bt_security_t level,
					       enum bt_security_err err)
{
	char addr[BT_ADDR_LE_STR_LEN];

	ARG_UNUSED(level);
	ARG_UNUSED(err);
	bt_addr_le_to_str(bt_conn_get_dst(conn), addr, sizeof(addr));
}

/* @mram 0x0E087F30..0x0E087FF4 cat=19 */
__noinline void ble_bond_foreach_cb(const struct bt_bond_info *info,
					   void *user_data)
{
	char addr[BT_ADDR_LE_STR_LEN];

	g_bt_bonded_flags[*(uint8_t *)user_data] = 1U;
	bt_addr_le_copy(&g_bt_bonded_addrs[*(uint8_t *)user_data], &info->addr);
	bt_addr_le_to_str(&g_bt_bonded_addrs[*(uint8_t *)user_data], addr, sizeof(addr));
}

/* @mram 0x0E087FF4..0x0E0880C4 cat=20 */
__noinline void ble_disconnected_cb(struct bt_conn *conn, uint8_t reason)
{
	char addr[BT_ADDR_LE_STR_LEN];
	int err;

	ARG_UNUSED(reason);
	g_ble_pairing_in_prog = 0U;
	bt_addr_le_to_str(bt_conn_get_dst(conn), addr, sizeof(addr));

	err = bt_hids_disconnected(&hids_obj, conn);
	if (err != 0) {
		return;
	}

	pm_notify_suspend(1U);
	g_ble_conn = NULL;
	g_ble_link_ready = 0U;
	ble_adv_schedule(3U);
}

/* @mram 0x0E0880C4..0x0E0881A4 cat=21 */
__noinline void ble_pairing_complete_cb(struct bt_conn *conn, bool bonded)
{
	char addr[BT_ADDR_LE_STR_LEN];
	uint8_t id;

	ARG_UNUSED(bonded);
	bt_addr_le_to_str(bt_conn_get_dst(conn), addr, sizeof(addr));

	g_ble_pairing_in_prog = 0U;
	id = g_bt_active_id;
	g_bt_bonded_flags[id] = 1U;
	bt_addr_le_copy(&g_bt_bonded_addrs[id], bt_conn_get_dst(conn));
	led_set_connected_flash();
	g_ble_need_backup = 1U;
}

/* @mram 0x0E0881A4..0x0E088298 cat=22 */
__noinline void ble_connected_cb(struct bt_conn *conn, uint8_t err)
{
	char addr[BT_ADDR_LE_STR_LEN];

	g_ble_adv_active = 0U;
	g_ble_pairing_in_prog = (uint8_t)(g_bt_bonded_flags[g_bt_active_id] ^ 1U);
	bt_addr_le_to_str(bt_conn_get_dst(conn), addr, sizeof(addr));

	if (err == 0U) {
		if ((uint8_t)bt_hids_connected(&hids_obj, conn) == 0U) {
			g_ble_conn = conn;
		}
	} else if (err == BT_HCI_ERR_ADV_TIMEOUT) {
		k_work_submit(&g_ble_adv_work);
	}
}

/* @mram 0x0E088298..0x0E088300 cat=23 */
__noinline void ble_adv_ctrl(uint8_t cmd)
{
	if (g_ble_conn != NULL) {
		return;
	}

	if (cmd == 1U) {
		if (bt_le_adv_stop() == 0) {
			g_ble_adv_active = 0U;
		}
		ble_adv_schedule(3U);
	} else if (cmd == 2U) {
		if (g_bt_bonded_flags[g_bt_active_id] == 0U) {
			if (bt_le_adv_stop() == 0) {
				g_ble_adv_active = 0U;
			}
			return;
		}
		if (bt_le_adv_stop() == 0) {
			g_ble_adv_active = 0U;
		}
		ble_adv_schedule(4U);
	} else if (cmd == 0U) {
		if (bt_le_adv_stop() == 0) {
			g_ble_adv_active = 0U;
		}
	}
}

/* ============================================================================
 * Multi-Slot Bond Backup / Restore / Switch (#24..#38)
 * ========================================================================== */

/* @mram 0x0E088300..0x0E08831C cat=24 */
__noinline void ble_load_active_slot_idx(void)
{
	mram_read_active_slot(&g_ble_slot_idx);
	if (g_ble_slot_idx > 2U) {
		g_ble_slot_idx = 0U;
	}
}

/* @mram 0x0E08831C..0x0E08838C cat=25 */
__noinline void ble_slot_load_mram(void)
{
	for (uint32_t i = 0U; i < 3U; i++) {
		uint32_t addrs1[4] = {
			P723_MRAM_BLE_SLOT0_ADDR, P723_MRAM_BLE_SLOT1_ADDR,
			P723_MRAM_BLE_SLOT2_ADDR, P723_MRAM_BLE_SLOT3_ADDR,
		};

		if (mram_is_blank(addrs1[i], P723_MRAM_BLE_SLOT_SIZE, 0U) != 0U) {
			continue;
		}

		memset(g_ble_slots[i], 0, P723_MRAM_BLE_SLOT_SIZE);
		uint32_t addrs2[4] = {
			P723_MRAM_BLE_SLOT0_ADDR, P723_MRAM_BLE_SLOT1_ADDR,
			P723_MRAM_BLE_SLOT2_ADDR, P723_MRAM_BLE_SLOT3_ADDR,
		};

		(void)mram_read_ble_slot(addrs2[i], g_ble_slots[i],
					 P723_MRAM_BLE_SLOT_SIZE, 0U);
	}
}

/* @mram 0x0E08838C..0x0E088428 cat=26 */
__noinline void ble_unpair_and_reset(void)
{
	if (g_ble_unpair_flag == 0U) {
		uint32_t magic_buf[4] = { 0U, 0U, 0U, 0U };

		*(volatile uint32_t *)&g_ble_unpair_magic = P723_MAGIC_DEADC0DE;
		magic_buf[0] = *(volatile uint32_t *)&g_ble_unpair_magic;
		(void)mram_raw_write(P723_MRAM_UNPAIR_MAGIC_ADDR, magic_buf, 16U);
	}

	if (bt_le_adv_stop() == 0) {
		g_ble_adv_active = 0U;
	}

	g_bt_bonded_flags[g_bt_active_id] = 0U;
	bt_addr_le_copy(&g_bt_bonded_addrs[g_bt_active_id], BT_ADDR_LE_NONE);
	mram_erase_region(P723_MRAM_NVS_BASE, P723_MRAM_NVS_SIZE, 1U);
	sys_reboot_cold();
}

/* @mram 0x0E088428..0x0E08846C cat=27 */
__noinline void ble_disconnect_wait(void)
{
	if (g_ble_conn == NULL) {
		return;
	}

	g_ble_link_ready = 0U;
	(void)bt_conn_disconnect(g_ble_conn, BT_HCI_ERR_REMOTE_USER_TERM_CONN);
	(void)bt_conn_get_info(g_ble_conn, g_ble_conn_info_ptr);

	uint32_t cnt = 90U;

	do {
		delay_ms_busy(1U);
		if (--cnt == 0U) {
			break;
		}
	} while (g_ble_conn_info_ptr->state != BT_CONN_STATE_DISCONNECTED);
}

/* @mram 0x0E08846C..0x0E0884C8 cat=28 */
__noinline void ble_link_ready_tick(void)
{
	if (((g_conn_mode & P723_CONN_MODE_BLE) == 0U) ||
	    (g_ble_conn == NULL) ||
	    (g_bt_bonded_flags[g_bt_active_id] == 0U) ||
	    (g_ble_link_ready != 0U)) {
		return;
	}

	if (atomic_test_bit(&g_ble_hids_flags, 0)) {
		if (++g_ble_ready_timer >= 1000U) {
			g_ble_ready_timer = 0U;
			g_ble_link_ready = 1U;
		}
	}
}

/* @mram 0x0E0884C8..0x0E088528 cat=29 */
__noinline void ble_slot_snapshot_nvs(void)
{
	memset(g_ble_nvs_tmp, 0, sizeof(g_ble_nvs_tmp));
	if (mram_read_ble_slot(P723_MRAM_NVS_BASE, g_ble_nvs_tmp,
			       P723_MRAM_NVS_SIZE, 1U) != 0U) {
		return;
	}

	memcpy(&g_ble_slots[g_ble_slot_idx][0], &g_ble_nvs_tmp[0], 0x200U);
	memcpy(&g_ble_slots[g_ble_slot_idx][0x200], &g_ble_nvs_tmp[0xE00], 0x200U);
}

/* @mram 0x0E088528..0x0E088568 cat=30 */
__noinline void ble_slot_backup_to_mram(void)
{
	ble_slot_snapshot_nvs();
	uint32_t addrs[4] = {
		P723_MRAM_BLE_SLOT0_ADDR, P723_MRAM_BLE_SLOT1_ADDR,
		P723_MRAM_BLE_SLOT2_ADDR, P723_MRAM_BLE_SLOT3_ADDR,
	};
	(void)mram_write_ble_slot(addrs[g_ble_slot_idx],
				  g_ble_slots[g_ble_slot_idx], 0U);
}

/* @mram 0x0E088568..0x0E0885C8 cat=31 */
__noinline void ble_backup_tick(void)
{
	if (((g_conn_mode & P723_CONN_MODE_BLE) == 0U) ||
	    (g_ble_conn == NULL) ||
	    (g_bt_bonded_flags[g_bt_active_id] == 0U) ||
	    (g_ble_link_ready == 0U)) {
		return;
	}

	if (g_ble_need_backup != 0U) {
		if (++g_ble_backup_timer >= 1000U) {
			ble_slot_backup_to_mram();
			g_ble_need_backup = 0U;
			g_ble_backup_timer = 0U;
		}
	}
}

/* @mram 0x0E0885C8..0x0E088640 cat=32 */
__noinline void ble_slot_restore_nvs(void)
{
	uint8_t slot = g_ble_slot_idx;

	memset(g_ble_slots[slot], 0, P723_MRAM_BLE_SLOT_SIZE);
	uint32_t addrs[4] = {
		P723_MRAM_BLE_SLOT0_ADDR, P723_MRAM_BLE_SLOT1_ADDR,
		P723_MRAM_BLE_SLOT2_ADDR, P723_MRAM_BLE_SLOT3_ADDR,
	};

	if (mram_read_ble_slot(addrs[slot], g_ble_slots[slot],
			       P723_MRAM_BLE_SLOT_SIZE, 0U) != 0U) {
		return;
	}

	mram_erase_region(P723_MRAM_NVS_BASE, P723_MRAM_NVS_SIZE, 1U);
	(void)mram_write_ble_slot(P723_MRAM_NVS_BASE, g_ble_slots[g_ble_slot_idx], 1U);
}

/* @mram 0x0E088640..0x0E0886C0 cat=32 */
__noinline void ble_slot_switch_commit(void)
{
	if (g_ble_conn != NULL) {
		if (bt_conn_disconnect(g_ble_conn, BT_HCI_ERR_REMOTE_USER_TERM_CONN) != 0) {
			return;
		}
	} else {
		if (bt_le_adv_stop() == 0) {
			g_ble_adv_active = 0U;
		}
	}

	uint32_t addrs[4] = {
		P723_MRAM_BLE_SLOT0_ADDR, P723_MRAM_BLE_SLOT1_ADDR,
		P723_MRAM_BLE_SLOT2_ADDR, P723_MRAM_BLE_SLOT3_ADDR,
	};
	if (mram_is_blank(addrs[g_ble_slot_idx], P723_MRAM_BLE_SLOT_SIZE, 0U) == 0U) {
		ble_slot_restore_nvs();
		sys_reboot_cold();
	} else {
		mram_erase_region(P723_MRAM_NVS_BASE, P723_MRAM_NVS_SIZE, 1U);
		sys_reboot_cold();
	}
}

/* @mram 0x0E0886C0..0x0E08876C cat=33 */
__noinline void ble_pairing_failed_cb(struct bt_conn *conn,
					     enum bt_security_err reason)
{
	char addr[BT_ADDR_LE_STR_LEN];

	ARG_UNUSED(reason);
	g_ble_pairing_in_prog = 0U;
	bt_addr_le_to_str(bt_conn_get_dst(conn), addr, sizeof(addr));
	ble_slot_restore_nvs();
	sys_reboot_cold();
}

/* @mram 0x0E08876C..0x0E0887B8 cat=34 */
__noinline void ble_on_adv_timeout(void)
{
	uint32_t addrs[4] = {
		P723_MRAM_BLE_SLOT0_ADDR, P723_MRAM_BLE_SLOT1_ADDR,
		P723_MRAM_BLE_SLOT2_ADDR, P723_MRAM_BLE_SLOT3_ADDR,
	};
	if (mram_is_blank(addrs[g_ble_slot_idx], P723_MRAM_BLE_SLOT_SIZE, 0U) == 0U) {
		ble_slot_restore_nvs();
		sys_reboot_cold();
	} else {
		pm_notify_suspend(1U);
	}
}

static inline void ble_rev_copy(uint8_t *dst, const uint8_t *src, int n)
{
	src += n - 1;
	while (n--) {
		*dst++ = *src--;
	}
}

/* @mram 0x0E0887B8..0x0E08880C cat=35 */
__noinline uint8_t *ble_get_slot_mac(uint8_t slot_1based)
{
	if (((g_conn_mode & P723_CONN_MODE_BLE) == 0U) ||
	    (g_bt_bonded_flags[g_bt_active_id] != 0U)) {
		uint8_t idx;

		if (slot_1based == 0U) {
			idx = g_ble_slot_idx;
		} else {
			idx = (uint8_t)(slot_1based - 1U);
		}

		ble_rev_copy(g_ble_mac_out, &g_ble_slots[idx][0x48], 6);
	}

	return g_ble_mac_out;
}

/* @mram 0x0E08880C..0x0E088864 cat=36 */
__noinline uint8_t *ble_get_slot_key1(uint8_t slot_1based)
{
	if (((g_conn_mode & P723_CONN_MODE_BLE) == 0U) ||
	    (g_bt_bonded_flags[g_bt_active_id] != 0U)) {
		uint8_t idx;

		if (slot_1based == 0U) {
			idx = g_ble_slot_idx;
		} else {
			idx = (uint8_t)(slot_1based - 1U);
		}

		ble_rev_copy(g_ble_key1_out, &g_ble_slots[idx][0x8E], 16);
	}

	return g_ble_key1_out;
}

/* @mram 0x0E088864..0x0E0888BC cat=37 */
__noinline uint8_t *ble_get_slot_key2(uint8_t slot_1based)
{
	if (((g_conn_mode & P723_CONN_MODE_BLE) == 0U) ||
	    (g_bt_bonded_flags[g_bt_active_id] != 0U)) {
		uint8_t idx;

		if (slot_1based == 0U) {
			idx = g_ble_slot_idx;
		} else {
			idx = (uint8_t)(slot_1based - 1U);
		}

		ble_rev_copy(g_ble_key2_out, &g_ble_slots[idx][0x7E], 16);
	}

	return g_ble_key2_out;
}

/* @mram 0x0E0888BC..0x0E088924 cat=38 */
__noinline void ble_gen_valid_static_addr(bt_addr_le_t *addr, uint8_t use_rand)
{
	ble_gen_static_addr(addr, use_rand);

	if ((memcmp(addr->a.val, (uint8_t[6]){ 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF }, 6U) == 0) ||
	    (memcmp(addr->a.val, (uint8_t[6]){ 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 }, 6U) == 0) ||
	    (memcmp(addr->a.val, (uint8_t[6]){ 0x00, 0x00, 0x00, 0x00, 0x00, 0xC0 }, 6U) == 0)) {
		ble_gen_static_addr(addr, use_rand);
	}
}

/* ============================================================================
 * BLE Vendor / HIDS Report Transmission (#39..#45)
 * ========================================================================== */

/* @mram 0x0E088924..0x0E088994 cat=39 */
__noinline uint8_t ble_vendor_notify_fff2(const uint8_t *data, uint8_t len)
{
	ARG_UNUSED(len);
	if (g_ble_conn == NULL) {
		return 2U;
	}

	memcpy(g_ble_fff2_val, data, 20U);
	if (g_ble_fff2_notify_en != 0U) {
		int err = bt_gatt_notify(g_ble_conn, &attr_g_ble_cus_svc[4],
					 g_ble_fff2_val, 20U);

		return (err < 0) ? 1U : 0U;
	}

	return 0U;
}

/* @mram 0x0E088994..0x0E088A04 cat=40 */
__noinline uint8_t ble_vendor_notify_fff4(const uint8_t *data, uint8_t len)
{
	ARG_UNUSED(len);
	if (g_ble_conn == NULL) {
		return 2U;
	}

	memcpy(g_ble_fff4_val, data, 20U);
	if (g_ble_fff4_notify_en != 0U) {
		int err = bt_gatt_notify(g_ble_conn, &attr_g_ble_cus_svc[7],
					 g_ble_fff4_val, 20U);

		return (err < 0) ? 1U : 0U;
	}

	return 0U;
}

/* @mram 0x0E088A04..0x0E088A5C cat=41 */
__noinline uint8_t ble_bas_periodic_notify(uint8_t level)
{
	if ((g_conn_mode & P723_CONN_MODE_BLE) == 0U) {
		return 0U;
	}

	if ((g_ble_conn == NULL) || (g_bt_bonded_flags[g_bt_active_id] == 0U)) {
		return 2U;
	}

	g_bas_notify_cnt++;
	if (g_bas_notify_cnt > 14999U) {
		ble_bas_notify_level(level);
		g_bas_notify_cnt = 0U;
	}

	return 0U;
}

/* @mram 0x0E088A5C..0x0E088B1C cat=41 */
__noinline uint8_t ble_hids_send_mouse_report(const uint8_t *buf, uint8_t len)
{
	struct ble_mouse_rep {
		int16_t dx;
		int16_t dy;
		uint8_t buttons;
		int8_t  wheel;
		uint8_t pad[6];
	};
	volatile struct ble_mouse_rep cur;
	uint8_t tx[20];
	int err;

	if ((g_ble_conn == NULL) || (g_ble_link_ready == 0U)) {
		return 2U;
	}

	if (len < 6U) {
		len = 6U;
	}

	memcpy((void *)&cur, buf, len);
	if (g_ble_mouse_retry != 0U) {
		const volatile struct ble_mouse_rep *saved =
			(const volatile struct ble_mouse_rep *)g_ble_mouse_saved;
		uint16_t sdx = (uint16_t)saved->dx;

		cur.dx = (int16_t)(sdx + (uint16_t)cur.dx);
		uint16_t sdy = (uint16_t)saved->dy;

		cur.dy = (int16_t)(sdy + (uint16_t)cur.dy);
		uint8_t sw = (uint8_t)saved->wheel;

		cur.wheel = (int8_t)(sw + (uint8_t)cur.wheel);
	}

	memcpy(tx, (const void *)&cur, len);
	err = bt_hids_inp_rep_send(&hids_obj, g_ble_conn, 0U, tx, len, NULL);
	if (err != 0) {
		if (err < 0) {
			g_ble_mouse_retry = 1U;
			memcpy(g_ble_mouse_saved, tx, sizeof(g_ble_mouse_saved));
			return 1U;
		}
	}

	g_ble_mouse_retry = 0U;
	return 0U;
}

/* @mram 0x0E088B1C..0x0E088B60 cat=42 */
__noinline uint8_t ble_hids_send_kbd_report(const uint8_t *buf, uint8_t len)
{
	uint8_t tx[20];
	int err;

	if (g_ble_conn == NULL) {
		return 2U;
	}

	if (len >= 20U) {
		len = 20U;
	}

	memcpy(tx, buf, len);
	err = bt_hids_inp_rep_send(&hids_obj, g_ble_conn, 1U, tx, len, NULL);
	return (err < 0) ? 1U : 0U;
}

/* @mram 0x0E088B60..0x0E088BA4 cat=43 */
__noinline uint8_t ble_hids_send_consumer_report(const uint8_t *buf, uint8_t len)
{
	uint8_t tx[20];
	int err;

	if (g_ble_conn == NULL) {
		return 2U;
	}

	if (len > 1U) {
		len = 1U;
	}

	memcpy(tx, buf, len);
	err = bt_hids_inp_rep_send(&hids_obj, g_ble_conn, 2U, tx, len, NULL);
	return (err < 0) ? 1U : 0U;
}

/* @mram 0x0E088BA4..0x0E088BD8 cat=44 */
__noinline void ble_notify_dpi_change(void)
{
	uint8_t pkt[20];

	pkt[0] = 0x12U;
	pkt[1] = 0x08U;
	pkt[2] = 0x02U;
	pkt[3] = 0x00U;
	pkt[4] = g_ble_dpi_notify_val;
	memset(&pkt[5], 0, 15U);
	(void)ble_vendor_notify_fff4(pkt, 20U);
}

/* @mram 0x0E088BD8..0x0E088D04 cat=45 */
__noinline void ble_send_hid_packet(const uint8_t *pkt, uint8_t len)
{
	struct ble_hid_hdr {
		int16_t dx;
		int16_t dy;
		uint8_t buttons;
		volatile int8_t  wheel : 6;
		volatile uint8_t flag6 : 1;
		volatile uint8_t flag7 : 1;
		uint8_t rsv[2];
	};
	struct ble_hid_hdr hdr;
	uint8_t btn_changed = 0U;

	memcpy(&hdr, pkt, sizeof(hdr));
	uint8_t btn = hdr.buttons;

	if (g_ble_last_buttons != btn) {
		g_ble_last_buttons = btn;
		btn_changed = 1U;
	}

	if (len > 8U) {
		if (hdr.flag6 == 0U) {
			(void)ble_vendor_notify_fff2(pkt + 8, 20U);
		} else if (pkt[8] == 0xD0U) {
			memcpy(g_ble_kbd_buf, pkt + 9, 20U);
			(void)ble_hids_send_kbd_report(g_ble_kbd_buf, 20U);
		} else if (pkt[8] == 0xD8U) {
			uint16_t pay_len = (uint16_t)(len - 9U);

			memcpy(g_ble_evt_buf, pkt + 9, pay_len);
			memset(g_ble_evt_buf + pay_len, 0, 20U - pay_len);
			if (g_ble_fff4_notify_en != 0U) {
				uint8_t (*notify_fn)(const uint8_t *, uint16_t) =
					(uint8_t (*)(const uint8_t *, uint16_t))(uintptr_t)
					ble_vendor_notify_fff4;

				if ((notify_fn(g_ble_evt_buf, pay_len) != 0U) &&
				    (g_ble_evt_buf[0] == 0x12U) &&
				    (g_ble_evt_buf[1] == 0x08U) &&
				    (*(uint16_t *)&g_ble_evt_buf[2] == 0x0002U)) {
					profiles_sub_23000300(g_ble_dpi_notify_val);
				}
			}
		} else if (pkt[8] == 0xD6U) {
			if (g_ble_last_consumer != pkt[9]) {
				g_ble_last_consumer = pkt[9];
				(void)ble_hids_send_consumer_report(&g_ble_last_consumer, 1U);
			}
		}
	}

	int dx = hdr.dx;
	int dy = hdr.dy;

	if ((dx != 0) || (dy != 0) || (hdr.wheel != 0) || (btn_changed != 0U)) {
		*(int16_t *)&g_ble_mouse_buf[0] = (int16_t)dx;
		int8_t w = hdr.wheel;
		*(int16_t *)&g_ble_mouse_buf[2] = (int16_t)dy;
		g_ble_mouse_buf[5] = (uint8_t)w;
		g_ble_mouse_buf[4] = btn;
		(void)ble_hids_send_mouse_report(g_ble_mouse_buf, 6U);
	}
}

/* ============================================================================
 * HIDS Setup, MAC RNG Mode & BLE Subsystem Initialization (#46..#48)
 * ========================================================================== */

/* @mram 0x0E088D04..0x0E088D88 cat=46 */
__noinline int ble_hids_setup(void)
{
	struct bt_hids_init_param hids_init_obj;
	struct bt_hids_inp_rep *rep;

	memset(&hids_init_obj, 0, sizeof(hids_init_obj));

	hids_init_obj.rep_map.data = g_ble_hid_report_map;
	hids_init_obj.rep_map.size = sizeof(g_ble_hid_report_map);

	hids_init_obj.info.bcd_hid = 0x0101U;
	hids_init_obj.info.flags = BT_HIDS_REMOTE_WAKE | BT_HIDS_NORMALLY_CONNECTABLE;

	rep = &hids_init_obj.inp_rep_group_init.reports[0];
	rep->size = 6U;
	rep->id = 1U;
	rep->perm = BT_GATT_PERM_READ_ENCRYPT;

	rep = &hids_init_obj.inp_rep_group_init.reports[1];
	rep->size = 20U;
	rep->id = 2U;
	rep->perm = BT_GATT_PERM_READ_ENCRYPT;

	rep = &hids_init_obj.inp_rep_group_init.reports[2];
	rep->size = 1U;
	rep->id = 3U;
	rep->perm = BT_GATT_PERM_READ_ENCRYPT;
	rep->handler = ble_hids_notify_evt_handler;

	hids_init_obj.inp_rep_group_init.cnt = 3U;
	hids_init_obj.is_mouse = true;
	hids_init_obj.cp_evt_handler = ble_hids_cp_evt_handler;

	return bt_hids_init(&hids_obj, &hids_init_obj);
}

/* @mram 0x0E088D88..0x0E088D98 cat=47 */
__noinline void ble_enable_mac_rng_mode(void)
{
	g_ble_mac_rng_mode = 1U;
	(void)mram_write_mac_rng_mode(&g_ble_mac_rng_mode);
}

/* @mram 0x0E088D98..0x0E088F58 cat=48 */
__noinline void ble_subsystem_init(void)
{
	(void)mram_raw_read(P723_MRAM_UNPAIR_MAGIC_ADDR, &g_ble_unpair_magic, 4U);
	if (*(volatile uint32_t *)&g_ble_unpair_magic == P723_MAGIC_DEADC0DE) {
		uint32_t zero_buf[4];
		uint32_t m;

		*(volatile uint32_t *)&g_ble_unpair_magic = 0U;
		m = *(volatile uint32_t *)&g_ble_unpair_magic;
		zero_buf[1] = 0U;
		zero_buf[2] = 0U;
		zero_buf[0] = m;
		g_ble_unpair_flag = 1U;
		zero_buf[3] = 0U;
		(void)mram_raw_write(P723_MRAM_UNPAIR_MAGIC_ADDR, zero_buf, 16U);
	}

	if (bt_conn_auth_info_cb_register(&g_ble_auth_info_cb) != 0) {
		return;
	}
	if (ble_hids_setup() != 0) {
		return;
	}
	if (bt_enable(NULL) != 0) {
		return;
	}
	if (settings_load() != 0) {
		return;
	}

	while (!bt_is_ready()) {
		k_sleep(K_MSEC(100));
	}

	mram_open_fa1_nvs();
	mram_read_active_slot(&g_ble_slot_idx);
	if (g_ble_slot_idx > 2U) {
		g_ble_slot_idx = 0U;
	}

	ble_slot_load_mram();

	{
		uint8_t rng_val;

		{
			uint8_t rng_mode[16];

			mram_read_mac_rng_mode(rng_mode);
			rng_val = rng_mode[0];
		}
		if (((rng_val & 1U) != 0U) && (rng_val != 0xFFU)) {
			struct timeval tv;

			g_ble_mac_rng_mode = 1U;
			gettimeofday(&tv, NULL);
			srand((unsigned int)(tv.tv_sec ^ (tv.tv_usec ^ (uintptr_t)&tv)));
		} else {
			g_ble_mac_rng_mode = 0U;
		}
	}

	{
		bt_addr_le_t id_addrs[2];
		size_t id_cnt = 2U;
		bool id_ok = true;

		bt_id_get(id_addrs, &id_cnt);
		while (id_cnt < 2U) {
			ble_gen_valid_static_addr(&id_addrs[id_cnt], g_ble_mac_rng_mode);
			if (bt_id_create(&id_addrs[id_cnt], NULL) < 0) {
				id_ok = false;
				break;
			}
			id_cnt++;
		}
		if (id_ok) {
			bt_foreach_bond(g_bt_active_id, ble_bond_foreach_cb, &g_bt_active_id);
		}
	}

	{
		uint8_t all_blank = mram_is_blank(P723_MRAM_BLE_SLOT0_ADDR,
						  P723_MRAM_BLE_SLOTS_TOTAL, 0U);
		uint8_t bonded = g_bt_bonded_flags[g_bt_active_id];

		if ((all_blank != 0U) && (bonded != 0U)) {
			ble_unpair_and_reset();
		} else {
			uint32_t addrs[4] = {
				P723_MRAM_BLE_SLOT0_ADDR, P723_MRAM_BLE_SLOT1_ADDR,
				P723_MRAM_BLE_SLOT2_ADDR, P723_MRAM_BLE_SLOT3_ADDR,
			};
			uint8_t slot_blank = mram_is_blank(addrs[g_ble_slot_idx],
							   P723_MRAM_BLE_SLOT_SIZE, 0U);

			switch (g_ble_unpair_flag) {
			case 0U:
				switch (slot_blank) {
				case 0U:
					if (bonded == 0U) {
						ble_slot_restore_nvs();
						sys_reboot_cold();
					}
					break;
				}
				break;
			}
		}
	}

	k_work_init(&g_ble_adv_work, ble_adv_work_handler);
	ble_adv_schedule(3U);
	ble_bas_notify_level(g_batt_pct);
}
