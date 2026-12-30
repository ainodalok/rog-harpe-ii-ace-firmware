/*
 * P723 (ASUS ROG Harpe II Ace, Nordic nRF54H20 cpurad)
 * Bluetooth LE GATT (HIDS/BAS/DIS/Vendor 0xFFF0), Advertising & Native 3-Slot
 * Multi-Host Bond Manager with Cancelable 5th Spare-ID Pairing
 *
 * Native multi-host BLE architecture:
 *   - Native 5-identity pool (id 0 unused, ids 1..4 = 3 host slots + 1 spare ID).
 *   - Zero-reboot slot switching and zero-reboot cancelable 3s Pair holds.
 *   - Dedicated g_ble_workq (2048 B stack, prio 4) for all BT state-machine ops.
 *   - Ref-counted g_ble_conn + bt_conn_cb.recycled gating for MAX_CONN=1.
 *   - Bonded FAL-filtered reconnect AD (no Swift Pair / GENERAL flag), fast 20-30 ms
 *     wake adv, and delayed L2+300 ms conn-param update (7.5-15 ms, latency 30).
 *   - Bounds-checked HID/vendor TX paths and NULL-safe bounded ble_disconnect_wait().
 */

#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>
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

/* Advertising intervals (units of 0.625 ms) */
#define BLE_ADV_FAST_INT_MIN        0x0020U /* 20 ms */
#define BLE_ADV_FAST_INT_MAX        0x0030U /* 30 ms */
#define BLE_ADV_SLOW_INT_MIN        0x00A0U /* 100 ms */
#define BLE_ADV_SLOW_INT_MAX        0x00F0U /* 150 ms */

/* Link ready stabilization windows (1 kHz ticks) */
#define BLE_READY_DELAY_RECONN_MS   25U     /* 0-50 ms on bonded reconnect */
#define BLE_READY_DELAY_PAIR_MS     200U    /* 200 ms on fresh pairing */

/* HIDS CCCD notification bits in g_ble_hids_flags */
#define BLE_HIDS_BIT_CONSUMER_SUB   0
#define BLE_HIDS_BIT_MOUSE_SUB      1

K_THREAD_STACK_DECLARE(g_ble_workq_stack, 2048);

enum ble_pending_act {
	BLE_ACT_NONE = 0,
	BLE_ACT_ADV_SLOT,
	BLE_ACT_START_PAIR,
	BLE_ACT_CANCEL_PAIR,
	BLE_ACT_WIPE_ALL,
	BLE_ACT_STOP_ADV,
};

static struct k_spinlock        g_ble_conn_lock;
static K_SEM_DEFINE(g_ble_disc_sem, 0, 1);

static atomic_t                 g_ble_pending_act;
static atomic_t                 g_ble_conn_alive;
static atomic_t                 g_ble_unpair_old_id;
static atomic_t                 g_ble_slot_map_dirty;
static atomic_t                 g_ble_reset_id_mask;
static atomic_t                 s_ble_mouse_inflight = ATOMIC_INIT(0);

static struct k_work            g_ble_cleanup_work;
static struct k_work_delayable  g_ble_conn_param_work;

static volatile bool            g_ble_workq_started;
static volatile bool            g_ble_fast_adv_req = true;
static volatile bool            g_ble_adv_is_slow;
static volatile bool            g_ble_is_reconnect;
static volatile bool            g_ble_sec_ready;
static uint8_t                  g_ble_pair_target_slot;
static uint8_t                  g_ble_conn_param_stage;

/* ============================================================================
 * Internal Connection Reference & Identity Pool Helpers
 * ========================================================================== */

static struct bt_conn *ble_conn_get_ref(void)
{
	struct bt_conn *conn = NULL;
	k_spinlock_key_t key = k_spin_lock(&g_ble_conn_lock);

	if (g_ble_conn != NULL) {
		conn = bt_conn_ref(g_ble_conn);
	}
	k_spin_unlock(&g_ble_conn_lock, key);
	return conn;
}

static uint8_t ble_find_spare_id(void)
{
	uint8_t used_mask = 0U;

	for (uint8_t i = 0U; i < P723_BLE_SLOT_COUNT; i++) {
		uint8_t id = g_ble_slot_bt_id[i];

		if ((id >= 1U) && (id < P723_BLE_ID_COUNT)) {
			used_mask |= (uint8_t)BIT(id);
		}
	}

	for (uint8_t id = 1U; id < P723_BLE_ID_COUNT; id++) {
		if ((used_mask & (uint8_t)BIT(id)) == 0U) {
			return id;
		}
	}

	return 4U;
}

static bool ble_is_id_mapped_to_slot(uint8_t id)
{
	for (uint8_t i = 0U; i < P723_BLE_SLOT_COUNT; i++) {
		if (g_ble_slot_bt_id[i] == id) {
			return true;
		}
	}
	return false;
}

static bool ble_validate_slot_map(void)
{
	uint8_t seen = 0U;

	if (g_ble_slot_idx >= P723_BLE_SLOT_COUNT) {
		return false;
	}

	for (uint8_t i = 0U; i < P723_BLE_SLOT_COUNT; i++) {
		uint8_t id = g_ble_slot_bt_id[i];

		if ((id < 1U) || (id >= P723_BLE_ID_COUNT)) {
			return false;
		}
		if ((seen & (uint8_t)BIT(id)) != 0U) {
			return false;
		}
		seen |= (uint8_t)BIT(id);
	}

	return true;
}

static void ble_submit_action(enum ble_pending_act act)
{
	if (!g_ble_workq_started) {
		return;
	}

	atomic_set(&g_ble_pending_act, (atomic_val_t)act);
	(void)k_work_submit_to_queue(&g_ble_workq, &g_ble_adv_work);
}

static void ble_adv_stop_safe(void)
{
	(void)bt_le_adv_stop();
	g_ble_adv_active = false;
	g_ble_adv_is_slow = false;
}

static int ble_adv_start_for_id(uint8_t id, bool force_open_pair, bool fast)
{
	struct bt_le_adv_param adv_param;
	int err;

	if ((id < 1U) || (id >= P723_BLE_ID_COUNT)) {
		return -EINVAL;
	}

	ble_adv_stop_safe();

	g_adv_int_min = fast ? BLE_ADV_FAST_INT_MIN : BLE_ADV_SLOW_INT_MIN;
	g_adv_int_max = fast ? BLE_ADV_FAST_INT_MAX : BLE_ADV_SLOW_INT_MAX;

	memset(&adv_param, 0, sizeof(adv_param));
	adv_param.id = id;
	adv_param.interval_min = g_adv_int_min;
	adv_param.interval_max = g_adv_int_max;

	if (!force_open_pair && (g_bt_bonded_flags[id] != 0U)) {
		(void)bt_le_filter_accept_list_clear();
		err = bt_le_filter_accept_list_add(&g_bt_bonded_addrs[id]);
		if (err != 0) {
			return err;
		}

		adv_param.options = BT_LE_ADV_OPT_CONN |
				    BT_LE_ADV_OPT_USE_IDENTITY |
				    BT_LE_ADV_OPT_FILTER_CONN |
				    BT_LE_ADV_OPT_FILTER_SCAN_REQ;

		err = bt_le_adv_start(&adv_param, g_ble_bonded_ad,
				      ARRAY_SIZE(g_ble_bonded_ad), NULL, 0);
	} else {
		(void)bt_le_filter_accept_list_clear();

		adv_param.options = BT_LE_ADV_OPT_CONN |
				    BT_LE_ADV_OPT_USE_IDENTITY;

		err = bt_le_adv_start(&adv_param, g_ble_ad, ARRAY_SIZE(g_ble_ad),
				      g_ble_sd, ARRAY_SIZE(g_ble_sd));
	}

	if (err == 0) {
		g_ble_adv_active = true;
		g_ble_adv_is_slow = !fast;
	}

	return err;
}

static void ble_cleanup_work_handler(struct k_work *work)
{
	ARG_UNUSED(work);

	if (atomic_cas(&g_ble_slot_map_dirty, 1, 0)) {
		(void)mram_write_ble_slot_map(g_ble_slot_idx, g_ble_slot_bt_id);
	}

	uint8_t old_id = (uint8_t)atomic_set(&g_ble_unpair_old_id, 0);

	if ((old_id >= 1U) && (old_id < P723_BLE_ID_COUNT) &&
	    (old_id != g_bt_active_id) && !ble_is_id_mapped_to_slot(old_id)) {
		(void)bt_unpair(old_id, BT_ADDR_LE_ANY);
		g_bt_bonded_flags[old_id] = 0U;
		bt_addr_le_copy(&g_bt_bonded_addrs[old_id], BT_ADDR_LE_NONE);
	}

	/*
	 * Rotate the static random MAC of any identity (1..4) whose bond was deleted
	 * by CONFIG_BT_ID_UNPAIR_MATCHING_BONDS (e.g., re-pairing the same host onto
	 * a different slot) so Windows' stale BT record for the old slot can never
	 * reconnect and spam Key Missing. bt_id_reset() calls bt_unpair() which is a
	 * no-op when 0 bonds exist (no recursion).
	 */
	uint32_t reset_mask = (uint32_t)atomic_set(&g_ble_reset_id_mask, 0);

	if (reset_mask != 0U) {
		uint8_t conn_id = 0U;
		struct bt_conn *conn = ble_conn_get_ref();

		if (conn != NULL) {
			struct bt_conn_info info;

			if (bt_conn_get_info(conn, &info) == 0) {
				conn_id = info.id;
			}
			bt_conn_unref(conn);
		}

		for (uint8_t id = 1U; id < P723_BLE_ID_COUNT; id++) {
			if ((reset_mask & BIT(id)) == 0U) {
				continue;
			}
			if ((g_bt_bonded_flags[id] != 0U) || (id == conn_id)) {
				continue;
			}
			if (g_ble_adv_active && (id == g_bt_active_id)) {
				continue;
			}
			(void)bt_id_reset(id, NULL, NULL);
			wdt010_feed();
		}
	}
}

static void ble_conn_param_work_handler(struct k_work *work)
{
	ARG_UNUSED(work);

	struct bt_conn *conn = ble_conn_get_ref();

	if (conn == NULL) {
		return;
	}

	if (bt_conn_get_security(conn) >= BT_SECURITY_L2) {
		struct bt_conn_info info;
		uint16_t cur_intv = 0xFFFFU;

		if (bt_conn_get_info(conn, &info) == 0) {
			cur_intv = info.le.interval;
		}

		if (g_ble_conn_param_stage == 0U) {
			/* Initial request: strict 7.5 ms (133.3 Hz) for Win/Android/Quest/TV */
			g_ble_conn_param_stage = 1U;
			if (cur_intv > 6U) {
				(void)bt_conn_le_param_update(conn,
							      BT_LE_CONN_PARAM(6, 6, 30, 200));
				if (g_ble_workq_started) {
					(void)k_work_reschedule_for_queue(&g_ble_workq,
									  &g_ble_conn_param_work,
									  K_MSEC(1500));
				}
			}
		} else if (g_ble_conn_param_stage == 1U) {
			/* Fallback: if host rejected 7.5 ms (e.g. Apple), fall back to 15 ms */
			g_ble_conn_param_stage = 2U;
			if (cur_intv > 6U) {
				(void)bt_conn_le_param_update(conn,
							      BT_LE_CONN_PARAM(6, 12, 30, 200));
			}
		}
	}

	bt_conn_unref(conn);
}

/* ============================================================================
 * GATT, HIDS & Connection Callbacks
 * ========================================================================== */

__noinline void ble_conn_le_param_updated_cb(struct bt_conn *conn,
					     struct bt_conn_le_phy_info *param)
{
	ARG_UNUSED(conn);
	ARG_UNUSED(param);
}

__noinline void ble_vendor_fff2_ccc_cfg_changed(const struct bt_gatt_attr *attr,
						uint16_t value)
{
	ARG_UNUSED(attr);
	g_ble_fff2_notify_en = (value == BT_GATT_CCC_NOTIFY);
}

__noinline void ble_vendor_fff4_ccc_cfg_changed(const struct bt_gatt_attr *attr,
						uint16_t value)
{
	ARG_UNUSED(attr);
	g_ble_fff4_notify_en = (value == BT_GATT_CCC_NOTIFY);
}

__noinline void ble_bas_ccc_cfg_changed(const struct bt_gatt_attr *attr,
					uint16_t value)
{
	ARG_UNUSED(attr);
	g_ble_bas_notify_en = (value == BT_GATT_CCC_NOTIFY);
}

__noinline ssize_t ble_vendor_read_cb(struct bt_conn *conn,
				      const struct bt_gatt_attr *attr,
				      void *buf, uint16_t len, uint16_t offset)
{
	return bt_gatt_attr_read(conn, attr, buf, len, offset, attr->user_data, 20U);
}

__noinline ssize_t ble_dis_read_pnp_id(struct bt_conn *conn,
				       const struct bt_gatt_attr *attr,
				       void *buf, uint16_t len, uint16_t offset)
{
	return bt_gatt_attr_read(conn, attr, buf, len, offset,
				 g_ble_pnp_id, sizeof(g_ble_pnp_id));
}

__noinline ssize_t ble_bas_read_level(struct bt_conn *conn,
				      const struct bt_gatt_attr *attr,
				      void *buf, uint16_t len, uint16_t offset)
{
	return bt_gatt_attr_read(conn, attr, buf, len, offset,
				 &g_bas_batt_level, sizeof(g_bas_batt_level));
}

__noinline ssize_t ble_dis_read_str(struct bt_conn *conn,
				    const struct bt_gatt_attr *attr,
				    void *buf, uint16_t len, uint16_t offset)
{
	const char *str = attr->user_data;

	return bt_gatt_attr_read(conn, attr, buf, len, offset, str, (uint16_t)strlen(str));
}

__noinline void ble_hids_cp_evt_handler(enum bt_hids_cp_evt evt)
{
	if (evt == BT_HIDS_CP_EVT_HOST_SUSP) {
		pm_notify_suspend(1U);
	} else if (evt == BT_HIDS_CP_EVT_HOST_EXIT_SUSP) {
		pm_notify_resume(P723_CONN_BLE);
		mode_switch_sub_230063e4();
		if (g_ble_sec_ready &&
		    (atomic_test_bit(&g_ble_hids_flags, BLE_HIDS_BIT_MOUSE_SUB) ||
		     atomic_test_bit(&g_ble_hids_flags, BLE_HIDS_BIT_CONSUMER_SUB))) {
			g_ble_ready_timer = 0U;
			g_ble_link_ready = 1U;
		}
	}
}

__noinline ssize_t ble_vendor_write_cb(struct bt_conn *conn,
				       const struct bt_gatt_attr *attr,
				       const void *buf, uint16_t len,
				       uint16_t offset, uint8_t flags)
{
	ARG_UNUSED(conn);
	ARG_UNUSED(attr);
	ARG_UNUSED(offset);
	ARG_UNUSED(flags);

	if ((buf == NULL) || (len > sizeof(g_ble_vendor_rx_buf))) {
		return BT_GATT_ERR(BT_ATT_ERR_INVALID_ATTRIBUTE_LEN);
	}

	if (len > 0U) {
		memcpy(g_ble_vendor_rx_buf, buf, len);
	}
	if (len < sizeof(g_ble_vendor_rx_buf)) {
		memset(g_ble_vendor_rx_buf + len, 0, sizeof(g_ble_vendor_rx_buf) - len);
	}
	profiles_sub_23003854(g_ble_vendor_rx_buf, 20U);
	return len;
}

__noinline void ble_hids_notify_evt_handler(enum bt_hids_notify_evt evt)
{
	switch (evt) {
	case BT_HIDS_CCCD_EVT_NOTIFY_ENABLED:
		atomic_set_bit(&g_ble_hids_flags, BLE_HIDS_BIT_CONSUMER_SUB);
		break;
	case BT_HIDS_CCCD_EVT_NOTIFY_DISABLED:
		atomic_clear_bit(&g_ble_hids_flags, BLE_HIDS_BIT_CONSUMER_SUB);
		break;
	default:
		break;
	}
}

static void ble_hids_mouse_notify_evt_handler(enum bt_hids_notify_evt evt)
{
	switch (evt) {
	case BT_HIDS_CCCD_EVT_NOTIFY_ENABLED:
		atomic_set_bit(&g_ble_hids_flags, BLE_HIDS_BIT_MOUSE_SUB);
		break;
	case BT_HIDS_CCCD_EVT_NOTIFY_DISABLED:
		atomic_clear_bit(&g_ble_hids_flags, BLE_HIDS_BIT_MOUSE_SUB);
		break;
	default:
		break;
	}
}

/* ============================================================================
 * BAS Notify, Dedicated BLE Workqueue State Machine & BT Lifecycle Callbacks
 * ========================================================================== */

__noinline void ble_bas_notify_level(uint8_t level)
{
	if (level > 100U) {
		return;
	}

	g_bas_batt_level = level;
	if (!g_ble_bas_notify_en) {
		return;
	}

	struct bt_conn *conn = ble_conn_get_ref();

	if (conn == NULL) {
		return;
	}

	(void)bt_gatt_notify(conn, &attr_g_ble_bas_svc[1],
			     &g_bas_batt_level, sizeof(g_bas_batt_level));
	bt_conn_unref(conn);
}

/* Executed exclusively on &g_ble_workq */
__noinline void ble_adv_work_handler(struct k_work *work)
{
	ARG_UNUSED(work);

	/* If a connection is still active, disconnect first and wait for .recycled */
	struct bt_conn *conn = ble_conn_get_ref();

	if (conn != NULL) {
		if (atomic_get(&g_ble_pending_act) != BLE_ACT_NONE) {
			(void)bt_conn_disconnect(conn, BT_HCI_ERR_REMOTE_USER_TERM_CONN);
		}
		bt_conn_unref(conn);
		return;
	}

	/* If conn is disconnecting but not yet returned to pool, wait for .recycled */
	if (atomic_get(&g_ble_conn_alive) != 0) {
		return;
	}

	enum ble_pending_act act =
		(enum ble_pending_act)atomic_set(&g_ble_pending_act, BLE_ACT_NONE);

	switch (act) {
	case BLE_ACT_NONE:
		return;

	case BLE_ACT_STOP_ADV:
		ble_adv_stop_safe();
		return;

	case BLE_ACT_ADV_SLOT: {
		if (atomic_cas(&g_ble_slot_map_dirty, 1, 0)) {
			(void)mram_write_ble_slot_map(g_ble_slot_idx, g_ble_slot_bt_id);
		}

		/* Clean up any stale spare ID if canceled before slot switch */
		uint8_t old_id = (uint8_t)atomic_set(&g_ble_unpair_old_id, 0);

		if ((old_id >= 1U) && (old_id < P723_BLE_ID_COUNT) &&
		    !ble_is_id_mapped_to_slot(old_id)) {
			(void)bt_unpair(old_id, BT_ADDR_LE_ANY);
			g_bt_bonded_flags[old_id] = 0U;
			bt_addr_le_copy(&g_bt_bonded_addrs[old_id], BT_ADDR_LE_NONE);
		}

		/* If a cancelable pairing peer disconnected before timeout, keep pairing open
		 * while the 60s window is still active; otherwise restore the slot's host ID.
		 */
		if ((g_ble_pair_temp_id != 0U) && !p723_sf_test(P723_SF_BIT_PAIRING)) {
			uint8_t spare = g_ble_pair_temp_id;

			g_ble_pair_temp_id = 0U;
			g_bt_active_id = g_ble_slot_bt_id[g_ble_slot_idx];
			if ((spare >= 1U) && (spare < P723_BLE_ID_COUNT) &&
			    !ble_is_id_mapped_to_slot(spare)) {
				(void)bt_unpair(spare, BT_ADDR_LE_ANY);
				g_bt_bonded_flags[spare] = 0U;
				bt_addr_le_copy(&g_bt_bonded_addrs[spare], BT_ADDR_LE_NONE);
			}
		}

		uint8_t id = g_bt_active_id;

		if ((id < 1U) || (id >= P723_BLE_ID_COUNT)) {
			id = g_ble_slot_bt_id[g_ble_slot_idx];
			g_bt_active_id = id;
		}

		bool is_open = (g_bt_bonded_flags[id] == 0U);
		bool fast = g_ble_fast_adv_req || is_open;

		if (!is_open && !fast && g_ble_adv_active && g_ble_adv_is_slow) {
			return;
		}

		if (is_open && !p723_sf_test(P723_SF_BIT_PAIRING)) {
			pair_timeout_start();
			led_set_pairing_mode(1U, 0U);
		}

		int err = ble_adv_start_for_id(id, is_open, fast);

		if (err == -ENOMEM) {
			(void)atomic_cas(&g_ble_pending_act, BLE_ACT_NONE,
					 (atomic_val_t)BLE_ACT_ADV_SLOT);
		}
		return;
	}

	case BLE_ACT_START_PAIR: {
		ble_adv_stop_safe();

		if (g_ble_slot_idx >= P723_BLE_SLOT_COUNT) {
			g_ble_slot_idx = 0U;
		}

		uint8_t cur_id = g_ble_slot_bt_id[g_ble_slot_idx];
		uint8_t target_id;

		if ((cur_id < 1U) || (cur_id >= P723_BLE_ID_COUNT)) {
			cur_id = 1U;
			g_ble_slot_bt_id[g_ble_slot_idx] = cur_id;
		}

		if (g_bt_bonded_flags[cur_id] == 0U) {
			/* Slot is already unbonded: pair directly on cur_id */
			g_ble_pair_temp_id = 0U;
			g_ble_pair_target_slot = g_ble_slot_idx;
			target_id = cur_id;
		} else {
			/* Slot is bonded: use 4th spare identity so old host is preserved */
			target_id = ble_find_spare_id();
			g_ble_pair_temp_id = target_id;
			g_ble_pair_target_slot = g_ble_slot_idx;
		}

		g_bt_active_id = target_id;
		(void)bt_unpair(target_id, BT_ADDR_LE_ANY);
		g_bt_bonded_flags[target_id] = 0U;
		bt_addr_le_copy(&g_bt_bonded_addrs[target_id], BT_ADDR_LE_NONE);
		(void)bt_id_reset(target_id, NULL, NULL);

		int err = ble_adv_start_for_id(target_id, true, true);

		if (err == -ENOMEM) {
			(void)atomic_cas(&g_ble_pending_act, BLE_ACT_NONE,
					 (atomic_val_t)BLE_ACT_START_PAIR);
		}
		return;
	}

	case BLE_ACT_CANCEL_PAIR: {
		ble_adv_stop_safe();

		uint8_t spare = (uint8_t)atomic_set(&g_ble_unpair_old_id, 0);

		if ((spare >= 1U) && (spare < P723_BLE_ID_COUNT) &&
		    !ble_is_id_mapped_to_slot(spare)) {
			(void)bt_unpair(spare, BT_ADDR_LE_ANY);
			g_bt_bonded_flags[spare] = 0U;
			bt_addr_le_copy(&g_bt_bonded_addrs[spare], BT_ADDR_LE_NONE);
		}

		g_ble_pair_temp_id = 0U;
		g_bt_active_id = g_ble_slot_bt_id[g_ble_slot_idx];

		bool is_open = (g_bt_bonded_flags[g_bt_active_id] == 0U);

		if (is_open && !p723_sf_test(P723_SF_BIT_PAIRING)) {
			pair_timeout_start();
			led_set_pairing_mode(1U, 0U);
		}

		int err = ble_adv_start_for_id(g_bt_active_id, is_open, true);

		if (err == -ENOMEM) {
			(void)atomic_cas(&g_ble_pending_act, BLE_ACT_NONE,
					 (atomic_val_t)BLE_ACT_CANCEL_PAIR);
		}
		return;
	}

	case BLE_ACT_WIPE_ALL: {
		ble_adv_stop_safe();
		(void)bt_le_filter_accept_list_clear();
		atomic_set(&g_ble_unpair_old_id, 0);
		atomic_set(&g_ble_slot_map_dirty, 0);

		for (uint8_t id = 1U; id < P723_BLE_ID_COUNT; id++) {
			(void)bt_unpair(id, BT_ADDR_LE_ANY);
			(void)bt_id_reset(id, NULL, NULL);
			g_bt_bonded_flags[id] = 0U;
			bt_addr_le_copy(&g_bt_bonded_addrs[id], BT_ADDR_LE_NONE);
			wdt010_feed();
		}
		g_bt_bonded_flags[0] = 0U;
		bt_addr_le_copy(&g_bt_bonded_addrs[0], BT_ADDR_LE_NONE);
		atomic_set(&g_ble_reset_id_mask, 0);

		g_ble_slot_idx = 0U;
		g_ble_slot_bt_id[0] = 1U;
		g_ble_slot_bt_id[1] = 2U;
		g_ble_slot_bt_id[2] = 3U;
		g_bt_active_id = 1U;
		g_ble_pair_temp_id = 0U;
		g_ble_unpair_flag = 0U;

		(void)mram_write_ble_slot_map(g_ble_slot_idx, g_ble_slot_bt_id);

		pair_timeout_start();
		led_set_pairing_mode(1U, 0U);
		int err = ble_adv_start_for_id(1U, true, true);

		if (err == -ENOMEM) {
			(void)atomic_cas(&g_ble_pending_act, BLE_ACT_NONE,
					 (atomic_val_t)BLE_ACT_ADV_SLOT);
		}
		return;
	}

	default:
		return;
	}
}

__noinline void ble_security_changed_cb(struct bt_conn *conn,
					bt_security_t level,
					enum bt_security_err err)
{
	ARG_UNUSED(conn);

	if ((err == BT_SECURITY_ERR_SUCCESS) && (level >= BT_SECURITY_L2)) {
		g_ble_sec_ready = true;
		g_ble_conn_param_stage = 0U;
		if (g_ble_workq_started) {
			(void)k_work_reschedule_for_queue(&g_ble_workq,
							  &g_ble_conn_param_work,
							  K_MSEC(300));
		}
	}
}

__noinline void ble_bond_foreach_cb(const struct bt_bond_info *info,
				    void *user_data)
{
	uint8_t id = *(uint8_t *)user_data;

	if ((id >= 1U) && (id < P723_BLE_ID_COUNT)) {
		g_bt_bonded_flags[id] = 1U;
		bt_addr_le_copy(&g_bt_bonded_addrs[id], &info->addr);
	}
}

__noinline void ble_disconnected_cb(struct bt_conn *conn, uint8_t reason)
{
	struct bt_conn *old_conn;
	bool user_initiated;

	ARG_UNUSED(reason);

	/* Clear all per-link state unconditionally */
	g_ble_link_ready = 0U;
	g_ble_report_ready = 0U;
	g_ble_ready_timer = 0U;
	g_ble_mouse_retry = 0U;
	atomic_set(&s_ble_mouse_inflight, 0);
	g_ble_pairing_in_prog = 0U;
	g_ble_sec_ready = false;
	g_ble_is_reconnect = false;
	g_ble_conn_param_stage = 0U;
	g_ble_fff2_notify_en = false;
	g_ble_fff4_notify_en = false;
	g_ble_bas_notify_en = false;
	atomic_set(&g_ble_hids_flags, 0);
	(void)k_work_cancel_delayable(&g_ble_conn_param_work);

	if (conn != NULL) {
		(void)bt_hids_disconnected(&hids_obj, conn);
	}

	/* Release our connection reference outside the spinlock */
	k_spinlock_key_t key = k_spin_lock(&g_ble_conn_lock);

	old_conn = g_ble_conn;
	g_ble_conn = NULL;
	k_spin_unlock(&g_ble_conn_lock, key);

	if (old_conn != NULL) {
		bt_conn_unref(old_conn);
	}

	/* Wake any thread blocked in ble_disconnect_wait() */
	k_sem_give(&g_ble_disc_sem);

	/* If no explicit user action (slot switch / pair / wipe / stop) is pending,
	 * schedule slot re-advertising once .recycled fires. Only notify suspend on
	 * unsolicited bonded disconnects so pairing & slot switches stay awake.
	 */
	user_initiated = (atomic_get(&g_ble_pending_act) != BLE_ACT_NONE);
	if (!user_initiated) {
		g_ble_fast_adv_req = true;
		(void)atomic_cas(&g_ble_pending_act, BLE_ACT_NONE,
				 (atomic_val_t)BLE_ACT_ADV_SLOT);
		if ((g_ble_pair_temp_id == 0U) &&
		    (g_bt_active_id < P723_BLE_ID_COUNT) &&
		    (g_bt_bonded_flags[g_bt_active_id] != 0U)) {
			pm_notify_suspend(1U);
		}
	} else {
		mode_switch_sub_230063e4();
	}
}

__noinline void ble_recycled_cb(void)
{
	atomic_set(&g_ble_conn_alive, 0);

	if (g_ble_workq_started &&
	    (atomic_get(&g_ble_pending_act) != BLE_ACT_NONE)) {
		(void)k_work_submit_to_queue(&g_ble_workq, &g_ble_adv_work);
	}
}

__noinline void ble_pairing_complete_cb(struct bt_conn *conn, bool bonded)
{
	struct bt_conn_info info;
	uint8_t conn_id = g_bt_active_id;

	if ((conn != NULL) && (bt_conn_get_info(conn, &info) == 0) &&
	    (info.id >= 1U) && (info.id < P723_BLE_ID_COUNT)) {
		conn_id = info.id;
	}

	if (bonded && (conn != NULL) &&
	    (conn_id >= 1U) && (conn_id < P723_BLE_ID_COUNT)) {
		g_bt_bonded_flags[conn_id] = 1U;
		bt_addr_le_copy(&g_bt_bonded_addrs[conn_id], bt_conn_get_dst(conn));

		/* Atomic commit for cancelable spare-ID pairing without disconnect/reboot */
		if ((g_ble_pair_temp_id != 0U) && (conn_id == g_ble_pair_temp_id)) {
			uint8_t target_slot = (g_ble_pair_target_slot < P723_BLE_SLOT_COUNT)
					      ? g_ble_pair_target_slot : g_ble_slot_idx;
			uint8_t old_id = g_ble_slot_bt_id[target_slot];

			g_ble_slot_bt_id[target_slot] = conn_id;
			if (target_slot == g_ble_slot_idx) {
				g_bt_active_id = conn_id;
			}
			g_ble_pair_temp_id = 0U;

			atomic_set(&g_ble_slot_map_dirty, 1);
			if ((old_id >= 1U) && (old_id < P723_BLE_ID_COUNT) &&
			    (old_id != conn_id)) {
				atomic_set(&g_ble_unpair_old_id, (atomic_val_t)old_id);
			}
			if (g_ble_workq_started) {
				(void)k_work_submit_to_queue(&g_ble_workq, &g_ble_cleanup_work);
			}
		}
	}

	g_ble_pairing_in_prog = 0U;
	p723_sf_clear(P723_SF_BIT_PAIRING);
	g_pair_timeout_cnt = 0U;
	led_set_connected_flash();
}

__noinline void ble_connected_cb(struct bt_conn *conn, uint8_t err)
{
	g_ble_adv_active = false;
	g_ble_adv_is_slow = false;

	if (err != 0U) {
		if (err == BT_HCI_ERR_ADV_TIMEOUT) {
			g_ble_fast_adv_req = true;
			ble_submit_action(BLE_ACT_ADV_SLOT);
		}
		return;
	}

	struct bt_conn_info info;
	uint8_t conn_id = g_bt_active_id;

	if ((bt_conn_get_info(conn, &info) == 0) &&
	    (info.id >= 1U) && (info.id < P723_BLE_ID_COUNT)) {
		conn_id = info.id;
	}

	bool was_bonded = (conn_id < P723_BLE_ID_COUNT) &&
			  (g_bt_bonded_flags[conn_id] != 0U);

	g_ble_is_reconnect = was_bonded;
	g_ble_pairing_in_prog = was_bonded ? 0U : 1U;
	g_ble_link_ready = 0U;
	g_ble_ready_timer = 0U;
	g_ble_mouse_retry = 0U;
	atomic_set(&s_ble_mouse_inflight, 0);
	g_ble_sec_ready = (bt_conn_get_security(conn) >= BT_SECURITY_L2);
	g_bas_notify_cnt = 0U;
	atomic_set(&g_ble_conn_alive, 1);

	if (bt_hids_connected(&hids_obj, conn) != 0) {
		(void)bt_conn_disconnect(conn, BT_HCI_ERR_REMOTE_LOW_RESOURCES);
		return;
	}

	struct bt_conn *prev = NULL;
	k_spinlock_key_t key = k_spin_lock(&g_ble_conn_lock);

	prev = g_ble_conn;
	g_ble_conn = bt_conn_ref(conn);
	k_spin_unlock(&g_ble_conn_lock, key);

	if (prev != NULL) {
		bt_conn_unref(prev);
	}

	mode_switch_sub_230063e4();
}

__noinline void ble_pairing_failed_cb(struct bt_conn *conn,
				      enum bt_security_err reason)
{
	ARG_UNUSED(reason);

	g_ble_pairing_in_prog = 0U;
	p723_sf_clear(P723_SF_BIT_PAIRING);
	g_pair_timeout_cnt = 0U;

	if (g_ble_pair_temp_id != 0U) {
		uint8_t spare = g_ble_pair_temp_id;

		g_ble_pair_temp_id = 0U;
		g_bt_active_id = g_ble_slot_bt_id[g_ble_slot_idx];
		atomic_set(&g_ble_unpair_old_id, (atomic_val_t)spare);
		atomic_set(&g_ble_pending_act, (atomic_val_t)BLE_ACT_CANCEL_PAIR);
		led_set_event_mode(0U, g_color_off);
	} else {
		g_ble_fast_adv_req = true;
		atomic_set(&g_ble_pending_act, (atomic_val_t)BLE_ACT_ADV_SLOT);
	}

	/* Never reboot or block in BT RX callback; disconnect and let .recycled recover */
	if ((conn == NULL) || (bt_conn_disconnect(conn, BT_HCI_ERR_AUTH_FAIL) != 0)) {
		ble_submit_action((enum ble_pending_act)atomic_get(&g_ble_pending_act));
	}
}

__noinline void ble_bond_deleted_cb(uint8_t id, const bt_addr_le_t *peer)
{
	ARG_UNUSED(peer);

	if ((id < 1U) || (id >= P723_BLE_ID_COUNT)) {
		return;
	}

	g_bt_bonded_flags[id] = 0U;
	bt_addr_le_copy(&g_bt_bonded_addrs[id], BT_ADDR_LE_NONE);

	bool conn_on_other_id = false;
	struct bt_conn *conn = ble_conn_get_ref();

	if (conn != NULL) {
		struct bt_conn_info info;

		if ((bt_conn_get_info(conn, &info) == 0) && (info.id != id)) {
			conn_on_other_id = true;
		}
		bt_conn_unref(conn);
	}

	/* If this identity is not actively advertising (either inactive ID or we are
	 * currently connected on a different ID), schedule deferred MAC rotation on
	 * g_ble_workq.
	 */
	if ((id != g_bt_active_id) || conn_on_other_id) {
		atomic_set_bit(&g_ble_reset_id_mask, (int)id);
		if (g_ble_workq_started) {
			(void)k_work_submit_to_queue(&g_ble_workq, &g_ble_cleanup_work);
		}
	}
}

__noinline void ble_adv_ctrl(uint8_t cmd)
{
	if (!g_ble_workq_started) {
		return;
	}

	struct bt_conn *conn = ble_conn_get_ref();

	if (conn != NULL) {
		bt_conn_unref(conn);
		return;
	}

	if (cmd == 1U) {
		/* Wake from sleep: resume fast reconnect / pairing advertising */
		g_ble_fast_adv_req = true;
		ble_submit_action(BLE_ACT_ADV_SLOT);
	} else if (cmd == 2U) {
		/* Entering sleep while disconnected: NEVER trigger directed adv!
		 * Stop adv if unbonded or mid-pairing; slow FAL-filtered undirected adv if bonded.
		 */
		if ((g_ble_pair_temp_id != 0U) ||
		    (g_bt_active_id >= P723_BLE_ID_COUNT) ||
		    (g_bt_bonded_flags[g_bt_active_id] == 0U)) {
			ble_submit_action(BLE_ACT_STOP_ADV);
		} else {
			g_ble_fast_adv_req = false;
			ble_submit_action(BLE_ACT_ADV_SLOT);
		}
	} else if (cmd == 0U) {
		ble_submit_action(BLE_ACT_STOP_ADV);
	}
}

/* ============================================================================
 * Native Multi-Host Slot Control, Cancelable Pairing & Safe Wipe
 * ========================================================================== */

__noinline void ble_load_active_slot_idx(void)
{
	mram_read_ble_slot_map(&g_ble_slot_idx, g_ble_slot_bt_id);
	if (!ble_validate_slot_map()) {
		g_ble_slot_idx = 0U;
		g_ble_slot_bt_id[0] = 1U;
		g_ble_slot_bt_id[1] = 2U;
		g_ble_slot_bt_id[2] = 3U;
	}
}

__noinline void ble_slot_load_mram(void)
{
	ble_load_active_slot_idx();
}

__noinline void ble_start_cancelable_pair(void)
{
	/* Block Pair-button release from also cycling the slot */
	g_ble_unpair_flag = 1U;

	if (g_ble_slot_idx >= P723_BLE_SLOT_COUNT) {
		g_ble_slot_idx = 0U;
	}

	g_ble_fast_adv_req = true;
	pair_timeout_start();
	led_set_pairing_mode(1U, 0U);
	mode_switch_sub_230063e4();

	ble_submit_action(BLE_ACT_START_PAIR);
}

__noinline void ble_unpair_and_reset(void)
{
	ble_start_cancelable_pair();
}

__noinline void ble_wipe_all_bonds(void)
{
	g_ble_pair_temp_id = 0U;
	g_ble_pairing_in_prog = 0U;
	g_ble_unpair_flag = 0U;
	g_ble_fast_adv_req = true;
	mode_switch_sub_230063e4();

	ble_submit_action(BLE_ACT_WIPE_ALL);
}

__noinline void ble_disconnect_wait(void)
{
	if (k_is_in_isr()) {
		return;
	}

	struct bt_conn *conn = ble_conn_get_ref();

	if (conn == NULL) {
		return;
	}

	g_ble_link_ready = 0U;

	/* Never block g_ble_workq on itself */
	if (g_ble_workq_started &&
	    (k_current_get() == k_work_queue_thread_get(&g_ble_workq))) {
		(void)bt_conn_disconnect(conn, BT_HCI_ERR_REMOTE_USER_TERM_CONN);
		bt_conn_unref(conn);
		return;
	}

	/* Suppress re-advertising during shutdown / mode switch */
	atomic_set(&g_ble_pending_act, (atomic_val_t)BLE_ACT_STOP_ADV);
	k_sem_reset(&g_ble_disc_sem);

	int err = bt_conn_disconnect(conn, BT_HCI_ERR_REMOTE_USER_TERM_CONN);

	bt_conn_unref(conn);

	if ((err == 0) || (err == -EALREADY)) {
		wdt010_feed();
		(void)k_sem_take(&g_ble_disc_sem, K_MSEC(500));
		wdt010_feed();
	}
}

__noinline void ble_link_ready_tick(void)
{
	if (((g_conn_mode & P723_CONN_MODE_BLE) == 0U) ||
	    (g_ble_link_ready != 0U) ||
	    (!g_ble_sec_ready)) {
		return;
	}

	struct bt_conn *conn = ble_conn_get_ref();

	if (conn == NULL) {
		return;
	}

	bool sub = atomic_test_bit(&g_ble_hids_flags, BLE_HIDS_BIT_MOUSE_SUB) ||
		   atomic_test_bit(&g_ble_hids_flags, BLE_HIDS_BIT_CONSUMER_SUB);

	if (!sub && (hids_obj.inp_rep_group.cnt > 0U)) {
		const struct bt_gatt_attr *attr =
			&hids_obj.gp.svc.attrs[hids_obj.inp_rep_group.reports[0].att_ind];

		sub = bt_gatt_is_subscribed(conn, attr, BT_GATT_CCC_NOTIFY);
	}

	bt_conn_unref(conn);

	if (sub) {
		uint32_t threshold = g_ble_is_reconnect ?
				     BLE_READY_DELAY_RECONN_MS :
				     BLE_READY_DELAY_PAIR_MS;

		if (++g_ble_ready_timer >= threshold) {
			g_ble_ready_timer = 0U;
			g_ble_link_ready = 1U;
		}
	}
}

__noinline void ble_backup_tick(void)
{
	g_ble_need_backup = 0U;
	g_ble_backup_timer = 0U;
}

__noinline void ble_slot_restore_nvs(void)
{
	/* Native Zephyr Settings/NVS handles per-identity bonds directly */
}

__noinline void ble_slot_switch_commit(void)
{
	if (g_ble_slot_idx >= P723_BLE_SLOT_COUNT) {
		g_ble_slot_idx = 0U;
	}

	/* Cancel any in-progress cancelable pairing on the spare ID */
	if (g_ble_pair_temp_id != 0U) {
		atomic_set(&g_ble_unpair_old_id, (atomic_val_t)g_ble_pair_temp_id);
		g_ble_pair_temp_id = 0U;
	}

	g_ble_pairing_in_prog = 0U;
	p723_sf_clear(P723_SF_BIT_PAIRING);
	g_pair_timeout_cnt = 0U;

	g_bt_active_id = g_ble_slot_bt_id[g_ble_slot_idx];
	led_clear_event_active();

	atomic_set(&g_ble_slot_map_dirty, 1);
	g_ble_fast_adv_req = true;
	mode_switch_sub_230063e4();

	if ((g_bt_active_id < P723_BLE_ID_COUNT) &&
	    (g_bt_bonded_flags[g_bt_active_id] == 0U)) {
		pair_timeout_start();
		led_set_pairing_mode(1U, 0U);
	}

	/* Zero-reboot switch via g_ble_workq + .recycled */
	ble_submit_action(BLE_ACT_ADV_SLOT);
}

__noinline void ble_on_adv_timeout(void)
{
	p723_sf_clear(P723_SF_BIT_PAIRING);
	g_ble_pairing_in_prog = 0U;
	g_pair_timeout_cnt = 0U;

	/* Exit any pairing / connected-flash LED state cleanly */
	led_set_event_mode(0U, g_color_off);

	if (g_ble_pair_temp_id != 0U) {
		/* Cancel spare-ID pairing & restore previous bonded host immediately */
		uint8_t spare = g_ble_pair_temp_id;

		g_ble_pair_temp_id = 0U;
		g_bt_active_id = g_ble_slot_bt_id[g_ble_slot_idx];
		atomic_set(&g_ble_unpair_old_id, (atomic_val_t)spare);
		g_ble_fast_adv_req = true;
		ble_submit_action(BLE_ACT_CANCEL_PAIR);
	} else {
		/* Empty slot timed out: stop advertising and enter low-power sleep */
		ble_submit_action(BLE_ACT_STOP_ADV);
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

__noinline uint8_t *ble_get_slot_mac(uint8_t slot_1based)
{
	uint8_t idx = (slot_1based == 0U) ? g_ble_slot_idx : (uint8_t)(slot_1based - 1U);

	memset(g_ble_mac_out, 0, sizeof(g_ble_mac_out));

	if ((idx < P723_BLE_SLOT_COUNT) &&
	    ((g_conn_mode & P723_CONN_MODE_BLE) != 0U) &&
	    bt_is_ready()) {
		uint8_t bt_id = g_ble_slot_bt_id[idx];
		bt_addr_le_t addrs[P723_BLE_ID_COUNT];
		size_t cnt = P723_BLE_ID_COUNT;

		bt_id_get(addrs, &cnt);
		if (bt_id < cnt) {
			ble_rev_copy(g_ble_mac_out, addrs[bt_id].a.val, 6);
		}
	}

	return g_ble_mac_out;
}

__noinline uint8_t *ble_get_slot_key1(uint8_t slot_1based)
{
	ARG_UNUSED(slot_1based);
	memset(g_ble_key1_out, 0, sizeof(g_ble_key1_out));
	return g_ble_key1_out;
}

__noinline uint8_t *ble_get_slot_key2(uint8_t slot_1based)
{
	ARG_UNUSED(slot_1based);
	memset(g_ble_key2_out, 0, sizeof(g_ble_key2_out));
	return g_ble_key2_out;
}

/* ============================================================================
 * BLE Vendor / HIDS Report Transmission (Bounds-Checked & Ref-Counted)
 * ========================================================================== */

__noinline uint8_t ble_vendor_notify_fff2(const uint8_t *data, uint8_t len)
{
	if (data == NULL) {
		return 1U;
	}

	struct bt_conn *conn = ble_conn_get_ref();

	if (conn == NULL) {
		return 2U;
	}

	uint8_t copy_len = (len > 20U) ? 20U : len;

	if (copy_len > 0U) {
		memcpy(g_ble_fff2_val, data, copy_len);
	}
	if (copy_len < 20U) {
		memset(g_ble_fff2_val + copy_len, 0, 20U - copy_len);
	}

	uint8_t ret = 0U;

	if (g_ble_fff2_notify_en) {
		int err = bt_gatt_notify(conn, &attr_g_ble_cus_svc[4],
					 g_ble_fff2_val, 20U);

		ret = (err < 0) ? 1U : 0U;
	}

	bt_conn_unref(conn);
	return ret;
}

__noinline uint8_t ble_vendor_notify_fff4(const uint8_t *data, uint8_t len)
{
	if (data == NULL) {
		return 1U;
	}

	struct bt_conn *conn = ble_conn_get_ref();

	if (conn == NULL) {
		return 2U;
	}

	uint8_t copy_len = (len > 20U) ? 20U : len;

	if (copy_len > 0U) {
		memcpy(g_ble_fff4_val, data, copy_len);
	}
	if (copy_len < 20U) {
		memset(g_ble_fff4_val + copy_len, 0, 20U - copy_len);
	}

	uint8_t ret = 0U;

	if (g_ble_fff4_notify_en) {
		int err = bt_gatt_notify(conn, &attr_g_ble_cus_svc[7],
					 g_ble_fff4_val, 20U);

		ret = (err < 0) ? 1U : 0U;
	}

	bt_conn_unref(conn);
	return ret;
}

__noinline uint8_t ble_bas_periodic_notify(uint8_t level)
{
	if ((g_conn_mode & P723_CONN_MODE_BLE) == 0U) {
		return 0U;
	}

	struct bt_conn *conn = ble_conn_get_ref();

	if ((conn == NULL) || (g_bt_active_id >= P723_BLE_ID_COUNT) ||
	    (g_bt_bonded_flags[g_bt_active_id] == 0U)) {
		if (conn != NULL) {
			bt_conn_unref(conn);
		}
		return 2U;
	}
	bt_conn_unref(conn);

	g_bas_notify_cnt++;
	if (g_bas_notify_cnt > 14999U) {
		ble_bas_notify_level(level);
		g_bas_notify_cnt = 0U;
	}

	return 0U;
}

static void ble_mouse_inflight_dec(void)
{
	atomic_val_t cur;

	do {
		cur = atomic_get(&s_ble_mouse_inflight);
		if (cur <= 0) {
			return;
		}
	} while (!atomic_cas(&s_ble_mouse_inflight, cur, cur - 1));
}

static void ble_mouse_tx_complete_cb(struct bt_conn *conn, void *user_data)
{
	ARG_UNUSED(conn);
	ARG_UNUSED(user_data);
	ble_mouse_inflight_dec();
}

__noinline uint8_t ble_is_fff4_notify_en(void)
{
	return g_ble_fff4_notify_en ? 1U : 0U;
}

__noinline uint8_t ble_hids_can_flush_click(void)
{
	if ((g_ble_link_ready == 0U) || (!g_ble_sec_ready) ||
	    (g_ble_mouse_retry != 0U) ||
	    (atomic_get(&s_ble_mouse_inflight) >= 2)) {
		return 0U;
	}

	struct bt_conn *conn = ble_conn_get_ref();

	if (conn == NULL) {
		return 0U;
	}
	bt_conn_unref(conn);
	return 1U;
}

__noinline uint8_t ble_hids_send_mouse_report(const uint8_t *buf, uint8_t len)
{
	struct ble_mouse_rep {
		int16_t dx;
		int16_t dy;
		uint8_t buttons;
		int8_t  wheel;
		uint8_t pad[6];
	};
	struct ble_mouse_rep cur;
	uint8_t tx[sizeof(g_ble_mouse_buf)];
	int err;

	if ((buf == NULL) || (len < 6U) || (len > sizeof(g_ble_mouse_buf))) {
		return 1U;
	}

	struct bt_conn *conn = ble_conn_get_ref();

	if ((conn == NULL) || (g_ble_link_ready == 0U)) {
		if (conn != NULL) {
			bt_conn_unref(conn);
		}
		return 2U;
	}

	memset(&cur, 0, sizeof(cur));
	memcpy(&cur, buf, len);
	if (g_ble_mouse_retry != 0U) {
		const struct ble_mouse_rep *saved =
			(const struct ble_mouse_rep *)g_ble_mouse_saved;

		cur.dx = (int16_t)((uint16_t)saved->dx + (uint16_t)cur.dx);
		cur.dy = (int16_t)((uint16_t)saved->dy + (uint16_t)cur.dy);
		cur.wheel = (int8_t)((uint8_t)saved->wheel + (uint8_t)cur.wheel);
	}

	memset(tx, 0, sizeof(tx));
	memcpy(tx, &cur, len);

	/* Non-blocking ATT TX guard: cap mouse notifications below CONFIG_BT_ATT_TX_COUNT (6)
	 * so bt_att_chan_create_pdu() never blocks thread_8k_polling on K_FOREVER.
	 */
	if (atomic_get(&s_ble_mouse_inflight) >= 4) {
		bt_conn_unref(conn);
		g_ble_mouse_retry = 1U;
		memcpy(g_ble_mouse_saved, tx, sizeof(g_ble_mouse_saved));
		return 1U;
	}

	atomic_inc(&s_ble_mouse_inflight);
	err = bt_hids_inp_rep_send(&hids_obj, conn, 0U, tx, len,
				   ble_mouse_tx_complete_cb);
	bt_conn_unref(conn);

	if (err < 0) {
		ble_mouse_inflight_dec();
		g_ble_mouse_retry = 1U;
		memcpy(g_ble_mouse_saved, tx, sizeof(g_ble_mouse_saved));
		return 1U;
	}

	g_ble_mouse_retry = 0U;
	return 0U;
}

__noinline uint8_t ble_hids_send_kbd_report(const uint8_t *buf, uint8_t len)
{
	uint8_t tx[20];
	int err;

	if (buf == NULL) {
		return 1U;
	}

	struct bt_conn *conn = ble_conn_get_ref();

	if (conn == NULL) {
		return 2U;
	}

	if (len > sizeof(tx)) {
		len = sizeof(tx);
	}

	memset(tx, 0, sizeof(tx));
	memcpy(tx, buf, len);
	err = bt_hids_inp_rep_send(&hids_obj, conn, 1U, tx, sizeof(tx), NULL);
	bt_conn_unref(conn);
	return (err < 0) ? 1U : 0U;
}

__noinline uint8_t ble_hids_send_consumer_report(const uint8_t *buf, uint8_t len)
{
	uint8_t tx[1] = { 0U };
	int err;

	if ((buf == NULL) || (len == 0U)) {
		return 1U;
	}

	struct bt_conn *conn = ble_conn_get_ref();

	if (conn == NULL) {
		return 2U;
	}

	tx[0] = buf[0];
	err = bt_hids_inp_rep_send(&hids_obj, conn, 2U, tx, 1U, NULL);
	bt_conn_unref(conn);
	return (err < 0) ? 1U : 0U;
}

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

__noinline void ble_send_hid_packet(const uint8_t *pkt, uint8_t len)
{
	struct ble_hid_hdr {
		int16_t dx;
		int16_t dy;
		uint8_t buttons;
		int8_t  wheel : 6;
		uint8_t flag6 : 1;
		uint8_t flag7 : 1;
		uint8_t rsv[2];
	};
	struct ble_hid_hdr hdr;
	uint8_t btn_changed = 0U;

	if ((pkt == NULL) || (len < 8U)) {
		return;
	}

	memcpy(&hdr, pkt, sizeof(hdr));
	uint8_t btn = hdr.buttons;

	if (g_ble_last_buttons != btn) {
		g_ble_last_buttons = btn;
		btn_changed = 1U;
	}

	/* Extended vendor / keyboard / consumer sub-packets require len >= 9 */
	if (len >= 9U) {
		if (hdr.flag6 == 0U) {
			uint8_t flen = (uint8_t)MIN((uint32_t)(len - 8U), 20U);

			(void)ble_vendor_notify_fff2(pkt + 8, flen);
		} else if (pkt[8] == 0xD0U) {
			uint8_t klen = (uint8_t)MIN((uint32_t)(len - 9U), 20U);

			if (klen > 0U) {
				memcpy(g_ble_kbd_buf, pkt + 9, klen);
			}
			if (klen < 20U) {
				memset(g_ble_kbd_buf + klen, 0, 20U - klen);
			}
			(void)ble_hids_send_kbd_report(g_ble_kbd_buf, 20U);
		} else if (pkt[8] == 0xD8U) {
			uint8_t plen = (uint8_t)MIN((uint32_t)(len - 9U), 20U);

			if (plen > 0U) {
				memcpy(g_ble_evt_buf, pkt + 9, plen);
			}
			if (plen < 20U) {
				memset(g_ble_evt_buf + plen, 0, 20U - plen);
			}
			if (g_ble_fff4_notify_en) {
				if ((ble_vendor_notify_fff4(g_ble_evt_buf, 20U) != 0U) &&
				    (g_ble_evt_buf[0] == 0x12U) &&
				    (g_ble_evt_buf[1] == 0x08U) &&
				    (g_ble_evt_buf[2] == 0x02U) &&
				    (g_ble_evt_buf[3] == 0x00U)) {
					profiles_sub_23000300(g_ble_dpi_notify_val);
				}
			}
		} else if ((pkt[8] == 0xD6U) && (len >= 10U)) {
			if (g_ble_last_consumer != pkt[9]) {
				g_ble_last_consumer = pkt[9];
				(void)ble_hids_send_consumer_report(&g_ble_last_consumer, 1U);
			}
		}
	}

	int dx = hdr.dx;
	int dy = hdr.dy;

	if ((dx != 0) || (dy != 0) || (hdr.wheel != 0) || (btn_changed != 0U) ||
	    (g_ble_mouse_retry != 0U)) {
		int16_t dx16 = (int16_t)dx;
		int16_t dy16 = (int16_t)dy;

		memcpy(&g_ble_mouse_buf[0], &dx16, sizeof(dx16));
		memcpy(&g_ble_mouse_buf[2], &dy16, sizeof(dy16));
		g_ble_mouse_buf[4] = btn;
		g_ble_mouse_buf[5] = (uint8_t)hdr.wheel;
		(void)ble_hids_send_mouse_report(g_ble_mouse_buf, 6U);
	}
}

/* ============================================================================
 * HIDS Setup & BLE Subsystem Initialization
 * ========================================================================== */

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
	rep->handler = ble_hids_mouse_notify_evt_handler;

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

__noinline void ble_enable_mac_rng_mode(void)
{
	/* Zephyr bt_id_create/reset already uses hardware CSPRNG for random static MACs */
	g_ble_mac_rng_mode = 1U;
}

__noinline void ble_subsystem_init(void)
{
	wdt010_feed();

	/* Start dedicated 2048 B BLE workqueue (avoids k_sys_work_q NCSDK-31528 deadlock) */
	if (!g_ble_workq_started) {
		k_work_queue_init(&g_ble_workq);
		k_work_queue_start(&g_ble_workq, g_ble_workq_stack,
				   K_THREAD_STACK_SIZEOF(g_ble_workq_stack),
				   K_PRIO_PREEMPT(4), NULL);
		k_work_init(&g_ble_adv_work, ble_adv_work_handler);
		k_work_init(&g_ble_cleanup_work, ble_cleanup_work_handler);
		k_work_init_delayable(&g_ble_conn_param_work, ble_conn_param_work_handler);
		g_ble_workq_started = true;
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
	wdt010_feed();

	if (settings_load() != 0) {
		return;
	}
	wdt010_feed();

	while (!bt_is_ready()) {
		wdt010_feed();
		k_sleep(K_MSEC(50));
	}

	/* Load & validate persistent 3-slot -> identity (1..4) mapping */
	mram_read_ble_slot_map(&g_ble_slot_idx, g_ble_slot_bt_id);
	if (!ble_validate_slot_map()) {
		g_ble_slot_idx = 0U;
		g_ble_slot_bt_id[0] = 1U;
		g_ble_slot_bt_id[1] = 2U;
		g_ble_slot_bt_id[2] = 3U;
		(void)mram_write_ble_slot_map(g_ble_slot_idx, g_ble_slot_bt_id);
	}

	/* Create full 5-identity pool once on first boot (id 0 default unused, ids 1..4 active) */
	{
		bt_addr_le_t id_addrs[P723_BLE_ID_COUNT];
		size_t id_cnt = P723_BLE_ID_COUNT;

		bt_id_get(id_addrs, &id_cnt);
		while (id_cnt < P723_BLE_ID_COUNT) {
			if (bt_id_create(NULL, NULL) < 0) {
				break;
			}
			id_cnt++;
			wdt010_feed();
		}

		/* Heal any deleted/blank identity slot in 1..4 */
		id_cnt = P723_BLE_ID_COUNT;
		bt_id_get(id_addrs, &id_cnt);
		for (uint8_t id = 1U; (id < P723_BLE_ID_COUNT) && (id < id_cnt); id++) {
			if (bt_addr_le_eq(&id_addrs[id], BT_ADDR_LE_ANY)) {
				(void)bt_id_reset(id, NULL, NULL);
				wdt010_feed();
			}
		}
	}

	/* Scan Zephyr bond database across all 4 usable identities (1..4) */
	memset(g_bt_bonded_flags, 0, sizeof(g_bt_bonded_flags));
	for (uint8_t i = 0U; i < P723_BLE_ID_COUNT; i++) {
		bt_addr_le_copy(&g_bt_bonded_addrs[i], BT_ADDR_LE_NONE);
	}
	for (uint8_t id = 1U; id < P723_BLE_ID_COUNT; id++) {
		uint8_t cb_id = id;

		bt_foreach_bond(id, ble_bond_foreach_cb, &cb_id);
	}

	/* Self-healing on boot: clear any stale bond left on the spare ID after mid-pair power loss */
	{
		uint8_t spare = ble_find_spare_id();

		if ((spare >= 1U) && (spare < P723_BLE_ID_COUNT) &&
		    (g_bt_bonded_flags[spare] != 0U)) {
			(void)bt_unpair(spare, BT_ADDR_LE_ANY);
			g_bt_bonded_flags[spare] = 0U;
			bt_addr_le_copy(&g_bt_bonded_addrs[spare], BT_ADDR_LE_NONE);
		}
	}
	atomic_set(&g_ble_reset_id_mask, 0);

	g_ble_pair_temp_id = 0U;
	g_bt_active_id = g_ble_slot_bt_id[g_ble_slot_idx];
	g_ble_unpair_flag = 0U;
	g_ble_link_ready = 0U;
	atomic_set(&s_ble_mouse_inflight, 0);
	g_ble_sec_ready = false;
	g_ble_fast_adv_req = true;

	wdt010_feed();

	/* Start fast reconnect (bonded) or open pairing (unbonded) via g_ble_workq */
	ble_submit_action(BLE_ACT_ADV_SLOT);
	ble_bas_notify_level(g_batt_pct);
}
