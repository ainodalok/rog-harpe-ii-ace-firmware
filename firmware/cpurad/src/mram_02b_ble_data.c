/*
 * P723 (ASUS ROG Harpe II Ace, Nordic nRF54H20 cpurad)
 * Bluetooth LE GATT Services, HIDS Context, Advertising Data & Static State
 *
 * Native multi-host BLE data tables:
 *   - Deleted 11,267 B NVS shadow-copy buffers (g_ble_slots + g_ble_nvs_tmp).
 *   - Native 5-identity pool (id 0 unused, ids 1..4 = 3 slots + 1 spare ID).
 *   - Dedicated 2048 B BLE workqueue (g_ble_workq) avoiding k_sys_work_q deadlock.
 *   - Separate bonded reconnect AD (g_ble_bonded_ad) without Swift Pair / GENERAL flag.
 *   - Registered bt_conn_cb.recycled for race-free MAX_CONN=1 re-advertising.
 */

#include <stdbool.h>
#include <stdint.h>
#include <zephyr/kernel.h>
#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/conn.h>
#include <zephyr/bluetooth/gatt.h>
#include <zephyr/bluetooth/hci.h>
#include <zephyr/bluetooth/uuid.h>
#include <bluetooth/services/hids.h>
#include "p723_unified.h"
#include "p723_ble_int.h"

#define BT_UUID_VENDOR_SVC_VAL  0xFFF0U
#define BT_UUID_VENDOR_WR_VAL   0xFFF1U
#define BT_UUID_VENDOR_NTF1_VAL 0xFFF2U
#define BT_UUID_VENDOR_NTF2_VAL 0xFFF4U

#define BT_UUID_VENDOR_SVC  BT_UUID_DECLARE_16(BT_UUID_VENDOR_SVC_VAL)
#define BT_UUID_VENDOR_WR   BT_UUID_DECLARE_16(BT_UUID_VENDOR_WR_VAL)
#define BT_UUID_VENDOR_NTF1 BT_UUID_DECLARE_16(BT_UUID_VENDOR_NTF1_VAL)
#define BT_UUID_VENDOR_NTF2 BT_UUID_DECLARE_16(BT_UUID_VENDOR_NTF2_VAL)

struct bt_conn          *g_ble_conn;
struct bt_conn_info     *g_ble_conn_info_ptr;
uint8_t __aligned(4)     g_ble_mouse_saved[12];
uint8_t __aligned(4)     g_ble_kbd_buf[20];
atomic_t                 g_ble_hids_flags;
uint8_t __aligned(4)     g_ble_evt_buf[20];
uint8_t __aligned(4)     g_ble_mouse_buf[12];
uint8_t __aligned(4)     g_bt_bonded_flags[P723_BLE_ID_COUNT];
bt_addr_le_t             g_bt_bonded_addrs[P723_BLE_ID_COUNT];
uint8_t                  g_ble_slot_bt_id[P723_BLE_SLOT_COUNT] = { 1U, 2U, 3U };
uint8_t                  g_ble_pair_temp_id;
struct k_work            g_ble_adv_work;
K_THREAD_STACK_DEFINE(g_ble_workq_stack, 2048);
struct k_work_q          g_ble_workq;
uint8_t __aligned(4)     g_ble_vendor_rx_buf[20];
uint8_t __aligned(4)     g_ble_fff2_val[20];
uint8_t __aligned(4)     g_ble_fff4_val[20];

uint8_t                  g_ble_mac_rng_mode;
uint8_t                  g_ble_slot_idx;
uint8_t                  g_ble_last_consumer;
uint8_t                  g_ble_mouse_retry;
bool                     g_ble_fff2_notify_en;
bool                     g_ble_fff4_notify_en;
bool                     g_ble_bas_notify_en;
uint8_t                  g_ble_pairing_in_prog;
uint8_t                  g_ble_unpair_flag;
uint8_t                  g_ble_need_backup;
uint8_t                  g_ble_link_ready;
volatile bool            g_ble_adv_active;
uint8_t                  g_ble_last_buttons;

uint8_t                  g_bt_active_id   = 1U;
uint8_t                  g_bas_batt_level = 0x64U;

uint32_t g_adv_int_min     = 0x0020U;
uint32_t g_adv_int_max     = 0x0030U;
static const uint8_t g_adv_appear[2]        = { 0xC2U, 0x03U };
static const uint8_t g_adv_flags[1]         = { BT_LE_AD_GENERAL | BT_LE_AD_NO_BREDR };
static const uint8_t g_adv_svc_uuids[4]     = { 0x12U, 0x18U, 0x0FU, 0x18U };
static const uint8_t g_adv_mfr_data[5]      = { 0x06U, 0x00U, 0x03U, 0x00U, 0x80U };
static const uint8_t g_bonded_adv_flags[1]  = { BT_LE_AD_NO_BREDR };

uint8_t __aligned(4) g_ble_pnp_id[7] = { 0x02U, 0x05U, 0x0BU, 0x6CU, 0x1CU, 0x01U, 0x00U };

/* Open pairing AD (includes BT_LE_AD_GENERAL and Microsoft Swift Pair beacon) */
const struct bt_data g_ble_ad[5] = {
	BT_DATA(BT_DATA_GAP_APPEARANCE, g_adv_appear, sizeof(g_adv_appear)),
	BT_DATA(BT_DATA_FLAGS, g_adv_flags, sizeof(g_adv_flags)),
	BT_DATA(BT_DATA_UUID16_ALL, g_adv_svc_uuids, sizeof(g_adv_svc_uuids)),
	BT_DATA(BT_DATA_MANUFACTURER_DATA, g_adv_mfr_data, sizeof(g_adv_mfr_data)),
	BT_DATA(BT_DATA_NAME_SHORTENED, "HARPE IIA", 9),
};

/* Bonded reconnect AD (non-discoverable, NO Swift Pair beacon) */
const struct bt_data g_ble_bonded_ad[2] = {
	BT_DATA(BT_DATA_FLAGS, g_bonded_adv_flags, sizeof(g_bonded_adv_flags)),
	BT_DATA(BT_DATA_GAP_APPEARANCE, g_adv_appear, sizeof(g_adv_appear)),
};

const struct bt_data g_ble_sd[1] = {
	BT_DATA(BT_DATA_NAME_COMPLETE, "ROG HARPE II ACE", 16),
};

K_MSGQ_DEFINE(g_ble_adv_msgq, sizeof(bt_addr_le_t), 1, 4);

/* Non-static expansion of BT_HIDS_DEF(hids_obj, 6, 20, 1) */
BT_CONN_CTX_DEF(hids_obj,
		CONFIG_BT_HIDS_MAX_CLIENT_COUNT,
		_BT_HIDS_CONN_CTX_SIZE_CALC(6, 20, 1));
struct bt_hids hids_obj = {
	.gp = BT_GATT_POOL_INIT(CONFIG_BT_HIDS_ATTR_MAX),
	.conn_ctx = &hids_obj_ctx_lib,
};

volatile uint32_t        g_ble_ready_timer;
uint32_t                 g_ble_backup_timer;
uint8_t __aligned(4)     g_ble_mac_out[6];
uint8_t __aligned(4)     g_ble_key1_out[16];
uint8_t __aligned(4)     g_ble_key2_out[16];
uint32_t                 g_bas_notify_cnt;

struct bt_conn_auth_info_cb g_ble_auth_info_cb = {
	.pairing_complete = ble_pairing_complete_cb,
	.pairing_failed = ble_pairing_failed_cb,
	.bond_deleted = ble_bond_deleted_cb,
};

BT_GATT_SERVICE_DEFINE(g_ble_cus_svc,
	BT_GATT_PRIMARY_SERVICE(BT_UUID_VENDOR_SVC),
	BT_GATT_CHARACTERISTIC(BT_UUID_VENDOR_WR,
			       BT_GATT_CHRC_WRITE,
			       BT_GATT_PERM_WRITE_ENCRYPT,
			       NULL, ble_vendor_write_cb, NULL),
	BT_GATT_CHARACTERISTIC(BT_UUID_VENDOR_NTF1,
			       BT_GATT_CHRC_READ | BT_GATT_CHRC_NOTIFY,
			       BT_GATT_PERM_READ_ENCRYPT,
			       ble_vendor_read_cb, NULL, g_ble_fff2_val),
	BT_GATT_CCC(ble_vendor_fff2_ccc_cfg_changed,
		    BT_GATT_PERM_READ_ENCRYPT | BT_GATT_PERM_WRITE_ENCRYPT),
	BT_GATT_CHARACTERISTIC(BT_UUID_VENDOR_NTF2,
			       BT_GATT_CHRC_READ | BT_GATT_CHRC_NOTIFY,
			       BT_GATT_PERM_READ_ENCRYPT,
			       ble_vendor_read_cb, NULL, g_ble_fff4_val),
	BT_GATT_CCC(ble_vendor_fff4_ccc_cfg_changed,
		    BT_GATT_PERM_READ_ENCRYPT | BT_GATT_PERM_WRITE_ENCRYPT),
);

BT_GATT_SERVICE_DEFINE(g_ble_dis_svc,
	BT_GATT_PRIMARY_SERVICE(BT_UUID_DIS),
	BT_GATT_CHARACTERISTIC(BT_UUID_DIS_MODEL_NUMBER, BT_GATT_CHRC_READ,
			       BT_GATT_PERM_READ, ble_dis_read_str, NULL,
			       "ROG HARPE II ACE"),
	BT_GATT_CHARACTERISTIC(BT_UUID_DIS_MANUFACTURER_NAME, BT_GATT_CHRC_READ,
			       BT_GATT_PERM_READ, ble_dis_read_str, NULL,
			       "ASUSTeK"),
	BT_GATT_CHARACTERISTIC(BT_UUID_DIS_PNP_ID, BT_GATT_CHRC_READ,
			       BT_GATT_PERM_READ, ble_dis_read_pnp_id, NULL,
			       g_ble_pnp_id),
	BT_GATT_CHARACTERISTIC(BT_UUID_DIS_SERIAL_NUMBER, BT_GATT_CHRC_READ,
			       BT_GATT_PERM_READ, ble_dis_read_str, NULL,
			       "Serial Number Test"),
	BT_GATT_CHARACTERISTIC(BT_UUID_DIS_FIRMWARE_REVISION, BT_GATT_CHRC_READ,
			       BT_GATT_PERM_READ, ble_dis_read_str, NULL,
			       "v2.7.0"),
	BT_GATT_CHARACTERISTIC(BT_UUID_DIS_HARDWARE_REVISION, BT_GATT_CHRC_READ,
			       BT_GATT_PERM_READ, ble_dis_read_str, NULL,
			       "v00.00.01"),
	BT_GATT_CHARACTERISTIC(BT_UUID_DIS_SOFTWARE_REVISION, BT_GATT_CHRC_READ,
			       BT_GATT_PERM_READ, ble_dis_read_str, NULL,
			       "v00.00.01"),
);

BT_GATT_SERVICE_DEFINE(g_ble_bas_svc,
	BT_GATT_PRIMARY_SERVICE(BT_UUID_BAS),
	BT_GATT_CHARACTERISTIC(BT_UUID_BAS_BATTERY_LEVEL,
			       BT_GATT_CHRC_READ | BT_GATT_CHRC_NOTIFY,
			       BT_GATT_PERM_READ, ble_bas_read_level, NULL,
			       &g_bas_batt_level),
	BT_GATT_CCC(ble_bas_ccc_cfg_changed,
		    BT_GATT_PERM_READ | BT_GATT_PERM_WRITE),
);

/* Exact 150-byte BLE HID Report Map */
const uint8_t __aligned(4) g_ble_hid_report_map[150] = {
	0x05, 0x01, 0x09, 0x02, 0xA1, 0x01, 0x85, 0x01,
	0x09, 0x01, 0xA1, 0x00, 0x05, 0x01, 0x09, 0x30,
	0x09, 0x31, 0x16, 0x00, 0x80, 0x26, 0xFF, 0x7F,
	0x75, 0x10, 0x95, 0x02, 0x81, 0x06, 0x05, 0x09,
	0x19, 0x01, 0x29, 0x05, 0x15, 0x00, 0x25, 0x01,
	0x75, 0x01, 0x95, 0x05, 0x81, 0x02, 0x75, 0x01,
	0x95, 0x03, 0x81, 0x01, 0x05, 0x01, 0x09, 0x38,
	0x15, 0x81, 0x25, 0x7F, 0x75, 0x08, 0x95, 0x01,
	0x81, 0x06, 0xC0, 0xC0, 0x05, 0x01, 0x09, 0x06,
	0xA1, 0x01, 0x85, 0x02, 0x75, 0x01, 0x95, 0x08,
	0x15, 0x00, 0x25, 0x01, 0x05, 0x07, 0x19, 0xE0,
	0x29, 0xE7, 0x81, 0x02, 0x75, 0x01, 0x95, 0x98,
	0x15, 0x00, 0x25, 0x01, 0x05, 0x07, 0x19, 0x00,
	0x29, 0x91, 0x81, 0x02, 0xC0, 0x05, 0x0C, 0x09,
	0x01, 0xA1, 0x01, 0x85, 0x03, 0x05, 0x0C, 0x75,
	0x01, 0x95, 0x07, 0x15, 0x00, 0x25, 0x01, 0x09,
	0xCD, 0x09, 0xB7, 0x09, 0xB6, 0x09, 0xB5, 0x09,
	0xE2, 0x09, 0xEA, 0x09, 0xE9, 0x81, 0x02, 0x75,
	0x01, 0x95, 0x01, 0x81, 0x01, 0xC0
};

BT_CONN_CB_DEFINE(g_ble_conn_cbs) = {
	.connected = ble_connected_cb,
	.disconnected = ble_disconnected_cb,
	.recycled = ble_recycled_cb,
	.security_changed = ble_security_changed_cb,
	.le_phy_updated = ble_conn_le_param_updated_cb,
};
