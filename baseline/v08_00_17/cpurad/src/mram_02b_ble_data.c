/*
 * P723 (ASUS ROG Harpe II Ace, Nordic nRF54H20 cpurad)
 * Bluetooth LE GATT Services, HIDS Context, Advertising Data & Static State
 *
 * Compiled with default -O2 (LIFO order) to emit exact orig_cpurad.bin layout:
 *   .rodata: 0x0E0B2844..0x0E0B2C3C
 *   .data:   0x2300F6C0..0x2300F974, 0x230109DA..0x230109DC
 *   .bss:    0x23015168..0x230180A4, 0x2301D873..0x2301D880
 *   iterable: bt_gatt_service_static_area, bt_conn_cb_area, k_mutex_area, k_msgq_area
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

struct bt_conn          *g_ble_conn;                   /* 0x230180A0 */
struct bt_conn_info     *g_ble_conn_info_ptr;          /* 0x2301809C */
uint8_t                  g_ble_slots[3][0x401];        /* 0x23017498 */
uint8_t                  g_ble_nvs_tmp[0x2000];        /* 0x23015498 */
uint8_t                  g_ble_mouse_saved[12];        /* 0x2301548C */
uint8_t                  g_ble_kbd_buf[20];            /* 0x23015478 */
atomic_t                 g_ble_hids_flags;             /* 0x23015474 */
uint8_t                  g_ble_evt_buf[20];            /* 0x23015460 */
uint8_t                  g_ble_mouse_buf[12];          /* 0x23015454 */
uint8_t                  g_bt_bonded_flags[4];         /* 0x23015450 */
bt_addr_le_t             g_bt_bonded_addrs[2];         /* 0x23015440 */
struct k_work            g_ble_adv_work;               /* 0x23015430 */
uint8_t                  g_ble_vendor_rx_buf[20];      /* 0x2301541C */
uint8_t                  g_ble_fff2_val[20];           /* 0x23015408 */
uint8_t                  g_ble_fff4_val[20];           /* 0x230153F4 */

uint8_t                  g_ble_mac_rng_mode;           /* 0x2301D87F */
uint8_t                  g_ble_slot_idx;               /* 0x2301D87E */
uint8_t                  g_ble_last_consumer;          /* 0x2301D87D */
uint8_t                  g_ble_mouse_retry;            /* 0x2301D87C */
bool                     g_ble_fff2_notify_en;         /* 0x2301D87B */
bool                     g_ble_fff4_notify_en;         /* 0x2301D87A */
bool                     g_ble_bas_notify_en;          /* 0x2301D879 */
uint8_t                  g_ble_pairing_in_prog;        /* 0x2301D878 */
uint8_t                  g_ble_unpair_flag;            /* 0x2301D877 */
uint8_t                  g_ble_need_backup;            /* 0x2301D876 */
uint8_t                  g_ble_link_ready;             /* 0x2301D875 */
volatile bool            g_ble_adv_active;             /* 0x2301D874 */
uint8_t                  g_ble_last_buttons;           /* 0x2301D873 */

uint8_t                  g_bt_active_id   = 1U;        /* 0x230109DB */
uint8_t                  g_bas_batt_level = 0x64U;     /* 0x230109DA */

uint32_t g_adv_int_min     = 0x28U;                                        /* 0x2300F970 */
uint32_t g_adv_int_max     = 0x78U;                                        /* 0x2300F96C */
static uint8_t g_adv_appear[2]    = { 0xC2, 0x03 };                        /* 0x2300F968 */
static uint8_t g_adv_flags[1]     = { BT_LE_AD_GENERAL | BT_LE_AD_NO_BREDR }; /* 0x2300F964 */
static uint8_t g_adv_svc_uuids[4] = { 0x12, 0x18, 0x0F, 0x18 };            /* 0x2300F960 */
uint8_t g_ble_pnp_id[7]    = { 0x02, 0x05, 0x0B, 0x6C, 0x1C, 0x01, 0x00 }; /* 0x2300F958 */

static const uint8_t g_adv_mfr_data[5] = { 0x06, 0x00, 0x03, 0x00, 0x80 }; /* 0x0E0B2C34 */

const struct bt_data g_ble_ad[5] = {                                       /* 0x0E0B2C0C */
	BT_DATA(BT_DATA_GAP_APPEARANCE, g_adv_appear, sizeof(g_adv_appear)),
	BT_DATA(BT_DATA_FLAGS, g_adv_flags, sizeof(g_adv_flags)),
	BT_DATA(BT_DATA_UUID16_ALL, g_adv_svc_uuids, sizeof(g_adv_svc_uuids)),
	BT_DATA(BT_DATA_MANUFACTURER_DATA, g_adv_mfr_data, sizeof(g_adv_mfr_data)),
	BT_DATA(BT_DATA_NAME_SHORTENED, "HARPE IIA", 9),
};

const struct bt_data g_ble_sd[1] = {                                       /* 0x0E0B2C04 */
	BT_DATA(BT_DATA_NAME_COMPLETE, "ROG HARPE II ACE", 16),
};

K_MSGQ_DEFINE(g_ble_adv_msgq, sizeof(bt_addr_le_t), 1, 4);                 /* 0x230119D8 */

/* Non-static expansion of BT_HIDS_DEF(hids_obj, 6, 20, 1) -> exact .data/.bss/k_mutex_area */
BT_CONN_CTX_DEF(hids_obj,
		CONFIG_BT_HIDS_MAX_CLIENT_COUNT,
		_BT_HIDS_CONN_CTX_SIZE_CALC(6, 20, 1));
struct bt_hids hids_obj = {
	.gp = BT_GATT_POOL_INIT(CONFIG_BT_HIDS_ATTR_MAX),
	.conn_ctx = &hids_obj_ctx_lib,
};

volatile uint32_t        g_ble_ready_timer;            /* 0x23015198 */
uint32_t                 g_ble_backup_timer;           /* 0x23015194 */
uint8_t                  g_ble_mac_out[6];             /* 0x2301518C */
uint8_t                  g_ble_key1_out[16];           /* 0x2301517C */
uint8_t                  g_ble_key2_out[16];           /* 0x2301516C */
uint32_t                 g_bas_notify_cnt;             /* 0x23015168 */

struct bt_conn_auth_info_cb g_ble_auth_info_cb = {                         /* 0x2300F760 */
	.pairing_complete = ble_pairing_complete_cb,
	.pairing_failed = ble_pairing_failed_cb,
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

/* Exact 150-byte BLE HID Report Map @ 0x0E0B2844 */
const uint8_t g_ble_hid_report_map[150] = {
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
	.security_changed = ble_security_changed_cb,
	.le_phy_updated = ble_conn_le_param_updated_cb,
};
