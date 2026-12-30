#ifndef P723_BLE_INT_H_
#define P723_BLE_INT_H_

#include <stdbool.h>
#include <stdint.h>
#include <zephyr/kernel.h>
#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/conn.h>
#include <zephyr/bluetooth/gatt.h>
#include <zephyr/bluetooth/hci.h>
#include <zephyr/bluetooth/uuid.h>
#include <bluetooth/services/hids.h>

/* Callbacks defined in mram_02a_ble_code.c and referenced by mram_02b_ble_data.c */
void ble_conn_le_param_updated_cb(struct bt_conn *conn,
				  struct bt_conn_le_phy_info *param);
void ble_vendor_fff2_ccc_cfg_changed(const struct bt_gatt_attr *attr, uint16_t value);
void ble_vendor_fff4_ccc_cfg_changed(const struct bt_gatt_attr *attr, uint16_t value);
void ble_bas_ccc_cfg_changed(const struct bt_gatt_attr *attr, uint16_t value);
ssize_t ble_vendor_read_cb(struct bt_conn *conn, const struct bt_gatt_attr *attr,
			   void *buf, uint16_t len, uint16_t offset);
ssize_t ble_dis_read_pnp_id(struct bt_conn *conn, const struct bt_gatt_attr *attr,
			    void *buf, uint16_t len, uint16_t offset);
ssize_t ble_bas_read_level(struct bt_conn *conn, const struct bt_gatt_attr *attr,
			   void *buf, uint16_t len, uint16_t offset);
ssize_t ble_dis_read_str(struct bt_conn *conn, const struct bt_gatt_attr *attr,
			 void *buf, uint16_t len, uint16_t offset);
ssize_t ble_vendor_write_cb(struct bt_conn *conn, const struct bt_gatt_attr *attr,
			    const void *buf, uint16_t len, uint16_t offset, uint8_t flags);
void ble_adv_work_handler(struct k_work *work);
void ble_security_changed_cb(struct bt_conn *conn, bt_security_t level,
			     enum bt_security_err err);
void ble_disconnected_cb(struct bt_conn *conn, uint8_t reason);
void ble_recycled_cb(void);
void ble_pairing_complete_cb(struct bt_conn *conn, bool bonded);
void ble_connected_cb(struct bt_conn *conn, uint8_t err);
void ble_pairing_failed_cb(struct bt_conn *conn, enum bt_security_err reason);
void ble_bond_deleted_cb(uint8_t id, const bt_addr_le_t *peer);

/* Data / GATT / HIDS objects defined in mram_02b_ble_data.c */
extern struct bt_conn          *g_ble_conn;
extern struct bt_conn_info     *g_ble_conn_info_ptr;
extern uint8_t __aligned(4)     g_ble_mouse_saved[12];
extern uint8_t __aligned(4)     g_ble_kbd_buf[20];
extern atomic_t                 g_ble_hids_flags;
extern uint8_t __aligned(4)     g_ble_evt_buf[20];
extern uint8_t __aligned(4)     g_ble_mouse_buf[12];
extern uint8_t __aligned(4)     g_bt_bonded_flags[5];
extern bt_addr_le_t             g_bt_bonded_addrs[5];
extern uint8_t                  g_ble_slot_bt_id[3];
extern uint8_t                  g_ble_pair_temp_id;
extern struct k_work            g_ble_adv_work;
extern struct k_work_q          g_ble_workq;
extern uint8_t __aligned(4)     g_ble_vendor_rx_buf[20];
extern uint8_t __aligned(4)     g_ble_fff2_val[20];
extern uint8_t __aligned(4)     g_ble_fff4_val[20];

extern uint8_t                  g_ble_mac_rng_mode;
extern uint8_t                  g_ble_slot_idx;
extern uint8_t                  g_ble_last_consumer;
extern uint8_t                  g_ble_mouse_retry;
extern bool                     g_ble_fff2_notify_en;
extern bool                     g_ble_fff4_notify_en;
extern bool                     g_ble_bas_notify_en;
extern uint8_t                  g_ble_pairing_in_prog;
extern uint8_t                  g_ble_unpair_flag;
extern uint8_t                  g_ble_need_backup;
extern uint8_t                  g_ble_link_ready;
extern volatile bool            g_ble_adv_active;
extern uint8_t                  g_ble_last_buttons;

extern uint8_t                  g_bt_active_id;
extern uint8_t                  g_bas_batt_level;

extern uint32_t                 g_adv_int_min;
extern uint32_t                 g_adv_int_max;
extern uint8_t __aligned(4)     g_ble_pnp_id[7];
extern const struct bt_data     g_ble_ad[5];
extern const struct bt_data     g_ble_bonded_ad[2];
extern const struct bt_data     g_ble_sd[1];

extern struct k_msgq            g_ble_adv_msgq;
extern struct bt_hids           hids_obj;

extern volatile uint32_t        g_ble_ready_timer;
extern uint32_t                 g_ble_backup_timer;
extern uint8_t __aligned(4)     g_ble_mac_out[6];
extern uint8_t __aligned(4)     g_ble_key1_out[16];
extern uint8_t __aligned(4)     g_ble_key2_out[16];
extern uint32_t                 g_bas_notify_cnt;

extern struct bt_conn_auth_info_cb        g_ble_auth_info_cb;
extern const struct bt_gatt_attr          attr_g_ble_cus_svc[];
extern const struct bt_gatt_attr          attr_g_ble_bas_svc[];
extern const struct bt_gatt_service_static g_ble_cus_svc;
extern const struct bt_gatt_service_static g_ble_bas_svc;
extern const uint8_t __aligned(4) g_ble_hid_report_map[150];

#endif /* P723_BLE_INT_H_ */
