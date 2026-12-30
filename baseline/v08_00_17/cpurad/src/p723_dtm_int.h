/* Internal shared declarations for P723 DTM (dtm.c, dtm_hw.c, dtm_uart_twowire.c) */
#ifndef P723_DTM_INT_H_
#define P723_DTM_INT_H_

#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>
#include <hal/nrf_radio.h>

#define DTM_NOIPA __attribute__((noipa))

enum dtm_phy_ext {
	DTM_PHY_1M = 0,
	DTM_PHY_2M = 1,
	DTM_PHY_CODED_S8 = 2,
	DTM_PHY_CODED_S2 = 3,
	DTM_PHY_NRF_4M_BT_0_6 = 4,  /* ASUS SpeedNova 4M BT=0.6 (radio_mode=9) */
	DTM_PHY_NRF_4M_BT_0_4 = 5,  /* ASUS SpeedNova 4M BT=0.4 (radio_mode=10) */
};

enum dtm_modulation {
	DTM_MODULATION_STANDARD = 0,
	DTM_MODULATION_STABLE = 1,
};

enum dtm_max_supported {
	DTM_MAX_SUPPORTED_TX_OCTETS = 0,
	DTM_MAX_SUPPORTED_TX_TIME = 1,
	DTM_MAX_SUPPORTED_RX_OCTETS = 2,
	DTM_MAX_SUPPORTED_RX_TIME = 3,
	DTM_MAX_SUPPORTED_CTE_LENGTH = 4,
};

enum dtm_cte_type {
	DTM_CTE_TYPE_NONE = 0,
	DTM_CTE_TYPE_AOA = 1,
	DTM_CTE_TYPE_AOD_1US = 2,
	DTM_CTE_TYPE_AOD_2US = 3,
};

enum dtm_cte_slot_duration {
	DTM_CTE_SLOT_DURATION_1US = 0,
	DTM_CTE_SLOT_DURATION_2US = 1,
};

enum dtm_tx_power_request {
	DTM_TX_POWER_REQUEST_MIN = 0,
	DTM_TX_POWER_REQUEST_MAX = 1,
	DTM_TX_POWER_REQUEST_VAL = 2,
};

enum dtm_packet {
	DTM_PACKET_PRBS9 = 0,
	DTM_PACKET_0F = 1,
	DTM_PACKET_55 = 2,
	DTM_PACKET_PRBS15 = 3,
	DTM_PACKET_FF_OR_VENDOR = 4,
	DTM_PACKET_FF = 5,
	DTM_PACKET_00 = 6,
	DTM_PACKET_F0 = 7,
	DTM_PACKET_AA = 8,
	DTM_PACKET_VENDOR = 9,
};

struct dtm_supp_features {
	bool data_len_ext;
	bool phy_2m;
	bool stable_mod;
	bool coded_phy;
	bool cte;
	bool ant_switching;
	bool aod_1us_tx;
	bool aod_1us_rx;
	bool aoa_1us_rx;
};

struct dtm_tx_power {
	int8_t power;
	bool min;
	bool max;
};

typedef void (*dtm_iq_report_callback_t)(void *data);

enum dtm_state {
	STATE_UNINITIALIZED = 0,
	STATE_IDLE = 1,
	STATE_TRANSMITTER_TEST = 2,
	STATE_CARRIER_TEST = 3,
	STATE_RECEIVER_TEST = 4,
};

enum dtm_cte_mode {
	DTM_CTE_MODE_OFF = 0x00,
	DTM_CTE_MODE_AOD = 0x02,
	DTM_CTE_MODE_AOA = 0x03,
};

enum dtm_cte_slot {
	DTM_CTE_SLOT_2US = 0x01,
	DTM_CTE_SLOT_1US = 0x02,
};

enum dtm_pdu_type {
	DTM_PDU_TYPE_PRBS9 = 0x00,
	DTM_PDU_TYPE_0X0F = 0x01,
	DTM_PDU_TYPE_0X55 = 0x02,
	DTM_PDU_TYPE_PRBS15 = 0x03,
	DTM_PDU_TYPE_0XFF = 0x04,
	DTM_PDU_TYPE_0X00 = 0x05,
	DTM_PDU_TYPE_0XF0 = 0x06,
	DTM_PDU_TYPE_0XAA = 0x07,
};

/* dtm_hw.c exports */
DTM_NOIPA bool dtm_hw_radio_validate(int8_t tx_power, nrf_radio_mode_t radio_mode);
DTM_NOIPA bool dtm_hw_radio_lr_check(nrf_radio_mode_t radio_mode);
DTM_NOIPA uint32_t dtm_hw_radio_min_power_get(void);
DTM_NOIPA uint32_t dtm_hw_radio_max_power_get(void);
DTM_NOIPA size_t dtm_hw_radio_power_array_size_get(void);
DTM_NOIPA const int8_t *dtm_hw_radio_power_array_get(void);

/* dtm.c exports called by dtm_uart_twowire.c */
int dtm_init(dtm_iq_report_callback_t iq_rep_cb);
void dtm_setup_prepare(void);
int dtm_setup_reset(void);
int dtm_setup_set_phy(enum dtm_phy_ext phy);
int dtm_setup_set_modulation(enum dtm_modulation modulation);
struct dtm_supp_features dtm_setup_read_features(void);
int dtm_setup_read_max_supported_value(enum dtm_max_supported parameter, uint16_t *max_val);
int dtm_setup_set_cte_mode(enum dtm_cte_type type, uint8_t time);
int dtm_setup_set_cte_slot(enum dtm_cte_slot_duration slot);
int dtm_setup_set_antenna_params(uint8_t antenna_number, uint8_t *antenna_pattern, uint8_t antenna_pattern_len);
struct dtm_tx_power dtm_setup_set_transmit_power(enum dtm_tx_power_request power, int8_t value, uint8_t channel);
int dtm_test_receive(uint8_t channel);
int dtm_test_transmit(uint8_t channel, uint8_t length, enum dtm_packet pkt);
int dtm_test_end(uint16_t *pack_cnt);

#endif /* P723_DTM_INT_H_ */
