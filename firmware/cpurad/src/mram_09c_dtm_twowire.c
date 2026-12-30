/*
 * P723 (ASUS ROG Harpe II Ace, Nordic nRF54H20 cpurad)
 * DTM 2-Wire Command Parser & Default Initializer (dtm_uart_twowire.c, #182..#183)
 */

#include "p723_unified.h"

#if CONFIG_P723_FACTORY_DTM

#include <zephyr/kernel.h>
#include "p723_dtm_int.h"

static uint8_t g_dtm_upper_len;           /* 0x2301D8D3 */
static uint8_t g_dtm_ant_pattern[0x4B * 2]; /* 0x2301A460 */

static inline int dtm_tr_reset_dtm(uint8_t parameter)
{
	if (parameter > 3U) {
		return -EINVAL;
	}

	g_dtm_upper_len = 0U;
	return dtm_setup_reset();
}

static inline int dtm_tr_upper_set(uint8_t parameter)
{
	if (parameter > 0x0FU) {
		return -EINVAL;
	}

	g_dtm_upper_len = (uint8_t)((parameter << 4) & 0xC0U);
	return 0;
}

static inline int dtm_tr_phy_set(uint8_t parameter)
{
	switch (parameter) {
	case 0x04U ... 0x07U:
		return dtm_setup_set_phy(DTM_PHY_1M);
	case 0x08U ... 0x0BU:
		return dtm_setup_set_phy(DTM_PHY_2M);
	case 0x0CU ... 0x0FU:
		return dtm_setup_set_phy(DTM_PHY_CODED_S8);
	case 0x10U ... 0x13U:
		return dtm_setup_set_phy(DTM_PHY_CODED_S2);
	case 0x14U ... 0x17U:
		return dtm_setup_set_phy(DTM_PHY_NRF_4M_BT_0_6);
	case 0x18U ... 0x1BU:
		return dtm_setup_set_phy(DTM_PHY_NRF_4M_BT_0_4);
	default:
		return -EINVAL;
	}
}

static inline int dtm_tr_mod_set(uint8_t parameter)
{
	switch (parameter) {
	case 0x00U ... 0x03U:
		return dtm_setup_set_modulation(DTM_MODULATION_STANDARD);
	case 0x04U ... 0x07U:
		return dtm_setup_set_modulation(DTM_MODULATION_STABLE);
	default:
		return -EINVAL;
	}
}

static inline int dtm_tr_features_read(uint8_t parameter, uint16_t *ret)
{
	struct dtm_supp_features features;

	if (parameter > 3U) {
		return -EINVAL;
	}

	features = dtm_setup_read_features();

	*ret = 0U;
	*ret |= (features.data_len_ext ? BIT(1) : 0U);
	*ret |= (features.phy_2m ? BIT(2) : 0U);
	*ret |= (features.stable_mod ? BIT(3) : 0U);
	*ret |= (features.coded_phy ? BIT(4) : 0U);
	*ret |= (features.cte ? BIT(5) : 0U);
	*ret |= (features.ant_switching ? BIT(6) : 0U);
	*ret |= (features.aod_1us_tx ? BIT(7) : 0U);
	*ret |= (features.aod_1us_rx ? BIT(8) : 0U);
	*ret |= (features.aoa_1us_rx ? BIT(9) : 0U);

	return 0;
}

static inline int dtm_tr_read_max(uint8_t parameter, uint16_t *ret)
{
	int err;

	switch (parameter) {
	case 0x00U ... 0x03U:
		err = dtm_setup_read_max_supported_value(DTM_MAX_SUPPORTED_TX_OCTETS, ret);
		break;
	case 0x04U ... 0x07U:
		err = dtm_setup_read_max_supported_value(DTM_MAX_SUPPORTED_TX_TIME, ret);
		break;
	case 0x08U ... 0x0BU:
		err = dtm_setup_read_max_supported_value(DTM_MAX_SUPPORTED_RX_OCTETS, ret);
		break;
	case 0x0CU ... 0x0FU:
		err = dtm_setup_read_max_supported_value(DTM_MAX_SUPPORTED_RX_TIME, ret);
		break;
	case 0x10U:
		err = dtm_setup_read_max_supported_value(DTM_MAX_SUPPORTED_CTE_LENGTH, ret);
		break;
	default:
		return -EINVAL;
	}

	*ret = *ret << 1;
	return err;
}

static inline int dtm_tr_cte_set(uint8_t parameter)
{
	uint8_t type = (parameter >> 6) & 0x03U;
	uint8_t time = parameter & 0x1FU;

	if (!parameter) {
		return dtm_setup_set_cte_mode(DTM_CTE_TYPE_NONE, 0U);
	}

	switch (type) {
	case 0U:
		return dtm_setup_set_cte_mode(DTM_CTE_TYPE_AOA, time);
	case 1U:
		return dtm_setup_set_cte_mode(DTM_CTE_TYPE_AOD_1US, time);
	case 2U:
		return dtm_setup_set_cte_mode(DTM_CTE_TYPE_AOD_2US, time);
	default:
		return -EINVAL;
	}
}

static inline int dtm_tr_cte_slot_set(uint8_t parameter)
{
	uint8_t type = (parameter >> 6) & 0x03U;

	switch (type) {
	case 1U:
		return dtm_setup_set_cte_slot(DTM_CTE_SLOT_DURATION_1US);
	case 2U:
		return dtm_setup_set_cte_slot(DTM_CTE_SLOT_DURATION_2US);
	default:
		return -EINVAL;
	}
}

static inline int dtm_tr_antenna_set(uint8_t parameter)
{
	uint8_t type = (parameter & 0x80U) >> 7;
	uint8_t ant_count = parameter & 0x7FU;
	uint8_t length;
	size_t i;

	if ((ant_count < 1U) || (ant_count > 0x4BU)) {
		return -EINVAL;
	}

	length = ant_count;

	switch (type) {
	case 0U:
		for (i = 1U; i <= length; i++) {
			g_dtm_ant_pattern[i - 1U] = (uint8_t)i;
		}
		break;
	case 1U:
		for (i = 1U; i <= length; i++) {
			g_dtm_ant_pattern[i - 1U] = (uint8_t)i;
		}
		for (i = 1U; i < length; i++) {
			g_dtm_ant_pattern[i + length - 1U] = (uint8_t)(length - i);
		}
		length = (uint8_t)((length * 2U) - 1U);
		break;
	default:
		return -EINVAL;
	}

	return dtm_setup_set_antenna_params(ant_count, g_dtm_ant_pattern, length);
}

static inline int dtm_tr_tx_power_set(int8_t parameter, uint16_t *ret)
{
	struct dtm_tx_power power;

	switch (parameter) {
	case 0x7E:
		power = dtm_setup_set_transmit_power(DTM_TX_POWER_REQUEST_MIN, 0, 0U);
		break;
	case 0x7F:
		power = dtm_setup_set_transmit_power(DTM_TX_POWER_REQUEST_MAX, 0, 0U);
		break;
	case -127 ... 20:
		power = dtm_setup_set_transmit_power(DTM_TX_POWER_REQUEST_VAL, parameter, 0U);
		break;
	default:
		return -EINVAL;
	}

	*ret = (uint16_t)((power.power << 1) & 0x01FEU);
	if (power.max) {
		*ret |= BIT(10);
	}
	if (power.min) {
		*ret |= BIT(9);
	}

	return 0;
}

static inline uint16_t dtm_tr_on_test_setup_cmd(uint8_t control, uint8_t parameter)
{
	uint16_t ret = 0U;
	int err;

	dtm_setup_prepare();

	switch (control) {
	case 0U:
		err = dtm_tr_reset_dtm(parameter);
		break;
	case 1U:
		err = dtm_tr_upper_set(parameter);
		break;
	case 2U:
		err = dtm_tr_phy_set(parameter);
		break;
	case 3U:
		err = dtm_tr_mod_set(parameter);
		break;
	case 4U:
		err = dtm_tr_features_read(parameter, &ret);
		break;
	case 5U:
		err = dtm_tr_read_max(parameter, &ret);
		break;
	case 6U:
		err = dtm_tr_cte_set(parameter);
		break;
	case 7U:
		err = dtm_tr_cte_slot_set(parameter);
		break;
	case 8U:
		err = dtm_tr_antenna_set(parameter);
		break;
	case 9U:
		err = dtm_tr_tx_power_set((int8_t)parameter, &ret);
		break;
	default:
		err = -EINVAL;
		break;
	}

	return err ? 1U : (0U | ret);
}

static inline uint16_t dtm_tr_on_test_end_cmd(uint8_t control, uint8_t parameter)
{
	uint16_t cnt;
	int err;

	if (control) {
		return 1U;
	}

	if (parameter > 3U) {
		return 1U;
	}

	err = dtm_test_end(&cnt);

	return err ? 1U : (0x8000U | cnt);
}

static inline uint16_t dtm_tr_on_test_rx_cmd(uint8_t chan)
{
	int err;

	err = dtm_test_receive(chan);

	return err ? 1U : 0U;
}

static inline uint16_t dtm_tr_on_test_tx_cmd(uint8_t chan, uint8_t length, uint8_t type)
{
	enum dtm_packet pkt;
	int err;

	switch (type) {
	case 0U:
		pkt = DTM_PACKET_PRBS9;
		break;
	case 1U:
		pkt = DTM_PACKET_0F;
		break;
	case 2U:
		pkt = DTM_PACKET_55;
		break;
	case 3U:
		pkt = DTM_PACKET_FF_OR_VENDOR;
		break;
	default:
		return 1U;
	}

	length = (uint8_t)((length & ~0xC0U) | g_dtm_upper_len);

	err = dtm_test_transmit(chan, length, pkt);

	return err ? 1U : 0U;
}

/* @mram 0x0E08C3AC..0x0E08C6C0 cat=182 */
__noinline uint16_t dtm_tr_process_command(uint16_t cmd)
{
	uint32_t cmd_code = (uint32_t)(cmd >> 14) & 0x03U;

	uint8_t chan = (uint8_t)((cmd >> 8) & 0x3FU);
	uint8_t length = (uint8_t)((cmd >> 2) & 0x3FU);
	uint8_t type = (uint8_t)(cmd & 0x03U);

	uint8_t control = (uint8_t)((cmd >> 8) & 0x3FU);
	uint8_t parameter = (uint8_t)cmd;

	switch (cmd_code) {
	case 0U:
		return dtm_tr_on_test_setup_cmd(control, parameter);
	case 3U:
		return dtm_tr_on_test_end_cmd(control, parameter);
	case 1U:
		return dtm_tr_on_test_rx_cmd(chan);
	case 2U:
		return dtm_tr_on_test_tx_cmd(chan, length, type);
	default:
		return 1U;
	}
}

/* @mram 0x0E08C6C0..0x0E08C6C8 cat=183 */
__noinline int dtm_init_default(void)
{
	return dtm_init(NULL);
}

#else /* !CONFIG_P723_FACTORY_DTM */

typedef int p723_dtm_twowire_disabled_t;

#endif /* CONFIG_P723_FACTORY_DTM */
