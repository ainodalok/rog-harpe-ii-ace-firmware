/*
 * P723 (ASUS ROG Harpe II Ace, Nordic nRF54H20 cpurad)
 * DTM Hardware Radio Validator & TX Power Table (dtm_hw.c, #176..#181)
 */

#include "p723_unified.h"

#if CONFIG_P723_FACTORY_DTM

#include <zephyr/sys/util.h>
#include "p723_dtm_int.h"

/* Valid nRF54H20 TX power table (21 entries @ 0x0E0B3318) */
static const int8_t nrf_power_value[] = {
	-70, -40, -30, -20, -16, -12, -8, -4, -2, -1,
	0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10
};


/* ============================================================================
 * Hardware Radio Validation & Power Tables (dtm_hw.c, #176..#181)
 * ========================================================================== */

/* @mram 0x0E08C358..0x0E08C388 cat=176 */
DTM_NOIPA bool dtm_hw_radio_validate(int8_t tx_power, nrf_radio_mode_t radio_mode)
{
	if (!((radio_mode == NRF_RADIO_MODE_BLE_1MBIT) ||
	      (radio_mode == NRF_RADIO_MODE_BLE_2MBIT) ||
	      (radio_mode == NRF_RADIO_MODE_BLE_LR125KBIT) ||
	      (radio_mode == NRF_RADIO_MODE_BLE_LR500KBIT) ||
	      (radio_mode == NRF_RADIO_MODE_NRF_4MBIT_BT_0_6) ||
	      (radio_mode == NRF_RADIO_MODE_NRF_4MBIT_BT_0_4))) {
		return false;
	}

	for (size_t i = 0U; i < ARRAY_SIZE(nrf_power_value); i++) {
		if (tx_power == nrf_power_value[i]) {
			return true;
		}
	}

	return false;
}

/* @mram 0x0E08C388..0x0E08C394 cat=177 */
DTM_NOIPA bool dtm_hw_radio_lr_check(nrf_radio_mode_t radio_mode)
{
	if ((radio_mode == NRF_RADIO_MODE_BLE_LR125KBIT) ||
	    (radio_mode == NRF_RADIO_MODE_BLE_LR500KBIT)) {
		return true;
	}
	return false;
}

/* @mram 0x0E08C394..0x0E08C39C cat=178 */
DTM_NOIPA uint32_t dtm_hw_radio_min_power_get(void)
{
	return (uint32_t)(int32_t)nrf_power_value[0];
}

/* @mram 0x0E08C39C..0x0E08C3A0 cat=179 */
DTM_NOIPA uint32_t dtm_hw_radio_max_power_get(void)
{
	return (uint32_t)(int32_t)nrf_power_value[ARRAY_SIZE(nrf_power_value) - 1U];
}

/* @mram 0x0E08C3A0..0x0E08C3A4 cat=180 */
DTM_NOIPA size_t dtm_hw_radio_power_array_size_get(void)
{
	return ARRAY_SIZE(nrf_power_value);
}

/* @mram 0x0E08C3A4..0x0E08C3AC cat=181 */
DTM_NOIPA const int8_t *dtm_hw_radio_power_array_get(void)
{
	return nrf_power_value;
}

#else /* !CONFIG_P723_FACTORY_DTM */

typedef int p723_dtm_hw_disabled_t;

#endif /* CONFIG_P723_FACTORY_DTM */
