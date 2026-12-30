/*
 * P723 (ASUS ROG Harpe II Ace, nRF54H20 cpurad)
 * MRAM Flash Area Storage Engine (DFU, NVS, User Partitions & Profile Items)
 *
 * Covers 26 MRAM catalog entries (#55..#80, 0x0E08912C..0x0E089A94).
 */

#include <errno.h>
#include <string.h>
#include <zephyr/kernel.h>
#include <zephyr/storage/flash_map.h>
#include "p723_unified.h"

#define P723_MRAM_USER_SIZE 0x00046000U

/* Mutex guarding flash_area opens and 16-byte MRAM RMW writes/erases */
static K_MUTEX_DEFINE(g_mram_mutex);

struct p723_mram_meta    g_mram_meta;           /* 0x23018134 */
const struct flash_area *g_mram_fa0_dfu;
const struct flash_area *g_mram_fa1_nvs;        /* 0x23018168 */
const struct flash_area *g_mram_fa2_user;       /* 0x2301816C */
uint8_t                  g_mram_mac_rng_cache;  /* 0x2301D888 */
uint8_t                  g_mram_slot_cache;     /* 0x2301D889 */

struct mram_meta_bf {
	uint8_t  reserved0[8];
	uint8_t  dpi_stage[5];
	uint8_t  prof_idx  : 3;
	uint8_t  flags0_b3 : 1;
	uint8_t  flag1     : 1;
	uint8_t  flag2     : 2;
	uint8_t  flags0_b7 : 1;
	uint8_t  flag3     : 2;
	uint8_t  flags1_hi : 6;
	uint8_t  pad_block[2];
	uint8_t  reserved1[7];
	uint32_t batt_pct;
	volatile union {
		uint16_t raw;
		struct {
			uint16_t bit0 : 1;
			uint16_t rest : 15;
		};
	} demo;
	uint16_t item3_val;
	uint16_t item4_val;
	uint16_t item2_vals[4];
	uint16_t batt_adc_cal;
};

#define MRAM_META_BF ((struct mram_meta_bf *)&g_mram_meta)

static int mram_open_handle_locked(uint8_t fa_id, const struct flash_area **slot)
{
	if (*slot != NULL) {
		return 0;
	}
	if (flash_area_open(fa_id, slot) != 0) {
		*slot = NULL;
		return -EIO;
	}
	return 0;
}

static int mram_resolve_fa(uint32_t addr, uint32_t len,
			   const struct flash_area **out_fa, uint32_t *out_off)
{
	uint8_t fa_id;
	const struct flash_area **slot;
	uint32_t base;
	uint32_t max_size;

	if (len == 0U || out_fa == NULL || out_off == NULL) {
		return -EINVAL;
	}
	if (addr > (UINT32_MAX - len)) {
		return -EINVAL;
	}

	if (addr >= P723_MRAM_DFU_BASE &&
	    (addr - P723_MRAM_DFU_BASE) <= P723_MRAM_DFU_SIZE &&
	    len <= (P723_MRAM_DFU_SIZE - (addr - P723_MRAM_DFU_BASE))) {
		fa_id = P723_FA_ID_DFU;
		slot = &g_mram_fa0_dfu;
		base = P723_MRAM_DFU_BASE;
		max_size = P723_MRAM_DFU_SIZE;
	} else if (addr >= P723_MRAM_NVS_BASE &&
		   (addr - P723_MRAM_NVS_BASE) <= P723_MRAM_NVS_SIZE &&
		   len <= (P723_MRAM_NVS_SIZE - (addr - P723_MRAM_NVS_BASE))) {
		fa_id = P723_FA_ID_NVS;
		slot = &g_mram_fa1_nvs;
		base = P723_MRAM_NVS_BASE;
		max_size = P723_MRAM_NVS_SIZE;
	} else if (addr >= P723_MRAM_USER_BASE &&
		   (addr - P723_MRAM_USER_BASE) <= P723_MRAM_USER_SIZE &&
		   len <= (P723_MRAM_USER_SIZE - (addr - P723_MRAM_USER_BASE))) {
		fa_id = P723_FA_ID_USER;
		slot = &g_mram_fa2_user;
		base = P723_MRAM_USER_BASE;
		max_size = P723_MRAM_USER_SIZE;
	} else {
		return -EINVAL;
	}

	if (*slot == NULL) {
		if (k_mutex_lock(&g_mram_mutex, K_MSEC(100)) != 0) {
			return -EBUSY;
		}
		int rc = mram_open_handle_locked(fa_id, slot);
		k_mutex_unlock(&g_mram_mutex);
		if (rc != 0) {
			return rc;
		}
	}

	const struct flash_area *fa = *slot;
	uint32_t off = addr - base;

	if (fa == NULL || off > fa->fa_size || len > (fa->fa_size - off) ||
	    off > max_size || len > (max_size - off)) {
		return -EINVAL;
	}

	*out_fa = fa;
	*out_off = off;
	return 0;
}

static uint32_t mram_write_block16_if_dirty(const struct flash_area *fa,
					    uint32_t aligned_off,
					    const uint8_t new_blk[16])
{
	uint8_t __aligned(16) cur_blk[16];

	if (flash_area_read(fa, (off_t)aligned_off, cur_blk, 16U) != 0) {
		return 1U;
	}
	if (memcmp(cur_blk, new_blk, 16U) == 0) {
		return 0U;
	}
	return (flash_area_write(fa, (off_t)aligned_off, new_blk, 16U) != 0) ? 1U : 0U;
}

static bool ble_slot_ids_valid(const uint8_t ids[P723_BLE_SLOT_COUNT])
{
	if (ids == NULL) {
		return false;
	}
	for (uint32_t i = 0U; i < P723_BLE_SLOT_COUNT; i++) {
		if (ids[i] < 1U || ids[i] >= P723_BLE_ID_COUNT) {
			return false;
		}
	}
	return (ids[0] != ids[1]) && (ids[0] != ids[2]) && (ids[1] != ids[2]);
}

/* @mram 0x0E0891AC..0x0E089220 cat=57 */
uint8_t mram_is_blank(uint32_t addr, uint16_t len, uint8_t is_nvs)
{
	const struct flash_area *fa = NULL;
	uint32_t off = 0U;

	if (len == 0U) {
		return 0U;
	}

	if (is_nvs != 0U) {
		if (addr < P723_MRAM_NVS_BASE ||
		    addr >= (P723_MRAM_NVS_BASE + P723_MRAM_NVS_SIZE)) {
			return 0U;
		}
	} else {
		if (addr < P723_MRAM_USER_BASE ||
		    addr >= (P723_MRAM_USER_BASE + P723_MRAM_USER_SIZE)) {
			return 0U;
		}
	}

	if (mram_resolve_fa(addr, (uint32_t)len, &fa, &off) != 0 || fa == NULL) {
		return 0U;
	}

	uint8_t buf[64];
	uint32_t rem = (uint32_t)len;

	while (rem != 0U) {
		uint32_t chunk = (rem > sizeof(buf)) ? sizeof(buf) : rem;

		if (flash_area_read(fa, (off_t)off, buf, chunk) != 0) {
			return 0U;
		}
		for (uint32_t i = 0U; i < chunk; i++) {
			if (buf[i] != 0xFFU) {
				return 0U;
			}
		}
		off += chunk;
		rem -= chunk;
	}

	return 1U;
}

/* @mram 0x0E089220..0x0E089258 cat=58 */
uint32_t mram_raw_erase(uint32_t addr, uint32_t len)
{
	const struct flash_area *fa = NULL;
	uint32_t off = 0U;

	if (len == 0U || ((addr | len) & 0x0FU) != 0U) {
		return 1U;
	}
	if (mram_resolve_fa(addr, len, &fa, &off) != 0 || fa == NULL) {
		return 1U;
	}
	if (k_mutex_lock(&g_mram_mutex, K_MSEC(500)) != 0) {
		return 1U;
	}

	uint32_t rc = (flash_area_erase(fa, (off_t)off, len) != 0) ? 1U : 0U;

	k_mutex_unlock(&g_mram_mutex);
	return rc;
}

/* @mram 0x0E089258..0x0E08928C cat=59 */
uint32_t mram_raw_read(uint32_t addr, void *dst, uint32_t len)
{
	const struct flash_area *fa = NULL;
	uint32_t off = 0U;

	if (dst == NULL || len == 0U) {
		return 1U;
	}
	if (mram_resolve_fa(addr, len, &fa, &off) != 0 || fa == NULL) {
		return 1U;
	}

	return (flash_area_read(fa, (off_t)off, dst, len) != 0) ? 1U : 0U;
}

/* @mram 0x0E08928C..0x0E0893B0 cat=60 */
uint32_t mram_raw_write(uint32_t addr, const void *src, uint16_t len)
{
	const struct flash_area *fa = NULL;
	uint32_t off = 0U;

	if (src == NULL || len == 0U) {
		return 1U;
	}
	if (mram_resolve_fa(addr, (uint32_t)len, &fa, &off) != 0 || fa == NULL) {
		return 1U;
	}
	if (k_mutex_lock(&g_mram_mutex, K_MSEC(500)) != 0) {
		return 1U;
	}

	const uint8_t *p = (const uint8_t *)src;
	uint32_t rem = (uint32_t)len;
	uint32_t rc = 0U;

	/* Head: unaligned start within 16-byte MRAM word */
	uint32_t misalign = off & 0x0FU;
	if (misalign != 0U) {
		uint32_t aligned_off = off - misalign;
		uint32_t chunk = 16U - misalign;
		if (chunk > rem) {
			chunk = rem;
		}

		uint8_t __aligned(16) blk[16];
		if (flash_area_read(fa, (off_t)aligned_off, blk, 16U) != 0) {
			rc = 1U;
			goto out;
		}
		if (memcmp(&blk[misalign], p, chunk) != 0) {
			memcpy(&blk[misalign], p, chunk);
			if (flash_area_write(fa, (off_t)aligned_off, blk, 16U) != 0) {
				rc = 1U;
				goto out;
			}
		}
		off += chunk;
		p += chunk;
		rem -= chunk;
	}

	/* Body: 16-byte aligned dirty-checked writes */
	while (rem >= 16U) {
		uint8_t __aligned(16) new_blk[16];
		memcpy(new_blk, p, 16U);
		if (mram_write_block16_if_dirty(fa, off, new_blk) != 0U) {
			rc = 1U;
			goto out;
		}
		off += 16U;
		p += 16U;
		rem -= 16U;
	}

	/* Tail: remaining 1..15 bytes */
	if (rem > 0U) {
		uint8_t __aligned(16) blk[16];
		if (flash_area_read(fa, (off_t)off, blk, 16U) != 0) {
			rc = 1U;
			goto out;
		}
		if (memcmp(blk, p, rem) != 0) {
			memcpy(blk, p, rem);
			if (flash_area_write(fa, (off_t)off, blk, 16U) != 0) {
				rc = 1U;
				goto out;
			}
		}
	}

out:
	k_mutex_unlock(&g_mram_mutex);
	return rc;
}

/* @mram 0x0E0893B0..0x0E089410 cat=61 */
void mram_open_fa2_user(void)
{
	if (k_mutex_lock(&g_mram_mutex, K_MSEC(100)) != 0) {
		return;
	}
	(void)mram_open_handle_locked(P723_FA_ID_USER, &g_mram_fa2_user);
	k_mutex_unlock(&g_mram_mutex);
}

/* @mram 0x0E089410..0x0E089470 cat=62 */
void mram_open_fa1_nvs(void)
{
	if (k_mutex_lock(&g_mram_mutex, K_MSEC(100)) != 0) {
		return;
	}
	(void)mram_open_handle_locked(P723_FA_ID_NVS, &g_mram_fa1_nvs);
	k_mutex_unlock(&g_mram_mutex);
}

/* @mram 0x0E089470..0x0E0894D0 cat=63 */
void mram_open_fa0_dfu(void)
{
	if (k_mutex_lock(&g_mram_mutex, K_MSEC(100)) != 0) {
		return;
	}
	(void)mram_open_handle_locked(P723_FA_ID_DFU, &g_mram_fa0_dfu);
	k_mutex_unlock(&g_mram_mutex);
}

/* @mram 0x0E0894D0..0x0E08954C cat=64 */
void mram_erase_region(uint32_t addr, uint32_t len, uint8_t is_nvs)
{
	if (is_nvs != 0U) {
		if (addr < P723_MRAM_NVS_BASE ||
		    addr >= (P723_MRAM_NVS_BASE + P723_MRAM_NVS_SIZE)) {
			return;
		}
	} else {
		if (addr < P723_MRAM_USER_BASE ||
		    addr >= (P723_MRAM_USER_BASE + P723_MRAM_USER_SIZE)) {
			return;
		}
	}
	(void)mram_raw_erase(addr, len);
}

void mram_read_ble_slot_map(uint8_t *active_slot,
			    uint8_t slot_bt_id[P723_BLE_SLOT_COUNT])
{
	uint8_t buf[16];
	uint8_t slot = 0U;
	uint8_t ids[P723_BLE_SLOT_COUNT] = { 1U, 2U, 3U };

	memset(buf, 0xFF, sizeof(buf));
	if (mram_raw_read(P723_MRAM_ACTIVE_SLOT_ADDR, buf, sizeof(buf)) == 0U) {
		if (buf[0] < P723_BLE_SLOT_COUNT) {
			slot = buf[0];
		}
		if (ble_slot_ids_valid(&buf[1])) {
			ids[0] = buf[1];
			ids[1] = buf[2];
			ids[2] = buf[3];
		}
	}

	g_mram_slot_cache = slot;
	if (active_slot != NULL) {
		*active_slot = slot;
	}
	if (slot_bt_id != NULL) {
		slot_bt_id[0] = ids[0];
		slot_bt_id[1] = ids[1];
		slot_bt_id[2] = ids[2];
	}
}

uint32_t mram_write_ble_slot_map(uint8_t active_slot,
				 const uint8_t slot_bt_id[P723_BLE_SLOT_COUNT])
{
	if (active_slot >= P723_BLE_SLOT_COUNT || !ble_slot_ids_valid(slot_bt_id)) {
		return 1U;
	}

	uint8_t buf[16] = { 0 };
	buf[0] = active_slot;
	buf[1] = slot_bt_id[0];
	buf[2] = slot_bt_id[1];
	buf[3] = slot_bt_id[2];

	uint32_t rc = mram_raw_write(P723_MRAM_ACTIVE_SLOT_ADDR, buf, (uint16_t)sizeof(buf));
	if (rc == 0U) {
		g_mram_slot_cache = active_slot;
	}
	return rc;
}

/* @mram 0x0E08954C..0x0E089584 cat=65 */
uint32_t mram_write_active_slot(const uint8_t *slot)
{
	uint8_t cur_slot = 0U;
	uint8_t ids[P723_BLE_SLOT_COUNT] = { 1U, 2U, 3U };

	mram_read_ble_slot_map(&cur_slot, ids);

	uint8_t next_slot = (slot != NULL) ? *slot : cur_slot;
	if (next_slot >= P723_BLE_SLOT_COUNT) {
		next_slot = 0U;
	}

	return mram_write_ble_slot_map(next_slot, ids);
}

/* @mram 0x0E089584..0x0E0895C4 cat=66 */
void mram_read_active_slot(uint8_t *slot)
{
	mram_read_ble_slot_map(slot, NULL);
}

/* @mram 0x0E0895C4..0x0E0895FC cat=66 */
uint32_t mram_write_mac_rng_mode(const uint8_t *mode)
{
	if (mode != NULL) {
		g_mram_mac_rng_cache = *mode;
	}
	return mram_raw_write(P723_MRAM_MAC_RNG_ADDR, &g_mram_mac_rng_cache, 1U);
}

/* @mram 0x0E0895FC..0x0E08963C cat=67 */
void mram_read_mac_rng_mode(uint8_t *mode)
{
	if (mram_raw_read(P723_MRAM_MAC_RNG_ADDR, &g_mram_mac_rng_cache, 1U) == 0U &&
	    mode != NULL) {
		*mode = g_mram_mac_rng_cache;
	}
}

/* @mram 0x0E08963C..0x0E0896B8 cat=67 */
uint32_t mram_write_ble_slot(uint32_t addr, const uint8_t *buf, uint8_t is_nvs)
{
	if (buf == NULL) {
		return 0xFFU;
	}

	if (is_nvs != 0U) {
		uint32_t rc = mram_raw_write(addr, buf, 0x200U);

		if (rc == 0U) {
			rc = mram_raw_write(addr + 0xE00U, buf + 0x200U, 0x200U);
		}
		return rc;
	}

	return mram_raw_write(addr, buf, 0x400U);
}

/* @mram 0x0E0896B8..0x0E089724 cat=68 */
uint32_t mram_read_ble_slot(uint32_t addr, uint8_t *buf, uint32_t len, uint8_t is_nvs)
{
	ARG_UNUSED(is_nvs);

	if (buf == NULL) {
		return 0xFFU;
	}

	return (mram_raw_read(addr, buf, len) == 0U) ? 0U : 1U;
}

/* @mram 0x0E089724..0x0E08976C cat=69 */
void mram_write_profile_dpi(const uint8_t *prof, const uint8_t *dpi)
{
	if (demo_is_active_mark_tx() != 0U) {
		return;
	}
	if (prof == NULL || *prof >= P723_NUM_PROFILES) {
		return;
	}

	(void)mram_raw_read(P723_MRAM_META_BLOCK_ADDR, g_mram_meta.dpi_stage, 9U);

	if (dpi != NULL) {
		g_mram_meta.dpi_stage[*prof] = *dpi;
	} else {
		MRAM_META_BF->prof_idx = *prof;
	}

	(void)mram_raw_write(P723_MRAM_META_BLOCK_ADDR, g_mram_meta.dpi_stage, 9U);
}

/* @mram 0x0E08976C..0x0E0897BC cat=70 */
void mram_read_profile_dpi(uint8_t *prof, uint8_t *dpi)
{
	(void)mram_raw_read(P723_MRAM_META_BLOCK_ADDR, g_mram_meta.dpi_stage, 9U);

	if (prof == NULL) {
		return;
	}

	if (dpi != NULL) {
		if (*prof >= P723_NUM_PROFILES) {
			*dpi = 0U;
			return;
		}
		*dpi = g_mram_meta.dpi_stage[*prof];
	} else {
		*prof = MRAM_META_BF->prof_idx;
	}
}

/* @mram 0x0E0897BC..0x0E0897D4 cat=71 */
uint32_t mram_write_batt_pct(uint8_t pct)
{
	g_mram_meta.batt_pct = pct;
	return mram_raw_write(P723_MRAM_BATT_PCT_ADDR, &g_mram_meta.batt_pct, 4U);
}

/* @mram 0x0E0897D4..0x0E08980C cat=72 */
void mram_read_batt_pct(uint8_t *pct)
{
	if (pct == NULL) {
		return;
	}
	(void)mram_raw_read(P723_MRAM_BATT_PCT_ADDR, &g_mram_meta.batt_pct, 4U);
	*pct = (uint8_t)g_mram_meta.batt_pct;
}

/* @mram 0x0E08980C..0x0E0898A4 cat=73 */
void mram_write_misc_item(uint8_t item_id, const void *val_p)
{
	const uint16_t *val = (const uint16_t *)val_p;

	if (item_id < 1U || item_id > 6U) {
		return;
	}
	if (item_id != 5U && val == NULL) {
		return;
	}

	(void)mram_raw_read(P723_MRAM_MISC_ITEMS_ADDR, &g_mram_meta.demo_flag, 16U);

	switch (item_id) {
	case 1U:
		MRAM_META_BF->demo.bit0 = (*val != 0U) ? 1U : 0U;
		break;
	case 2U:
		g_mram_meta.item2_vals[0] = val[0];
		g_mram_meta.item2_vals[1] = val[1];
		g_mram_meta.item2_vals[2] = val[2];
		g_mram_meta.item2_vals[3] = val[3];
		break;
	case 3U:
		g_mram_meta.item3_val = *val;
		break;
	case 4U:
		g_mram_meta.item4_val = *val;
		break;
	case 5U:
		g_mram_meta.demo_flag = 0U;
		break;
	case 6U:
		g_mram_meta.batt_adc_cal = *val;
		break;
	default:
		return;
	}

	(void)mram_raw_write(P723_MRAM_MISC_ITEMS_ADDR, &g_mram_meta.demo_flag, 16U);
}

/* @mram 0x0E0898A4..0x0E089938 cat=74 */
void mram_read_misc_item(uint8_t item_id, void *val_p)
{
	uint16_t *val = (uint16_t *)val_p;

	if (val == NULL) {
		return;
	}

	(void)mram_raw_read(P723_MRAM_MISC_ITEMS_ADDR, &g_mram_meta.demo_flag, 16U);

	switch (item_id) {
	case 1U:
		if (MRAM_META_BF->demo.raw > 0xFFU) {
			MRAM_META_BF->demo.raw = 0xFFU;
			*val = 0xFFU;
		} else {
			*val = MRAM_META_BF->demo.bit0;
		}
		break;
	case 2U:
		val[0] = g_mram_meta.item2_vals[0];
		val[1] = g_mram_meta.item2_vals[1];
		val[2] = g_mram_meta.item2_vals[2];
		val[3] = g_mram_meta.item2_vals[3];
		break;
	case 3U:
		*val = g_mram_meta.item3_val;
		break;
	case 4U:
		*val = g_mram_meta.item4_val;
		break;
	case 6U: {
		uint16_t cal = g_mram_meta.batt_adc_cal;

		if ((uint16_t)(cal - 0x100U) > 0x300U) {
			cal = 0x200U;
		}
		*val = cal;
		break;
	}
	default:
		break;
	}
}

/* @mram 0x0E089938..0x0E08999C cat=75 */
void mram_write_meta_flag(uint8_t flag_id, const uint8_t *val)
{
	if (demo_is_active_mark_tx() != 0U || val == NULL) {
		return;
	}
	if (flag_id < 1U || flag_id > 3U) {
		return;
	}

	(void)mram_raw_read(P723_MRAM_META_BLOCK_ADDR, g_mram_meta.dpi_stage, 9U);

	switch (flag_id) {
	case 1U:
		MRAM_META_BF->flag1 = (*val != 0U) ? 1U : 0U;
		break;
	case 2U:
		MRAM_META_BF->flag2 = *val;
		break;
	case 3U:
		MRAM_META_BF->flag3 = *val;
		break;
	default:
		return;
	}

	(void)mram_raw_write(P723_MRAM_META_BLOCK_ADDR, g_mram_meta.dpi_stage, 9U);
}

/* @mram 0x0E08999C..0x0E089A00 cat=76 */
void mram_read_meta_flag(uint8_t flag_id, uint8_t *val)
{
	if (val == NULL) {
		return;
	}

	(void)mram_raw_read(P723_MRAM_META_BLOCK_ADDR, g_mram_meta.dpi_stage, 9U);

	switch (flag_id) {
	case 1U:
		*val = MRAM_META_BF->flag1;
		break;
	case 2U:
		*val = MRAM_META_BF->flag2;
		break;
	case 3U:
		*val = MRAM_META_BF->flag3;
		break;
	default:
		break;
	}
}

/* @mram 0x0E089A00..0x0E089A20 cat=77 */
void mram_write_profiles_blob(const void *buf)
{
	if (demo_is_active_mark_tx() != 0U) {
		return;
	}
	(void)mram_raw_write(P723_MRAM_PROFILES_ADDR, buf, 0x28AU);
}

/* @mram 0x0E089A20..0x0E089A4C cat=78 */
void mram_read_profiles_blob(void *buf)
{
	(void)mram_raw_read(P723_MRAM_PROFILES_ADDR, buf, 0x28AU);
}

/* @mram 0x0E089A4C..0x0E089A6C cat=79 */
void mram_write_extra_cfg(const void *buf)
{
	if (demo_is_active_mark_tx() != 0U) {
		return;
	}
	(void)mram_raw_write(P723_MRAM_EXTRA_CFG_ADDR, buf, 0x40U);
}

/* @mram 0x0E089A6C..0x0E089A94 cat=80 */
void mram_read_extra_cfg(void *buf)
{
	(void)mram_raw_read(P723_MRAM_EXTRA_CFG_ADDR, buf, 0x40U);
}
