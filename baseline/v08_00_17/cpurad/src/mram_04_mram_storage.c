/*
 * P723 (ASUS ROG Harpe II Ace, nRF54H20 cpurad)
 * MRAM Flash Area Storage Engine (DFU, NVS, User Partitions & Profile Items)
 *
 * Covers 26 MRAM catalog entries (#55..#80, 0x0E08912C..0x0E089A94).
 */

#include <string.h>
#include <zephyr/kernel.h>
#include <zephyr/storage/flash_map.h>
#include "p723_unified.h"

/* Mutex guarding flash_area_open / close transitions (0x23011988) */
static K_MUTEX_DEFINE(g_mram_mutex);

struct p723_mram_meta    g_mram_meta;           /* 0x23018134 */
uint32_t                 g_mram_cur_base;       /* 0x23018160 */
const struct flash_area *g_mram_cur_fa;         /* 0x23018164 */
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

struct mram_blank_ctx {
	uint32_t addr;
	uint16_t len;
	uint8_t  is_blank;
};

/* @mram 0x0E08912C..0x0E0891AC cat=55,56 */
static void mram_blank_check_cb(const struct flash_area *fa, void *user_data)
{
	if (fa != g_mram_cur_fa) {
		return;
	}

	struct mram_blank_ctx *ctx = (struct mram_blank_ctx *)user_data;
	uint32_t addr = ctx->addr;
	uint32_t base = g_mram_cur_base;
	uint8_t buf[0x100];

	if (addr < base) {
		return;
	}

	uint16_t rem = ctx->len;

	if ((addr + rem) > (base + fa->fa_size)) {
		return;
	}

	uint32_t off = addr - base;

	while (rem != 0U) {
		uint16_t chunk = (rem >= 0x100U) ? 0x100U : rem;

		if (flash_area_read(fa, (off_t)off, buf, chunk) != 0) {
			ctx->is_blank = 0U;
			return;
		}

		for (uint16_t i = 0U; i < chunk; i++) {
			uint8_t b = buf[i];

			if (b != 0x00U && b != 0xFFU) {
				ctx->is_blank = 0U;
				return;
			}
		}

		rem = (uint16_t)(rem - chunk);
		off += chunk;
	}
}

/* @mram 0x0E0891AC..0x0E089220 cat=57 */
uint8_t mram_is_blank(uint32_t addr, uint16_t len, uint8_t is_nvs)
{
	struct mram_blank_ctx ctx;

	ctx.addr = addr;
	ctx.len = len;
	ctx.is_blank = 1U;

	if (is_nvs != 0U) {
		g_mram_cur_fa = g_mram_fa1_nvs;
		g_mram_cur_base = P723_MRAM_NVS_BASE;
		flash_area_foreach(mram_blank_check_cb, &ctx);
		g_mram_cur_base = P723_MRAM_USER_BASE;
		g_mram_cur_fa = g_mram_fa2_user;
	} else {
		g_mram_cur_fa = g_mram_fa2_user;
		g_mram_cur_base = P723_MRAM_USER_BASE;
		flash_area_foreach(mram_blank_check_cb, &ctx);
	}

	return ctx.is_blank;
}

/* @mram 0x0E089220..0x0E089258 cat=58 */
uint32_t mram_raw_erase(uint32_t addr, uint32_t len)
{
	uint32_t base = g_mram_cur_base;

	if (addr >= base) {
		uint32_t off = addr - base;

		if (((off | len) & 0x0FU) == 0U && len != 0U) {
			return (flash_area_erase(g_mram_cur_fa, (off_t)off, len) != 0) ? 1U : 0U;
		}
	}

	return 1U;
}

/* @mram 0x0E089258..0x0E08928C cat=59 */
uint32_t mram_raw_read(uint32_t addr, void *dst, uint32_t len)
{
	uint32_t base = g_mram_cur_base;

	if (addr < base) {
		return 1U;
	}

	uint32_t off = addr - base;

	if (dst == NULL || len == 0U) {
		return 1U;
	}

	return (flash_area_read(g_mram_cur_fa, (off_t)off, dst, len) != 0) ? 1U : 0U;
}

/* @mram 0x0E08928C..0x0E0893B0 cat=60 */
uint32_t mram_raw_write(uint32_t addr, const void *src, uint16_t len)
{
	uint8_t block[16] = { 0xFFU };

	if (addr < g_mram_cur_base || src == NULL || len == 0U) {
		return 1U;
	}

	const uint8_t *p = (const uint8_t *)src;
	int32_t src_off = 0;
	uint32_t misalign = addr & 0x0FU;

	if (misalign != 0U) {
		uint32_t aligned = addr - misalign;

		mram_raw_read(aligned, block, 16U);
		memcpy(&block[misalign], p, 16U - misalign);
		if (flash_area_write(g_mram_cur_fa, (off_t)(aligned - g_mram_cur_base),
				     block, 16U) != 0) {
			return 1U;
		}
		if (len <= 15U) {
			return 0U;
		}
		addr = aligned + 16U;
		uint32_t rem = (uint32_t)len - (16U - misalign);
		len = (uint16_t)rem;
		src_off = (int32_t)(16U - misalign);
	}

	uint32_t tail = len & 0x0FU;

	if (tail != 0U) {
		len = (uint16_t)(len - tail);
		uint32_t tail_addr = addr + len;

		mram_raw_read(tail_addr, block, 16U);
		memcpy(block, &p[src_off + len], tail);
		if (flash_area_write(g_mram_cur_fa, (off_t)(tail_addr - g_mram_cur_base),
				     block, 16U) != 0) {
			return 1U;
		}
		if (len == 0U) {
			return 0U;
		}
	}

	return (flash_area_write(g_mram_cur_fa, (off_t)(addr - g_mram_cur_base),
				 &p[src_off], len) != 0) ? 1U : 0U;
}

/* @mram 0x0E0893B0..0x0E089410 cat=61 */
void mram_open_fa2_user(void)
{
	k_mutex_lock(&g_mram_mutex, K_MSEC(100));
	if (g_mram_fa2_user != NULL) {
		flash_area_close(g_mram_fa2_user);
		g_mram_fa2_user = NULL;
	}

	if (flash_area_open(P723_FA_ID_USER, &g_mram_fa2_user) == 0) {
		g_mram_cur_fa = g_mram_fa2_user;
		g_mram_cur_base = P723_MRAM_USER_BASE;
	} else {
		g_mram_fa2_user = NULL;
	}
	k_mutex_unlock(&g_mram_mutex);
}

/* @mram 0x0E089410..0x0E089470 cat=62 */
void mram_open_fa1_nvs(void)
{
	k_mutex_lock(&g_mram_mutex, K_MSEC(100));
	if (g_mram_fa1_nvs != NULL) {
		flash_area_close(g_mram_fa1_nvs);
		g_mram_fa1_nvs = NULL;
	}

	if (flash_area_open(P723_FA_ID_NVS, &g_mram_fa1_nvs) == 0) {
		g_mram_cur_fa = g_mram_fa1_nvs;
		g_mram_cur_base = P723_MRAM_NVS_BASE;
	} else {
		g_mram_fa1_nvs = NULL;
	}
	k_mutex_unlock(&g_mram_mutex);
}

/* @mram 0x0E089470..0x0E0894D0 cat=63 */
void mram_open_fa0_dfu(void)
{
	k_mutex_lock(&g_mram_mutex, K_MSEC(100));
	if (g_mram_fa2_user != NULL) {
		flash_area_close(g_mram_fa2_user);
		g_mram_fa2_user = NULL;
	}

	if (flash_area_open(P723_FA_ID_DFU, &g_mram_fa2_user) == 0) {
		g_mram_cur_fa = g_mram_fa2_user;
		g_mram_cur_base = P723_MRAM_DFU_BASE;
	} else {
		g_mram_fa2_user = NULL;
	}
	k_mutex_unlock(&g_mram_mutex);
}

/* @mram 0x0E0894D0..0x0E08954C cat=64 */
void mram_erase_region(uint32_t addr, uint32_t len, uint8_t is_nvs)
{
	uint32_t erase_len = len;

	if (is_nvs != 0U) {
		g_mram_cur_fa = g_mram_fa1_nvs;
		g_mram_cur_base = P723_MRAM_NVS_BASE;
		if (addr < P723_MRAM_NVS_BASE) {
			return;
		}
	} else {
		g_mram_cur_fa = g_mram_fa2_user;
		g_mram_cur_base = P723_MRAM_USER_BASE;
		if (addr < P723_MRAM_USER_BASE) {
			return;
		}
	}

	uint32_t off = addr - g_mram_cur_base;

	if (((erase_len | off) & 0x0FU) == 0U && erase_len != 0U) {
		if (flash_area_erase(g_mram_cur_fa, (off_t)off, erase_len) == 0 && is_nvs != 0U) {
			g_mram_cur_base = P723_MRAM_USER_BASE;
			g_mram_cur_fa = g_mram_fa2_user;
		}
	}
}

/* @mram 0x0E08954C..0x0E089584 cat=65 */
uint32_t mram_write_active_slot(const uint8_t *slot)
{
	if (slot != NULL) {
		g_mram_slot_cache = *slot;
	}
	g_mram_cur_fa = g_mram_fa2_user;
	g_mram_cur_base = P723_MRAM_USER_BASE;
	return mram_raw_write(P723_MRAM_ACTIVE_SLOT_ADDR, &g_mram_slot_cache, 1U);
}

/* @mram 0x0E089584..0x0E0895C4 cat=66 */
void mram_read_active_slot(uint8_t *slot)
{
	g_mram_cur_fa = g_mram_fa2_user;
	g_mram_cur_base = P723_MRAM_USER_BASE;
	if (flash_area_read(g_mram_fa2_user, 0x4580, &g_mram_slot_cache, 1U) == 0 &&
	    slot != NULL) {
		*slot = g_mram_slot_cache;
	}
}

/* @mram 0x0E0895C4..0x0E0895FC cat=66 */
uint32_t mram_write_mac_rng_mode(const uint8_t *mode)
{
	if (mode != NULL) {
		g_mram_mac_rng_cache = *mode;
	}
	g_mram_cur_fa = g_mram_fa2_user;
	g_mram_cur_base = P723_MRAM_USER_BASE;
	return mram_raw_write(P723_MRAM_MAC_RNG_ADDR, &g_mram_mac_rng_cache, 1U);
}

/* @mram 0x0E0895FC..0x0E08963C cat=67 */
void mram_read_mac_rng_mode(uint8_t *mode)
{
	g_mram_cur_fa = g_mram_fa2_user;
	g_mram_cur_base = P723_MRAM_USER_BASE;
	if (flash_area_read(g_mram_fa2_user, 0x4590, &g_mram_mac_rng_cache, 1U) == 0 &&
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
		g_mram_cur_fa = g_mram_fa1_nvs;
		g_mram_cur_base = P723_MRAM_NVS_BASE;

		uint32_t rc = mram_raw_write(addr, buf, 0x200U);

		if (rc == 0U) {
			rc = mram_raw_write(addr + 0xE00U, buf + 0x200U, 0x200U);
			if (rc == 0U) {
				g_mram_cur_base = P723_MRAM_USER_BASE;
				g_mram_cur_fa = g_mram_fa2_user;
			}
		}
		return rc;
	} else {
		g_mram_cur_fa = g_mram_fa2_user;
		g_mram_cur_base = P723_MRAM_USER_BASE;
		return mram_raw_write(addr, buf, 0x400U);
	}
}

/* @mram 0x0E0896B8..0x0E089724 cat=68 */
uint32_t mram_read_ble_slot(uint32_t addr, uint8_t *buf, uint32_t len, uint8_t is_nvs)
{
	if (buf == NULL) {
		return 0xFFU;
	}

	if (is_nvs != 0U) {
		g_mram_cur_fa = g_mram_fa1_nvs;
		g_mram_cur_base = P723_MRAM_NVS_BASE;
	} else {
		g_mram_cur_fa = g_mram_fa2_user;
		g_mram_cur_base = P723_MRAM_USER_BASE;
	}

	if (mram_raw_read(addr, buf, len) == 0U) {
		if (is_nvs != 0U) {
			g_mram_cur_base = P723_MRAM_USER_BASE;
			g_mram_cur_fa = g_mram_fa2_user;
		}
		return 0U;
	}

	return 1U;
}

/* @mram 0x0E089724..0x0E08976C cat=69 */
void mram_write_profile_dpi(const uint8_t *prof, const uint8_t *dpi)
{
	if (demo_is_active_mark_tx() != 0U) {
		return;
	}

	if (dpi != NULL) {
		if (prof != NULL) {
			g_mram_meta.dpi_stage[*prof] = *dpi;
		}
	} else if (prof != NULL) {
		MRAM_META_BF->prof_idx = *prof;
	}

	mram_raw_write(P723_MRAM_META_BLOCK_ADDR, g_mram_meta.dpi_stage, 9U);
}

/* @mram 0x0E08976C..0x0E0897BC cat=70 */
void mram_read_profile_dpi(uint8_t *prof, uint8_t *dpi)
{
	mram_raw_read(P723_MRAM_META_BLOCK_ADDR, g_mram_meta.dpi_stage, 9U);

	if (prof == NULL) {
		return;
	}

	if (dpi != NULL) {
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
	mram_raw_read(P723_MRAM_BATT_PCT_ADDR, &g_mram_meta.batt_pct, 4U);
	*pct = (uint8_t)g_mram_meta.batt_pct;
}

/* @mram 0x0E08980C..0x0E0898A4 cat=73 */
void mram_write_misc_item(uint8_t item_id, const void *val_p)
{
	const uint16_t *val = (const uint16_t *)val_p;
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

	mram_raw_write(P723_MRAM_MISC_ITEMS_ADDR, &g_mram_meta.demo_flag, 16U);
}

/* @mram 0x0E0898A4..0x0E089938 cat=74 */
void mram_read_misc_item(uint8_t item_id, void *val_p)
{
	uint16_t *val = (uint16_t *)val_p;

	mram_raw_read(P723_MRAM_MISC_ITEMS_ADDR, &g_mram_meta.demo_flag, 16U);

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
	if (demo_is_active_mark_tx() != 0U) {
		return;
	}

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

	mram_raw_write(P723_MRAM_META_BLOCK_ADDR, g_mram_meta.dpi_stage, 9U);
}

/* @mram 0x0E08999C..0x0E089A00 cat=76 */
void mram_read_meta_flag(uint8_t flag_id, uint8_t *val)
{
	mram_raw_read(P723_MRAM_META_BLOCK_ADDR, g_mram_meta.dpi_stage, 9U);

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
	mram_raw_write(P723_MRAM_PROFILES_ADDR, buf, 0x28AU);
}

/* @mram 0x0E089A20..0x0E089A4C cat=78 */
void mram_read_profiles_blob(void *buf)
{
	mram_raw_read(P723_MRAM_PROFILES_ADDR, buf, 0x28AU);
}

/* @mram 0x0E089A4C..0x0E089A6C cat=79 */
void mram_write_extra_cfg(const void *buf)
{
	if (demo_is_active_mark_tx() != 0U) {
		return;
	}
	mram_raw_write(P723_MRAM_EXTRA_CFG_ADDR, buf, 0x40U);
}

/* @mram 0x0E089A6C..0x0E089A94 cat=80 */
void mram_read_extra_cfg(void *buf)
{
	mram_raw_read(P723_MRAM_EXTRA_CFG_ADDR, buf, 0x40U);
}
