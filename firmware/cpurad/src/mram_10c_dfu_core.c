/*
 * P723 (ASUS ROG Harpe II Ace, nRF54H20 cpurad)
 * DFU Thread, Staging Checksum, Command Handlers & Page Ops (#199..#206)
 */

#include <string.h>
#include <zephyr/kernel.h>
#include <sdfw/sdfw_services/suit_service.h>
#include "p723_unified.h"

extern void dfu_mouse_sensor_send(void);
extern void dfu_buttons_scan(void);
extern int  dfu_hid0_send_report(const uint8_t *buf, uint32_t len);

typedef struct {
	uint8_t busy_wr : 1;
	uint8_t busy_rd : 1;
	uint8_t rsv2_6 : 5;
	int8_t  unlocked : 1;
} dfu_status_bf_t;

#define DFU_STATUS    (*(volatile dfu_status_bf_t *)&g_dfu_ctx.status_flags)
#define DFU_STATUS_NV (*(dfu_status_bf_t *)&g_dfu_ctx.status_flags)

static struct k_timer       g_dfu_timer;           /* 0x23013498 */
static struct k_thread      g_dfu_thread;          /* 0x230134D0 */
static K_THREAD_STACK_DEFINE(g_dfu_stack, 0x800);  /* 2 KB stack (was 1 KB) */

static int32_t              g_dfu_div_sensor;      /* 0x2301A520 */
static uint32_t             g_dfu_div_hb;          /* 0x2301A524 */
static uint32_t             g_dfu_div_10ms;        /* 0x2301A528 */
static uint32_t             g_dfu_div_uart;        /* 0x2301A52C */
static uint32_t             g_dfu_div_5ms;         /* 0x2301A530 */
static uint32_t             g_dfu_div_4tick;       /* 0x2301A534 */
static uint32_t             g_dfu_div_2tick;       /* 0x2301A538 */
static K_EVENT_DEFINE(g_dfu_evt);                  /* 0x2301A53C */
static suit_plat_mreg_t     g_dfu_suit_region;     /* 0x2301A548 */
static uint8_t              g_dfu_rsp_buf[64];     /* 0x2301A550 */
static struct p723_dfu_ctx  g_dfu_ctx;             /* 0x2301A590 */
static uint8_t              g_dfu_rsp_pending;     /* 0x2301D8D5 */

static void dfu_op_read_page(void);
static void dfu_op_prog_page(void);
static void dfu_process_pending_op(uint8_t cmd);

/* @mram 0x0E08C9D8..0x0E08C9E4 cat=199 */
static void dfu_timer_expiry_cb(struct k_timer *timer)
{
	ARG_UNUSED(timer);
	k_event_post(&g_dfu_evt, BIT(0));
}

static void dfu_flush_rsp_if_pending(void)
{
	uint8_t tx_rsp[64];
	bool send = false;
	unsigned int key = irq_lock();

	if (g_dfu_rsp_pending != 0U) {
		g_dfu_rsp_pending = 0U;
		memcpy(tx_rsp, g_dfu_rsp_buf, sizeof(tx_rsp));
		send = true;
	}
	irq_unlock(key);

	if (send) {
		(void)dfu_hid0_send_report(tx_rsp, sizeof(tx_rsp));
	}
}

static inline void dfu_125us_task(void)
{
	if (++g_dfu_div_2tick < 2U) {
		return;
	}
	g_dfu_div_2tick = 0U;
	if (++g_dfu_div_4tick < 4U) {
		return;
	}
	g_dfu_div_4tick = 0U;
	dfu_buttons_scan();
	wheel_quadrature_poll();

	if (++g_dfu_div_sensor >= 8) {
		g_dfu_div_sensor = 0;
		sensor_poll_raw_burst();
		dfu_mouse_sensor_send();
	}

	if (++g_dfu_div_5ms < 5U) {
		return;
	}
	g_dfu_div_5ms = 0U;
	g_dfu_div_uart++;
	if ((g_dfu_div_uart & 1U) != 0U) {
		dbg_uart_poll_tx();
		return;
	}
	g_dfu_div_uart = 0U;
	if (++g_dfu_div_10ms < 10U) {
		return;
	}
	g_dfu_div_10ms = 0U;
	if (++g_dfu_div_hb < 10U) {
		return;
	}
	g_dfu_div_hb = 0U;
	main_sub_23003eb8('T');
}

/* @mram 0x0E08C9E4..0x0E08CB40 cat=200 */
static void thread_dfu_usb(void *p1, void *p2, void *p3)
{
	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	k_timer_init(&g_dfu_timer, dfu_timer_expiry_cb, NULL);
	k_timer_start(&g_dfu_timer, K_TICKS(0x7D), K_TICKS(0x7D)); /* 125 us */

	while (1) {
		wdt010_feed();
		(void)k_event_wait(&g_dfu_evt, 0x07U, false, K_FOREVER);
		uint32_t ev = k_event_set(&g_dfu_evt, 0U);

		dfu_flush_rsp_if_pending();

		if ((ev & BIT(0)) != 0U) {
			dfu_125us_task();
		}

		uint8_t pending_cmd = 0U;
		unsigned int key = irq_lock();

		if (g_dfu_mailbox.pending_op != 0U) {
			g_dfu_mailbox.pending_op = 0U;
			pending_cmd = g_dfu_ctx.op_cmd;
		}
		irq_unlock(key);

		if (pending_cmd != 0U) {
			dfu_process_pending_op(pending_cmd);
		}
	}
}

/* @mram 0x0E08CB40..0x0E08CBE4 cat=201 */
int dfu_read_mram_check(void)
{
	uint8_t buf[16] = { 0 };
	uint32_t rc = mram_raw_read(P723_MRAM_BOOT_MAGIC_ADDR, buf, 16U);

	if (rc != 0U) {
		main_sub_23003ebc(rc);
		main_sub_23003f5c("=RMC R F");
		return 0;
	}

	for (uint32_t i = 0U; i < 16U; i++) {
		main_sub_23003e84(buf[i]);
	}
	main_sub_23003f5c("=RMC");

	if (buf[0] != 0xDEU || buf[1] != 0xADU || buf[2] != 0xBEU || buf[3] != 0xEFU) {
		return 0;
	}

	memset(buf, 0, sizeof(buf));
	rc = mram_raw_write(P723_MRAM_BOOT_MAGIC_ADDR, buf, 16U);
	if (rc != 0U) {
		main_sub_23003ebc(rc);
		main_sub_23003f5c("=RMC RC F");
	} else {
		main_sub_23003f5c("RTB");
		return 1;
	}

	return 0;
}

/* @mram 0x0E08CBE4..0x0E08CC1C cat=202 */
void dfu_thread_spawn(void)
{
	k_thread_create(&g_dfu_thread, g_dfu_stack, K_THREAD_STACK_SIZEOF(g_dfu_stack),
			thread_dfu_usb, NULL, NULL, NULL, 2, 0U, K_NO_WAIT);
}

/* ============================================================================
 * DFU Staging Verification, Command Handlers & Page Ops (#203..#206, 0x0E08CC1C..0x0E08D064)
 * ========================================================================== */

int dfu_verify_checksum_ex(uint32_t total_size, bool allow_blank, bool require_cbor_tag)
{
	if (total_size < 0x1000U ||
	    (total_size & 0xFFFU) != 0U ||
	    total_size > P723_MRAM_DFU_SIZE) {
		g_dfu_ctx.err_code = 3U;
		return 1;
	}

	mram_open_fa0_dfu();

	uint32_t pages = total_size >> 12;
	uint32_t sum = 0U;

	for (uint32_t p = 0U; p < (pages - 1U); p++) {
		uint32_t page_addr = P723_MRAM_DFU_BASE + (p << 12);
		uint32_t rc = mram_raw_read(page_addr, g_dfu_ctx.rd_buf, 0x1000U);

		if (rc != 0U) {
			g_dfu_ctx.err_code = 4U;
			main_sub_23003ebc(rc);
			main_sub_23003ebc(page_addr);
			main_sub_23003f5c("CHK R ERR");
			return 1;
		}

		if (p == 0U && require_cbor_tag) {
			if (g_dfu_ctx.rd_buf[0] != 0xD8U || g_dfu_ctx.rd_buf[1] != 0x6BU) {
				g_dfu_ctx.err_code = 4U;
				main_sub_23003f5c("=CBOR ERR");
				return 1;
			}
		}

		const uint8_t *bp = g_dfu_ctx.rd_buf;
		for (uint32_t off = 0U; off < 0x1000U; off += 4U) {
			uint32_t w = (uint32_t)bp[off] |
				     ((uint32_t)bp[off + 1U] << 8) |
				     ((uint32_t)bp[off + 2U] << 16) |
				     ((uint32_t)bp[off + 3U] << 24);
			sum += w;
		}
		wdt010_feed();
	}

	uint32_t last_addr = P723_MRAM_DFU_BASE + ((pages - 1U) << 12);
	uint32_t rc = mram_raw_read(last_addr, g_dfu_ctx.rd_buf, 0x1000U);

	if (rc != 0U) {
		g_dfu_ctx.err_code = 4U;
		main_sub_23003ebc(rc);
		main_sub_23003ebc(last_addr);
		main_sub_23003f5c("CHK R ERR");
		return 1;
	}

	if (pages == 1U && require_cbor_tag) {
		if (g_dfu_ctx.rd_buf[0] != 0xD8U || g_dfu_ctx.rd_buf[1] != 0x6BU) {
			g_dfu_ctx.err_code = 4U;
			main_sub_23003f5c("=CBOR ERR");
			return 1;
		}
	}

	bool tail_all_ff = true;
	for (uint32_t i = 0xFF0U; i < 0x1000U; i++) {
		if (g_dfu_ctx.rd_buf[i] != 0xFFU) {
			tail_all_ff = false;
			break;
		}
	}
	if (tail_all_ff) {
		if (allow_blank) {
			return 0;
		}
		g_dfu_ctx.err_code = 4U;
		main_sub_23003f5c("=CKB");
		return 1;
	}

	uint32_t expected = 0U;
	memcpy(&expected, &g_dfu_ctx.rd_buf[0xFFC], sizeof(expected));

	main_sub_23003ebc(sum);
	main_sub_23003ebc(expected);

	if (expected != sum) {
		main_sub_23003f5c("=CKF");
		return 1;
	}

	main_sub_23003f5c("=CKP");
	return 0;
}

/* @mram 0x0E08CC1C..0x0E08CD24 cat=203 */
int dfu_verify_checksum(uint32_t total_size)
{
	return dfu_verify_checksum_ex(total_size, true, false);
}

/* @mram 0x0E08CD24..0x0E08CEB0 cat=203 */
__noinline void dfu_cmd_write(uint8_t cmd, const uint8_t *payload, uint16_t payload_len)
{
	unsigned int key = irq_lock();
	bool busy = (g_dfu_ctx.op_cmd != 0U) || (g_dfu_mailbox.pending_op != 0U);

	if (busy) {
		g_dfu_ctx.err_code = 5U; /* Busy */
	}
	irq_unlock(key);

	if (busy) {
		return;
	}

	switch (cmd) {
	case 0x10U: /* Unlock DFU ("ASUSHIDFWU") */
		if (payload == NULL || payload_len < 10U) {
			g_dfu_ctx.err_code = 3U;
			break;
		}
		if (memcmp(payload, "ASUSHIDFWU", 10U) == 0) {
			DFU_STATUS.unlocked = 1;
			g_dfu_ctx.err_code = 0U;
		}
		break;

	case 0x11U: /* Commit & Trigger SUIT Update */
		if ((g_dfu_ctx.status_flags & BIT(7)) == 0U) {
			g_dfu_ctx.err_code = 2U;
			break;
		}
		if (dfu_verify_checksum_ex(P723_MRAM_DFU_SIZE, false, true) != 0) {
			g_dfu_ctx.err_code = 4U;
			break;
		}
		DFU_STATUS.unlocked = 0;
		g_dfu_suit_region.mem =
			suit_plat_mem_nvm_ptr_get(P723_MRAM_DFU_LOCAL_OFF);
		g_dfu_suit_region.size = P723_MRAM_DFU_SUIT_LEN;
		p723_mark_intentional_reboot();
		{
			suit_ssf_err_t err = suit_trigger_update(&g_dfu_suit_region, 1U);

			if (err != 0) {
				g_dfu_ctx.err_code = 4U;
				main_sub_23003ebc((uint32_t)err);
				main_sub_23003f5c("= Suit Fail");
			}
		}
		break;

	case 0x1FU: /* Trigger Erase (0x01), Program (0x51), or Read (0x05) */
		if (payload == NULL || payload_len < 1U) {
			g_dfu_ctx.err_code = 3U;
			break;
		}
		switch (payload[0]) {
		case 0x01U:
			if ((g_dfu_ctx.status_flags & BIT(7)) == 0U) {
				g_dfu_ctx.err_code = 2U;
				break;
			}
			if (g_dfu_ctx.addr < P723_MRAM_DFU_BASE ||
			    ((g_dfu_ctx.addr - P723_MRAM_DFU_BASE) & 0x0FU) != 0U ||
			    (g_dfu_ctx.addr - P723_MRAM_DFU_BASE) > (P723_MRAM_DFU_SIZE - 0x1000U)) {
				g_dfu_ctx.err_code = 1U;
				break;
			}
			key = irq_lock();
			DFU_STATUS.busy_wr = 1U;
			g_dfu_ctx.op_cmd = 0x01U;
			g_dfu_ctx.err_code = 0U;
			g_dfu_mailbox.pending_op = 1U;
			irq_unlock(key);
			k_event_post(&g_dfu_evt, BIT(1));
			break;

		case 0x51U:
			if ((g_dfu_ctx.status_flags & BIT(7)) == 0U) {
				g_dfu_ctx.err_code = 2U;
				break;
			}
			if (g_dfu_ctx.op_len == 0U || g_dfu_ctx.op_len > 0x1000U) {
				g_dfu_ctx.err_code = 3U;
				break;
			}
			if (g_dfu_ctx.addr < P723_MRAM_DFU_BASE ||
			    (g_dfu_ctx.addr - P723_MRAM_DFU_BASE) >
			    (P723_MRAM_DFU_SIZE - (uint32_t)g_dfu_ctx.op_len)) {
				g_dfu_ctx.err_code = 1U;
				break;
			}
			key = irq_lock();
			DFU_STATUS.busy_wr = 1U;
			g_dfu_ctx.op_cmd = 0x51U;
			g_dfu_ctx.err_code = 0U;
			g_dfu_mailbox.pending_op = 1U;
			irq_unlock(key);
			k_event_post(&g_dfu_evt, BIT(1));
			break;

		case 0x05U:
			if (g_dfu_ctx.op_len == 0U || g_dfu_ctx.op_len > 0x1000U) {
				g_dfu_ctx.err_code = 3U;
				break;
			}
			if (g_dfu_ctx.addr < P723_MRAM_DFU_BASE ||
			    (g_dfu_ctx.addr - P723_MRAM_DFU_BASE) >
			    (P723_MRAM_DFU_SIZE - (uint32_t)g_dfu_ctx.op_len)) {
				g_dfu_ctx.err_code = 1U;
				break;
			}
			key = irq_lock();
			DFU_STATUS.busy_rd = 1U;
			g_dfu_ctx.op_cmd = 0x05U;
			g_dfu_ctx.err_code = 0U;
			g_dfu_mailbox.pending_op = 1U;
			irq_unlock(key);
			k_event_post(&g_dfu_evt, BIT(1));
			break;

		default:
			break;
		}
		break;

	case 0x20U: /* Set target MRAM offset */
		if (payload == NULL || payload_len < 4U) {
			g_dfu_ctx.err_code = 3U;
			break;
		}
		{
			uint32_t off;

			memcpy(&off, payload, sizeof(off));
			if (off < P723_MRAM_DFU_SIZE) {
				g_dfu_ctx.addr = P723_MRAM_DFU_BASE + off;
			} else {
				g_dfu_ctx.addr = P723_MRAM_DFU_BASE + P723_MRAM_DFU_SIZE;
			}
		}
		break;

	case 0x21U: /* Set operation length */
		if (payload == NULL || payload_len < 2U) {
			g_dfu_ctx.err_code = 3U;
			break;
		}
		{
			uint16_t len;

			memcpy(&len, payload, sizeof(len));
			g_dfu_ctx.op_len = len;
		}
		break;

	case 0x22U: /* Write up to 60 bytes into 4KB staging write buffer */
		if (payload == NULL || payload_len < 3U) {
			g_dfu_ctx.err_code = 3U;
			break;
		}
		{
			uint32_t n = payload[0];
			uint16_t off;

			memcpy(&off, &payload[1], sizeof(off));
			if (n > 0x3CU) {
				n = 0x3CU;
			}
			if (n > (uint32_t)(payload_len - 3U)) {
				n = (uint32_t)(payload_len - 3U);
			}
			if ((uint32_t)off > 0x1000U || n > (0x1000U - (uint32_t)off)) {
				g_dfu_ctx.err_code = 3U;
				break;
			}

			memcpy(&g_dfu_ctx.wr_buf[off], &payload[3], n);
		}
		break;

	case 0x7FU:
		if (payload == NULL || payload_len < 1U) {
			break;
		}
		g_dfu_ctx.dbg_param = payload[0];
		break;

	default:
		break;
	}
}

/* @mram 0x0E08CEB0..0x0E08CF5C cat=203 */
__noinline void dfu_cmd_read(uint8_t cmd)
{
	uint8_t rsp[64];
	unsigned int key = irq_lock();
	bool busy = (g_dfu_ctx.op_cmd != 0U) || (g_dfu_mailbox.pending_op != 0U);
	uint8_t status_snap = g_dfu_ctx.status_flags;
	uint8_t err_snap = g_dfu_ctx.err_code;

	irq_unlock(key);

	memset(rsp, 0, sizeof(rsp));
	rsp[0] = cmd;

	switch (cmd) {
	case 0x02U: /* DFU protocol version */
		rsp[1] = 1U;
		rsp[3] = 1U;
		break;
	case 0x0AU: /* Device ID / capability */
		rsp[2] = 0xD0U;
		break;
	case 0x0EU: /* Verify staging checksum */
		if (busy) {
			rsp[1] = 0xFEU;
		} else if (dfu_verify_checksum(P723_MRAM_DFU_SIZE) == 0) {
			rsp[1] = 0xFAU;
		} else {
			rsp[1] = 0xFEU;
		}
		break;
	case 0x0FU: /* Status & last error code */
		rsp[1] = status_snap;
		rsp[2] = err_snap;
		break;
	case 0x2AU: /* Readback data chunk (clamped to 63 bytes max!) */
		if (!busy) {
			uint32_t copy_len = g_dfu_ctx.op_len;

			if (copy_len > 63U) {
				copy_len = 63U;
			}
			memcpy(&rsp[1], g_dfu_ctx.rd_buf, copy_len);
		}
		break;
	case 0x7BU: /* In-bootloader query */
		rsp[1] = 1U;
		break;
	default:
		break;
	}

	key = irq_lock();
	memcpy(g_dfu_rsp_buf, rsp, sizeof(g_dfu_rsp_buf));
	g_dfu_rsp_pending = 1U;
	irq_unlock(key);
	k_event_post(&g_dfu_evt, BIT(2));
}

void dfu_op_erase_page(void)
{
	uint32_t rc = mram_raw_erase(g_dfu_ctx.addr, 0x1000U);

	if (rc != 0U) {
		g_dfu_ctx.err_code = 4U;
		main_sub_23003ebc(rc);
		main_sub_23003ebc(g_dfu_ctx.addr);
		main_sub_23003f5c("OP ER ERR");
	}
}

/* @mram 0x0E08CF5C..0x0E08CF98 cat=204 */
__noinline static void dfu_op_read_page(void)
{
	uint32_t rc = mram_raw_read(g_dfu_ctx.addr, g_dfu_ctx.rd_buf, g_dfu_ctx.op_len);

	if (rc != 0U) {
		g_dfu_ctx.err_code = 4U;
		main_sub_23003ebc(rc);
		main_sub_23003ebc(g_dfu_ctx.addr);
		main_sub_23003f5c("OP RD ERR");
	}
}

/* @mram 0x0E08CF98..0x0E08CFD8 cat=205 */
__noinline static void dfu_op_prog_page(void)
{
	uint32_t rc = mram_raw_write(g_dfu_ctx.addr, g_dfu_ctx.wr_buf, g_dfu_ctx.op_len);

	if (rc != 0U) {
		g_dfu_ctx.err_code = 4U;
		main_sub_23003ebc(rc);
		main_sub_23003f7c(g_dfu_ctx.op_len);
		main_sub_23003ebc(g_dfu_ctx.addr);
		main_sub_23003f5c("OP PROG ERR");
	}
}

/* @mram 0x0E08CFD8..0x0E08D064 cat=206 */
__noinline static void dfu_process_pending_op(uint8_t cmd)
{
	unsigned int key;

	switch (cmd) {
	case 0x01U:
		dfu_op_erase_page();
		key = irq_lock();
		DFU_STATUS_NV.busy_wr = 0U;
		g_dfu_ctx.op_cmd = 0U;
		irq_unlock(key);
		break;

	case 0x51U:
		dfu_op_prog_page();
		key = irq_lock();
		DFU_STATUS_NV.busy_wr = 0U;
		g_dfu_ctx.op_cmd = 0U;
		irq_unlock(key);
		break;

	case 0x05U:
		dfu_op_read_page();
		key = irq_lock();
		DFU_STATUS_NV.busy_rd = 0U;
		g_dfu_ctx.op_cmd = 0U;
		irq_unlock(key);
		break;

	default:
		key = irq_lock();
		DFU_STATUS_NV.busy_wr = 0U;
		DFU_STATUS_NV.busy_rd = 0U;
		g_dfu_ctx.op_cmd = 0U;
		irq_unlock(key);
		break;
	}
}
