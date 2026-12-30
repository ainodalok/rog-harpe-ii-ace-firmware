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
static K_THREAD_STACK_DEFINE(g_dfu_stack, 0x400);  /* 0x230225B0 */

static int32_t              g_dfu_div_sensor;      /* 0x2301A520 */
static uint32_t             g_dfu_div_hb;          /* 0x2301A524 */
static uint32_t             g_dfu_div_10ms;        /* 0x2301A528 */
static uint32_t             g_dfu_div_uart;        /* 0x2301A52C */
static uint32_t             g_dfu_div_5ms;         /* 0x2301A530 */
static uint32_t             g_dfu_div_4tick;       /* 0x2301A534 */
static uint32_t             g_dfu_div_2tick;       /* 0x2301A538 */
static struct k_event       g_dfu_evt;             /* 0x2301A53C */
static suit_plat_mreg_t     g_dfu_suit_region;     /* 0x2301A548 */
static uint8_t              g_dfu_rsp_buf[64];     /* 0x2301A550 */
static struct p723_dfu_ctx  g_dfu_ctx;             /* 0x2301A590 */
static uint8_t              g_dfu_rsp_pending;     /* 0x2301D8D5 */

static void dfu_op_read_page(void);
static void dfu_op_prog_page(void);
static void dfu_process_pending_op(void);

/* @mram 0x0E08C9D8..0x0E08C9E4 cat=199 */
static void dfu_timer_expiry_cb(struct k_timer *timer)
{
	ARG_UNUSED(timer);
	k_event_post(&g_dfu_evt, BIT(0));
}

static inline void dfu_125us_task(void)
{
	if (g_dfu_rsp_pending != 0U) {
		g_dfu_rsp_pending = 0U;
		dfu_hid0_send_report(g_dfu_rsp_buf, 64U);
	}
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

	k_event_init(&g_dfu_evt);
	k_timer_init(&g_dfu_timer, dfu_timer_expiry_cb, NULL);
	k_timer_start(&g_dfu_timer, K_TICKS(0x7D), K_TICKS(0x7D)); /* 125 us */

	while (1) {
		uint32_t ev = k_event_wait(&g_dfu_evt, 0x07U, false, K_FOREVER);

		k_event_set_masked(&g_dfu_evt, 0U, ev);

		if ((ev & BIT(0)) != 0U) {
			dfu_125us_task();
		}

		if (g_dfu_mailbox.pending_op != 0U) {
			__disable_irq();
			g_dfu_mailbox.pending_op = 0U;
			__enable_irq();
			dfu_process_pending_op();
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

/* @mram 0x0E08CC1C..0x0E08CD24 cat=203 */
int dfu_verify_checksum(uint32_t total_size)
{
	mram_open_fa0_dfu();
	g_dfu_ctx.op_len = 0x1000U;

	uint32_t pages = total_size >> 12;
	uint32_t p = 0U;
	uint32_t sum = 0U;
	uint32_t last_addr;

	if (__builtin_expect_with_probability(pages != 1U, 1, 0.85)) {
		do {
			g_dfu_ctx.addr = P723_MRAM_DFU_BASE + (p << 12);
			uint32_t rc = mram_raw_read(g_dfu_ctx.addr, g_dfu_ctx.rd_buf, g_dfu_ctx.op_len);

			if (rc != 0U) {
				g_dfu_ctx.err_code = 4U;
				main_sub_23003ebc(rc);
				main_sub_23003ebc(g_dfu_ctx.addr);
				main_sub_23003f5c("CHK R ERR");
				return 1;
			}

			uintptr_t bp = (uintptr_t)g_dfu_ctx.rd_buf;
			uintptr_t end_val = bp + 0x1000U;
			uintptr_t e;

			do {
				uint32_t w = *(const uint8_t *)bp +
					     (*(const uint8_t *)(bp + 1U) << 8) +
					     (*(const uint8_t *)(bp + 2U) << 16) +
					     (*(const uint8_t *)(bp + 3U) << 24);
				sum += w;
				bp += 4U;
				__asm__("" : "=r"(e) : "0"(end_val));
			} while (bp != e);
			p++;
		} while (p < (pages - 1U));
		last_addr = (pages + ((P723_MRAM_DFU_BASE >> 12) - 1U)) << 12;
	} else {
		last_addr = P723_MRAM_DFU_BASE;
	}

	g_dfu_ctx.addr = last_addr;
	uint32_t rc = mram_raw_read(g_dfu_ctx.addr, g_dfu_ctx.rd_buf, g_dfu_ctx.op_len);

	if (rc != 0U) {
		g_dfu_ctx.err_code = 4U;
		main_sub_23003ebc(rc);
		main_sub_23003ebc(g_dfu_ctx.addr);
		main_sub_23003f5c("CHK R ERR");
		return 1;
	}

	for (uint32_t i = 0xFF0U; i < 0x1000U; i++) {
		if (g_dfu_ctx.rd_buf[i] == 0xFFU) {
			if (i == 0xFFFU) {
				return 0;
			}
		}
	}

	uint32_t expected = *(uint32_t *)&g_dfu_ctx.rd_buf[0xFFC];

	main_sub_23003ebc(sum);
	main_sub_23003ebc(expected);
	__asm__("" : "+r"(sum));

	int ret;

	if (__builtin_expect_with_probability(expected != sum, 1, 0.55)) {
		main_sub_23003f5c("=CKF");
		ret = 1;
	} else {
		main_sub_23003f5c("=CKP");
		ret = 0;
	}
	return ret;
}

/* @mram 0x0E08CD24..0x0E08CEB0 cat=203 */
__noinline void dfu_cmd_write(uint8_t cmd, const uint8_t *payload)
{
	switch (cmd) {
	case 0x10U: /* Unlock DFU ("ASUSHIDFWU") */
		if (payload[0] == 'A' && payload[1] == 'S' &&
		    payload[2] == 'U' && payload[3] == 'S' &&
		    payload[4] == 'H' && payload[5] == 'I' &&
		    payload[6] == 'D' && payload[7] == 'F' &&
		    payload[8] == 'W' && payload[9] == 'U') {
			if ((int8_t)g_dfu_ctx.status_flags >= 0) {
				DFU_STATUS.unlocked = 1;
			}
			g_dfu_ctx.op_cmd = 0U;
		}
		break;

	case 0x11U: /* Commit & Trigger SUIT Update */
		if ((int8_t)g_dfu_ctx.status_flags < 0) {
			DFU_STATUS.unlocked = 0;
		}
		g_dfu_suit_region.mem =
			suit_plat_mem_nvm_ptr_get(P723_MRAM_DFU_LOCAL_OFF);
		g_dfu_suit_region.size = P723_MRAM_DFU_SUIT_LEN;
		{
			suit_ssf_err_t err = suit_trigger_update(&g_dfu_suit_region, 1U);

			if (err != 0) {
				main_sub_23003ebc((uint32_t)err);
				main_sub_23003f5c("= Suit Fail");
			}
		}
		break;

	case 0x1FU: /* Trigger Erase (0x01), Program (0x51), or Read (0x05) */
		if (g_dfu_ctx.op_cmd != 0U) {
			break;
		}
		switch (payload[0]) {
		case 0x01U:
			if ((int8_t)g_dfu_ctx.status_flags >= 0) {
				g_dfu_ctx.err_code = 2U;
				break;
			}
			if ((g_dfu_ctx.addr - P723_MRAM_DFU_BASE) >= P723_MRAM_DFU_SIZE) {
				g_dfu_ctx.err_code = 1U;
				break;
			}
			g_dfu_ctx.op_cmd = 0x01U;
			g_dfu_ctx.err_code = 0U;
			g_dfu_mailbox.pending_op = 1U;
			break;

		case 0x51U:
			if ((int8_t)g_dfu_ctx.status_flags >= 0) {
				g_dfu_ctx.err_code = 2U;
				break;
			}
			if ((g_dfu_ctx.addr - P723_MRAM_DFU_BASE) >= P723_MRAM_DFU_SIZE) {
				g_dfu_ctx.err_code = 1U;
				break;
			}
			if ((uint16_t)(g_dfu_ctx.op_len - 1U) >= 0x1000U) {
				g_dfu_ctx.err_code = 3U;
				break;
			}
			g_dfu_ctx.op_cmd = 0x51U;
			g_dfu_ctx.err_code = 0U;
			g_dfu_mailbox.pending_op = 1U;
			break;

		case 0x05U:
			if ((g_dfu_ctx.addr - P723_MRAM_DFU_BASE) >= P723_MRAM_DFU_SIZE) {
				g_dfu_ctx.err_code = 1U;
				break;
			}
			if ((uint16_t)(g_dfu_ctx.op_len - 1U) >= 0x1000U) {
				g_dfu_ctx.err_code = 3U;
				break;
			}
			g_dfu_ctx.op_cmd = 0x05U;
			g_dfu_ctx.err_code = 0U;
			g_dfu_mailbox.pending_op = 1U;
			break;

		default:
			break;
		}
		break;

	case 0x20U: /* Set target MRAM offset */
	{
		uint32_t off;

		memcpy(&off, payload, sizeof(off));
		g_dfu_ctx.addr = P723_MRAM_DFU_BASE + off;
		break;
	}

	case 0x21U: /* Set operation length */
	{
		uint16_t len;

		memcpy(&len, payload, sizeof(len));
		g_dfu_ctx.op_len = len;
		break;
	}

	case 0x22U: /* Write up to 60 bytes into 4KB staging write buffer */
	{
		uint32_t n = payload[0];
		uint16_t off;

		memcpy(&off, &payload[1], sizeof(off));
		if (n >= 0x3CU) {
			n = 0x3CU;
		}
		int32_t max_off = 0x1000 - (int32_t)n;
		int32_t dst_off = ((int32_t)off <= max_off) ? (int32_t)off : max_off;

		memcpy(&g_dfu_ctx.wr_buf[dst_off], &payload[3], n);
		break;
	}

	case 0x7FU:
		g_dfu_ctx.dbg_param = payload[0];
		break;

	default:
		break;
	}
}

/* @mram 0x0E08CEB0..0x0E08CF5C cat=203 */
__noinline void dfu_cmd_read(uint8_t cmd)
{
	memset(g_dfu_rsp_buf, 0, sizeof(g_dfu_rsp_buf));
	g_dfu_rsp_buf[0] = cmd;

	switch (cmd) {
	case 0x02U: /* DFU protocol version */
		g_dfu_rsp_buf[1] = 1U;
		g_dfu_rsp_buf[3] = 1U;
		break;
	case 0x0AU: /* Device ID / capability */
		g_dfu_rsp_buf[2] = 0xD0U;
		break;
	case 0x0EU: /* Verify staging checksum */
		if (dfu_verify_checksum(P723_MRAM_DFU_SIZE) == 0) {
			g_dfu_rsp_buf[1] = 0xFAU;
		} else {
			g_dfu_rsp_buf[1] = 0xFEU;
		}
		break;
	case 0x0FU: /* Status & last error code */
		g_dfu_rsp_buf[1] = g_dfu_ctx.status_flags;
		g_dfu_rsp_buf[2] = g_dfu_ctx.err_code;
		break;
	case 0x2AU: /* Readback data chunk */
		memcpy(&g_dfu_rsp_buf[1], g_dfu_ctx.rd_buf, g_dfu_ctx.op_len);
		break;
	case 0x7BU: /* In-bootloader query */
		g_dfu_rsp_buf[1] = 1U;
		break;
	default:
		break;
	}

	g_dfu_rsp_pending = 1U;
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
__noinline static void dfu_process_pending_op(void)
{
	switch (g_dfu_ctx.op_cmd) {
	case 0x01U:
		DFU_STATUS_NV.busy_wr = 1U;
		dfu_op_erase_page();
		DFU_STATUS_NV.busy_wr = 0U;
		g_dfu_ctx.op_cmd = 0U;
		break;

	case 0x51U:
		DFU_STATUS_NV.busy_wr = 1U;
		dfu_op_prog_page();
		DFU_STATUS_NV.busy_wr = 0U;
		g_dfu_ctx.op_cmd = 0U;
		break;

	case 0x05U:
		DFU_STATUS_NV.busy_rd = 1U;
		dfu_op_read_page();
		DFU_STATUS_NV.busy_rd = 0U;
		g_dfu_ctx.op_cmd = 0U;
		break;

	default:
		break;
	}
}
