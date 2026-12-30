/*
 * P723 (ASUS ROG Harpe II Ace, nRF54H20 cpurad)
 * USBHS Device Stack (usbd_next) & 3-Interface Normal HID Layer
 *
 * Covers 29 MRAM catalog entries (#114..#142, 0x0E08AEC8..0x0E08B47C).
 */

#include <string.h>
#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/sys/iterable_sections.h>
#include <zephyr/usb/usbd.h>
#include <zephyr/usb/class/usbd_hid.h>
#include <zephyr/usb/class/usb_hid.h>
#include <zephyr/drivers/usb/udc.h>
#include "p723_unified.h"

/* ============================================================================
 * USB Device Context & Descriptors (VID 0x0B05, Normal PID 0x1C69, bcd 0x0817)
 * Compiled with default -O2 (LIFO order -> exact orig .data 0x2300F9E8..0x2300FB58,
 * .bss 0x23012F80..0x23013000 & 0x23018C2C..0x23018C44, .rodata 0x0E0B2CFC..0x0E0B2E6E).
 * ========================================================================== */
static struct usb_device_descriptor fs_desc_usbd;
static struct usb_device_descriptor hs_desc_usbd;
static uint32_t g_usb_speed_val = 8U;                /* 0x2300FB2C */
static uint32_t g_usb_bus_state = 2U;                /* 0x2300FB28 */
static uint16_t langid_p723_lang;
static struct usbd_desc_node p723_lang;
static struct usbd_desc_node p723_mfr;
static struct usbd_desc_node p723_product;
static struct usbd_desc_node p723_sn;
static struct usbd_config_node p723_hs_cfg;
static struct usbd_config_node p723_fs_cfg;
static struct usb_cfg_descriptor cfg_desc_p723_hs_cfg;
static struct usb_cfg_descriptor cfg_desc_p723_fs_cfg;
static struct usbd_desc_node p723_hs_cfg_desc;
static uint8_t ascii_p723_hs_cfg_desc[USB_BSTRING_LENGTH("HS Configuration")];
static struct usbd_desc_node p723_fs_cfg_desc;
static uint8_t ascii_p723_fs_cfg_desc[USB_BSTRING_LENGTH("FS Configuration")];
static uint8_t ascii_p723_product[USB_BSTRING_LENGTH("ROG HARPE II ACE")];
static uint8_t ascii_p723_mfr[USB_BSTRING_LENGTH("ASUSTeK")];

static struct usb_device_descriptor fs_desc_usbd = {
	.bLength = sizeof(struct usb_device_descriptor),
	.bDescriptorType = USB_DESC_DEVICE,
	.bcdUSB = sys_cpu_to_le16(USB_SRN_2_0),
	.bDeviceClass = USB_BCC_MISCELLANEOUS,
	.bDeviceSubClass = 2,
	.bDeviceProtocol = 1,
	.bMaxPacketSize0 = 64,
	.idVendor = 0x0B05U,
	.idProduct = 0x1C69U,
	.bcdDevice = sys_cpu_to_le16(USB_BCD_DRN),
	.iManufacturer = 0,
	.iProduct = 0,
	.iSerialNumber = 0,
	.bNumConfigurations = 0,
};

static struct usb_device_descriptor hs_desc_usbd = {
	.bLength = sizeof(struct usb_device_descriptor),
	.bDescriptorType = USB_DESC_DEVICE,
	.bcdUSB = sys_cpu_to_le16(USB_SRN_2_0),
	.bDeviceClass = USB_BCC_MISCELLANEOUS,
	.bDeviceSubClass = 2,
	.bDeviceProtocol = 1,
	.bMaxPacketSize0 = 64,
	.idVendor = 0x0B05U,
	.idProduct = 0x1C69U,
	.bcdDevice = sys_cpu_to_le16(USB_BCD_DRN),
	.iManufacturer = 0,
	.iProduct = 0,
	.iSerialNumber = 0,
	.bNumConfigurations = 0,
};

static uint16_t langid_p723_lang = sys_cpu_to_le16(0x0409); /* 0x230109D6 */
static struct usbd_desc_node p723_lang = {           /* 0x2300FB10 */
	.str = { .idx = 0, .utype = USBD_DUT_STRING_LANG },
	.ptr = &langid_p723_lang,
	.bLength = sizeof(struct usb_string_descriptor),
	.bDescriptorType = USB_DESC_STRING,
};

static struct usbd_desc_node p723_mfr = {            /* 0x2300FAF8 */
	.str = { .utype = USBD_DUT_STRING_MANUFACTURER, .ascii7 = true },
	.ptr = &ascii_p723_mfr,
	.bLength = USB_STRING_DESCRIPTOR_LENGTH("ASUSTeK"),
	.bDescriptorType = USB_DESC_STRING,
};

static struct usbd_desc_node p723_product = {        /* 0x2300FAE0 */
	.str = { .utype = USBD_DUT_STRING_PRODUCT, .ascii7 = true },
	.ptr = &ascii_p723_product,
	.bLength = USB_STRING_DESCRIPTOR_LENGTH("ROG HARPE II ACE"),
	.bDescriptorType = USB_DESC_STRING,
};

static struct usbd_desc_node p723_sn = {             /* 0x2300FAC8 */
	.str = { .utype = USBD_DUT_STRING_SERIAL_NUMBER, .ascii7 = true, .use_hwinfo = true },
	.bDescriptorType = USB_DESC_STRING,
};

static struct usbd_config_node p723_hs_cfg = {       /* 0x2300FAB4 */
	.desc = &cfg_desc_p723_hs_cfg,
	.str_desc_nd = &p723_hs_cfg_desc,
};

static struct usbd_config_node p723_fs_cfg = {       /* 0x2300FAA0 */
	.desc = &cfg_desc_p723_fs_cfg,
	.str_desc_nd = &p723_fs_cfg_desc,
};

static struct usb_cfg_descriptor cfg_desc_p723_hs_cfg = { /* 0x2300FA94 */
	.bLength = sizeof(struct usb_cfg_descriptor),
	.bDescriptorType = USB_DESC_CONFIGURATION,
	.wTotalLength = 0,
	.bNumInterfaces = 0,
	.bConfigurationValue = 1,
	.iConfiguration = 0,
	.bmAttributes = USB_SCD_RESERVED | USB_SCD_REMOTE_WAKEUP,
	.bMaxPower = 250U,
};

static struct usb_cfg_descriptor cfg_desc_p723_fs_cfg = { /* 0x2300FA88 */
	.bLength = sizeof(struct usb_cfg_descriptor),
	.bDescriptorType = USB_DESC_CONFIGURATION,
	.wTotalLength = 0,
	.bNumInterfaces = 0,
	.bConfigurationValue = 1,
	.iConfiguration = 0,
	.bmAttributes = USB_SCD_RESERVED | USB_SCD_REMOTE_WAKEUP,
	.bMaxPower = 250U,
};

static struct usbd_desc_node p723_hs_cfg_desc = {    /* 0x2300FA70 */
	.str = { .utype = USBD_DUT_STRING_CONFIG, .ascii7 = true },
	.ptr = &ascii_p723_hs_cfg_desc,
	.bLength = USB_STRING_DESCRIPTOR_LENGTH("HS Configuration"),
	.bDescriptorType = USB_DESC_STRING,
};
static uint8_t ascii_p723_hs_cfg_desc[USB_BSTRING_LENGTH("HS Configuration")] = "HS Configuration"; /* 0x2300FA50 */

static struct usbd_desc_node p723_fs_cfg_desc = {    /* 0x2300FA38 */
	.str = { .utype = USBD_DUT_STRING_CONFIG, .ascii7 = true },
	.ptr = &ascii_p723_fs_cfg_desc,
	.bLength = USB_STRING_DESCRIPTOR_LENGTH("FS Configuration"),
	.bDescriptorType = USB_DESC_STRING,
};
static uint8_t ascii_p723_fs_cfg_desc[USB_BSTRING_LENGTH("FS Configuration")] = "FS Configuration"; /* 0x2300FA18 */

static uint8_t ascii_p723_product[USB_BSTRING_LENGTH("ROG HARPE II ACE")] = "ROG HARPE II ACE";     /* 0x2300F9F8 */
static uint8_t ascii_p723_mfr[USB_BSTRING_LENGTH("ASUSTeK")] = "ASUSTeK";                           /* 0x2300F9E8 */

uint8_t                    g_usb_hid1_protocol = 1U; /* 0x230109E3 */
uint8_t                    g_usb_normal_mode;        /* 0x2301D8B8 */
volatile uint32_t __attribute__((weak)) g_usb_sof_cnt;
static volatile bool       g_usb_reset_seen;
static volatile bool       g_usb_configured_seen;
static volatile bool       g_usb_probing;
static bool                g_hid_devs_registered;

/* .bss LIFO reverse order -> 0x23012F80..0x23013000 & 0x23018C2C..0x23018C44 */
static uint8_t __aligned(32) g_hid0_tx_buf[64];      /* 0x23012FC0 */
static uint8_t __aligned(32) g_hid1_tx_buf[32];      /* 0x23012FA0 */
static uint8_t __aligned(32) g_hid2_tx_buf[32];      /* 0x23012F80 */

static const struct device *g_hid0_dev;              /* 0x23018C40 */
static const struct device *g_hid1_dev;              /* 0x23018C3C */
static const struct device *g_hid2_dev;              /* 0x23018C38 */
static atomic_t            g_hid0_in_ready;          /* 0x23018C34 */
static atomic_t            g_hid1_in_ready;          /* 0x23018C30 */
static atomic_t            g_hid2_in_ready;          /* 0x23018C2C */

/* Normal-mode HID report descriptors (LIFO reverse -> 0x0E0B2D70, 0x0E0B2DF8, 0x0E0B2E4C) */
static const uint8_t hid0_vendor_rdesc[0x22] = {
	0x06, 0x01, 0xFF, 0x09, 0x01, 0xA1, 0x01, 0x09,
	0x02, 0x75, 0x08, 0x95, 0x40, 0x15, 0x00, 0x26,
	0xFF, 0x00, 0x81, 0x02, 0x09, 0x03, 0x75, 0x08,
	0x95, 0x40, 0x15, 0x00, 0x26, 0xFF, 0x00, 0x91,
	0x02, 0xC0,
};

static const uint8_t hid1_mouse_rdesc[0x52] = {
	0x05, 0x01, 0x09, 0x02, 0xA1, 0x01, 0x09, 0x01,
	0xA1, 0x00, 0x05, 0x01, 0x09, 0x30, 0x09, 0x31,
	0x16, 0x00, 0x80, 0x26, 0xFF, 0x7F, 0x75, 0x10,
	0x95, 0x02, 0x81, 0x06, 0x05, 0x09, 0x19, 0x01,
	0x29, 0x05, 0x15, 0x00, 0x25, 0x01, 0x75, 0x01,
	0x95, 0x05, 0x81, 0x02, 0x75, 0x01, 0x95, 0x03,
	0x81, 0x01, 0x05, 0x01, 0x09, 0x38, 0x15, 0x81,
	0x25, 0x7F, 0x75, 0x08, 0x95, 0x01, 0x81, 0x06,
	0x06, 0x00, 0xFF, 0x09, 0xF1, 0x75, 0x08, 0x95,
	0x05, 0x15, 0x00, 0x26, 0xFF, 0x00, 0x81, 0x00,
	0xC0, 0xC0,
};

static const uint8_t hid2_kbd_media_rdesc[0x88] = {
	0x05, 0x0C, 0x09, 0x01, 0xA1, 0x01, 0x85, 0x01,
	0x05, 0x0C, 0x75, 0x01, 0x95, 0x07, 0x15, 0x00,
	0x25, 0x01, 0x09, 0xCD, 0x09, 0xB7, 0x09, 0xB6,
	0x09, 0xB5, 0x09, 0xE2, 0x09, 0xEA, 0x09, 0xE9,
	0x81, 0x02, 0x75, 0x01, 0x95, 0x01, 0x81, 0x01,
	0xC0, 0x05, 0x01, 0x09, 0x80, 0xA1, 0x01, 0x85,
	0x02, 0x75, 0x01, 0x95, 0x03, 0x15, 0x00, 0x25,
	0x01, 0x09, 0x81, 0x09, 0x82, 0x09, 0x83, 0x81,
	0x02, 0x75, 0x05, 0x95, 0x01, 0x81, 0x01, 0xC0,
	0x06, 0xC1, 0xFF, 0x09, 0x01, 0xA1, 0x01, 0x85,
	0x03, 0x09, 0x02, 0x75, 0x08, 0x95, 0x14, 0x15,
	0x00, 0x26, 0xFF, 0x00, 0x81, 0x00, 0xC0, 0x05,
	0x01, 0x09, 0x06, 0xA1, 0x01, 0x85, 0x04, 0x75,
	0x01, 0x95, 0x08, 0x15, 0x00, 0x25, 0x01, 0x05,
	0x07, 0x19, 0xE0, 0x29, 0xE7, 0x81, 0x02, 0x75,
	0x01, 0x95, 0x98, 0x15, 0x00, 0x25, 0x01, 0x05,
	0x07, 0x19, 0x00, 0x29, 0x91, 0x81, 0x02, 0xC0,
};

/* Placed between hid2_kbd_media_rdesc and g_hid1_ops so LIFO puts "usbd" @ 0x0E0B2D68 */
static STRUCT_SECTION_ITERABLE(usbd_context, usbd) = {
	.name = "usbd",
	.dev = DEVICE_DT_GET(DT_NODELABEL(zephyr_udc0)),
	.fs_desc = &fs_desc_usbd,
	.hs_desc = &hs_desc_usbd,
};

/* ============================================================================
 * HID Interface Callbacks (#114..#128, 0x0E08AEC8..0x0E08AF80)
 * ========================================================================== */

/* @mram 0x0E08AEC8..0x0E08AECC cat=114 */
static int hid1_get_report_cb(const struct device *dev, const uint8_t type,
			      const uint8_t id, const uint16_t len, uint8_t *const buf)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(type);
	ARG_UNUSED(id);
	ARG_UNUSED(len);
	ARG_UNUSED(buf);
	return 0;
}

/* @mram 0x0E08AECC..0x0E08AED0 cat=115 */
static void hid1_set_idle_cb(const struct device *dev, const uint8_t id,
			     const uint32_t duration)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(id);
	ARG_UNUSED(duration);
}

/* @mram 0x0E08AED0..0x0E08AEDC cat=116 */
static void hid1_set_protocol_cb(const struct device *dev, const uint8_t proto)
{
	ARG_UNUSED(dev);
	g_usb_hid1_protocol = proto;
}

/* @mram 0x0E08AEDC..0x0E08AEF4 cat=117 */
static void hid2_input_done_cb(const struct device *dev)
{
	ARG_UNUSED(dev);
	atomic_set_bit(&g_hid2_in_ready, 0);
}

/* @mram 0x0E08AEF4..0x0E08AF0C cat=118 */
static void hid1_input_done_cb(const struct device *dev)
{
	ARG_UNUSED(dev);
	atomic_set_bit(&g_hid1_in_ready, 0);
}

/* @mram 0x0E08AF0C..0x0E08AF24 cat=119 */
static void hid0_input_done_cb(const struct device *dev)
{
	ARG_UNUSED(dev);
	atomic_set_bit(&g_hid0_in_ready, 0);
}

/* @mram 0x0E08AF24..0x0E08AF30 cat=120 */
static void hid1_sof_cb(const struct device *dev)
{
	ARG_UNUSED(dev);
	g_usb_sof_cnt++;
	buttons_wheel_sub_23005b24(g_usb_speed_val);
}

/* @mram 0x0E08AF30..0x0E08AF64 cat=121 */
static void usb_msg_cb(struct usbd_context *const ctx, const struct usbd_msg *const msg)
{
	switch (msg->type) {
	case USBD_MSG_SUSPEND:
		g_usb_bus_state = (uint32_t)msg->type;
		if (!g_usb_probing && ((g_conn_mode & P723_CONN_USB) != 0U)) {
			pm_notify_suspend(4U);
		}
		break;
	case USBD_MSG_RESUME:
		g_usb_bus_state = (uint32_t)msg->type;
		if (!g_usb_probing && ((g_conn_mode & P723_CONN_USB) != 0U)) {
			pm_notify_resume(4U);
		}
		break;
	case USBD_MSG_RESET: {
		bool was_suspended = (g_usb_bus_state == (uint32_t)USBD_MSG_SUSPEND);

		g_usb_reset_seen = true;
		g_usb_speed_val = (usbd_bus_speed(ctx) == USBD_SPEED_HS) ? 1U : 8U;
		g_usb_hid1_protocol = 1U;
		g_usb_bus_state = (uint32_t)USBD_MSG_RESUME;
		atomic_set_bit(&g_hid0_in_ready, 0);
		atomic_set_bit(&g_hid1_in_ready, 0);
		atomic_set_bit(&g_hid2_in_ready, 0);
		if (was_suspended && !g_usb_probing && ((g_conn_mode & P723_CONN_USB) != 0U)) {
			pm_notify_resume(4U);
		}
		break;
	}
	case USBD_MSG_CONFIGURATION:
		g_usb_configured_seen = true;
		g_usb_speed_val = (usbd_bus_speed(ctx) == USBD_SPEED_HS) ? 1U : 8U;
		break;
	default:
		break;
	}
}

/* @mram 0x0E08AF64..0x0E08AF68 cat=122 */
static void hid2_set_idle_cb(const struct device *dev, const uint8_t id,
			     const uint32_t duration)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(id);
	ARG_UNUSED(duration);
}

/* @mram 0x0E08AF70..0x0E08AF74 cat=125 */
static int hid1_set_report_cb(const struct device *dev, const uint8_t type,
			      const uint8_t id, const uint16_t len,
			      const uint8_t *const buf)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(type);
	ARG_UNUSED(id);
	ARG_UNUSED(len);
	ARG_UNUSED(buf);
	return 0;
}

/* @mram 0x0E08AF74..0x0E08AF78 cat=126 */
static int hid0_get_report_cb(const struct device *dev, const uint8_t type,
			      const uint8_t id, const uint16_t len, uint8_t *const buf)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(type);
	ARG_UNUSED(id);
	ARG_UNUSED(len);
	ARG_UNUSED(buf);
	return 0;
}

/* @mram 0x0E08AF78..0x0E08AF7C cat=127 */
static int hid0_set_report_cb(const struct device *dev, const uint8_t type,
			      const uint8_t id, const uint16_t len,
			      const uint8_t *const buf)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(type);
	ARG_UNUSED(id);
	ARG_UNUSED(len);
	ARG_UNUSED(buf);
	return 0;
}

/* @mram 0x0E08AF68..0x0E08AF6C cat=123 */
static int hid2_get_report_cb(const struct device *dev, const uint8_t type,
			      const uint8_t id, const uint16_t len, uint8_t *const buf)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(type);
	ARG_UNUSED(id);
	ARG_UNUSED(len);
	ARG_UNUSED(buf);
	return 0;
}

/* @mram 0x0E08AF6C..0x0E08AF70 cat=124 */
static int hid2_set_report_cb(const struct device *dev, const uint8_t type,
			      const uint8_t id, const uint16_t len,
			      const uint8_t *const buf)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(type);
	ARG_UNUSED(id);
	ARG_UNUSED(len);
	ARG_UNUSED(buf);
	return 0;
}

/* @mram 0x0E08AF7C..0x0E08AF80 cat=128 */
static void hid0_set_idle_cb(const struct device *dev, const uint8_t id,
			     const uint32_t duration)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(id);
	ARG_UNUSED(duration);
}

/* ============================================================================
 * HID Report TX Helpers (#129..#132, 0x0E08AF80..0x0E08B148)
 * ========================================================================== */

/* @mram 0x0E08AF80..0x0E08B018 cat=129 */
int usb_hid0_send_vendor(const uint8_t *data, uint32_t len)
{
	if (data == NULL || len == 0U) {
		return 2;
	}
	if (g_usb_bus_state != (uint32_t)USBD_MSG_RESUME) {
		return 2;
	}
	if (g_usb_ready_flag == 1U) {
		if (usbd.ch9_data.state == USBD_STATE_CONFIGURED) {
			if (!atomic_test_and_clear_bit(&g_hid0_in_ready, 0)) {
				return 2;
			}

			uint32_t copy_len = MIN(len, sizeof(g_hid0_tx_buf));

			memcpy(g_hid0_tx_buf, data, copy_len);
			if (hid_int_ep_write(g_hid0_dev, g_hid0_tx_buf, copy_len, NULL) != 0) {
				atomic_set_bit(&g_hid0_in_ready, 0);
				return 2;
			}
			return 0;
		}
	}
	return 2;
}

/* @mram 0x0E08B018..0x0E08B0B8 cat=130,131 */
int usb_hid1_send_mouse(const uint8_t *data, uint32_t len)
{
	if (data == NULL || len == 0U) {
		return 2;
	}
	if (g_usb_bus_state != (uint32_t)USBD_MSG_RESUME) {
		return 2;
	}

	int64_t t0 = k_uptime_ticks();

	if (g_usb_ready_flag == 1U) {
		if (usbd.ch9_data.state == USBD_STATE_CONFIGURED) {
			int64_t deadline = t0 + 35;

			while (!atomic_test_and_clear_bit(&g_hid1_in_ready, 0)) {
				if (k_uptime_ticks() >= deadline) {
					return 2;
				}
			}

			uint32_t copy_len = MIN(len, sizeof(g_hid1_tx_buf));

			memcpy(g_hid1_tx_buf, data, copy_len);
			if (hid_int_ep_write(g_hid1_dev, g_hid1_tx_buf, copy_len, NULL) != 0) {
				atomic_set_bit(&g_hid1_in_ready, 0);
				return 2;
			}
			return 0;
		}
	}
	return 2;
}

/* @mram 0x0E08B0B8..0x0E08B148 cat=132 */
int usb_hid2_send_kbd(const uint8_t *data, uint32_t len)
{
	if (data == NULL || len == 0U) {
		return 2;
	}
	if (g_usb_bus_state != (uint32_t)USBD_MSG_RESUME) {
		return 2;
	}
	if (g_usb_ready_flag == 1U) {
		if (usbd.ch9_data.state == USBD_STATE_CONFIGURED) {
			if (!atomic_test_and_clear_bit(&g_hid2_in_ready, 0)) {
				return 2;
			}

			uint32_t copy_len = MIN(len, sizeof(g_hid2_tx_buf));

			memcpy(g_hid2_tx_buf, data, copy_len);
			if (hid_int_ep_write(g_hid2_dev, g_hid2_tx_buf, copy_len, NULL) != 0) {
				atomic_set_bit(&g_hid2_in_ready, 0);
				return 2;
			}
			return 0;
		}
	}
	return 2;
}

/* ============================================================================
 * Bootloader Entry Trigger & HID0 OUT Dispatch (#133..#134, 0x0E08B148..0x0E08B1FC)
 * ========================================================================== */

/* @mram 0x0E08B148..0x0E08B19C cat=133 */
void usb_enter_bootloader(void)
{
	uint32_t buf[4] = { 0U, 0U, 0U, 0U };

	main_sub_23003f5c("enter bootloader");
	buf[0] = P723_MAGIC_BOOTLOADER;

	uint32_t rc = mram_raw_write(P723_MRAM_BOOT_MAGIC_ADDR, buf, 16U);

	if (rc != 0U) {
		main_sub_23003ebc(rc);
		main_sub_23003f5c("=WR MGC CODE F");
	}
	p723_mark_intentional_reboot();
	sys_reboot_cold();
}

/* @mram 0x0E08B19C..0x0E08B1FC cat=134 */
static void hid0_output_report_cb(const struct device *dev, const uint16_t len,
				  const uint8_t *const buf)
{
	ARG_UNUSED(dev);

	if (buf == NULL || len == 0U) {
		return;
	}

	if (buf[0] == 0x7BU) {
		if (len >= 7U &&
		    buf[1] == 0xAAU &&
		    buf[2] == 'A' && buf[3] == 'S' && buf[4] == 'U' && buf[5] == 'S' &&
		    buf[6] == 0xAAU) {
			usb_enter_bootloader();
		}

		uint32_t log_end = MIN((uint32_t)len, 8U);

		for (uint32_t i = 1U; i < log_end; i++) {
			main_sub_23003e84(buf[i]);
		}
		main_sub_23003f5c("=boot");
	} else {
		profiles_sub_23003854(buf, (uint32_t)len);
	}
}

/* HID ops in LIFO reverse order -> g_hid2_ops (0x0E0B2CFC), g_hid0_ops (0x0E0B2D20), g_hid1_ops (0x0E0B2D44) */
static const struct hid_device_ops g_hid1_ops = {
	.get_report = hid1_get_report_cb,
	.set_report = hid1_set_report_cb,
	.set_idle = hid1_set_idle_cb,
	.set_protocol = hid1_set_protocol_cb,
	.input_report_done = hid1_input_done_cb,
	.sof = hid1_sof_cb,
};

static const struct hid_device_ops g_hid0_ops = {
	.get_report = hid0_get_report_cb,
	.set_report = hid0_set_report_cb,
	.set_idle = hid0_set_idle_cb,
	.input_report_done = hid0_input_done_cb,
	.output_report = hid0_output_report_cb,
};

static const struct hid_device_ops g_hid2_ops = {
	.get_report = hid2_get_report_cb,
	.set_report = hid2_set_report_cb,
	.set_idle = hid2_set_idle_cb,
	.input_report_done = hid2_input_done_cb,
};

/* ============================================================================
 * USBHS Stack Init, Enable, Wakeup, PID & Shutdown (#135..#142, 0x0E08B1FC..0x0E08B47C)
 * ========================================================================== */

/* @mram 0x0E08B1FC..0x0E08B24C cat=135 */
void usb_usbd_enable(void)
{
	usbd_enable(&usbd);
	atomic_set_bit(&g_hid1_in_ready, 0);
	atomic_set_bit(&g_hid0_in_ready, 0);
	atomic_set_bit(&g_hid2_in_ready, 0);
}

static inline __attribute__((always_inline)) void p723_fix_code_triple(
	struct usbd_context *uds_ctx, const enum usbd_speed speed)
{
	usbd_device_set_code_triple(uds_ctx, speed, 0U, 0U, 0U);
}

static inline __attribute__((always_inline)) int p723_setup_hs(struct usbd_context *uds_ctx)
{
	int err;

	err = usbd_add_configuration(uds_ctx, USBD_SPEED_HS, &p723_hs_cfg);
	if (err) {
		return err;
	}
	STRUCT_SECTION_FOREACH_ALTERNATE(usbd_class_hs, usbd_class_node, c_nd) {
		if (c_nd->c_data->name[4] == '0') {
			uint8_t **descs = (uint8_t **)c_nd->c_data->api->get_desc(
				c_nd->c_data, USBD_SPEED_HS);

			if (g_usb_normal_mode != 0U) {
				descs[0][0x2D] = 4U; /* hs_out_ep.bInterval */
				descs[0][0x1F] = 4U; /* hs_in_ep.bInterval */
			}
		}
		err = usbd_register_class(uds_ctx, c_nd->c_data->name, USBD_SPEED_HS, 1U);
		if (err) {
			return err;
		}
	}
	p723_fix_code_triple(uds_ctx, USBD_SPEED_HS);
	return 0;
}

/* @mram 0x0E08B24C..0x0E08B38C cat=136 */
void usbhs_stack_init(void)
{
	wdt010_feed();
	hs_desc_usbd.bcdDevice = 0x0817U;

	usbd_can_detect_vbus(&usbd);
	usbd_msg_register_cb(&usbd, usb_msg_cb);
	usbd_add_descriptor(&usbd, &p723_lang);
	usbd_add_descriptor(&usbd, &p723_mfr);
	usbd_add_descriptor(&usbd, &p723_product);
	usbd_add_descriptor(&usbd, &p723_sn);

	if (usbd_caps_speed(&usbd) == USBD_SPEED_HS) {
		g_usb_speed_val = 1U;
		p723_setup_hs(&usbd);
	}

	if (usbd_add_configuration(&usbd, USBD_SPEED_FS, &p723_fs_cfg) == 0) {
		STRUCT_SECTION_FOREACH_ALTERNATE(usbd_class_fs, usbd_class_node, c_nd) {
			if (usbd_register_class(&usbd, c_nd->c_data->name,
						USBD_SPEED_FS, 1U) != 0) {
				goto done_fs;
			}
		}
		p723_fix_code_triple(&usbd, USBD_SPEED_FS);
	}
done_fs:

	usbd_init(&usbd);
	for (int i = 0; i < 30; i++) {
		wdt010_feed();
		k_msleep(10);
	}
	wdt010_feed();
}

/* @mram 0x0E08B38C..0x0E08B398 cat=137 */
int usb_remote_wakeup(void)
{
	return usbd_wakeup_request(&usbd);
}

/* @mram 0x0E08B398..0x0E08B3BC cat=138 */
bool usb_can_remote_wakeup(void)
{
	struct udc_device_caps caps = udc_caps(usbd.dev);

	if (!caps.rwup) {
		return false;
	}
	if (!usbd.status.rwup) {
		return false;
	}
	return usbd_is_suspended(&usbd);
}

/* @mram 0x0E08B3BC..0x0E08B444 cat=139 */
void usb_hid_normal_init(void)
{
	if (!g_hid_devs_registered) {
		g_hid0_dev = DEVICE_DT_GET(DT_NODELABEL(hid_dev_0));
		hid_device_register(g_hid0_dev, hid0_vendor_rdesc,
				    sizeof(hid0_vendor_rdesc), &g_hid0_ops);
		usb_hid_init(g_hid0_dev);

		g_hid1_dev = DEVICE_DT_GET(DT_NODELABEL(hid_dev_1));
		hid_device_register(g_hid1_dev, hid1_mouse_rdesc,
				    sizeof(hid1_mouse_rdesc), &g_hid1_ops);
		usb_hid_init(g_hid1_dev);

		g_hid2_dev = DEVICE_DT_GET(DT_NODELABEL(hid_dev_2));
		hid_device_register(g_hid2_dev, hid2_kbd_media_rdesc,
				    sizeof(hid2_kbd_media_rdesc), &g_hid2_ops);
		usb_hid_init(g_hid2_dev);
		g_hid_devs_registered = true;
	}

	g_usb_normal_mode = 1U;
	usbhs_stack_init();
}

bool usb_probe_host_present(uint32_t timeout_ms)
{
	g_usb_reset_seen = false;
	g_usb_configured_seen = false;
	g_usb_bus_state = (uint32_t)USBD_MSG_RESUME;
	g_usb_probing = true;

	usb_hid_normal_init();

	int err = usbd_enable(&usbd);

	wdt010_feed();
	if (err != 0) {
		usb_usbd_shutdown();
		g_usb_normal_mode = 0U;
		g_usb_probing = false;
		return false;
	}

	atomic_set_bit(&g_hid1_in_ready, 0);
	atomic_set_bit(&g_hid0_in_ready, 0);
	atomic_set_bit(&g_hid2_in_ready, 0);

	uint32_t elapsed_ms = 0U;
	uint32_t deadline_ms = timeout_ms;

	while (elapsed_ms < deadline_ms) {
		if (g_usb_configured_seen ||
		    usbd.ch9_data.state == USBD_STATE_CONFIGURED) {
			g_usb_probing = false;
			return true;
		}
		if (g_usb_reset_seen && deadline_ms < 1800U) {
			deadline_ms = 1800U;
		}
		if (((P723_GPIO2->IN >> 3) & 1UL) != 0UL) {
			break;
		}
		k_msleep(20);
		wdt010_feed();
		elapsed_ms += 20U;
	}

	if ((((P723_GPIO2->IN >> 3) & 1UL) == 0UL) &&
	    (g_usb_configured_seen ||
	     usbd.ch9_data.state == USBD_STATE_CONFIGURED)) {
		g_usb_probing = false;
		return true;
	}

	usb_usbd_shutdown();
	g_usb_normal_mode = 0U;
	g_usb_bus_state = (uint32_t)USBD_MSG_RESUME;
	g_usb_probing = false;
	return false;
}

/* @mram 0x0E08B444..0x0E08B458 cat=140 */
void usb_set_pid(uint16_t pid)
{
	fs_desc_usbd.idProduct = pid;
	hs_desc_usbd.idProduct = pid;
}

/* @mram 0x0E08B458..0x0E08B470 cat=141 */
void usb_usbd_shutdown(void)
{
	usbd_disable(&usbd);
	usbd_shutdown(&usbd);
}

/* @mram 0x0E08B470..0x0E08B47C cat=142 */
uint8_t usb_get_ch9_state(void)
{
	return (uint8_t)usbd.ch9_data.state;
}
