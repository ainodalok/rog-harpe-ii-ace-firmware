/*
 * P723 (ASUS ROG Harpe II Ace, nRF54H20 cpurad)
 * DFU-Mode 3-Interface USB HID Layer (#186..#198, 0x0E08C88C..0x0E08C9D8)
 */

#include <errno.h>
#include <string.h>
#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/usb/class/usbd_hid.h>
#include <zephyr/usb/class/usb_hid.h>
#include "p723_unified.h"

extern void dfu_cmd_write(uint8_t cmd, const uint8_t *payload, uint16_t payload_len);
extern void dfu_cmd_read(uint8_t cmd);

/* Forward order under -fno-toplevel-reorder -> 0x23013000..0x23013060, 0x2301A514..0x2301A520 */
static uint8_t __aligned(32) g_dfu_hid1_buf[32];   /* 0x23013000 */
static uint8_t __aligned(32) g_dfu_hid0_buf[64];   /* 0x23013020 */
static const struct device  *g_dfu_hid0_dev;       /* 0x2301A514 */
static const struct device  *g_dfu_hid2_dev;       /* 0x2301A518 */
static const struct device  *g_dfu_hid1_dev;       /* 0x2301A51C */

/* ============================================================================
 * DFU HID Interface Callbacks (#186..#195, 0x0E08C88C..0x0E08C8CC)
 * ========================================================================== */

/* @mram 0x0E08C88C..0x0E08C890 cat=186 */
static int dfu_hid1_get_report(const struct device *dev, const uint8_t type,
			       const uint8_t id, const uint16_t len, uint8_t *const buf)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(type);
	ARG_UNUSED(id);
	ARG_UNUSED(len);
	ARG_UNUSED(buf);
	return 0;
}

/* @mram 0x0E08C890..0x0E08C894 cat=187 */
static void dfu_hid1_set_idle(const struct device *dev, const uint8_t id,
			      const uint32_t duration)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(id);
	ARG_UNUSED(duration);
}

/* @mram 0x0E08C894..0x0E08C898 cat=188 */
static void dfu_hid1_set_protocol(const struct device *dev, const uint8_t proto)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(proto);
}

/* @mram 0x0E08C898..0x0E08C8B0 cat=188 */
static void dfu_hid0_output_report(const struct device *dev, const uint16_t len,
				   const uint8_t *const buf)
{
	ARG_UNUSED(dev);

	if (buf == NULL || len == 0U) {
		return;
	}

	if ((int8_t)buf[0] < 0) {
		dfu_cmd_read(buf[0] & 0x7FU);
	} else {
		dfu_cmd_write(buf[0], &buf[1], (uint16_t)(len - 1U));
	}
}

/* @mram 0x0E08C8B0..0x0E08C8B4 cat=189 */
static void dfu_hid2_set_idle(const struct device *dev, const uint8_t id,
			      const uint32_t duration)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(id);
	ARG_UNUSED(duration);
}

/* @mram 0x0E08C8B4..0x0E08C8B8 cat=190 */
static int dfu_hid0_get_report(const struct device *dev, const uint8_t type,
			       const uint8_t id, const uint16_t len, uint8_t *const buf)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(type);
	ARG_UNUSED(id);
	ARG_UNUSED(len);
	ARG_UNUSED(buf);
	return 0;
}

/* @mram 0x0E08C8B8..0x0E08C8BC cat=191 */
static int dfu_hid0_set_report(const struct device *dev, const uint8_t type,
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

/* @mram 0x0E08C8BC..0x0E08C8C0 cat=192 */
static int dfu_hid1_set_report(const struct device *dev, const uint8_t type,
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

/* @mram 0x0E08C8C0..0x0E08C8C4 cat=193 */
static int dfu_hid2_get_report(const struct device *dev, const uint8_t type,
			       const uint8_t id, const uint16_t len, uint8_t *const buf)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(type);
	ARG_UNUSED(id);
	ARG_UNUSED(len);
	ARG_UNUSED(buf);
	return 0;
}

/* @mram 0x0E08C8C4..0x0E08C8C8 cat=194 */
static int dfu_hid2_set_report(const struct device *dev, const uint8_t type,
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

/* @mram 0x0E08C8C8..0x0E08C8CC cat=195 */
static void dfu_hid0_set_idle(const struct device *dev, const uint8_t id,
			      const uint32_t duration)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(id);
	ARG_UNUSED(duration);
}

static const struct hid_device_ops g_dfu_hid0_ops = {
	.get_report = dfu_hid0_get_report,
	.set_report = dfu_hid0_set_report,
	.set_idle = dfu_hid0_set_idle,
	.output_report = dfu_hid0_output_report,
};

static const struct hid_device_ops g_dfu_hid2_ops = {
	.get_report = dfu_hid2_get_report,
	.set_report = dfu_hid2_set_report,
	.set_idle = dfu_hid2_set_idle,
};

static const struct hid_device_ops g_dfu_hid1_ops = {
	.get_report = dfu_hid1_get_report,
	.set_report = dfu_hid1_set_report,
	.set_idle = dfu_hid1_set_idle,
	.set_protocol = dfu_hid1_set_protocol,
};

/* DFU HID Report Descriptors (forward order -> 0x0E0B33E0, 0x0E0B3404, 0x0E0B3428) */
static const uint8_t dfu_hid2_rdesc[0x22] = {
	0x06, 0x00, 0xFF, 0x09, 0x01, 0xA1, 0x01, 0x09,
	0x02, 0x75, 0x08, 0x95, 0x40, 0x15, 0x00, 0x26,
	0xFF, 0x00, 0x81, 0x02, 0x09, 0x03, 0x75, 0x08,
	0x95, 0x40, 0x15, 0x00, 0x26, 0xFF, 0x00, 0x91,
	0x02, 0xC0,
};

static const uint8_t dfu_hid0_rdesc[0x22] = {
	0x06, 0x01, 0xFF, 0x09, 0x01, 0xA1, 0x01, 0x09,
	0x02, 0x75, 0x08, 0x95, 0x40, 0x15, 0x00, 0x26,
	0xFF, 0x00, 0x81, 0x02, 0x09, 0x03, 0x75, 0x08,
	0x95, 0x40, 0x15, 0x00, 0x26, 0xFF, 0x00, 0x91,
	0x02, 0xC0,
};

static const uint8_t dfu_hid1_rdesc[0x34] = {
	0x05, 0x01, 0x09, 0x02, 0xA1, 0x01, 0x09, 0x01,
	0xA1, 0x00, 0x05, 0x09, 0x19, 0x01, 0x29, 0x05,
	0x15, 0x00, 0x25, 0x01, 0x75, 0x01, 0x95, 0x05,
	0x81, 0x02, 0x75, 0x01, 0x95, 0x03, 0x81, 0x01,
	0x05, 0x01, 0x09, 0x30, 0x09, 0x31, 0x09, 0x38,
	0x15, 0x81, 0x25, 0x7F, 0x75, 0x08, 0x95, 0x03,
	0x81, 0x06, 0xC0, 0xC0,
};

/* ============================================================================
 * DFU USB TX, Init, Timer & Main DFU Thread (#196..#202, 0x0E08C8CC..0x0E08CC1C)
 * ========================================================================== */

/* @mram 0x0E08C8CC..0x0E08C914 cat=196 */
__noinline int dfu_hid0_send_report(const uint8_t *buf, uint32_t len)
{
	if (buf == NULL || len == 0U || g_dfu_hid0_dev == NULL) {
		return -EINVAL;
	}
	uint32_t n = (len > sizeof(g_dfu_hid0_buf)) ? sizeof(g_dfu_hid0_buf) : len;

	memset(g_dfu_hid0_buf, 0, sizeof(g_dfu_hid0_buf));
	memcpy(g_dfu_hid0_buf, buf, n);
	return hid_int_ep_write(g_dfu_hid0_dev, g_dfu_hid0_buf, n, NULL);
}

/* @mram 0x0E08C914..0x0E08C950 cat=197 */
__noinline int dfu_hid1_send_report(const uint8_t *buf, uint32_t len)
{
	if (buf == NULL || len == 0U || g_dfu_hid1_dev == NULL) {
		return -EINVAL;
	}
	uint32_t n = (len > 11U) ? 11U : len;

	memset(g_dfu_hid1_buf, 0, sizeof(g_dfu_hid1_buf));
	memcpy(g_dfu_hid1_buf, buf, n);
	return hid_int_ep_write(g_dfu_hid1_dev, g_dfu_hid1_buf, n, NULL);
}

/* @mram 0x0E08C950..0x0E08C9D8 cat=198 */
void dfu_usb_init(void)
{
	g_dfu_hid0_dev = DEVICE_DT_GET(DT_NODELABEL(hid_dev_0));
	hid_device_register(g_dfu_hid0_dev, dfu_hid0_rdesc,
			    sizeof(dfu_hid0_rdesc), &g_dfu_hid0_ops);
	usb_hid_init(g_dfu_hid0_dev);

	g_dfu_hid1_dev = DEVICE_DT_GET(DT_NODELABEL(hid_dev_1));
	hid_device_register(g_dfu_hid1_dev, dfu_hid1_rdesc,
			    sizeof(dfu_hid1_rdesc), &g_dfu_hid1_ops);
	usb_hid_init(g_dfu_hid1_dev);

	g_dfu_hid2_dev = DEVICE_DT_GET(DT_NODELABEL(hid_dev_2));
	hid_device_register(g_dfu_hid2_dev, dfu_hid2_rdesc,
			    sizeof(dfu_hid2_rdesc), &g_dfu_hid2_ops);
	usb_hid_init(g_dfu_hid2_dev);

	usb_set_pid(0x1C6AU);
	usbhs_stack_init();
	usb_usbd_enable();
}

