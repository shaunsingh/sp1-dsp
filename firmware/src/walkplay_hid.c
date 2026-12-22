/*
 * SPDX-License-Identifier: MIT
 *
 * Zephyr USB HID next-stack adapter for WalkPlay SchemeNo16 (Report ID 0x4B).
 * Exposes vendor collection usagePage=0xFF00, usage=0x01, 63-byte IN/OUT reports
 * (64 bytes on the USB wire including Report ID 0x4B).
 */
#include "walkplay_hid.h"

#include <errno.h>
#include <string.h>
#include <zephyr/device.h>
#include <zephyr/drivers/usb/udc.h>
#include <zephyr/usb/class/usbd_hid.h>

static const uint8_t wp_hid_report_desc[] = {
	0x06, 0x00, 0xFF,       /* Usage Page (Vendor Defined 0xFF00) */
	0x09, 0x01,             /* Usage (0x01) */
	0xA1, 0x01,             /* Collection (Application) */
	0x85, WP_HID_REPORT_ID, /*   Report ID (0x4B) */
	0x15, 0x00,             /*   Logical Minimum (0) */
	0x26, 0xFF, 0x00,       /*   Logical Maximum (255) */
	0x75, 0x08,             /*   Report Size (8) */
	0x95, WP_HID_PAYLOAD_LEN, /* Report Count (63) */
	0x09, 0x01,             /*   Usage (0x01) */
	0x81, 0x02,             /*   Input (Data, Var, Abs) */
	0x95, WP_HID_PAYLOAD_LEN, /* Report Count (63) */
	0x09, 0x02,             /*   Usage (0x02) */
	0x91, 0x02,             /*   Output (Data, Var, Abs) */
	0xC0,                   /* End Collection */
};

static wp_proto_state_t g_proto;
static const struct device *g_hid_dev;
UDC_STATIC_BUF_DEFINE(g_in_report, WP_HID_WIRE_LEN);

static void hid_iface_ready(const struct device *dev, const bool ready)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(ready);
}

static int hid_get_report(const struct device *dev,
			  const uint8_t type, const uint8_t id,
			  const uint16_t len, uint8_t *const buf)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(type);
	ARG_UNUSED(id);
	ARG_UNUSED(len);
	ARG_UNUSED(buf);
	return -ENOTSUP;
}

static int hid_set_report(const struct device *dev,
			  const uint8_t type, const uint8_t id,
			  const uint16_t len, const uint8_t *const buf)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(type);

	if (id == WP_HID_REPORT_ID && len > 0U && buf != NULL) {
		uint8_t reply[WP_HID_PAYLOAD_LEN];

		if (wp_proto_handle_payload(&g_proto, buf, len, reply)) {
			g_in_report[0] = WP_HID_REPORT_ID;
			memcpy(&g_in_report[1], reply, WP_HID_PAYLOAD_LEN);
			(void)hid_device_submit_report(g_hid_dev,
						       WP_HID_WIRE_LEN,
						       g_in_report);
		}
		return 0;
	}
	return -ENOTSUP;
}

static void hid_output_report(const struct device *dev,
			      const uint16_t len, const uint8_t *const buf)
{
	ARG_UNUSED(dev);
	if (buf == NULL || len < 3U) {
		return;
	}
	uint8_t out_wire[WP_HID_WIRE_LEN];

	if (wp_proto_handle_wire(&g_proto, buf, len, out_wire)) {
		memcpy(g_in_report, out_wire, WP_HID_WIRE_LEN);
		(void)hid_device_submit_report(g_hid_dev,
					       WP_HID_WIRE_LEN,
					       g_in_report);
	}
}

static const struct hid_device_ops wp_hid_ops = {
	.iface_ready = hid_iface_ready,
	.get_report = hid_get_report,
	.set_report = hid_set_report,
	.output_report = hid_output_report,
};

int sp1_walkplay_hid_init(const wp_proto_ops_t *ops, void *ctx)
{
	wp_proto_init(&g_proto, ops, ctx);
	g_hid_dev = DEVICE_DT_GET_ONE(zephyr_hid_device);
	if (!device_is_ready(g_hid_dev)) {
		return -ENODEV;
	}
	return hid_device_register(g_hid_dev,
				   wp_hid_report_desc,
				   sizeof(wp_hid_report_desc),
				   &wp_hid_ops);
}

wp_proto_state_t *sp1_walkplay_hid_state(void)
{
	return &g_proto;
}
