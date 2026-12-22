// zephyr usb hid next-stack adapter for walkplay schemeno16 (report id 0x4b)
// exposes vendor collection usagepage=0xff00, usage=0x01, 63-byte in/out reports
// (64 bytes on the usb wire including report id 0x4b)
#include "usb.h"
#include "audio.h"
#include "dsp.h"

#include <errno.h>
#include <string.h>
#include <nrf.h>
#include <zephyr/device.h>
#include <zephyr/drivers/usb/udc.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/usb/usbd.h>
#include <zephyr/usb/class/usbd_hid.h>
#include <zephyr/usb/class/usbd_uac2.h>

static const uint8_t wp_hid_report_desc[] = {
	0x06, 0x00, 0xFF,       // usage page (vendor defined 0xff00)
	0x09, 0x01,             // usage (0x01)
	0xA1, 0x01,             // collection (application)
	0x85, WP_HID_REPORT_ID, // report id (0x4b)
	0x15, 0x00,             // logical minimum (0)
	0x26, 0xFF, 0x00,       // logical maximum (255)
	0x75, 0x08,             // report size (8)
	0x95, WP_HID_PAYLOAD_LEN, // report count (63)
	0x09, 0x01,             // usage (0x01)
	0x81, 0x02,             // input (data, var, abs)
	0x95, WP_HID_PAYLOAD_LEN, // report count (63)
	0x09, 0x02,             // usage (0x02)
	0x91, 0x02,             // output (data, var, abs)
	0xC0,                   // end collection
};

static wp_proto_state_t g_proto;
static const struct device *g_hid_dev;

#if defined(CONFIG_USBD_HID_IN_BUF_COUNT)
#define WP_HID_IN_BUFS CONFIG_USBD_HID_IN_BUF_COUNT
#else
#define WP_HID_IN_BUFS 12
#endif

static struct {
	uint8_t b[WP_HID_WIRE_LEN] __aligned(4);
} g_in_bufs[WP_HID_IN_BUFS];
static atomic_t g_in_busy;

static void hid_in_report_done(const struct device *dev, const uint8_t *const report)
{
	ARG_UNUSED(dev);
	for (int i = 0; i < WP_HID_IN_BUFS; i++) {
		if (report == g_in_bufs[i].b) {
			atomic_clear_bit(&g_in_busy, i);
			return;
		}
	}
}

static void hid_submit_wire(const uint8_t *wire)
{
	for (int i = 0; i < WP_HID_IN_BUFS; i++) {
		if (atomic_test_and_set_bit(&g_in_busy, i)) {
			continue;
		}
		memcpy(g_in_bufs[i].b, wire, WP_HID_WIRE_LEN);
		if (hid_device_submit_report(g_hid_dev, WP_HID_WIRE_LEN, g_in_bufs[i].b) != 0) {
			atomic_clear_bit(&g_in_busy, i);
		}
		return;
	}
}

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
		const uint8_t *p = buf;
		uint16_t n = len;
		uint8_t reply[WP_HID_PAYLOAD_LEN];

		if (n > 0U && p[0] == WP_HID_REPORT_ID) {
			p++;
			n--;
		}
		if (n > 0U && wp_proto_handle_payload(&g_proto, p, n, reply)) {
			uint8_t out_wire[WP_HID_WIRE_LEN];

			out_wire[0] = WP_HID_REPORT_ID;
			memcpy(&out_wire[1], reply, WP_HID_PAYLOAD_LEN);
			hid_submit_wire(out_wire);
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
		hid_submit_wire(out_wire);
	}
}

static const struct hid_device_ops wp_hid_ops = {
	.iface_ready = hid_iface_ready,
	.get_report = hid_get_report,
	.set_report = hid_set_report,
	.output_report = hid_output_report,
	.input_report_done = hid_in_report_done,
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

// composite usb device:
// - uac2 48 khz 24-bit stereo adaptive iso out (isosplit=onedir) + feature unit
// - walkplay schemeno16 webhid (report id 0x4b, usagepage 0xff00)
// - usb cdc-acm hil/diagnostic cli
// declares 100 ma max bus power (bmaxpower=50) for ios / camera adapter safety

#if defined(CONFIG_SP1_USB_IDENTITY_PROTOCOL_MAX)
#define SP1_USB_VID     0x3302U
#define SP1_USB_PID     0x43CCU
#define SP1_USB_MFR     "CrinEar"
#define SP1_USB_PRODUCT "Protocol Max"
#else
#define SP1_USB_VID     0x1209U
#define SP1_USB_PID     0x5350U
#define SP1_USB_MFR     "SP-1 Community"
#define SP1_USB_PRODUCT "SP-1 DAC"
#endif

// 50 * 2 ma = 100 ma (ios lightning camera adapter safe limit)
#define SP1_USB_MAX_POWER_2MA 50U
// 49 frames/ms * 2 ch * 3 bytes/sample = 294 b (rounded up for alignment)
#define SP1_UAC2_RX_BUF_SIZE  320U
#define SP1_UAC2_RX_BUFS      4U

USBD_DEVICE_DEFINE(sp1_usbd, DEVICE_DT_GET(DT_NODELABEL(zephyr_udc0)),
		   SP1_USB_VID, SP1_USB_PID);

USBD_DESC_LANG_DEFINE(sp1_lang);
USBD_DESC_MANUFACTURER_DEFINE(sp1_mfr, SP1_USB_MFR);
USBD_DESC_PRODUCT_DEFINE(sp1_product, SP1_USB_PRODUCT);
USBD_DESC_SERIAL_NUMBER_DEFINE(sp1_sn);
USBD_DESC_CONFIG_DEFINE(sp1_cfg_desc, SP1_USB_PRODUCT);
USBD_CONFIGURATION_DEFINE(sp1_config, 0, SP1_USB_MAX_POWER_2MA, &sp1_cfg_desc);

K_MEM_SLAB_DEFINE_STATIC(uac2_rx_slab, SP1_UAC2_RX_BUF_SIZE, SP1_UAC2_RX_BUFS, 4);

static atomic_t g_streaming;
static atomic_t g_rx_packets;
static const sp1_usb_vol_ops_t *g_vol_ops;

static void uac2_sof_cb(const struct device *dev, void *user_data)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(user_data);
}

static void uac2_terminal_update_cb(const struct device *dev, uint8_t terminal,
				    bool enabled, bool microframes, void *user_data)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(terminal);
	ARG_UNUSED(microframes);
	ARG_UNUSED(user_data);
	atomic_set(&g_streaming, enabled ? 1 : 0);
	sp1_audio_set_streaming(enabled);
}

static void *uac2_get_recv_buf(const struct device *dev, uint8_t terminal,
			       uint16_t size, void *user_data)
{
	void *buf = NULL;

	ARG_UNUSED(dev);
	ARG_UNUSED(terminal);
	ARG_UNUSED(user_data);
	if (size > SP1_UAC2_RX_BUF_SIZE ||
	    k_mem_slab_alloc(&uac2_rx_slab, &buf, K_NO_WAIT) != 0) {
		return NULL;
	}
	return buf;
}

static void uac2_data_recv_cb(const struct device *dev, uint8_t terminal,
			      void *buf, uint16_t size, void *user_data)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(terminal);
	ARG_UNUSED(size);
	ARG_UNUSED(user_data);
	if (buf != NULL) {
		sp1_audio_usb_rx(buf, size);
		atomic_inc(&g_rx_packets);
		k_mem_slab_free(&uac2_rx_slab, buf);
	}
}

static int uac2_get_mute(const struct device *dev, uint8_t entity_id,
			 uint8_t channel, bool *mute, void *user_data)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(entity_id);
	ARG_UNUSED(channel);
	ARG_UNUSED(user_data);
	if (!g_vol_ops || !g_vol_ops->get_mute || !mute) {
		return -ENOTSUP;
	}
	*mute = g_vol_ops->get_mute();
	return 0;
}

static int uac2_set_mute(const struct device *dev, uint8_t entity_id,
			 uint8_t channel, bool mute, void *user_data)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(entity_id);
	ARG_UNUSED(channel);
	ARG_UNUSED(user_data);
	if (!g_vol_ops || !g_vol_ops->on_mute) {
		return -ENOTSUP;
	}
	g_vol_ops->on_mute(mute);
	return 0;
}

static int uac2_get_volume(const struct device *dev, uint8_t entity_id,
			   uint8_t channel, int16_t *vol_q8, void *user_data)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(entity_id);
	ARG_UNUSED(channel);
	ARG_UNUSED(user_data);
	if (!g_vol_ops || !g_vol_ops->get_volume_q8 || !vol_q8) {
		return -ENOTSUP;
	}
	*vol_q8 = g_vol_ops->get_volume_q8();
	return 0;
}

static int uac2_set_volume(const struct device *dev, uint8_t entity_id,
			   uint8_t channel, int16_t vol_q8, void *user_data)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(entity_id);
	ARG_UNUSED(channel);
	ARG_UNUSED(user_data);
	if (!g_vol_ops || !g_vol_ops->on_volume_q8) {
		return -ENOTSUP;
	}
	g_vol_ops->on_volume_q8(vol_q8);
	return 0;
}

static int uac2_get_volume_range(const struct device *dev, uint8_t entity_id,
				 uint8_t channel, int16_t *min_q8,
				 int16_t *max_q8, int16_t *res_q8,
				 void *user_data)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(entity_id);
	ARG_UNUSED(channel);
	ARG_UNUSED(user_data);
	*min_q8 = (int16_t)(-62 * 256); // -62.0 db
	*max_q8 = 0;                    // 0.0 db
	*res_q8 = 64;                   // 0.25 db
	return 0;
}

static const struct uac2_ops sp1_uac2_ops = {
	.sof_cb = uac2_sof_cb,
	.terminal_update_cb = uac2_terminal_update_cb,
	.get_recv_buf = uac2_get_recv_buf,
	.data_recv_cb = uac2_data_recv_cb,
	.get_mute = uac2_get_mute,
	.set_mute = uac2_set_mute,
	.get_volume = uac2_get_volume,
	.set_volume = uac2_set_volume,
	.get_volume_range = uac2_get_volume_range,
};

static void sp1_usb_msg_cb(struct usbd_context *const ctx,
			   const struct usbd_msg *const msg)
{
	if (msg->type == USBD_MSG_VBUS_READY) {
		(void)usbd_enable(ctx);
	} else if (msg->type == USBD_MSG_VBUS_REMOVED) {
		atomic_set(&g_streaming, 0);
		sp1_audio_set_streaming(false);
		(void)usbd_disable(ctx);
	}
}

int sp1_usb_init(const sp1_usb_vol_ops_t *vol_ops)
{
	const struct device *uac2_dev = DEVICE_DT_GET(DT_NODELABEL(uac2_dac));
	int err;

	g_vol_ops = vol_ops;
	usbd_uac2_set_ops(uac2_dev, &sp1_uac2_ops, NULL);

	err = usbd_add_descriptor(&sp1_usbd, &sp1_lang);
	err |= usbd_add_descriptor(&sp1_usbd, &sp1_mfr);
	err |= usbd_add_descriptor(&sp1_usbd, &sp1_product);
	err |= usbd_add_descriptor(&sp1_usbd, &sp1_sn);
	err |= usbd_add_configuration(&sp1_usbd, USBD_SPEED_FS, &sp1_config);
	err |= usbd_register_all_classes(&sp1_usbd, USBD_SPEED_FS, 1, NULL);
	err |= usbd_msg_register_cb(&sp1_usbd, sp1_usb_msg_cb);
	err |= usbd_init(&sp1_usbd);
	if (err) {
		return err;
	}
	// udc_nrf only fires USBDETECTED on edge; enable immediately if vbus is already present at boot
	if (!usbd_can_detect_vbus(&sp1_usbd) ||
	    (NRF_POWER->USBREGSTATUS & POWER_USBREGSTATUS_VBUSDETECT_Msk) != 0U) {
		return usbd_enable(&sp1_usbd);
	}
	return 0;
}

bool sp1_usb_is_streaming(void) { return atomic_get(&g_streaming) != 0; }
uint32_t sp1_usb_rx_packets(void) { return (uint32_t)atomic_get(&g_rx_packets); }
