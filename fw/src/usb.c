#include "usb.h"
#include "consumer.h"
#include "audio.h"
#include "dsp.h"

#include <errno.h>
#include <string.h>
#include <nrfx.h>
#include <zephyr/device.h>
#include <zephyr/drivers/usb/udc.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/usb/usbd.h>
#include <zephyr/usb/class/usbd_hid.h>
#include <zephyr/usb/class/usbd_uac2.h>

static const uint8_t wp_hid_report_desc[] = {
	0x06, 0x00, 0xFF,
	0x09, 0x01,
	0xA1, 0x01,
	0x85, WP_HID_REPORT_ID,
	0x15, 0x00,
	0x26, 0xFF, 0x00,
	0x75, 0x08,
	0x95, WP_HID_PAYLOAD_LEN,
	0x09, 0x01,
	0x81, 0x02,
	0x95, WP_HID_PAYLOAD_LEN,
	0x09, 0x02,
	0x91, 0x02,
	0xC0,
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
	g_hid_dev = DEVICE_DT_GET(DT_NODELABEL(hid_dev_0));
	if (!device_is_ready(g_hid_dev)) {
		return -ENODEV;
	}
	return hid_device_register(g_hid_dev,
				   wp_hid_report_desc,
				   sizeof(wp_hid_report_desc),
				   &wp_hid_ops);
}

static const uint8_t cc_report_desc[] = {
	0x05, 0x0C,
	0x09, 0x01,
	0xA1, 0x01,
	0x15, 0x00,
	0x25, 0x01,
	0x75, 0x01,
	0x95, 0x07,
	0x09, 0xCD,       // play/pause
	0x09, 0xB5,       // next
	0x09, 0xB6,       // prev
	0x09, 0xB3,       // ffwd
	0x09, 0xB4,       // rew
	0x09, 0xE9,       // vol+
	0x09, 0xEA,       // vol-
	0x81, 0x02,
	0x75, 0x01,
	0x95, 0x01,
	0x81, 0x03,
	0xC0,
};

static const struct device *g_cc_dev;
static struct k_spinlock g_cc_lock;
static uint8_t g_cc_buf[1] __aligned(4);
static bool g_cc_ready;
static bool g_cc_busy;
static sp1_consumer_t g_cc;
static atomic_t g_uac_vol_seq;

static int cc_kick(void)
{
	k_spinlock_key_t key = k_spin_lock(&g_cc_lock);

	if (!g_cc_dev || !g_cc_ready || g_cc_busy) {
		int ret = (!g_cc_dev || !g_cc_ready) ? -ENODEV : 0;

		k_spin_unlock(&g_cc_lock, key);
		return ret;
	}
	if (!g_cc.count) {
		k_spin_unlock(&g_cc_lock, key);
		return 0;
	}
	g_cc_busy = true;
	g_cc_buf[0] = sp1_cc_pop(&g_cc);
	k_spin_unlock(&g_cc_lock, key);

	int err = hid_device_submit_report(g_cc_dev, 1U, g_cc_buf);

	if (err != 0) {
		key = k_spin_lock(&g_cc_lock);
		g_cc_busy = false;
		if (g_cc_ready && g_cc.count < sizeof(g_cc.queue)) {
			for (uint8_t i = g_cc.count; i; --i) g_cc.queue[i] = g_cc.queue[i - 1U];
			g_cc.queue[0] = g_cc_buf[0];
			g_cc.count++;
		}
		k_spin_unlock(&g_cc_lock, key);
	}
	return err;
}

static void cc_iface_ready(const struct device *dev, const bool ready)
{
	ARG_UNUSED(dev);
	k_spinlock_key_t key = k_spin_lock(&g_cc_lock);

	g_cc_ready = ready;
	g_cc_busy = false;
	g_cc = (sp1_consumer_t){0};
	if (ready) sp1_cc_push(&g_cc, 0U, false);
	k_spin_unlock(&g_cc_lock, key);
	if (ready) {
		(void)cc_kick();
	}
}

static void cc_in_report_done(const struct device *dev, const uint8_t *const report)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(report);
	k_spinlock_key_t key = k_spin_lock(&g_cc_lock);

	g_cc_busy = false;
	k_spin_unlock(&g_cc_lock, key);
	(void)cc_kick();
}

static const struct hid_device_ops cc_hid_ops = {
	.iface_ready = cc_iface_ready,
	.get_report = hid_get_report,
	.input_report_done = cc_in_report_done,
};

static int sp1_cc_hid_init(void)
{
	g_cc_dev = DEVICE_DT_GET(DT_NODELABEL(hid_dev_1));
	if (!device_is_ready(g_cc_dev)) {
		return -ENODEV;
	}
	return hid_device_register(g_cc_dev, cc_report_desc, sizeof(cc_report_desc), &cc_hid_ops);
}

bool sp1_usb_cc_ready(void)
{
	k_spinlock_key_t key = k_spin_lock(&g_cc_lock);
	bool ready = g_cc_ready;

	k_spin_unlock(&g_cc_lock, key);
	return ready;
}

int sp1_usb_cc_tap(uint8_t bits)
{
	k_spinlock_key_t key = k_spin_lock(&g_cc_lock);

	if (!g_cc_ready) {
		k_spin_unlock(&g_cc_lock, key);
		return -ENODEV;
	}
	sp1_cc_push(&g_cc, bits, true);
	sp1_cc_push(&g_cc, bits, false);
	k_spin_unlock(&g_cc_lock, key);
	return cc_kick();
}

int sp1_usb_cc_hold(uint8_t bits, bool down)
{
	k_spinlock_key_t key = k_spin_lock(&g_cc_lock);

	if (!g_cc_ready) {
		k_spin_unlock(&g_cc_lock, key);
		return -ENODEV;
	}
	sp1_cc_push(&g_cc, bits, down);
	k_spin_unlock(&g_cc_lock, key);
	return cc_kick();
}

void sp1_usb_cc_retry(void)
{
	(void)cc_kick();
}
uint32_t sp1_usb_uac_vol_seq(void)
{
	return (uint32_t)atomic_get(&g_uac_vol_seq);
}

wp_proto_state_t *sp1_walkplay_hid_state(void)
{
	return &g_proto;
}

#if defined(CONFIG_SP1_USB_IDENTITY_PROTOCOL_MAX)
#define SP1_USB_VID     0x3302U
#define SP1_USB_PID     0x43CCU
#else
#define SP1_USB_VID     0x1209U
#define SP1_USB_PID     0x5350U
#endif
#define SP1_USB_MFR     "SP1 Community"
#define SP1_USB_PRODUCT "SP1"

// 100 ma bus cap for mobile hosts
#define SP1_USB_MAX_POWER_2MA 50U

USBD_DEVICE_DEFINE(sp1_usbd, DEVICE_DT_GET(DT_NODELABEL(zephyr_udc0)),
		   SP1_USB_VID, SP1_USB_PID);

USBD_DESC_LANG_DEFINE(sp1_lang);
USBD_DESC_MANUFACTURER_DEFINE(sp1_mfr, SP1_USB_MFR);
USBD_DESC_PRODUCT_DEFINE(sp1_product, SP1_USB_PRODUCT);
USBD_DESC_SERIAL_NUMBER_DEFINE(sp1_sn);
USBD_DESC_CONFIG_DEFINE(sp1_cfg_desc, SP1_USB_PRODUCT);
USBD_CONFIGURATION_DEFINE(sp1_config, 0, SP1_USB_MAX_POWER_2MA, &sp1_cfg_desc);

void udc_nrf_iso_out_set_cb(void (*cb)(const uint8_t *, uint32_t));
static atomic_t g_rejected;
static struct k_spinlock g_stream_lock;
static bool g_alt_active;
static bool g_suspended;
static atomic_t g_parked; // between two modes, vbus must not bring the old one back
uint32_t sp1_usb_rx_rejected(void) { return (uint32_t)atomic_get(&g_rejected); }

static atomic_t g_rx_packets;
static const sp1_usb_vol_ops_t *g_vol_ops;

static void uac2_sof_cb(const struct device *dev, void *user_data)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(user_data);
}

static uint8_t g_in_terminal;

// terminal updates run in the usbd thread and lifecycle messages in the work queue, so either can
// interrupt the other: the bus state is read back under the lock, never taken from a queued message
// a resume can overtake the queued suspend, so stopped still ends the stream once before it goes on
static void stream_sync(const bool *alt, bool stopped)
{
	k_spinlock_key_t key = k_spin_lock(&g_stream_lock);

	if (alt) g_alt_active = *alt;
	g_suspended = usbd_is_suspended(&sp1_usbd);
	const bool on = g_alt_active && !g_suspended;

	if (stopped && on) sp1_audio_set_streaming(false);
	sp1_audio_set_streaming(on);
	k_spin_unlock(&g_stream_lock, key);
}

static void uac2_terminal_update_cb(const struct device *dev, uint8_t terminal,
				    bool enabled, bool microframes, void *user_data)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(user_data);
	if (terminal != g_in_terminal || microframes) return;

	stream_sync(&enabled, false);
}

static void *uac2_get_recv_buf(const struct device *dev, uint8_t terminal,
			       uint16_t size, void *user_data)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(terminal);
	ARG_UNUSED(size);
	ARG_UNUSED(user_data);
	return NULL;
}

static void uac2_data_recv_cb(const struct device *dev, uint8_t terminal,
			      void *buf, uint16_t size, void *user_data)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(terminal);
	ARG_UNUSED(buf);
	ARG_UNUSED(size);
	ARG_UNUSED(user_data);
}

static void iso_out(const uint8_t *data, uint32_t size)
{
	sp1_rx_result_t result = sp1_audio_usb_rx(data, size);
	if (result == SP1_RX_ACCEPTED) atomic_inc(&g_rx_packets);
	else if (result == SP1_RX_REJECTED) atomic_inc(&g_rejected);
}

static int uac2_get_mute(const struct device *dev, uint8_t entity_id,
			 uint8_t channel, bool *mute, void *user_data)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(entity_id);
	ARG_UNUSED(user_data);
	if (channel != 0U || !g_vol_ops || !g_vol_ops->get_mute || !mute) {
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
	ARG_UNUSED(user_data);
	if (channel != 0U || !g_vol_ops || !g_vol_ops->on_mute) {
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
	ARG_UNUSED(user_data);
	if (channel != 0U || !g_vol_ops || !g_vol_ops->get_volume_q8 || !vol_q8) {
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
	ARG_UNUSED(user_data);
	if (channel != 0U || !g_vol_ops || !g_vol_ops->on_volume_q8) {
		return -ENOTSUP;
	}
	if (vol_q8 == INT16_MIN) {
		vol_q8 = -62 * 256;
		if (g_vol_ops->on_mute) g_vol_ops->on_mute(true);
	}
	if (vol_q8 < (int16_t)(-62 * 256) || vol_q8 > 0) {
		return -ERANGE;
	}
	atomic_inc(&g_uac_vol_seq);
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
	ARG_UNUSED(user_data);
	if (channel != 0U) {
		return -ENOTSUP;
	}
	*min_q8 = (int16_t)(-62 * 256);
	*max_q8 = 0;
	*res_q8 = 64;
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

static void sp1_usb_clear_active(bool drop_cc_ready)
{
	k_spinlock_key_t key = k_spin_lock(&g_cc_lock);

	if (drop_cc_ready) {
		g_cc_ready = false;
	}
	g_cc_busy = false;
	g_cc = (sp1_consumer_t){0};
	k_spin_unlock(&g_cc_lock, key);
}

static void sp1_usb_detach(void)
{
	const bool off = false;

	sp1_usb_clear_active(true);
	stream_sync(&off, false);
	(void)usbd_disable(&sp1_usbd);
}

static void sp1_usb_msg_cb(struct usbd_context *const ctx,
			   const struct usbd_msg *const msg)
{
	if (msg->type == USBD_MSG_VBUS_READY) {
		if (!atomic_get(&g_parked)) (void)usbd_enable(ctx);
	} else if (msg->type == USBD_MSG_VBUS_REMOVED) {
		sp1_usb_detach();
	} else if (msg->type == USBD_MSG_RESET ||
		   (msg->type == USBD_MSG_CONFIGURATION && msg->status == 0)) {
		// class disable already dropped the terminal and the hid interface, the host may have reopened both
		stream_sync(NULL, false);
	} else if (msg->type == USBD_MSG_SUSPEND) {
		sp1_usb_clear_active(false);
		stream_sync(NULL, true);
	} else if (msg->type == USBD_MSG_RESUME) {
		k_spinlock_key_t key = k_spin_lock(&g_cc_lock);
		bool ready = g_cc_ready;

		if (ready) {
			g_cc = (sp1_consumer_t){0};
			sp1_cc_push(&g_cc, 0U, false);
		}
		k_spin_unlock(&g_cc_lock, key);
		stream_sync(NULL, false);
		if (ready) {
			(void)cc_kick();
		}
	}
}

void sp1_usb_stop(void)
{
	atomic_set(&g_parked, 1);
	sp1_usb_detach();
}

int sp1_usb_start(unsigned mode)
{
	static const struct device *const devices[] = {
		DEVICE_DT_GET(DT_NODELABEL(stereo)), DEVICE_DT_GET(DT_NODELABEL(side)),
		DEVICE_DT_GET(DT_NODELABEL(height)), DEVICE_DT_GET(DT_NODELABEL(rear))
	};
	static const uint8_t terminals[] = {
		UAC2_ENTITY_ID(DT_NODELABEL(in2)), UAC2_ENTITY_ID(DT_NODELABEL(in6)),
		UAC2_ENTITY_ID(DT_NODELABEL(inh)), UAC2_ENTITY_ID(DT_NODELABEL(inr))
	};
	static const char *const names[] = { "uac2_0", "uac2_1", "uac2_2", "uac2_3" };
	const char *skip[5] = {0};
	unsigned n = 0;
	if (mode >= ARRAY_SIZE(devices)) return -EINVAL;
	const struct device *uac2_dev = devices[mode];
	g_in_terminal = terminals[mode];
#define EXCLUDE(i, _) if (uac2_dev != DEVICE_DT_GET(DT_INST(i, zephyr_uac2))) skip[n++] = names[i];
	LISTIFY(4, EXCLUDE, ())
#undef EXCLUDE
	// classes and strings can only change while the stack is down, this also clears a start that failed
	if (atomic_get(&g_parked)) {
		(void)usbd_shutdown(&sp1_usbd);
		atomic_clear(&g_in_busy);
	}
	usbd_uac2_set_ops(uac2_dev, &sp1_uac2_ops, NULL);
	int err = usbd_add_descriptor(&sp1_usbd, &sp1_lang);
	if (!err) err = usbd_add_descriptor(&sp1_usbd, &sp1_mfr);
	if (!err) err = usbd_add_descriptor(&sp1_usbd, &sp1_product);
	if (!err) err = usbd_add_descriptor(&sp1_usbd, &sp1_sn);
	if (!err) err = usbd_add_configuration(&sp1_usbd, USBD_SPEED_FS, &sp1_config);
	if (!err) err = usbd_register_all_classes(&sp1_usbd, USBD_SPEED_FS, 1, skip);
	if (!err) err = usbd_msg_register_cb(&sp1_usbd, sp1_usb_msg_cb);
	if (!err) err = usbd_init(&sp1_usbd);
	if (err) {
		atomic_set(&g_parked, 1);
		return err;
	}
	atomic_set(&g_parked, 0);
	// udc_nrf only fires vbus ready on edge
	if (!usbd_can_detect_vbus(&sp1_usbd) ||
	    (NRF_POWER->USBREGSTATUS & POWER_USBREGSTATUS_VBUSDETECT_Msk) != 0U) {
		err = usbd_enable(&sp1_usbd);
		// the vbus message may have been first
		if (err == -EALREADY) err = 0;
		if (err) atomic_set(&g_parked, 1);
	}
	return err;
}

int sp1_usb_init(unsigned mode, const sp1_usb_vol_ops_t *vol_ops)
{
	g_vol_ops = vol_ops;
	udc_nrf_iso_out_set_cb(iso_out);
	const int err = sp1_cc_hid_init();

	return err ? err : sp1_usb_start(mode);
}

bool sp1_usb_is_streaming(void) { return sp1_audio_streaming() != 0; }
uint32_t sp1_usb_rx_packets(void) { return (uint32_t)atomic_get(&g_rx_packets); }
