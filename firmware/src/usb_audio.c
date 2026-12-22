/*
 * SPDX-License-Identifier: MIT
 *
 * Composite USB device:
 *   - UAC2 48 kHz 24-bit Stereo Adaptive ISO OUT (ISOSPLIT=OneDir) + Feature Unit
 *   - WalkPlay SchemeNo16 WebHID (Report ID 0x4B, usagePage 0xFF00)
 *   - USB CDC-ACM HIL/Diagnostic CLI
 *
 * Declares 100 mA max bus power (bMaxPower=50) for iOS / Camera Adapter safety.
 */
#include "usb_audio.h"
#include "audio_path.h"
#include "sp1_dsp_contract.h"

#include <errno.h>
#include <string.h>
#include <zephyr/device.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/usb/usbd.h>
#include <zephyr/usb/class/usbd_uac2.h>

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

/* 50 * 2 mA = 100 mA (iOS Lightning Camera Adapter safe limit) */
#define SP1_USB_MAX_POWER_2MA 50U
/* 49 frames/ms * 2 ch * 3 bytes/sample = 294 B (rounded up for alignment) */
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
	*min_q8 = (int16_t)(-62 * 256); /* -62.0 dB */
	*max_q8 = 0;                    /*   0.0 dB */
	*res_q8 = 64;                   /*  0.25 dB */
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
	err |= usbd_init(&sp1_usbd);
	if (err) {
		return err;
	}
	return usbd_enable(&sp1_usbd);
}

bool sp1_usb_is_streaming(void) { return atomic_get(&g_streaming) != 0; }
uint32_t sp1_usb_rx_packets(void) { return (uint32_t)atomic_get(&g_rx_packets); }
