#ifndef SP1_WALKPLAY_HID_H
#define SP1_WALKPLAY_HID_H

#include "walkplay.h"

int sp1_walkplay_hid_init(const wp_proto_ops_t *ops, void *ctx);
wp_proto_state_t *sp1_walkplay_hid_state(void);


#include <stdbool.h>
#include <stdint.h>

typedef struct {
	void (*on_volume_q8)(int16_t vol_q8);
	void (*on_mute)(bool mute);
	int16_t (*get_volume_q8)(void);
	bool (*get_mute)(void);
} sp1_usb_vol_ops_t;

int sp1_usb_init(const sp1_usb_vol_ops_t *vol_ops);
bool sp1_usb_is_streaming(void);
uint32_t sp1_usb_rx_packets(void);

#endif // sp1_usb_audio_h
