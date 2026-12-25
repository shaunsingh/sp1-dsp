#ifndef SP1_USB_H
#define SP1_USB_H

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

int sp1_usb_init(unsigned mode, const sp1_usb_vol_ops_t *vol_ops);
// off the bus until the next start, which may offer another mode and can be tried again
void sp1_usb_stop(void);
int sp1_usb_start(unsigned mode);
bool sp1_usb_is_streaming(void);
uint32_t sp1_usb_rx_packets(void);
uint32_t sp1_usb_rx_rejected(void);
bool sp1_usb_cc_ready(void);
int sp1_usb_cc_tap(uint8_t bits);
int sp1_usb_cc_hold(uint8_t bits, bool down);
void sp1_usb_cc_retry(void);
uint32_t sp1_usb_uac_vol_seq(void);

#endif
