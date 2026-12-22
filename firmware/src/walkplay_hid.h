/* SPDX-License-Identifier: MIT */
#ifndef SP1_WALKPLAY_HID_H
#define SP1_WALKPLAY_HID_H

#include "walkplay_proto.h"

int sp1_walkplay_hid_init(const wp_proto_ops_t *ops, void *ctx);
wp_proto_state_t *sp1_walkplay_hid_state(void);

#endif /* SP1_WALKPLAY_HID_H */
