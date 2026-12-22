// portable walkplay hid (schemeno16, crinear protocol max) wire protocol core
// zero zephyr/rtos dependencies so it compiles and fuzzes directly on host
#ifndef WALKPLAY_PROTO_H
#define WALKPLAY_PROTO_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "../dsp/dsp.h"

#define WP_HID_REPORT_ID     0x4BU
#define WP_HID_WIRE_LEN      64U
#define WP_HID_PAYLOAD_LEN   63U

#define WP_OP_WRITE          0x01U
#define WP_OP_READ           0x80U

#define WP_CMD_FLASH_EQ      0x01U
#define WP_CMD_MIC_GAIN      0x02U
#define WP_CMD_GLOBAL_GAIN   0x03U
#define WP_CMD_PEQ_VALUES    0x09U
#define WP_CMD_TEMP_WRITE    0x0AU
#define WP_CMD_VERSION       0x0CU
#define WP_CMD_DAC_FILTER    0x11U
#define WP_CMD_DAC_BALANCE   0x16U
#define WP_CMD_GAIN_MODE     0x19U
#define WP_CMD_DENOISE       0x1BU
#define WP_CMD_DAC_WORK_MODE 0x1DU

#define WP_DEFAULT_SLOT_ID   101U // 0x65: "custom" in devicepeq schemeno16
#define WP_MAX_SLOTS         4U

typedef enum {
	WP_FILTER_LSQ = 1,
	WP_FILTER_PK  = 2,
	WP_FILTER_HSQ = 3,
	WP_FILTER_LP  = 4,
	WP_FILTER_HP  = 5,
} wp_filter_type_t;

// matches bytes data[0..36] (report id 0x4b stripped by usb/webhid stack)
typedef struct __attribute__((packed)) {
	uint8_t  op;
	uint8_t  cmd;
	uint8_t  len;
	uint8_t  rsv0;
	uint8_t  band_index;
	uint8_t  rsv1;
	uint8_t  rsv2;
	int32_t  biquad_q30[5];
	uint16_t freq_hz;
	uint16_t q_x256;
	int16_t  gain_x256;
	uint8_t  filter_type;
	uint8_t  rsv3;
	uint8_t  slot_id;
	uint8_t  end;
} wp_peq_band_pkt_t;

_Static_assert(sizeof(wp_peq_band_pkt_t) == 37, "WalkPlay band packet must be 37 bytes");

typedef struct {
	void (*on_apply_profile)(void *ctx, const sp1_peq_profile_t *prof);
	void (*on_set_bypass)(void *ctx, bool bypass);
	void (*on_commit_nvs)(void *ctx, uint8_t slot_idx, const sp1_peq_profile_t *prof);
	void (*on_select_slot)(void *ctx, uint8_t slot_idx);
	void (*on_set_gain_mode)(void *ctx, bool high_gain);
	void (*on_set_work_mode)(void *ctx, uint8_t mode);
	void (*on_set_dac_filter)(void *ctx, uint8_t filter);
	void (*on_set_balance)(void *ctx, uint8_t left_atten, uint8_t right_atten);
} wp_proto_ops_t;

typedef struct {
	sp1_peq_profile_t live;
	sp1_peq_profile_t staged;
	uint8_t active_slot_id;   // wire id (default 101)
	uint8_t active_slot_idx;  // 0..3
	uint8_t dac_filter;       // 1=fast-ll .. 5=non-os
	uint8_t dac_work_mode;    // 0=class h, 1=fixed +/-2.5v
	bool high_gain;           // false=-6db fs, true=0db fs
	uint8_t bal_ch0_atten;    // right boost stored as ch0 atten
	uint8_t bal_ch1_atten;    // left boost stored as ch1 atten
	bool dirty;
	const wp_proto_ops_t *ops;
	void *ctx;
} wp_proto_state_t;

void wp_proto_init(wp_proto_state_t *st, const wp_proto_ops_t *ops, void *ctx);

// handle one incoming hid out payload (report id 0x4b stripped: data[0..len-1])
// if a response in report should be sent, fills out_payload[0..62] (63 bytes)
// and returns true. returns false if no reply is required
bool wp_proto_handle_payload(wp_proto_state_t *st,
			     const uint8_t *data, size_t len,
			     uint8_t out_payload[WP_HID_PAYLOAD_LEN]);

// convenience wrapper for full 64-byte wire reports (byte 0 == report id 0x4b)
// writes full 64-byte wire reply (byte 0 == 0x4b) when returning true
bool wp_proto_handle_wire(wp_proto_state_t *st,
			  const uint8_t *wire, size_t wire_len,
			  uint8_t out_wire[WP_HID_WIRE_LEN]);

// mapping helpers exposed for tests
wp_filter_type_t wp_peq_type_to_wire(sp1_peq_type_t t);
sp1_peq_type_t wp_wire_to_peq_type(uint8_t b);

#endif // walkplay_proto_h
