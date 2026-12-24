// cybt-353027-02 wiced hci a2dp source
#ifndef SP1_CYBT_HCI_H
#define SP1_CYBT_HCI_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define CYBT_PKT_WICED_HCI         0x19U
#define CYBT_HDR_LEN               5u
// the longest compressed audio frame of the v2 controller
#define CYBT_MAX_PAYLOAD           1550u
#define CYBT_MAX_WIRE_LEN          CYBT_MAX_PAYLOAD
#define CYBT_MAX_BOND_LEN          160U
#define CYBT_MAX_NAME_LEN          32U
#define CYBT_MAX_SCAN_RESULTS      8U
#define CYBT_PEER_LEN              24U

static inline uint16_t cybt_rd16(const uint8_t *p)
{
	return (uint16_t)(p[0] | ((uint16_t)p[1] << 8));
}

static inline void cybt_wr16(uint8_t *p, uint16_t v)
{
	p[0] = (uint8_t)v;
	p[1] = (uint8_t)(v >> 8);
}

static inline void cybt_reverse_bda(uint8_t dst[6], const uint8_t src[6])
{
	for (size_t i = 0; i < 6; i++) dst[i] = src[5 - i];
}
// wiced hci-control opcodes (little-endian 16-bit)
#define CYBT_CMD_PUSH_BOND         0x0005U
#define CYBT_CMD_INQUIRY           0x0007U
#define CYBT_CMD_CONNECT_I2S       0x0501U
#define CYBT_CMD_DISCONNECT        0x0502U
#define CYBT_CMD_START_STEREO      0x0503U
#define CYBT_CMD_STOP_STEREO       0x0504U

#define CYBT_EVT_DEVICE_STARTED    0x0005U
#define CYBT_EVT_INQUIRY_RESULT    0x0006U
#define CYBT_EVT_INQUIRY_COMPLETE  0x0007U
#define CYBT_EVT_PAIRING_COMPLETE  0x0008U
#define CYBT_EVT_NVRAM_DATA        0x0004U
#define CYBT_EVT_AUDIO_STATUS      0x0501U
#define CYBT_EVT_AUDIO_CONNECTED   0x0502U
#define CYBT_EVT_AUDIO_NO_SERVICE  0x0503U
#define CYBT_EVT_AUDIO_FAILED      0x0504U
#define CYBT_EVT_AUDIO_DISCONN     0x0505U
#define CYBT_EVT_AUDIO_STARTED     0x0507U
#define CYBT_EVT_AUDIO_STOPPED     0x0508U

#define CYBT_AUDIO_ROUTE_I2S       0x00U
#define CYBT_AUDIO_SF_48K          0x03U
#define CYBT_AUDIO_CH_STEREO       0x01U

typedef enum {
	CYBT_STATE_OFF = 0,     // cy_nrst held low
	CYBT_STATE_BOOTING,     // reset released, waiting for evt_device_started
	CYBT_STATE_IDLE,        // radio ready, not scanning or streaming
	CYBT_STATE_SCANNING,    // inquiry active
	CYBT_STATE_CONNECTING,  // a2dp source connect sent
	CYBT_STATE_CONNECTED,   // a2dp link up, ready to stream
	CYBT_STATE_STREAMING,   // a2dp i2s 48 khz stereo streaming active
} cybt_state_t;

static inline bool cybt_audio_up(cybt_state_t state)
{
	return state == CYBT_STATE_CONNECTED || state == CYBT_STATE_STREAMING;
}

static inline bool cybt_searching(cybt_state_t state)
{
	return state == CYBT_STATE_SCANNING || state == CYBT_STATE_CONNECTING;
}

typedef struct {
	uint8_t bda[6]; // wiced le order
	uint32_t cod;
	int8_t rssi;
	bool is_audio_sink;
	bool zone;      // control service or product name of a dyson headset
	char name[CYBT_MAX_NAME_LEN];
} cybt_device_t;

typedef struct {
	uint16_t nvram_id;
	uint8_t bda[6];
	uint8_t link_key_len;
	uint8_t link_key[CYBT_MAX_BOND_LEN];
	bool valid;
} cybt_bond_t;

typedef struct {
	uint16_t opcode;
	uint16_t len;
	uint16_t stored;
	bool truncated;
	uint8_t payload[CYBT_MAX_PAYLOAD];
} cybt_frame_t;

typedef void (*cybt_frame_cb_t)(void *ctx, const cybt_frame_t *frame);

typedef struct {
	uint8_t parse_state;
	uint8_t hdr[CYBT_HDR_LEN];
	uint8_t hdr_pos;
	uint16_t rx_pos;
	uint32_t frames_rx;
	uint32_t junk_bytes;
	cybt_frame_t frame;
} cybt_parser_t;

typedef struct {
	cybt_state_t state;
	bool streaming_req;
	bool disconnected;
	uint16_t audio_handle;
	bool bond_dirty;
	cybt_bond_t bond;
	uint8_t scan_count;
	cybt_device_t scan_results[CYBT_MAX_SCAN_RESULTS];
	uint8_t peer_bda[6];
	bool v2;                // our controller image runs, it also takes a phone and lists addresses msb first
	struct {
		bool linked, streaming;
		uint8_t codec, bda[6];
		uint16_t handle;
	} phone;
	// v2 bonds as slot, address, key, key type, headset first
	uint8_t peer[2][CYBT_PEER_LEN];
	uint8_t peer_ok, peer_dirty;
} cybt_ctx_t;

#define CYBT_PEER_HEADSET 0U
#define CYBT_PEER_PHONE   1U

// portable encoder, parser and state machine
void cybt_core_init(cybt_ctx_t *ctx);
void cybt_core_power_off(cybt_ctx_t *ctx);
void cybt_core_power_on(cybt_ctx_t *ctx);

size_t cybt_encode_frame(uint16_t opcode, const uint8_t *payload, uint16_t len,
			 uint8_t *out, size_t out_cap);
size_t cybt_encode_push_bond(const cybt_bond_t *bond, uint8_t *out, size_t out_cap);
size_t cybt_encode_inquiry(bool start, uint8_t *out, size_t out_cap);
size_t cybt_encode_connect_i2s(const uint8_t bda[6], uint8_t *out, size_t out_cap);
size_t cybt_encode_start_stereo(uint16_t handle, uint8_t *out, size_t out_cap);
size_t cybt_encode_stop_stereo(uint16_t handle, uint8_t *out, size_t out_cap);
size_t cybt_encode_disconnect(uint16_t handle, uint8_t *out, size_t out_cap);

void cybt_parser_init(cybt_parser_t *p);
void cybt_parser_feed(cybt_parser_t *p, const uint8_t *data, size_t len,
		      cybt_frame_cb_t cb, void *ctx);

void cybt_core_handle_frame(cybt_ctx_t *ctx, const cybt_frame_t *frame);
bool cybt_core_parse_inquiry_result(const cybt_frame_t *frame, cybt_device_t *out);
bool cybt_device_is_audio_sink(const cybt_device_t *dev);
// 0 not a headset, then any sink, a dyson headset, the bonded headset
unsigned cybt_sink_rank(const cybt_device_t *dev, const uint8_t *bonded);
int cybt_best_sink(const cybt_ctx_t *ctx);
// same order, but only devices of an audio class and none of the n addresses in skip
int cybt_next_sink(const cybt_ctx_t *ctx, const uint8_t *skip, uint8_t n);
// address of the bonded headset in the byte order the running controller wants, or null
const uint8_t *cybt_headset(const cybt_ctx_t *ctx);
bool cybt_peer_load(cybt_ctx_t *ctx, uint8_t slot, const uint8_t rec[CYBT_PEER_LEN]);
const char *cybt_state_name(cybt_state_t st);

#endif
