// cybt-353027-02 wiced hci a2dp source
#ifndef SP1_CYBT_HCI_H
#define SP1_CYBT_HCI_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define CYBT_PKT_WICED_HCI         0x19U
#define CYBT_HDR_LEN               5u
#define CYBT_MAX_PAYLOAD           256u
#define CYBT_MAX_BOND_LEN          100U
#define CYBT_MAX_NAME_LEN          32U
#define CYBT_MAX_SCAN_RESULTS      8U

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

typedef struct {
	uint8_t bda[6]; // wiced le order
	uint32_t cod;
	int8_t rssi;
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
	bool absolute_volume;
	uint16_t audio_handle;
	bool bond_dirty;
	cybt_bond_t bond;
	uint8_t scan_count;
	cybt_device_t scan_results[CYBT_MAX_SCAN_RESULTS];
	uint8_t peer_bda[6];
	cybt_parser_t parser;
} cybt_ctx_t;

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
const char *cybt_state_name(cybt_state_t st);

// zephyr hardware driver
int sp1_cybt_init(void);
void sp1_cybt_set_enabled(bool enable);
void sp1_cybt_poll(void);
int sp1_cybt_scan(void);
int sp1_cybt_pair_first(void);
int sp1_cybt_connect(const uint8_t bda[6]);
int sp1_cybt_disconnect(void);
int sp1_cybt_start_stream(void);
int sp1_cybt_stop_stream(void);
void sp1_cybt_load_bond(const cybt_bond_t *bond);
bool sp1_cybt_take_dirty_bond(cybt_bond_t *out);
const cybt_ctx_t *sp1_cybt_ctx(void);

// capability-gated classic avrcp helpers (gated on runtime 0xff02 version)
int sp1_cybt_avrcp_play(void);
int sp1_cybt_avrcp_pause(void);
int sp1_cybt_avrcp_next(void);
int sp1_cybt_avrcp_prev(void);
int sp1_cybt_avrcp_set_vol_pct(uint8_t pct);
bool sp1_cybt_avrcp_has_ct(void);
bool sp1_cybt_avrcp_has_tg(void);
bool sp1_cybt_avrcp_caps_valid(void);

#endif // sp1_cybt_hci_h
