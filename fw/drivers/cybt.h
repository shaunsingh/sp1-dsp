#ifndef SP1_DRIVERS_CYBT_H
#define SP1_DRIVERS_CYBT_H

#include "cybtboot.h"
#include "wiced.h"

typedef enum {
	SP1_CYBT_NONE = 0,
	SP1_CYBT_CLOSED,   // we hung up
	SP1_CYBT_LOST,     // the headset did
	SP1_CYBT_GONE,     // it never came back
} sp1_cybt_event_t;

typedef enum {
	SP1_CYBT_IMAGE_NONE = 0,
	SP1_CYBT_IMAGE_READY,
	SP1_CYBT_IMAGE_RUNS,
	SP1_CYBT_IMAGE_FAILED,
} sp1_cybt_image_t;

typedef struct {
	uint32_t rx_bytes, frames, junk, dropped;
	uint16_t last_op;
	uint16_t last_err_op;
	int16_t last_status; // of the last failed headset connection, negative means none yet
	uint8_t last_stage;  // stage byte from audio failed when present
} sp1_cybt_diag_t;

typedef struct {
	uint32_t seq, rx_pkts, tx_sent, tx_drops, xoff_hits;
	uint8_t codec, rate, flags, bp;
} sp1_cybt_stats_t;

int sp1_cybt_init(void);
void sp1_cybt_set_enabled(bool enable);
void sp1_cybt_poll(void);
int sp1_cybt_scan(void);
int sp1_cybt_pair_first(void);
int sp1_cybt_connect_headset(void);
int sp1_cybt_disconnect(void);
int sp1_cybt_start_stream(void);
int sp1_cybt_stop_stream(void);
void sp1_cybt_load_bond(const cybt_bond_t *bond);
bool sp1_cybt_take_dirty_bond(cybt_bond_t *out);
bool sp1_cybt_load_peer(uint8_t slot, const uint8_t rec[CYBT_PEER_LEN]);
const uint8_t *sp1_cybt_take_dirty_peer(uint8_t slot);
const cybt_ctx_t *sp1_cybt_ctx(void);

// the link thread still reads the image store
bool sp1_cybt_loading(void);
sp1_cybt_image_t sp1_cybt_image(void);
// restarts a running controller with whatever the store holds now
void sp1_cybt_image_changed(void);
// false until the controller has reported the codec of this headset link
bool sp1_cybt_codec_known(void);
bool sp1_cybt_js51(void);
int sp1_cybt_set_src_codec(uint8_t mode);
uint8_t sp1_cybt_src_codec(void);
// what the phone delays its picture by, tenths of a millisecond
void sp1_cybt_set_delay(uint16_t tenths_ms);
int sp1_cybt_phone_connect(void);
int sp1_cybt_phone_pair(void);
void sp1_cybt_phone_drop(void);
bool sp1_cybt_phone_pairing(void);
int sp1_cybt_request_stats(void);
void sp1_cybt_stats(sp1_cybt_stats_t *out);
size_t sp1_cybt_stack_unused(void);

struct cybt_caps;

int sp1_cybt_probe_caps(void);
const struct cybt_caps *sp1_cybt_caps(void);
void sp1_cybt_diag(sp1_cybt_diag_t *out);
// the last load, then the one before it if that failed
void sp1_cybt_boot_diag(cybt_boot_diag out[2]);
int sp1_cybt_avrcp_play(void);
int sp1_cybt_avrcp_toggle(void);
int sp1_cybt_scrub(bool forward, bool begin);
int sp1_cybt_avrcp_pause(void);
int sp1_cybt_avrcp_next(void);
int sp1_cybt_avrcp_prev(void);
int sp1_cybt_avrcp_set_vol_pct(uint8_t pct);
bool sp1_cybt_avrcp_has_ct(void);
bool sp1_cybt_avrcp_has_tg(void);
bool sp1_cybt_avrcp_caps_valid(void);
bool sp1_cybt_abs_vol_confirmed(void);
bool sp1_cybt_vol_pending(void);
sp1_cybt_event_t sp1_cybt_take_event(void);
bool sp1_cybt_take_vol_sync_dirty(void);
void sp1_cybt_set_auto_stream(bool on);
int sp1_cybt_auto_pair(void);
void sp1_cybt_stop_find(void);
// buttons and level of the headset, level of the phone with the one before it or 255
void sp1_cybt_set_tg_cbs(void (*on_media)(uint16_t opcode),
			 void (*on_vol_pct)(uint8_t pct),
			 void (*on_phone_vol)(uint8_t was, uint8_t pct));

#endif
