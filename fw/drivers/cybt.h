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
	uint32_t vol_tx, vol_rx; // levels sent to the headset and verdicts that came back since power on
	int16_t vol_status;  // of the last verdict, negative means none yet
	bool ct;             // the headset has a control channel
} sp1_cybt_diag_t;

typedef struct {
	uint32_t seq, rx_pkts, tx_sent, tx_drops, xoff_hits;
	uint8_t codec, rate, flags, bp;
	uint8_t role[2], switched[2]; // headset then phone, as btv2.h codes them
	uint16_t snk_gap_ms; // longest wait for a phone packet on the air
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
// a headset search or phone window was asked for and waits for the controller to come up
bool sp1_cybt_pair_pending(void);
int sp1_cybt_request_stats(void);
// control link of the headset, ENODEV unless our image runs with it, the callback gets op 0 when the controller restarts
int sp1_cybt_ble_cmd(uint16_t op, const uint8_t *arg, uint16_t n);
void sp1_cybt_set_ble_cb(void (*on_ble)(uint16_t op, const uint8_t *data, uint16_t n));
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
// EAGAIN while the controller owes too many verdicts, the same level may go out later
int sp1_cybt_avrcp_set_vol_pct(uint8_t pct);
bool sp1_cybt_avrcp_has_ct(void);
bool sp1_cybt_avrcp_has_tg(void);
bool sp1_cybt_avrcp_caps_valid(void);
bool sp1_cybt_abs_vol_confirmed(void);
// a level went out less than a second ago and has no verdict
bool sp1_cybt_vol_pending(void);
// the same without the limit, its verdict still counts whenever it comes
bool sp1_cybt_vol_in_flight(void);
// level of the headset as last sent or heard, 255 before the first
uint8_t sp1_cybt_headset_pct(void);
// moves on whenever nothing known about that level holds any more, as with every new control channel
uint32_t sp1_cybt_headset_epoch(void);
// moves the slider of a linked phone to our level
int sp1_cybt_tell_phone(uint8_t pct);
bool sp1_cybt_phone_control(void);
// another number for every phone channel, zero without one
uint32_t sp1_cybt_phone_link(void);
sp1_cybt_event_t sp1_cybt_take_event(void);
bool sp1_cybt_take_vol_sync_dirty(void);
void sp1_cybt_set_auto_stream(bool on);
int sp1_cybt_auto_pair(void);
void sp1_cybt_stop_find(void);
// buttons and level of the headset with the stock image, level of the phone with the one before it or 255,
// the level a headset set itself with our image, which is no turn of a dial when it came as a command,
// and the level of our last command once the headset took it
void sp1_cybt_set_tg_cbs(void (*on_media)(uint16_t opcode),
			 void (*on_vol_pct)(uint8_t pct),
			 void (*on_phone_vol)(uint8_t was, uint8_t pct),
			 void (*on_dial)(uint8_t pct, bool command),
			 void (*on_taken)(uint8_t pct));

#endif
