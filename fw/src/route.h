#ifndef SP1_ROUTE_H
#define SP1_ROUTE_H

#include "nvs.h"
#include <math.h>

static inline sp1_output_mode_t sp1_route(uint8_t mode, cybt_state_t state, bool hp)
{
	if (mode == SP1_OUT_BT_TX && cybt_audio_up(state)) return SP1_OUT_BT_TX;
	if (mode == SP1_OUT_HP || mode == SP1_OUT_SPK) return (sp1_output_mode_t)mode;
	return hp ? SP1_OUT_HP : SP1_OUT_SPK;
}

typedef enum { SP1_IN_AUTO = 0, SP1_IN_USB, SP1_IN_BT, SP1_IN_COUNT } sp1_input_mode_t;

// A streaming computer wins over a playing phone, silence on both sides changes nothing
static inline bool sp1_input_bt(uint8_t mode, bool usb, bool phone, bool was)
{
	if (mode != SP1_IN_AUTO) return mode == SP1_IN_BT;
	return !usb && (phone || was);
}

// What a phone holds its picture back by, tenths of a millisecond:
// 300 ms of input buffer and 8 ms to the codecs, or that plus our sbc queue and the headset itself
static inline uint16_t sp1_phone_delay(sp1_output_mode_t route) { return route == SP1_OUT_BT_TX ? 5040U : 3080U; }

// Phone sliders move by the same step from where we are, the first reading after a connect may only turn down
static inline float sp1_phone_vol_db(float vol_db, uint8_t was, uint8_t pct)
{
	if (was > 100U) return fminf(vol_db, -62.0f + (float)pct * 0.62f);
	return fmaxf(-62.0f, fminf(0.0f, vol_db + ((float)pct - (float)was) * 0.62f));
}

static inline bool sp1_pair_exits(uint8_t mode, cybt_state_t state)
{
	return mode == SP1_OUT_BT_TX && (cybt_audio_up(state) || cybt_searching(state));
}

static inline bool sp1_usb_mute(unsigned kind, int16_t q8, bool mute, bool pending)
{
	if (kind & 2U) return pending;
	if ((kind & 1U) && q8 > -62 * 256) return false;
	return mute;
}

// Round the remote gain up and trim the fractional step locally
static inline uint8_t sp1_bt_pct(float db)
{
	if (!(db > -62.0f)) return 0;
	if (db >= 0.0f) return 100;
	return (uint8_t)ceilf((db + 62.0f) * (100.0f / 62.0f));
}

static inline bool sp1_plug_leaves_bt(bool bt_mode, bool prev_det_valid)
{
	return bt_mode && prev_det_valid;
}

// headphones plugged in while the level still belongs to the bt headset leave it alone, the route change caps it
static inline float sp1_plug_vol_db(float vol_db, uint8_t route, float cap_db)
{
	return route == SP1_OUT_BT_TX ? vol_db : fminf(vol_db, cap_db);
}

static inline float sp1_bt_trim_db(float db, uint8_t pct, bool pending)
{
	if (pending) return fminf(db, 0.0f);
	return db + (100.0f - (float)pct) * 0.62f;
}

// Digital trim against the headphone's actual pct, so the q8 round trip never attenuates twice
// A command on its way changes nothing: the remote is about to be at last_pct, dropping back meanwhile would saw the level
// An unknown remote level counts as full: whatever the headset does, the result stays at or under hw_db,
// and past the top of its scale the unused reserve still comes back instead of being stranded
static inline float sp1_bt_effective_trim_db(float hw_db, bool confirmed, bool pending,
					     uint8_t last_pct, float reserve_db)
{
	const float cap = fmaxf(0.0f, reserve_db);
	(void)pending;
	if (!confirmed || last_pct > 100U) return fminf(hw_db, cap);
	return fminf(sp1_bt_trim_db(hw_db, last_pct, false), cap);
}

// The percentage the trim counts on: a level of ours that waits for its turn or is on the air already is the one,
// stepping the trim to the level before it would be heard and taken back right after
// a headset that was just turned by hand is where its dial left it
static inline uint8_t sp1_bt_trim_pct(bool on_way, bool dialled, uint8_t sent_pct, uint8_t last_pct)
{
	return on_way && !dialled ? sent_pct : last_pct;
}

// a level goes out at once after a rest, on a new channel and for a mute, a drag sends its latest one every so often
#define SP1_BT_VOL_COALESCE_MS 60U

static inline bool sp1_bt_vol_due(uint8_t pct, uint8_t last_pct, uint32_t since_ms)
{
	return pct == 0U || last_pct > 100U || since_ms >= SP1_BT_VOL_COALESCE_MS;
}

// quantization noise rides on the signal, keep the encoder input under full scale
// joint stereo at bitpool 51 is the coarser of the two sbc modes
#define SP1_BT_CEILING_DB      (-1.5f)
#define SP1_BT_CEILING_JS51_DB (-3.0f)

static inline float sp1_bt_codec_ceiling_db(bool js51)
{
	return js51 ? SP1_BT_CEILING_JS51_DB : SP1_BT_CEILING_DB;
}

static inline float sp1_bt_ceiling_db(float trim_db, float reserve_db, float ceiling_db)
{
	return fminf(trim_db, fmaxf(0.0f, reserve_db) + ceiling_db);
}

// Surround beds are mixed 10 to 15 db under music, the difference goes on top of the volume over bt
// It fades in with the volume so a low setting stays low, and lifts the average only:
// peaks meet the lookahead ceiling, so full volume is never hotter than mastered music at full volume
#define SP1_CINEMA_DB 9.0f

static inline float sp1_cinema_db(float vol_db, unsigned channels, bool adaptive)
{
	if (channels <= 2U || adaptive) return 0.0f;
	return SP1_CINEMA_DB * fmaxf(0.0f, fminf(1.0f, (vol_db + 30.0f) * (1.0f / 18.0f)));
}

// A headset with its own limiter often sits at full volume, no other listener should inherit that
// Leaving bt drops to the plug cap, the same peer gets its level back, a new peer starts at the cap
static inline float sp1_route_vol_db(float vol_db, uint8_t from, uint8_t to, bool known_peer,
				     float saved_db, float cap_db)
{
	if (to == SP1_OUT_BT_TX && from != SP1_OUT_BT_TX) {
		if (!known_peer) return fminf(vol_db, cap_db);
		return saved_db <= 0.0f ? saved_db : vol_db;
	}
	if (from == SP1_OUT_BT_TX && to != SP1_OUT_BT_TX) return fminf(vol_db, cap_db);
	return vol_db;
}

// The headset moved its own level: follow by the same step from where we are
// Its scale only spans the volume minus the reserve, an absolute reading would drop the whole reserve on one press
static inline float sp1_bt_remote_vol_db(float vol_db, uint8_t was, uint8_t pct, float reserve_db, unsigned channels, bool adaptive)
{
	float db;
	if (was <= 100U) {
		db = vol_db + ((float)pct - (float)was) * 0.62f;
	} else {
		db = -62.0f + (float)pct * 0.62f - fmaxf(0.0f, reserve_db);
		db -= sp1_cinema_db(db, channels, adaptive);
	}
	return fmaxf(-62.0f, fminf(0.0f, db));
}

// A command of the headset is absolute: the volume lands where the level we would send is exactly that one
// hw_db is what the volume asks of the headset now, the step below keeps rounding from adding a percent
static inline float sp1_bt_command_vol_db(float vol_db, float hw_db, uint8_t pct)
{
	const float db = vol_db + (-62.0f + (float)pct * 0.62f - hw_db) - 1.0f / 256.0f;

	return fmaxf(-62.0f, fminf(0.0f, db));
}

// how long a headset that was just turned by hand is not sent a level
#define SP1_DIAL_HOLD_MS 350U

// volume keys for a turn of the headset dial, up is positive: a key moves a computer by a sixteenth
// rounding of a level we sent stays within three percent and is no turn
static inline int sp1_dial_taps(uint8_t was, uint8_t pct)
{
	const int step = (int)pct - (int)was, size = step < 0 ? -step : step;

	if (size <= 3) return 0;
	const int taps = size < 9 ? 1 : 2;

	return step < 0 ? -taps : taps;
}

// unplugged idle auto system-off after 20 min with no active stream or user input
#define SP1_IDLE_OFF_MS 1200000U

typedef struct {
	bool armed;
	uint32_t since_ms;
} sp1_idle_off_t;

static inline bool sp1_idle_off_due(sp1_idle_off_t *s, uint32_t now_ms,
				    bool vbus, bool usb_stream, bool phone_stream,
				    bool input_activity)
{
	if (vbus || usb_stream || phone_stream || input_activity) {
		s->armed = false;
		s->since_ms = now_ms;
		return false;
	}
	if (!s->armed) {
		s->armed = true;
		s->since_ms = now_ms;
		return false;
	}
	return (uint32_t)(now_ms - s->since_ms) >= SP1_IDLE_OFF_MS;
}

#endif
