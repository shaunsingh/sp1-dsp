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

static inline float sp1_bt_trim_db(float db, uint8_t pct, bool pending)
{
	if (pending) return fminf(db, 0.0f);
	return db + (100.0f - (float)pct) * 0.62f;
}

// Compute digital trim against the headphone's actual pct (prevents Q8 round-trip pct+1 double attenuation)
static inline float sp1_bt_effective_trim_db(float hw_db, bool confirmed, bool pending,
					     uint8_t last_pct, float reserve_db)
{
	if (!confirmed || pending || last_pct > 100U) return fminf(hw_db, 0.0f);
	return fminf(sp1_bt_trim_db(hw_db, last_pct, false), fmaxf(0.0f, reserve_db));
}

#endif
