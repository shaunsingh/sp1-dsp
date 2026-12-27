#ifndef SP1_BTN_H
#define SP1_BTN_H

#include <stdbool.h>
#include <stdint.h>
#include "atmos.h"
#include "spatial.h"
#include "wiced.h"

typedef enum {
	SP1_L1_NONE = 0,
	SP1_L1_PLAY,
	SP1_L1_T1,
	SP1_L1_T2,
	SP1_L1_T3,
	SP1_L1_T4,
	SP1_L1_T1_T4,
	SP1_L1_UNKNOWN,
} sp1_l1_btn_t;

typedef enum {
	SP1_L2_NONE = 0,
	SP1_L2_VOL_UP,
	SP1_L2_VOL_DN,
	SP1_L2_NEXT,
	SP1_L2_PREV,
	SP1_L2_UNKNOWN,
} sp1_l2_btn_t;

typedef enum {
	SP1_BTN_NONE           = 0,
	SP1_BTN_MEDIA_PLAY     = 1U << 0,
	SP1_BTN_MEDIA_NEXT     = 1U << 1,
	SP1_BTN_MEDIA_PREV     = 1U << 2,
	SP1_BTN_VOL_UP         = 1U << 3,
	SP1_BTN_VOL_DN         = 1U << 4,
	SP1_BTN_VOL_REL        = 1U << 5,
	SP1_BTN_TOGGLE_SPATIAL = 1U << 6,
	SP1_BTN_TOGGLE_LOUD    = 1U << 7,
	SP1_BTN_CYCLE_PROFILE  = 1U << 8,
	SP1_BTN_TOGGLE_FADERS  = 1U << 9,
	SP1_BTN_DFU            = 1U << 10,
	SP1_BTN_SYSTEM_OFF     = 1U << 11,
	SP1_BTN_DYSON_ANC      = 1U << 12,
	SP1_BTN_DYSON_EQ       = 1U << 13,
	SP1_BTN_DYSON_FAN      = 1U << 14,
	SP1_BTN_REW            = 1U << 15,
	SP1_BTN_FF             = 1U << 16,
	SP1_BTN_SCRUB_END      = 1U << 17,
	SP1_BTN_PAIR           = 1U << 18,
	SP1_BTN_USB_MODE       = 1U << 19,
	SP1_BTN_INPUT          = 1U << 20,
	SP1_BTN_OUTPUT         = 1U << 21,
	SP1_BTN_PAIR_PHONE     = 1U << 22,
	SP1_BTN_SAVER          = 1U << 23,
} sp1_btn_evt_t;

#define SP1_LED_HALF_PCT       32U
#define SP1_LED_ACTIVE_PCT     100U
#define SP1_LED_FLASH_MS       360U
#define SP1_LED_FLASH_HALF_MS  90U
#define SP1_LED_ALERT_MS       900U
#define SP1_LED_ALERT_HALF_MS  150U
#define SP1_PRESET_OVERLAY_MS  1800U
#define SP1_SAVER_WAKE_MS      SP1_PRESET_OVERLAY_MS

typedef struct {
	bool on;
	bool awake;
	uint32_t wake_ms;
} sp1_saver_t;

static inline void sp1_saver_set(sp1_saver_t *s, bool on)
{
	s->on = on;
	s->awake = false;
}

static inline void sp1_saver_wake(sp1_saver_t *s, uint32_t now_ms)
{
	if (!s->on) return;
	s->awake = true;
	s->wake_ms = now_ms;
}

// true while leds should be driven: saver off, or inside a setting-change wake window
static inline bool sp1_saver_leds_on(sp1_saver_t *s, uint32_t now_ms)
{
	if (!s->on) return true;
	if (s->awake && (uint32_t)(now_ms - s->wake_ms) >= SP1_SAVER_WAKE_MS) {
		s->awake = false;
	}
	return s->awake;
}

// suppress idle side visualizers and battery bars whenever light saver is enabled
static inline bool sp1_saver_idle_side(const sp1_saver_t *s)
{
	return !s->on;
}

typedef enum {
	SP1_TOP_STEADY = 0,
	SP1_TOP_PRESET,
	SP1_TOP_BAR,
	SP1_TOP_SELECT,
	SP1_TOP_FLASH,
	SP1_TOP_ALERT,
} sp1_top_mode_t;

typedef struct {
	uint8_t last_id;
	uint32_t last_ms;
} sp1_cycle_state_t;

static inline bool sp1_cycle_in_burst(sp1_cycle_state_t *st, uint8_t id, uint32_t now_ms)
{
	bool in_burst = (st->last_id == id) &&
			((uint32_t)(now_ms - st->last_ms) < SP1_PRESET_OVERLAY_MS);

	st->last_id = id;
	st->last_ms = now_ms;
	return in_burst;
}

// settled press on a control with an off state resets straight to off
static inline bool sp1_cycle_should_reset(sp1_cycle_state_t *st, uint8_t id,
					  bool is_active, uint32_t now_ms)
{
	bool in_burst = sp1_cycle_in_burst(st, id, now_ms);

	return is_active && !in_burst;
}

// a bed in the terms of the stereo spatial modes
static inline sp1_spatial_mode_t sp1_bed_spatial(sp1_atmos_binaural_mode_t mode, sp1_atmos_target_t target)
{
	if (mode == SP1_ATMOS_OFF) return SP1_SPATIAL_OFF;
	return target == SP1_ATMOS_TARGET_APPLE ? SP1_SPATIAL_APPLE : SP1_SPATIAL_DOLBY;
}

static inline uint8_t sp1_spatial_level(sp1_spatial_mode_t mode)
{
	return mode == SP1_SPATIAL_OFF ? 0U : mode == SP1_SPATIAL_DOLBY ? 2U : 1U;
}

static inline sp1_spatial_mode_t sp1_spatial_next(sp1_spatial_mode_t cur)
{
	return cur == SP1_SPATIAL_OFF ? SP1_SPATIAL_APPLE :
	       cur == SP1_SPATIAL_APPLE ? SP1_SPATIAL_DOLBY : SP1_SPATIAL_OFF;
}

static inline uint8_t sp1_led_gamma(uint32_t level)
{
	// gamma 2.2, interpolated in 32 steps
	static const uint8_t duty[] = {
		0, 0, 0, 1, 1, 2, 3, 4, 5, 6, 8, 10, 12, 14, 16, 19, 22,
		25, 28, 32, 36, 40, 44, 48, 53, 58, 63, 69, 75, 81, 87, 93, 100
	};
	if (level >= 256U) return 100;
	uint32_t i = level / 8U;
	return (uint8_t)(duty[i] + ((duty[i + 1] - duty[i]) * (level % 8U) + 4U) / 8U);
}

static inline void sp1_led_compute_bt_sweep(uint8_t out[4], uint32_t now_ms)
{
	uint32_t phase = now_ms % 600U;
	for (uint32_t i = 0; i < 4; ++i) {
		// Time since the last pass in either direction
		uint32_t a = (phase + 600U - 100U * i) % 600U;
		uint32_t b = (phase + 100U * i) % 600U;
		uint32_t age = a < b ? a : b;
		uint32_t lead = 600U - (a > b ? a : b);
		uint32_t tail = age < 250U ? 256U - age * 256U / 250U : 0U;
		uint32_t head = lead < 100U ? 256U - lead * lead * 256U / 10000U : 0U;
		out[i] = sp1_led_gamma(head > tail ? head : tail);
	}
}

typedef struct {
	cybt_state_t state;
	uint32_t start;
	bool pulsing;
} sp1_bt_led_t;

static inline bool sp1_led_bt(sp1_bt_led_t *led, cybt_state_t state, uint32_t now, uint8_t out[4])
{
	if (state != led->state && !(cybt_audio_up(state) && cybt_audio_up(led->state))) {
		led->start = now;
		led->pulsing = cybt_audio_up(state);
	}
	led->state = state;
	uint32_t elapsed = now - led->start;
	if (cybt_searching(state)) {
		uint32_t phase = state == CYBT_STATE_SCANNING ? elapsed : (elapsed % 450U) * 4U / 3U;
		sp1_led_compute_bt_sweep(out, phase);
		return true;
	}
	if (elapsed >= 1200U) led->pulsing = false;
	if (!led->pulsing) return false;
	uint32_t t = elapsed < 600U ? elapsed : 1200U - elapsed;
	uint8_t duty = sp1_led_gamma(t * 256U / 600U);
	for (unsigned i = 0; i < 4; ++i) out[i] = duty;
	return true;
}

// a pairing that waits for the controller holds the first led dim, the sweep means that one really looks around
static inline bool sp1_led_side(sp1_bt_led_t *led, cybt_state_t state, bool pending, bool phone, uint32_t now, uint8_t out[4])
{
	const bool show = sp1_led_bt(led, state, now, out);

	if (pending) {
		out[0] = SP1_LED_HALF_PCT;
		out[1] = out[2] = out[3] = 0U;
		return true;
	}
	if (!phone || cybt_searching(state)) return show;
	sp1_led_compute_bt_sweep(out, now);
	return true;
}

static inline void sp1_led_compute_top(uint8_t out[4], sp1_top_mode_t mode,
				       uint8_t spatial_level, bool loud_on,
				       bool bypass, bool faders_on,
				       uint8_t slot, uint8_t bar_count,
				       uint32_t flash_elapsed_ms)
{
	uint8_t spatial_duty = spatial_level == 1U ? SP1_LED_HALF_PCT :
			       (spatial_level >= 2U ? SP1_LED_ACTIVE_PCT : 0U);

	out[0] = out[1] = out[2] = out[3] = 0U;
	switch (mode) {
	case SP1_TOP_PRESET:
		if (!bypass && slot < 4U) {
			out[slot] = SP1_LED_ACTIVE_PCT;
		}
		break;
	case SP1_TOP_BAR:
		for (uint8_t i = 0U; i < 4U && i < bar_count; i++) {
			out[i] = SP1_LED_ACTIVE_PCT;
		}
		break;
	case SP1_TOP_SELECT:
		if (bar_count >= 1U && bar_count <= 4U) {
			out[bar_count - 1U] = SP1_LED_ACTIVE_PCT;
		}
		break;
	case SP1_TOP_ALERT:
	case SP1_TOP_FLASH: {
		const bool alert = mode == SP1_TOP_ALERT;
		const uint32_t half = alert ? SP1_LED_ALERT_HALF_MS : SP1_LED_FLASH_HALF_MS;
		bool on = (flash_elapsed_ms < (alert ? SP1_LED_ALERT_MS : SP1_LED_FLASH_MS)) &&
			  (((flash_elapsed_ms / half) & 1U) == 0U);
		uint8_t duty = on ? SP1_LED_ACTIVE_PCT : 0U;

		out[0] = out[1] = out[2] = out[3] = duty;
		break;
	}
	case SP1_TOP_STEADY:
	default:
		out[0] = spatial_duty;
		out[1] = loud_on ? SP1_LED_ACTIVE_PCT : 0U;
		out[2] = (!bypass && slot < 4U) ? SP1_LED_ACTIVE_PCT : 0U;
		out[3] = faders_on ? SP1_LED_ACTIVE_PCT : 0U;
		break;
	}
}

// returns 0=none, 1=volume, 2=fader (most-recent interaction wins)
static inline uint8_t sp1_side_bar_pick(bool vol_active, uint32_t vol_stamp_ms,
					bool fader_active, uint32_t fader_stamp_ms)
{
	if (vol_active && fader_active) {
		return ((int32_t)(vol_stamp_ms - fader_stamp_ms) >= 0) ? 1U : 2U;
	}
	if (vol_active) return 1U;
	if (fader_active) return 2U;
	return 0U;
}

#define SP1_BTN_OFF_MS         3000U
#define SP1_BTN_DFU_MS         3000U
#define SP1_SCRUB_MS           350U
// function doubles as modifier; reserve longer window for chords
#define SP1_FN_SOLO_MS         550U
// function has no debounce of its own, anything shorter is a bounce
#define SP1_FN_TAP_MIN_MS      30U
#define SP1_PAIR_MS            2000U
#define SP1_VOL_STEP_DB        (62.0f / 16.0f)
#define SP1_VOL_RPT_DELAY_MS   400U
#define SP1_VOL_RPT_PERIOD_MS  125U

static inline bool sp1_repeat_due(uint32_t now, uint32_t start, uint32_t *next)
{
	uint32_t age = now - start;
	uint32_t target = *next ? *next : SP1_VOL_RPT_DELAY_MS;
	if (age < target) return false;
	target += SP1_VOL_RPT_PERIOD_MS;
	if (target <= age) target = age + SP1_VOL_RPT_PERIOD_MS;
	*next = target;
	return true;
}

static inline sp1_top_mode_t sp1_overlay_mode(sp1_top_mode_t mode, uint32_t elapsed_ms)
{
	uint32_t duration = mode == SP1_TOP_FLASH ? SP1_LED_FLASH_MS :
			    mode == SP1_TOP_ALERT ? SP1_LED_ALERT_MS : SP1_PRESET_OVERLAY_MS;
	return elapsed_ms < duration ? mode : SP1_TOP_STEADY;
}

typedef struct {
	sp1_l1_btn_t l1_prev, l1_cand;
	uint8_t l1_cnt;
	sp1_l2_btn_t l2_prev, l2_cand;
	uint8_t l2_cnt;
	sp1_l2_btn_t vol_held;
	uint32_t since, off_hold_ms;
	sp1_l2_btn_t side;     // next or prev went down under fn
	uint32_t side_since;
	bool armed, fn_prev, locked, fired, scrubbing, chord_fired;
	bool fn_used;          // another key was down since function went down
} sp1_btn_state_t;

static inline void sp1_btn_init(sp1_btn_state_t *st)
{
	*st = (sp1_btn_state_t){0};
}

// ratiometric 12-bit thresholds (refsel=vdd/4, gain=1/4 -> full scale 4096)
#define SP1_L1_NONE_MAX        120
#define SP1_L1_T4_MID          1420
#define SP1_L1_HYST            10
#define SP1_L2_NONE_MAX        227

static inline sp1_l1_btn_t sp1_btn_decode_l1(int16_t raw)
{
	if (raw < SP1_L1_NONE_MAX) return SP1_L1_NONE;
	if (raw <= 348) return SP1_L1_T1;
	if (raw <= 552) return SP1_L1_T2;
	if (raw >= 737 && raw <= 901) return SP1_L1_T3;
	if (raw >= 1300 && raw <= SP1_L1_T4_MID) return SP1_L1_T4;
	if (raw >= (SP1_L1_T4_MID + 1) && raw <= 1528) return SP1_L1_T1_T4;
	if (raw >= 1925 && raw <= 2105) return SP1_L1_PLAY;
	return SP1_L1_NONE;
}

static inline sp1_l2_btn_t sp1_btn_decode_l2(int16_t raw)
{
	if (raw < SP1_L2_NONE_MAX) return SP1_L2_NONE;
	if (raw < 635) return SP1_L2_PREV;
	if (raw < 1077) return SP1_L2_VOL_DN;
	if (raw < 1701) return SP1_L2_NEXT;
	if (raw <= 2165) return SP1_L2_VOL_UP;
	return SP1_L2_NONE;
}

static inline uint32_t sp1_btn_step(sp1_btn_state_t *st, int16_t raw_l1, int16_t raw_l2,
				    bool fn, uint32_t now_ms)
{
	uint32_t ev = 0U;
	sp1_l1_btn_t l1_raw = sp1_btn_decode_l1(raw_l1);
	sp1_l2_btn_t l2_raw = sp1_btn_decode_l2(raw_l2);

	// unrecognised combination is neither release nor function alone
	if (!l1_raw && raw_l1 >= SP1_L1_NONE_MAX) l1_raw = SP1_L1_UNKNOWN;
	if (!l2_raw && raw_l2 >= SP1_L2_NONE_MAX) l2_raw = SP1_L2_UNKNOWN;

	// +-10 lsb schmitt hysteresis around the t4 / t1+t4 midpoint
	if (raw_l1 >= (SP1_L1_T4_MID - SP1_L1_HYST) && raw_l1 <= (SP1_L1_T4_MID + SP1_L1_HYST)) {
		sp1_l1_btn_t prior = st->l1_prev ? st->l1_prev : st->l1_cand;
		if (prior == SP1_L1_T4 || prior == SP1_L1_T1_T4) l1_raw = prior;
	}

	// 2-sample debounce ignores mid-transition ladder values
	if (l1_raw == st->l1_cand) {
		if (st->l1_cnt < 2U) st->l1_cnt++;
	} else {
		st->l1_cand = l1_raw;
		st->l1_cnt = 1U;
	}
	if (l2_raw == st->l2_cand) {
		if (st->l2_cnt < 2U) st->l2_cnt++;
	} else {
		st->l2_cand = l2_raw;
		st->l2_cnt = 1U;
	}
	sp1_l1_btn_t l1 = (st->l1_cnt >= 2U) ? st->l1_cand : st->l1_prev;
	sp1_l2_btn_t l2 = (st->l2_cnt >= 2U) ? st->l2_cand : st->l2_prev;

	if (!st->armed) {
		st->armed = !fn && raw_l1 < SP1_L1_NONE_MAX && raw_l2 < SP1_L2_NONE_MAX &&
			    st->l1_cnt >= 2U && st->l2_cnt >= 2U;
		return 0U;
	}

	bool l2_vol = (l2 == SP1_L2_VOL_UP || l2 == SP1_L2_VOL_DN);
	bool l2_prev_vol = (st->l2_prev == SP1_L2_VOL_UP || st->l2_prev == SP1_L2_VOL_DN);
	bool l2_nonvol = l2 != SP1_L2_NONE && !l2_vol;
	bool l2_prev_nonvol = st->l2_prev != SP1_L2_NONE && !l2_prev_vol;
	bool idle = !fn && !l1 && !l2;
	bool l1_idle = !fn && !l1 && !l2_nonvol;
	// decouple vol+/- from l1/fn hold and scrub state
	bool changed = fn != st->fn_prev || l1 != st->l1_prev || l2_nonvol != l2_prev_nonvol;
	bool dfu = l1 == SP1_L1_T1_T4;
	bool pair = fn && l1 == SP1_L1_PLAY;
	bool prev_dfu = st->l1_prev == SP1_L1_T1_T4;
	bool prev_pair = st->fn_prev && st->l1_prev == SP1_L1_PLAY;
	bool new_chord = (dfu && !prev_dfu) || (pair && !prev_pair);
	// the volume keys do not lock a hold, so a tap has to look for them itself
	if (l1 || l2 || l1_raw || l2_raw || st->l2_prev) st->fn_used = true;
	if (changed) {
		if (st->scrubbing && !l2_nonvol) {
			ev |= SP1_BTN_SCRUB_END;
			if (!l1_idle) st->fired = false;
		} else if (st->scrubbing && l2_nonvol) {
			ev |= SP1_BTN_SCRUB_END;
		}
		if (l1_idle && !st->locked && !st->fired && !st->fn_prev) {
			// commit face taps on solo release so two-key chords never misfire
			if (st->l1_prev == SP1_L1_T1) ev |= SP1_BTN_TOGGLE_SPATIAL;
			if (st->l1_prev == SP1_L1_T2) ev |= SP1_BTN_TOGGLE_LOUD;
			if (st->l1_prev == SP1_L1_T3) ev |= SP1_BTN_CYCLE_PROFILE;
			if (st->l1_prev == SP1_L1_T4) ev |= SP1_BTN_TOGGLE_FADERS;
			if (st->l1_prev == SP1_L1_PLAY) ev |= SP1_BTN_MEDIA_PLAY;
		}
		if (l1_idle && !st->locked && !st->fired && !st->chord_fired && !st->fn_used && st->fn_prev &&
		    st->l1_prev == SP1_L1_NONE && st->side == SP1_L2_NONE &&
		    now_ms - st->since >= SP1_FN_TAP_MIN_MS && now_ms - st->since < SP1_FN_SOLO_MS)
			ev |= SP1_BTN_SAVER;
		st->scrubbing = false;
		st->since = now_ms;
		if (new_chord) {
			st->fired = false;
		}
		if (idle || l1_idle) {
			st->locked = false;
			st->fired = false;
			st->chord_fired = false;
		} else if (st->fn_prev || st->l1_prev || l2_prev_nonvol || l2_nonvol ||
			   l1 == SP1_L1_UNKNOWN || dfu || (fn && l1)) {
			st->locked = true;
		}
		if (fn && !l2_nonvol && !st->chord_fired &&
		    (l1 != st->l1_prev || fn != st->fn_prev)) {
			switch (l1) {
			case SP1_L1_T1: ev |= SP1_BTN_USB_MODE; st->chord_fired = true; break;
			case SP1_L1_T2: ev |= SP1_BTN_DYSON_ANC; st->chord_fired = true; break;
			case SP1_L1_T3: ev |= SP1_BTN_DYSON_EQ; st->chord_fired = true; break;
			case SP1_L1_T4: ev |= SP1_BTN_DYSON_FAN; st->chord_fired = true; break;
			default: break;
			}
		} else if (l1 != st->l1_prev && l1 == SP1_L1_NONE) {
			st->chord_fired = false;
		}
	}
	// drive countdown from debounced state, not single adc outliers
	uint32_t age = now_ms - st->since;
	bool power_hold = !st->locked && !fn && l1 == SP1_L1_T4 && !l2_nonvol;
	st->off_hold_ms = power_hold ? age : 0U;
	// pending release or chord outranks hold deadline
	if (!st->fired && !l2_nonvol && l1_raw == l1 && (l2_vol || l2_raw == l2)) {
		if (dfu && age >= SP1_BTN_DFU_MS) ev |= SP1_BTN_DFU;
		else if (pair && age >= SP1_PAIR_MS) ev |= SP1_BTN_PAIR;
		else if (power_hold && age >= SP1_BTN_OFF_MS) ev |= SP1_BTN_SYSTEM_OFF;
		else if (!st->locked && ((fn && age >= SP1_FN_SOLO_MS) ||
					 (l1 == SP1_L1_PLAY && age >= SP1_SCRUB_MS))) {
			st->scrubbing = true;
			ev |= fn ? SP1_BTN_FF : SP1_BTN_REW;
		}
		if (ev & (SP1_BTN_DFU | SP1_BTN_PAIR | SP1_BTN_SYSTEM_OFF | SP1_BTN_REW | SP1_BTN_FF))
			st->fired = true;
	}
	if (!fn) st->fn_used = false;
	st->fn_prev = fn;
	st->l1_prev = l1;

	// fn with next or prev acts on release so the long press can still take over
	if (st->side != SP1_L2_NONE) {
		if (l1) {
			st->side = SP1_L2_NONE;
		} else if (l2 != st->side) {
			if (l2 == SP1_L2_NONE) ev |= st->side == SP1_L2_NEXT ? SP1_BTN_INPUT : SP1_BTN_OUTPUT;
			st->side = SP1_L2_NONE;
		} else if (l2 == SP1_L2_NEXT && fn && l2_raw == l2 && now_ms - st->side_since >= SP1_PAIR_MS) {
			ev |= SP1_BTN_PAIR_PHONE;
			st->side = SP1_L2_NONE;
		}
	}
	if (l2 != st->l2_prev) {
		if (fn && !l1 && st->l2_prev == SP1_L2_NONE && (l2 == SP1_L2_NEXT || l2 == SP1_L2_PREV)) {
			st->side = l2;
			st->side_since = now_ms;
		}
		if (st->vol_held != SP1_L2_NONE) {
			st->vol_held = SP1_L2_NONE;
			ev |= SP1_BTN_VOL_REL;
		}
		if (!fn) {
			switch (l2) {
			case SP1_L2_NEXT:   ev |= SP1_BTN_MEDIA_NEXT; break;
			case SP1_L2_PREV:   ev |= SP1_BTN_MEDIA_PREV; break;
			case SP1_L2_VOL_UP: st->vol_held = SP1_L2_VOL_UP; ev |= SP1_BTN_VOL_UP; break;
			case SP1_L2_VOL_DN: st->vol_held = SP1_L2_VOL_DN; ev |= SP1_BTN_VOL_DN; break;
			default: break;
			}
		}
	}
	st->l2_prev = l2;
	return ev;
}

// linear pot conditioning (ratiometric 12-bit full scale 4096)
#define SP1_FADER_RAW_MIN   68
#define SP1_FADER_RAW_MAX   4015
#define SP1_FADER_INVERT    0
#define SP1_FADER_DEADBAND  0.015f
#define SP1_FADER_SNAP_LO   0.04f
#define SP1_FADER_SNAP_HI   0.96f
#define SP1_FADER_EMA_ALPHA 0.35f
#define SP1_FADER_PICKUP    0.04f

typedef struct {
	int16_t hist[3];
	uint8_t h_idx;
	bool inited, caught;
	float ema;
	float val;
	float anchor;
} sp1_fader_t;

typedef enum {
	SP1_FADER_IDLE = 0,
	SP1_FADER_LOCKED,
	SP1_FADER_MOVED,
} sp1_fader_evt_t;

static inline int16_t sp1_med3(int16_t a, int16_t b, int16_t c)
{
	if (a > b) { int16_t t = a; a = b; b = t; }
	if (b > c) { b = c; }
	return (a > b) ? a : b;
}

static inline float sp1_fader_norm(int16_t raw)
{
	float u = (float)(raw - SP1_FADER_RAW_MIN) / (float)(SP1_FADER_RAW_MAX - SP1_FADER_RAW_MIN);
	if (u < 0.0f) u = 0.0f;
	if (u > 1.0f) u = 1.0f;
#if SP1_FADER_INVERT
	u = 1.0f - u;
#endif
	return u;
}

static inline float sp1_fader_snap(float u)
{
	if (u < SP1_FADER_SNAP_LO) return 0.0f;
	if (u > SP1_FADER_SNAP_HI) return 1.0f;
	return u;
}

static inline bool sp1_fader_step(sp1_fader_t *f, int16_t raw, float *out)
{
	if (!f->inited) {
		f->hist[0] = f->hist[1] = f->hist[2] = raw;
		f->h_idx = 0U;
		f->ema = sp1_fader_norm(raw);
		f->val = sp1_fader_snap(f->ema);
		f->inited = true;
		*out = f->val;
		return false;
	}

	f->hist[f->h_idx] = raw;
	f->h_idx = (uint8_t)((f->h_idx + 1U) % 3U);
	int16_t m = sp1_med3(f->hist[0], f->hist[1], f->hist[2]);
	float u = sp1_fader_norm(m);
	f->ema += SP1_FADER_EMA_ALPHA * (u - f->ema);
	float v = sp1_fader_snap(f->ema);
	float d = v - f->val;
	if (d < 0.0f) d = -d;
	if (v == f->val || (d < SP1_FADER_DEADBAND && v != 0.0f && v != 1.0f)) {
		return false;
	}
	f->val = v;
	*out = v;
	return true;
}

// a parked fader must travel before it takes over, measured before the ends snap
static inline void sp1_fader_park(sp1_fader_t *f)
{
	f->caught = false;
	f->anchor = f->ema;
}

// f1 is always live, tone_on covers f2..f4
static inline bool sp1_fader_live(uint8_t idx, bool tone_on) { return idx == 0U || tone_on; }

static inline void sp1_fader_park_tone(sp1_fader_t f[4])
{
	for (uint8_t i = 1U; i < 4U; i++) sp1_fader_park(&f[i]);
}

static inline sp1_fader_evt_t sp1_fader_poll(sp1_fader_t *f, int16_t raw, bool live, float *out)
{
	bool initial = !f->inited;

	// one bad first sample would anchor it far off, and the good ones after that would pass for travel
	if (initial) {
		f->hist[f->h_idx++] = raw;
		if (f->h_idx < 3U) return SP1_FADER_IDLE;
		raw = sp1_med3(f->hist[0], f->hist[1], f->hist[2]);
	}
	bool moved = sp1_fader_step(f, raw, out);

	if (initial) sp1_fader_park(f);
	if (!live) return moved ? SP1_FADER_LOCKED : SP1_FADER_IDLE;
	if (!f->caught) {
		float d = f->ema - f->anchor;
		if (d < 0.0f) d = -d;
		if (d < SP1_FADER_PICKUP) return SP1_FADER_IDLE;
		// the last bit of travel may sit inside the deadband
		f->caught = true;
		f->val = *out = sp1_fader_snap(f->ema);
		return SP1_FADER_MOVED;
	}
	return moved ? SP1_FADER_MOVED : SP1_FADER_IDLE;
}

#endif
