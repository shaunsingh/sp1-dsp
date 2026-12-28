#ifndef SP1_HEADROOM_H
#define SP1_HEADROOM_H

#include "biquad.h"
#include "hot.h"
#include "peq.h"
#include "spatial.h"
#include "loudness.h"
#include "data/presets.h"
#include <math.h>

// least attenuated slot defines common bypass reference
// keep extra level matching attenuation local to wet bank
static inline float sp1_clamp_floor(float floor_db)
{
	if (!isfinite(floor_db) || floor_db < 0.0f) return 0.0f;
	return floor_db > 24.0f ? 24.0f : floor_db;
}

static inline float sp1_match_floor_for(const sp1_peq_profile_t *slots, unsigned count)
{
	if (!slots || !count) return 0.0f;
	float floor_db = isfinite(slots[0].preamp_db) ? -slots[0].preamp_db : 0.0f;
	for (unsigned i = 1; i < count; ++i) {
		float cand = isfinite(slots[i].preamp_db) ? -slots[i].preamp_db : 0.0f;
		floor_db = fminf(floor_db, cand);
	}
	return sp1_clamp_floor(floor_db);
}

static inline float sp1_match_floor(void)
{
	return sp1_match_floor_for(g_sp1_default_presets, SP1_NUM_DEFAULT_PRESETS);
}

static inline void sp1_prepare_profile_with_floor(const sp1_peq_profile_t *p, float floor_db,
						  sp1_peq_prepared_t *bank)
{
	sp1_dsp_prepare_peq_profile(p, bank);
	float preamp = fminf(0, p->preamp_db + fmaxf(0.0f, floor_db));
	sp1_dsp_prepare_preamp(bank, preamp);
	// discount preamp already folded into bank->preamp_lin so reserve does not double-attenuate
	bank->peak_db = fmaxf(0.0f, bank->peak_db + preamp);
}

static inline void sp1_prepare_profile(const sp1_peq_profile_t *p, sp1_peq_prepared_t *bank)
{
	sp1_prepare_profile_with_floor(p, sp1_match_floor(), bank);
}

// 10.4 ms both ways, the pace of the loudness filter
#define SP1_INPUT_ALPHA       0.002f
#define SP1_INPUT_BLOCK_ALPHA 0.12f

typedef struct { float current, target, db, held_db; } sp1_input_t;

// what the eq alone needs, loudness follows from this and must not feed back into it
static inline float sp1_base_reserve(float peak, float floor_db)
{
	return fmaxf(fmaxf(0.0f, floor_db), peak + 0.5f);
}

static inline float sp1_input_reserve_with_floor(float peak, float floor_db,
						 const sp1_loudness_state_t *loud)
{
	// Tone boost uses the soft knee instead of ducking the whole track
	return sp1_base_reserve(peak, floor_db) + fmaxf(0.0f, loud->peak_boost_db);
}

// a bt headset plays at the level its own slider shows, the volume with the reserve handed back
static inline float sp1_loudness_level_db(float vol_db, float base_db, bool bt)
{
	return fminf(0.0f, vol_db + (bt ? base_db : 0.0f));
}

static inline float sp1_input_reserve(float peak, const sp1_loudness_state_t *loud)
{
	return sp1_input_reserve_with_floor(peak, sp1_match_floor(), loud);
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

// tone boost rides in the reserve while the codec still has analog gain to hand back
static inline float sp1_tone_reserve(float tone_db, float base_db, float vol_db)
{
	return fminf(fmaxf(0.0f, tone_db), fmaxf(0.0f, -vol_db - base_db));
}

static inline bool sp1_input_fading(const sp1_dsp_pipeline_t *p, const sp1_spatial_state_t *space,
				    const sp1_loudness_state_t *loud)
{
	return loud->ramping || p->profile_xfading || p->bypass_ramping ||
	       space->xfade_pos < SP1_SPATIAL_XFADE_FRAMES;
}

static inline void sp1_input_update_with_floor(sp1_input_t *s, float floor_db,
					       const sp1_dsp_pipeline_t *p,
					       const sp1_spatial_state_t *space,
					       const sp1_loudness_state_t *loud)
{
	s->db = sp1_input_reserve_with_floor(p->peq_peak_db, floor_db, loud);
	float db = s->db;
	if (sp1_input_fading(p, space, loud)) db = fmaxf(db, s->held_db);
	if (db != s->held_db || s->target == 0.0f) {
		s->held_db = db;
		s->target = powf(10.0f, -db * 0.05f);
	}
}

static inline void sp1_input_update(sp1_input_t *s, const sp1_dsp_pipeline_t *p,
                                    const sp1_spatial_state_t *space,
                                    const sp1_loudness_state_t *loud)
{
	sp1_input_update_with_floor(s, sp1_match_floor(), p, space, loud);
}

static inline void sp1_input_trim(sp1_input_t *s, float *lr, size_t frames)
{
	// single precision stalls the slow release about 1.5e-5 short of target, the final 1e-4 snap is at most -80 dbfs
	if (fabsf(s->target - s->current) < 1e-4f) s->current = s->target;
	if (s->current == 1.0f && s->target == 1.0f) return;
	if (s->current == s->target) {
#if defined(__ARM_ARCH_7EM__) && defined(__ARM_FP)
		SP1_ICODE(sp1_scale_stereo_f32)(lr, frames, s->current);
#else
		const float g = s->current;
		for (size_t i = 0; i < frames * 2U; ++i) lr[i] *= g;
#endif
		return;
	}
	// peaks meanwhile belong to the lookahead
	float gain = s->current;
	const float alpha = SP1_INPUT_ALPHA;
	for (size_t i = 0; i < frames; ++i) {
		gain += (s->target - gain) * alpha;
		lr[2*i] *= gain;
		lr[2*i+1] *= gain;
	}
	s->current = gain;
}

// the output trim hands the reserve back, so it follows where the reserve really stands and not where it is headed
// net is the level of both together, want the reserve gain it was made for, once per block after the input trim
static inline float sp1_output_trim(float *net, const sp1_input_t *s, float want, float trim)
{
	const float level = want * trim;

	// a volume move alone and a mute keep their own short ramp
	if (s->current == want || level == 0.0f || *net == 0.0f) *net = level;
	else *net += (level - *net) * SP1_INPUT_BLOCK_ALPHA;
	return s->current == want || level == 0.0f ? trim : *net / s->current;
}

#endif
