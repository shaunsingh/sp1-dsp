#ifndef SP1_CHAIN_H
#define SP1_CHAIN_H

#include "ahead.h"
#include "atmos.h"
#include "controls.h"
#include "headroom.h"
#include "loudness.h"
#include "peq.h"
#include "spatial.h"

#include <stdbool.h>
#include <stdint.h>

// everything between a 64 frame stereo block and the output samples, the same on every host
// a host brings the input, the clock and the volume of its output, nothing here allocates, locks or waits

// 43 ms at the dither floor outlasts every filter tail and the 22 ms room of the dolby monitors
#define SP1_GATE_BLOCKS 32U
// 16 ms for a volume step over bt, about what the loudness filter and the reserve take
#define SP1_TRIM_BLOCKS 12U

// audio side, owned by the audio thread once it runs
// the engines stay objects of the host, so it decides where each of them lives
typedef struct {
	sp1_dsp_pipeline_t *dsp;
	sp1_ahead_t *ahead;
	sp1_spatial_state_t *spatial;
	sp1_loudness_state_t *loud;
	sp1_atmos_state_t *atmos; // null on a host without beds
	unsigned channels;        // of the main input, more than two is a bed that is already rendered to stereo
	sp1_program_t program;
	sp1_input_t input;
	float net;
	struct { float cur, step, goal, gain; unsigned left; } trim;
	struct { float db, gain; } lfe[SP1_ATMOS_TARGET_COUNT];
	uint32_t profile_id, seed, quiet;
	sp1_mailbox_t mailbox;
} sp1_chain_t;

// the pointers and channels have to be set before
void sp1_chain_init(sp1_chain_t *c);
// new material: the level meter starts over and a bed forgets its tails
void sp1_chain_restart(sp1_chain_t *c);
void sp1_chain_clear_bed(sp1_chain_t *c);
// designs, not for the audio thread: a target switch only looks its lfe level up
void sp1_chain_measure_lfe(sp1_chain_t *c);
void sp1_chain_set_seed(sp1_chain_t *c, uint32_t seed);
// next to a bed the stereo engine only works for the phone, and fades out once behind it
void sp1_chain_switch_input(sp1_chain_t *c, bool phone);

// one block in this order: take, shape, emit, end. phone is a stereo input next to the main one
void sp1_chain_take(sp1_chain_t *c, bool phone);
bool sp1_chain_busy(const sp1_chain_t *c);
// the tails sit at the dither floor, silence in is digital silence out and shape and emit can be left out
static inline bool sp1_chain_gated(const sp1_chain_t *c) { return c->quiet >= SP1_GATE_BLOCKS; }
void sp1_chain_shape(sp1_chain_t *c, float *lr, bool phone, bool meter);
void sp1_chain_emit(sp1_chain_t *c, const float *lr, int32_t *out, bool awake);
void sp1_chain_end(sp1_chain_t *c);
// all of them for a host with one stereo input, live is false for a block of silence
void sp1_chain_block(sp1_chain_t *c, float *lr, int32_t *out, bool live);

// control side, one thread at a time: designs here and hands finished coefficients over
typedef struct {
	sp1_chain_t *chain;
	sp1_controls_t ctl;
	sp1_dsp_pipeline_t design;
	float match_floor_db;
	float vol_db;   // of the listener, loudness may be set by another level
	float distance; // of the bed, 0 close to 2 far
	bool custom;    // pairs keep distances of their own, the bed stays at mid
	sp1_atmos_binaural_mode_t pair_dist[SP1_ATMOS_PAIR_COUNT];
} sp1_panel_t;

// before the audio thread starts, right after sp1_chain_init
void sp1_panel_init(sp1_panel_t *p, sp1_chain_t *c);
void sp1_panel_publish(sp1_panel_t *p);
void sp1_panel_set_route(sp1_panel_t *p, uint8_t route);
void sp1_panel_set_spatial_mode(sp1_panel_t *p, sp1_spatial_mode_t mode);
// bed moves the distance of the bed instead of the stereo monitors
void sp1_panel_set_strength(sp1_panel_t *p, float strength, bool bed);
void sp1_panel_set_tone_db(sp1_panel_t *p, uint8_t idx, float gain_db);
bool sp1_panel_set_match_floor(sp1_panel_t *p, float floor_db, const sp1_peq_profile_t *active);
void sp1_panel_set_peq_profile(sp1_panel_t *p, const sp1_peq_profile_t *prof);
void sp1_panel_set_bypass(sp1_panel_t *p, bool bypass);
void sp1_panel_set_digital_trim(sp1_panel_t *p, float linear_gain);
void sp1_panel_set_ceiling(sp1_panel_t *p, float linear);
void sp1_panel_set_adaptive(sp1_panel_t *p, bool on);
void sp1_panel_set_loudness_mode(sp1_panel_t *p, sp1_loudness_mode_t mode);
void sp1_panel_set_loudness_ref_spl(sp1_panel_t *p, float ref_spl_db);
// returns the makeup the loudness curve asks for
float sp1_panel_set_volume_db(sp1_panel_t *p, float target_db, bool bt);
void sp1_panel_set_atmos_mode(sp1_panel_t *p, sp1_atmos_binaural_mode_t mode);
void sp1_panel_set_atmos_target(sp1_panel_t *p, sp1_atmos_target_t target);
void sp1_panel_set_atmos_custom(sp1_panel_t *p, const sp1_atmos_binaural_mode_t dist[SP1_ATMOS_PAIR_COUNT]);

#endif
