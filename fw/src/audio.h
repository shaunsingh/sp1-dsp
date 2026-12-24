#ifndef SP1_AUDIO_H
#define SP1_AUDIO_H

#include <stdbool.h>
#include <stdint.h>

#include "atmos.h"
#include "dsp.h"
#include "loudness.h"
#include "spatial.h"

typedef struct {
	uint32_t last;
	uint32_t ema;
	uint32_t peak;
} sp1_stage_cyc_t;

typedef struct {
	uint32_t blocks;
	sp1_stage_cyc_t asrc;
	sp1_stage_cyc_t atmos;
	sp1_stage_cyc_t spatial;
	sp1_stage_cyc_t loudness;
	sp1_stage_cyc_t peq;
	sp1_stage_cyc_t total;
} sp1_perf_t;

int sp1_audio_init(unsigned mode);
void sp1_audio_stop(void);
bool sp1_audio_streaming(void);
void sp1_audio_set_streaming(bool on);
typedef enum { SP1_RX_IDLE, SP1_RX_ACCEPTED, SP1_RX_REJECTED } sp1_rx_result_t;
sp1_rx_result_t sp1_audio_usb_rx(const void *data, uint32_t bytes);
unsigned sp1_audio_channels(void);
uint32_t sp1_audio_activity(void);
float sp1_audio_reserve_db(void);
// decoded phone audio instead of usb, crossed over with a short fade
void sp1_audio_set_input(bool bt);

// sp1_output_mode_t of the live output, speaker and bt change the chain
void sp1_audio_set_route(uint8_t route);
void sp1_audio_set_spatial_mode(sp1_spatial_mode_t mode);
// drops the room while a phone codec needs the time, the chosen mode comes back by itself
void sp1_audio_hold_spatial(bool hold);
bool sp1_audio_spatial_held(void);
void sp1_audio_set_spatial_strength(float strength);
sp1_spatial_mode_t sp1_audio_get_spatial_mode(void);
const char *sp1_spatial_mode_name(sp1_spatial_mode_t mode);

void sp1_audio_set_loudness_mode(sp1_loudness_mode_t mode);
sp1_loudness_mode_t sp1_audio_get_loudness_mode(void);
void sp1_audio_set_loudness_ref_spl(float ref_spl_db);
float sp1_audio_get_loudness_ref_spl(void);
float sp1_audio_update_loudness_vol(float target_db);
// pair a successful begin with end on main thread
bool sp1_audio_begin_reinit(void);
void sp1_audio_end_reinit(void);
const char *sp1_loudness_mode_name(sp1_loudness_mode_t mode);

void sp1_audio_set_atmos_mode(sp1_atmos_binaural_mode_t mode);
sp1_atmos_binaural_mode_t sp1_audio_get_atmos_mode(void);
void sp1_audio_set_atmos_target(sp1_atmos_target_t target);
sp1_atmos_target_t sp1_audio_get_atmos_target(void);
void sp1_audio_set_atmos_pair_dist(sp1_atmos_pair_id_t pair, sp1_atmos_binaural_mode_t dist);
sp1_atmos_binaural_mode_t sp1_audio_get_atmos_pair_dist(sp1_atmos_pair_id_t pair);
void sp1_audio_set_atmos_layout(sp1_atmos_layout_t layout);
sp1_atmos_layout_t sp1_audio_get_atmos_layout(void);
const char *sp1_atmos_mode_name(sp1_atmos_binaural_mode_t mode);
const char *sp1_atmos_target_name(sp1_atmos_target_t target);
const char *sp1_atmos_layout_name(sp1_atmos_layout_t layout);
uint32_t sp1_audio_atmos_selftest_cycles(void);

void sp1_audio_get_perf(sp1_perf_t *out);
void sp1_audio_reset_perf(void);

bool sp1_audio_set_match_floor(float floor_db, const sp1_peq_profile_t *active);
void sp1_audio_set_peq_profile(const sp1_peq_profile_t *prof);
void sp1_audio_set_bypass(bool bypass);
void sp1_audio_set_digital_trim(float linear_gain);
// linear sample peak the output never passes
void sp1_audio_set_ceiling(float linear);
// programme loudness follower, off by default
void sp1_audio_set_adaptive(bool on);
bool sp1_audio_get_adaptive(void);
float sp1_audio_program_gain_db(void);
void sp1_audio_set_tone_db(uint8_t idx, float gain_db);

uint32_t sp1_audio_ring_fill(void);
uint32_t sp1_audio_underruns(void);
uint32_t sp1_audio_overruns(void);
uint32_t sp1_audio_i2s_restarts(void);
bool sp1_audio_icode_ok(void);
size_t sp1_audio_stack_unused(void);

#endif
