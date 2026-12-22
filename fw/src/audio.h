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

int sp1_audio_init(void);
void sp1_audio_set_streaming(bool on);
void sp1_audio_usb_rx(const void *data, uint32_t bytes);

void sp1_audio_set_spatial_mode(sp1_spatial_mode_t mode);
sp1_spatial_mode_t sp1_audio_get_spatial_mode(void);
const char *sp1_spatial_mode_name(sp1_spatial_mode_t mode);

void sp1_audio_set_loudness_mode(sp1_loudness_mode_t mode);
sp1_loudness_mode_t sp1_audio_get_loudness_mode(void);
void sp1_audio_set_loudness_ref_spl(float ref_spl_db);
float sp1_audio_get_loudness_ref_spl(void);
float sp1_audio_update_loudness_vol(float target_db);
const char *sp1_loudness_mode_name(sp1_loudness_mode_t mode);

void sp1_audio_set_atmos_mode(sp1_atmos_binaural_mode_t mode);
sp1_atmos_binaural_mode_t sp1_audio_get_atmos_mode(void);
void sp1_audio_set_atmos_layout(sp1_atmos_layout_t layout);
sp1_atmos_layout_t sp1_audio_get_atmos_layout(void);
const char *sp1_atmos_mode_name(sp1_atmos_binaural_mode_t mode);
const char *sp1_atmos_layout_name(sp1_atmos_layout_t layout);
uint32_t sp1_audio_atmos_selftest_cycles(void);

void sp1_audio_get_perf(sp1_perf_t *out);
void sp1_audio_reset_perf(void);

void sp1_audio_set_peq_profile(const sp1_peq_profile_t *prof);
void sp1_audio_set_bypass(bool bypass);
void sp1_audio_set_digital_trim(float linear_gain);

sp1_dsp_pipeline_t *sp1_audio_dsp(void);
uint32_t sp1_audio_ring_fill(void);
uint32_t sp1_audio_underruns(void);
uint32_t sp1_audio_overruns(void);
uint32_t sp1_audio_i2s_restarts(void);
size_t sp1_audio_stack_unused(void);

#endif
