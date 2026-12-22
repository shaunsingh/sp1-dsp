/* SPDX-License-Identifier: MIT */
#ifndef SP1_AUDIO_PATH_H
#define SP1_AUDIO_PATH_H

#include <stdbool.h>
#include <stdint.h>

#include "atmos_binaural.h"
#include "loudness.h"
#include "sp1_dsp_contract.h"
#include "spatial.h"

int sp1_audio_init(void);
void sp1_audio_set_streaming(bool on);
void sp1_audio_usb_rx(const void *data, uint32_t bytes);
void sp1_audio_usb_rx_8ch_i16(const int16_t *data, uint32_t frames);

void sp1_audio_set_spatial_mode(sp1_spatial_mode_t mode);
sp1_spatial_mode_t sp1_audio_get_spatial_mode(void);
const char *sp1_spatial_mode_name(sp1_spatial_mode_t mode);

void sp1_audio_set_loudness_mode(sp1_loudness_mode_t mode);
sp1_loudness_mode_t sp1_audio_get_loudness_mode(void);
void sp1_audio_set_loudness_ref_spl(float ref_spl_db);
float sp1_audio_get_loudness_ref_spl(void);
void sp1_audio_update_loudness_vol(float target_db);
const char *sp1_loudness_mode_name(sp1_loudness_mode_t mode);

void sp1_audio_set_atmos_mode(sp1_atmos_binaural_mode_t mode);
sp1_atmos_binaural_mode_t sp1_audio_get_atmos_mode(void);
void sp1_audio_set_atmos_layout(sp1_atmos_layout_t layout);
sp1_atmos_layout_t sp1_audio_get_atmos_layout(void);
const char *sp1_atmos_mode_name(sp1_atmos_binaural_mode_t mode);
const char *sp1_atmos_layout_name(sp1_atmos_layout_t layout);
uint32_t sp1_audio_atmos_selftest_cycles(void);

sp1_dsp_pipeline_t *sp1_audio_dsp(void);
uint32_t sp1_audio_ring_fill(void);
uint32_t sp1_audio_underruns(void);
uint32_t sp1_audio_overruns(void);

#endif /* SP1_AUDIO_PATH_H */
