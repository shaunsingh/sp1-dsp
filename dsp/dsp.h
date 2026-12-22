#ifndef SP1_DSP_H
#define SP1_DSP_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define SP1_SAMPLE_RATE_HZ     48000U
#define SP1_BLOCK_FRAMES       64U
#define SP1_PEQ_MAX_BANDS      10U
#define SP1_ASRC_MAX_CHANNELS  8U
#define SP1_EMMC_SECTOR_BYTES  8192U
#define SP1_EMMC_SECTOR_FRAMES 340U

typedef enum {
    SP1_PEQ_BYPASS = 0,
    SP1_PEQ_PEAKING,
    SP1_PEQ_LOW_SHELF,
    SP1_PEQ_HIGH_SHELF,
    SP1_PEQ_LOW_PASS,
    SP1_PEQ_HIGH_PASS,
} sp1_peq_type_t;

typedef struct {
    sp1_peq_type_t type;
    float freq_hz;
    float gain_db;
    float q;
    bool enabled;
} sp1_peq_band_cfg_t;

typedef struct {
    float preamp_db;
    bool global_bypass;
    sp1_peq_band_cfg_t bands[SP1_PEQ_MAX_BANDS];
} sp1_peq_profile_t;

// cmsis-dsp sign convention: a1_neg = -a1, a2_neg = -a2
// y = b0*x + d1; d1 = b1*x + a1_neg*y + d2; d2 = b2*x + a2_neg*y
typedef struct {
    float b0, b1, b2, a1_neg, a2_neg;
} sp1_biquad_f32_t;

// cs42l42 hybrid split: 0x2301/0x2303 coarse 1db (0x3f=mute) + fine digital trim
typedef struct {
    uint8_t mixer_vol_reg;
    bool hp_full_scale_minus6;
    bool analog_mute;
    float digital_trim_lin;
} sp1_cs42l42_vol_split_t;

// tas2505 prb_p3 q1.23 per slau472d eq2: (n0 + 2*n1*z^-1 + n2*z^-2)/(2^23 - 2*d1*z^-1 - d2*z^-2)
typedef struct {
    int32_t n0, n1, n2, d1, d2;
} sp1_tas2505_bq_q23_t;

typedef struct sp1_dsp_pipeline sp1_dsp_pipeline_t;

void sp1_cs42l42_split_volume(float target_db, bool mute, bool low_z_headphone,
                              sp1_cs42l42_vol_split_t *out);
bool sp1_peq_design_biquad(const sp1_peq_band_cfg_t *cfg, float fs_hz,
                           sp1_biquad_f32_t *out);
bool sp1_tas2505_pack_biquad_q23(const sp1_biquad_f32_t *bq,
                                 sp1_tas2505_bq_q23_t *out);
void sp1_tas2505_encode_reg_bytes(const sp1_tas2505_bq_q23_t *q23,
                                  uint8_t out_bytes[15]);
void sp1_tas2505_stock_speaker_eq(sp1_tas2505_bq_q23_t out_bqs[5]);

void sp1_dsp_init(sp1_dsp_pipeline_t *p);
void sp1_dsp_set_peq_profile(sp1_dsp_pipeline_t *p, const sp1_peq_profile_t *prof);
void sp1_dsp_set_bypass(sp1_dsp_pipeline_t *p, bool bypass);
void sp1_dsp_set_digital_trim(sp1_dsp_pipeline_t *p, float linear_gain);
void sp1_dsp_process_stereo_block(sp1_dsp_pipeline_t *p,
                                  const float *in_lr,
                                  int32_t *out_i2s_lr,
                                  size_t frames);

void sp1_asrc_reset(sp1_dsp_pipeline_t *p);
void sp1_asrc_set_ratio(sp1_dsp_pipeline_t *p, double ratio_in_over_out);
size_t sp1_asrc_process_stereo(sp1_dsp_pipeline_t *p,
                               const float *in_lr, size_t in_frames,
                               float *out_lr, size_t max_out_frames,
                               size_t *in_consumed);

bool sp1_emmc_decode_sector(const uint8_t sector[SP1_EMMC_SECTOR_BYTES],
                            int32_t out_pcm_8ch[SP1_EMMC_SECTOR_FRAMES * 8U],
                            uint8_t out_trailers[4][8]);
bool sp1_emmc_encode_sector(const int32_t in_pcm_8ch[SP1_EMMC_SECTOR_FRAMES * 8U],
                            const uint8_t in_trailers[4][8],
                            uint8_t out_sector[SP1_EMMC_SECTOR_BYTES]);

#endif
