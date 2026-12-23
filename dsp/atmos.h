#ifndef SP1_ATMOS_H
#define SP1_ATMOS_H

#include "dsp.h"
#include "fdn.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define SP1_ATMOS_SAMPLE_RATE_HZ 48000U
#define SP1_ATMOS_BLOCK_FRAMES   64U
#define SP1_ATMOS_MAX_CHANNELS   8U
#define SP1_ATMOS_XFADE_FRAMES   64U

#define SP1_ATMOS_FDN_D0         SP1_FDN_D0
#define SP1_ATMOS_FDN_D1         SP1_FDN_D1
#define SP1_ATMOS_FDN_D2         SP1_FDN_D2
#define SP1_ATMOS_FDN_D3         SP1_FDN_D3

#define SP1_ATMOS_ITD_LEN        64U

typedef enum {
    SP1_LAYOUT_5_1 = 0,
    SP1_LAYOUT_7_1,
    SP1_LAYOUT_5_1_2,
    SP1_LAYOUT_COUNT
} sp1_atmos_layout_t;

typedef enum {
    SP1_ATMOS_OFF = 0,
    SP1_ATMOS_NEAR,
    SP1_ATMOS_MID,
    SP1_ATMOS_FAR,
    SP1_ATMOS_MODE_COUNT
} sp1_atmos_binaural_mode_t;

typedef enum {
    SP1_ATMOS_TARGET_DOLBY = 0,
    SP1_ATMOS_TARGET_APPLE,
    SP1_ATMOS_TARGET_COUNT
} sp1_atmos_target_t;

typedef enum {
    SP1_ATMOS_PAIR_FRONT = 0,
    SP1_ATMOS_PAIR_SIDE,
    SP1_ATMOS_PAIR_AUX,
    SP1_ATMOS_PAIR_FC,
    SP1_ATMOS_PAIR_COUNT
} sp1_atmos_pair_id_t;

typedef struct {
    float g;
    float b;
    float hf;
} sp1_1pole_hs_t;

typedef struct {
    sp1_biquad_f32_t fl[2], fc[2], sl[2], bl[2], tfl[2];
    sp1_1pole_hs_t fl_c, sl_c, bl_c, tfl_c;
    uint32_t itd_fl, itd_sl, itd_bl, itd_tfl;
    float base_send_fl, base_send_fc, base_send_sl, base_send_aux;
} sp1_atmos_hrtf_core_t;

typedef struct {
    sp1_biquad_f32_t pres[2];
    float g_fl, g_fc, g_sl, g_bl, g_tfl, lfe_default_db;
} sp1_atmos_prof_cfg_t;

typedef struct {
    float s1, s2;
} sp1_atmos_bq_state_t;

typedef struct {
    sp1_atmos_bq_state_t left[2], right[2];
    float lp_l, lp_r;
    float itd[SP1_ATMOS_ITD_LEN][2];
} sp1_atmos_pair_t;

typedef struct {
    float ab0, ab1, ab2, aa1, aa2;
    float bb0, bb1, bb2, ba1, ba2;
    float lp_a, lp_b, gh, send_w; // cross-ear one-pole with its gain folded in, direct hf term
    uint32_t delay;
} sp1_hrtf_cfg_t;

typedef struct {
    float ab0, ab1, ab2, aa1, aa2;
    float bb0, bb1, bb2, ba1, ba2;
} sp1_at_pair_c_t;

typedef struct {
    sp1_atmos_layout_t layout;
    sp1_atmos_binaural_mode_t mode;
    sp1_atmos_target_t target;
    sp1_atmos_binaural_mode_t pair_dist[SP1_ATMOS_PAIR_COUNT];
    uint32_t xfade_pos;
    bool xfade_arm;
    float last_l, last_r;
    float xfade_off_l, xfade_off_r;

    float lfe_gain_db, lfe_gain_lin;
    float lfe_current, lfe_step;
    uint32_t lfe_remaining;

    float fdn_g0, fdn_g1, fdn_g2, fdn_g3;
    float fdn_damp_c, room_wet, dry_trim;
    float room_scale;

    uint32_t cfg_key;
    float cfg_room_scale;
    float cfg_fdn_wet;
    float cfg_dry_trim;
    float send_fc;
    sp1_hrtf_cfg_t fl_cfg, sl_cfg, ax_cfg;
    sp1_at_pair_c_t fc_k, pres_k;
    sp1_fdn_cfg_t fcfg;

    // fields from bq_lfe onward reset on layout change or off
    sp1_atmos_bq_state_t bq_lfe, bq_fc[2], pres_l[2], pres_r[2];
    uint32_t itd_wr;
    uint32_t quiet_mask, quiet_probe;
    sp1_atmos_pair_t front, side, aux;
    sp1_fdn_t fdn;
} sp1_atmos_state_t;

void sp1_atmos_init(sp1_atmos_state_t *s);
void sp1_atmos_set_layout(sp1_atmos_state_t *s, sp1_atmos_layout_t layout);
void sp1_atmos_set_mode(sp1_atmos_state_t *s, sp1_atmos_binaural_mode_t mode);
void sp1_atmos_set_target(sp1_atmos_state_t *s, sp1_atmos_target_t target);
void sp1_atmos_set_pair_dist(sp1_atmos_state_t *s, sp1_atmos_pair_id_t pair,
                             sp1_atmos_binaural_mode_t dist);
void sp1_atmos_set_room_scale(sp1_atmos_state_t *s, float scale);
void sp1_atmos_set_lfe_gain_db(sp1_atmos_state_t *s, float lfe_gain_db);
void sp1_atmos_process_f32_to_stereo(sp1_atmos_state_t *s, const float *in_8ch,
                                     float *out_lr, size_t frames);
void sp1_atmos_process_i16_to_stereo(sp1_atmos_state_t *s, const int16_t *in_8ch,
                                     float *out_lr, size_t frames);
void sp1_atmos_process_i24_to_stereo(sp1_atmos_state_t *s, const uint8_t *in_pcm,
                                     unsigned channels, float *out_lr, size_t frames);

#endif
