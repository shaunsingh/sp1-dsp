#ifndef SP1_ATMOS_H
#define SP1_ATMOS_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define SP1_ATMOS_SAMPLE_RATE_HZ 48000U
#define SP1_ATMOS_BLOCK_FRAMES   64U
#define SP1_ATMOS_MAX_CHANNELS   8U
#define SP1_ATMOS_XFADE_FRAMES   64U

#define SP1_ATMOS_FDN_D0         337U
#define SP1_ATMOS_FDN_D1         509U
#define SP1_ATMOS_FDN_D2         733U
#define SP1_ATMOS_FDN_D3         1091U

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

typedef struct {
    float s1, s2;
} sp1_atmos_bq_state_t;

typedef struct {
    sp1_atmos_bq_state_t left, right;
    float lp_l, lp_r;
    float itd[2U * SP1_ATMOS_ITD_LEN][2];
} sp1_atmos_pair_t;

typedef struct {
    sp1_atmos_layout_t layout;
    sp1_atmos_binaural_mode_t mode;
    uint32_t xfade_pos;
    bool xfade_arm;
    float last_l, last_r;
    float xfade_off_l, xfade_off_r;

    float lfe_gain_db, lfe_gain_lin;

    float fdn_g0, fdn_g1, fdn_g2, fdn_g3;
    float fdn_damp_c, room_wet, dry_trim;

    sp1_atmos_bq_state_t bq_lfe, bq_fc;
    uint32_t itd_wr;
    sp1_atmos_pair_t front, side, aux;

    uint32_t fdn_p0, fdn_p1, fdn_p2, fdn_p3;
    float fdn_d0[SP1_ATMOS_FDN_D0];
    float fdn_d1[SP1_ATMOS_FDN_D1];
    float fdn_d2[SP1_ATMOS_FDN_D2];
    float fdn_d3[SP1_ATMOS_FDN_D3];
    float fdn_damp0, fdn_damp1, fdn_damp2, fdn_damp3;
} sp1_atmos_state_t;

void sp1_atmos_init(sp1_atmos_state_t *s);
void sp1_atmos_set_layout(sp1_atmos_state_t *s, sp1_atmos_layout_t layout);
void sp1_atmos_set_mode(sp1_atmos_state_t *s, sp1_atmos_binaural_mode_t mode);
void sp1_atmos_set_lfe_gain_db(sp1_atmos_state_t *s, float lfe_gain_db);
void sp1_atmos_process_f32_to_stereo(sp1_atmos_state_t *s, const float *in_8ch,
                                     float *out_lr, size_t frames);
void sp1_atmos_process_i16_to_stereo(sp1_atmos_state_t *s, const int16_t *in_8ch,
                                     float *out_lr, size_t frames);

#endif
