#ifndef SP1_SPATIAL_H
#define SP1_SPATIAL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define SP1_SPATIAL_SAMPLE_RATE_HZ 48000U
#define SP1_SPATIAL_BLOCK_FRAMES   64U
#define SP1_SPATIAL_XFADE_FRAMES   64U

// mutually prime 4-line hadamard fdn delays (2670 floats = 10680b)
#define SP1_SPATIAL_FDN_D0         337U
#define SP1_SPATIAL_FDN_D1         509U
#define SP1_SPATIAL_FDN_D2         733U
#define SP1_SPATIAL_FDN_D3         1091U

#define SP1_SPATIAL_ITD_CF_LEN     32U
#define SP1_SPATIAL_ITD_DIR_LEN    32U
#define SP1_SPATIAL_ITD_AMB_LEN    64U

typedef enum {
    SP1_SPATIAL_OFF = 0,
    SP1_SPATIAL_CROSSFEED,
    SP1_SPATIAL_STUDIO,
    SP1_SPATIAL_SPATIAL,
    SP1_SPATIAL_MODE_COUNT
} sp1_spatial_mode_t;

typedef struct {
    sp1_spatial_mode_t mode;
    sp1_spatial_mode_t prev_mode;
    uint32_t xfade_pos;
    bool xfade_arm;
    float last_l, last_r;
    float xfade_off_l, xfade_off_r;

    float width;
    float room_mix;
    float crossfeed_db;

    float cf_gain, cf_shelf, cf_norm;

    float sub_lp_l, sub_lp_r;
    float sub_e_in, sub_e_out;
    float sub_gain_smooth;

    float env_l, env_r, env_lr;
    float coh_r, pan_abs;

    float cf_lp_l, cf_lp_r;
    uint32_t cf_wr;
    float cf_buf_l[SP1_SPATIAL_ITD_CF_LEN];
    float cf_buf_r[SP1_SPATIAL_ITD_CF_LEN];

    float dir_sh_l, dir_sh_r;
    uint32_t dir_wr;
    float dir_buf_l[SP1_SPATIAL_ITD_DIR_LEN];
    float dir_buf_r[SP1_SPATIAL_ITD_DIR_LEN];

    float amb_sh_l, amb_sh_r;
    float amb_pin_l, amb_pin_r;
    uint32_t amb_wr;
    float amb_buf_l[SP1_SPATIAL_ITD_AMB_LEN];
    float amb_buf_r[SP1_SPATIAL_ITD_AMB_LEN];

    uint32_t fdn_p0, fdn_p1, fdn_p2, fdn_p3;
    float fdn_d0[SP1_SPATIAL_FDN_D0];
    float fdn_d1[SP1_SPATIAL_FDN_D1];
    float fdn_d2[SP1_SPATIAL_FDN_D2];
    float fdn_d3[SP1_SPATIAL_FDN_D3];
    float fdn_damp0, fdn_damp1, fdn_damp2, fdn_damp3;
} sp1_spatial_state_t;

void sp1_spatial_init(sp1_spatial_state_t *s);
void sp1_spatial_set_mode(sp1_spatial_state_t *s, sp1_spatial_mode_t mode);
void sp1_spatial_set_params(sp1_spatial_state_t *s, float width, float room_mix, float crossfeed_db);
void sp1_spatial_process_stereo_block(sp1_spatial_state_t *s,
                                      const float *in_lr, float *out_lr, size_t frames);

#endif
