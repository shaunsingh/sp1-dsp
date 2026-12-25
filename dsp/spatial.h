#ifndef SP1_SPATIAL_H
#define SP1_SPATIAL_H

#include "fdn.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define SP1_SPATIAL_SAMPLE_RATE_HZ 48000U
#define SP1_SPATIAL_BLOCK_FRAMES   64U
#define SP1_SPATIAL_XFADE_FRAMES   64U

#define SP1_SPATIAL_FDN_D0         SP1_FDN_D0
#define SP1_SPATIAL_FDN_D1         SP1_FDN_D1
#define SP1_SPATIAL_FDN_D2         SP1_FDN_D2
#define SP1_SPATIAL_FDN_D3         SP1_FDN_D3

#define SP1_SPATIAL_ITD_CF_LEN     32U
#define SP1_SPATIAL_ER_LEN         256U
#define SP1_SPATIAL_AP_LEN         37U
#define SP1_SPATIAL_ROOM_LEN       1280U // 26.7 ms

typedef enum {
    SP1_SPATIAL_OFF = 0,
    SP1_SPATIAL_CROSSFEED,
    SP1_SPATIAL_APPLE,
    SP1_SPATIAL_DOLBY,
    SP1_SPATIAL_MODE_COUNT
} sp1_spatial_mode_t;

typedef struct {
    float s1, s2;
} sp1_spatial_bq_st_t;

typedef struct {
    sp1_spatial_mode_t mode;
    uint32_t xfade_pos;
    bool xfade_arm;
    float last_l, last_r;
    float xfade_off_l, xfade_off_r;

    float strength, mix;
    float width;
    float room_mix;
    float crossfeed_db;

    float cf_gain, cf_shelf;

    // fields from lp0_l onward reset when engine suspends
    float lp0_l, lp0_r, lp0b_l, lp0b_r, lp1_l, lp1_r, lp2_l, lp2_r;
    float sub_e_in, sub_e_out, sub_gs;
    float env_l[3], env_r[3], env_lr[3];
    float coh[3], pan[3];
    uint32_t env_phase;

    float cf_lp_l, cf_lp_r;
    uint32_t cf_wr;
    float cf_buf_l[SP1_SPATIAL_ITD_CF_LEN];
    float cf_buf_r[SP1_SPATIAL_ITD_CF_LEN];

    uint32_t ap_p;
    float ap_l[SP1_SPATIAL_AP_LEN];
    float ap_r[SP1_SPATIAL_AP_LEN];

#ifndef SP1_SPATIAL_NO_REVERB
    uint32_t er_wr;
    float er_l[SP1_SPATIAL_ER_LEN];
    float er_r[SP1_SPATIAL_ER_LEN];
    float er_lp_l, er_lp_r;

    sp1_fdn_t fdn;
#endif

    sp1_spatial_bq_st_t pq_l[2], pq_r[2];

    // dolby only, l/r interleaved
    uint32_t room_wr;
    float room_lp_l, room_lp_r;
    float room[2U * SP1_SPATIAL_ROOM_LEN];
} sp1_spatial_state_t;

static inline float sp1_spatial_fader_gain(float pos)
{
    if (!(pos > 0.04f)) return 0.0f;
    if (pos < 0.50f) return (pos - 0.04f) / 0.46f;
    if (pos >= 1.0f) return 2.0f;
    return 1.0f + (pos - 0.50f) * 2.0f;
}

void sp1_spatial_init(sp1_spatial_state_t *s);
void sp1_spatial_set_strength(sp1_spatial_state_t *s, float strength);
void sp1_spatial_set_mode(sp1_spatial_state_t *s, sp1_spatial_mode_t mode);
void sp1_spatial_set_params(sp1_spatial_state_t *s, float width, float room_mix, float crossfeed_db);
void sp1_spatial_process_stereo_block(sp1_spatial_state_t *s,
                                      const float *in_lr, float *out_lr, size_t frames);

#endif
