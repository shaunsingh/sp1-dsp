/*
 * SP-1 Pure Allocation-Free Cortex-M4F Stereo-to-Spatial Upmixer
 *
 * Four selectable modes inspired by Apple CoreAudio Spatialize Stereo,
 * Dolby DSU / Atmos Binaural (Near/Mid/Far), Linkwitz/Meier/BS2B crossfeed,
 * Brown-Duda structural IIR HRTF, and orthogonal Hadamard FDN early reflections.
 *
 * Constraints:
 *   - Pure C11, zero malloc, zero mutable globals (.data = 0 B, .bss = 0 B)
 *   - Caller-owned state <= 24,576 B SRAM; worst-case stack <= 1,024 B
 *   - Target: <= 16,000 Cortex-M4F cycles/64-frame block in SPATIAL mode
 *             <= 5,000 cycles in CROSSFEED mode
 *             0 cycles active DSP in OFF mode
 *   - Designed to run immediately upstream of sp1_dsp_process_stereo_block()
 */
#ifndef SP1_SPATIAL_H
#define SP1_SPATIAL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define SP1_SPATIAL_SAMPLE_RATE_HZ 48000U
#define SP1_SPATIAL_BLOCK_FRAMES   64U
#define SP1_SPATIAL_XFADE_FRAMES   64U    /* 1.333 ms click-free mode transition */

/* Mutually prime 4-line Hadamard FDN delay lengths (total = 2,670 floats = 10,680 B) */
#define SP1_SPATIAL_FDN_D0         337U   /*  7.02 ms */
#define SP1_SPATIAL_FDN_D1         509U   /* 10.60 ms */
#define SP1_SPATIAL_FDN_D2         733U   /* 15.27 ms */
#define SP1_SPATIAL_FDN_D3         1091U  /* 22.73 ms */

/* Power-of-two fractional ITD delay buffer sizes */
#define SP1_SPATIAL_ITD_CF_LEN     32U    /* covers ~260 us (12.5 samp) */
#define SP1_SPATIAL_ITD_DIR_LEN    32U    /* covers ~240 us (11.5 samp) */
#define SP1_SPATIAL_ITD_AMB_LEN    64U    /* covers ~600 us (28.8 samp) */

typedef enum {
    SP1_SPATIAL_OFF = 0,       /* Bit-transparent bypass (0 DSP cycles) */
    SP1_SPATIAL_CROSSFEED,     /* Linkwitz/Meier/BS2B natural speaker crossfeed (zero reverb) */
    SP1_SPATIAL_STUDIO,        /* Dolby Near / Apple Fixed Studio: tight early refl, solid center */
    SP1_SPATIAL_SPATIAL,       /* Dolby DSU / Apple Spatialize Stereo: +-30/+-110 + FDN room */
    SP1_SPATIAL_MODE_COUNT
} sp1_spatial_mode_t;

typedef struct {
    /* Active & crossfade transition modes */
    sp1_spatial_mode_t mode;
    sp1_spatial_mode_t prev_mode;
    uint32_t xfade_pos;        /* 0..SP1_SPATIAL_XFADE_FRAMES during transition */
    bool xfade_arm;            /* capture offset on first sample of new mode */
    float last_l;              /* last emitted sample for click-free transition */
    float last_r;
    float xfade_off_l;         /* decaying step offset across transition */
    float xfade_off_r;

    /* User parameters (clamped) */
    float width;               /* [0.0f, 1.0f], default 0.8f */
    float room_mix;            /* [0.0f, 1.0f], default 0.35f */
    float crossfeed_db;        /* [-12.0f, -3.0f], default -6.5f */

    /* Derived crossfeed coefficients */
    float cf_gain;             /* linear contralateral feed */
    float cf_shelf;            /* direct-path complementary shelf */
    float cf_norm;             /* mono-flatness normalization */

    /* Sub-bass complementary 1-pole crossover state (< 160 Hz) */
    float sub_lp_l;
    float sub_lp_r;
    float sub_e_in;
    float sub_e_out;
    float sub_gain_smooth;

    /* Coherence & pan estimator state (~10 ms 1-pole) */
    float env_l;
    float env_r;
    float env_lr;
    float coh_r;               /* smoothed |E_LR|/sqrt(E_L*E_R) */
    float pan_abs;             /* smoothed |E_L - E_R|/(E_L + E_R) */

    /* CROSSFEED 700 Hz 1-pole head-shadow LPF state + ITD delay */
    float cf_lp_l;
    float cf_lp_r;
    uint32_t cf_wr;
    float cf_buf_l[SP1_SPATIAL_ITD_CF_LEN];
    float cf_buf_r[SP1_SPATIAL_ITD_CF_LEN];

    /* Direct +-30 deg virtual speaker Brown-Duda head-shadow + ITD delay */
    float dir_sh_l;            /* contralateral filter state for L->R */
    float dir_sh_r;            /* contralateral filter state for R->L */
    uint32_t dir_wr;
    float dir_buf_l[SP1_SPATIAL_ITD_DIR_LEN];
    float dir_buf_r[SP1_SPATIAL_ITD_DIR_LEN];

    /* Ambient +-110 deg surround Brown-Duda head-shadow + pinna + ITD delay */
    float amb_sh_l;            /* contralateral filter state for L->R */
    float amb_sh_r;            /* contralateral filter state for R->L */
    float amb_pin_l;           /* 1-pole pinna rear-presence gentle shelf */
    float amb_pin_r;
    uint32_t amb_wr;
    float amb_buf_l[SP1_SPATIAL_ITD_AMB_LEN];
    float amb_buf_r[SP1_SPATIAL_ITD_AMB_LEN];

    /* 4-line orthogonal Hadamard FDN room */
    uint32_t fdn_p0;
    uint32_t fdn_p1;
    uint32_t fdn_p2;
    uint32_t fdn_p3;
    float fdn_d0[SP1_SPATIAL_FDN_D0];
    float fdn_d1[SP1_SPATIAL_FDN_D1];
    float fdn_d2[SP1_SPATIAL_FDN_D2];
    float fdn_d3[SP1_SPATIAL_FDN_D3];
    float fdn_damp0;
    float fdn_damp1;
    float fdn_damp2;
    float fdn_damp3;
} sp1_spatial_state_t;

/* Initialize state to SP1_SPATIAL_OFF with safe defaults (allocation-free). */
void sp1_spatial_init(sp1_spatial_state_t *s);

/* Switch mode with click-free 64-frame (1.333 ms) crossfade. */
void sp1_spatial_set_mode(sp1_spatial_state_t *s, sp1_spatial_mode_t mode);

/* Configure spatial parameters (automatically clamped to safe bounds). */
void sp1_spatial_set_params(sp1_spatial_state_t *s,
                            float width,
                            float room_mix,
                            float crossfeed_db);

/* Process interleaved stereo float block [-1, +1] (in-place or out-of-place).
 * Safe with arbitrary frames, NULL guards, NaN/Inf/subnormal inputs. */
void sp1_spatial_process_stereo_block(sp1_spatial_state_t *s,
                                      const float *in_lr,
                                      float *out_lr,
                                      size_t frames);

#ifdef __cplusplus
}
#endif
#endif /* SP1_SPATIAL_H */
