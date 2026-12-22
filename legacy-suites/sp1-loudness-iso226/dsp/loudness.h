#ifndef SP1_LOUDNESS_H
#define SP1_LOUDNESS_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * Teenage Engineering SP-1 dynamic equal-loudness compensation (ISO 226:2023).
 *
 * Target: 64 MHz ARM Cortex-M4F (fpv4-sp-d16), 48 kHz, 64-frame stereo block.
 * - Pure C11, zero heap allocation, zero mutable globals (.data = 0, .bss = 0).
 * - Minimum-order 2-biquad stereo DF2T cascade (Low-Shelf + High-Shelf).
 * - No libm dependency: pole-matched 9-point RBJ coefficient LUT with smooth
 *   linear interpolation in .rodata (interpolation error < 0.006 dB for 0..-30 dB).
 * - Exact 0.000 dB unity bypass when mode == SP1_LOUDNESS_OFF or volume_db >= 0.0f.
 * - Zero-clipping invariant: volume_db + makeup_preamp_db + peak_boost_db <= 0.0f
 *   for every volume_db <= 0.0f.
 */

#define SP1_LOUDNESS_SAMPLE_RATE_HZ 48000.0f
#define SP1_LOUDNESS_DEFAULT_REF_SPL_DB 80.0f
#define SP1_LOUDNESS_MIN_REF_SPL_DB 65.0f
#define SP1_LOUDNESS_MAX_REF_SPL_DB 95.0f
#define SP1_LOUDNESS_MAX_ATT_DB 40.0f

typedef enum sp1_loudness_mode {
    SP1_LOUDNESS_OFF   = 0, /* Bit-transparent bypass (0 filter cycles when settled) */
    SP1_LOUDNESS_APPLE = 1, /* ~0.65x ISO 226:2023 scaling (capped ~+12 dB bass, +4.0 dB treble) */
    SP1_LOUDNESS_FULL  = 2  /* 1.00x ISO 226:2023 contour (soft-capped below -30 dB) */
} sp1_loudness_mode_t;

typedef struct sp1_loudness_biquad {
    float b0;
    float b1;
    float b2;
    float a1;
    float a2;
} sp1_loudness_biquad_t;

typedef struct sp1_loudness_state {
    /* Active DF2T coefficients (stereo shared) */
    sp1_loudness_biquad_t ls;
    sp1_loudness_biquad_t hs;

    /* Target DF2T coefficients for zipper-free transitions */
    sp1_loudness_biquad_t ls_target;
    sp1_loudness_biquad_t hs_target;

    /* DF2T delay states: [0] = Left, [1] = Right */
    float z1_ls[2];
    float z2_ls[2];
    float z1_hs[2];
    float z2_hs[2];

    /* Control state */
    float ref_spl_db;
    float volume_db;
    float current_att_db;
    float target_att_db;
    float peak_boost_db;
    float makeup_preamp_db;
    float coeff_alpha;       /* Per-block smoothing factor (0..1) */

    uint8_t mode;            /* Active sp1_loudness_mode_t */
    uint8_t bypass_active;   /* 1 when settled in exact bit-transparent bypass */
    uint8_t ramping;         /* 1 when interpolating toward target */
    uint8_t reserved;
} sp1_loudness_state_t;

/**
 * Initialize caller-owned state. Safe to call with NULL (no-op).
 * Default: ref_spl_db = 80.0 dB, volume_db = 0.0 dB (exact unity bypass).
 */
void sp1_loudness_init(sp1_loudness_state_t *s, sp1_loudness_mode_t mode, float ref_spl_db);

/**
 * Clear DF2T delay memories while preserving mode/volume/ref calibration.
 */
void sp1_loudness_reset(sp1_loudness_state_t *s);

/**
 * Switch strength mode (OFF / APPLE / FULL) smoothly without clicks.
 */
void sp1_loudness_set_mode(sp1_loudness_state_t *s, sp1_loudness_mode_t mode);

/**
 * Update reference listening SPL (clamped to [65.0, 95.0] dB SPL).
 */
void sp1_loudness_set_ref_spl(sp1_loudness_state_t *s, float ref_spl_db);

/**
 * Update playback volume attenuation (dB, relative to 0 dBFS full scale).
 * Smoothly tracks target across blocks to eliminate zipper noise.
 *
 * If out_makeup_preamp_db != NULL, writes the exact negative preamp offset
 * (<= 0.0f) required so that:
 *     volume_db + *out_makeup_preamp_db + peak_boost_db <= 0.0f
 * For the default ref_spl_db = 80.0 dB, peak_boost_db(V) < |V| everywhere,
 * so *out_makeup_preamp_db is always exactly 0.0f.
 */
void sp1_loudness_update(sp1_loudness_state_t *s, float volume_db, float *out_makeup_preamp_db);

/**
 * Snap internal coefficients immediately to the target for volume_db
 * (no smoothing ramp). Useful for initialization or static measurement.
 */
void sp1_loudness_update_immediate(sp1_loudness_state_t *s, float volume_db, float *out_makeup_preamp_db);

/**
 * Query exact maximum boost (dB, >= 0.0f) across 20 Hz - 20 kHz for the
 * current target loudness curve.
 */
float sp1_loudness_get_peak_boost_db(const sp1_loudness_state_t *s);

/**
 * Query current effective attenuation (dB, >= 0.0f) being applied.
 */
float sp1_loudness_get_current_att_db(const sp1_loudness_state_t *s);

/**
 * Query required makeup preamp offset (dB, <= 0.0f) for zero clipping.
 */
float sp1_loudness_get_makeup_preamp_db(const sp1_loudness_state_t *s);

/**
 * Process interleaved stereo float32 audio [L0, R0, L1, R1, ...].
 * Supports both in-place (in == out) and out-of-place processing identically.
 * When settled in SP1_LOUDNESS_OFF or volume_db >= 0.0f, executes bit-transparent
 * bypass (returns immediately for in-place with zero filter math).
 */
void sp1_loudness_process_f32(sp1_loudness_state_t *s,
                              const float *in,
                              float *out,
                              size_t num_frames);

/**
 * Read back active biquad coefficients for verification/diagnostics.
 */
void sp1_loudness_get_coeffs(const sp1_loudness_state_t *s,
                             sp1_loudness_biquad_t *out_ls,
                             sp1_loudness_biquad_t *out_hs);

#ifdef __cplusplus
}
#endif

#endif /* SP1_LOUDNESS_H */
