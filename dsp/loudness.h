#ifndef SP1_LOUDNESS_H
#define SP1_LOUDNESS_H

#include <stddef.h>
#include <stdint.h>

#define SP1_LOUDNESS_SAMPLE_RATE_HZ     48000.0f
#define SP1_LOUDNESS_DEFAULT_REF_SPL_DB 80.0f
#define SP1_LOUDNESS_MIN_REF_SPL_DB     65.0f
#define SP1_LOUDNESS_MAX_REF_SPL_DB     95.0f
#define SP1_LOUDNESS_MAX_ATT_DB         40.0f

typedef enum sp1_loudness_mode {
    SP1_LOUDNESS_OFF   = 0,
    SP1_LOUDNESS_APPLE = 1,
    SP1_LOUDNESS_FULL  = 2
} sp1_loudness_mode_t;

typedef struct sp1_loudness_biquad {
    float b0, b1, b2, a1, a2;
} sp1_loudness_biquad_t;

typedef struct sp1_loudness_state {
    sp1_loudness_biquad_t ls, hs;
    sp1_loudness_biquad_t ls_target, hs_target;

    float z1_ls[2], z2_ls[2];
    float z1_hs[2], z2_hs[2];

    float ref_spl_db;
    float volume_db;
    float current_att_db;
    float target_att_db;
    float peak_boost_db;
    float makeup_preamp_db;
    float coeff_alpha;

    uint8_t mode;
    uint8_t bypass_active;
    uint8_t ramping;
} sp1_loudness_state_t;

void sp1_loudness_init(sp1_loudness_state_t *s, sp1_loudness_mode_t mode, float ref_spl_db);
void sp1_loudness_reset(sp1_loudness_state_t *s);
void sp1_loudness_set_mode(sp1_loudness_state_t *s, sp1_loudness_mode_t mode);
void sp1_loudness_set_ref_spl(sp1_loudness_state_t *s, float ref_spl_db);
void sp1_loudness_update(sp1_loudness_state_t *s, float volume_db, float *out_makeup_preamp_db);
void sp1_loudness_update_immediate(sp1_loudness_state_t *s, float volume_db, float *out_makeup_preamp_db);
float sp1_loudness_get_peak_boost_db(const sp1_loudness_state_t *s);
float sp1_loudness_get_current_att_db(const sp1_loudness_state_t *s);
float sp1_loudness_get_makeup_preamp_db(const sp1_loudness_state_t *s);
void sp1_loudness_process_f32(sp1_loudness_state_t *s, const float *in, float *out, size_t num_frames);
void sp1_loudness_step_block(sp1_loudness_state_t *s);
void sp1_loudness_get_coeffs(const sp1_loudness_state_t *s,
                             sp1_loudness_biquad_t *out_ls,
                             sp1_loudness_biquad_t *out_hs);

#endif
