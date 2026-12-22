#include "dsp.h"

#include <math.h>

#define CS42L42_MIXER_MAX_ATTEN_DB 62U
#define CS42L42_MIXER_MUTE_REG     0x3FU
#define TAS2505_Q23_SCALE          8388608.0
#define TAS2505_Q23_MAX            8388607
#define TAS2505_Q23_MIN            (-8388608)

void sp1_cs42l42_split_volume(float target_db, bool mute, bool low_z_headphone,
                              sp1_cs42l42_vol_split_t *out)
{
    if (!out) return;
    if (mute || !isfinite(target_db) || target_db <= -96.0f) {
        out->mixer_vol_reg = CS42L42_MIXER_MUTE_REG;
        out->hp_full_scale_minus6 = low_z_headphone;
        out->analog_mute = true;
        out->digital_trim_lin = 0.0f;
        return;
    }

    double clamped_db = (double)target_db;
    if (clamped_db > 0.0) clamped_db = 0.0;
    else if (clamped_db < -96.0) clamped_db = -96.0;

    // -6db full_scale_vol for low-z loads preserves analog snr
    const bool use_minus6 = low_z_headphone && (clamped_db <= -6.0);
    const double hw_fs_db = use_minus6 ? -6.0 : 0.0;
    const double rem_db = clamped_db - hw_fs_db;

    double atten_pos = -rem_db;
    if (atten_pos < 0.0) atten_pos = 0.0;

    uint32_t hw_step = (uint32_t)floor(atten_pos + 1.0e-9);
    if (hw_step > CS42L42_MIXER_MAX_ATTEN_DB) hw_step = CS42L42_MIXER_MAX_ATTEN_DB;

    const double fine_db = rem_db + (double)hw_step;
    float trim_lin = (float)pow(10.0, fine_db / 20.0);
    if (trim_lin > 1.0f) trim_lin = 1.0f;
    else if (trim_lin < 0.0f) trim_lin = 0.0f;

    out->mixer_vol_reg = (uint8_t)hw_step;
    out->hp_full_scale_minus6 = use_minus6;
    out->analog_mute = false;
    out->digital_trim_lin = trim_lin;
}

static bool sp1_quantize_q23(double val, int32_t *out)
{
    if (!isfinite(val)) {
        *out = 0;
        return false;
    }
    const double scaled = val * TAS2505_Q23_SCALE;
    // exact +1.0 maps to 0x7fffff per slau472d table 4-6
    if (scaled >= (double)TAS2505_Q23_MAX && scaled <= TAS2505_Q23_SCALE + 0.5) {
        *out = TAS2505_Q23_MAX;
        return true;
    }
    if (scaled > TAS2505_Q23_SCALE + 0.5) {
        *out = TAS2505_Q23_MAX;
        return false;
    }
    if (scaled < (double)TAS2505_Q23_MIN - 0.5) {
        *out = TAS2505_Q23_MIN;
        return false;
    }
    const long long rounded = llround(scaled);
    if (rounded > (long long)TAS2505_Q23_MAX) *out = TAS2505_Q23_MAX;
    else if (rounded < (long long)TAS2505_Q23_MIN) *out = TAS2505_Q23_MIN;
    else *out = (int32_t)rounded;
    return true;
}

bool sp1_tas2505_pack_biquad_q23(const sp1_biquad_f32_t *bq,
                                 sp1_tas2505_bq_q23_t *out)
{
    if (bq == NULL || out == NULL) return false;
    bool ok = true;
    ok = sp1_quantize_q23((double)bq->b0, &out->n0) && ok;
    ok = sp1_quantize_q23((double)bq->b1 * 0.5, &out->n1) && ok;
    ok = sp1_quantize_q23((double)bq->b2, &out->n2) && ok;
    ok = sp1_quantize_q23((double)bq->a1_neg * 0.5, &out->d1) && ok;
    ok = sp1_quantize_q23((double)bq->a2_neg, &out->d2) && ok;
    return ok;
}

static inline void sp1_write_be24(int32_t v, uint8_t dst[3])
{
    const uint32_t u = (uint32_t)v & 0x00FFFFFFU;
    dst[0] = (uint8_t)((u >> 16) & 0xFFU);
    dst[1] = (uint8_t)((u >> 8) & 0xFFU);
    dst[2] = (uint8_t)(u & 0xFFU);
}

void sp1_tas2505_encode_reg_bytes(const sp1_tas2505_bq_q23_t *q23,
                                  uint8_t out_bytes[15])
{
    sp1_write_be24(q23->n0, &out_bytes[0]);
    sp1_write_be24(q23->n1, &out_bytes[3]);
    sp1_write_be24(q23->n2, &out_bytes[6]);
    sp1_write_be24(q23->d1, &out_bytes[9]);
    sp1_write_be24(q23->d2, &out_bytes[12]);
}

void sp1_tas2505_stock_speaker_eq(sp1_tas2505_bq_q23_t out_bqs[5])
{
    // stock te 5-bq speaker excursion eq @ 48khz (bq-a..e)
    static const double coeffs[5][5] = {
        {+0.968112, -0.968112, +0.968112, +0.967604, -0.937241},
        {+0.822381, -0.791418, +0.772789, +0.791418, -0.595170},
        {+0.717552, -0.592430, +0.566302, +0.853100, -0.848750},
        {+0.752571, -0.609515, +0.683489, +0.609515, -0.436060},
        {+0.292246, +0.292246, +0.292246, -0.110721, +0.052456},
    };
    for (uint32_t i = 0U; i < 5U; i++) {
        (void)sp1_quantize_q23(coeffs[i][0], &out_bqs[i].n0);
        (void)sp1_quantize_q23(coeffs[i][1], &out_bqs[i].n1);
        (void)sp1_quantize_q23(coeffs[i][2], &out_bqs[i].n2);
        (void)sp1_quantize_q23(coeffs[i][3], &out_bqs[i].d1);
        (void)sp1_quantize_q23(coeffs[i][4], &out_bqs[i].d2);
    }
}
