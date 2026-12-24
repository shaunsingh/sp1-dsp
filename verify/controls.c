#include "../fw/src/headroom.h"
#include "../dsp/ahead.h"
#include "spatial.h"
#include "testpresets.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

void render(int slot, const float *input, float *output, size_t frames)
{
    sp1_dsp_pipeline_t p;
    sp1_dsp_init(&p);
    const float floor_db = sp1_match_floor_for(g_sp1_test_presets, SP1_NUM_TEST_PRESETS);
    sp1_peq_profile_t profile = g_sp1_test_presets[slot < 0 ? 0 : slot];
    profile.global_bypass = slot < 0;
    sp1_peq_prepared_t bank;
    sp1_prepare_profile_with_floor(&profile, floor_db, &bank);
    sp1_dsp_apply_peq_profile(&p, &bank);
    sp1_spatial_state_t space;
    sp1_loudness_state_t loud;
    sp1_spatial_init(&space);
    sp1_loudness_init(&loud, SP1_LOUDNESS_OFF, 80);
    sp1_input_t gain = {0};
    sp1_input_update_with_floor(&gain, floor_db, &p, &space, &loud);
    gain.current = gain.target;
    float zero[128] = {0};
    int32_t pcm[128];
    sp1_dsp_process_stereo_block(&p, zero, pcm, 64);
    while (frames) {
        size_t n = frames > 64 ? 64 : frames;
        memcpy(zero, input, n * 2 * sizeof(float));
        sp1_input_trim(&gain, zero, n);
        sp1_dsp_process_stereo_block(&p, zero, pcm, n);
        for (size_t j = 0; j < 2*n; ++j) output[j] = (float)pcm[j] / 8388607.0f;
        input += 2*n;
        output += 2*n;
        frames -= n;
    }
}

// constant input and a settled engine: a jump at the seam comes from the mode change, later ones can be
// the response of the new engine to its first input, off has none
static void partial_mode_change(float strength, sp1_spatial_mode_t from, sp1_spatial_mode_t to, size_t n)
{
    sp1_spatial_state_t s;
    sp1_spatial_init(&s);
    sp1_spatial_set_mode(&s, from);
    sp1_spatial_set_strength(&s, strength);
    float in[128], out[128];
    for (unsigned i = 0; i < 64; ++i) {
        in[2*i] = 0.0f;
        in[2*i+1] = 0.4f;
    }
    for (unsigned b = 0; b < 400; ++b) sp1_spatial_process_stereo_block(&s, in, out, n);
    float l = out[2*n-2], r = out[2*n-1];
    sp1_spatial_set_mode(&s, to);
    for (unsigned b = 0; b < 8; ++b) {
        sp1_spatial_process_stereo_block(&s, in, out, n);
        for (size_t i = 0; i < n; ++i) {
            if ((!b && !i) || to == SP1_SPATIAL_OFF)
                assert(fabsf(out[2*i] - l) < 0.02f && fabsf(out[2*i+1] - r) < 0.02f);
            l = out[2*i];
            r = out[2*i+1];
        }
    }
    if (to == SP1_SPATIAL_OFF) assert(l == in[0] && r == in[1]);
}

int main(void)
{
    const float strengths[] = {0.25f, 0.5f, 0.75f, 1.0f};
    for (unsigned i = 0; i < 4; ++i)
        for (unsigned from = 0; from < SP1_SPATIAL_MODE_COUNT; ++from)
            for (unsigned to = 0; to < SP1_SPATIAL_MODE_COUNT; ++to)
                for (size_t n = 31; n <= 64; n += 33)
                    partial_mode_change(strengths[i], (sp1_spatial_mode_t)from, (sp1_spatial_mode_t)to, n);
    // the reported case: wet 0.2 and dry 0 at half strength emit 0.1, then off
    sp1_spatial_state_t half;
    sp1_spatial_init(&half);
    sp1_spatial_set_strength(&half, 0.5f);
    half.mix = 0.5f;
    sp1_spatial_set_mode(&half, SP1_SPATIAL_CROSSFEED);
    half.mode = SP1_SPATIAL_OFF;
    half.last_l = half.last_r = 0.1f;
    float quiet[128] = {0}, faded[128];
    sp1_spatial_process_stereo_block(&half, quiet, faded, 64);
    assert(fabsf(faded[0] - 0.1f * 63 / 64) < 1e-6f && faded[126] == 0.0f);
    sp1_dsp_pipeline_t p;
    float input[256], out[256];
    int32_t pcm[256];
    for (int i = 0; i < 256; ++i) input[i] = 0.125f;
    // slow release must land on target, not stall one float step short of it
    for (float start = 0.05f; start < 1.0f; start += 0.31f) {
        sp1_input_t settle = {.current = start, .target = 0.42f};
        for (unsigned b = 0; b < 160; ++b) {
            memcpy(out, input, sizeof(out));
            sp1_input_trim(&settle, out, 64);
        }
        assert(settle.current == settle.target);
    }
    sp1_dsp_init(&p);
    for (uint8_t i = 0; i < 3; ++i) {
        float limit = 9.0f;
        assert(sp1_tone_gain(i, 0) == 0 && sp1_tone_gain(i, 0.04f) == 0 && sp1_tone_gain(i, 1) == limit);
        assert(fabsf(sp1_tone_gain(i, 0.52f) - 4.5f) < 1e-4f);
        sp1_dsp_set_tone_db(&p, i, -limit);
        assert(p.tone_db[i] < 0 && sp1_dsp_get_tone_peak_db(&p) == 0);
        sp1_dsp_process_stereo_block(&p, input, pcm, 128);
        assert(p.tone_fade == 0);
    }
    for (uint8_t i = 0; i < 3; ++i) sp1_dsp_set_tone_db(&p, i, 24);
    float reserve = sp1_dsp_get_tone_peak_db(&p);
    assert(reserve >= 9.0f && fabsf(p.tone_db[0] - 9.0f) < 1e-4f &&
           fabsf(p.tone_db[1] - 9.0f) < 1e-4f && fabsf(p.tone_db[2] - 9.0f) < 1e-4f);
    sp1_spatial_state_t space;
    sp1_loudness_state_t loud;
    sp1_spatial_init(&space);
    sp1_loudness_init(&loud, SP1_LOUDNESS_OFF, 80);
    sp1_input_t gain = {0};
    sp1_dsp_process_stereo_block(&p, input, pcm, 128);
    // spatial toggling and tone boosts never duck the rest of the track
    sp1_spatial_set_mode(&space, SP1_SPATIAL_DOLBY);
    sp1_input_update(&gain, &p, &space, &loud);
    assert(sp1_match_floor() == 0.0f && fabsf(gain.db - 0.5f) < 1e-4f);
    sp1_spatial_set_mode(&space, SP1_SPATIAL_OFF);
    const float floor_db = sp1_match_floor_for(g_sp1_test_presets, SP1_NUM_TEST_PRESETS);
    for (int slot = 0; slot < 4; ++slot) {
        sp1_peq_prepared_t bank;
        sp1_prepare_profile_with_floor(&g_sp1_test_presets[slot], floor_db, &bank);
        sp1_dsp_apply_peq_profile(&p, &bank);
        sp1_input_update_with_floor(&gain, floor_db, &p, &space, &loud);
        for (int b = 0; b < 80; ++b) {
            float hz = 20.0f * powf(1000, (float)b / 79);
            for (int j = 0; j < 16; ++j) {
                for (int i = 0; i < 128; ++i)
                    input[2*i] = input[2*i+1] = sinf(6.2831853f * hz * (float)(128*j+i) / 48000);
                sp1_input_trim(&gain, input, 128);
                sp1_dsp_process_stereo_block(&p, input, pcm, 128);
                // with +9 dB tone boosts and zero ducking, soft ceiling bounds output inside full scale
                for (int i = 0; i < 256; ++i) assert(pcm[i] >= -8388607 && pcm[i] <= 8388607);
            }
        }
    }
    // at 0 dB tone, peak-based headroom keeps all 4 presets under the 0.95 knee
    for (uint8_t i = 0; i < 3; ++i) sp1_dsp_set_tone_db(&p, i, 0.0f);
    for (int slot = 0; slot < 4; ++slot) {
        sp1_peq_prepared_t bank;
        sp1_prepare_profile_with_floor(&g_sp1_test_presets[slot], floor_db, &bank);
        sp1_dsp_apply_peq_profile(&p, &bank);
        sp1_input_update_with_floor(&gain, floor_db, &p, &space, &loud);
        gain.current = gain.target;
        float zero[256] = {0};
        sp1_dsp_process_stereo_block(&p, zero, pcm, 128);
        for (int b = 0; b < 80; ++b) {
            float hz = 20.0f * powf(1000, (float)b / 79);
            for (int j = 0; j < 8; ++j) {
                for (int i = 0; i < 128; ++i)
                    input[2*i] = input[2*i+1] = sinf(6.2831853f * hz * (float)(128*j+i) / 48000);
                sp1_input_trim(&gain, input, 128);
                sp1_dsp_process_stereo_block(&p, input, pcm, 128);
                for (int i = 0; i < 256; ++i) assert(fabsf((float)pcm[i]) <= 0.95f * 8388607 + 2);
            }
        }
    }
    // mixed bank (floor 0): preamp already applied in bank does not get double-attenuated by reserve
    {
        sp1_peq_prepared_t bank;
        sp1_prepare_profile_with_floor(&g_sp1_test_presets[0], 0.0f, &bank);
        assert(bank.peak_db == 0.0f);
        assert(fabsf(sp1_input_reserve_with_floor(bank.peak_db, 0.0f, &loud) - 0.5f) < 1e-4f);
        sp1_peq_profile_t partial = { .preamp_db = -1.0f, .bands = { { SP1_PEQ_PEAKING, 1000.0f, 3.0f, 1.0f, true } } };
        sp1_prepare_profile_with_floor(&partial, 0.0f, &bank);
        assert(fabsf(bank.peak_db - 2.0f) < 0.05f);
        assert(fabsf(sp1_input_reserve_with_floor(bank.peak_db, 0.0f, &loud) - (bank.peak_db + 0.5f)) < 1e-4f);
        sp1_peq_profile_t bad_slots[4] = {
            { .preamp_db = -INFINITY }, { .preamp_db = -100.0f },
            { .preamp_db = NAN }, { .preamp_db = -INFINITY },
        };
        assert(sp1_match_floor_for(bad_slots, 4) == 0.0f);
        sp1_peq_profile_t huge_slots[4] = {
            { .preamp_db = -99.0f }, { .preamp_db = -99.0f },
            { .preamp_db = -99.0f }, { .preamp_db = -99.0f },
        };
        assert(sp1_match_floor_for(huge_slots, 4) == 24.0f);
    }
    sp1_spatial_state_t s;
    sp1_spatial_init(&s);
    sp1_spatial_set_mode(&s, SP1_SPATIAL_APPLE);
    sp1_spatial_set_strength(&s, 0);
    sp1_spatial_process_stereo_block(&s, input, out, 128);
    assert(!memcmp(out+128, input+128, sizeof(float)*128));
    sp1_spatial_set_strength(&s, 1);
    sp1_spatial_process_stereo_block(&s, input, out, 128);
    assert(memcmp(out+128, input+128, sizeof(float)*128));
    assert(sp1_spatial_fader_gain(0.0f) == 0.0f && sp1_spatial_fader_gain(0.04f) == 0.0f);
    assert(fabsf(sp1_spatial_fader_gain(0.50f) - 1.0f) < 1e-6f);
    assert(fabsf(sp1_spatial_fader_gain(0.75f) - 1.5f) < 1e-6f);
    assert(fabsf(sp1_spatial_fader_gain(1.00f) - 2.0f) < 1e-6f);
    sp1_spatial_set_strength(&s, 2.0f);
    assert(s.strength == 2.0f);
    sp1_spatial_set_strength(&s, 5.0f);
    assert(s.strength == 2.0f);

    // downward ceiling transition must also limit the already-queued lookahead block
    sp1_ahead_t ah;
    sp1_ahead_init(&ah);
    float ah_out[128];
    uint32_t dither = 1U;
    for (unsigned i = 0; i < 128; ++i) ah.mix[ah.now][i] = 0.94f;
    (void)sp1_ahead_run(&ah, false, &dither, ah_out);
    ah.ceiling = 0.707946f;
    memset(ah.mix[ah.now], 0, sizeof(ah.mix[0]));
    dither = 0U;
    const float *got = sp1_ahead_run(&ah, false, &dither, ah_out);
    assert(fabsf(got[0]) <= 0.707946f + 1e-5f);
    // reset must clear delayed dither flags
    dither = 1U;
    (void)sp1_ahead_run(&ah, false, &dither, ah_out);
    sp1_ahead_reset(&ah);
    dither = 0U;
    (void)sp1_ahead_run(&ah, false, &dither, ah_out);
    assert(dither == 0U);
    puts("tone, headroom and wet/dry: PASS");
    return 0;
}
