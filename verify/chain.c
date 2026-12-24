#include "../fw/src/headroom.h"
#include "../fw/src/stream.h"
#include "rate.h"
#include "testpresets.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

enum { window = 8192, windows = 20 };
static const double tau = 6.283185307179586;

static double residual(const int32_t *pcm, double w)
{
    double ss = 0, cc = 0, sc = 0, xs = 0, xc = 0, xx = 0;
    for (int i = 0; i < window; ++i) {
        double x = pcm[2*i], a = sin(w*i), b = cos(w*i);
        ss += a*a;
        cc += b*b;
        sc += a*b;
        xs += a*x;
        xc += b*x;
        xx += x*x;
    }
    double fundamental = (cc*xs*xs + ss*xc*xc - 2*sc*xs*xc) / (ss*cc - sc*sc);
    assert(fundamental > 0);
    return 10 * log10(fmax(1e-16, (xx - fundamental) / fundamental));
}

static double check(int ppm, int hz, unsigned mode, unsigned slot)
{
    static sp1_stream_t s;
    static sp1_bed_t bed;
    static int32_t out[2 * window];
    memset(&s, 0, sizeof(s));
    sp1_dsp_pipeline_t p;
    sp1_dsp_init(&p);
    sp1_asrc_reset(&p);
    sp1_peq_prepared_t bank;
    sp1_prepare_profile(&g_sp1_test_presets[slot], &bank);
    sp1_dsp_apply_peq_profile(&p, &bank);
    sp1_dsp_set_tone_db(&p, 1, 3);
    sp1_spatial_state_t space;
    sp1_spatial_init(&space);
    if (!mode) sp1_spatial_set_mode(&space, SP1_SPATIAL_APPLE);
    if (mode) assert(sp1_bed_init(&bed, 6, SP1_MASK_51, 48000, 24, SP1_ATMOS_MID));
    sp1_loudness_state_t loud;
    sp1_loudness_init(&loud, SP1_LOUDNESS_FULL, 80);
    sp1_loudness_update_immediate(&loud, -10, NULL);
    sp1_input_t gain = {0};
    sp1_input_update(&gain, &p, &space, &loud);
    gain.current = gain.target;
    sp1_rate_t rate = {0};
    double ratio = 1 + ppm * 1e-6, w = tau * hz / 48000;
    unsigned written = 0, rd = 0, wr = 0;
    double worst = -200;
    for (unsigned block = 0; block < 1500 + window * windows / 64; ++block) {
        double clock = 288 + 64 * block * ratio;
        while (written + 48 <= clock + 1e-8) {
            uint8_t packet[48 * 18] = {0};
            for (unsigned j = 0; j < 48; ++j) {
                uint32_t x = (uint32_t)(int32_t)lrint(8388607 * sin(w * written++));
                for (unsigned k = 0; k < 3; ++k) {
                    uint8_t v = (uint8_t)(x >> (8*k));
                    if (mode) packet[18*j + 6 + k] = v;
                    else packet[6*j + k] = packet[6*j + 3 + k] = v;
                }
            }
            if (mode) sp1_store_bed(&s, wr, packet, 48, 18);
            else sp1_store_stereo(&s, wr, packet, 48);
            wr = (wr + 48) & SP1_RING_MASK;
        }
        unsigned fill = (wr - rd) & SP1_RING_MASK;
        assert(fill >= SP1_PULL && fill < SP1_RING_FRAMES - SP1_ASRC_TAPS);
        uint32_t age = (uint32_t)llround((clock - written) / .003);
        sp1_asrc_set_ratio_q32(&p, sp1_rate_step(&rate, fill, p.asrc_phase_q32, age));
        if (mode) assert(sp1_stage_bed(&s, &bed, rd, SP1_PULL) == 4);
        float lr[128];
        size_t used;
        assert(sp1_asrc_process_q31(&p, sp1_history(&s, rd), SP1_PULL, lr, 64, &used) == 64);
        rd = (rd + (unsigned)used) & SP1_RING_MASK;
        if (mode) s.ready -= (unsigned)used;
        sp1_input_trim(&gain, lr, 64);
        if (!mode) sp1_spatial_process_stereo_block(&space, lr, lr, 64);
        sp1_loudness_process_f32(&loud, lr, lr, 64);
        unsigned pos = block < 1500 ? 0 : ((block - 1500) * 64) % window;
        sp1_dsp_process_stereo_block(&p, lr, out + 2*pos, 64);
        for (unsigned j = 2*pos; j < 2*pos + 128; ++j)
            assert(fabs((double)out[j]) <= .95 * 8388607 + 2);
        if (pos + 64 == window) {
            for (unsigned ear = 0; ear < 2; ++ear)
                worst = fmax(worst, residual(out + ear, w * ratio));
        }
    }
    return worst;
}

int main(void)
{
    int offsets[] = {0, 50, -50, 100, -100, 200, -200, 500, -500};
    double peak = -200;
    for (unsigned i = 0; i < 9; ++i) {
        printf("%+d ppm", offsets[i]);
        for (unsigned tone = 0; tone < 2; ++tone) {
            double worst = -200;
            for (unsigned slot = 0; slot < 4; ++slot)
                for (unsigned mode = 0; mode < 2; ++mode)
                    worst = fmax(worst, check(offsets[i], tone ? 10000 : 997, mode, slot));
            printf(" %d Hz %.3f dB", tone ? 10000 : 997, worst);
            peak = fmax(peak, worst);
        }
        puts("");
        fflush(stdout);
    }
    assert(peak <= -90);
    puts("closed loop, 20 windows, both ears, no knee: PASS");
}
