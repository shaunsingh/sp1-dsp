#include "../fw/src/headroom.h"
#include "../fw/src/route.h"
#include "../fw/src/stream.h"
#include "ahead.h"
#include "testpresets.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#define block 64
#define rate 48000
static const double tau = 6.283185307179586;

typedef struct { double lufs, peak, limited, clipped; } level_t;

static uint32_t rng = 1;
static double noise(void)
{
    rng ^= rng << 13;
    rng ^= rng >> 17;
    rng ^= rng << 5;
    return (double)(int32_t)rng * 0x1p-31;
}

// a dialogue scene at -27 lufs with score, ambience and full scale effects, 7.1 order
static void scene(double *ch, unsigned channels, unsigned long n)
{
    static double lp[8], hum;
    const double t = (double)n / rate;
    double word = sin(tau * 3.1 * t);
    word = word > 0 ? word * word : 0;
    const double voice = 0.085 * word * (sin(tau * 180 * t) + 0.7 * sin(tau * 540 * t) + 0.5 * sin(tau * 1430 * t));
    for (unsigned c = 0; c < channels; ++c) {
        lp[c] += 0.05 * (noise() - lp[c]);
        ch[c] = 0.03 * lp[c];
    }
    ch[0] += 0.012 * sin(tau * 220 * t);
    ch[1] += 0.012 * sin(tau * 277 * t);
    ch[2] += voice;
    // one hit every four seconds, broadband in every main plus a 45 hz lfe burst, tops out near full scale binaurally
    const double hit = fmod(t, 4.0) - 3.0;
    if (hit >= 0) {
        const double e = exp(-hit * 9);
        for (unsigned c = 0; c < channels; ++c) if (c != 3) ch[c] += 0.55 * e * noise();
        hum = 0.3 * exp(-hit * 4) * sin(tau * 45 * t);
        ch[3] += hum;
    }
    for (unsigned c = 0; c < channels; ++c) ch[c] = fmax(-1, fmin(1, ch[c]));
}

// bed renderer, input reserve, peq slot, trim and limiter as the bt route runs them
static level_t run(unsigned channels, uint32_t mask, float vol_db, bool cinema, bool look, float ceiling_db,
                   double tone_hz, double *thd)
{
    static sp1_stream_t st;
    static sp1_bed_t bed;
    static sp1_ahead_t ahead;
    static sp1_dsp_pipeline_t p;
    sp1_peq_prepared_t bank;
    sp1_loudness_state_t loud;
    sp1_program_t meter;
    const unsigned stride = channels == 8 ? 16 : 18, bits = channels == 8 ? 16 : 24;
    rng = 1;
    memset(&st, 0, sizeof(st));
    assert(sp1_bed_init(&bed, channels, mask, rate, bits, SP1_ATMOS_MID));
    sp1_dsp_init(&p);
    sp1_ahead_init(&ahead);
    ahead.ceiling = powf(10.0f, ceiling_db * 0.05f);
    if (look) p.ahead = &ahead;
    p.rng_state = 0;
    sp1_prepare_profile(&g_sp1_test_presets[0], &bank);
    sp1_dsp_apply_peq_profile(&p, &bank);
    sp1_loudness_init(&loud, SP1_LOUDNESS_OFF, 80);
    sp1_program_init(&meter);
    const float base = sp1_input_reserve(bank.peak_db, &loud);
    const float makeup = cinema ? sp1_cinema_db(vol_db, channels, false) : 0.0f;
    const float reserve = base + SP1_BED_RESERVE_DB;
    // the headset sits at 100 percent, anything above its scale is digital
    float trim = sp1_bt_effective_trim_db(fminf(makeup, vol_db + makeup) + reserve, true, false, 100, reserve + makeup);
    if (!cinema) trim = sp1_bt_ceiling_db(trim, reserve, ceiling_db);
    p.digital_trim_cur = p.digital_trim_target = powf(10.0f, trim * 0.05f);
    const float in_gain = powf(10.0f, -reserve * 0.05f);

    level_t r = {0};
    double s = 0, c = 0, xx = 0;
    unsigned long clipped = 0, total = 0, blocks = 0;
    const unsigned count = 20 * rate / block;
    for (unsigned b = 0; b < count; ++b) {
        uint8_t raw[block * 18] = {0};
        for (unsigned i = 0; i < block; ++i) {
            double ch[8] = {0};
            const unsigned long n = (unsigned long)b * block + i;
            if (tone_hz > 0) ch[0] = ch[1] = ch[2] = 0.98 * sin(tau * tone_hz * (double)n / rate);
            else scene(ch, channels, n);
            for (unsigned k = 0; k < channels; ++k) {
                const int32_t v = (int32_t)lrint(ch[k] * (bits == 16 ? 32767 : 8388607));
                uint8_t *q = raw + i * stride + k * bits / 8;
                for (unsigned y = 0; y < bits / 8; ++y) q[y] = (uint8_t)((uint32_t)v >> (8 * y));
            }
        }
        float lr[2 * block];
        int32_t pcm[2 * block];
        assert(sp1_bed_process(&bed, raw, block * stride, lr, block) == block);
        for (unsigned i = 0; i < 2 * block; ++i) lr[i] *= in_gain;
        sp1_dsp_process_stereo_block(&p, lr, pcm, block);
        float out[2 * block];
        for (unsigned i = 0; i < 2 * block; ++i) {
            const double x = pcm[i] / 8388607.0;
            out[i] = (float)x;
            r.peak = fmax(r.peak, fabs(x));
            clipped += fabs(x) > 0.95;
            ++total;
        }
        blocks += look && (ahead.main.edge < 0.999f);
        if (b >= count / 2) {
            for (unsigned i = 0; i < block; ++i) {
                const double a = tau * tone_hz * (double)((unsigned long)b * block + i) / rate, x = out[2 * i];
                s += x * sin(a);
                c += x * cos(a);
                xx += x * x;
            }
        }
        // dialogue level, between the hits
        const double at = fmod((double)b * block / rate, 4.0);
        if (at > 1.5 && at < 2.9) (void)sp1_program_update(&meter, out, 1.0f);
    }
    if (thd) {
        const double n = (double)(count - count / 2) * block, f = 2 * (s * s + c * c) / n;
        *thd = sqrt(fmax(0, xx - f) / f);
    }
    r.lufs = (double)sp1_program_lufs(&meter);
    r.peak = 20 * log10(r.peak);
    r.limited = 100.0 * (double)blocks / count;
    r.clipped = 100.0 * (double)clipped / (double)total;
    return r;
}

int main(void)
{
    static const struct { const char *name; unsigned ch; uint32_t mask; } beds[] = {
        { "5.1", 6, SP1_MASK_51 }, { "5.1.2", 8, SP1_MASK_512 }, { "7.1", 8, SP1_MASK_71 },
    };
    for (unsigned b = 0; b < 3; ++b) {
        for (unsigned js = 0; js < 2; ++js) {
            const float top = sp1_bt_codec_ceiling_db(js);
            const level_t was = run(beds[b].ch, beds[b].mask, 0, false, false, SP1_BT_CEILING_DB, 0, NULL);
            const level_t raw = run(beds[b].ch, beds[b].mask, 0, true, false, top, 0, NULL);
            const level_t now = run(beds[b].ch, beds[b].mask, 0, true, true, top, 0, NULL);
            printf("  %-5s %s dialogue %.1f -> %.1f lufs, peak %.2f -> %.2f dbfs, gain down in %.0f%% of blocks, "
                   "over the knee %.3f%% without lookahead, %.3f%% with\n",
                   beds[b].name, js ? "js51" : "xq  ", was.lufs, now.lufs, was.peak, now.peak, now.limited,
                   raw.clipped, now.clipped);
            assert(now.clipped == 0.0 && raw.clipped > 0.0);
            assert(now.peak <= (double)top + 0.001);
            assert(now.lufs - was.lufs >= 6.0 && now.lufs - was.lufs <= 12.0);
        }
        // a full scale tone in all fronts lands above the ceiling with the makeup, the gain has to hold still
        for (unsigned i = 0; i < 3; ++i) {
            const double hz[] = { 50, 1000, 6000 };
            double raw, held;
            (void)run(beds[b].ch, beds[b].mask, 0, true, false, SP1_BT_CEILING_DB, hz[i], &raw);
            (void)run(beds[b].ch, beds[b].mask, 0, true, true, SP1_BT_CEILING_DB, hz[i], &held);
            printf("  %-5s fronts %4.0f hz full scale: thd %.2f%% knee only, %.4f%% lookahead\n",
                   beds[b].name, hz[i], 100 * raw, 100 * held);
            assert(held < 0.005 && raw > 5 * held);
        }
    }
    puts("cinema makeup over bt: PASS");
    return 0;
}
