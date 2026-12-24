#include "ahead.h"
#include "peq.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#define block 64
#define window 9600
static const double tau = 6.283185307179586;

static double thd(const int32_t *pcm, double w)
{
    double s = 0, c = 0, xx = 0;
    for (int i = 0; i < window; ++i) {
        double x = pcm[2 * i];
        s += x * sin(w * i);
        c += x * cos(w * i);
        xx += x * x;
    }
    double tone = 2 * (s * s + c * c) / window;
    return sqrt(fmax(0, xx - tone) / tone);
}

// hz divides the window, returns distortion and leaves the peak and level in dbfs
static double sine(bool ahead, float ceiling, int hz, float level, unsigned band, float tone_db,
                   float trim, double *peak, double *rms)
{
    static int32_t out[2 * window];
    sp1_dsp_pipeline_t p;
    sp1_ahead_t look;
    sp1_dsp_init(&p);
    sp1_ahead_init(&look);
    look.ceiling = ceiling;
    if (ahead) p.ahead = &look;
    if (band < 3U) sp1_dsp_set_tone_db(&p, (uint8_t)band, tone_db);
    p.digital_trim_cur = p.digital_trim_target = trim;
    const double w = tau * hz / 48000;
    double top = 0, sum = 0;
    for (int n = 0; n < 5 * window; n += block) {
        float in[2 * block];
        int32_t pcm[2 * block];
        for (int i = 0; i < block; ++i) in[2 * i] = in[2 * i + 1] = level * (float)sin(w * (n + i));
        sp1_dsp_process_stereo_block(&p, in, pcm, block);
        for (int i = 0; i < 2 * block && ahead; ++i) assert(fabs(pcm[i] / 8388607.0) <= (double)ceiling + 4e-7);
        if (n >= 4 * window) memcpy(out + 2 * (n - 4 * window), pcm, sizeof(pcm));
    }
    for (int i = 0; i < window; ++i) {
        const double x = out[2 * i] / 8388607.0;
        top = fmax(top, fabs(x));
        sum += x * x;
    }
    *peak = 20 * log10(top);
    *rms = 10 * log10(sum / window);
    return thd(out, w);
}

static void test_tone(void)
{
    static const struct { unsigned band; int hz; } at[] = { {0, 40}, {0, 60}, {0, 100}, {1, 1000}, {2, 10000} };
    double peak, rms, was = 0, now = 0;
    puts("  +9 db tone at 0 dbfs: thd knee only -> lookahead");
    for (unsigned i = 0; i < sizeof(at) / sizeof(at[0]); ++i) {
        const double a = sine(false, 0.95f, at[i].hz, 1.0f, at[i].band, 9.0f, 1.0f, &peak, &rms);
        const double b = sine(true, 0.95f, at[i].hz, 1.0f, at[i].band, 9.0f, 1.0f, &peak, &rms);
        printf("    %5d hz %6.2f%% -> %.4f%%, peak %.2f dbfs\n", at[i].hz, 100 * a, 100 * b, peak);
        was = fmax(was, a);
        now = fmax(now, b);
    }
    assert(was > 0.15 && now <= 0.01);
    // with room left the boost arrives in full
    (void)sine(true, 0.95f, 60, 0.1f, 0, 0.0f, 1.0f, &peak, &rms);
    const double flat = rms;
    (void)sine(true, 0.95f, 60, 0.1f, 0, 9.0f, 1.0f, &peak, &rms);
    assert(rms - flat > 8.0);
}

static void test_transparent(void)
{
    sp1_dsp_pipeline_t a, b;
    sp1_ahead_t look;
    int32_t direct[2][2 * block] = {{0}}, late[2 * block];
    sp1_dsp_init(&a);
    sp1_dsp_set_tone_db(&a, 0, 6.0f);
    sp1_dsp_set_tone_db(&a, 1, -4.0f);
    b = a;
    sp1_ahead_init(&look);
    b.ahead = &look;
    srand(3);
    for (unsigned n = 0; n < 400; ++n) {
        float in[2 * block];
        for (unsigned i = 0; i < 2 * block; ++i) in[i] = 0.2f * ((float)rand() / (float)RAND_MAX - 0.5f);
        if (n == 100) {
            sp1_dsp_set_tone_db(&a, 2, 3.0f);
            sp1_dsp_set_tone_db(&b, 2, 3.0f);
        }
        sp1_dsp_process_stereo_block(&a, in, direct[n & 1U], block);
        sp1_dsp_process_stereo_block(&b, in, late, block);
        assert(!memcmp(late, direct[~n & 1U], sizeof(late)));
    }
}

static void test_ceiling(void)
{
    static const float ceilings[] = { 0.95f, 0.841395f, 0.707946f };
    srand(7);
    for (unsigned c = 0; c < 3; ++c) {
        sp1_dsp_pipeline_t p;
        sp1_ahead_t look;
        sp1_dsp_init(&p);
        sp1_ahead_init(&look);
        look.ceiling = ceilings[c];
        p.ahead = &look;
        double top = 0;
        for (unsigned n = 0; n < 6000; ++n) {
            float in[2 * block];
            int32_t out[2 * block];
            const float level = n % 40U < 3U ? 1.4f : 0.02f * (float)(rand() % 60);
            for (unsigned i = 0; i < 2 * block; ++i) in[i] = level * ((float)rand() / (float)RAND_MAX * 2 - 1);
            if (n % 97U == 0U) sp1_dsp_set_tone_db(&p, (uint8_t)(rand() % 3), (float)(rand() % 19) - 9.0f);
            if (n % 53U == 0U) {
                p.digital_trim_target = 0.1f * (float)(rand() % 40);
                p.digital_trim_rem = SP1_XFADE_FRAMES;
                p.digital_trim_step = (p.digital_trim_target - p.digital_trim_cur) / SP1_XFADE_FRAMES;
            }
            sp1_dsp_process_stereo_block(&p, in, out, block);
            for (unsigned i = 0; i < 2 * block; ++i) top = fmax(top, fabs(out[i] / 8388607.0));
        }
        printf("  ceiling %.3f: peak %.6f\n", (double)ceilings[c], top);
        assert(top <= (double)ceilings[c] + 1e-6 && top > 0.9 * (double)ceilings[c]);
    }
}

static void test_fault(void)
{
    sp1_dsp_pipeline_t p;
    sp1_ahead_t look;
    sp1_dsp_init(&p);
    sp1_ahead_init(&look);
    p.ahead = &look;
    sp1_dsp_set_tone_db(&p, 0, 9.0f);
    for (unsigned n = 0; n < 12; ++n) {
        float in[2 * block];
        int32_t out[2 * block];
        for (unsigned i = 0; i < 2 * block; ++i) in[i] = 0.25f;
        if (n == 5) in[7] = NAN;
        if (n == 8) {
            p.digital_trim_rem = 9;
            p.digital_trim_step = INFINITY;
        }
        sp1_dsp_process_stereo_block(&p, in, out, block);
        int32_t top = 0;
        for (unsigned i = 0; i < 2 * block; ++i) top = abs(out[i]) > top ? abs(out[i]) : top;
        if (n == 5 || n == 8) assert(top == 0);
        if (n == 7 || n == 11) assert(top > 1000000);
    }
}

int main(void)
{
    test_tone();
    test_transparent();
    test_ceiling();
    test_fault();
    puts("lookahead gain: PASS");
    return 0;
}
