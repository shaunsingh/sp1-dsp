#include "ahead.h"

#include <math.h>

#define SAMPLES (2U * SP1_BLOCK_FRAMES)

static inline uint32_t mag(float x)
{
    const union { float f; uint32_t u; } v = { .f = x };
    return v.u & 0x7fffffffU;
}

static bool over(const float *x, float limit)
{
    const uint32_t bound = mag(limit);
    uint32_t bad = 0U;
    for (unsigned i = 0U; i < SAMPLES; i += 4U)
        bad |= (bound - mag(x[i])) | (bound - mag(x[i + 1U])) |
               (bound - mag(x[i + 2U])) | (bound - mag(x[i + 3U]));
    return (bad >> 31) != 0U;
}

static float peak(const float *x)
{
    uint32_t top = 0U;
    for (unsigned i = 0U; i < SAMPLES; ++i) {
        const uint32_t m = mag(x[i]);
        if (m > top) top = m;
    }
    const union { uint32_t u; float f; } v = { .u = top };
    return v.f;
}

// largest share of the boost that keeps every sample inside the limit, the dry side already is
static float share(const float *dry, const float *wet, float limit)
{
    float g = 1.0f;
    for (unsigned i = 0U; i < SAMPLES; ++i) {
        const float d = dry[i], lift = wet[i] - d;
        if (fabsf(d + g * lift) <= limit) continue;
        g = ((lift > 0.0f ? limit : -limit) - d) / lift;
        if (!(g > 0.0f)) return 0.0f;
    }
    return g;
}

// gain at the edge between the outgoing block and the incoming one
static float step(sp1_ahead_gain_t *g, float need)
{
    const float cap = need < g->need ? need : g->need;
    g->need = need;
    if (cap <= g->edge) {
        g->edge = cap;
        g->hold = SP1_AHEAD_HOLD;
    } else if (g->hold) {
        --g->hold;
    } else {
        float up = g->edge + (1.0f - g->edge) * SP1_AHEAD_RELEASE;
        if (up > 0.9999f) up = 1.0f;
        g->edge = up < cap ? up : cap;
    }
    return g->edge;
}

const float *sp1_ahead_run(sp1_ahead_t *s, bool boosted, uint32_t *dither, float *out)
{
    const unsigned now = s->now, last = now ^ 1U;
    const float *mix = s->mix[now], *dry = s->dry[now];
    const float ceiling = s->ceiling;
    const bool drop = ceiling < s->last_ceiling;
    s->last_ceiling = ceiling;
    float limit = ceiling, tone = 1.0f;

    // a plain pass-through keeps its samples, the knee does not touch it either
    const bool pass = !*dither && ceiling >= SP1_AHEAD_CEILING;
    if (boosted) {
        if (over(dry, limit)) limit = peak(dry);
        if (over(mix, limit)) tone = share(dry, mix, limit);
    } else if (!pass && over(mix, limit)) {
        limit = peak(mix);
    }

    float m0 = s->main.edge;
    const float t0 = s->tone.edge;
    const float t1 = step(&s->tone, tone);
    float m1 = step(&s->main, ceiling / limit);
    const float *x = s->mix[last], *d = s->dry[last];
    if (!pass && drop && (over(x, ceiling) || (s->boosted[last] && over(d, ceiling)))) {
        float prev_lim = peak(x);
        if (s->boosted[last]) {
            const float pd = peak(d);
            if (pd > prev_lim) prev_lim = pd;
        }
        const float cap = ceiling / prev_lim;
        if (cap < m0) m0 = cap;
        if (cap < m1) {
            m1 = cap;
            s->main.edge = cap;
            s->main.hold = SP1_AHEAD_HOLD;
        }
    }
    s->boosted[now] = boosted;
    s->dither[now] = *dither != 0U;
    s->now = (uint8_t)last;
    *dither = s->dither[last];

    const float dt = (t1 - t0) * (1.0f / SP1_BLOCK_FRAMES), dm = (m1 - m0) * (1.0f / SP1_BLOCK_FRAMES);
    const bool lift = s->boosted[last] && (t0 < 1.0f || t1 < 1.0f);
    if (!lift && m0 >= 1.0f && m1 >= 1.0f) return x;

    float t = t0, m = m0;
    if (lift) {
        for (unsigned i = 0U; i < SAMPLES; i += 2U) {
            t += dt;
            m += dm;
            out[i] = (d[i] + (x[i] - d[i]) * t) * m;
            out[i + 1U] = (d[i + 1U] + (x[i + 1U] - d[i + 1U]) * t) * m;
        }
    } else {
        for (unsigned i = 0U; i < SAMPLES; i += 2U) {
            m += dm;
            out[i] = x[i] * m;
            out[i + 1U] = x[i + 1U] * m;
        }
    }
    return out;
}
