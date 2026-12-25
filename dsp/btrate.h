#ifndef BTRATE_H
#define BTRATE_H
#include <stdbool.h>
#include <stdint.h>

typedef struct {
    float ema, integral, ppm;
} btrate;

static inline float btrate_limit(float x)
{
    return x > 500 ? 500 : x < -500 ? -500 : x;
}

/* frames held back, 300 ms at 44.1 khz */
#define BTRATE_TARGET 13230U

/* 5 ms either way is where packets land anyway */
#define BTRATE_QUIET 220.0f

/* one tick per 250 ms, hold during concealment, rebuffer or pause
 * 25 ms of slow jitter asks for 130 ppm, a clock 200 ppm off is met with 25 ms less or more in the queue
 * the integral takes over from there in a few minutes, damping 0.86
 */
static inline uint64_t btrate_tick(btrate *s, uint32_t hz, uint32_t level, bool hold)
{
    if (hz != 44100 && hz != 48000) return 0;
    if (!hold) {
        /* alpha = 1 - exp(-0.25 / 2) */
        s->ema += 0.1175030974f * ((float)level - BTRATE_TARGET - s->ema);
        float e = s->ema > BTRATE_QUIET ? s->ema - BTRATE_QUIET : s->ema < -BTRATE_QUIET ? s->ema + BTRATE_QUIET : 0;
        float i = btrate_limit(s->integral + 0.00015f * e);
        float u = 0.2f * e + i;
        if ((u <= 500 || e < 0) && (u >= -500 || e > 0))
            s->integral = i;
        s->ppm = btrate_limit(u);
    }
    double nominal = hz == 44100 ? 0.91875 : 1.0;
    return (uint64_t)(nominal * 4294967296.0 * (1 + (double)s->ppm * 1e-6) + 0.5);
}
#endif
