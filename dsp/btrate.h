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

/* one tick per 250 ms, hold during concealment, rebuffer or pause */
static inline uint64_t btrate_tick(btrate *s, uint32_t hz, uint32_t level, bool hold)
{
    if (hz != 44100 && hz != 48000) return 0;
    if (!hold) {
        /* alpha = 1 - exp(-0.25 / 2) */
        s->ema += 0.1175030974f * ((float)level - 8820 - s->ema);
        float i = btrate_limit(s->integral + 0.045f * s->ema);
        float u = 2 * s->ema + i;
        if ((u <= 500 || s->ema < 0) && (u >= -500 || s->ema > 0))
            s->integral = i;
        s->ppm = btrate_limit(u);
    }
    double nominal = hz == 44100 ? 0.91875 : 1.0;
    return (uint64_t)(nominal * 4294967296.0 * (1 + (double)s->ppm * 1e-6) + 0.5);
}
#endif
