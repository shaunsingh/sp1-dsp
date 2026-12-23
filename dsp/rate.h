#ifndef SP1_RATE_H
#define SP1_RATE_H

#include <stdint.h>

typedef struct {
    unsigned blocks;
    float origin, target, integral;
    uint64_t step;
} sp1_rate_t;

// interpolate fill between usb packets, subtract the unconsumed fractional advance
static inline uint64_t sp1_rate_step(sp1_rate_t *s, unsigned fill, uint64_t phase, uint32_t age_ticks)
{
    const uint64_t one = UINT64_C(1) << 32;
    if (s->blocks && --s->blocks) return s->step;
    s->blocks = 750;
    float depth = (float)fill + (float)age_ticks * .003f - (float)phase * 0x1p-32f;
    if (!s->step) {
        s->origin = depth;
        s->step = one;
    } else {
        // acquire the clock slope over one second, then track slow drift
        if (s->target == 0) {
            s->integral = depth - s->origin;
            s->target = depth < 192 ? 192 : depth > 384 ? 384 : depth;
        }
        float error = depth - s->target;
        s->integral += error * .00390625f;
        if (s->integral > 48) s->integral = 48;
        if (s->integral < -48) s->integral = -48;
        float correction = s->integral + error * .12109375f;
        s->step = one + (int64_t)(correction * (0x1p32f / 48000.0f));
    }
    return s->step;
}

#endif
