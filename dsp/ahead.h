#ifndef SP1_AHEAD_H
#define SP1_AHEAD_H

#include "dsp.h"
#include <string.h>

// one block of lookahead: the tone boost yields first, then the whole mix, the knee in emit is only a backstop
// both gains move linearly between block edges and every edge honours the blocks on either side of it,
// so no sample can pass the ceiling

// longer than half a 20 hz cycle, a steady bass note holds one gain instead of pumping
#define SP1_AHEAD_HOLD 20U
// 1 - exp(-64 / (48000 * 0.25))
#define SP1_AHEAD_RELEASE 0.0053191f
// where the output knee starts, nothing under it is bent
#define SP1_AHEAD_CEILING 0.95f

typedef struct {
    float edge, need;
    uint32_t hold;
} sp1_ahead_gain_t;

typedef struct sp1_ahead {
    float mix[2][2U * SP1_BLOCK_FRAMES], dry[2][2U * SP1_BLOCK_FRAMES];
    sp1_ahead_gain_t tone, main;
    float ceiling, last_ceiling;
    uint8_t boosted[2], dither[2];
    uint8_t now;
} sp1_ahead_t;

static inline void sp1_ahead_reset(sp1_ahead_t *s)
{
    memset(s->mix, 0, sizeof(s->mix));
    memset(s->boosted, 0, sizeof(s->boosted));
    memset(s->dither, 0, sizeof(s->dither));
    s->tone = s->main = (sp1_ahead_gain_t){ 1.0f, 1.0f, 0U };
}

static inline void sp1_ahead_init(sp1_ahead_t *s)
{
    memset(s, 0, sizeof(*s));
    s->ceiling = s->last_ceiling = SP1_AHEAD_CEILING;
    sp1_ahead_reset(s);
}

// takes the block in slot now at output level and returns the one before it, in out or in place
// dither carries the flag of the block going in and comes back with the one going out
const float *sp1_ahead_run(sp1_ahead_t *s, bool boosted, uint32_t *dither, float *out);

#endif
