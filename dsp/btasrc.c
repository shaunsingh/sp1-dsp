#include "btasrc.h"
#include "bytes.h"
#include "btphase.h"
#include "hot.h"
#include <string.h>

#if defined(__ARM_ARCH_7EM__)
_Static_assert(sizeof(sp1_btasrc_run_t) == 20, "descriptor size");
#else
static float dot(const int16_t *x, const int16_t *row)
{
    int32_t sum = 0;
    for (unsigned j = 0; j < SP1_BTASRC_TAPS; j++) sum += x[j] * row[j];
    return sum * 0x1p-30f;
}

uint32_t sp1_btasrc_run_q15(const int16_t bank[][SP1_BTASRC_TAPS],
                            const int16_t *left, const int16_t *right,
                            sp1_btasrc_run_t *run)
{
    uint64_t pos = run->phase;
    uint64_t step = ((uint64_t)run->step_hi << 32) | run->step_lo;
    for (unsigned i = 0; i < run->frames; ++i, pos += step) {
        unsigned row = (uint32_t)pos >> 25;
        float t = (pos & 0x1ffffff) * 0x1p-25f;
        for (unsigned c = 0; c < 2; ++c) {
            const int16_t *x = (c ? right : left) + (pos >> 32);
            float a = dot(x, bank[row]);
            volatile float delta = (dot(x, bank[row + 1]) - a) * t;
            run->dst[2*i+c] = (a + delta) * 1.25f;
        }
    }
    run->phase = (uint32_t)pos;
    return pos >> 32;
}
#endif

size_t btasrc_push(btasrc *s, const int16_t *left, const int16_t *right, size_t n)
{
    if (n > s->capacity - s->level) n = s->capacity - s->level;
    if (!n) return 0;
    uint32_t tail = (s->head + s->level) % s->capacity;
    for (size_t i = 0; i < n; ++i) {
        s->plane[0][tail] = left[i];
        s->plane[1][tail] = right[i];
        if (++tail == s->capacity) tail = 0;
    }
    s->level += n;
    return n;
}

SP1_RAMTEXT size_t btasrc_pull(btasrc *s, uint64_t step, float *dst, size_t n)
{
    enum { history = SP1_BTASRC_TAPS - 1 };
    int16_t x[2][history + BTASRC_BLOCK + 1];
    if (!step || step > 4297114780ULL || !dst) return 0;
    if (n > BTASRC_BLOCK) n = BTASRC_BLOCK;
    /* the final carry can consume one frame beyond the last window */
    size_t need = 0;
    while (n) {
        uint64_t last = s->phase + (n - 1) * step;
        need = (last >> 32) + 1;
        if (need < ((last + step) >> 32)) need = (last + step) >> 32;
        if (need <= s->level) break;
        --n;
    }
    if (!n) return 0;
    size_t first = s->capacity - s->head;
    if (first > need) first = need;
    for (int c = 0; c < 2; c++) {
        sp1_bytes(x[c], s->history[c], sizeof s->history[c]);
        sp1_bytes(x[c]+history, s->plane[c]+s->head, first * sizeof(int16_t));
        sp1_bytes(x[c]+history+first, s->plane[c], (need-first) * sizeof(int16_t));
    }
    sp1_btasrc_run_t run = {s->phase, (uint32_t)step, step >> 32, dst, n};
    uint32_t used = sp1_btasrc_run_q15(sp1_btasrc_q15, x[0], x[1], &run);
    for (int c = 0; c < 2; c++)
        sp1_bytes(s->history[c], x[c]+used, sizeof s->history[c]);
    s->phase = run.phase;
    s->head = (s->head + used) % s->capacity;
    s->level -= used;
    return n;
}
