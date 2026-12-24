#ifndef BTASRC_H
#define BTASRC_H
#include <stddef.h>
#include <stdint.h>

#ifndef SP1_BTASRC_TAPS
#define SP1_BTASRC_TAPS 20
#endif
#define BTASRC_BLOCK 64u

/* zero initialize, storage belongs to caller */
typedef struct {
    int16_t *plane[2];
    uint32_t capacity, head, level, phase;
    int16_t history[2][SP1_BTASRC_TAPS - 1];
} btasrc;

size_t btasrc_push(btasrc *s, const int16_t *left, const int16_t *right, size_t n);
/* returns interleaved stereo frames produced, at most one block */
size_t btasrc_pull(btasrc *s, uint64_t step, float *dst, size_t n);
#endif
