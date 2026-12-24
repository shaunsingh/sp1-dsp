#ifndef VERIFY_RANDOM_H
#define VERIFY_RANDOM_H
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#define CASES 1048576u

static inline uint32_t rnd(void)
{
    static uint32_t x = 0xad246135u;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    return x;
}
#endif
