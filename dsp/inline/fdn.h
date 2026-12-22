#ifndef SP1_INLINE_FDN_H
#define SP1_INLINE_FDN_H

#include <stdint.h>

static inline uint32_t sp1_fdn_run(uint32_t rem, uint32_t d0, uint32_t d1,
                                   uint32_t d2, uint32_t d3)
{
    if (rem > d0) rem = d0;
    if (rem > d1) rem = d1;
    if (rem > d2) rem = d2;
    if (rem > d3) rem = d3;
    return rem;
}

static inline uint32_t sp1_fdn_next(uint32_t pos, uint32_t n, uint32_t len)
{
    return pos + n == len ? 0U : pos + n;
}

#endif
