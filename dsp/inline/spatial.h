#ifndef SP1_INLINE_SPATIAL_H
#define SP1_INLINE_SPATIAL_H

#include "../spatial.h"
#include <math.h>
#include <string.h>

#define SP1_SPATIAL_DENORM 1.0e-20f

static inline float sp1_sp_clampf(float x, float lo, float hi)
{
    if (x < lo) return lo;
    if (x > hi) return hi;
    return x;
}

static inline void sp1_sp_sanitize_pair(const float *p, float *xl, float *xr)
{
    uint32_t bl, br;
    memcpy(&bl, &p[0], sizeof(bl));
    memcpy(&br, &p[1], sizeof(br));
    *xl = ((bl & 0x7F800000U) == 0x7F800000U) ? 0.0f : p[0];
    *xr = ((br & 0x7F800000U) == 0x7F800000U) ? 0.0f : p[1];
}

static inline float sp1_sp_flush(float x)
{
#if !defined(__ARM_ARCH_7EM__)
    uint32_t bits;
    memcpy(&bits, &x, sizeof(bits));
    if ((bits & 0x7F800000U) == 0U || (x > -SP1_SPATIAL_DENORM && x < SP1_SPATIAL_DENORM)) return 0.0f;
#endif
    return x;
}

static inline float sp1_sp_frac_delay(const float *buf, uint32_t wr,
                                      uint32_t mask, uint32_t itd_i, float itd_f)
{
    uint32_t i0 = (wr - itd_i) & mask;
    uint32_t i1 = (i0 - 1U) & mask;
    return buf[i0] + itd_f * (buf[i1] - buf[i0]);
}

#endif
