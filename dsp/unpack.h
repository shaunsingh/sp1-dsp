#ifndef SP1_UNPACK_H
#define SP1_UNPACK_H

#include <stdint.h>
#include <string.h>

static inline void sp1_unpack4(const uint8_t *src, int32_t *dst)
{
    uint32_t w[3];
    memcpy(w, src, sizeof(w));
    dst[0] = (int32_t)(w[0] << 8);
    dst[1] = (int32_t)((w[0] >> 24 << 8) | (w[1] << 16));
    dst[2] = (int32_t)((w[1] >> 16 << 8) | (w[2] << 24));
    dst[3] = (int32_t)(w[2] & 0xffffff00U);
}

static inline int32_t sp1_unpack1(const uint8_t *p)
{
    return (int32_t)((uint32_t)p[0] << 8 | (uint32_t)p[1] << 16 | (uint32_t)p[2] << 24);
}

#endif
