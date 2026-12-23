#ifndef SP1_STREAM_H
#define SP1_STREAM_H

#include "bed.h"
#include "hot.h"
#include "peq.h"
#include "unpack.h"

#define SP1_RING_FRAMES 1024U
#define SP1_RING_MASK (SP1_RING_FRAMES - 1U)
#define SP1_PULL (SP1_ATMOS_BLOCK_FRAMES + 4U)
#define SP1_BED_RESERVE_DB 18.0618f

static inline unsigned sp1_stride(unsigned channels)
{
    return channels == 8 ? 16 : 3 * channels;
}

static inline bool sp1_valid_packet(unsigned channels, unsigned bytes)
{
    unsigned stride = sp1_stride(channels);
    return (channels == 2 || channels == 6 || channels == 8) &&
           bytes >= stride * 47 && bytes <= stride * 49 && !(bytes % stride);
}

typedef struct {
    _Alignas(4) uint8_t packed[SP1_RING_FRAMES * 18];
    float lr[2 * SP1_PULL];
    int32_t ring[2 * (SP1_RING_FRAMES + SP1_ASRC_TAPS + SP1_PULL)];
    unsigned ready;
    uint32_t hold[8];
} sp1_stream_t;

static inline int32_t *sp1_history(sp1_stream_t *s, unsigned rd)
{
    return &s->ring[2 * ((rd - SP1_ASRC_TAPS) & SP1_RING_MASK)];
}

static inline void sp1_publish(sp1_stream_t *s, unsigned wr, unsigned n)
{
    unsigned mirror = SP1_ASRC_TAPS + SP1_PULL;
    if (wr + n > SP1_RING_FRAMES)
        SP1_COPY(s->ring, s->ring + 2 * SP1_RING_FRAMES, (wr + n - SP1_RING_FRAMES) * 8);
    if (wr < mirror)
        SP1_COPY(s->ring + 2 * (wr + SP1_RING_FRAMES), s->ring + 2 * wr,
                 (n < mirror - wr ? n : mirror - wr) * 8);
}

static inline void sp1_store_stereo(sp1_stream_t *s, unsigned wr, const uint8_t *src, unsigned frames)
{
    int32_t *out = s->ring + 2 * wr;
    for (unsigned i = 0; i < frames / 2; ++i, src += 12, out += 4)
        sp1_unpack4(src, out);
    if (frames & 1) {
        out[0] = sp1_unpack1(src);
        out[1] = sp1_unpack1(src + 3);
    }
    sp1_publish(s, wr, frames);
}

static inline void sp1_store_bed(sp1_stream_t *s, unsigned wr, const uint8_t *src,
                                 unsigned frames, unsigned stride)
{
    unsigned n = SP1_RING_FRAMES - wr;
    if (n > frames) n = frames;
    SP1_COPY(s->packed + wr * stride, src, n * stride);
    if (n < frames) SP1_COPY(s->packed, src + n * stride, (frames - n) * stride);
}

static inline uint32_t sp1_stage_bed(sp1_stream_t *s, sp1_bed_t *bed, unsigned rd, unsigned avail)
{
    unsigned pos = (rd + s->ready) & SP1_RING_MASK;
    unsigned frames = avail - s->ready;
    unsigned stride = sp1_stride(bed->channels);
    unsigned n = SP1_RING_FRAMES - pos;
    if (n > frames) n = frames;
    bool need_scan = false;
    for (unsigned ch = 0; ch < bed->channels; ++ch) {
        if (s->hold[ch] <= 80000U) { need_scan = true; break; }
    }
    bed->skip_scan = !need_scan;
    bed->activity = 0;
    SP1_ICODE(sp1_bed_process)(bed, s->packed + pos * stride, n * stride, s->lr, n);
    if (n < frames) SP1_ICODE(sp1_bed_process)(bed, s->packed, (frames - n) * stride,
                                               s->lr + 2 * n, frames - n);
    const unsigned samples = frames * 2U;
#if defined(__ARM_ARCH_7EM__) && defined(__ARM_FP)
    SP1_ICODE(sp1_cvt_f32_q28)(s->ring + 2U * pos, s->lr, samples);
#else
    for (unsigned i = 0; i < samples; ++i) {
        float x = s->lr[i] * 0x1p28f;
        s->ring[2 * pos + i] = x >= 0x1p31f ? INT32_MAX : x <= -0x1p31f ? INT32_MIN : (int32_t)x;
    }
#endif
    sp1_publish(s, pos, frames);
    s->ready = avail;
    uint32_t mask = 0;
    for (unsigned ch = 0; ch < bed->channels; ++ch) {
        if (need_scan) {
            if (bed->activity & (1U << ch)) s->hold[ch] = 96000;
            else s->hold[ch] = s->hold[ch] > frames ? s->hold[ch] - frames : 0;
        } else {
            s->hold[ch] = s->hold[ch] > frames ? s->hold[ch] - frames : 0;
        }
        if (s->hold[ch]) mask |= 1U << ch;
    }
    return mask;
}

#endif