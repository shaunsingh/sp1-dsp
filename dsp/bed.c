#include "bed.h"
#include "hot.h"
#include "unpack.h"
#include <string.h>
#if defined(__ARM_FEATURE_SIMD32)
#include <arm_acle.h>
#endif

_Static_assert(SP1_ATMOS_XFADE_FRAMES <= SP1_ATMOS_BLOCK_FRAMES, "startup buffer");

size_t sp1_bed_size(void)
{
    return sizeof(sp1_bed_t);
}

bool sp1_bed_init(sp1_bed_t *bed, unsigned channels, uint32_t mask, unsigned rate,
                  unsigned bits, sp1_atmos_binaural_mode_t mode)
{
    if (!bed) return false;
    bed->channels = 0;
    if (rate != SP1_ATMOS_SAMPLE_RATE_HZ || (bits != 24 && !(bits == 16 && channels == 8)) ||
        (unsigned)mode >= SP1_ATMOS_MODE_COUNT) return false;
    sp1_atmos_layout_t layout;
    if (channels == 6 && mask == SP1_MASK_51) layout = SP1_LAYOUT_5_1;
    else if (channels == 8 && mask == SP1_MASK_71) layout = SP1_LAYOUT_7_1;
    else if (channels == 8 && mask == SP1_MASK_512) layout = SP1_LAYOUT_5_1_2;
    else return false;

    bed->channels = channels;
    bed->bytes = bits / 8;
    bed->activity = 0;
    bed->scan = ~0U;
    sp1_atmos_init(&bed->renderer);
    sp1_atmos_set_layout(&bed->renderer, layout);
    sp1_atmos_set_mode(&bed->renderer, mode);
    // settle startup transitions before the first impulse
    float silence[2 * SP1_ATMOS_XFADE_FRAMES] = {0};
    memset(bed->pcm16, 0, sizeof(bed->pcm16));
    sp1_atmos_process_i16_to_stereo(&bed->renderer, bed->pcm16, silence, SP1_ATMOS_XFADE_FRAMES);
    return true;
}

// channels with any sample beyond +/-1 lsb, pcm is word aligned
static inline uint32_t bed_scan_i16(const int16_t *pcm, size_t frames)
{
    uint32_t act = 0U;
#if defined(__ARM_FEATURE_SIMD32)
    uint32_t a = 0U, b = 0U, c = 0U, d = 0U;
    for (size_t i = 0; i < frames; ++i, pcm += 8) {
        const int16_t *at = __builtin_assume_aligned(pcm, 4);
        uint32_t w0, w1, w2, w3;
        memcpy(&w0, at, 4);
        memcpy(&w1, at + 2, 4);
        memcpy(&w2, at + 4, 4);
        memcpy(&w3, at + 6, 4);
        a |= __uqsub16(__uadd16(w0, 0x00010001U), 0x00020002U);
        b |= __uqsub16(__uadd16(w1, 0x00010001U), 0x00020002U);
        c |= __uqsub16(__uadd16(w2, 0x00010001U), 0x00020002U);
        d |= __uqsub16(__uadd16(w3, 0x00010001U), 0x00020002U);
    }
    const uint32_t lane[4] = { a, b, c, d };
    for (unsigned i = 0; i < 4U; ++i) {
        if (lane[i] & 0xffffU) act |= 1U << (2U * i);
        if (lane[i] >> 16) act |= 2U << (2U * i);
    }
#else
    for (size_t i = 0; i < 8U * frames; ++i)
        if ((uint16_t)(pcm[i] + 1) > 2U) act |= 1U << (i & 7U);
#endif
    return act;
}

// channels with any 24-bit sample beyond +/-265 lsb
static inline uint32_t bed_scan_i24(const uint8_t *pcm, size_t frames, unsigned channels, uint32_t scan)
{
    uint32_t act = 0U;
    for (unsigned ch = 0; ch < channels; ++ch) {
        if (!(scan & (1U << ch))) continue;
        const uint8_t *p = pcm + 3U * ch;
        for (size_t i = 0; i < frames; ++i, p += 3U * channels) {
            if ((uint32_t)sp1_unpack1(p) + 67840U <= 135680U) continue;
            act |= 1U << ch;
            break;
        }
    }
    return act;
}

SP1_RAMFUNC __attribute__((noinline)) size_t sp1_bed_process(sp1_bed_t *bed, const uint8_t *pcm,
                                                             size_t bytes, float *lr, size_t capacity)
{
    if (!bed || !pcm || !lr || (bed->channels != 6 && bed->channels != 8)) return 0;
    size_t stride = bed->bytes * bed->channels;
    size_t frames = bytes / stride;
    if (bytes % stride || frames > capacity) return 0;
    uint32_t act = bed->activity;
    const uint32_t scan = bed->scan;
    for (size_t base = 0; base < frames; ) {
        size_t n = frames - base;
        if (n > SP1_ATMOS_BLOCK_FRAMES) n = SP1_ATMOS_BLOCK_FRAMES;
        if (bed->bytes == 2) {
            const int16_t *src16 = (const int16_t *)(const void *)pcm;
            if ((uintptr_t)pcm & 3U) {
                memcpy(bed->pcm16, pcm, n * stride);
                src16 = bed->pcm16;
            }
            if (scan) act |= bed_scan_i16(src16, n) & scan;
            sp1_atmos_process_i16_to_stereo(&bed->renderer, src16, lr + 2U * base, n);
        } else {
            if (scan) act |= bed_scan_i24(pcm, n, bed->channels, scan);
            sp1_atmos_process_i24_to_stereo(&bed->renderer, pcm, bed->channels, lr + 2U * base, n);
        }
        pcm += n * stride;
        base += n;
    }
    bed->activity = act;
    return frames;
}
