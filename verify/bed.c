#include "bed.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

static void route(unsigned channels, uint32_t mask, sp1_atmos_layout_t layout)
{
    enum { frames = 144 };
    size_t stride = 3U * channels;
    for (unsigned ch = 0; ch < channels; ++ch) {
        sp1_bed_t bed;
        uint8_t packet[frames * 24] = {0};
        float input[frames * 8] = {0}, expected[frames * 2], actual[frames * 2];
        assert(sp1_bed_init(&bed, channels, mask, 48000, 24, SP1_ATMOS_MID));
        assert(bed.renderer.layout == layout);
        sp1_atmos_state_t direct = bed.renderer;
        uint8_t *p = packet + 3 * ch;
        p[0] = 1;
        p[stride + 2] = 128;
        p[2 * stride] = p[2 * stride + 1] = 255;
        p[2 * stride + 2] = 127;
        input[ch] = 0x1p-23f;
        input[8 + ch] = -1;
        input[16 + ch] = 1 - 0x1p-23f;
        sp1_atmos_process_f32_to_stereo(&direct, input, expected, frames);
        assert(!sp1_bed_process(&bed, packet, stride - 1, actual, frames));
        assert(!sp1_bed_process(&bed, packet, 49 * stride, actual, 48));
        assert(sp1_bed_process(&bed, packet, 47 * stride, actual, frames) == 47);
        assert(sp1_bed_process(&bed, packet + 47 * stride, 97 * stride, actual + 94, 97) == 97);
        float energy = 0;
        for (unsigned i = 0; i < 2 * frames; ++i) {
            assert(fabsf(expected[i] - actual[i]) < 1e-5f);
            energy += actual[i] * actual[i];
        }
        assert(energy > 0);
    }
}

int main(void)
{
    sp1_bed_t bed;
    route(6, 0x60f, SP1_LAYOUT_5_1);
    route(8, 0x63f, SP1_LAYOUT_7_1);
    route(8, 0x560f, SP1_LAYOUT_5_1_2);
    assert(!sp1_bed_init(&bed, 2, 3, 48000, 24, SP1_ATMOS_MID));
    assert(!sp1_bed_init(&bed, 6, 0x63f, 48000, 24, SP1_ATMOS_MID));
    assert(!sp1_bed_init(&bed, 8, 0, 48000, 24, SP1_ATMOS_MID));
    assert(!sp1_bed_init(&bed, 6, 0x60f, 48000, 16, SP1_ATMOS_MID));
    assert(!sp1_bed_init(&bed, 6, 0x60f, 44100, 24, SP1_ATMOS_MID));
    printf("packed bed routing: PASS (%zu bytes)\n", sizeof(bed));
    return 0;
}
