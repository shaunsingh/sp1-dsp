#include "../fw/src/stream.h"
#include <assert.h>
#include <stdio.h>
#include <math.h>

int main(void)
{
    for (unsigned i = 47; i <= 49; ++i) {
        assert(sp1_valid_packet(2, 6*i) && sp1_valid_packet(6, 18*i));
        assert(!sp1_valid_packet(6, 6*i) && !sp1_valid_packet(2, 18*i));
        assert(sp1_valid_packet(8, 16*i) && !sp1_valid_packet(8, 24*i));
    }
    assert(!sp1_valid_packet(6, 0) && !sp1_valid_packet(6, 863));
    assert(!sp1_valid_packet(6, 870) && !sp1_valid_packet(6, 900));
    static sp1_stream_t s;
    static sp1_bed_t bed, ref;
    assert(sp1_bed_init(&bed, 6, SP1_MASK_51, 48000, 24, SP1_ATMOS_MID));
    ref = bed;
    uint8_t data[144 * 18] = {0};
    float expected[288];
    for (unsigned i = 0; i < 144; ++i) data[18*i + 2] = (uint8_t)(1 + i % 64);
    assert(sp1_bed_process(&ref, data, sizeof(data), expected, 144) == 144);
    unsigned rd = 990, wr = rd;
    for (unsigned n = 47, offset = 0; n <= 49; offset += n++) {
        sp1_store_bed(&s, wr, data + 18 * offset, n, 18);
        wr = (wr + n) & SP1_RING_MASK;
    }
    for (unsigned offset = 0; offset < 144; ) {
        unsigned total = (wr - rd) & SP1_RING_MASK;
        unsigned avail = total < SP1_PULL ? total : SP1_PULL;
        assert(sp1_stage_bed(&s, &bed, rd, avail) == 1);
        unsigned count = avail == SP1_PULL ? 63 : avail;
        for (unsigned i = 0; i < 2 * count; ++i)
            assert(fabsf((float)sp1_history(&s, rd)[2 * SP1_ASRC_TAPS + i] / 268435456.0f - expected[2*offset+i]) < 1e-5f);
        s.ready -= count;
        rd = (rd + count) & SP1_RING_MASK;
        offset += count;
    }
    assert(!s.ready);
    puts("usb packed framing, activity, wrap and retained lookahead: PASS");
}
