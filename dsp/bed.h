#ifndef SP1_BED_H
#define SP1_BED_H

#include "atmos.h"

#define SP1_MASK_51  0x060fU
#define SP1_MASK_71  0x063fU
#define SP1_MASK_512 0x560fU

typedef struct {
    sp1_atmos_state_t renderer;
    unsigned channels, bytes;
    uint32_t activity;
    uint32_t scan; // channels to scan for activity
    _Alignas(4) int16_t pcm16[SP1_ATMOS_BLOCK_FRAMES * SP1_ATMOS_MAX_CHANNELS];
} sp1_bed_t;

size_t sp1_bed_size(void);
bool sp1_bed_init(sp1_bed_t *bed, unsigned channels, uint32_t mask, unsigned rate,
                  unsigned bits, sp1_atmos_binaural_mode_t mode);
// disjoint buffers, capacity in stereo frames, zero on invalid input
size_t sp1_bed_process(sp1_bed_t *bed, const uint8_t *pcm, size_t bytes,
                       float *lr, size_t capacity);

#endif
