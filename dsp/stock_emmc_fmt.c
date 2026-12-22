/*
 * SP-1 Stock eMMC 8-ch 24-bit/48 kHz Sector Codec (dsp/stock_emmc_fmt.c)
 *
 * Sector layout (8,192 bytes total):
 *   4 sub-blocks x (85 frames x 8 ch x 3 B signed LE24 + 8 B trailer)
 *   = 4 x (2,040 + 8) = 8,192 bytes (340 frames total).
 */
#include "sp1_dsp_contract.h"

#define SP1_EMMC_SUBBLOCKS      4U
#define SP1_EMMC_SUBBLOCK_FR    85U
#define SP1_EMMC_CHANNELS       8U
#define SP1_EMMC_TRAILER_BYTES  8U
#define SP1_EMMC_SUBBLOCK_PCM   (SP1_EMMC_SUBBLOCK_FR * SP1_EMMC_CHANNELS * 3U) /* 2040 */
#define SP1_EMMC_SUBBLOCK_BYTES (SP1_EMMC_SUBBLOCK_PCM + SP1_EMMC_TRAILER_BYTES) /* 2048 */

bool sp1_emmc_decode_sector(const uint8_t sector[SP1_EMMC_SECTOR_BYTES],
                            int32_t out_pcm_8ch[SP1_EMMC_SECTOR_FRAMES * 8U],
                            uint8_t out_trailers[4][8])
{
    if (sector == NULL || out_pcm_8ch == NULL || out_trailers == NULL) {
        return false;
    }

    size_t out_idx = 0U;
    for (size_t sb = 0U; sb < SP1_EMMC_SUBBLOCKS; sb++) {
        const uint8_t *base = &sector[sb * SP1_EMMC_SUBBLOCK_BYTES];
        size_t pos = 0U;
        for (size_t f = 0U; f < SP1_EMMC_SUBBLOCK_FR; f++) {
            for (size_t c = 0U; c < SP1_EMMC_CHANNELS; c++) {
                const uint32_t u = (uint32_t)base[pos] |
                                   ((uint32_t)base[pos + 1U] << 8) |
                                   ((uint32_t)base[pos + 2U] << 16);
                /* Sign-extend 24-bit two's complement to 32-bit int */
                const int32_t s = ((int32_t)(u << 8)) >> 8;
                out_pcm_8ch[out_idx++] = s;
                pos += 3U;
            }
        }
        for (size_t t = 0U; t < SP1_EMMC_TRAILER_BYTES; t++) {
            out_trailers[sb][t] = base[SP1_EMMC_SUBBLOCK_PCM + t];
        }
    }
    return true;
}

bool sp1_emmc_encode_sector(const int32_t in_pcm_8ch[SP1_EMMC_SECTOR_FRAMES * 8U],
                            const uint8_t in_trailers[4][8],
                            uint8_t out_sector[SP1_EMMC_SECTOR_BYTES])
{
    if (in_pcm_8ch == NULL || in_trailers == NULL || out_sector == NULL) {
        return false;
    }

    size_t in_idx = 0U;
    for (size_t sb = 0U; sb < SP1_EMMC_SUBBLOCKS; sb++) {
        uint8_t *base = &out_sector[sb * SP1_EMMC_SUBBLOCK_BYTES];
        size_t pos = 0U;
        for (size_t f = 0U; f < SP1_EMMC_SUBBLOCK_FR; f++) {
            for (size_t c = 0U; c < SP1_EMMC_CHANNELS; c++) {
                const int32_t s = in_pcm_8ch[in_idx++];
                if (s > 8388607 || s < -8388608) {
                    return false;
                }
                const uint32_t u = (uint32_t)s & 0x00FFFFFFU;
                base[pos] = (uint8_t)(u & 0xFFU);
                base[pos + 1U] = (uint8_t)((u >> 8) & 0xFFU);
                base[pos + 2U] = (uint8_t)((u >> 16) & 0xFFU);
                pos += 3U;
            }
        }
        for (size_t t = 0U; t < SP1_EMMC_TRAILER_BYTES; t++) {
            base[SP1_EMMC_SUBBLOCK_PCM + t] = in_trailers[sb][t];
        }
    }
    return true;
}
