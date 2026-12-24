/* a2dp sbc media payload unpacker and fragment reassembler */
#ifndef SP1_A2DPSBC_H
#define SP1_A2DPSBC_H

#include <stddef.h>
#include <stdint.h>

#define A2DPSBC_SYNCWORD        0x9CU
#define A2DPSBC_MAX_FRAMES      15U
#define A2DPSBC_FRAG_BUF_SIZE   1600U

typedef enum {
    A2DPSBC_OK = 0,
    A2DPSBC_MORE = 1,
    A2DPSBC_ERR_NULL = -1,
    A2DPSBC_ERR_SHORT = -2,
    A2DPSBC_ERR_BAD_FLAGS = -3,
    A2DPSBC_ERR_ZERO_COUNT = -4,
    A2DPSBC_ERR_SYNC = -5,
    A2DPSBC_ERR_BITPOOL = -6,
    A2DPSBC_ERR_TRUNC = -7,
    A2DPSBC_ERR_CRC = -8,
    A2DPSBC_ERR_TRAILING = -9,
    A2DPSBC_ERR_FRAG_NO_START = -10,
    A2DPSBC_ERR_FRAG_SEQ_GAP = -11,
    A2DPSBC_ERR_FRAG_COUNT = -12,
    A2DPSBC_ERR_FRAG_OVERFLOW = -13
} a2dpsbc_err_t;

typedef struct {
    uint32_t sample_rate_hz;
    uint8_t blocks;
    uint8_t mode;
    uint8_t alloc_method;
    uint8_t subbands;
    uint8_t bitpool;
    uint8_t crc;
    uint16_t frame_len;
} a2dpsbc_frame_info_t;

typedef struct {
    const uint8_t *data;
    uint16_t len;
    a2dpsbc_frame_info_t info;
} a2dpsbc_frame_t;

typedef struct {
    uint8_t count;
    a2dpsbc_frame_t frames[A2DPSBC_MAX_FRAMES];
} a2dpsbc_out_t;

typedef struct {
    uint32_t frames_ok;
    uint32_t frags_ok;
    uint32_t frag_aborts;
    uint32_t err_short;
    uint32_t err_flags;
    uint32_t err_zero_count;
    uint32_t err_sync;
    uint32_t err_bitpool;
    uint32_t err_trunc;
    uint32_t err_crc;
    uint32_t err_trailing;
    uint32_t err_frag_no_start;
    uint32_t err_frag_seq_gap;
    uint32_t err_frag_count;
    uint32_t err_frag_overflow;
} a2dpsbc_stats_t;

typedef struct {
    uint8_t frag_active;
    uint8_t frag_remain;
    uint16_t frag_expect_seq;
    uint16_t frag_len;
    uint8_t frag_buf[A2DPSBC_FRAG_BUF_SIZE];
    a2dpsbc_stats_t stats;
} a2dpsbc_state_t;

void a2dpsbc_init(a2dpsbc_state_t *st);
void a2dpsbc_reset_frag(a2dpsbc_state_t *st);

/* validate one sbc frame header, length, and crc8 */
a2dpsbc_err_t a2dpsbc_check_frame(const uint8_t *data, size_t len,
                                  a2dpsbc_frame_info_t *info);

/* unpack one a2dp sbc media payload (1-byte header + sbc bytes) */
a2dpsbc_err_t a2dpsbc_unpack(a2dpsbc_state_t *st, uint16_t seq16,
                             const uint8_t *payload, size_t len,
                             a2dpsbc_out_t *out);

#endif
