/* a2dp sbc media payload unpacker and fragment reassembler */
#include "a2dpsbc.h"
#include <string.h>

static const uint32_t k_sbc_rates[4] = { 16000U, 32000U, 44100U, 48000U };

static const uint8_t k_crc8_tab[256] = {
    0x00, 0x1d, 0x3a, 0x27, 0x74, 0x69, 0x4e, 0x53,
    0xe8, 0xf5, 0xd2, 0xcf, 0x9c, 0x81, 0xa6, 0xbb,
    0xcd, 0xd0, 0xf7, 0xea, 0xb9, 0xa4, 0x83, 0x9e,
    0x25, 0x38, 0x1f, 0x02, 0x51, 0x4c, 0x6b, 0x76,
    0x87, 0x9a, 0xbd, 0xa0, 0xf3, 0xee, 0xc9, 0xd4,
    0x6f, 0x72, 0x55, 0x48, 0x1b, 0x06, 0x21, 0x3c,
    0x4a, 0x57, 0x70, 0x6d, 0x3e, 0x23, 0x04, 0x19,
    0xa2, 0xbf, 0x98, 0x85, 0xd6, 0xcb, 0xec, 0xf1,
    0x13, 0x0e, 0x29, 0x34, 0x67, 0x7a, 0x5d, 0x40,
    0xfb, 0xe6, 0xc1, 0xdc, 0x8f, 0x92, 0xb5, 0xa8,
    0xde, 0xc3, 0xe4, 0xf9, 0xaa, 0xb7, 0x90, 0x8d,
    0x36, 0x2b, 0x0c, 0x11, 0x42, 0x5f, 0x78, 0x65,
    0x94, 0x89, 0xae, 0xb3, 0xe0, 0xfd, 0xda, 0xc7,
    0x7c, 0x61, 0x46, 0x5b, 0x08, 0x15, 0x32, 0x2f,
    0x59, 0x44, 0x63, 0x7e, 0x2d, 0x30, 0x17, 0x0a,
    0xb1, 0xac, 0x8b, 0x96, 0xc5, 0xd8, 0xff, 0xe2,
    0x26, 0x3b, 0x1c, 0x01, 0x52, 0x4f, 0x68, 0x75,
    0xce, 0xd3, 0xf4, 0xe9, 0xba, 0xa7, 0x80, 0x9d,
    0xeb, 0xf6, 0xd1, 0xcc, 0x9f, 0x82, 0xa5, 0xb8,
    0x03, 0x1e, 0x39, 0x24, 0x77, 0x6a, 0x4d, 0x50,
    0xa1, 0xbc, 0x9b, 0x86, 0xd5, 0xc8, 0xef, 0xf2,
    0x49, 0x54, 0x73, 0x6e, 0x3d, 0x20, 0x07, 0x1a,
    0x6c, 0x71, 0x56, 0x4b, 0x18, 0x05, 0x22, 0x3f,
    0x84, 0x99, 0xbe, 0xa3, 0xf0, 0xed, 0xca, 0xd7,
    0x35, 0x28, 0x0f, 0x12, 0x41, 0x5c, 0x7b, 0x66,
    0xdd, 0xc0, 0xe7, 0xfa, 0xa9, 0xb4, 0x93, 0x8e,
    0xf8, 0xe5, 0xc2, 0xdf, 0x8c, 0x91, 0xb6, 0xab,
    0x10, 0x0d, 0x2a, 0x37, 0x64, 0x79, 0x5e, 0x43,
    0xb2, 0xaf, 0x88, 0x95, 0xc6, 0xdb, 0xfc, 0xe1,
    0x5a, 0x47, 0x60, 0x7d, 0x2e, 0x33, 0x14, 0x09,
    0x7f, 0x62, 0x45, 0x58, 0x0b, 0x16, 0x31, 0x2c,
    0x97, 0x8a, 0xad, 0xb0, 0xe3, 0xfe, 0xd9, 0xc4
};

static uint8_t sbc_crc8(const uint8_t *data, unsigned nch, unsigned nsb, unsigned joint)
{
    unsigned nbit = nch * nsb * 4U + (joint ? nsb : 0U);
    unsigned full_bytes = nbit / 8U;
    unsigned i;
    uint8_t crc = 0x0FU;

    crc = k_crc8_tab[crc ^ data[1]];
    crc = k_crc8_tab[crc ^ data[2]];
    for (i = 0U; i < full_bytes; i++) {
        crc = k_crc8_tab[crc ^ data[4U + i]];
    }
    if ((nbit & 7U) != 0U) {
        crc = (uint8_t)((uint8_t)(crc << 4) ^ k_crc8_tab[(crc >> 4) ^ (data[4U + full_bytes] >> 4)]);
    }
    return crc;
}

static a2dpsbc_err_t record_err(a2dpsbc_state_t *st, a2dpsbc_err_t err)
{
    if (st == NULL) {
        return err;
    }
    switch (err) {
    case A2DPSBC_ERR_SHORT: st->stats.err_short++; break;
    case A2DPSBC_ERR_BAD_FLAGS: st->stats.err_flags++; break;
    case A2DPSBC_ERR_ZERO_COUNT: st->stats.err_zero_count++; break;
    case A2DPSBC_ERR_SYNC: st->stats.err_sync++; break;
    case A2DPSBC_ERR_BITPOOL: st->stats.err_bitpool++; break;
    case A2DPSBC_ERR_TRUNC: st->stats.err_trunc++; break;
    case A2DPSBC_ERR_CRC: st->stats.err_crc++; break;
    case A2DPSBC_ERR_TRAILING: st->stats.err_trailing++; break;
    case A2DPSBC_ERR_FRAG_NO_START: st->stats.err_frag_no_start++; break;
    case A2DPSBC_ERR_FRAG_SEQ_GAP: st->stats.err_frag_seq_gap++; break;
    case A2DPSBC_ERR_FRAG_COUNT: st->stats.err_frag_count++; break;
    case A2DPSBC_ERR_FRAG_OVERFLOW: st->stats.err_frag_overflow++; break;
    case A2DPSBC_OK:
    case A2DPSBC_MORE:
    case A2DPSBC_ERR_NULL:
        break;
    }
    return err;
}

void a2dpsbc_init(a2dpsbc_state_t *st)
{
    if (st != NULL) {
        memset(st, 0, sizeof(*st));
    }
}

void a2dpsbc_reset_frag(a2dpsbc_state_t *st)
{
    if (st != NULL) {
        st->frag_active = 0U;
        st->frag_remain = 0U;
        st->frag_expect_seq = 0U;
        st->frag_len = 0U;
    }
}

a2dpsbc_err_t a2dpsbc_check_frame(const uint8_t *data, size_t len,
                                  a2dpsbc_frame_info_t *info)
{
    uint8_t b1;
    uint8_t freq_idx;
    uint8_t blocks;
    uint8_t mode;
    uint8_t alloc_m;
    uint8_t subbands;
    uint8_t bitpool;
    unsigned nch;
    unsigned dual;
    unsigned joint;
    unsigned stereo;
    unsigned max_bits;
    unsigned max_bp_a;
    unsigned max_bp_b;
    unsigned max_bp;
    unsigned payload_bits;
    unsigned frame_len;
    unsigned crc_bytes;
    uint8_t calc_crc;

    if (data == NULL || info == NULL) {
        return A2DPSBC_ERR_NULL;
    }
    if (len < 4U) {
        return A2DPSBC_ERR_TRUNC;
    }
    if (data[0] != A2DPSBC_SYNCWORD) {
        return A2DPSBC_ERR_SYNC;
    }

    b1 = data[1];
    freq_idx = (uint8_t)((b1 >> 6) & 3U);
    blocks = (uint8_t)((((b1 >> 4) & 3U) + 1U) * 4U);
    mode = (uint8_t)((b1 >> 2) & 3U);
    alloc_m = (uint8_t)((b1 >> 1) & 1U);
    subbands = (uint8_t)(((b1 & 1U) + 1U) * 4U);
    bitpool = data[2];

    nch = (mode == 0U) ? 1U : 2U;
    dual = (mode == 1U) ? 1U : 0U;
    joint = (mode == 3U) ? 1U : 0U;
    stereo = (mode == 2U || mode == 3U) ? 1U : 0U;

    /* normative bitpool bounds per a2dp sbc */
    max_bits = ((16U * (unsigned)subbands * (unsigned)blocks) * nch) -
               32U - (4U * (unsigned)subbands * nch) - (joint ? (unsigned)subbands : 0U);
    max_bp_a = max_bits / ((unsigned)blocks << dual);
    max_bp_b = (16U << stereo) * (unsigned)subbands;
    max_bp = (max_bp_a < max_bp_b) ? max_bp_a : max_bp_b;

    if (bitpool < 2U || (unsigned)bitpool > max_bp) {
        return A2DPSBC_ERR_BITPOOL;
    }

    if (mode == 0U || mode == 1U) {
        payload_bits = (unsigned)blocks * nch * (unsigned)bitpool;
    } else {
        payload_bits = (joint ? (unsigned)subbands : 0U) + (unsigned)blocks * (unsigned)bitpool;
    }
    frame_len = 4U + (4U * (unsigned)subbands * nch) / 8U + ((payload_bits + 7U) / 8U);

    crc_bytes = 4U + ((nch * (unsigned)subbands * 4U + (joint ? (unsigned)subbands : 0U) + 7U) / 8U);
    if (len < frame_len || len < crc_bytes) {
        return A2DPSBC_ERR_TRUNC;
    }

    calc_crc = sbc_crc8(data, nch, subbands, joint);
    if (calc_crc != data[3]) {
        return A2DPSBC_ERR_CRC;
    }

    info->sample_rate_hz = k_sbc_rates[freq_idx];
    info->blocks = blocks;
    info->mode = mode;
    info->alloc_method = alloc_m;
    info->subbands = subbands;
    info->bitpool = bitpool;
    info->crc = data[3];
    info->frame_len = (uint16_t)frame_len;
    return A2DPSBC_OK;
}

static a2dpsbc_err_t unpack_unfrag(a2dpsbc_state_t *st, uint8_t hdr,
                                   const uint8_t *body, size_t body_len,
                                   a2dpsbc_out_t *out)
{
    uint8_t s_bit = (uint8_t)((hdr >> 6) & 1U);
    uint8_t l_bit = (uint8_t)((hdr >> 5) & 1U);
    uint8_t count = (uint8_t)(hdr & 0x0FU);
    size_t off = 0U;
    uint8_t i;

    if (st->frag_active != 0U) {
        st->stats.frag_aborts++;
        a2dpsbc_reset_frag(st);
    }
    if (s_bit != 0U || l_bit != 0U) {
        return record_err(st, A2DPSBC_ERR_BAD_FLAGS);
    }
    if (count == 0U) {
        return record_err(st, A2DPSBC_ERR_ZERO_COUNT);
    }

    for (i = 0U; i < count; i++) {
        a2dpsbc_frame_info_t info;
        a2dpsbc_err_t err = a2dpsbc_check_frame(&body[off], body_len - off, &info);
        if (err != A2DPSBC_OK) {
            out->count = 0U;
            return record_err(st, err);
        }
        out->frames[i].data = &body[off];
        out->frames[i].len = info.frame_len;
        out->frames[i].info = info;
        off += (size_t)info.frame_len;
    }

    if (off != body_len) {
        out->count = 0U;
        return record_err(st, A2DPSBC_ERR_TRAILING);
    }

    out->count = count;
    st->stats.frames_ok += (uint32_t)count;
    return A2DPSBC_OK;
}

static a2dpsbc_err_t unpack_frag(a2dpsbc_state_t *st, uint16_t seq16,
                                 uint8_t hdr, const uint8_t *body,
                                 size_t body_len, a2dpsbc_out_t *out)
{
    uint8_t s_bit = (uint8_t)((hdr >> 6) & 1U);
    uint8_t l_bit = (uint8_t)((hdr >> 5) & 1U);
    uint8_t count = (uint8_t)(hdr & 0x0FU);

    if (body_len == 0U) {
        if (st->frag_active != 0U) {
            st->stats.frag_aborts++;
            a2dpsbc_reset_frag(st);
        }
        return record_err(st, A2DPSBC_ERR_SHORT);
    }
    if (count == 0U) {
        if (st->frag_active != 0U) {
            st->stats.frag_aborts++;
            a2dpsbc_reset_frag(st);
        }
        return record_err(st, A2DPSBC_ERR_ZERO_COUNT);
    }

    if (s_bit != 0U) {
        if (st->frag_active != 0U) {
            st->stats.frag_aborts++;
            a2dpsbc_reset_frag(st);
        }
        /* start fragment cannot also be last, and must have >= 2 total frags */
        if (l_bit != 0U || count < 2U) {
            return record_err(st, A2DPSBC_ERR_BAD_FLAGS);
        }
        if (body_len > A2DPSBC_FRAG_BUF_SIZE) {
            return record_err(st, A2DPSBC_ERR_FRAG_OVERFLOW);
        }
        memcpy(st->frag_buf, body, body_len);
        st->frag_len = (uint16_t)body_len;
        st->frag_expect_seq = (uint16_t)(seq16 + 1U);
        st->frag_remain = (uint8_t)(count - 1U);
        st->frag_active = 1U;
        return A2DPSBC_MORE;
    }

    if (st->frag_active == 0U) {
        return record_err(st, A2DPSBC_ERR_FRAG_NO_START);
    }
    if (seq16 != st->frag_expect_seq) {
        st->stats.frag_aborts++;
        a2dpsbc_reset_frag(st);
        return record_err(st, A2DPSBC_ERR_FRAG_SEQ_GAP);
    }
    if (count != st->frag_remain) {
        st->stats.frag_aborts++;
        a2dpsbc_reset_frag(st);
        return record_err(st, A2DPSBC_ERR_FRAG_COUNT);
    }
    if ((l_bit != 0U) != (count == 1U)) {
        st->stats.frag_aborts++;
        a2dpsbc_reset_frag(st);
        return record_err(st, A2DPSBC_ERR_BAD_FLAGS);
    }
    if (body_len > A2DPSBC_FRAG_BUF_SIZE - st->frag_len) {
        st->stats.frag_aborts++;
        a2dpsbc_reset_frag(st);
        return record_err(st, A2DPSBC_ERR_FRAG_OVERFLOW);
    }

    memcpy(&st->frag_buf[st->frag_len], body, body_len);
    st->frag_len = (uint16_t)((size_t)st->frag_len + body_len);
    st->frag_expect_seq = (uint16_t)(seq16 + 1U);
    st->frag_remain = (uint8_t)(count - 1U);

    if (l_bit == 0U) {
        return A2DPSBC_MORE;
    }

    /* final fragment received: validate complete reassembled frame */
    {
        uint16_t full_len = st->frag_len;
        a2dpsbc_frame_info_t info;
        a2dpsbc_err_t err;

        a2dpsbc_reset_frag(st);
        err = a2dpsbc_check_frame(st->frag_buf, (size_t)full_len, &info);
        if (err != A2DPSBC_OK) {
            return record_err(st, err);
        }
        if ((size_t)info.frame_len != (size_t)full_len) {
            return record_err(st, A2DPSBC_ERR_TRAILING);
        }
        out->count = 1U;
        out->frames[0].data = st->frag_buf;
        out->frames[0].len = info.frame_len;
        out->frames[0].info = info;
        st->stats.frags_ok++;
        st->stats.frames_ok++;
        return A2DPSBC_OK;
    }
}

a2dpsbc_err_t a2dpsbc_unpack(a2dpsbc_state_t *st, uint16_t seq16,
                             const uint8_t *payload, size_t len,
                             a2dpsbc_out_t *out)
{
    uint8_t hdr;

    if (st == NULL || payload == NULL || out == NULL) {
        return A2DPSBC_ERR_NULL;
    }
    out->count = 0U;
    if (len < 2U) {
        if (st->frag_active != 0U) {
            st->stats.frag_aborts++;
            a2dpsbc_reset_frag(st);
        }
        return record_err(st, A2DPSBC_ERR_SHORT);
    }

    hdr = payload[0];
    if (hdr & 0x10U) {
        if (st->frag_active) st->stats.frag_aborts++;
        a2dpsbc_reset_frag(st);
        return record_err(st, A2DPSBC_ERR_BAD_FLAGS);
    }
    if ((hdr & 0x80U) == 0U) {
        return unpack_unfrag(st, hdr, &payload[1], len - 1U, out);
    }
    return unpack_frag(st, seq16, hdr, &payload[1], len - 1U, out);
}
