/* rfc 3016 latm/rtp depacketizer for aac-lc */
#include "latm.h"
#include "bytes.h"
#include <string.h>

typedef struct {
    const uint8_t *data;
    size_t total_bits;
    size_t pos;
} latm_br_t;

static void br_init(latm_br_t *br, const uint8_t *data, size_t len)
{
    br->data = data;
    br->total_bits = len * 8U;
    br->pos = 0U;
}

static size_t br_left(const latm_br_t *br)
{
    return (br->pos <= br->total_bits) ? (br->total_bits - br->pos) : 0U;
}

static int br_read(latm_br_t *br, unsigned nbits, uint32_t *val)
{
    uint32_t acc = 0U;
    unsigned i;

    if (nbits == 0U || nbits > 32U || br_left(br) < (size_t)nbits) {
        return -1;
    }
    for (i = 0U; i < nbits; i++) {
        size_t byte_idx = br->pos >> 3;
        unsigned bit_idx = 7U - (unsigned)(br->pos & 7U);
        acc = (acc << 1) | (uint32_t)((br->data[byte_idx] >> bit_idx) & 1U);
        br->pos++;
    }
    *val = acc;
    return 0;
}

/* extract nbytes starting at arbitrary bit offset into byte-aligned dst */
static int br_extract_bytes(latm_br_t *br, uint8_t *dst, size_t nbytes)
{
    size_t need_bits = nbytes * 8U;
    size_t byte_idx;
    unsigned shift;
    size_t i;

    if (br_left(br) < need_bits) {
        return -1;
    }
    byte_idx = br->pos >> 3;
    shift = (unsigned)(br->pos & 7U);
    if (shift == 0U) {
        if (nbytes > 0U) {
            sp1_bytes(dst, &br->data[byte_idx], nbytes);
        }
    } else {
        unsigned rshift = 8U - shift;
        for (i = 0U; i < nbytes; i++) {
            uint8_t hi = (uint8_t)(br->data[byte_idx + i] << shift);
            uint8_t lo = (uint8_t)(br->data[byte_idx + i + 1U] >> rshift);
            dst[i] = (uint8_t)(hi | lo);
        }
    }
    br->pos += need_bits;
    return 0;
}

static latm_err_t latm_fail(latm_state_t *st, latm_err_t err)
{
    if (st == NULL) {
        return err;
    }
    switch (err) {
    case LATM_ERR_NULL: st->stats.null_arg++; break;
    case LATM_ERR_RTP_SHORT: st->stats.rtp_short++; break;
    case LATM_ERR_RTP_VER: st->stats.rtp_ver++; break;
    case LATM_ERR_RTP_CSRC: st->stats.rtp_csrc++; break;
    case LATM_ERR_RTP_EXT: st->stats.rtp_ext++; break;
    case LATM_ERR_RTP_PAD: st->stats.rtp_pad++; break;
    case LATM_ERR_MUX_EOF: st->stats.mux_eof++; break;
    case LATM_ERR_MUX_VER: st->stats.mux_ver++; break;
    case LATM_ERR_MUX_FRAMING: st->stats.mux_framing++; break;
    case LATM_ERR_MUX_PROG_LAYER: st->stats.mux_prog_layer++; break;
    case LATM_ERR_MUX_AOT: st->stats.mux_aot++; break;
    case LATM_ERR_MUX_RATE: st->stats.mux_rate++; break;
    case LATM_ERR_MUX_CH: st->stats.mux_ch++; break;
    case LATM_ERR_MUX_GAS: st->stats.mux_gas++; break;
    case LATM_ERR_MUX_LEN_TYPE: st->stats.mux_len_type++; break;
    case LATM_ERR_NO_CONFIG: st->stats.no_config++; break;
    case LATM_ERR_PAYLOAD_LEN: st->stats.payload_len++; break;
    case LATM_ERR_PAYLOAD_TRUNC: st->stats.payload_trunc++; break;
    case LATM_ERR_SUBFRAME_LIMIT: st->stats.subframe_limit++; break;
    case LATM_ERR_OUT_SPACE: st->stats.out_space++; break;
    case LATM_ERR_OTHER_DATA: st->stats.other_data++; break;
    case LATM_OK: break;
    }
    return err;
}

void latm_init(latm_state_t *st)
{
    if (st != NULL) {
        memset(st, 0, sizeof(*st));
    }
}

void latm_reset_cfg(latm_state_t *st)
{
    if (st != NULL) {
        st->has_cfg = 0U;
        memset(&st->cfg, 0, sizeof(st->cfg));
    }
}

/* two bits of byte count, then that many bytes */
static int br_value(latm_br_t *br, uint32_t *val)
{
    uint32_t extra;

    return (br_read(br, 2U, &extra) != 0) ? -1 : br_read(br, 8U * (extra + 1U), val);
}

static latm_err_t parse_stream_mux_config(latm_br_t *br, latm_cfg_t *cfg)
{
    uint32_t mux_ver;
    uint32_t asc_len = 0U;
    size_t asc_pos;
    uint32_t v;
    uint32_t nsf;
    uint32_t nprog;
    uint32_t nlayer;
    uint32_t aot;
    uint32_t sr_idx;
    uint32_t ch_cfg;
    uint32_t fl_flag;
    uint32_t dep_core;
    uint32_t ext_flag;
    uint32_t len_type;
    uint32_t other_pres;
    uint32_t crc_pres;

    memset(cfg, 0, sizeof(*cfg));

    /* apple sends version 1, only its reserved second half is refused */
    if (br_read(br, 1U, &mux_ver) != 0) {
        return LATM_ERR_MUX_EOF;
    }
    if (mux_ver != 0U) {
        if (br_read(br, 1U, &v) != 0) {
            return LATM_ERR_MUX_EOF;
        }
        if (v != 0U) {
            return LATM_ERR_MUX_VER;
        }
        /* tara buffer fullness */
        if (br_value(br, &v) != 0) {
            return LATM_ERR_MUX_EOF;
        }
    }

    /* all streams same time framing must be 1 */
    if (br_read(br, 1U, &v) != 0) {
        return LATM_ERR_MUX_EOF;
    }
    if (v != 1U) {
        return LATM_ERR_MUX_FRAMING;
    }

    /* num sub frames (0-based, +1 actual) */
    if (br_read(br, 6U, &nsf) != 0) {
        return LATM_ERR_MUX_EOF;
    }
    if (nsf + 1U > LATM_MAX_SUBFRAMES) {
        return LATM_ERR_SUBFRAME_LIMIT;
    }
    cfg->num_subframes = (uint8_t)(nsf + 1U);

    /* num program == 0 (1 program) and num layer == 0 (1 layer) */
    if (br_read(br, 4U, &nprog) != 0 || br_read(br, 3U, &nlayer) != 0) {
        return LATM_ERR_MUX_EOF;
    }
    if (nprog != 0U || nlayer != 0U) {
        return LATM_ERR_MUX_PROG_LAYER;
    }

    if (mux_ver != 0U && br_value(br, &asc_len) != 0) {
        return LATM_ERR_MUX_EOF;
    }
    asc_pos = br->pos;

    /* audio specific config: aac-lc (aot == 2), 44.1/48 khz, 1-2 ch */
    if (br_read(br, 5U, &aot) != 0) {
        return LATM_ERR_MUX_EOF;
    }
    if (aot != 2U) {
        return LATM_ERR_MUX_AOT;
    }

    if (br_read(br, 4U, &sr_idx) != 0) {
        return LATM_ERR_MUX_EOF;
    }
    if (sr_idx == 3U) {
        cfg->sample_rate_hz = 48000U;
    } else if (sr_idx == 4U) {
        cfg->sample_rate_hz = 44100U;
    } else {
        return LATM_ERR_MUX_RATE;
    }

    if (br_read(br, 4U, &ch_cfg) != 0) {
        return LATM_ERR_MUX_EOF;
    }
    if (ch_cfg != 1U && ch_cfg != 2U) {
        return LATM_ERR_MUX_CH;
    }
    cfg->channels = (uint8_t)ch_cfg;

    /* gaspecific config: 1024-sample frame, no core coder dep, no ext */
    if (br_read(br, 1U, &fl_flag) != 0 ||
        br_read(br, 1U, &dep_core) != 0 ||
        br_read(br, 1U, &ext_flag) != 0) {
        return LATM_ERR_MUX_EOF;
    }
    if (fl_flag != 0U || dep_core != 0U || ext_flag != 0U) {
        return LATM_ERR_MUX_GAS;
    }
    if (mux_ver != 0U) {
        const size_t used = br->pos - asc_pos;

        /* extensions and fill bits */
        if (asc_len < used) {
            return LATM_ERR_MUX_GAS;
        }
        if (asc_len - used > br_left(br)) {
            return LATM_ERR_MUX_EOF;
        }
        br->pos += asc_len - used;
    }

    /* frame length type must be 0 (variable length) */
    if (br_read(br, 3U, &len_type) != 0) {
        return LATM_ERR_MUX_EOF;
    }
    if (len_type != 0U) {
        return LATM_ERR_MUX_LEN_TYPE;
    }

    /* latm buffer fullness */
    if (br_read(br, 8U, &v) != 0) {
        return LATM_ERR_MUX_EOF;
    }

    /* other data present */
    if (br_read(br, 1U, &other_pres) != 0) {
        return LATM_ERR_MUX_EOF;
    }
    cfg->other_data_present = (uint8_t)other_pres;
    if (other_pres != 0U) {
        uint32_t bits = 0U;

        if (mux_ver != 0U) {
            if (br_value(br, &bits) != 0) {
                return LATM_ERR_MUX_EOF;
            }
        } else {
            uint32_t esc = 1U;
            unsigned rounds = 0U;

            while (esc != 0U) {
                uint32_t tmp;
                if (rounds >= 4U) {
                    return LATM_ERR_OTHER_DATA;
                }
                if (br_read(br, 1U, &esc) != 0 || br_read(br, 8U, &tmp) != 0) {
                    return LATM_ERR_MUX_EOF;
                }
                bits = (bits << 8) | tmp;
                rounds++;
            }
        }
        if ((size_t)bits > br_left(br)) {
            return LATM_ERR_OTHER_DATA;
        }
        cfg->other_data_bits = bits;
    }

    /* crc check present */
    if (br_read(br, 1U, &crc_pres) != 0) {
        return LATM_ERR_MUX_EOF;
    }
    if (crc_pres != 0U) {
        if (br_read(br, 8U, &v) != 0) {
            return LATM_ERR_MUX_EOF;
        }
    }

    return LATM_OK;
}

latm_err_t latm_peek(const uint8_t *mux, size_t mux_len, latm_cfg_t *cfg)
{
    latm_br_t br;
    uint32_t use_same;

    if (mux == NULL || cfg == NULL) {
        return LATM_ERR_NULL;
    }
    if (mux_len > (SIZE_MAX / 8U)) {
        return LATM_ERR_MUX_EOF;
    }
    br_init(&br, mux, mux_len);
    if (br_read(&br, 1U, &use_same) != 0) {
        return LATM_ERR_MUX_EOF;
    }
    return (use_same != 0U) ? LATM_ERR_NO_CONFIG : parse_stream_mux_config(&br, cfg);
}

latm_err_t latm_parse_mux(latm_state_t *st,
                          const uint8_t *mux, size_t mux_len,
                          uint8_t *out_buf, size_t out_cap,
                          latm_out_t *out)
{
    latm_br_t br;
    uint32_t use_same;
    latm_cfg_t cand_cfg;
    uint8_t cfg_changed = 0U;
    size_t out_off = 0U;
    unsigned sf;
    latm_err_t err;

    if (st == NULL || mux == NULL || out_buf == NULL || out == NULL) {
        return latm_fail(st, LATM_ERR_NULL);
    }
    if (mux_len == 0U || mux_len > (SIZE_MAX / 8U)) {
        return latm_fail(st, LATM_ERR_MUX_EOF);
    }

    br_init(&br, mux, mux_len);

    if (br_read(&br, 1U, &use_same) != 0) {
        return latm_fail(st, LATM_ERR_MUX_EOF);
    }

    if (use_same == 0U) {
        err = parse_stream_mux_config(&br, &cand_cfg);
        if (err != LATM_OK) {
            return latm_fail(st, err);
        }
        if (st->has_cfg != 0U &&
            (cand_cfg.sample_rate_hz != st->cfg.sample_rate_hz ||
             cand_cfg.channels != st->cfg.channels)) {
            cfg_changed = 1U;
        }
    } else {
        if (st->has_cfg == 0U) {
            return latm_fail(st, LATM_ERR_NO_CONFIG);
        }
        cand_cfg = st->cfg;
    }

    /* pre-validate and extract every subframe against packet bounds */
    for (sf = 0U; sf < (unsigned)cand_cfg.num_subframes; sf++) {
        uint32_t plen = 0U;
        uint32_t tmp;

        do {
            if (br_read(&br, 8U, &tmp) != 0) {
                return latm_fail(st, LATM_ERR_MUX_EOF);
            }
            plen += tmp;
            if (plen > LATM_MAX_PAYLOAD) {
                return latm_fail(st, LATM_ERR_PAYLOAD_LEN);
            }
        } while (tmp == 255U);

        if (plen == 0U) {
            return latm_fail(st, LATM_ERR_PAYLOAD_LEN);
        }
        if (br_left(&br) < (size_t)plen * 8U) {
            return latm_fail(st, LATM_ERR_PAYLOAD_TRUNC);
        }
        if (out_off + (size_t)plen > out_cap) {
            return latm_fail(st, LATM_ERR_OUT_SPACE);
        }
        if (br_extract_bytes(&br, &out_buf[out_off], (size_t)plen) != 0) {
            return latm_fail(st, LATM_ERR_PAYLOAD_TRUNC);
        }
        out->subframes[sf].off = (uint16_t)out_off;
        out->subframes[sf].len = (uint16_t)plen;
        out_off += (size_t)plen;
    }

    if (cand_cfg.other_data_present != 0U) {
        if (br_left(&br) < (size_t)cand_cfg.other_data_bits) {
            return latm_fail(st, LATM_ERR_OTHER_DATA);
        }
        br.pos += (size_t)cand_cfg.other_data_bits;
    }

    if (br_left(&br) >= 8U) return latm_fail(st, LATM_ERR_PAYLOAD_LEN);

    /* commit config only after full packet validation succeeds */
    if (use_same == 0U) {
        st->cfg = cand_cfg;
        st->has_cfg = 1U;
    }

    out->config_changed = cfg_changed;
    out->subframe_count = cand_cfg.num_subframes;
    out->cfg = cand_cfg;
    out->total_bytes = out_off;
    st->stats.ok++;
    return LATM_OK;
}

latm_err_t latm_depacketize_rtp(latm_state_t *st,
                                const uint8_t *pkt, size_t pkt_len,
                                uint8_t *out_buf, size_t out_cap,
                                latm_out_t *out)
{
    uint8_t v;
    uint8_t pad;
    uint8_t ext;
    uint8_t cc;
    size_t off;
    size_t end;
    uint16_t rtp_seq;
    uint32_t rtp_ts;
    uint8_t rtp_marker;

    if (st == NULL || pkt == NULL || out_buf == NULL || out == NULL) {
        return latm_fail(st, LATM_ERR_NULL);
    }
    if (pkt_len < 12U) {
        return latm_fail(st, LATM_ERR_RTP_SHORT);
    }

    v = (uint8_t)(pkt[0] >> 6);
    if (v != 2U) {
        return latm_fail(st, LATM_ERR_RTP_VER);
    }
    pad = (uint8_t)((pkt[0] >> 5) & 1U);
    ext = (uint8_t)((pkt[0] >> 4) & 1U);
    cc = (uint8_t)(pkt[0] & 0x0FU);
    rtp_marker = (uint8_t)((pkt[1] >> 7) & 1U);
    rtp_seq = (uint16_t)(((uint16_t)pkt[2] << 8) | (uint16_t)pkt[3]);
    rtp_ts = ((uint32_t)pkt[4] << 24) |
             ((uint32_t)pkt[5] << 16) |
             ((uint32_t)pkt[6] << 8) |
             (uint32_t)pkt[7];

    off = 12U + (size_t)cc * 4U;
    if (off > pkt_len) {
        return latm_fail(st, LATM_ERR_RTP_CSRC);
    }

    if (ext != 0U) {
        uint16_t ext_words;
        size_t ext_bytes;
        if (pkt_len - off < 4U) {
            return latm_fail(st, LATM_ERR_RTP_EXT);
        }
        ext_words = (uint16_t)(((uint16_t)pkt[off + 2U] << 8) | (uint16_t)pkt[off + 3U]);
        ext_bytes = 4U + (size_t)ext_words * 4U;
        if (ext_bytes > pkt_len - off) {
            return latm_fail(st, LATM_ERR_RTP_EXT);
        }
        off += ext_bytes;
    }

    end = pkt_len;
    if (pad != 0U) {
        uint8_t pad_len;
        if (end <= off) {
            return latm_fail(st, LATM_ERR_RTP_PAD);
        }
        pad_len = pkt[end - 1U];
        if (pad_len == 0U || (size_t)pad_len > end - off) {
            return latm_fail(st, LATM_ERR_RTP_PAD);
        }
        end -= (size_t)pad_len;
    }

    if (end <= off) {
        return latm_fail(st, LATM_ERR_MUX_EOF);
    }

    memset(out, 0, sizeof(*out));
    out->rtp_seq = rtp_seq;
    out->rtp_ts = rtp_ts;
    out->rtp_marker = rtp_marker;

    return latm_parse_mux(st, &pkt[off], end - off, out_buf, out_cap, out);
}
