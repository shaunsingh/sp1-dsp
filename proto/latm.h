/* rfc 3016 latm/rtp depacketizer for aac-lc */
#ifndef SP1_LATM_H
#define SP1_LATM_H

#include <stddef.h>
#include <stdint.h>

#define LATM_MAX_PAYLOAD    1536U
#define LATM_MAX_SUBFRAMES  16U

typedef enum {
    LATM_OK = 0,
    LATM_ERR_NULL = -1,
    LATM_ERR_RTP_SHORT = -2,
    LATM_ERR_RTP_VER = -3,
    LATM_ERR_RTP_CSRC = -4,
    LATM_ERR_RTP_EXT = -5,
    LATM_ERR_RTP_PAD = -6,
    LATM_ERR_MUX_EOF = -7,
    LATM_ERR_MUX_VER = -8,
    LATM_ERR_MUX_FRAMING = -9,
    LATM_ERR_MUX_PROG_LAYER = -10,
    LATM_ERR_MUX_AOT = -11,
    LATM_ERR_MUX_RATE = -12,
    LATM_ERR_MUX_CH = -13,
    LATM_ERR_MUX_GAS = -14,
    LATM_ERR_MUX_LEN_TYPE = -15,
    LATM_ERR_NO_CONFIG = -16,
    LATM_ERR_PAYLOAD_LEN = -17,
    LATM_ERR_PAYLOAD_TRUNC = -18,
    LATM_ERR_SUBFRAME_LIMIT = -19,
    LATM_ERR_OUT_SPACE = -20,
    LATM_ERR_OTHER_DATA = -21
} latm_err_t;

typedef struct {
    uint32_t sample_rate_hz;
    uint8_t channels;
    uint8_t num_subframes;
    uint8_t other_data_present;
    uint32_t other_data_bits;
} latm_cfg_t;

typedef struct {
    uint16_t off;
    uint16_t len;
} latm_subframe_t;

typedef struct {
    uint32_t ok;
    uint32_t null_arg;
    uint32_t rtp_short;
    uint32_t rtp_ver;
    uint32_t rtp_csrc;
    uint32_t rtp_ext;
    uint32_t rtp_pad;
    uint32_t mux_eof;
    uint32_t mux_ver;
    uint32_t mux_framing;
    uint32_t mux_prog_layer;
    uint32_t mux_aot;
    uint32_t mux_rate;
    uint32_t mux_ch;
    uint32_t mux_gas;
    uint32_t mux_len_type;
    uint32_t no_config;
    uint32_t payload_len;
    uint32_t payload_trunc;
    uint32_t subframe_limit;
    uint32_t out_space;
    uint32_t other_data;
} latm_stats_t;

typedef struct {
    uint8_t has_cfg;
    latm_cfg_t cfg;
    latm_stats_t stats;
} latm_state_t;

typedef struct {
    uint16_t rtp_seq;
    uint32_t rtp_ts;
    uint8_t rtp_marker;
    uint8_t config_changed;
    uint8_t subframe_count;
    latm_cfg_t cfg;
    latm_subframe_t subframes[LATM_MAX_SUBFRAMES];
    size_t total_bytes;
} latm_out_t;

void latm_init(latm_state_t *st);
void latm_reset_cfg(latm_state_t *st);

/* config a packet carries, no config when it leans on an earlier one */
latm_err_t latm_peek(const uint8_t *mux, size_t mux_len, latm_cfg_t *cfg);

/* parse raw audio mux element with mux config present=1 */
latm_err_t latm_parse_mux(latm_state_t *st,
                          const uint8_t *mux, size_t mux_len,
                          uint8_t *out_buf, size_t out_cap,
                          latm_out_t *out);

/* strip rtp header and depacketize audio mux element */
latm_err_t latm_depacketize_rtp(latm_state_t *st,
                                const uint8_t *pkt, size_t pkt_len,
                                uint8_t *out_buf, size_t out_cap,
                                latm_out_t *out);

#endif
