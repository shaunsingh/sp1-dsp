/* shared v2 wire protocol between cyw20706a2 and nrf52840
 * crc16-ccitt-false: poly 0x1021, init 0xffff, refin false, refout false, xorout 0x0000
 * crc covers all 14 header bytes plus len payload bytes with bytes 12..13 zeroed
 */
#ifndef SP1_BTV2_H
#define SP1_BTV2_H

#include <stdint.h>
#include <stddef.h>

#define BTV2_WICED_PKT_TYPE         0x19U
#define BTV2_WICED_HDR_LEN          5U

#define BTV2_VERSION                2U
#define BTV2_HDR_LEN                14U
#define BTV2_MAX_PAYLOAD            1536U
#define BTV2_MAX_FRAME_LEN          (BTV2_HDR_LEN + BTV2_MAX_PAYLOAD)
#define BTV2_MAX_WIRE_LEN           (BTV2_WICED_HDR_LEN + BTV2_MAX_FRAME_LEN)
#define BTV2_TX_POOL_SLOT_SIZE      1600U
#define BTV2_TX_POOL_SLOTS          12U

#define BTV2_CODEC_SBC              1U
#define BTV2_CODEC_AAC_LATM         2U

#define BTV2_RATE_44100             1U
#define BTV2_RATE_48000             2U

#define BTV2_FLAG_START             0x01U
#define BTV2_FLAG_END               0x02U
#define BTV2_FLAG_DISCONTINUITY     0x04U

#define BTV2_FLOW_XON               0U
#define BTV2_FLOW_XOFF              1U

#define BTV2_CRC16_INIT             0xFFFFU
#define BTV2_CRC16_XOROUT           0x0000U

#define BTV2_BOND_SLOT_HEADSET      0U
#define BTV2_BOND_SLOT_PHONE        1U
#define BTV2_MAX_BONDS              2U

/* host -> cyw20706a2 commands */
#define SP1_CMD_PUSH_BOND           0x0005U
#define SP1_CMD_INQUIRY             0x0007U
#define SP1_CMD_SET_SCAN            0x0009U /* on, seconds16 [, ahead of the headset] */
#define SP1_CMD_BLE_SCAN            0x0201U
#define SP1_CMD_BLE_CONNECT         0x0202U
#define SP1_CMD_BLE_DISCONNECT      0x0203U
#define SP1_CMD_BLE_WRITE           0x0204U /* handle16, data, the verdict is ble written */
#define SP1_CMD_BLE_DISCOVER        0x0205U
#define SP1_CMD_BLE_WRITE_CMD       0x0206U /* the same without an answer of the peer */
#define SP1_CMD_SRC_CONNECT         0x0501U
#define SP1_CMD_SRC_DISCONNECT      0x0502U
#define SP1_CMD_SRC_START           0x0503U
#define SP1_CMD_SRC_STOP            0x0504U
#define SP1_CMD_SNK_CONNECT         0x0511U
#define SP1_CMD_SNK_DISCONNECT      0x0512U
#define SP1_CMD_SRC_SET_CODEC       0x0513U /* 0 auto (xq, or js35 next to a phone stream), 1 js51, 2 xq only */
#define SP1_CMD_GET_STATS           0x0514U
#define SP1_CMD_SNK_DELAY_REPORT    0x0516U /* le16 in 0.1 ms */
#define SP1_CMD_AVRC_TG_CONNECT     0x0701U
#define SP1_CMD_AVRC_TG_DISCONNECT  0x0702U
#define SP1_CMD_AVRC_TG_VOL_LEVEL   0x070CU /* handle16, percent for the slider of the phone, its channel */
#define SP1_CMD_AVRC_CT_CONNECT     0x1101U
#define SP1_CMD_AVRC_CT_DISCONNECT  0x1102U
#define SP1_CMD_AVRC_CT_PLAY        0x1103U
#define SP1_CMD_AVRC_CT_STOP        0x1104U
#define SP1_CMD_AVRC_CT_PAUSE       0x1105U
#define SP1_CMD_AVRC_CT_NEXT        0x110AU
#define SP1_CMD_AVRC_CT_PREV        0x110BU
#define SP1_CMD_AVRC_CT_VOL_UP      0x110CU
#define SP1_CMD_AVRC_CT_VOL_DOWN    0x110DU
#define SP1_CMD_AVRC_CT_VOL_LEVEL   0x1113U /* handle16, percent, tag the verdict brings back */
#define SP1_CMD_FLOW_CTRL           0x140EU
#define SP1_CMD_MISC_GET_VERSION    0xFF02U

/* cyw20706a2 -> host events */
#define SP1_EVT_NVRAM_DATA          0x0004U
#define SP1_EVT_DEVICE_STARTED      0x0005U
#define SP1_EVT_INQUIRY_RESULT      0x0006U
#define SP1_EVT_INQUIRY_COMPLETE    0x0007U
#define SP1_EVT_PAIRING_COMPLETE    0x0008U
#define SP1_EVT_BLE_FOUND           0x0201U /* bda6, address type, rssi of a headset with the control service */
#define SP1_EVT_BLE_LINK            0x0202U /* up, reason */
#define SP1_EVT_BLE_ATTR            0x0203U /* handle16, id16, properties, in no order */
#define SP1_EVT_BLE_DISCOVERED      0x0204U /* status */
#define SP1_EVT_BLE_NOTIFY          0x0205U /* handle16, data */
#define SP1_EVT_BLE_WRITTEN         0x0206U /* status */
#define SP1_EVT_AUDIO_STATUS        0x0501U
#define SP1_EVT_AUDIO_CONNECTED     0x0502U
#define SP1_EVT_AUDIO_NO_SERVICE    0x0503U
#define SP1_EVT_AUDIO_FAILED        0x0504U
#define SP1_EVT_AUDIO_DISCONN       0x0505U
#define SP1_EVT_AUDIO_STARTED       0x0507U
#define SP1_EVT_AUDIO_STOPPED       0x0508U
#define SP1_EVT_STATS               0x0514U
#define SP1_EVT_PEER_CODEC_CAP      0x0515U
#define SP1_EVT_AVRC_TG_CONNECTED   0x0701U
#define SP1_EVT_AVRC_TG_DISCONN     0x0702U
#define SP1_EVT_AVRC_TG_PLAY        0x0703U
#define SP1_EVT_AVRC_TG_STOP        0x0704U
#define SP1_EVT_AVRC_TG_PAUSE       0x0705U
#define SP1_EVT_AVRC_TG_NEXT        0x0706U
#define SP1_EVT_AVRC_TG_PREV        0x0707U
#define SP1_EVT_AVRC_TG_VOL_LEVEL   0x070CU
#define SP1_EVT_AVRC_TG_STATUS      0x07FFU /* status(0=ok), percent the phone took */
#define SP1_EVT_AVRC_CT_CONNECTED   0x1101U
#define SP1_EVT_AVRC_CT_DISCONN     0x1102U
#define SP1_EVT_AVRC_CT_VOL_LEVEL   0x1113U /* handle16, percent the headset set itself, 1 for its command or 0 for a notice */
#define SP1_EVT_AVRC_CT_STATUS      0x11FFU /* status(0=ok), tag of the volume command */
#define SP1_EVT_AUDIO_DATA          0x140AU
#define SP1_EVT_BACKPRESSURE        0x140EU
#define SP1_EVT_MISC_VERSION        0xFF02U

/* event payload sizes */
#define BTV2_EVT_BLE_FOUND_LEN      8U
#define BTV2_EVT_BLE_LINK_LEN       2U
#define BTV2_EVT_BLE_ATTR_LEN       5U
#define BTV2_BLE_ID_NONE            0x0000U /* a characteristic that is not ours, it still ends the one before */
#define BTV2_BLE_ID_CCCD            0x2902U
#define BTV2_EVT_AUDIO_CONN_LEN     10U /* bda6, handle16, status(0=ok), codec */
#define BTV2_EVT_AUDIO_END_LEN      3U  /* handle16, reason */
#define BTV2_EVT_AVRC_OP_LEN        2U  /* handle16 */
#define BTV2_EVT_AVRC_VOL_LEN       3U  /* handle16, percent */
#define BTV2_EVT_AVRC_CT_VOL_LEN    4U  /* handle16, percent, command */
#define BTV2_EVT_AVRC_TG_STATUS_LEN 2U  /* status, percent */
#define BTV2_EVT_AVRC_CT_STATUS_LEN 2U  /* status, tag */
#define BTV2_VOL_REFUSED            7U    /* turned down, replaced or never sent */
#define BTV2_VOL_SILENT             0xFEU /* sent, and the headset never answered */
#define BTV2_EVT_AVRC_CONN_LEN      9U  /* bda6, status, handle16 */
#define BTV2_EVT_AVRC_TG_CONN_LEN   10U /* the same and the channel, never zero, every phone gets another one */
#define BTV2_EVT_AVRC_DISC_LEN      3U  /* handle16, reason */
#define BTV2_EVT_STATS_LEN          36U /* 4 x u32, 4 role bytes, phone gap16, zero16, 2 x u32, codec, rate, flags(1=src on, 2=xq, 4=snk on, 8=xoff), bp */
#define BTV2_EVT_PEER_CAP_LEN       19U /* err, seid, psc16, ncodec, fb, tlen, trunc, rlen, raw10 */
#define BTV2_EVT_VERSION_LEN        43U /* ver, maj, min, pused, pmax, maxpay16, flags, rsv, grp32 */
#define BTV2_CMD_AVRC_VOL_LEN       4U  /* handle16, percent, tag or channel */
#define BTV2_CMD_PUSH_BOND_MIN_LEN  23U /* slot, bda6, key16 [, key_type] */

/* our role on the headset and the phone link, each with the result of the last switch
 * these bytes were zero before, so an older image reads as no link
 */
#define BTV2_STATS_ROLES            16U
/* le16, longest wait between two packets of the running phone stream in ms, capped at 65535, zero from an older image */
#define BTV2_STATS_SNK_GAP          20U
#define BTV2_ROLE_NONE              0U
#define BTV2_ROLE_CENTRAL           1U
#define BTV2_ROLE_PERIPHERAL        2U
/* any other result is the hci status */
#define BTV2_SWITCH_OK              0x00U
#define BTV2_SWITCH_SILENT          0xFEU
#define BTV2_SWITCH_REFUSED         0xFFU /* the stack never sent it */

/* header field offsets */
#define BTV2_OFF_VERSION            0U
#define BTV2_OFF_CODEC              1U
#define BTV2_OFF_RATE_ID            2U
#define BTV2_OFF_FLAGS              3U
#define BTV2_OFF_SEQ16              4U
#define BTV2_OFF_TS32               6U
#define BTV2_OFF_LEN                10U
#define BTV2_OFF_CRC16              12U

/* ram-boot loader allowed windows */
#define BTV2_PATCH_RAM_LO           0x000D0000UL
#define BTV2_PATCH_RAM_HI           0x000DFFFFUL
#define BTV2_SRAM_LO                0x00200000UL
#define BTV2_SRAM_HI                0x00246FFFUL
#define BTV2_DIRECT_LOAD_ADDR       0x002404F0UL
#define BTV2_LAUNCH_DEFAULT         0xFFFFFFFFUL
#define BTV2_MAX_PATCHES            125U
#define BTV2_TOTAL_PATCHES          128U

typedef struct {
    uint8_t version;
    uint8_t codec;
    uint8_t rate_id;
    uint8_t flags;
    uint16_t seq16;
    uint32_t ts32;
    uint16_t len;
    uint16_t crc16;
} btv2_hdr_t;

_Static_assert(BTV2_HDR_LEN == 14U, "btv2 header must be 14 bytes");
_Static_assert(BTV2_MAX_WIRE_LEN == 1555U, "btv2 max wire frame must be 1555 bytes");
_Static_assert(BTV2_TX_POOL_SLOT_SIZE >= BTV2_MAX_FRAME_LEN, "tx pool slot must hold max v2 frame");
_Static_assert(BTV2_EVT_PEER_CAP_LEN == 19U, "peer cap event must be 19 bytes");

/* avrcp counts volume from 0 to 127, rounding makes every percent survive the way there and back */
static inline uint8_t btv2_vol_to_pct(uint8_t vol)
{
    return (uint8_t)(((uint32_t)(vol & 0x7FU) * 100U + 63U) / 127U);
}

static inline uint8_t btv2_pct_to_vol(uint8_t pct)
{
    return (uint8_t)(((uint32_t)(pct > 100U ? 100U : pct) * 127U + 50U) / 100U);
}

static inline void btv2_wr_le16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v & 0xFFU);
    p[1] = (uint8_t)((v >> 8) & 0xFFU);
}

static inline void btv2_wr_le32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v & 0xFFU);
    p[1] = (uint8_t)((v >> 8) & 0xFFU);
    p[2] = (uint8_t)((v >> 16) & 0xFFU);
    p[3] = (uint8_t)((v >> 24) & 0xFFU);
}

static inline uint16_t btv2_rd_le16(const uint8_t *p)
{
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static inline uint32_t btv2_rd_le32(const uint8_t *p)
{
    return (uint32_t)p[0] |
           ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) |
           ((uint32_t)p[3] << 24);
}

static inline uint16_t btv2_crc16_update(uint16_t crc, const uint8_t *data, size_t len)
{
    size_t i;

    for (i = 0U; i < len; i++) {
        crc = (uint16_t)((crc >> 8) | (crc << 8));
        crc ^= data[i];
        crc ^= (uint16_t)((crc & 0xFFU) >> 4);
        crc ^= (uint16_t)(crc << 12);
        crc ^= (uint16_t)((crc & 0xFFU) << 5);
    }
    return crc;
}

static inline uint16_t btv2_frame_crc16(const uint8_t *hdr14, const uint8_t *payload, uint16_t len)
{
    uint8_t h[BTV2_HDR_LEN];
    uint16_t crc;
    size_t i;

    for (i = 0U; i < BTV2_HDR_LEN; i++) {
        h[i] = hdr14[i];
    }
    h[BTV2_OFF_CRC16] = 0U;
    h[BTV2_OFF_CRC16 + 1U] = 0U;
    crc = btv2_crc16_update(BTV2_CRC16_INIT, h, BTV2_HDR_LEN);
    if (len > 0U && payload != NULL) {
        crc = btv2_crc16_update(crc, payload, len);
    }
    return (uint16_t)(crc ^ BTV2_CRC16_XOROUT);
}

static inline void btv2_encode_hdr(uint8_t out[BTV2_HDR_LEN], const btv2_hdr_t *h,
                                   const uint8_t *payload)
{
    out[BTV2_OFF_VERSION] = BTV2_VERSION;
    out[BTV2_OFF_CODEC] = h->codec;
    out[BTV2_OFF_RATE_ID] = h->rate_id;
    out[BTV2_OFF_FLAGS] = h->flags;
    btv2_wr_le16(&out[BTV2_OFF_SEQ16], h->seq16);
    btv2_wr_le32(&out[BTV2_OFF_TS32], h->ts32);
    btv2_wr_le16(&out[BTV2_OFF_LEN], h->len);
    out[BTV2_OFF_CRC16] = 0U;
    out[BTV2_OFF_CRC16 + 1U] = 0U;
    btv2_wr_le16(&out[BTV2_OFF_CRC16], btv2_frame_crc16(out, payload, h->len));
}

static inline int btv2_decode_hdr(const uint8_t *frame, size_t frame_len, btv2_hdr_t *out)
{
    uint16_t plen;
    uint16_t wire_crc;
    uint16_t calc_crc;

    if (frame == NULL || out == NULL || frame_len < BTV2_HDR_LEN) {
        return -1;
    }
    if (frame[BTV2_OFF_VERSION] != BTV2_VERSION) {
        return -2;
    }
    if (frame[BTV2_OFF_CODEC] != BTV2_CODEC_SBC &&
        frame[BTV2_OFF_CODEC] != BTV2_CODEC_AAC_LATM) {
        return -3;
    }
    if (frame[BTV2_OFF_RATE_ID] != BTV2_RATE_44100 &&
        frame[BTV2_OFF_RATE_ID] != BTV2_RATE_48000) {
        return -4;
    }
    plen = btv2_rd_le16(&frame[BTV2_OFF_LEN]);
    if (plen > BTV2_MAX_PAYLOAD || frame_len != (size_t)BTV2_HDR_LEN + (size_t)plen) {
        return -5;
    }
    wire_crc = btv2_rd_le16(&frame[BTV2_OFF_CRC16]);
    calc_crc = btv2_frame_crc16(frame, frame + BTV2_HDR_LEN, plen);
    if (wire_crc != calc_crc) {
        return -6;
    }
    out->version = frame[BTV2_OFF_VERSION];
    out->codec = frame[BTV2_OFF_CODEC];
    out->rate_id = frame[BTV2_OFF_RATE_ID];
    out->flags = frame[BTV2_OFF_FLAGS];
    out->seq16 = btv2_rd_le16(&frame[BTV2_OFF_SEQ16]);
    out->ts32 = btv2_rd_le32(&frame[BTV2_OFF_TS32]);
    out->len = plen;
    out->crc16 = wire_crc;
    return 0;
}

#endif
