#include "cybt_avrcp.h"

#include <string.h>

static uint16_t read_le16(const uint8_t *p)
{
    return (uint16_t)p[0] | (uint16_t)((uint16_t)p[1] << 8);
}

static void write_le16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8) & 0xFFu);
}

void cybt_caps_reset(struct cybt_caps *caps)
{
    if (!caps) {
        return;
    }
    memset(caps, 0, sizeof(*caps));
}

bool cybt_caps_parse_version(struct cybt_caps *caps, const uint8_t *payload, size_t len)
{
    if (!caps) {
        return false;
    }
    cybt_caps_reset(caps);
    if (!payload || len < 9u) {
        return false;
    }
    memcpy(caps->version, payload, 9u);
    /* Bytes [9..len) list supported WICED HCI group codes (cf. marisko bt_link.c). */
    for (size_t i = 9u; i < len; i++) {
        uint8_t g = payload[i];
        caps->groups[g >> 3] |= (uint8_t)(1u << (g & 7u));
    }
    caps->valid = true;
    return true;
}

bool cybt_caps_has_group(const struct cybt_caps *caps, uint8_t group)
{
    if (!caps || !caps->valid) {
        return false;
    }
    return (caps->groups[group >> 3] & (uint8_t)(1u << (group & 7u))) != 0u;
}

int cybt_avrc_encode_frame(uint16_t opcode, const uint8_t *payload, uint16_t payload_len,
                      uint8_t *out, size_t out_cap)
{
    if (!out || (payload_len > 0u && !payload)) {
        return CYBT_ERR_ARG;
    }
    if (payload_len > CYBT_MAX_PAYLOAD) {
        return CYBT_ERR_RANGE;
    }
    size_t total = CYBT_HDR_LEN + (size_t)payload_len;
    if (out_cap < total) {
        return CYBT_ERR_BUF;
    }
    out[0] = CYBT_WICED_PKT_TYPE;
    write_le16(&out[1], opcode);
    write_le16(&out[3], payload_len);
    if (payload_len > 0u) {
        memcpy(&out[CYBT_HDR_LEN], payload, payload_len);
    }
    return (int)total;
}

int cybt_avrc_ct_connect(const struct cybt_caps *caps, const uint8_t bd_addr[6],
                         uint8_t *out, size_t out_cap)
{
    if (!bd_addr || !out) {
        return CYBT_ERR_ARG;
    }
    if (caps && !cybt_caps_has_group(caps, CYBT_GROUP_AVRC_CONTROLLER)) {
        return CYBT_ERR_UNSUPPORTED;
    }
    /*
     * Per Infineon hci_control_rc_controller.c avrc_app_hci_connect(),
     * STREAM_TO_BDADDR reads the 6-byte peer address in reversed order.
     */
    uint8_t rev[6];
    for (size_t i = 0u; i < 6u; i++) {
        rev[i] = bd_addr[5u - i];
    }
    return cybt_avrc_encode_frame(CYBT_CMD_AVRC_CT_CONNECT, rev, 6u, out, out_cap);
}

static bool is_handle_only_ct_cmd(uint16_t opcode)
{
    switch (opcode) {
    case CYBT_CMD_AVRC_CT_DISCONNECT:
    case CYBT_CMD_AVRC_CT_PLAY:
    case CYBT_CMD_AVRC_CT_STOP:
    case CYBT_CMD_AVRC_CT_PAUSE:
    case CYBT_CMD_AVRC_CT_BEGIN_FF:
    case CYBT_CMD_AVRC_CT_END_FF:
    case CYBT_CMD_AVRC_CT_BEGIN_REW:
    case CYBT_CMD_AVRC_CT_END_REW:
    case CYBT_CMD_AVRC_CT_NEXT_TRACK:
    case CYBT_CMD_AVRC_CT_PREVIOUS_TRACK:
    case CYBT_CMD_AVRC_CT_VOLUME_UP:
    case CYBT_CMD_AVRC_CT_VOLUME_DOWN:
    case CYBT_CMD_AVRC_CT_GET_PLAY_STATUS:
    case CYBT_CMD_AVRC_CT_POWER:
    case CYBT_CMD_AVRC_CT_MUTE:
        return true;
    default:
        return false;
    }
}

int cybt_avrc_ct_handle_cmd(const struct cybt_caps *caps, uint16_t opcode,
                            uint16_t handle, uint8_t *out, size_t out_cap)
{
    if (!out) {
        return CYBT_ERR_ARG;
    }
    if (!is_handle_only_ct_cmd(opcode)) {
        return CYBT_ERR_ARG;
    }
    if (caps && !cybt_caps_has_group(caps, CYBT_GROUP_AVRC_CONTROLLER)) {
        return CYBT_ERR_UNSUPPORTED;
    }
    uint8_t p[2];
    write_le16(p, handle);
    return cybt_avrc_encode_frame(opcode, p, sizeof(p), out, out_cap);
}

int cybt_avrc_ct_set_volume_pct(const struct cybt_caps *caps, uint16_t handle,
                                uint8_t volume_pct, uint8_t *out, size_t out_cap)
{
    if (!out) {
        return CYBT_ERR_ARG;
    }
    if (volume_pct > 100u) {
        return CYBT_ERR_RANGE;
    }
    if (caps && !cybt_caps_has_group(caps, CYBT_GROUP_AVRC_CONTROLLER)) {
        return CYBT_ERR_UNSUPPORTED;
    }
    /*
     * Per Infineon hci_control_rc_target.c app_avrc_hci_control_volume(),
     * payload is [handle_lo, handle_hi, volume_percent (0..100)].
     */
    uint8_t p[3];
    write_le16(p, handle);
    p[2] = volume_pct;
    return cybt_avrc_encode_frame(CYBT_CMD_AVRC_CT_VOLUME_LEVEL, p, sizeof(p), out, out_cap);
}

int cybt_avrc_decode_event(uint16_t opcode, const uint8_t *payload, size_t len,
                           struct cybt_avrc_evt *out)
{
    if (!out || (len > 0u && !payload)) {
        return CYBT_ERR_ARG;
    }
    memset(out, 0, sizeof(*out));
    out->opcode = opcode;

    switch (opcode) {
    case CYBT_EVT_AVRC_TG_CONNECTED:
        if (len < 8u) {
            return CYBT_ERR_MALFORMED;
        }
        out->kind = CYBT_AVRC_EVT_TG_CONNECTED;
        for (size_t i = 0u; i < 6u; i++) {
            out->bd_addr[i] = payload[5u - i];
        }
        out->handle = read_le16(&payload[6]);
        return CYBT_OK;

    case CYBT_EVT_AVRC_TG_DISCONNECTED:
        if (len < 2u) {
            return CYBT_ERR_MALFORMED;
        }
        out->kind = CYBT_AVRC_EVT_TG_DISCONNECTED;
        out->handle = read_le16(payload);
        return CYBT_OK;

    case CYBT_EVT_AVRC_TG_PLAY:
    case CYBT_EVT_AVRC_TG_STOP:
    case CYBT_EVT_AVRC_TG_PAUSE:
    case CYBT_EVT_AVRC_TG_NEXT_TRACK:
    case CYBT_EVT_AVRC_TG_PREVIOUS_TRACK:
        if (len < 2u) {
            return CYBT_ERR_MALFORMED;
        }
        out->kind = (enum cybt_avrc_evt_kind)(CYBT_AVRC_EVT_TG_PLAY +
                    (opcode - CYBT_EVT_AVRC_TG_PLAY));
        out->handle = read_le16(payload);
        return CYBT_OK;

    case CYBT_EVT_AVRC_TG_VOLUME_LEVEL:
        if (len < 3u) {
            return CYBT_ERR_MALFORMED;
        }
        out->kind = CYBT_AVRC_EVT_TG_VOLUME_LEVEL;
        out->handle = read_le16(payload);
        out->volume = payload[2];
        return CYBT_OK;

    case CYBT_EVT_AVRC_TG_COMMAND_STATUS:
        if (len < 1u) {
            return CYBT_ERR_MALFORMED;
        }
        out->kind = CYBT_AVRC_EVT_TG_STATUS;
        out->status = payload[0];
        return CYBT_OK;

    case CYBT_EVT_AVRC_CT_CONNECTED:
        if (len < 8u) {
            return CYBT_ERR_MALFORMED;
        }
        out->kind = CYBT_AVRC_EVT_CT_CONNECTED;
        for (size_t i = 0u; i < 6u; i++) {
            out->bd_addr[i] = payload[5u - i];
        }
        out->handle = read_le16(&payload[6]);
        return CYBT_OK;

    case CYBT_EVT_AVRC_CT_DISCONNECTED:
        if (len < 2u) {
            return CYBT_ERR_MALFORMED;
        }
        out->kind = CYBT_AVRC_EVT_CT_DISCONNECTED;
        out->handle = read_le16(payload);
        return CYBT_OK;

    case CYBT_EVT_AVRC_CT_PLAY_STATUS:
        if (len < 3u) {
            return CYBT_ERR_MALFORMED;
        }
        out->kind = CYBT_AVRC_EVT_CT_PLAY_STATUS;
        out->handle = read_le16(payload);
        out->status = payload[2];
        return CYBT_OK;

    case CYBT_EVT_AVRC_CT_COMMAND_STATUS:
        if (len < 1u) {
            return CYBT_ERR_MALFORMED;
        }
        out->kind = CYBT_AVRC_EVT_CT_STATUS;
        out->status = payload[0];
        return CYBT_OK;

    default:
        out->kind = CYBT_AVRC_EVT_UNKNOWN;
        return CYBT_ERR_UNSUPPORTED;
    }
}
