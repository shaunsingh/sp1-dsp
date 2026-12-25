#include "avrcp.h"

#include <string.h>

void cybt_caps_reset(struct cybt_caps *caps)
{
    if (caps) memset(caps, 0, sizeof(*caps));
}

bool cybt_caps_parse_version(struct cybt_caps *caps, const uint8_t *payload, size_t len)
{
    cybt_caps_reset(caps);
    if (!caps || !payload || len < sizeof(caps->version)) return false;
    memcpy(caps->version, payload, sizeof(caps->version));
    // the v2 controller sends a bitmap instead of a list
    if (len == 43u && payload[0] == 2u) {
        memcpy(caps->groups, payload + 11, sizeof(caps->groups));
        caps->valid = true;
        return true;
    }
    for (size_t i = sizeof(caps->version); i < len; i++) {
        uint8_t g = payload[i];
        caps->groups[g >> 3] |= (uint8_t)(1u << (g & 7u));
    }
    caps->valid = true;
    return true;
}

bool cybt_caps_has_group(const struct cybt_caps *caps, uint8_t group)
{
    return caps && caps->valid && (caps->groups[group >> 3] & (1u << (group & 7u)));
}

int cybt_avrc_encode_frame(uint16_t opcode, const uint8_t *payload, uint16_t payload_len,
                           uint8_t *out, size_t out_cap)
{
    if (!out || (payload_len && !payload)) return CYBT_ERR_ARG;
    if (payload_len > CYBT_MAX_PAYLOAD) return CYBT_ERR_RANGE;
    size_t n = cybt_encode_frame(opcode, payload, payload_len, out, out_cap);
    return n ? (int)n : CYBT_ERR_BUF;
}

int cybt_avrc_ct_connect(const struct cybt_caps *caps, const uint8_t bd_addr[6],
                         uint8_t *out, size_t out_cap)
{
    if (!bd_addr || !out) return CYBT_ERR_ARG;
    if (caps && !cybt_caps_has_group(caps, CYBT_GROUP_AVRC_CONTROLLER)) return CYBT_ERR_UNSUPPORTED;
    uint8_t rev[6];
    cybt_reverse_bda(rev, bd_addr);
    return cybt_avrc_encode_frame(CYBT_CMD_AVRC_CT_CONNECT, rev, 6u, out, out_cap);
}

static int ct_handle(const struct cybt_caps *caps, uint16_t opcode, uint16_t handle,
                     uint8_t volume, uint8_t tag, uint8_t *out, size_t out_cap)
{
    if (!out) return CYBT_ERR_ARG;
    if (volume > 100u) return CYBT_ERR_RANGE;
    if (caps && !cybt_caps_has_group(caps, CYBT_GROUP_AVRC_CONTROLLER)) return CYBT_ERR_UNSUPPORTED;
    uint8_t p[4];
    cybt_wr16(p, handle);
    p[2] = volume;
    p[3] = tag;
    uint16_t n = opcode != CYBT_CMD_AVRC_CT_VOLUME_LEVEL ? 2u : tag ? 4u : 3u;
    return cybt_avrc_encode_frame(opcode, p, n, out, out_cap);
}

int cybt_avrc_ct_handle_cmd(const struct cybt_caps *caps, uint16_t opcode,
                            uint16_t handle, uint8_t *out, size_t out_cap)
{
    if ((opcode >= CYBT_CMD_AVRC_CT_DISCONNECT && opcode <= CYBT_CMD_AVRC_CT_VOLUME_DOWN) ||
        (opcode >= CYBT_CMD_AVRC_CT_GET_PLAY_STATUS && opcode <= CYBT_CMD_AVRC_CT_MUTE)) {
        return ct_handle(caps, opcode, handle, 0, 0, out, out_cap);
    }
    return CYBT_ERR_ARG;
}

int cybt_avrc_ct_set_volume_pct(const struct cybt_caps *caps, uint16_t handle,
                                uint8_t volume_pct, uint8_t tag, uint8_t *out, size_t out_cap)
{
    return ct_handle(caps, CYBT_CMD_AVRC_CT_VOLUME_LEVEL, handle, volume_pct, tag, out, out_cap);
}

int cybt_avrc_decode_event(uint16_t opcode, const uint8_t *payload, size_t len,
                           struct cybt_avrc_evt *out)
{
    if (!out || (len && !payload)) return CYBT_ERR_ARG;
    memset(out, 0, sizeof(*out));
    out->opcode = opcode;

    if (opcode >= CYBT_EVT_AVRC_TG_DISCONNECTED && opcode <= CYBT_EVT_AVRC_TG_PREVIOUS_TRACK) {
        if (len < 2u) return CYBT_ERR_MALFORMED;
        out->kind = (enum cybt_avrc_evt_kind)(CYBT_AVRC_EVT_TG_DISCONNECTED +
                                             (opcode - CYBT_EVT_AVRC_TG_DISCONNECTED));
        out->handle = cybt_rd16(payload);
        return CYBT_OK;
    }
    switch (opcode) {
    case CYBT_EVT_AVRC_TG_CONNECTED:
    case CYBT_EVT_AVRC_CT_CONNECTED: {
        bool ct = opcode == CYBT_EVT_AVRC_CT_CONNECTED;
        if (len < (ct ? 9u : 8u)) return CYBT_ERR_MALFORMED;
        out->kind = ct ? CYBT_AVRC_EVT_CT_CONNECTED : CYBT_AVRC_EVT_TG_CONNECTED;
        cybt_reverse_bda(out->bd_addr, payload);
        // stock omits the status for a target link
        const bool status = len >= 9u;
        if (status) out->status = payload[6];
        out->handle = cybt_rd16(payload + (status ? 7 : 6));
        if (!ct && len >= 10u) out->tag = payload[9];
        break;
    }
    case CYBT_EVT_AVRC_CT_DISCONNECTED:
        if (len < 2u) return CYBT_ERR_MALFORMED;
        out->kind = CYBT_AVRC_EVT_CT_DISCONNECTED;
        out->handle = cybt_rd16(payload);
        break;
    case CYBT_EVT_AVRC_TG_VOLUME_LEVEL:
    case CYBT_EVT_AVRC_CT_VOLUME_LEVEL:
    case CYBT_EVT_AVRC_CT_PLAY_STATUS:
        if (len < 3u) return CYBT_ERR_MALFORMED;
        out->handle = cybt_rd16(payload);
        if (opcode != CYBT_EVT_AVRC_CT_PLAY_STATUS) {
            out->kind = opcode == CYBT_EVT_AVRC_TG_VOLUME_LEVEL ? CYBT_AVRC_EVT_TG_VOLUME_LEVEL
                                                                : CYBT_AVRC_EVT_CT_VOLUME_LEVEL;
            out->volume = payload[2];
            out->command = opcode == CYBT_EVT_AVRC_CT_VOLUME_LEVEL && len >= 4u && payload[3] == 1u;
        } else {
            out->kind = CYBT_AVRC_EVT_CT_PLAY_STATUS;
            out->status = payload[2];
        }
        break;
    case CYBT_EVT_AVRC_TG_COMMAND_STATUS:
    case CYBT_EVT_AVRC_CT_COMMAND_STATUS:
        if (!len) return CYBT_ERR_MALFORMED;
        out->kind = opcode == CYBT_EVT_AVRC_CT_COMMAND_STATUS ? CYBT_AVRC_EVT_CT_STATUS
                                                             : CYBT_AVRC_EVT_TG_STATUS;
        out->status = payload[0];
        // v2 names the level the phone took or the volume command of the headset, stock has neither
        out->volume = 0xffu;
        if (len < 2u) break;
        if (opcode == CYBT_EVT_AVRC_TG_COMMAND_STATUS) out->volume = payload[1];
        else out->tag = payload[1];
        break;
    default:
        return CYBT_ERR_UNSUPPORTED;
    }
    return CYBT_OK;
}

bool cybt_ct_apply(struct cybt_ct_session *ct, const uint8_t peer_le[6],
                   const struct cybt_avrc_evt *evt)
{
    if (evt->kind == CYBT_AVRC_EVT_CT_CONNECTED) {
        if (evt->status != CYBT_STATUS_SUCCESS) return false;
        for (size_t i = 0; i < 6; ++i) {
            if (evt->bd_addr[5 - i] != peer_le[i]) return false;
        }
        if (ct->connected && ct->handle == evt->handle) return false;
        *ct = (struct cybt_ct_session){ .connected = true, .handle = evt->handle };
        return true;
    }
    if (ct->connected && evt->handle == ct->handle) {
        if (evt->kind == CYBT_AVRC_EVT_CT_DISCONNECTED) {
            *ct = (struct cybt_ct_session){0};
        } else if (evt->kind == CYBT_AVRC_EVT_CT_PLAY_STATUS && evt->status <= 2u) {
            ct->playing = evt->status == 1u;
        }
    }
    return false;
}
