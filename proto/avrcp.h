// gate 0x04/0x07/0x11 cmds on 0xff02 runtime caps
#ifndef CYBT_AVRCP_H
#define CYBT_AVRCP_H

#include "wiced.h"

#define CYBT_WICED_PKT_TYPE CYBT_PKT_WICED_HCI
#define CYBT_MAX_FRAME_LEN  (CYBT_HDR_LEN + CYBT_MAX_PAYLOAD)

// verified group codes (infineon/btsdk-include/hci_control_api.h)
#define CYBT_GROUP_DEVICE          0x00u
#define CYBT_GROUP_LE              0x01u
#define CYBT_GROUP_GATT            0x02u
#define CYBT_GROUP_HF              0x03u
#define CYBT_GROUP_SPP             0x04u // not 0x0b (0x0b is ancs)
#define CYBT_GROUP_AUDIO           0x05u
#define CYBT_GROUP_HIDD            0x06u // not avrcp controller
#define CYBT_GROUP_AVRC_TARGET     0x07u
#define CYBT_GROUP_AVRC_CONTROLLER 0x11u
#define CYBT_GROUP_MISC            0xFFu

// device / misc opcodes
#define CYBT_CMD_MISC_GET_VERSION  0xFF02u
#define CYBT_EVT_MISC_VERSION      0xFF02u

// avrcp controller commands (hci_control_group_avrc_controller = 0x11)
#define CYBT_CMD_AVRC_CT_CONNECT            0x1101u
#define CYBT_CMD_AVRC_CT_DISCONNECT         0x1102u
#define CYBT_CMD_AVRC_CT_PLAY               0x1103u
#define CYBT_CMD_AVRC_CT_STOP               0x1104u
#define CYBT_CMD_AVRC_CT_PAUSE              0x1105u
#define CYBT_CMD_AVRC_CT_BEGIN_FF           0x1106u
#define CYBT_CMD_AVRC_CT_END_FF             0x1107u
#define CYBT_CMD_AVRC_CT_BEGIN_REW          0x1108u
#define CYBT_CMD_AVRC_CT_END_REW            0x1109u
#define CYBT_CMD_AVRC_CT_NEXT_TRACK         0x110Au
#define CYBT_CMD_AVRC_CT_PREVIOUS_TRACK     0x110Bu
#define CYBT_CMD_AVRC_CT_VOLUME_UP          0x110Cu
#define CYBT_CMD_AVRC_CT_VOLUME_DOWN        0x110Du
#define CYBT_CMD_AVRC_CT_GET_TRACK_INFO     0x110Eu
#define CYBT_CMD_AVRC_CT_VOLUME_LEVEL       0x1113u
#define CYBT_CMD_AVRC_CT_GET_PLAY_STATUS    0x1114u
#define CYBT_CMD_AVRC_CT_POWER              0x1115u
#define CYBT_CMD_AVRC_CT_MUTE               0x1116u
static inline uint16_t cybt_scrub_opcode(bool forward, bool begin)
{
    if (forward) return begin ? CYBT_CMD_AVRC_CT_BEGIN_FF : CYBT_CMD_AVRC_CT_END_FF;
    return begin ? CYBT_CMD_AVRC_CT_BEGIN_REW : CYBT_CMD_AVRC_CT_END_REW;
}
// avrcp controller events (group 0x11)
#define CYBT_EVT_AVRC_CT_CONNECTED          0x1101u
#define CYBT_EVT_AVRC_CT_DISCONNECTED       0x1102u
#define CYBT_EVT_AVRC_CT_TRACK_INFO         0x1103u
#define CYBT_EVT_AVRC_CT_PLAY_STATUS        0x1104u
#define CYBT_EVT_AVRC_CT_VOLUME_LEVEL       0x1113u // v2 only, the headset moved its own level
#define CYBT_EVT_AVRC_CT_COMMAND_STATUS     0x11FFu

// avrcp target commands & events (group 0x07)
#define CYBT_CMD_AVRC_TG_CONNECT            0x0701u
#define CYBT_CMD_AVRC_TG_DISCONNECT         0x0702u
#define CYBT_EVT_AVRC_TG_CONNECTED          0x0701u
#define CYBT_EVT_AVRC_TG_DISCONNECTED       0x0702u
#define CYBT_EVT_AVRC_TG_PLAY               0x0703u
#define CYBT_EVT_AVRC_TG_STOP               0x0704u
#define CYBT_EVT_AVRC_TG_PAUSE              0x0705u
#define CYBT_EVT_AVRC_TG_NEXT_TRACK         0x0706u
#define CYBT_EVT_AVRC_TG_PREVIOUS_TRACK     0x0707u
#define CYBT_EVT_AVRC_TG_VOLUME_LEVEL       0x070Cu
#define CYBT_EVT_AVRC_TG_COMMAND_STATUS     0x07FFu

// status codes (hci_control_api.h)
#define CYBT_STATUS_SUCCESS                 0x00u
#define CYBT_STATUS_IN_PROGRESS             0x01u
#define CYBT_STATUS_ALREADY_CONNECTED       0x02u
#define CYBT_STATUS_NOT_CONNECTED           0x03u
#define CYBT_STATUS_BAD_HANDLE              0x04u
#define CYBT_STATUS_WRONG_STATE             0x05u
#define CYBT_STATUS_INVALID_ARGS            0x06u
#define CYBT_STATUS_FAILED                  0x07u
#define CYBT_STATUS_UNKNOWN_GROUP           0x08u
#define CYBT_STATUS_UNKNOWN_COMMAND         0x09u

// runtime capabilities parsed from hci_control_misc_event_version (0xff02)
struct cybt_caps {
    bool valid;
    uint8_t version[9];   // first 9 bytes of version payload
    uint8_t groups[32];   // 256-bit bitmap of supported group codes
};

void cybt_caps_reset(struct cybt_caps *caps);
bool cybt_caps_parse_version(struct cybt_caps *caps, const uint8_t *payload, size_t len);
bool cybt_caps_has_group(const struct cybt_caps *caps, uint8_t group);

// result codes for encoders/decoders
enum cybt_err {
    CYBT_OK = 0,
    CYBT_ERR_ARG = -1,
    CYBT_ERR_BUF = -2,
    CYBT_ERR_UNSUPPORTED = -3,
    CYBT_ERR_RANGE = -4,
    CYBT_ERR_MALFORMED = -5,
};

// generic wiced hci control frame encoder
int cybt_avrc_encode_frame(uint16_t opcode, const uint8_t *payload, uint16_t payload_len,
                      uint8_t *out, size_t out_cap);

// capability-gated avrcp controller encoders
// if caps != null, returns cybt_err_unsupported unless group 0x11 is advertised
int cybt_avrc_ct_connect(const struct cybt_caps *caps, const uint8_t bd_addr[6],
                         uint8_t *out, size_t out_cap);
int cybt_avrc_ct_handle_cmd(const struct cybt_caps *caps, uint16_t opcode,
                            uint16_t handle, uint8_t *out, size_t out_cap);
// v2 brings the tag back with its verdict, stock takes none and gets zero
int cybt_avrc_ct_set_volume_pct(const struct cybt_caps *caps, uint16_t handle,
                                uint8_t volume_pct, uint8_t tag, uint8_t *out, size_t out_cap);

// decoded avrcp event
enum cybt_avrc_evt_kind {
    CYBT_AVRC_EVT_UNKNOWN = 0,
    CYBT_AVRC_EVT_TG_CONNECTED,
    CYBT_AVRC_EVT_TG_DISCONNECTED,
    CYBT_AVRC_EVT_TG_PLAY,
    CYBT_AVRC_EVT_TG_STOP,
    CYBT_AVRC_EVT_TG_PAUSE,
    CYBT_AVRC_EVT_TG_NEXT_TRACK,
    CYBT_AVRC_EVT_TG_PREVIOUS_TRACK,
    CYBT_AVRC_EVT_TG_VOLUME_LEVEL,
    CYBT_AVRC_EVT_TG_STATUS,
    CYBT_AVRC_EVT_CT_CONNECTED,
    CYBT_AVRC_EVT_CT_DISCONNECTED,
    CYBT_AVRC_EVT_CT_PLAY_STATUS,
    CYBT_AVRC_EVT_CT_STATUS,
    CYBT_AVRC_EVT_CT_VOLUME_LEVEL,
};

struct cybt_avrc_evt {
    enum cybt_avrc_evt_kind kind;
    uint16_t opcode;
    uint16_t handle;
    uint8_t bd_addr[6];
    uint8_t volume;     // cybt 0..100% for both volume levels, 255 for a command status without one
    uint8_t status;     // command status or play status byte
    uint8_t tag;        // v2 volume command or phone channel it is about, zero when none is named
    bool command;       // v2 headset level that came as a command, an older controller never says so
};

int cybt_avrc_decode_event(uint16_t opcode, const uint8_t *payload, size_t len,
                           struct cybt_avrc_evt *out);

// one controller session per audio peer; handle zero is valid
struct cybt_ct_session {
    bool connected, playing, seeking, forward;
    uint16_t handle;
};

// peer_le uses wiced wire order; returns true only for new session
bool cybt_ct_apply(struct cybt_ct_session *ct, const uint8_t peer_le[6],
                   const struct cybt_avrc_evt *evt);
#endif // cybt_avrcp_h
