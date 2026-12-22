/*
 * Portable WICED HCI Control Protocol AVRCP extension for CYBT-353027-02.
 *
 * Every opcode, group code, and payload layout in this header is verified
 * against Infineon's official btsdk-include/hci_control_api.h and
 * mtb-example-btsdk-audio-watch (hci_control_rc_controller.c /
 * hci_control_rc_target.c). Zero Zephyr dependencies.
 *
 * IMPORTANT: Stock SP-1 CYBT-353027-02 firmware has only been observed with
 * group 0x00 (DEVICE) and group 0x05 (AUDIO) on live hardware. Always gate
 * group 0x04/0x07/0x11 commands on runtime VERSION (0xFF02) capability flags.
 */
#ifndef CYBT_AVRCP_H
#define CYBT_AVRCP_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* WICED HCI Control packet framing (5-byte header) */
#define CYBT_WICED_PKT_TYPE 0x19u
#define CYBT_HDR_LEN        5u
#define CYBT_MAX_PAYLOAD    256u
#define CYBT_MAX_FRAME_LEN  (CYBT_HDR_LEN + CYBT_MAX_PAYLOAD)

/* Verified group codes (Infineon/btsdk-include/hci_control_api.h) */
#define CYBT_GROUP_DEVICE          0x00u
#define CYBT_GROUP_LE              0x01u
#define CYBT_GROUP_GATT            0x02u
#define CYBT_GROUP_HF              0x03u
#define CYBT_GROUP_SPP             0x04u /* NOT 0x0B (0x0B is ANCS) */
#define CYBT_GROUP_AUDIO           0x05u
#define CYBT_GROUP_HIDD            0x06u /* NOT AVRCP Controller */
#define CYBT_GROUP_AVRC_TARGET     0x07u
#define CYBT_GROUP_AVRC_CONTROLLER 0x11u
#define CYBT_GROUP_MISC            0xFFu

/* Device / Misc opcodes */
#define CYBT_CMD_MISC_GET_VERSION  0xFF02u
#define CYBT_EVT_MISC_VERSION      0xFF02u

/* AVRCP Controller commands (HCI_CONTROL_GROUP_AVRC_CONTROLLER = 0x11) */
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

/* AVRCP Controller events (group 0x11) */
#define CYBT_EVT_AVRC_CT_CONNECTED          0x1101u
#define CYBT_EVT_AVRC_CT_DISCONNECTED       0x1102u
#define CYBT_EVT_AVRC_CT_TRACK_INFO         0x1103u
#define CYBT_EVT_AVRC_CT_PLAY_STATUS        0x1104u
#define CYBT_EVT_AVRC_CT_COMMAND_STATUS     0x11FFu

/* AVRCP Target commands & events (group 0x07) */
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

/* Status codes (hci_control_api.h) */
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

/* Runtime capabilities parsed from HCI_CONTROL_MISC_EVENT_VERSION (0xFF02) */
struct cybt_caps {
    bool valid;
    uint8_t version[9];   /* first 9 bytes of VERSION payload */
    uint8_t groups[32];   /* 256-bit bitmap of supported group codes */
};

void cybt_caps_reset(struct cybt_caps *caps);
bool cybt_caps_parse_version(struct cybt_caps *caps, const uint8_t *payload, size_t len);
bool cybt_caps_has_group(const struct cybt_caps *caps, uint8_t group);

/* Result codes for encoders/decoders */
enum cybt_err {
    CYBT_OK = 0,
    CYBT_ERR_ARG = -1,
    CYBT_ERR_BUF = -2,
    CYBT_ERR_UNSUPPORTED = -3,
    CYBT_ERR_RANGE = -4,
    CYBT_ERR_MALFORMED = -5,
};

/* Generic WICED HCI Control frame encoder */
int cybt_avrc_encode_frame(uint16_t opcode, const uint8_t *payload, uint16_t payload_len,
                      uint8_t *out, size_t out_cap);

/*
 * Capability-gated AVRCP Controller encoders.
 * If caps != NULL, returns CYBT_ERR_UNSUPPORTED unless group 0x11 is advertised.
 */
int cybt_avrc_ct_connect(const struct cybt_caps *caps, const uint8_t bd_addr[6],
                         uint8_t *out, size_t out_cap);
int cybt_avrc_ct_handle_cmd(const struct cybt_caps *caps, uint16_t opcode,
                            uint16_t handle, uint8_t *out, size_t out_cap);
int cybt_avrc_ct_set_volume_pct(const struct cybt_caps *caps, uint16_t handle,
                                uint8_t volume_pct, uint8_t *out, size_t out_cap);

/* Decoded AVRCP event */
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
};

struct cybt_avrc_evt {
    enum cybt_avrc_evt_kind kind;
    uint16_t opcode;
    uint16_t handle;
    uint8_t bd_addr[6];
    uint8_t volume;     /* AVRCP 0..127 for TG_VOLUME_LEVEL */
    uint8_t status;     /* command status or play status byte */
};

int cybt_avrc_decode_event(uint16_t opcode, const uint8_t *payload, size_t len,
                           struct cybt_avrc_evt *out);

#ifdef __cplusplus
}
#endif

#endif /* CYBT_AVRCP_H */
