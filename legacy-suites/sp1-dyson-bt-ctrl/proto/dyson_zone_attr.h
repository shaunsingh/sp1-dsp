/*
 * Dyson Zone (WP01 / machine571) BLE attribute channel framing & constants.
 *
 * Verified against nikships/dyson-zone-companion (docs/PROTOCOL.md,
 * Sources/DysonZone/Dyson/Framing.swift, ZoneLink.swift).
 *
 * NOTE: Stock SP-1 hardware CANNOT run this BLE GATT transport directly:
 *   - nRF52840 has no RF antenna/matching network on the SP-1 PCB.
 *   - Stock CYBT-353027-02 FW ignores the BLE command group (0x01).
 * This module is for a Mac/phone companion bridge or a future custom
 * CYW20706 firmware exposing HCI_CONTROL_GROUP_LE (0x01) + GATT (0x02).
 */
#ifndef DYSON_ZONE_ATTR_H
#define DYSON_ZONE_ATTR_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* BLE Services / Characteristics (base UUID: ...-1C37-452D-8979-D1B4A787D0A4) */
#define DYSON_ZONE_UUID_AUTH_SVC      "2DD10010-1C37-452D-8979-D1B4A787D0A4"
#define DYSON_ZONE_UUID_AUTH_CHAR     "2DD10011-1C37-452D-8979-D1B4A787D0A4"
#define DYSON_ZONE_UUID_RSSI_CHAR     "2DD10013-1C37-452D-8979-D1B4A787D0A4"
#define DYSON_ZONE_UUID_ATTR_SVC      "2DD10020-1C37-452D-8979-D1B4A787D0A4"
#define DYSON_ZONE_UUID_ATTR_CHAR     "2DD10021-1C37-452D-8979-D1B4A787D0A4"
#define DYSON_ZONE_UUID_ZONE_SVC      "2DD12000-1C37-452D-8979-D1B4A787D0A4"
#define DYSON_ZONE_UUID_FAN_SPEED     "2DD12001-1C37-452D-8979-D1B4A787D0A4"
#define DYSON_ZONE_UUID_FAN_AUTO      "2DD12002-1C37-452D-8979-D1B4A787D0A4"
#define DYSON_ZONE_UUID_FAN_ACTUAL    "2DD12003-1C37-452D-8979-D1B4A787D0A4"
#define DYSON_ZONE_UUID_CHARGER       "2DD1200B-1C37-452D-8979-D1B4A787D0A4"
#define DYSON_ZONE_UUID_CHARGING_ST   "2DD12016-1C37-452D-8979-D1B4A787D0A4"
#define DYSON_ZONE_UUID_AQ_HEALTH     "2DD1201D-1C37-452D-8979-D1B4A787D0A4"
#define DYSON_ZONE_UUID_BATTERY_PCT   "2DD1201E-1C37-452D-8979-D1B4A787D0A4"

/* BLE message framing */
#define DYSON_FRAG_CAP                20u
#define DYSON_FRAG_PAYLOAD            19u
#define DYSON_MSG_MAX_PAYLOAD         256u

/* Message types */
#define DYSON_MSG_REQ_PRODUCT_INFO    0x0Au
#define DYSON_MSG_PRODUCT_INFO        0x0Bu
#define DYSON_MSG_REAUTH_A            0x06u
#define DYSON_MSG_REAUTH_B            0x07u
#define DYSON_MSG_REAUTH_C            0x08u
#define DYSON_MSG_CONN_ESTABLISHED    0x26u
#define DYSON_MSG_ATTR_GET            0x90u
#define DYSON_MSG_ATTR_VALUE          0x91u
#define DYSON_MSG_ATTR_SET            0x93u
#define DYSON_MSG_ATTR_ACK            0x94u
#define DYSON_MSG_ATTR_SUBSCRIBE      0x96u
#define DYSON_MSG_ATTR_REPORT         0x97u
#define DYSON_MSG_SUBSCRIBE_ACK       0x98u

/* Verified WP01 Attribute IDs (little-endian uint16_t) */
#define DYSON_ATTR_FILTER_PRESENCE    0x4006u
#define DYSON_ATTR_MARKET_AQ_FACTOR   0x4009u
#define DYSON_ATTR_ANC_MODE           0x400Au
#define DYSON_ATTR_EQ_MODE            0x400Bu
#define DYSON_ATTR_VOLUME_LIMITER     0x4010u
#define DYSON_ATTR_AUDIO_STATUS       0x4011u
#define DYSON_ATTR_CONVERSATION_MODE  0x4012u
#define DYSON_ATTR_BATTERY_STATE      0x401Au

enum dyson_anc_mode {
    DYSON_ANC_NOISE_CANCELLING = 0,
    DYSON_ANC_CONVERSATION     = 1,
    DYSON_ANC_TRANSPARENCY     = 2,
    DYSON_ANC_OFF              = 3,
};

enum dyson_eq_mode {
    DYSON_EQ_ENHANCED   = 0,
    DYSON_EQ_BASS_BOOST = 1,
    DYSON_EQ_NEUTRAL    = 2,
};

enum dyson_fan_speed {
    DYSON_FAN_OFF      = 0,
    DYSON_FAN_REST     = 1,
    DYSON_FAN_LIGHT    = 2,
    DYSON_FAN_MODERATE = 3,
};

struct dyson_msg {
    uint8_t type;
    uint16_t len;
    uint8_t payload[DYSON_MSG_MAX_PAYLOAD];
};

struct dyson_assembler {
    uint8_t type;
    uint8_t expected;
    uint8_t received;
    uint16_t len;
    uint8_t buf[DYSON_MSG_MAX_PAYLOAD];
};

void dyson_assembler_reset(struct dyson_assembler *a);
/* Returns 1 when a complete message is produced in *out, 0 if more needed, <0 on error. */
int dyson_assembler_push(struct dyson_assembler *a, const uint8_t *frag, size_t frag_len,
                         struct dyson_msg *out);

/* Fragment a message into 20-byte BLE writes. Returns fragment count or <0 on error. */
int dyson_fragment(uint8_t type, const uint8_t *payload, size_t payload_len,
                   uint8_t out_frags[][DYSON_FRAG_CAP], uint8_t out_lens[], size_t max_frags);

/* Helpers for verified attribute channel commands (2DD10021) */
int dyson_attr_get_frags(uint16_t attr_id,
                         uint8_t out_frags[][DYSON_FRAG_CAP], uint8_t out_lens[], size_t max_frags);
int dyson_attr_set_frags(uint16_t attr_id, const uint8_t *val, uint16_t val_len,
                         uint8_t out_frags[][DYSON_FRAG_CAP], uint8_t out_lens[], size_t max_frags);
int dyson_attr_subscribe_frags(uint16_t attr_id,
                               uint8_t out_frags[][DYSON_FRAG_CAP], uint8_t out_lens[], size_t max_frags);

#ifdef __cplusplus
}
#endif

#endif /* DYSON_ZONE_ATTR_H */
