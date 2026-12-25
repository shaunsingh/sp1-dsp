/* sp1 cyw20706a2 dual-role a2dp middleman configuration */
#include "wiced_bt_cfg.h"
#include "wiced_bt_avdt.h"
#include "wiced_bt_audio.h"
#include "wiced_bt_avrc.h"
#include "wiced_bt_avrc_defs.h"
#include "wiced_bt_sdp.h"
#include "wiced_bt_gatt.h"

#define SP1_SDP_HANDLE_A2DP_SINK    0x10001U
#define SP1_SDP_HANDLE_A2DP_SOURCE  0x10002U
#define SP1_SDP_HANDLE_AVRC_TARGET  0x10003U
#define SP1_SDP_HANDLE_AVRC_CTRL    0x10004U

#define SP1_SDP_REC_A2DP_SINK_LEN   56U
#define SP1_SDP_REC_A2DP_SRC_LEN    56U
#define SP1_SDP_REC_AVRC_TG_LEN     56U
#define SP1_SDP_REC_AVRC_CT_LEN     59U
#define SP1_SDP_TOTAL_INNER_LEN     235U

static const char g_dev_name[] = "SP1 (Bluetooth)";

const wiced_bt_cfg_settings_t sp1_mid_cfg_settings = {
    .device_name = (uint8_t *)g_dev_name,
    .device_class = { 0x24, 0x04, 0x18 },
    .security_requirement_mask = (BTM_SEC_IN_AUTHENTICATE | BTM_SEC_OUT_AUTHENTICATE | BTM_SEC_ENCRYPT),
    .max_simultaneous_links = 3,
    .br_edr_scan_cfg = {
        .inquiry_scan_type = BTM_SCAN_TYPE_INTERLACED,
        .inquiry_scan_interval = WICED_BT_CFG_DEFAULT_INQUIRY_SCAN_INTERVAL,
        .inquiry_scan_window = WICED_BT_CFG_DEFAULT_INQUIRY_SCAN_WINDOW,
        .page_scan_type = BTM_SCAN_TYPE_INTERLACED,
        .page_scan_interval = WICED_BT_CFG_DEFAULT_PAGE_SCAN_INTERVAL,
        .page_scan_window = WICED_BT_CFG_DEFAULT_PAGE_SCAN_WINDOW,
    },
    .ble_scan_cfg = {
        .scan_mode = BTM_BLE_SCAN_MODE_ACTIVE,
        .high_duty_scan_interval = 96,
        .high_duty_scan_window = 16, /* 10 ms of every 60, a running stream needs the rest */
        .high_duty_scan_duration = 15,
        .low_duty_scan_interval = 2048,
        .low_duty_scan_window = 18,
        .low_duty_scan_duration = 0,
        .high_duty_conn_scan_interval = 96,
        .high_duty_conn_scan_window = 48,
        .high_duty_conn_duration = 10,
        .low_duty_conn_scan_interval = 2048,
        .low_duty_conn_scan_window = 18,
        .low_duty_conn_duration = 2, /* zero never ends, so no failure would ever be told */
        .conn_min_interval = 24,
        .conn_max_interval = 40,
        .conn_latency = 0,
        .conn_supervision_timeout = 400,
    },
    .ble_advert_cfg = {
        .channel_map = BTM_BLE_ADVERT_CHNL_37 | BTM_BLE_ADVERT_CHNL_38 | BTM_BLE_ADVERT_CHNL_39,
    },
    .gatt_cfg = {
        .appearance = APPEARANCE_GENERIC_MEDIA_PLAYER,
        .client_max_links = 1,
        .server_max_links = 0,
        .max_attr_len = 256,
    },
    .rfcomm_cfg = {
        .max_links = 0,
        .max_ports = 0,
    },
    .l2cap_application = {
        .max_links = 0,
        .max_psm = 0,
        .max_channels = 0,
        .max_le_psm = 0,
        .max_le_channels = 0,
    },
    .avdt_cfg = {
        .max_links = 2,
    },
    .avrc_cfg = {
        .roles = AVRC_CONN_ACCEPTOR | AVRC_CONN_INITIATOR,
        .max_links = 2,
    },
    .addr_resolution_db_size = 4,
    .max_mtu_size = 247,
    .max_pwr_db_val = 10, /* sdk range is 0..10 db */
};

/* pool 0: 64*24=1536, pool 1: 360*12=4320, pool 2: 1024*16=16384, pool 3: 1024*14=14336
 * total stack buffer pools: 36,576 bytes
 * received aac, sent sbc and all signalling share the 1024 byte buffers of both links
 */
const wiced_bt_cfg_buf_pool_t sp1_mid_cfg_buf_pools[WICED_BT_CFG_NUM_BUF_POOLS] = {
    {   64, 24 },
    {  360, 12 },
    { 1024, 16 },
    { 1024, 14 },
};

/* source sbc encode uses 8 kb codec buffer and 16 kb tx buffer
 * sink forwards compressed payloads directly from avdt p_data_cback to uart0
 */
const wiced_bt_audio_config_buffer_t sp1_mid_audio_buf_config = {
    .role = WICED_AUDIO_SOURCE_ROLE,
    .audio_tx_buffer_size = 16 * 1024,
    .audio_codec_buffer_size = 8 * 1024,
};

#define SP1_SDP_A2DP_BODY(handle, service) \
    SDP_ATTR_RECORD_HANDLE(handle), \
    SDP_ATTR_CLASS_ID(service), \
    SDP_ATTR_ID(ATTR_ID_PROTOCOL_DESC_LIST), SDP_ATTR_SEQUENCE_1(16), \
        SDP_ATTR_SEQUENCE_1(6), \
            SDP_ATTR_UUID16(UUID_PROTOCOL_L2CAP), \
            SDP_ATTR_VALUE_UINT2(BT_PSM_AVDTP), \
        SDP_ATTR_SEQUENCE_1(6), \
            SDP_ATTR_UUID16(UUID_PROTOCOL_AVDTP), \
            SDP_ATTR_VALUE_UINT2(AVDT_VERSION_1_3), \
    SDP_ATTR_ID(ATTR_ID_BT_PROFILE_DESC_LIST), SDP_ATTR_SEQUENCE_1(8), \
        SDP_ATTR_SEQUENCE_1(6), \
            SDP_ATTR_UUID16(UUID_SERVCLASS_ADV_AUDIO_DISTRIBUTION), \
            SDP_ATTR_VALUE_UINT2(AVDT_VERSION_1_3), \
    SDP_ATTR_UINT2(ATTR_ID_SUPPORTED_FEATURES, 0x0001)

#define SP1_SDP_A2DP_SINK_BODY SP1_SDP_A2DP_BODY(SP1_SDP_HANDLE_A2DP_SINK, UUID_SERVCLASS_AUDIO_SINK)
#define SP1_SDP_A2DP_SRC_BODY  SP1_SDP_A2DP_BODY(SP1_SDP_HANDLE_A2DP_SOURCE, UUID_SERVCLASS_AUDIO_SOURCE)

#define SP1_SDP_AVRC_TG_BODY \
    SDP_ATTR_RECORD_HANDLE(SP1_SDP_HANDLE_AVRC_TARGET), \
    SDP_ATTR_ID(ATTR_ID_SERVICE_CLASS_ID_LIST), \
        SDP_ATTR_SEQUENCE_1(3), \
            SDP_ATTR_UUID16(UUID_SERVCLASS_AV_REM_CTRL_TARGET), \
    SDP_ATTR_ID(ATTR_ID_PROTOCOL_DESC_LIST), SDP_ATTR_SEQUENCE_1(16), \
        SDP_ATTR_SEQUENCE_1(6), \
            SDP_ATTR_UUID16(UUID_PROTOCOL_L2CAP), \
            SDP_ATTR_VALUE_UINT2(BT_PSM_AVCTP), \
        SDP_ATTR_SEQUENCE_1(6), \
            SDP_ATTR_UUID16(UUID_PROTOCOL_AVCTP), \
            SDP_ATTR_VALUE_UINT2(0x0104), \
    SDP_ATTR_ID(ATTR_ID_BT_PROFILE_DESC_LIST), SDP_ATTR_SEQUENCE_1(8), \
        SDP_ATTR_SEQUENCE_1(6), \
            SDP_ATTR_UUID16(UUID_SERVCLASS_AV_REMOTE_CONTROL), \
            SDP_ATTR_VALUE_UINT2(AVRC_REV_1_5), \
    SDP_ATTR_UINT2(ATTR_ID_SUPPORTED_FEATURES, AVRC_SUPF_TG_CAT1 | AVRC_SUPF_TG_CAT2)

#define SP1_SDP_AVRC_CT_BODY \
    SDP_ATTR_RECORD_HANDLE(SP1_SDP_HANDLE_AVRC_CTRL), \
    SDP_ATTR_ID(ATTR_ID_SERVICE_CLASS_ID_LIST), \
        SDP_ATTR_SEQUENCE_1(6), \
            SDP_ATTR_UUID16(UUID_SERVCLASS_AV_REMOTE_CONTROL), \
            SDP_ATTR_UUID16(UUID_SERVCLASS_AV_REM_CTRL_CONTROL), \
    SDP_ATTR_ID(ATTR_ID_PROTOCOL_DESC_LIST), SDP_ATTR_SEQUENCE_1(16), \
        SDP_ATTR_SEQUENCE_1(6), \
            SDP_ATTR_UUID16(UUID_PROTOCOL_L2CAP), \
            SDP_ATTR_VALUE_UINT2(BT_PSM_AVCTP), \
        SDP_ATTR_SEQUENCE_1(6), \
            SDP_ATTR_UUID16(UUID_PROTOCOL_AVCTP), \
            SDP_ATTR_VALUE_UINT2(0x0104), \
    SDP_ATTR_ID(ATTR_ID_BT_PROFILE_DESC_LIST), SDP_ATTR_SEQUENCE_1(8), \
        SDP_ATTR_SEQUENCE_1(6), \
            SDP_ATTR_UUID16(UUID_SERVCLASS_AV_REMOTE_CONTROL), \
            SDP_ATTR_VALUE_UINT2(AVRC_REV_1_5), \
    SDP_ATTR_UINT2(ATTR_ID_SUPPORTED_FEATURES, AVRC_SUPF_CT_CAT1 | AVRC_SUPF_CT_CAT2)

static const uint8_t sdp_chk_sink[] = { SP1_SDP_A2DP_SINK_BODY };
static const uint8_t sdp_chk_src[]  = { SP1_SDP_A2DP_SRC_BODY };
static const uint8_t sdp_chk_tg[]   = { SP1_SDP_AVRC_TG_BODY };
static const uint8_t sdp_chk_ct[]   = { SP1_SDP_AVRC_CT_BODY };

const uint8_t sp1_mid_sdp_db[] = {
    SDP_ATTR_SEQUENCE_1(SP1_SDP_TOTAL_INNER_LEN),
    SDP_ATTR_SEQUENCE_1(SP1_SDP_REC_A2DP_SINK_LEN),
        SP1_SDP_A2DP_SINK_BODY,
    SDP_ATTR_SEQUENCE_1(SP1_SDP_REC_A2DP_SRC_LEN),
        SP1_SDP_A2DP_SRC_BODY,
    SDP_ATTR_SEQUENCE_1(SP1_SDP_REC_AVRC_TG_LEN),
        SP1_SDP_AVRC_TG_BODY,
    SDP_ATTR_SEQUENCE_1(SP1_SDP_REC_AVRC_CT_LEN),
        SP1_SDP_AVRC_CT_BODY,
};

_Static_assert(sizeof(sdp_chk_sink) == SP1_SDP_REC_A2DP_SINK_LEN, "a2dp sink sdp length mismatch");
_Static_assert(sizeof(sdp_chk_src)  == SP1_SDP_REC_A2DP_SRC_LEN,  "a2dp src sdp length mismatch");
_Static_assert(sizeof(sdp_chk_tg)   == SP1_SDP_REC_AVRC_TG_LEN,   "avrcp tg sdp length mismatch");
_Static_assert(sizeof(sdp_chk_ct)   == SP1_SDP_REC_AVRC_CT_LEN,   "avrcp ct sdp length mismatch");
_Static_assert((2U + SP1_SDP_REC_A2DP_SINK_LEN) +
               (2U + SP1_SDP_REC_A2DP_SRC_LEN) +
               (2U + SP1_SDP_REC_AVRC_TG_LEN) +
               (2U + SP1_SDP_REC_AVRC_CT_LEN) == SP1_SDP_TOTAL_INNER_LEN,
               "sdp outer sequence sum mismatch");
_Static_assert(sizeof(sp1_mid_sdp_db) == (2U + SP1_SDP_TOTAL_INNER_LEN),
               "sdp database total size mismatch");

const uint16_t sp1_mid_sdp_db_size = (uint16_t)sizeof(sp1_mid_sdp_db);
