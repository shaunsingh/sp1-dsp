/* sp1 cyw20706a2 dual-role a2dp sink+source middleman firmware
 * volatile ram-boot only, compressed sink passthrough over 1 mbaud uart0
 * source encodes i2s 48 khz pcm via rom sbc encoder (sbc-xq while it has the radio alone, js35 next to a phone)
 */
#include <string.h>
#include "sparcommon.h"
#include "wiced_bt_stack.h"
#include "wiced_bt_dev.h"
#include "wiced_bt_sdp.h"
#include "wiced_bt_avdt.h"
#include "wiced_bt_a2d.h"
#include "wiced_bt_a2d_sbc.h"
#include "wiced_bt_a2d_m24.h"
#include "wiced_bt_avrc.h"
#include "wiced_bt_avrc_defs.h"
#include "wiced_bt_audio.h"
#include "wiced_bt_l2c.h"
#include "wiced_bt_gatt.h"
#include "wiced_bt_ble.h"
#include "wiced_hal_cpu_clk.h"
#include "wiced_memory.h"
#include "wiced_memory_pre_init.h"
#include "wiced_timer.h"
#include "wiced_transport.h"
#include "hiddcfa.h"
#include "btv2.h"

#ifndef SP1_ENABLE_BLE_CENTRAL
#define SP1_ENABLE_BLE_CENTRAL      1
#endif

#define SP1_UART_BAUD               1000000U
#define SP1_RX_POOL_SIZE            512U
#define SP1_RX_POOL_COUNT           4U
#define SP1_CTL_POOL_SIZE           64U
#define SP1_CTL_POOL_COUNT          8U

#define SP1_SBC_MIN_BITPOOL         2U
#define SP1_SBC_MAX_BITPOOL         53U
/* dual ch 48 khz: 152 B/fr = 456 kbps, four frames take 625 B of the 679 in a 2-dh5 packet */
#define SP1_SBC_XQ_BP               35U
#define SP1_SBC_JS_BP_MAX           51U /* joint stereo 48 khz: 115 B/fr = 345 kbps */
#define SP1_SBC_JS_LOW_BP           35U /* joint stereo 48 khz: 83 B/fr = 249 kbps, four frames fit 2-dh3 */
/* joint stereo next to a phone stream: 13 + 2 * 28 = 69 B/fr = 207 kbps
 * five frames, 13 of rtp and sbc header and 4 of l2cap take 362 B of the 367 in a 2-dh3 packet
 * that leaves room for the 4 byte mic of aes-ccm, bitpool 29 would take 372
 */
#define SP1_SBC_DUAL_BP_MAX         28U
#define SP1_FORBIDDEN_SEID          9U
/* 500 ms tick: >= 3 congested ticks in 4 s step down, 50 s spotless step up
 * br/edr read_rssi reports db relative to the golden receive power range
 */
#define SP1_XQ_TICK_MS              500U
#define SP1_XQ_BACKLOG              6U
#define SP1_ADAPT_DOWN_HITS         3U
#define SP1_ADAPT_UP_TICKS          100U
#define SP1_RSSI_BAD                (-10)
#define SP1_RSSI_GOOD               (-4)
/* packets for the headset that wait for the radio, as the stats flags tell them */
#define SP1_SRC_Q_LOW               4U
#define SP1_SRC_Q_HIGH              8U
#define SP1_SRC_Q_PEAK              6U
#define SP1_STATS_Q_LOW             0x10U
#define SP1_STATS_Q_HIGH            0x20U
#define SP1_STATS_Q_PEAK            0x40U
/* a stream that cannot change its codec keeps the one it has until the next connect */
#define SP1_SWITCH_TRIES            3U
#define SP1_EIR_LEN                 240U
#define SP1_ADV_LEN                 62U

#define SP1_MAX_DISCOVER_SEPS       8U
/* avdtp delay reports count tenths of a millisecond on the wire and the rom call passes the value through
 * 300 ms input buffer, 65 ms i2s and encoder queue, 139 ms headset
 */
#define SP1_DEFAULT_DELAY           5040U
#define SP1_HEADSET_FIRST_SECONDS   8U
#define SP1_BLE_WRITE_MIN_MS        100U
#define SP1_BLE_MAX_WRITE_LEN       244U
#define SP1_BLE_SEEN                8U
/* the characteristics the host watches, their cccd sits within four handles of the value */
#define SP1_BLE_WATCHED             4U
#define SP1_BLE_DESC_SPAN           4U
/* link reasons of our own, hci codes end far below and att codes never get in there */
#define SP1_BLE_LINK_UP_UNTOLD      0xF9U /* the controller has the link, the stack never said so */
#define SP1_BLE_LINK_SILENT         0xFAU /* the controller took the connect and found nobody */
#define SP1_BLE_LINK_HELD           0xFBU /* the stack took the connect and never passed it on */
#define SP1_BLE_LINK_SCANNING       0xFCU /* the scan would not stop */
#define SP1_BLE_LINK_REFUSED        0xFDU /* the stack turned the connect down */
#define SP1_BLE_LINK_ODD            0xFEU /* the stack has one that does not fit a byte, a cancel is 0x100 */
#define SP1_BLE_LINK_BUSY           0xFFU /* another link or connect is in the way */
/* the stack does not promise that its scan is over when the stop returns */
#define SP1_BLE_SETTLE_MS           50U
#define SP1_BLE_SETTLE_TRIES        5U
/* after the 12 s the stack has for itself, before the 15 s of the host */
#define SP1_BLE_CONNECT_MS          13000U
/* once discovery and auth settle (~9 s), move ble to 100-200 ms, latency 4, 5 s timeout */
#define SP1_BLE_PARAM_TICKS         18U
#define SP1_BLE_MIN_INT             80U
#define SP1_BLE_MAX_INT             160U
#define SP1_BLE_LATENCY             4U
#define SP1_BLE_TIMEOUT             500U
#define SP1_SCAN_MAX_SECONDS        120U
/* the sdk does not promise a callback for a cancelled inquiry */
#define SP1_INQ_STOP_MS             200U
#define SP1_EIR_NAME_MAX            31U
/* control channels are numbered from zero */
#define SP1_NO_AVRC                 0xFFU
#define SP1_NO_VOLUME               0xFFU
/* a phone may leave its stream started and send nothing, after three of these it no longer gets airtime */
#define SP1_SNK_TICK_MS             500U
#define SP1_SNK_IDLE_TICKS          3U
/* the native clock counts 28 bits of 312.5 us */
#define SP1_BT_CLK_MASK             0x0FFFFFFFU
/* the link policy goes out as a command of its own, a switch right behind it may still meet the old one */
#define SP1_ROLE_SETTLE_MS          250U
#define SP1_ROLE_WAIT_MS            2000U
#define SP1_ROLE_AGAIN_MS           100U
#define SP1_ROLE_TRIES              5U
/* a turn of the headset while our level is on the air */
#define SP1_TURN_NONE               0U
#define SP1_TURN_NOTICE             1U
#define SP1_TURN_COMMAND            2U
/* how long an unanswered volume command keeps its label */
#define SP1_VOL_WAIT_MS             500U
/* a phone wants its first answer within a second, the host tells the level well before that */
#define SP1_ASK_WAIT_MS             800U
/* the stack fails a signalling command by itself after the first, so nothing is still owed after the second */
#define SP1_SIG_SECONDS             10U
#define SP1_OWED_MS                 ((SP1_SIG_SECONDS + 1U) * 1000U)

typedef enum {
    SP1_SRC_MODE_AUTO = 0,
    SP1_SRC_MODE_FORCE_JS51 = 1,
    SP1_SRC_MODE_FORCE_XQ = 2,
} sp1_src_mode_t;

/* all ahead of valid has the layout of the bond frames */
typedef struct {
    wiced_bt_device_address_t bda;
    uint8_t link_key[16];
    uint8_t key_type;
    uint8_t valid;
} sp1_bond_entry_t;

enum { LINK_SRC = 0, LINK_SNK, LINK_COUNT };

typedef struct {
    enum { ROLE_IDLE = 0, ROLE_WANTED, ROLE_POLICY, ROLE_ASKED, ROLE_ANSWERED } step;
    uint8_t tries;
    uint8_t again;  /* a switch that fails gets one more go */
    uint8_t result; /* btv2 switch result, or what the stack said when it never sent one */
} sp1_role_t;

/* start of the headset stream, from asked on it is on its way */
typedef enum {
    START_NONE = 0,
    START_QUEUED,
    START_ASKED,
    START_DROPPED, /* the host took it back */
} sp1_start_t;

/* a codec change of the open headset stream, the link and its channels stay up all the way */
typedef enum {
    SWITCH_NONE = 0,
    SWITCH_SUSPENDING,
    SWITCH_ASKED,
} sp1_switch_t;

typedef struct {
    uint8_t seid;
    uint8_t err_code;
    uint8_t is_sbc;
    wiced_bt_a2d_sbc_cie_t sbc_ie;
} sp1_peer_sep_t;

typedef struct {
    uint16_t len;
    uint8_t data[BTV2_MAX_FRAME_LEN];
} sp1_tx_slot_t;

/* somebody that takes a connection */
typedef struct {
    wiced_bt_device_address_t bda;
    uint8_t type;
    uint8_t valid;
} sp1_ble_seen_t;

typedef enum {
    DIAL_NONE = 0,
    DIAL_SETTLING, /* the scan is ending, nothing asked yet */
    DIAL_ASKED,
} sp1_ble_dial_t;

typedef struct {
    uint16_t first;
    uint16_t last;
} sp1_ble_range_t;

typedef struct {
    /* short loads reach 32 bytes in, so the fields most code touches come first and the ring last */
    uint8_t src_handle;
    uint8_t src_starting; /* sp1_start_t */
    uint8_t avrc_snk_handle;
    uint8_t src_switch;   /* sp1_switch_t */
    uint8_t avrc_src_handle;
    uint8_t active_snk_handle;
    uint8_t snk_streaming;
    uint8_t src_resume;   /* start once the change is over */
    uint8_t src_mode;
    uint8_t ble_dial;      /* sp1_ble_dial_t */
    uint8_t notif_vol;         /* where it stands, reported or taken from us */
    uint8_t src_using_xq;
    uint8_t src_streaming;
    uint8_t src_closing;
    uint8_t src_connecting;
    uint8_t src_probe_idx;
    uint8_t src_tries;    /* codec changes this stream may still ask for */
    uint8_t vol_turn;          /* what the headset did meanwhile */
    uint8_t phone_vol;         /* what its slider should show */
    uint8_t inq_active;
    uint8_t tx_head;
    uint8_t tx_count;
    uint8_t tx_inflight;
    uint8_t active_snk_codec; /* btv2 codec id: 1 sbc, 2 aac-latm */
    uint8_t src_cong_win; /* 8-tick (4 s) sliding window of congested ticks */
    uint8_t src_q_last;  /* packets queued for the headset at the last tick */
    uint8_t src_discovering;
    uint8_t src_sep_count;
    uint8_t src_open_pending;
    uint8_t src_start_owed; /* an older stream on this handle still waits for its answer */
    uint8_t src_close_owed;
    uint8_t vol_pending;       /* one volume command at a time */
    uint16_t src_lcid;
    uint16_t ble_conn_id;

    uint8_t snk_sbc_handle;
    uint8_t snk_aac_handle;
    uint8_t active_snk_rate;  /* btv2 rate id: 1 44.1k, 2 48k */
    uint8_t snk_delay_rpt_on;
    uint8_t snk_peer_seid;
    uint8_t snk_need_start;
    uint8_t snk_rx_seen;
    uint8_t snk_quiet; /* ticks without a packet */
    uint8_t snk_idle;  /* the peer still counts this stream as started, the next packet brings it back */
    uint8_t snk_timed; /* a packet of this run set snk_clk */
    uint32_t snk_clk;  /* native bluetooth clock at the last packet */
    uint16_t max_snk_gap_ms;
    uint16_t snk_delay_val;
    uint16_t snk_seq;

    uint8_t src_xq_fail_valid;
    uint8_t src_q_max;   /* the most packets queued for the headset since its stream started */
    uint8_t src_probing;
    uint8_t src_probe_fallback;
    uint8_t src_remote_seid;
    uint8_t src_connect_pending;
    uint8_t src_bp;
    uint8_t src_auto;     /* the open stream was picked by auto */
    uint8_t src_next_bp;
    uint8_t src_next_xq;
    uint8_t src_good_ticks; /* spotless ticks in a row */
    int8_t src_rssi;      /* last br/edr rssi delta from golden range */
    wiced_bt_device_address_t snk_peer_bda;
    wiced_bt_device_address_t src_peer_bda;
    wiced_bt_device_address_t src_xq_fail_bda; /* auto does not offer it xq again */
    wiced_bt_a2d_sbc_cie_t src_sbc_cfg;
    wiced_bt_a2d_sbc_cie_t src_next_cfg;
    wiced_bt_avdt_sep_info_t disc_seps[SP1_MAX_DISCOVER_SEPS];
    sp1_peer_sep_t peer_seps[SP1_MAX_DISCOVER_SEPS];
    wiced_bt_avdt_cfg_t peer_cap;

    uint8_t avrc_accept[2];
    uint8_t avrc_snk_up;       /* the phone is connected, the handle alone may only be listening */
    uint8_t avrc_snk_gen;      /* another one for every phone channel, never zero, a new one may reuse the handle */
    uint8_t avrc_src_up;
    uint8_t avrc_label;
    uint8_t vol_label;
    uint8_t vol_sent;          /* level of the volume command on its way */
    uint8_t vol_late;          /* level of the command before, one the headset may still report */
    uint8_t vol_tag;           /* names that command to the host */
    uint8_t vol_next;          /* the latest level that waits for its answer */
    uint8_t vol_next_tag;
    uint8_t notif_pending;     /* the headset holds our request for its volume */
    uint8_t notif_label;
    uint8_t phone_notif;       /* channel of a phone that waits for ours */
    uint8_t phone_notif_label;
    uint8_t phone_asks;        /* its first request came before the host told a level */
    uint8_t phone_told;        /* what the slider of the phone shows */
    sp1_role_t roles[LINK_COUNT];

    uint8_t scan_paused_for_dual;
    uint8_t phone_open;
    uint8_t user_disc_req;

    wiced_bt_device_address_t ble_peer_bda;
    uint8_t ble_write_inflight;
    uint8_t ble_write_cooldown;
    uint8_t ble_param_ticks;
    uint8_t ble_dial_type;
    uint8_t ble_dial_tries;
    uint8_t ble_dial_why;  /* what to say when nobody else names a reason */
    uint8_t ble_seen_next;
    uint8_t ble_range_count;
    uint8_t ble_range_next;
    sp1_ble_seen_t ble_seen[SP1_BLE_SEEN];
    sp1_ble_range_t ble_ranges[SP1_BLE_WATCHED];
    wiced_timer_t ble_write_timer; /* no write without a link, so a connect runs on it too */
    wiced_timer_t disc_timer;
    wiced_timer_t phone_timer;
    wiced_timer_t inq_timer;
    wiced_timer_t role_timer;
    wiced_timer_t vol_timer;
    wiced_timer_t ask_timer;
    wiced_timer_t src_timer;
    wiced_timer_t snk_timer;
    wiced_timer_t xq_timer;

    sp1_bond_entry_t bonds[BTV2_MAX_BONDS];

    wiced_transport_buffer_pool_t *tx_pool;
    wiced_transport_buffer_pool_t *ctl_pool;
    uint8_t tx_tail;
    uint8_t tx_draining;
    uint8_t tx_kick;
    uint8_t tx_copying;
    uint8_t tx_xoff;
    uint8_t tx_discontinuity;

    uint32_t rx_pkts;
    uint32_t tx_sent;
    uint32_t tx_drops;
    uint32_t tx_xoff_hits;
    uint32_t ble_writes_sent;
    uint32_t cap_probes;

    sp1_tx_slot_t tx_ring[BTV2_TX_POOL_SLOTS];
} sp1_mid_state_t;

extern const wiced_bt_cfg_settings_t sp1_mid_cfg_settings;
extern const wiced_bt_cfg_buf_pool_t sp1_mid_cfg_buf_pools[WICED_BT_CFG_NUM_BUF_POOLS];
extern const wiced_bt_audio_config_buffer_t sp1_mid_audio_buf_config;
extern const uint8_t sp1_mid_sdp_db[];
extern const uint16_t sp1_mid_sdp_db_size;

static sp1_mid_state_t g_mid;

static inline uint32_t sp1_irq_save(void)
{
    uint32_t primask = 0U;

#if defined(__arm__)
    __asm__ volatile("mrs %0, primask\ncpsid i" : "=r"(primask) :: "memory");
#endif
    return primask;
}

static inline void sp1_irq_restore(uint32_t primask)
{
#if defined(__arm__)
    __asm__ volatile("msr primask, %0" :: "r"(primask) : "memory");
#else
    (void)primask;
#endif
}

static int bda_is_zero(const uint8_t bda[6])
{
    return (bda[0] | bda[1] | bda[2] | bda[3] | bda[4] | bda[5]) == 0;
}

static int bda_same(const uint8_t *a, const uint8_t *b)
{
    return memcmp(a, b, 6U) == 0;
}

static void bda_copy(uint8_t *to, const uint8_t *from)
{
    memcpy(to, from, 6U);
}

static void emit_evt(uint16_t opcode, const uint8_t *payload, uint16_t len)
{
    uint8_t *dst;
    uint32_t key;

    if (g_mid.ctl_pool == NULL || len > SP1_CTL_POOL_SIZE) {
        return;
    }
    dst = (uint8_t *)wiced_transport_allocate_buffer(g_mid.ctl_pool);
    if (dst != NULL) {
        if (len > 0U && payload != NULL) {
            memcpy(dst, payload, len);
        }
        /* wiced_trans_send frees dst on failure */
        if (wiced_transport_send_buffer(opcode, dst, len) == WICED_SUCCESS) {
            return;
        }
    }
    key = sp1_irq_save();
    g_mid.tx_drops++;
    sp1_irq_restore(key);
}

static void emit_status(uint16_t opcode, uint8_t status)
{
    emit_evt(opcode, &status, 1U);
}

/* the byte is a reason, a codec or a volume */
static void emit_handle_byte(uint16_t opcode, uint16_t handle, uint8_t val)
{
    uint8_t buf[3];

    btv2_wr_le16(&buf[0], handle);
    buf[2] = val;
    emit_evt(opcode, buf, (uint16_t)sizeof(buf));
}

static void emit_audio_connected(const uint8_t bda[6], uint16_t handle,
                                 uint8_t status, uint8_t codec)
{
    uint8_t buf[BTV2_EVT_AUDIO_CONN_LEN];

    bda_copy(&buf[0], bda);
    btv2_wr_le16(&buf[6], handle);
    buf[8] = status;
    buf[9] = codec;
    emit_evt(SP1_EVT_AUDIO_CONNECTED, buf, (uint16_t)sizeof(buf));
}

static void emit_avrc_connected(uint16_t opcode, const uint8_t bda[6],
                                uint8_t status, uint16_t handle)
{
    uint8_t buf[BTV2_EVT_AVRC_TG_CONN_LEN];

    if (bda != NULL) {
        bda_copy(&buf[0], bda);
    } else {
        memset(&buf[0], 0, 6U);
    }
    buf[6] = status;
    btv2_wr_le16(&buf[7], handle);
    buf[9] = g_mid.avrc_snk_gen;
    emit_evt(opcode, buf, (opcode == SP1_EVT_AVRC_TG_CONNECTED) ? BTV2_EVT_AVRC_TG_CONN_LEN
                                                                 : BTV2_EVT_AVRC_CONN_LEN);
}

static void emit_version(void)
{
    uint8_t buf[BTV2_EVT_VERSION_LEN];

    memset(buf, 0, sizeof(buf));
    buf[0] = BTV2_VERSION;
    buf[1] = 2U;
    buf[2] = 0U;
    buf[3] = BTV2_MAX_PATCHES;
    buf[4] = BTV2_TOTAL_PATCHES;
    btv2_wr_le16(&buf[5], BTV2_MAX_PAYLOAD);
    buf[7] = 0x03U; /* bit0: sbc-xq, bit1: delay reporting */
    /* one bit for every opcode group: 0, 5, 7, 0x11, 0x14 and 0xff */
    buf[11] = 0xA1U;
    buf[13] = 0x12U;
    buf[42] = 0x80U;
#if SP1_ENABLE_BLE_CENTRAL
    buf[7] |= 0x04U;  /* bit2: ble central */
    buf[11] |= 0x04U; /* group 2 */
#endif
    emit_evt(SP1_EVT_MISC_VERSION, buf, (uint16_t)sizeof(buf));
}

static uint8_t *link_bda(uint8_t link)
{
    return (link == LINK_SRC) ? g_mid.src_peer_bda : g_mid.snk_peer_bda;
}

/* an empty slot is nobody, not the address of all zeros */
static int is_peer(uint8_t link, const uint8_t *bda)
{
    return !bda_is_zero(link_bda(link)) && bda_same(bda, link_bda(link));
}

/* ignore auto-reconnect from the old bonded phone while a pairing window is open */
static int is_old_phone(const uint8_t *bda)
{
    return bda != NULL && g_mid.user_disc_req &&
           g_mid.bonds[BTV2_BOND_SLOT_PHONE].valid &&
           bda_same(bda, g_mid.bonds[BTV2_BOND_SLOT_PHONE].bda);
}

static uint8_t link_role(uint8_t link)
{
    uint8_t role = HCI_ROLE_UNKNOWN;

    if (bda_is_zero(link_bda(link)) ||
        wiced_bt_dev_get_role(link_bda(link), &role, BT_TRANSPORT_BR_EDR) != WICED_BT_SUCCESS) {
        return BTV2_ROLE_NONE;
    }
    return (role == HCI_ROLE_CENTRAL) ? BTV2_ROLE_CENTRAL :
           (role == HCI_ROLE_PERIPHERAL) ? BTV2_ROLE_PERIPHERAL : BTV2_ROLE_NONE;
}

static void emit_stats(void)
{
    uint8_t buf[BTV2_EVT_STATS_LEN];
    uint32_t key;
    uint32_t rx_pkts;
    uint32_t tx_sent;
    uint32_t tx_drops;
    uint32_t tx_xoff_hits;
    uint8_t tx_xoff;
    uint8_t i;

    key = sp1_irq_save();
    rx_pkts = g_mid.rx_pkts;
    tx_sent = g_mid.tx_sent;
    tx_drops = g_mid.tx_drops;
    tx_xoff_hits = g_mid.tx_xoff_hits;
    tx_xoff = g_mid.tx_xoff;
    sp1_irq_restore(key);

    memset(buf, 0, sizeof(buf));
    btv2_wr_le32(&buf[0], rx_pkts);
    btv2_wr_le32(&buf[4], tx_sent);
    btv2_wr_le32(&buf[8], tx_drops);
    btv2_wr_le32(&buf[12], tx_xoff_hits);
    for (i = 0U; i < LINK_COUNT; i++) {
        buf[BTV2_STATS_ROLES + 2U * i] = link_role(i);
        buf[BTV2_STATS_ROLES + 2U * i + 1U] = g_mid.roles[i].result;
    }
    btv2_wr_le16(&buf[BTV2_STATS_SNK_GAP], g_mid.max_snk_gap_ms);
    btv2_wr_le32(&buf[24], g_mid.ble_writes_sent);
    btv2_wr_le32(&buf[28], g_mid.cap_probes);
    buf[32] = g_mid.active_snk_codec;
    buf[33] = g_mid.active_snk_rate;
    buf[34] = (uint8_t)(g_mid.src_streaming | (g_mid.src_using_xq << 1) |
                        (g_mid.snk_streaming << 2) | (tx_xoff << 3) |
                        ((g_mid.src_q_last >= SP1_SRC_Q_LOW) ? SP1_STATS_Q_LOW : 0U) |
                        ((g_mid.src_q_last >= SP1_SRC_Q_HIGH) ? SP1_STATS_Q_HIGH : 0U) |
                        ((g_mid.src_q_max >= SP1_SRC_Q_PEAK) ? SP1_STATS_Q_PEAK : 0U));
    buf[35] = g_mid.src_bp;
    emit_evt(SP1_EVT_STATS, buf, (uint16_t)sizeof(buf));
}

static void emit_peer_cap(uint8_t err_code, uint8_t seid, const wiced_bt_avdt_cfg_t *p_cfg,
                          uint8_t used_fallback)
{
    uint8_t buf[BTV2_EVT_PEER_CAP_LEN];
    uint8_t true_len = 0U;
    uint8_t raw_len = 0U;
    uint8_t truncated = 0U;

    memset(buf, 0, sizeof(buf));
    buf[0] = err_code;
    buf[1] = seid;
    if (p_cfg != NULL) {
        btv2_wr_le16(&buf[2], p_cfg->psc_mask);
        buf[4] = p_cfg->num_codec;
        if (p_cfg->num_codec > 0U) {
            uint16_t tlen = (uint16_t)p_cfg->codec_info[0] + 1U;
            true_len = (tlen > 255U) ? 255U : (uint8_t)tlen;
            if (tlen > AVDT_CODEC_SIZE) {
                raw_len = AVDT_CODEC_SIZE;
                truncated = 1U;
            } else {
                raw_len = (uint8_t)tlen;
            }
            memcpy(&buf[9], p_cfg->codec_info, raw_len);
        }
    }
    buf[5] = used_fallback;
    buf[6] = true_len;
    buf[7] = truncated;
    buf[8] = raw_len;
    emit_evt(SP1_EVT_PEER_CODEC_CAP, buf, (uint16_t)sizeof(buf));
}

/* with irqs off */
static void tx_lost(void)
{
    g_mid.tx_drops++;
    g_mid.tx_discontinuity = 1U;
}

/* with irqs off */
static void tx_pop(void)
{
    g_mid.tx_ring[g_mid.tx_head].len = 0U;
    g_mid.tx_head = (uint8_t)((g_mid.tx_head + 1U) % BTV2_TX_POOL_SLOTS);
    g_mid.tx_count--;
}

static void drain_tx_ring(void)
{
    uint32_t key;

    if (g_mid.tx_pool == NULL) {
        return;
    }
    key = sp1_irq_save();
    if (g_mid.tx_draining) {
        g_mid.tx_kick = 1U;
        sp1_irq_restore(key);
        return;
    }
    g_mid.tx_draining = 1U;

    for (;;) {
        g_mid.tx_kick = 0U;
        while (!g_mid.tx_xoff && g_mid.tx_count > 0U && g_mid.tx_inflight < BTV2_TX_POOL_SLOTS) {
            sp1_tx_slot_t *slot;
            uint8_t *dst;
            uint16_t len;

            sp1_irq_restore(key);
            dst = NULL;
            if (wiced_transport_get_buffer_count(g_mid.tx_pool) != 0U) {
                dst = (uint8_t *)wiced_transport_allocate_buffer(g_mid.tx_pool);
            }
            key = sp1_irq_save();
            if (dst == NULL) {
                break;
            }
            if (g_mid.tx_xoff || g_mid.tx_count == 0U || g_mid.tx_inflight >= BTV2_TX_POOL_SLOTS) {
                sp1_irq_restore(key);
                wiced_transport_free_buffer(dst);
                key = sp1_irq_save();
                break;
            }
            slot = &g_mid.tx_ring[g_mid.tx_head];
            len = slot->len;
            if (len < BTV2_HDR_LEN || len > BTV2_MAX_FRAME_LEN) {
                tx_pop();
                tx_lost();
                sp1_irq_restore(key);
                wiced_transport_free_buffer(dst);
                key = sp1_irq_save();
                continue;
            }
            /* hold tx_copying so memcpy runs with irqs enabled without drop-oldest clobbering tx_head */
            g_mid.tx_copying = 1U;
            sp1_irq_restore(key);

            memcpy(dst, slot->data, len);

            key = sp1_irq_save();
            g_mid.tx_copying = 0U;
            tx_pop();
            g_mid.tx_inflight++;
            sp1_irq_restore(key);

            if (wiced_transport_send_buffer(SP1_EVT_AUDIO_DATA, dst, len) != WICED_SUCCESS) {
                /* wiced_trans_send frees dst on failure */
                key = sp1_irq_save();
                if (g_mid.tx_inflight > 0U) {
                    g_mid.tx_inflight--;
                }
                tx_lost();
                break;
            }
            key = sp1_irq_save();
            g_mid.tx_sent++;
        }
        if (!g_mid.tx_kick || g_mid.tx_xoff || g_mid.tx_count == 0U ||
            g_mid.tx_inflight >= BTV2_TX_POOL_SLOTS) {
            g_mid.tx_kick = 0U;
            g_mid.tx_draining = 0U;
            sp1_irq_restore(key);
            return;
        }
    }
}

static void on_tx_complete(wiced_transport_buffer_pool_t *p_pool)
{
    if (p_pool == g_mid.tx_pool) {
        uint32_t key = sp1_irq_save();
        if (g_mid.tx_inflight > 0U) {
            g_mid.tx_inflight--;
        }
        sp1_irq_restore(key);
        drain_tx_ring();
    }
}

static void snk_wake(void);

/* how long the air went without a packet, whatever becomes of this one */
static void snk_note_gap(void)
{
    uint32_t now;
    uint32_t gap;

    if (!g_mid.snk_streaming) {
        return;
    }
    now = hiddcfa_currentNativeBtClk();
    if (g_mid.snk_timed) {
        gap = ((now - g_mid.snk_clk) & SP1_BT_CLK_MASK) * 5U / 16U;
        if (gap > g_mid.max_snk_gap_ms) {
            g_mid.max_snk_gap_ms = (uint16_t)((gap > 0xFFFFU) ? 0xFFFFU : gap);
        }
    }
    g_mid.snk_clk = now;
    g_mid.snk_timed = 1U;
}

static void snk_clear_gap(void)
{
    g_mid.snk_timed = 0U;
    g_mid.max_snk_gap_ms = 0U;
}

static void on_snk_data(uint8_t handle, BT_HDR *p_pkt, uint32_t time_stamp, uint8_t m_pt)
{
    uint16_t pay_len;
    uint8_t flags = 0U;
    uint8_t *hdr;
    sp1_tx_slot_t *slot;
    const uint8_t *src;
    uint32_t key;
    uint16_t crc;
    uint8_t codec;
    uint8_t rate;
    uint16_t seq;
    uint8_t need_start;
    uint8_t disc;

    if (p_pkt == NULL) {
        return;
    }
    if (g_mid.tx_pool == NULL || handle != g_mid.active_snk_handle ||
        g_mid.active_snk_codec == 0U || g_mid.active_snk_rate == 0U) {
        wiced_bt_free_buffer(p_pkt);
        return;
    }

    g_mid.snk_rx_seen = 1U;
    if (g_mid.snk_idle) {
        snk_wake();
    }
    snk_note_gap();

    pay_len = p_pkt->len;
    if (pay_len > BTV2_MAX_PAYLOAD) {
        key = sp1_irq_save();
        tx_lost();
        sp1_irq_restore(key);
        wiced_bt_free_buffer(p_pkt);
        return;
    }

    codec = g_mid.active_snk_codec;
    rate = g_mid.active_snk_rate;
    src = (const uint8_t *)(p_pkt + 1) + p_pkt->offset;
    key = sp1_irq_save();
    if (g_mid.tx_count == BTV2_TX_POOL_SLOTS) {
        if (g_mid.tx_copying) {
            /* drain is copying tx_head with irqs enabled, drop incoming instead */
            tx_lost();
            sp1_irq_restore(key);
            wiced_bt_free_buffer(p_pkt);
            return;
        }
        /* drop oldest queued frame and flag discontinuity */
        tx_pop();
        g_mid.tx_drops++;
        flags |= BTV2_FLAG_DISCONTINUITY;
    }
    need_start = g_mid.snk_need_start;
    disc = g_mid.tx_discontinuity;
    g_mid.snk_need_start = 0U;
    g_mid.tx_discontinuity = 0U;
    seq = g_mid.snk_seq++;
    slot = &g_mid.tx_ring[g_mid.tx_tail];
    hdr = slot->data;
    sp1_irq_restore(key);

    if (need_start) {
        flags |= BTV2_FLAG_START;
    }
    if ((m_pt & 0x80U) != 0U) {
        flags |= BTV2_FLAG_END;
    }
    if (disc) {
        flags |= BTV2_FLAG_DISCONTINUITY;
    }

    btv2_wr_le16(&hdr[BTV2_OFF_SEQ16], seq);
    btv2_wr_le32(&hdr[BTV2_OFF_TS32], time_stamp);
    btv2_wr_le16(&hdr[BTV2_OFF_LEN], pay_len);
    hdr[BTV2_OFF_VERSION] = BTV2_VERSION;
    hdr[BTV2_OFF_CODEC] = codec;
    hdr[BTV2_OFF_RATE_ID] = rate;
    hdr[BTV2_OFF_FLAGS] = flags;
    hdr[BTV2_OFF_CRC16] = 0U;
    hdr[BTV2_OFF_CRC16 + 1U] = 0U;
    crc = btv2_crc16_update(btv2_crc16_update(BTV2_CRC16_INIT, hdr, BTV2_HDR_LEN), src, pay_len) ^ BTV2_CRC16_XOROUT;
    btv2_wr_le16(&hdr[BTV2_OFF_CRC16], crc);
    if (pay_len > 0U) {
        memcpy(slot->data + BTV2_HDR_LEN, src, pay_len);
    }
    slot->len = (uint16_t)(BTV2_HDR_LEN + pay_len);

    key = sp1_irq_save();
    g_mid.tx_tail = (uint8_t)((g_mid.tx_tail + 1U) % BTV2_TX_POOL_SLOTS);
    g_mid.tx_count++;
    g_mid.rx_pkts++;
    sp1_irq_restore(key);

    wiced_bt_free_buffer(p_pkt);
    drain_tx_ring();
}

/* a link policy without the switch bit makes the link manager turn down every role change, ours included
 * so the bit always stays set, and a peer that refuses simply keeps its own piconet
 * a phone that sends nothing may sniff, but not before its role is settled, the headset never does
 */
static void set_policy(uint8_t link)
{
    uint16_t policy = HCI_ENABLE_ROLE_SWITCH;

    if (g_mid.roles[link].step != ROLE_IDLE) {
        return;
    }
    if (link == LINK_SNK && !g_mid.snk_streaming) {
        policy |= HCI_ENABLE_SNIFF_MODE;
    }
    (void)wiced_bt_dev_set_link_policy(link_bda(link), &policy);
}

static void want_role(uint8_t link)
{
    g_mid.roles[link].step = ROLE_WANTED;
    g_mid.roles[link].tries = 0U;
    g_mid.roles[link].again = 0U;
}

/* a peer that does not allow the change never will on this link, asking again only disturbs the streams */
static int role_refused(uint8_t link)
{
    return g_mid.roles[link].result == HCI_ERR_ROLE_CHANGE_NOT_ALLOWED;
}

/* what one peer refused says nothing about the next */
static void set_peer(uint8_t link, const uint8_t bda[6])
{
    if (!bda_same(link_bda(link), bda)) {
        g_mid.roles[link].result = BTV2_SWITCH_OK;
        bda_copy(link_bda(link), bda);
    }
}

static void settle_role(uint8_t link, uint8_t result)
{
    g_mid.roles[link].result = result;
    /* without an answer the stack may still hold its slot, then the second go runs out of tries and ends there */
    if (result != BTV2_SWITCH_OK && !role_refused(link) && g_mid.roles[link].again) {
        want_role(link);
        return;
    }
    g_mid.roles[link].step = ROLE_IDLE;
    g_mid.roles[link].again = 0U;
    set_policy(link);
}

/* the stack still holds its only switch slot in here, the timer goes on from this */
static void on_role_switch(void *p_data)
{
    const wiced_bt_dev_switch_role_result_t *res = (const wiced_bt_dev_switch_role_result_t *)p_data;
    uint8_t i;

    if (res == NULL) {
        return;
    }
    for (i = 0U; i < LINK_COUNT; i++) {
        /* an answer for a link that timed out or went away must not settle the one asked after it */
        if (g_mid.roles[i].step == ROLE_ASKED && bda_same(res->bd_addr, link_bda(i))) {
            g_mid.roles[i].step = ROLE_ANSWERED;
            g_mid.roles[i].result = res->status;
            wiced_start_timer(&g_mid.role_timer, SP1_ROLE_AGAIN_MS);
        }
    }
}

/* both links under one clock need no scatternet, the stack switches one at a time
 * the one link past wanted owns the timer
 */
static void run_roles(void)
{
    uint8_t i;

    for (i = 0U; i < LINK_COUNT; i++) {
        if (g_mid.roles[i].step > ROLE_WANTED) {
            return;
        }
    }
    wiced_stop_timer(&g_mid.role_timer);
    for (i = 0U; i < LINK_COUNT; i++) {
        uint16_t policy = HCI_ENABLE_ROLE_SWITCH;

        if (g_mid.roles[i].step != ROLE_WANTED) {
            continue;
        }
        if (link_role(i) == BTV2_ROLE_CENTRAL) {
            settle_role(i, BTV2_SWITCH_OK);
            continue;
        }
        (void)wiced_bt_dev_set_link_policy(link_bda(i), &policy);
        g_mid.roles[i].step = ROLE_POLICY;
        wiced_start_timer(&g_mid.role_timer, SP1_ROLE_SETTLE_MS);
        return;
    }
}

/* the policy is in place, so the switch itself may go out */
static void ask_role(uint8_t link)
{
    wiced_result_t rc;

    if (link_role(link) == BTV2_ROLE_CENTRAL) {
        settle_role(link, BTV2_SWITCH_OK);
        return;
    }
    rc = wiced_bt_dev_switch_role(link_bda(link), HCI_ROLE_CENTRAL, on_role_switch);
    if (rc == WICED_BT_PENDING) {
        g_mid.roles[link].step = ROLE_ASKED;
        wiced_start_timer(&g_mid.role_timer, SP1_ROLE_WAIT_MS);
    } else if (rc == WICED_BT_BUSY && ++g_mid.roles[link].tries < SP1_ROLE_TRIES) {
        wiced_start_timer(&g_mid.role_timer, SP1_ROLE_AGAIN_MS);
    } else {
        settle_role(link, (uint8_t)rc);
    }
}

static void on_role_timer(uint32_t param)
{
    uint8_t i;

    (void)param;
    for (i = 0U; i < LINK_COUNT; i++) {
        if (g_mid.roles[i].step == ROLE_POLICY) {
            ask_role(i);
        } else if (g_mid.roles[i].step == ROLE_ASKED) {
            settle_role(i, BTV2_SWITCH_SILENT);
        } else if (g_mid.roles[i].step == ROLE_ANSWERED) {
            settle_role(i, g_mid.roles[i].result);
        }
    }
    run_roles();
}

/* each link asks for its priority in the direction its audio goes */
static void set_priority(uint8_t link, uint8_t priority)
{
    (void)wiced_bt_l2cap_set_acl_priority_ext(link_bda(link), priority,
                                              (link == LINK_SRC) ? L2CAP_DIRECTION_DATA_SOURCE
                                                                 : L2CAP_DIRECTION_DATA_SINK);
}

static void link_active(uint8_t link)
{
    wiced_bt_dev_cancel_sniff_mode(link_bda(link));
    set_priority(link, L2CAP_PRIORITY_HIGH);
}

static void link_idle(uint8_t link)
{
    set_priority(link, L2CAP_PRIORITY_NORMAL);
}

static void link_open(uint8_t link)
{
    if (link == LINK_SRC) {
        link_active(link);
    } else {
        link_idle(link);
    }
    if (role_refused(link)) {
        set_policy(link);
    } else if (g_mid.roles[link].step == ROLE_IDLE) {
        want_role(link);
        run_roles();
    }
}

/* a switch on its way is left alone and only gets its second go when it fails */
static void retry_role(uint8_t link)
{
    if (g_mid.roles[link].step != ROLE_IDLE) {
        g_mid.roles[link].again = 1U;
    } else if (!role_refused(link) && link_role(link) == BTV2_ROLE_PERIPHERAL) {
        want_role(link);
        run_roles();
    }
}

/* the other link does not wait for the timer of one that is gone */
static void link_lost(uint8_t link)
{
    link_idle(link);
    memset(&g_mid.roles[link], 0, sizeof(g_mid.roles[link]));
    run_roles();
}

static void set_visible(uint8_t mode)
{
    wiced_bt_dev_set_discoverability(mode, BTM_DEFAULT_DISC_WINDOW, BTM_DEFAULT_DISC_INTERVAL);
}

static void set_pageable(uint8_t mode)
{
    wiced_bt_dev_set_connectability(mode, BTM_DEFAULT_CONN_WINDOW, BTM_DEFAULT_CONN_INTERVAL);
}

/* the request outlives the wait for the headset, and somebody who asked for it gets both scans next to two streams */
static void open_disc(void)
{
    if (g_mid.user_disc_req && g_mid.phone_open) {
        set_pageable(BTM_CONNECTABLE);
        set_visible(BTM_GENERAL_DISCOVERABLE);
    }
}

static void end_inquiry(void);

static void stop_inquiry(void)
{
    wiced_start_timer(&g_mid.inq_timer, SP1_INQ_STOP_MS);
    if (wiced_bt_cancel_inquiry() != WICED_BT_SUCCESS) {
        end_inquiry();
    }
}

static void update_scan_policy(void)
{
    if (g_mid.src_streaming && g_mid.snk_streaming) {
        if (!g_mid.scan_paused_for_dual) {
            if (g_mid.inq_active) {
                stop_inquiry();
            }
            if (!g_mid.user_disc_req) {
                set_visible(BTM_NON_DISCOVERABLE);
                set_pageable(BTM_NON_CONNECTABLE);
            }
            g_mid.scan_paused_for_dual = 1U;
        }
    } else if (g_mid.scan_paused_for_dual) {
        g_mid.scan_paused_for_dual = 0U;
        if (g_mid.phone_open) {
            set_pageable(BTM_CONNECTABLE);
        }
        open_disc();
    }
}

static void snk_halt(void)
{
    g_mid.snk_streaming = 0U;
    g_mid.snk_idle = 0U;
    snk_clear_gap();
    wiced_stop_timer(&g_mid.snk_timer);
    link_idle(LINK_SNK);
    set_policy(LINK_SNK);
    update_scan_policy();
}

static void src_step_down(void);

static void snk_run(void)
{
    g_mid.snk_streaming = 1U;
    g_mid.snk_idle = 0U;
    g_mid.snk_need_start = 1U;
    g_mid.snk_rx_seen = 0U;
    g_mid.snk_quiet = 0U;
    snk_clear_gap();
    wiced_start_timer(&g_mid.snk_timer, SP1_SNK_TICK_MS);
    /* only the headset stays high, the phone has a deep buffer behind it
     * the sdk raises a stream it opens without telling l2cap, which may then drop a lone normal as no change
     */
    link_active(LINK_SNK);
    link_idle(LINK_SNK);
    set_policy(LINK_SNK);
    update_scan_policy();
    src_step_down();
}

static void snk_wake(void)
{
    snk_run();
    emit_handle_byte(SP1_EVT_AUDIO_STARTED, g_mid.active_snk_handle, g_mid.active_snk_codec);
}

static void on_snk_timer(uint32_t param)
{
    (void)param;
    g_mid.snk_quiet = g_mid.snk_rx_seen ? 0U : (uint8_t)(g_mid.snk_quiet + 1U);
    g_mid.snk_rx_seen = 0U;
    if (g_mid.snk_streaming && g_mid.snk_quiet >= SP1_SNK_IDLE_TICKS) {
        snk_halt();
        g_mid.snk_idle = 1U;
        emit_handle_byte(SP1_EVT_AUDIO_STOPPED, g_mid.active_snk_handle, 0U);
    } else if (g_mid.snk_streaming) {
        /* a headset that was busy with a request when the phone started */
        src_step_down();
    }
}

static void close_disc(void)
{
    g_mid.user_disc_req = 0U;
    wiced_stop_timer(&g_mid.disc_timer);
    set_visible(BTM_NON_DISCOVERABLE);
    if (g_mid.scan_paused_for_dual) {
        set_pageable(BTM_NON_CONNECTABLE);
    }
}

/* page scan stays off until the headset link is up or given up, a phone that reconnects first
 * would own the piconet and starve the page to the headset
 */
static void open_to_phone(void)
{
    if (g_mid.phone_open) {
        return;
    }
    g_mid.phone_open = 1U;
    wiced_stop_timer(&g_mid.phone_timer);
    if (!g_mid.scan_paused_for_dual) {
        set_pageable(BTM_CONNECTABLE);
    }
    open_disc();
}

static void on_phone_timer(uint32_t param)
{
    (void)param;
    open_to_phone();
}

static void src_failed(uint16_t opcode, uint8_t status, uint8_t stage)
{
    uint8_t buf[2] = { status, stage };

    emit_evt(opcode, buf, (opcode == SP1_EVT_AUDIO_FAILED) ? 2U : 1U);
    update_scan_policy();
    open_to_phone();
}

static int src_negotiating(void)
{
    return g_mid.src_connecting || g_mid.src_discovering || g_mid.src_probing || g_mid.src_open_pending;
}

static void src_stop_negotiating(void)
{
    g_mid.src_connecting = 0U;
    g_mid.src_discovering = 0U;
    g_mid.src_probing = 0U;
    g_mid.src_open_pending = 0U;
}

/* an answer only names the handle, and the next stream gets the same one
 * so a handle never has two starts or two closes on their way, and one that outlived its stream
 * holds back the next until its answer came or the stack must have given up on it
 */
static void src_owe(uint8_t start, uint8_t close)
{
    if (start || close) {
        g_mid.src_start_owed |= start;
        g_mid.src_close_owed |= close;
        wiced_start_timer(&g_mid.src_timer, SP1_OWED_MS);
    }
}

/* requests of a stream that is gone, their answers may still come */
static void src_drop_requests(void)
{
    src_owe(g_mid.src_starting > START_QUEUED, g_mid.src_closing);
    g_mid.src_starting = START_NONE;
    g_mid.src_closing = 0U;
    g_mid.src_switch = SWITCH_NONE;
    g_mid.src_resume = 0U;
}

/* the stack may leave the address out */
static int src_other_peer(const uint8_t *bda)
{
    return bda != NULL && !bda_is_zero(bda) && !bda_same(bda, g_mid.src_peer_bda);
}

static int bda_matches_xq_fail(const uint8_t bda[6])
{
    return g_mid.src_xq_fail_valid && bda_same(g_mid.src_xq_fail_bda, bda);
}

static void src_start(void)
{
    uint8_t h = g_mid.src_handle;
    uint16_t rc;

    g_mid.src_starting = START_ASKED;
    rc = wiced_bt_avdt_start_req(&h, 1U);
    if (rc != AVDT_SUCCESS) {
        g_mid.src_starting = START_NONE;
        src_failed(SP1_EVT_AUDIO_FAILED, (uint8_t)rc, 5U);
    }
}

/* an older stream that still waits for the answer to its start goes first */
static void src_ask_start(void)
{
    if (g_mid.src_start_owed) {
        g_mid.src_starting = START_QUEUED;
    } else {
        src_start();
    }
}

static uint16_t src_close(void)
{
    uint16_t rc;

    g_mid.src_closing = 1U;
    rc = wiced_bt_avdt_close_req(g_mid.src_handle);
    if (rc != AVDT_SUCCESS) {
        g_mid.src_closing = 0U;
    }
    return rc;
}

/* the media channel is up, whichever side opened it */
static void src_connected(const uint8_t bda[6], uint16_t lcid)
{
    src_drop_requests();
    set_peer(LINK_SRC, bda);
    g_mid.src_lcid = lcid;
    link_open(LINK_SRC);
    emit_audio_connected(bda, g_mid.src_lcid, 0U, BTV2_CODEC_SBC);
    emit_stats();
    open_to_phone();
}

#if SP1_ENABLE_BLE_CENTRAL
static int ble_needs_params(void)
{
    return g_mid.ble_conn_id != 0U && !bda_is_zero(g_mid.ble_peer_bda) &&
           g_mid.ble_param_ticks < SP1_BLE_PARAM_TICKS;
}
#endif

static void sync_xq_timer(void)
{
    int need = g_mid.src_streaming;

#if SP1_ENABLE_BLE_CENTRAL
    need |= ble_needs_params();
#endif
    if (need) {
        if (!wiced_is_timer_in_use(&g_mid.xq_timer)) {
            wiced_start_timer(&g_mid.xq_timer, SP1_XQ_TICK_MS);
        }
    } else {
        wiced_stop_timer(&g_mid.xq_timer);
    }
}

static void src_reset_adapt(void)
{
    g_mid.src_cong_win = 0U;
    g_mid.src_good_ticks = 0U;
    g_mid.src_rssi = 0;
}

static void src_encoder_off(void)
{
    if (g_mid.src_streaming) {
        wiced_audio_stop(g_mid.src_lcid);
        g_mid.src_streaming = 0U;
    }
    sync_xq_timer();
    g_mid.src_q_last = 0U;
    g_mid.src_q_max = 0U;
    src_reset_adapt();
}

static void src_encoder_on(void)
{
    /* is_master=0 (i2s slave): cs42l42 drives 3.072 mhz bclk / 48 khz lrclk */
    wiced_audio_use_sw_timing(0);
    link_active(LINK_SRC);
    wiced_audio_start(WICED_FALSE, AUDIO_ROUTE_I2S, g_mid.src_lcid, &g_mid.src_sbc_cfg);
    g_mid.src_streaming = 1U;
    src_reset_adapt();
    g_mid.src_q_last = 0U;
    g_mid.src_q_max = 0U;
    sync_xq_timer();
}

static void src_halt(void)
{
    src_encoder_off();
    link_idle(LINK_SRC);
}

static void on_disc_timer(uint32_t param)
{
    (void)param;
    close_disc();
}

#if SP1_ENABLE_BLE_CENTRAL
static void ble_dial_step(void);
#endif

static void on_ble_write_timer(uint32_t param)
{
    (void)param;
    g_mid.ble_write_cooldown = 0U;
#if SP1_ENABLE_BLE_CENTRAL
    ble_dial_step();
#endif
}

static void build_src_sbc_cfg(uint8_t use_xq, uint8_t bp, wiced_bt_a2d_sbc_cie_t *ie, uint8_t out[AVDT_CODEC_SIZE])
{
    memset(out, 0, AVDT_CODEC_SIZE);
    memset(ie, 0, sizeof(*ie));
    ie->samp_freq = A2D_SBC_IE_SAMP_FREQ_48;
    ie->ch_mode = use_xq ? A2D_SBC_IE_CH_MD_DUAL : A2D_SBC_IE_CH_MD_JOINT;
    ie->block_len = A2D_SBC_IE_BLOCKS_16;
    ie->num_subbands = A2D_SBC_IE_SUBBAND_8;
    ie->alloc_mthd = A2D_SBC_IE_ALLOC_MD_L;
    ie->min_bitpool = SP1_SBC_MIN_BITPOOL;
    ie->max_bitpool = bp;
    wiced_bt_a2d_bld_sbc_info(AVDT_MEDIA_AUDIO, ie, out);
}

static void open_selected_src(uint8_t seid, uint8_t use_xq, uint8_t bp)
{
    wiced_bt_avdt_cfg_t cfg;
    uint16_t rc;

    memset(&cfg, 0, sizeof(cfg));
    cfg.psc_mask = AVDT_PSC_TRANS;
    cfg.num_codec = 1U;
    build_src_sbc_cfg(use_xq, bp, &g_mid.src_sbc_cfg, cfg.codec_info);
    g_mid.src_remote_seid = seid;
    g_mid.src_using_xq = use_xq;
    src_reset_adapt();
    g_mid.src_bp = bp;
    g_mid.src_auto = (uint8_t)(g_mid.src_mode == SP1_SRC_MODE_AUTO);
    g_mid.src_tries = SP1_SWITCH_TRIES;
    g_mid.src_open_pending = 1U;
    rc = wiced_bt_avdt_open_req(g_mid.src_handle, g_mid.src_peer_bda, seid, &cfg);
    if (rc != AVDT_SUCCESS) {
        g_mid.src_open_pending = 0U;
        src_failed(SP1_EVT_AUDIO_FAILED, (uint8_t)rc, 3U);
    }
}

/* first endpoint that takes 48 khz sbc in this channel mode, zero when none does
 * an open stream cannot leave its endpoint, so it asks for that one alone, zero asks for any
 */
static uint8_t find_src_sep(uint8_t seid, uint8_t ch_mode, uint8_t bp_min, uint8_t bp_max, uint8_t *bp)
{
    uint8_t i;

    for (i = 0U; i < g_mid.src_sep_count; i++) {
        const sp1_peer_sep_t *ps = &g_mid.peer_seps[i];
        const wiced_bt_a2d_sbc_cie_t *ie = &ps->sbc_ie;

        if (!ps->is_sbc || ps->seid == SP1_FORBIDDEN_SEID || ps->err_code != 0U ||
            (seid != 0U && ps->seid != seid)) {
            continue;
        }
        if ((ie->samp_freq & A2D_SBC_IE_SAMP_FREQ_48) == 0U ||
            (ie->ch_mode & ch_mode) == 0U ||
            (ie->block_len & A2D_SBC_IE_BLOCKS_16) == 0U ||
            (ie->num_subbands & A2D_SBC_IE_SUBBAND_8) == 0U ||
            (ie->alloc_mthd & A2D_SBC_IE_ALLOC_MD_L) == 0U) {
            continue;
        }
        *bp = (ie->max_bitpool < bp_max) ? ie->max_bitpool : bp_max;
        if (*bp >= bp_min && *bp >= ie->min_bitpool) {
            return ps->seid;
        }
    }
    return 0U;
}

static void on_avdt_ctrl(uint8_t handle, wiced_bt_device_address_t bd_addr,
                         uint8_t event, wiced_bt_avdt_ctrl_t *p_data);

/* the host already counts this link as gone, one that does not close takes the whole connection down */
static void hang_up(uint8_t link)
{
    (void)wiced_bt_avdt_disconnect_req(link_bda(link), on_avdt_ctrl);
}

/* joint stereo shares the radio with a phone in three slot packets, js51 on request stays as it is */
static uint8_t js_bp_max(void)
{
    return (g_mid.src_mode == SP1_SRC_MODE_AUTO && g_mid.snk_streaming) ? SP1_SBC_DUAL_BP_MAX : SP1_SBC_JS_BP_MAX;
}

static uint8_t find_js_sep(uint8_t *bp)
{
    return find_src_sep(0U, A2D_SBC_IE_CH_MD_JOINT, 0U, js_bp_max(), bp);
}

/* the headset turned xq down, zero when the mode or the headset leaves no way out */
static int src_xq_refused(void)
{
    uint8_t bp;

    if (g_mid.src_mode == SP1_SRC_MODE_FORCE_XQ || !g_mid.src_using_xq) {
        return 0;
    }
    bda_copy(g_mid.src_xq_fail_bda, g_mid.src_peer_bda);
    g_mid.src_xq_fail_valid = 1U;
    return find_js_sep(&bp) != 0U;
}

/* on success its answer goes on from here
 * the category for the media transport is not one a reconfigure may name, so only the codec goes out
 */
static int src_reconfigure(void)
{
    wiced_bt_avdt_cfg_t cfg;

    memset(&cfg, 0, sizeof(cfg));
    cfg.num_codec = 1U;
    build_src_sbc_cfg(g_mid.src_next_xq, g_mid.src_next_bp, &g_mid.src_next_cfg, cfg.codec_info);
    g_mid.src_switch = SWITCH_ASKED;
    if (wiced_bt_avdt_reconfig_req(g_mid.src_handle, &cfg) != AVDT_SUCCESS) {
        g_mid.src_switch = SWITCH_NONE;
        return 0;
    }
    return 1;
}

/* whatever came of it, the stream is open and goes on with the codec it has now */
static void src_switched(void)
{
    uint8_t resume = g_mid.src_resume;

    g_mid.src_switch = SWITCH_NONE;
    g_mid.src_resume = 0U;
    if (resume) {
        src_ask_start();
    } else {
        update_scan_policy();
    }
}

/* closing the stream to open it with another codec makes some headsets drop the whole connection
 * so it stays open: suspend, reconfigure, start, zero when the stream stays as it is
 */
static int src_switch_codec(uint8_t use_xq, uint8_t bp_max, uint8_t resume)
{
    uint8_t h = g_mid.src_handle;
    uint8_t bp;

    if (g_mid.src_tries == 0U || g_mid.src_lcid == 0U || g_mid.src_closing || g_mid.src_switch != SWITCH_NONE ||
        find_src_sep(g_mid.src_remote_seid, use_xq ? A2D_SBC_IE_CH_MD_DUAL : A2D_SBC_IE_CH_MD_JOINT,
                     use_xq ? SP1_SBC_XQ_BP : 0U, bp_max, &bp) == 0U ||
        (use_xq == g_mid.src_using_xq && bp == g_mid.src_bp)) {
        return 0;
    }
    g_mid.src_next_xq = use_xq;
    g_mid.src_next_bp = bp;
    g_mid.src_tries--;
    if (!g_mid.src_streaming) {
        g_mid.src_resume = resume;
        return src_reconfigure();
    }
    src_encoder_off();
    g_mid.src_switch = SWITCH_SUSPENDING;
    g_mid.src_resume = 1U;
    if (wiced_bt_avdt_suspend_req(&h, 1U) != AVDT_SUCCESS) {
        g_mid.src_switch = SWITCH_NONE;
        g_mid.src_resume = 0U;
        /* every further try would cost another gap */
        g_mid.src_tries = 0U;
        src_encoder_on();
        return 0;
    }
    return 1;
}

/* 2-way bt locks js28 while the phone streams */
static void src_step_down(void)
{
    if (!g_mid.src_auto || g_mid.src_mode != SP1_SRC_MODE_AUTO ||
        !g_mid.snk_streaming || g_mid.src_starting != START_NONE) {
        return;
    }
    if (g_mid.src_using_xq || g_mid.src_bp > SP1_SBC_DUAL_BP_MAX) {
        (void)src_switch_codec(0U, SP1_SBC_DUAL_BP_MAX, 0U);
    }
}

static void on_src_rssi(void *p_data)
{
    const wiced_bt_dev_rssi_result_t *res = (const wiced_bt_dev_rssi_result_t *)p_data;

    if (res != NULL && res->status == WICED_BT_SUCCESS && res->hci_status == 0U &&
        bda_same(res->rem_bda, g_mid.src_peer_bda)) {
        g_mid.src_rssi = res->rssi;
    }
}

static uint8_t popcount8(uint8_t x)
{
    uint8_t n = 0U;

    while (x != 0U) {
        x &= (uint8_t)(x - 1U);
        n++;
    }
    return n;
}

/* periodic 500 ms tick: ble conn-param settle, l2cap queue watch, adaptive sbc ladder in auto */
static void on_xq_timer(uint32_t param)
{
    uint16_t queued;

    (void)param;
#if SP1_ENABLE_BLE_CENTRAL
    if (ble_needs_params() && ++g_mid.ble_param_ticks == SP1_BLE_PARAM_TICKS) {
        (void)wiced_bt_l2cap_update_ble_conn_params(
            g_mid.ble_peer_bda, SP1_BLE_MIN_INT, SP1_BLE_MAX_INT,
            SP1_BLE_LATENCY, SP1_BLE_TIMEOUT);
        sync_xq_timer();
    }
#endif
    if (!g_mid.src_streaming || g_mid.src_lcid == 0U) {
        if (!g_mid.src_streaming) {
            sync_xq_timer();
        }
        return;
    }
    queued = wiced_bt_l2cap_flush_channel(g_mid.src_lcid, L2CAP_FLUSH_CHANNELS_GET);
    g_mid.src_q_last = (uint8_t)((queued > 255U) ? 255U : queued);
    if (g_mid.src_q_last > g_mid.src_q_max) {
        g_mid.src_q_max = g_mid.src_q_last;
    }
    if (!g_mid.src_auto || g_mid.src_mode != SP1_SRC_MODE_AUTO) {
        return;
    }
    if (g_mid.snk_streaming) {
        g_mid.src_cong_win = 0U;
        g_mid.src_good_ticks = 0U;
        src_step_down();
        return;
    }
    (void)wiced_bt_dev_read_rssi(g_mid.src_peer_bda, BT_TRANSPORT_BR_EDR, on_src_rssi);
    {
        uint8_t bad = (uint8_t)(queued >= SP1_XQ_BACKLOG || g_mid.src_rssi <= SP1_RSSI_BAD);
        uint8_t good = (uint8_t)(queued < SP1_SRC_Q_LOW && g_mid.src_rssi >= SP1_RSSI_GOOD);

        g_mid.src_cong_win = (uint8_t)((g_mid.src_cong_win << 1) | bad);
        if (good) {
            if (g_mid.src_good_ticks < SP1_ADAPT_UP_TICKS) {
                g_mid.src_good_ticks++;
            }
        } else {
            g_mid.src_good_ticks = 0U;
        }
        if (g_mid.src_starting != START_NONE) {
            return;
        }
        if (popcount8(g_mid.src_cong_win) >= SP1_ADAPT_DOWN_HITS) {
            if (g_mid.src_using_xq) {
                (void)src_switch_codec(0U, SP1_SBC_JS_BP_MAX, 0U);
            } else if (g_mid.src_bp > SP1_SBC_JS_LOW_BP) {
                (void)src_switch_codec(0U, SP1_SBC_JS_LOW_BP, 0U);
            }
        } else if (g_mid.src_good_ticks >= SP1_ADAPT_UP_TICKS && !g_mid.src_using_xq) {
            if (g_mid.src_bp > SP1_SBC_JS_LOW_BP || !src_switch_codec(0U, SP1_SBC_JS_BP_MAX, 0U)) {
                if (!bda_matches_xq_fail(g_mid.src_peer_bda)) {
                    (void)src_switch_codec(1U, SP1_SBC_XQ_BP, 0U);
                }
            }
        }
    }
}

/* nothing older is owed any more, so what waited for that goes out now */
static void src_settled(void)
{
    if (!g_mid.src_start_owed && !g_mid.src_close_owed) {
        wiced_stop_timer(&g_mid.src_timer);
    }
    if (!g_mid.src_start_owed && g_mid.src_starting == START_QUEUED) {
        src_start();
    }
}

static void on_src_timer(uint32_t param)
{
    (void)param;
    g_mid.src_start_owed = 0U;
    g_mid.src_close_owed = 0U;
    src_settled();
}

static void select_and_open_peer_sep(void)
{
    uint8_t use_xq = (uint8_t)(g_mid.src_mode == SP1_SRC_MODE_FORCE_XQ ||
                               (g_mid.src_mode == SP1_SRC_MODE_AUTO && !g_mid.snk_streaming &&
                                !bda_matches_xq_fail(g_mid.src_peer_bda)));
    uint8_t bp;
    uint8_t seid = use_xq ? find_src_sep(0U, A2D_SBC_IE_CH_MD_DUAL, SP1_SBC_XQ_BP, SP1_SBC_XQ_BP, &bp) : 0U;

    if (seid == 0U && g_mid.src_mode != SP1_SRC_MODE_FORCE_XQ) {
        use_xq = 0U;
        seid = find_js_sep(&bp);
    }
    if (seid == 0U) {
        src_failed(SP1_EVT_AUDIO_NO_SERVICE, 0U, 6U);
        return;
    }
    open_selected_src(seid, use_xq, bp);
}

static void src_open_js(void)
{
    uint8_t bp;
    uint8_t seid = find_js_sep(&bp);

    if (seid == 0U) {
        src_failed(SP1_EVT_AUDIO_FAILED, 0U, 6U);
        return;
    }
    open_selected_src(seid, 0U, bp);
}

static void probe_next_sep(void)
{
    uint16_t rc;
    uint8_t seid;

    while (g_mid.src_probe_idx < g_mid.src_sep_count) {
        seid = g_mid.peer_seps[g_mid.src_probe_idx].seid;
        g_mid.src_probe_fallback = 0U;
        memset(&g_mid.peer_cap, 0, sizeof(g_mid.peer_cap));
        rc = wiced_bt_avdt_get_all_cap_req(g_mid.src_peer_bda, seid,
                                           &g_mid.peer_cap, on_avdt_ctrl);
        if (rc == AVDT_SUCCESS) {
            g_mid.src_probing = 1U;
            return;
        }
        g_mid.peer_seps[g_mid.src_probe_idx].err_code = (uint8_t)rc;
        g_mid.src_probe_idx++;
    }
    g_mid.src_probing = 0U;
    select_and_open_peer_sep();
}

static int parse_snk_config(uint8_t handle, const wiced_bt_avdt_cfg_t *p_cfg,
                            uint8_t *codec_out, uint8_t *rate_out)
{
    if (p_cfg == NULL || p_cfg->num_codec == 0U) {
        return 0;
    }
    if (handle == g_mid.snk_sbc_handle) {
        wiced_bt_a2d_sbc_cie_t ie;
        memset(&ie, 0, sizeof(ie));
        if (wiced_bt_a2d_pars_sbc_info(&ie, (uint8_t *)p_cfg->codec_info, WICED_FALSE) != A2D_SUCCESS) {
            return 0;
        }
        if (ie.samp_freq == A2D_SBC_IE_SAMP_FREQ_44) {
            *rate_out = BTV2_RATE_44100;
        } else if (ie.samp_freq == A2D_SBC_IE_SAMP_FREQ_48) {
            *rate_out = BTV2_RATE_48000;
        } else {
            return 0;
        }
        *codec_out = BTV2_CODEC_SBC;
        return 1;
    }
    if (handle == g_mid.snk_aac_handle) {
        wiced_bt_a2d_m24_cie_t ie;
        memset(&ie, 0, sizeof(ie));
        if (wiced_bt_a2d_pars_m24info(&ie, (uint8_t *)p_cfg->codec_info, WICED_FALSE) != A2D_SUCCESS) {
            return 0;
        }
        if ((ie.obj_type & (A2D_M24_IE_OBJ_2LC | A2D_M24_IE_OBJ_4LC)) == 0U ||
            ie.chnl != A2D_M24_IE_CHNL_2) {
            return 0;
        }
        if (ie.samp_freq == A2D_M24_IE_SAMP_FREQ_44) {
            *rate_out = BTV2_RATE_44100;
        } else if (ie.samp_freq == A2D_M24_IE_SAMP_FREQ_48) {
            *rate_out = BTV2_RATE_48000;
        } else {
            return 0;
        }
        *codec_out = BTV2_CODEC_AAC_LATM;
        return 1;
    }
    return 0;
}

static void discover_src(void);

static void on_avdt_ctrl(uint8_t handle, wiced_bt_device_address_t bd_addr,
                         uint8_t event, wiced_bt_avdt_ctrl_t *p_data)
{
    uint8_t i;

    if (p_data == NULL) {
        return;
    }
    switch (event) {
    case AVDT_CONNECT_IND_EVT:
        if (g_mid.src_connecting && bd_addr != NULL && bda_same(bd_addr, g_mid.src_peer_bda)) {
            g_mid.src_connecting = 0U;
            discover_src();
        }
        break;

    case AVDT_DISCONNECT_IND_EVT:
        if (bd_addr != NULL && bda_same(bd_addr, g_mid.snk_peer_bda)) {
            link_lost(LINK_SNK);
        }
        if (bd_addr == NULL || !bda_same(bd_addr, g_mid.src_peer_bda)) {
            break;
        }
        link_lost(LINK_SRC);
        g_mid.src_using_xq = 0U;
        src_drop_requests();
        if (g_mid.src_lcid != 0U) {
            uint16_t closed_lcid = g_mid.src_lcid;

            src_halt();
            g_mid.src_lcid = 0U;
            src_stop_negotiating();
            emit_handle_byte(SP1_EVT_AUDIO_DISCONN, closed_lcid, p_data->disconnect_ind.err_code);
            update_scan_policy();
        } else if (src_negotiating()) {
            uint8_t stg = g_mid.src_connecting ? 8U :
                          (g_mid.src_discovering ? 2U : (g_mid.src_open_pending ? 4U : 9U));

            src_stop_negotiating();
            src_failed(SP1_EVT_AUDIO_FAILED, p_data->disconnect_ind.err_code, stg);
        }
        break;

    case AVDT_DISCOVER_CFM_EVT:
        if (!g_mid.src_discovering) {
            break;
        }
        g_mid.src_discovering = 0U;
        g_mid.src_sep_count = 0U;
        g_mid.src_probe_idx = 0U;
        if (p_data->discover_cfm.hdr.err_code == 0U && p_data->discover_cfm.p_sep_info != NULL) {
            for (i = 0U; i < p_data->discover_cfm.num_seps &&
                         g_mid.src_sep_count < SP1_MAX_DISCOVER_SEPS; i++) {
                const wiced_bt_avdt_sep_info_t *si = &p_data->discover_cfm.p_sep_info[i];
                if (si->tsep == AVDT_TSEP_SNK && si->media_type == AVDT_MEDIA_AUDIO) {
                    sp1_peer_sep_t *ps = &g_mid.peer_seps[g_mid.src_sep_count++];
                    memset(ps, 0, sizeof(*ps));
                    ps->seid = si->seid;
                }
            }
        }
        if (g_mid.src_sep_count > 0U) {
            probe_next_sep();
        } else if (p_data->discover_cfm.hdr.err_code != 0U) {
            src_failed(SP1_EVT_AUDIO_FAILED, p_data->discover_cfm.hdr.err_code, 2U);
        } else {
            src_failed(SP1_EVT_AUDIO_NO_SERVICE, 0U, 6U);
        }
        break;

    case AVDT_GETCAP_CFM_EVT:
        if (!g_mid.src_probing || g_mid.src_probe_idx >= g_mid.src_sep_count) {
            break;
        }
        {
            sp1_peer_sep_t *ps = &g_mid.peer_seps[g_mid.src_probe_idx];
            uint8_t err = p_data->getcap_cfm.hdr.err_code;
            const wiced_bt_avdt_cfg_t *cfg = p_data->getcap_cfm.p_cfg;

            if (err != 0U && !g_mid.src_probe_fallback &&
                (err == AVDT_ERR_NSC || err == AVDT_ERR_HEADER || err == AVDT_ERR_LENGTH)) {
                g_mid.src_probe_fallback = 1U;
                memset(&g_mid.peer_cap, 0, sizeof(g_mid.peer_cap));
                if (wiced_bt_avdt_get_cap_req(g_mid.src_peer_bda, ps->seid,
                                              &g_mid.peer_cap, on_avdt_ctrl) == AVDT_SUCCESS) {
                    break;
                }
            }

            g_mid.cap_probes++;
            ps->err_code = err;
            if (err == 0U && cfg != NULL && cfg->num_codec > 0U &&
                cfg->codec_info[0] >= 6U &&
                cfg->codec_info[2] == A2D_MEDIA_CT_SBC &&
                wiced_bt_a2d_pars_sbc_info(&ps->sbc_ie, (uint8_t *)cfg->codec_info,
                                           WICED_TRUE) == A2D_SUCCESS) {
                ps->is_sbc = 1U;
            }
            emit_peer_cap(err, ps->seid, cfg, g_mid.src_probe_fallback);
            g_mid.src_probe_idx++;
            probe_next_sep();
        }
        break;

    case AVDT_CONFIG_IND_EVT:
        if (handle == g_mid.snk_sbc_handle || handle == g_mid.snk_aac_handle) {
            uint8_t codec = 0U;
            uint8_t rate = 0U;
            if (is_old_phone(bd_addr)) {
                wiced_bt_avdt_config_rsp(handle, p_data->config_ind.hdr.label,
                                         AVDT_ERR_BAD_STATE, 0U);
                (void)wiced_bt_avdt_disconnect_req(bd_addr, on_avdt_ctrl);
                break;
            }
            if (!parse_snk_config(handle, p_data->config_ind.p_cfg, &codec, &rate)) {
                wiced_bt_avdt_config_rsp(handle, p_data->config_ind.hdr.label,
                                         AVDT_ERR_UNSUP_CFG, 0U);
                break;
            }
            set_peer(LINK_SNK, bd_addr);
            g_mid.active_snk_handle = handle;
            g_mid.active_snk_codec = codec;
            g_mid.active_snk_rate = rate;
            g_mid.snk_delay_rpt_on = (uint8_t)((p_data->config_ind.p_cfg->psc_mask &
                                                AVDT_PSC_DELAY_RPT) != 0U);
            g_mid.snk_peer_seid = p_data->config_ind.int_seid;
            g_mid.snk_need_start = 1U;
            g_mid.snk_idle = 0U;
            wiced_bt_avdt_config_rsp(handle, p_data->config_ind.hdr.label, 0U, 0U);
            if (g_mid.snk_delay_rpt_on) {
                wiced_bt_avdt_delay_report(handle, g_mid.snk_peer_seid,
                                           g_mid.snk_delay_val);
            }
            link_open(LINK_SNK);
            close_disc();
            emit_audio_connected(bd_addr, (uint16_t)handle, 0U, codec);
        }
        break;

    case AVDT_OPEN_CFM_EVT:
        if (handle == g_mid.src_handle) {
            if (!g_mid.src_open_pending) {
                if (p_data->open_cfm.hdr.err_code == 0U && p_data->open_cfm.lcid != 0U) {
                    if (!g_mid.src_close_owed && wiced_bt_avdt_close_req(handle) == AVDT_SUCCESS) {
                        src_owe(0U, 1U);
                    } else {
                        hang_up(LINK_SRC);
                    }
                }
                break;
            }
            g_mid.src_open_pending = 0U;
            if (p_data->open_cfm.hdr.err_code != 0U) {
                if (src_xq_refused()) {
                    src_open_js();
                } else {
                    src_failed(SP1_EVT_AUDIO_FAILED, p_data->open_cfm.hdr.err_code, 4U);
                }
                break;
            }
            src_connected(bd_addr, p_data->open_cfm.lcid);
            src_step_down();
        }
        break;

    case AVDT_OPEN_IND_EVT:
        if (handle == g_mid.src_handle) {
            /* the headset picked this codec, so there is no choice of ours to change */
            g_mid.src_auto = 0U;
            g_mid.src_tries = 0U;
            src_connected(bd_addr, p_data->open_ind.lcid);
        } else if (handle == g_mid.active_snk_handle && handle != 0U) {
            retry_role(LINK_SNK);
        }
        break;

    case AVDT_START_IND_EVT:
        if (handle == g_mid.snk_sbc_handle || handle == g_mid.snk_aac_handle) {
            wiced_bt_avdt_start_resp(handle, p_data->start_ind.label, 0U);
            snk_run();
            emit_handle_byte(SP1_EVT_AUDIO_STARTED, (uint16_t)handle, g_mid.active_snk_codec);
            if (handle == g_mid.active_snk_handle) {
                retry_role(LINK_SNK);
            }
        }
        break;

    case AVDT_START_CFM_EVT:
        if (handle == g_mid.src_handle) {
            int ours = g_mid.src_starting == START_ASKED;

            if (g_mid.src_start_owed) {
                g_mid.src_start_owed = 0U;
                src_settled();
                break;
            }
            if (src_other_peer(bd_addr)) {
                break;
            }
            g_mid.src_starting = START_NONE;
            /* the stream was closed while the start was on its way */
            if (g_mid.src_lcid == 0U || !ours) {
                break;
            }
            if (p_data->start_cfm.err_code != 0U) {
                if (src_xq_refused() && src_switch_codec(0U, js_bp_max(), 1U)) {
                    break;
                }
                src_failed(SP1_EVT_AUDIO_FAILED, p_data->start_cfm.err_code, 5U);
                break;
            }
            src_encoder_on();
            update_scan_policy();
            emit_handle_byte(SP1_EVT_AUDIO_STARTED, g_mid.src_lcid, BTV2_CODEC_SBC);
            src_step_down();
        }
        break;

    case AVDT_RECONFIG_CFM_EVT:
        if (handle != g_mid.src_handle || g_mid.src_switch != SWITCH_ASKED || src_other_peer(bd_addr)) {
            break;
        }
        if (p_data->reconfig_cfm.hdr.err_code == 0U) {
            g_mid.src_using_xq = g_mid.src_next_xq;
            src_reset_adapt();
            g_mid.src_bp = g_mid.src_next_bp;
            g_mid.src_sbc_cfg = g_mid.src_next_cfg;
            g_mid.src_tries = SP1_SWITCH_TRIES;
            emit_stats();
        } else {
            g_mid.src_tries = 0U;
        }
        src_switched();
        break;

    case AVDT_SUSPEND_CFM_EVT:
    case AVDT_SUSPEND_IND_EVT:
    case AVDT_CLOSE_IND_EVT:
    case AVDT_CLOSE_CFM_EVT:
        if (handle == g_mid.src_handle && (event == AVDT_CLOSE_IND_EVT || event == AVDT_CLOSE_CFM_EVT)) {
            uint8_t ours = g_mid.src_closing;

            if (event == AVDT_CLOSE_CFM_EVT && g_mid.src_close_owed) {
                g_mid.src_close_owed = 0U;
                src_settled();
                break;
            }
            if (event == AVDT_CLOSE_CFM_EVT && src_other_peer(bd_addr)) {
                break;
            }
            /* a peer that closes first leaves our own requests open, and the end of our close says nothing of a start */
            if (event == AVDT_CLOSE_IND_EVT || p_data->close_cfm.err_code == 0U) {
                src_owe(g_mid.src_starting > START_QUEUED, event == AVDT_CLOSE_IND_EVT && ours);
            }
            g_mid.src_closing = 0U;
            if (event == AVDT_CLOSE_CFM_EVT && p_data->close_cfm.err_code != 0U) {
                if (g_mid.src_lcid != 0U) {
                    hang_up(LINK_SRC);
                }
                break;
            }
        }
        if (handle == g_mid.src_handle && g_mid.src_switch != SWITCH_NONE &&
            (event == AVDT_SUSPEND_CFM_EVT || event == AVDT_SUSPEND_IND_EVT)) {
            /* a headset that suspends first leaves our own request open, its end says nothing more */
            if (g_mid.src_switch != SWITCH_SUSPENDING || (event == AVDT_SUSPEND_CFM_EVT && src_other_peer(bd_addr))) {
                break;
            }
            if (event == AVDT_SUSPEND_CFM_EVT && p_data->suspend_cfm.err_code != 0U) {
                uint8_t resume = g_mid.src_resume;

                g_mid.src_switch = SWITCH_NONE;
                g_mid.src_resume = 0U;
                g_mid.src_tries = 0U;
                if (resume) {
                    /* it plays on, so there is nothing to start */
                    src_encoder_on();
                } else {
                    src_halt();
                    emit_handle_byte(SP1_EVT_AUDIO_STOPPED, g_mid.src_lcid, 0U);
                }
                update_scan_policy();
                break;
            }
            emit_handle_byte(SP1_EVT_AUDIO_STOPPED, g_mid.src_lcid, 0U);
            if (!src_reconfigure()) {
                g_mid.src_tries = 0U;
                src_switched();
            }
            break;
        }
        if (handle == g_mid.src_handle && g_mid.src_lcid != 0U) {
            uint16_t closed_lcid = g_mid.src_lcid;

            src_halt();
            if (event == AVDT_CLOSE_IND_EVT || event == AVDT_CLOSE_CFM_EVT) {
                g_mid.src_lcid = 0U;
                g_mid.src_starting = START_NONE;
                g_mid.src_switch = SWITCH_NONE;
                g_mid.src_resume = 0U;
                g_mid.src_using_xq = 0U;
                emit_handle_byte(SP1_EVT_AUDIO_DISCONN, closed_lcid, 0U);
            } else {
                emit_handle_byte(SP1_EVT_AUDIO_STOPPED, closed_lcid, 0U);
            }
            update_scan_policy();
        }
        if (handle == g_mid.active_snk_handle && handle != 0U) {
            uint16_t snk_h = (uint16_t)handle;

            if (event == AVDT_CLOSE_CFM_EVT && p_data->close_cfm.err_code != 0U) {
                hang_up(LINK_SNK);
                break;
            }
            snk_halt();
            if (event == AVDT_CLOSE_IND_EVT || event == AVDT_CLOSE_CFM_EVT) {
                g_mid.active_snk_handle = 0U;
                g_mid.active_snk_codec = 0U;
                g_mid.active_snk_rate = 0U;
                g_mid.snk_delay_rpt_on = 0U;
                g_mid.snk_peer_seid = 0U;
                emit_handle_byte(SP1_EVT_AUDIO_DISCONN, snk_h, 0U);
            } else {
                emit_handle_byte(SP1_EVT_AUDIO_STOPPED, snk_h, 0U);
            }
        }
        break;

    default:
        break;
    }
}

static uint16_t avrc_evt_for_op(uint8_t op_id)
{
    switch (op_id) {
    case AVRC_ID_PLAY:     return SP1_EVT_AVRC_TG_PLAY;
    case AVRC_ID_STOP:     return SP1_EVT_AVRC_TG_STOP;
    case AVRC_ID_PAUSE:    return SP1_EVT_AVRC_TG_PAUSE;
    case AVRC_ID_FORWARD:  return SP1_EVT_AVRC_TG_NEXT;
    case AVRC_ID_BACKWARD: return SP1_EVT_AVRC_TG_PREV;
    default:               return 0U;
    }
}

static uint8_t avrc_op_for_cmd(uint16_t cmd)
{
    switch (cmd) {
    case SP1_CMD_AVRC_CT_STOP:     return AVRC_ID_STOP;
    case SP1_CMD_AVRC_CT_PAUSE:    return AVRC_ID_PAUSE;
    case SP1_CMD_AVRC_CT_NEXT:     return AVRC_ID_FORWARD;
    case SP1_CMD_AVRC_CT_PREV:     return AVRC_ID_BACKWARD;
    case SP1_CMD_AVRC_CT_VOL_UP:   return AVRC_ID_VOL_UP;
    case SP1_CMD_AVRC_CT_VOL_DOWN: return AVRC_ID_VOL_DOWN;
    default:                       return AVRC_ID_PLAY;
    }
}

static void send_avrc_pass(uint8_t handle, uint8_t label, uint8_t op_id, uint8_t state)
{
    wiced_bt_avrc_msg_pass_t pass;

    if (handle == SP1_NO_AVRC) {
        return;
    }
    memset(&pass, 0, sizeof(pass));
    pass.op_id = op_id;
    pass.state = state;
    wiced_bt_avrc_pass_cmd(handle, (uint8_t)(label & 0x0FU), &pass);
}

static void on_avrc_ctrl(uint8_t handle, uint8_t event, uint16_t result,
                         wiced_bt_device_address_t peer_addr);
static void on_avrc_msg(uint8_t handle, uint8_t label, uint8_t opcode,
                        wiced_bt_avrc_msg_t *p_msg);

/* every channel carries both roles: buttons and the volume go opposite ways on the same one,
 * and the stack only promises commands to a controller and answers to a target
 */
static void open_avrc(uint8_t *handle, const uint8_t *peer, uint8_t conn)
{
    wiced_bt_device_address_t bda;
    wiced_bt_avrc_conn_cb_t ccb;

    bda_copy(bda, peer);
    memset(&ccb, 0, sizeof(ccb));
    ccb.p_ctrl_cback = on_avrc_ctrl;
    ccb.p_msg_cback = on_avrc_msg;
    ccb.company_id = AVRC_CO_METADATA;
    ccb.conn = conn;
    ccb.control = AVRC_CT_CONTROL | AVRC_CT_TARGET;
    if (wiced_bt_avrc_open(handle, &ccb, bda) != AVRC_SUCCESS) {
        *handle = SP1_NO_AVRC;
    }
}

static int is_headset(const uint8_t bda[6])
{
    return is_peer(LINK_SRC, bda) ||
           (g_mid.bonds[BTV2_BOND_SLOT_HEADSET].valid &&
            bda_same(bda, g_mid.bonds[BTV2_BOND_SLOT_HEADSET].bda));
}

/* an open notification and an unanswered volume command keep their labels */
static uint8_t next_label(void)
{
    uint8_t label;

    do {
        label = (uint8_t)(g_mid.avrc_label++ & 0x0FU);
    } while ((g_mid.notif_pending && label == g_mid.notif_label) ||
             (g_mid.vol_pending && label == g_mid.vol_label));
    return label;
}

static void emit_vol_verdict(uint8_t status, uint8_t tag)
{
    const uint8_t buf[BTV2_EVT_AVRC_CT_STATUS_LEN] = { status, tag };

    emit_evt(SP1_EVT_AVRC_CT_STATUS, buf, (uint16_t)sizeof(buf));
}

static void end_vol_cmd(void)
{
    g_mid.vol_pending = 0U;
    g_mid.vol_next = g_mid.vol_late = SP1_NO_VOLUME;
    wiced_stop_timer(&g_mid.vol_timer);
}

static int send_avrc(uint8_t handle, uint8_t label, uint8_t ctype, BT_HDR *pkt)
{
    if (pkt == NULL) {
        return 0;
    }
    if (wiced_bt_avrc_msg_req(handle, label, ctype, pkt) != AVRC_SUCCESS) {
        wiced_bt_free_buffer(pkt);
        return 0;
    }
    return 1;
}

static int command_headset(wiced_bt_avrc_command_t *cmd, uint8_t label, uint8_t ctype)
{
    BT_HDR *pkt = NULL;

    return wiced_bt_avrc_bld_command(cmd, &pkt) == AVRC_STS_NO_ERROR &&
           send_avrc(g_mid.avrc_src_handle, label, ctype, pkt);
}

static void send_vol(uint8_t vol, uint8_t tag)
{
    wiced_bt_avrc_command_t cmd;
    uint8_t lbl = next_label();

    memset(&cmd, 0, sizeof(cmd));
    cmd.volume.pdu = AVRC_PDU_SET_ABSOLUTE_VOLUME;
    cmd.volume.opcode = AVRC_OP_VENDOR;
    cmd.volume.volume = vol;
    if (command_headset(&cmd, lbl, AVRC_CMD_CTRL)) {
        g_mid.vol_label = lbl;
        g_mid.vol_sent = vol;
        g_mid.vol_tag = tag;
        g_mid.vol_turn = SP1_TURN_NONE;
        g_mid.vol_pending = 1U;
        wiced_start_timer(&g_mid.vol_timer, SP1_VOL_WAIT_MS);
    } else {
        emit_vol_verdict(BTV2_VOL_REFUSED, tag);
    }
}

/* every command gets one verdict under its own tag, then the level that waited has its turn */
static void settle_vol(uint8_t status)
{
    uint8_t vol = g_mid.vol_next;
    uint8_t late = (g_mid.vol_turn == SP1_TURN_COMMAND) ? g_mid.vol_sent : SP1_NO_VOLUME;

    end_vol_cmd();
    g_mid.vol_late = late;
    emit_vol_verdict(status, g_mid.vol_tag);
    if (vol != SP1_NO_VOLUME) {
        send_vol(vol, g_mid.vol_next_tag);
    }
}

/* a level that never went out has failed, whatever becomes of the running one */
static void drop_next_vol(void)
{
    if (g_mid.vol_next != SP1_NO_VOLUME) {
        g_mid.vol_next = SP1_NO_VOLUME;
        emit_vol_verdict(BTV2_VOL_REFUSED, g_mid.vol_next_tag);
    }
}

static void on_vol_timer(uint32_t param)
{
    (void)param;
    settle_vol(BTV2_VOL_SILENT);
}

static void on_vol_answer(uint8_t ctype)
{
    if (ctype == AVRC_RSP_ACCEPT && g_mid.vol_turn == SP1_TURN_NONE && g_mid.notif_vol != SP1_NO_VOLUME) {
        g_mid.notif_vol = g_mid.vol_sent;
    }
    settle_vol((ctype == AVRC_RSP_ACCEPT) ? 0U : BTV2_VOL_REFUSED);
}

/* a level that still waits is older than this one and goes unsent
 * the host hears the level first, so it knows what its command ran into
 */
static void headset_turned(uint8_t vol, uint8_t command)
{
    uint8_t buf[BTV2_EVT_AVRC_CT_VOL_LEN];

    g_mid.notif_vol = vol;
    if (command) {
        g_mid.vol_turn = SP1_TURN_COMMAND;
    } else if (g_mid.vol_turn == SP1_TURN_NONE) {
        g_mid.vol_turn = SP1_TURN_NOTICE;
    }
    btv2_wr_le16(&buf[0], (uint16_t)g_mid.avrc_src_handle);
    buf[2] = btv2_vol_to_pct(vol);
    buf[3] = command;
    emit_evt(SP1_EVT_AVRC_CT_VOL_LEVEL, buf, (uint16_t)sizeof(buf));
    drop_next_vol();
}

/* some headsets round to steps of their own, by no more than the host lets pass */
static int near_vol(uint8_t vol, uint8_t ours)
{
    int step = (int)btv2_vol_to_pct(vol) - (int)btv2_vol_to_pct(ours);

    return ours != SP1_NO_VOLUME && step >= -3 && step <= 3;
}

/* the level it had, or the one we just sent, is an echo however late it comes, any other is a real turn
 * back to ours after a turn is one too, but after a command it is only the notice of ours: the headset asked for
 * a level then, and the host sends that again once ours has its verdict
 */
static void headset_noticed(uint8_t vol)
{
    if (vol == g_mid.notif_vol) {
        return;
    }
    if (g_mid.vol_pending && g_mid.vol_turn == SP1_TURN_NONE && vol == g_mid.vol_sent) {
        g_mid.notif_vol = vol;
    } else if (!g_mid.vol_pending || !(near_vol(vol, g_mid.vol_late) ||
               (g_mid.vol_turn == SP1_TURN_COMMAND && near_vol(vol, g_mid.vol_sent)))) {
        headset_turned(vol, 0U);
    }
}

static int respond(uint8_t handle, uint8_t label, uint8_t ctype, wiced_bt_avrc_response_t *rsp)
{
    BT_HDR *pkt = NULL;

    return wiced_bt_avrc_bld_response(handle, rsp, &pkt) == AVRC_STS_NO_ERROR &&
           send_avrc(handle, label, ctype, pkt);
}

/* a headset without the event turns this down and is not asked again on this channel */
static void watch_headset(void)
{
    wiced_bt_avrc_command_t cmd;

    memset(&cmd, 0, sizeof(cmd));
    cmd.reg_notif.pdu = AVRC_PDU_REGISTER_NOTIFICATION;
    cmd.reg_notif.opcode = AVRC_OP_VENDOR;
    cmd.reg_notif.event_id = AVRC_EVT_VOLUME_CHANGE;
    g_mid.notif_label = next_label();
    g_mid.notif_pending = (uint8_t)command_headset(&cmd, g_mid.notif_label, AVRC_CMD_NOTIF);
}

static void on_headset_notice(wiced_bt_avrc_msg_t *p_msg)
{
    uint8_t scratch[32];
    uint8_t ctype = p_msg->hdr.ctype;
    uint8_t vol;
    wiced_bt_avrc_response_t rsp;

    if (ctype != AVRC_RSP_INTERIM) {
        g_mid.notif_pending = 0U;
        if (ctype != AVRC_RSP_CHANGED) {
            return;
        }
        /* this one is used up even when its level turns out unreadable */
        watch_headset();
    }
    memset(&rsp, 0, sizeof(rsp));
    if (wiced_bt_avrc_parse_response(p_msg, &rsp, scratch, sizeof(scratch)) != AVRC_STS_NO_ERROR ||
        rsp.pdu != AVRC_PDU_REGISTER_NOTIFICATION || rsp.reg_notif.event_id != AVRC_EVT_VOLUME_CHANGE) {
        return;
    }
    vol = (uint8_t)(rsp.reg_notif.param.volume & 0x7FU);
    if (ctype != AVRC_RSP_CHANGED && g_mid.notif_vol == SP1_NO_VOLUME) {
        /* the host sets the first level itself, later ones only count when they moved between two requests */
        g_mid.notif_vol = vol;
        return;
    }
    headset_noticed(vol);
}

static int notify_phone(uint8_t handle, uint8_t label, uint8_t ctype, uint8_t vol)
{
    wiced_bt_avrc_response_t rsp;

    memset(&rsp, 0, sizeof(rsp));
    rsp.reg_notif.pdu = AVRC_PDU_REGISTER_NOTIFICATION;
    rsp.reg_notif.status = (ctype == AVRC_RSP_REJ) ? AVRC_STS_INTERNAL_ERR : AVRC_STS_NO_ERROR;
    rsp.reg_notif.opcode = AVRC_OP_VENDOR;
    rsp.reg_notif.event_id = AVRC_EVT_VOLUME_CHANGE;
    rsp.reg_notif.param.volume = vol;
    return respond(handle, label, ctype, &rsp);
}

/* one change per request, a level that finds none waits for the phone to ask again */
static void update_phone(void)
{
    uint8_t handle = g_mid.phone_notif;

    if (handle == SP1_NO_AVRC || g_mid.phone_vol == g_mid.phone_told) {
        return;
    }
    /* one that could not be sent leaves the request open for the next level */
    if (notify_phone(handle, g_mid.phone_notif_label, AVRC_RSP_CHANGED, g_mid.phone_vol)) {
        uint8_t done[BTV2_EVT_AVRC_TG_STATUS_LEN] = { 0U, btv2_vol_to_pct(g_mid.phone_vol) };

        g_mid.phone_notif = SP1_NO_AVRC;
        g_mid.phone_told = g_mid.phone_vol;
        emit_evt(SP1_EVT_AVRC_TG_STATUS, done, (uint16_t)sizeof(done));
    }
}

/* the first answer has to name a level, and one from the last phone would move the slider of this one
 * so it waits for the host, a level that moved since the last change follows right behind it
 */
static void answer_phone(void)
{
    uint8_t shown = (g_mid.phone_told == SP1_NO_VOLUME) ? g_mid.phone_vol : g_mid.phone_told;

    if (g_mid.phone_asks && shown != SP1_NO_VOLUME) {
        if (notify_phone(g_mid.avrc_snk_handle, g_mid.phone_notif_label, AVRC_RSP_INTERIM, shown)) {
            g_mid.phone_asks = 0U;
            wiced_stop_timer(&g_mid.ask_timer);
            g_mid.phone_told = shown;
            g_mid.phone_notif = g_mid.avrc_snk_handle;
        }
    }
    update_phone();
}

static void on_ask_timer(uint32_t param)
{
    (void)param;
    if (g_mid.phone_asks) {
        g_mid.phone_asks = 0U;
        (void)notify_phone(g_mid.avrc_snk_handle, g_mid.phone_notif_label, AVRC_RSP_REJ, 0U);
    }
}

static void forget_phone(void)
{
    g_mid.phone_notif = SP1_NO_AVRC;
    g_mid.phone_vol = SP1_NO_VOLUME;
    g_mid.phone_told = SP1_NO_VOLUME;
    /* the timer only exists once the stack is up */
    if (g_mid.phone_asks) {
        g_mid.phone_asks = 0U;
        wiced_stop_timer(&g_mid.ask_timer);
    }
}

/* phones look for the volume event in here before they ask for it */
static void list_events(uint8_t handle, uint8_t label, uint8_t capability)
{
    wiced_bt_avrc_response_t rsp;

    memset(&rsp, 0, sizeof(rsp));
    rsp.get_caps.pdu = AVRC_PDU_GET_CAPABILITIES;
    rsp.get_caps.status = AVRC_STS_NO_ERROR;
    rsp.get_caps.opcode = AVRC_OP_VENDOR;
    rsp.get_caps.capability_id = capability;
    rsp.get_caps.count = 1U;
    if (capability == AVRC_CAP_EVENTS_SUPPORTED) {
        rsp.get_caps.param.event_id[0] = AVRC_EVT_VOLUME_CHANGE;
    } else {
        rsp.get_caps.param.company_id[0] = AVRC_CO_METADATA;
    }
    (void)respond(handle, label, AVRC_RSP_IMPL_STBL, &rsp);
}

static void on_avrc_ctrl(uint8_t handle, uint8_t event, uint16_t result,
                         wiced_bt_device_address_t peer_addr)
{
    if (event == AVRC_OPEN_IND_EVT) {
        if (peer_addr != NULL && is_headset(peer_addr)) {
            if (result != AVRC_SUCCESS) {
                emit_avrc_connected(SP1_EVT_AVRC_CT_CONNECTED, peer_addr,
                                    (uint8_t)(result & 0xFFU), (uint16_t)handle);
                return;
            }
            /* the headset can come in through the channel waiting for the phone, a second one takes over */
            if (handle == g_mid.avrc_snk_handle) {
                uint8_t *spare = &g_mid.avrc_accept[(handle == g_mid.avrc_accept[0]) ? 1U : 0U];
                if (*spare == SP1_NO_AVRC) {
                    open_avrc(spare, peer_addr, AVRC_CONN_ACCEPTOR);
                }
                g_mid.avrc_snk_handle = *spare;
            }
            g_mid.avrc_src_handle = handle;
            g_mid.avrc_src_up = 1U;
            g_mid.notif_vol = SP1_NO_VOLUME;
            end_vol_cmd();
            emit_avrc_connected(SP1_EVT_AVRC_CT_CONNECTED, peer_addr, 0U, (uint16_t)handle);
            watch_headset();
        } else if (is_old_phone(peer_addr)) {
            if (result == AVRC_SUCCESS) {
                wiced_bt_avrc_close(handle);
            }
        } else {
            if (result == AVRC_SUCCESS) {
                g_mid.avrc_snk_handle = handle;
                g_mid.avrc_snk_up = 1U;
                if (++g_mid.avrc_snk_gen == 0U) {
                    g_mid.avrc_snk_gen = 1U;
                }
                forget_phone();
            }
            emit_avrc_connected(SP1_EVT_AVRC_TG_CONNECTED, peer_addr,
                                (uint8_t)(result & 0xFFU), (uint16_t)handle);
        }
    } else if (event == AVRC_CLOSE_IND_EVT) {
        if (handle == g_mid.avrc_src_handle) {
            g_mid.avrc_src_handle = SP1_NO_AVRC;
            g_mid.avrc_src_up = 0U;
            end_vol_cmd();
            g_mid.notif_pending = 0U;
            g_mid.notif_vol = SP1_NO_VOLUME;
            emit_handle_byte(SP1_EVT_AVRC_CT_DISCONN, (uint16_t)handle, (uint8_t)(result & 0xFFU));
        }
        /* an accepted channel goes back to waiting on its own */
        if (handle == g_mid.avrc_snk_handle && g_mid.avrc_snk_up) {
            g_mid.avrc_snk_up = 0U;
            forget_phone();
            emit_handle_byte(SP1_EVT_AVRC_TG_DISCONN, (uint16_t)handle, (uint8_t)(result & 0xFFU));
        }
    }
}

static void on_avrc_msg(uint8_t handle, uint8_t label, uint8_t opcode,
                        wiced_bt_avrc_msg_t *p_msg)
{
    uint16_t host_evt;
    uint8_t hbuf[BTV2_EVT_AVRC_OP_LEN];
    int from_headset = g_mid.avrc_src_up && handle == g_mid.avrc_src_handle;
    int from_phone = g_mid.avrc_snk_up && handle == g_mid.avrc_snk_handle;

    /* a channel that closed or was replaced speaks for nobody */
    if (p_msg == NULL || (!from_headset && !from_phone)) {
        return;
    }
    if (p_msg->hdr.ctype >= AVRC_RSP_NOT_IMPL) {
        /* a peer answering us: only the headset volume matters, what it is and whether it took ours */
        if (opcode == AVRC_OP_VENDOR && from_headset && g_mid.notif_pending &&
            label == g_mid.notif_label) {
            on_headset_notice(p_msg);
        } else if (opcode == AVRC_OP_VENDOR && from_headset && g_mid.vol_pending &&
            label == g_mid.vol_label && p_msg->hdr.ctype != AVRC_RSP_INTERIM) {
            on_vol_answer(p_msg->hdr.ctype);
        }
        return;
    }
    if (opcode == AVRC_OP_PASS_THRU) {
        wiced_bt_avrc_msg_pass_t rsp = p_msg->pass;
        rsp.hdr.ctype = AVRC_RSP_ACCEPT;
        wiced_bt_avrc_pass_rsp(handle, label, &rsp);

        if (p_msg->pass.state == AVRC_STATE_PRESS) {
            host_evt = avrc_evt_for_op(p_msg->pass.op_id);
            if (host_evt != 0U) {
                btv2_wr_le16(hbuf, (uint16_t)handle);
                emit_evt(host_evt, hbuf, (uint16_t)sizeof(hbuf));
            }
        }
    } else if (opcode == AVRC_OP_VENDOR) {
        uint8_t scratch[32];
        wiced_bt_avrc_command_t cmd;
        if (wiced_bt_avrc_parse_command(p_msg, &cmd, scratch, sizeof(scratch)) != AVRC_STS_NO_ERROR) {
            return;
        }
        if (cmd.pdu == AVRC_PDU_SET_ABSOLUTE_VOLUME) {
            wiced_bt_avrc_response_t vrsp;
            uint8_t vol = (uint8_t)(cmd.volume.volume & 0x7FU);

            memset(&vrsp, 0, sizeof(vrsp));
            vrsp.volume.pdu = AVRC_PDU_SET_ABSOLUTE_VOLUME;
            vrsp.volume.status = AVRC_STS_NO_ERROR;
            vrsp.volume.opcode = AVRC_OP_VENDOR;
            vrsp.volume.volume = vol;
            (void)respond(handle, label, AVRC_RSP_ACCEPT, &vrsp);
            if (from_headset) {
                /* we took this command, so it counts whatever level it names */
                headset_turned(vol, 1U);
            } else {
                g_mid.phone_vol = g_mid.phone_told = vol;
                emit_handle_byte(SP1_EVT_AVRC_TG_VOL_LEVEL, (uint16_t)handle, btv2_vol_to_pct(vol));
                answer_phone();
            }
        } else if (from_headset) {
            return;
        } else if (cmd.pdu == AVRC_PDU_GET_CAPABILITIES) {
            list_events(handle, label, cmd.get_caps.capability_id);
        } else if (cmd.pdu == AVRC_PDU_REGISTER_NOTIFICATION && cmd.reg_notif.event_id == AVRC_EVT_VOLUME_CHANGE) {
            g_mid.phone_notif = SP1_NO_AVRC;
            g_mid.phone_notif_label = label;
            g_mid.phone_asks = 1U;
            wiced_start_timer(&g_mid.ask_timer, SP1_ASK_WAIT_MS);
            answer_phone();
        }
    }
}

static void discover_src(void)
{
    uint16_t rc;

    g_mid.src_discovering = 1U;
    rc = wiced_bt_avdt_discover_req(g_mid.src_peer_bda, g_mid.disc_seps,
                                    SP1_MAX_DISCOVER_SEPS, on_avdt_ctrl);
    if (rc != AVDT_SUCCESS) {
        g_mid.src_discovering = 0U;
        src_failed(SP1_EVT_AUDIO_FAILED, (uint8_t)rc, 1U);
    }
}

static void connect_src(void)
{
    uint16_t rc;

    g_mid.src_connecting = 1U;
    rc = wiced_bt_avdt_connect_req(g_mid.src_peer_bda, BTM_SEC_NONE, on_avdt_ctrl);
    if (rc == AVDT_BUSY) {
        g_mid.src_connecting = 0U;
        discover_src();
    } else if (rc != AVDT_SUCCESS) {
        g_mid.src_connecting = 0U;
        src_failed(SP1_EVT_AUDIO_FAILED, (uint8_t)rc, 7U);
    }
}

/* a page only starts once the inquiry has let go of the radio */
static void end_inquiry(void)
{
    if (!g_mid.inq_active) {
        return;
    }
    g_mid.inq_active = 0U;
    wiced_stop_timer(&g_mid.inq_timer);
    emit_status(SP1_EVT_INQUIRY_COMPLETE, 0U);
    if (g_mid.src_connect_pending) {
        g_mid.src_connect_pending = 0U;
        connect_src();
    }
}

static void on_inq_timer(uint32_t param)
{
    (void)param;
    end_inquiry();
}

/* 128 bit ids of the headset only differ in two bytes */
static int is_zone_uuid(const uint8_t *uuid)
{
    static const uint8_t base[12] = {
        0xA4U, 0xD0U, 0x87U, 0xA7U, 0xB4U, 0xD1U, 0x79U, 0x89U, 0x2DU, 0x45U, 0x37U, 0x1CU
    };

    return memcmp(uuid, base, sizeof(base)) == 0 && uuid[14] == 0xD1U && uuid[15] == 0x2DU;
}

/* the host parses standard eir fields, forward the first local name, any wp01 service and the audio sink uuid */
static uint16_t copy_eir(uint8_t *dst, uint16_t cap, const uint8_t *eir, uint16_t len, uint8_t *wp01)
{
    const uint8_t *name = NULL;
    uint16_t out = 0U;
    uint8_t n = 0U;
    uint8_t sink = 0U;
    uint8_t i;

    *wp01 = 0U;
    while (eir != NULL && len >= 2U && eir[0] != 0U && (uint16_t)(eir[0] + 1U) <= len) {
        uint8_t field = eir[0];
        uint8_t type = eir[1];

        if (name == NULL && (type == 0x08U || type == 0x09U)) {
            name = &eir[2];
            n = (uint8_t)(field - 1U);
        } else if ((type == 0x06U || type == 0x07U) && field >= 17U && !*wp01 &&
                   is_zone_uuid(&eir[2]) && (uint16_t)(out + 18U) <= cap) {
            dst[out] = 17U;
            dst[out + 1U] = 0x07U;
            memcpy(&dst[out + 2U], &eir[2], 16U);
            out = (uint16_t)(out + 18U);
            *wp01 = 1U;
        } else if (type == 0x02U || type == 0x03U) {
            for (i = 2U; i < field; i = (uint8_t)(i + 2U)) {
                sink |= (uint8_t)(eir[i] == 0x0BU && eir[i + 1U] == 0x11U);
            }
        }
        len = (uint16_t)(len - field - 1U);
        eir += field + 1U;
    }
    if (sink && (uint16_t)(out + 4U) <= cap) {
        memcpy(&dst[out], (const uint8_t[]){ 3U, 3U, 0x0BU, 0x11U }, 4U);
        out = (uint16_t)(out + 4U);
    }
    /* the name goes last and takes what the services left, all three only fit with 30 bytes of it */
    if (name != NULL && (uint16_t)(out + 2U) <= cap) {
        if (n > SP1_EIR_NAME_MAX) {
            n = SP1_EIR_NAME_MAX;
        }
        if (n > (uint16_t)(cap - out - 2U)) {
            n = (uint8_t)(cap - out - 2U);
        }
        dst[out] = (uint8_t)(n + 1U);
        dst[out + 1U] = 0x09U;
        memcpy(&dst[out + 2U], name, n);
        out = (uint16_t)(out + n + 2U);
    }
    return out;
}

static void on_inquiry_result(wiced_bt_dev_inquiry_scan_result_t *p_res, uint8_t *p_eir)
{
    uint8_t evt[SP1_CTL_POOL_SIZE];
    uint8_t wp01;
    uint16_t len;

    if (p_res == NULL) {
        end_inquiry();
        return;
    }
    memset(evt, 0, sizeof(evt));
    bda_copy(&evt[0], p_res->remote_bd_addr);
    /* the stack lists the service byte first, the host reads the class little endian */
    evt[6] = p_res->dev_class[2];
    evt[7] = p_res->dev_class[1];
    evt[8] = p_res->dev_class[0];
    evt[9] = (uint8_t)p_res->rssi;
    len = copy_eir(&evt[10], (uint16_t)(sizeof(evt) - 10U), p_eir, SP1_EIR_LEN, &wp01);
    emit_evt(SP1_EVT_INQUIRY_RESULT, evt, (uint16_t)(10U + len));
}

#if SP1_ENABLE_BLE_CENTRAL
/* a headset that somebody else holds still advertises, but takes no connection
 * the scan response does not say which of the two it belongs to, the advert right before it does
 */
static int takes_connection(const wiced_bt_ble_scan_results_t *p_res)
{
    const uint8_t type = p_res->ble_evt_type;
    const int open = type == BTM_BLE_EVT_CONNECTABLE_ADVERTISEMENT ||
                     type == BTM_BLE_EVT_CONNECTABLE_DIRECTED_ADVERTISEMENT;
    sp1_ble_seen_t *seen = NULL;
    uint8_t i;

    for (i = 0U; i < SP1_BLE_SEEN; i++) {
        sp1_ble_seen_t *s = &g_mid.ble_seen[i];

        if (s->valid && s->type == p_res->ble_addr_type && bda_same(s->bda, p_res->remote_bd_addr)) {
            seen = s;
        }
    }
    if (type == BTM_BLE_EVT_SCAN_RSP) {
        return seen != NULL;
    }
    if (open && seen == NULL) {
        seen = &g_mid.ble_seen[g_mid.ble_seen_next];
        g_mid.ble_seen_next = (uint8_t)((g_mid.ble_seen_next + 1U) % SP1_BLE_SEEN);
        bda_copy(seen->bda, p_res->remote_bd_addr);
        seen->type = p_res->ble_addr_type;
    }
    if (seen != NULL) {
        seen->valid = (uint8_t)open;
    }
    return open;
}

static void ble_scan_stop(void)
{
    wiced_bt_ble_scan(BTM_BLE_SCAN_TYPE_NONE, WICED_FALSE, NULL);
}

/* the first free headset with the control service ends the scan, it costs the streams their airtime */
static void on_ble_scan(wiced_bt_ble_scan_results_t *p_res, uint8_t *p_adv)
{
    uint8_t eir[SP1_CTL_POOL_SIZE];
    uint8_t evt[BTV2_EVT_BLE_FOUND_LEN];
    uint8_t wp01;

    if (p_res == NULL || p_adv == NULL || !takes_connection(p_res)) {
        return;
    }
    (void)copy_eir(eir, (uint16_t)sizeof(eir), p_adv, SP1_ADV_LEN, &wp01);
    if (!wp01) {
        return;
    }
    ble_scan_stop();
    bda_copy(&evt[0], p_res->remote_bd_addr);
    evt[6] = p_res->ble_addr_type;
    evt[7] = (uint8_t)p_res->rssi;
    emit_evt(SP1_EVT_BLE_FOUND, evt, (uint16_t)sizeof(evt));
}

static void emit_ble_link(uint8_t up, uint8_t reason)
{
    const uint8_t evt[BTV2_EVT_BLE_LINK_LEN] = { up, reason };

    emit_evt(SP1_EVT_BLE_LINK, evt, (uint16_t)sizeof(evt));
}

static void ble_link(uint16_t conn_id, uint8_t reason)
{
    g_mid.ble_conn_id = conn_id;
    g_mid.ble_write_inflight = 0U;
    g_mid.ble_param_ticks = 0U;
    sync_xq_timer();
    emit_ble_link((uint8_t)(conn_id != 0U), reason);
}

/* the only look at what became of a connect below the stack, commands start with their opcode, events with their code */
static void on_ble_trace(wiced_bt_hci_trace_type_t type, uint16_t len, uint8_t *p)
{
    if (p == NULL || g_mid.ble_dial != DIAL_ASKED) {
        return;
    }
    if (type == HCI_TRACE_COMMAND) {
        if (len >= 2U && btv2_rd_le16(p) == HCI_BLE_CREATE_LL_CONN && g_mid.ble_dial_why == SP1_BLE_LINK_HELD) {
            g_mid.ble_dial_why = SP1_BLE_LINK_SILENT;
        }
    } else if (type == HCI_TRACE_EVENT) {
        if (len >= 6U && p[0] == HCI_COMMAND_STATUS_EVT && btv2_rd_le16(&p[4]) == HCI_BLE_CREATE_LL_CONN && p[2] != 0U) {
            g_mid.ble_dial_why = p[2];
        } else if (len >= 4U && p[0] == HCI_BLE_EVENT &&
                   (p[2] == HCI_BLE_CONN_COMPLETE_EVT || p[2] == HCI_BLE_ENHANCED_CONN_COMPLETE_EVT) &&
                   p[3] != HCI_ERR_NO_CONNECTION) {
            /* no connection is how a cancel ends, that says nothing new */
            g_mid.ble_dial_why = (p[3] != 0U) ? p[3] : SP1_BLE_LINK_UP_UNTOLD;
        }
    }
}

static void ble_dial_end(void)
{
    if (g_mid.ble_dial != DIAL_NONE) {
        g_mid.ble_dial = DIAL_NONE;
        wiced_stop_timer(&g_mid.ble_write_timer);
        wiced_bt_dev_register_hci_trace(NULL);
    }
}

static void ble_forget_peer(void)
{
    memset(g_mid.ble_peer_bda, 0, sizeof(g_mid.ble_peer_bda));
    sync_xq_timer();
}

static void ble_dial_failed(uint8_t reason)
{
    ble_dial_end();
    ble_forget_peer();
    ble_link(0U, reason);
}

static void ble_dial_step(void)
{
    if (g_mid.ble_dial == DIAL_SETTLING) {
        uint8_t scans = (uint8_t)(wiced_bt_ble_get_current_scan_state() != BTM_BLE_SCAN_TYPE_NONE);

        if (scans && ++g_mid.ble_dial_tries < SP1_BLE_SETTLE_TRIES) {
            ble_scan_stop();
            wiced_start_timer(&g_mid.ble_write_timer, SP1_BLE_SETTLE_MS);
            return;
        }
        g_mid.ble_dial_why = scans ? SP1_BLE_LINK_SCANNING : SP1_BLE_LINK_HELD;
        g_mid.ble_dial = DIAL_ASKED;
        wiced_start_timer(&g_mid.ble_write_timer, SP1_BLE_CONNECT_MS);
        wiced_bt_dev_register_hci_trace(on_ble_trace);
        if (!wiced_bt_gatt_le_connect(g_mid.ble_peer_bda, g_mid.ble_dial_type, BLE_CONN_MODE_HIGH_DUTY, WICED_TRUE)) {
            ble_dial_failed(SP1_BLE_LINK_REFUSED);
        }
    } else if (g_mid.ble_dial == DIAL_ASKED) {
        wiced_bt_device_address_t bda;

        bda_copy(bda, g_mid.ble_peer_bda);
        ble_dial_failed(g_mid.ble_dial_why);
        (void)wiced_bt_gatt_cancel_connect(bda, WICED_TRUE);
    }
}

static void ble_connect(const uint8_t *bda, uint8_t type)
{
    int same = bda_same(g_mid.ble_peer_bda, bda);

    if (g_mid.ble_conn_id != 0U) {
        /* one that is still closing or belongs to somebody else is no link for this request */
        emit_ble_link((uint8_t)same, same ? 0U : SP1_BLE_LINK_BUSY);
        return;
    }
    if (g_mid.ble_dial != DIAL_NONE) {
        /* the one on its way answers for a repeat */
        if (!same) {
            emit_ble_link(0U, SP1_BLE_LINK_BUSY);
        }
        return;
    }
    bda_copy(g_mid.ble_peer_bda, bda);
    g_mid.ble_dial = DIAL_SETTLING;
    g_mid.ble_dial_type = type;
    g_mid.ble_dial_tries = 0U;
    wiced_stop_timer(&g_mid.ble_write_timer);
    wiced_start_timer(&g_mid.ble_write_timer, SP1_BLE_SETTLE_MS);
}

static wiced_bt_gatt_status_t ble_discover(wiced_bt_gatt_discovery_type_t type, uint16_t first, uint16_t last)
{
    wiced_bt_gatt_discovery_param_t param;
    wiced_bt_gatt_status_t st;

    memset(&param, 0, sizeof(param));
    param.s_handle = first;
    param.e_handle = last;
    st = wiced_bt_gatt_send_discover(g_mid.ble_conn_id, type, &param);
    return st == WICED_BT_GATT_PENDING ? WICED_BT_GATT_SUCCESS : st;
}

static void ble_discover_chars(void)
{
    wiced_bt_gatt_status_t st;

    g_mid.ble_range_count = 0U;
    g_mid.ble_range_next = 0U;
    st = ble_discover(GATT_DISCOVER_CHARACTERISTICS, 0x0001U, 0xFFFFU);
    if (st != WICED_BT_GATT_SUCCESS) {
        emit_status(SP1_EVT_BLE_DISCOVERED, (uint8_t)st);
    }
}

/* one range at a time, asking for every descriptor there is takes seconds next to a running stream */
static void ble_discover_next(void)
{
    wiced_bt_gatt_status_t st = WICED_BT_GATT_SUCCESS;

    while (g_mid.ble_range_next < g_mid.ble_range_count) {
        const sp1_ble_range_t *r = &g_mid.ble_ranges[g_mid.ble_range_next++];

        if (r->first > r->last) {
            continue;
        }
        st = ble_discover(GATT_DISCOVER_CHARACTERISTIC_DESCRIPTORS, r->first, r->last);
        if (st == WICED_BT_GATT_SUCCESS) {
            return;
        }
        break;
    }
    emit_status(SP1_EVT_BLE_DISCOVERED, (uint8_t)st);
}

/* a declaration sits right before its value and ends the descriptors of the characteristic before */
static void ble_note_char(uint16_t value, uint16_t id)
{
    sp1_ble_range_t *r;
    uint8_t i;

    for (i = 0U; i < g_mid.ble_range_count; i++) {
        r = &g_mid.ble_ranges[i];
        if (value >= r->first && value - 1U <= r->last) {
            r->last = (uint16_t)(value - 2U);
        }
    }
    if ((id == 0x0011U || id == 0x0021U || id == 0x2001U || id == 0x2007U) &&
        g_mid.ble_range_count < SP1_BLE_WATCHED && value != 0xFFFFU) {
        r = &g_mid.ble_ranges[g_mid.ble_range_count++];
        r->first = (uint16_t)(value + 1U);
        r->last = (value > 0xFFFFU - SP1_BLE_DESC_SPAN) ? 0xFFFFU : (uint16_t)(value + SP1_BLE_DESC_SPAN);
    }
}

static void emit_attr(const wiced_bt_gatt_discovery_result_t *res)
{
    const wiced_bt_gatt_char_declaration_t *ch = &res->discovery_data.characteristic_declaration;
    const wiced_bt_gatt_char_descr_info_t *desc = &res->discovery_data.char_descr_info;
    uint8_t evt[BTV2_EVT_BLE_ATTR_LEN] = { 0 };

    if (res->discovery_type == GATT_DISCOVER_CHARACTERISTICS) {
        btv2_wr_le16(&evt[0], ch->val_handle);
        if (ch->char_uuid.len == LEN_UUID_128 && is_zone_uuid(ch->char_uuid.uu.uuid128)) {
            memcpy(&evt[2], &ch->char_uuid.uu.uuid128[12], 2U);
        }
        evt[4] = ch->characteristic_properties;
        ble_note_char(ch->val_handle, btv2_rd_le16(&evt[2]));
    } else if (res->discovery_type == GATT_DISCOVER_CHARACTERISTIC_DESCRIPTORS &&
               desc->type.len == LEN_UUID_16 && desc->type.uu.uuid16 == BTV2_BLE_ID_CCCD) {
        btv2_wr_le16(&evt[0], desc->handle);
        btv2_wr_le16(&evt[2], BTV2_BLE_ID_CCCD);
    } else {
        return;
    }
    emit_evt(SP1_EVT_BLE_ATTR, evt, (uint16_t)sizeof(evt));
}

static void on_gatt_op(const wiced_bt_gatt_operation_complete_t *op)
{
    const wiced_bt_gatt_data_t *val = &op->response_data.att_value;
    uint8_t evt[SP1_CTL_POOL_SIZE];
    uint16_t n;

    if (op->op == GATTC_OPTYPE_WRITE) {
        if (g_mid.ble_write_inflight) {
            g_mid.ble_write_inflight = 0U;
            emit_status(SP1_EVT_BLE_WRITTEN, op->status);
        }
    } else if (op->op == GATTC_OPTYPE_NOTIFICATION || op->op == GATTC_OPTYPE_INDICATION) {
        if (op->op == GATTC_OPTYPE_INDICATION) {
            (void)wiced_bt_gatt_send_indication_confirm(op->conn_id, val->handle);
        }
        if (val->p_data == NULL) {
            return;
        }
        n = (val->len < sizeof(evt) - 2U) ? val->len : (uint16_t)(sizeof(evt) - 2U);
        btv2_wr_le16(&evt[0], val->handle);
        memcpy(&evt[2], val->p_data, n);
        emit_evt(SP1_EVT_BLE_NOTIFY, evt, (uint16_t)(n + 2U));
    }
}

static wiced_bt_gatt_status_t on_gatt_evt(wiced_bt_gatt_evt_t event,
                                          wiced_bt_gatt_event_data_t *p_data)
{
    if (p_data == NULL) {
        return WICED_BT_GATT_INVALID_PDU;
    }
    if (event == GATT_CONNECTION_STATUS_EVT) {
        const wiced_bt_gatt_connection_status_t *c = &p_data->connection_status;

        if (c->transport == BT_TRANSPORT_LE) {
            uint8_t reason = (c->reason > 0xFFU) ? SP1_BLE_LINK_ODD : (uint8_t)c->reason;

            /* nothing was asked yet, so this is the late end of a connect before */
            if (!c->connected && g_mid.ble_dial == DIAL_SETTLING) {
                return WICED_BT_GATT_SUCCESS;
            }
            /* a stack that gives up by itself only says cancelled or nothing at all */
            if (!c->connected && g_mid.ble_dial == DIAL_ASKED && (c->reason == 0U || c->reason > 0xFFU)) {
                reason = g_mid.ble_dial_why;
            }
            ble_dial_end();
            if (!c->connected && c->bd_addr != NULL && bda_same(c->bd_addr, g_mid.ble_peer_bda)) {
                ble_forget_peer();
            }
            if (c->connected && bda_is_zero(g_mid.ble_peer_bda)) {
                /* it came up while the host gave up on it, nobody else would ever close it */
                g_mid.ble_conn_id = c->conn_id;
                (void)wiced_bt_gatt_disconnect(c->conn_id);
            } else {
                ble_link(c->connected ? c->conn_id : 0U, reason);
            }
        }
    } else if (g_mid.ble_conn_id == 0U) {
        return WICED_BT_GATT_SUCCESS;
    } else if (event == GATT_OPERATION_CPLT_EVT && p_data->operation_complete.conn_id == g_mid.ble_conn_id) {
        on_gatt_op(&p_data->operation_complete);
    } else if (event == GATT_DISCOVERY_RESULT_EVT && p_data->discovery_result.conn_id == g_mid.ble_conn_id) {
        emit_attr(&p_data->discovery_result);
    } else if (event == GATT_DISCOVERY_CPLT_EVT && p_data->discovery_complete.conn_id == g_mid.ble_conn_id) {
        const uint8_t st = p_data->discovery_complete.status;

        /* a range without a descriptor ends as not found, the next one still counts */
        if (st == WICED_BT_GATT_SUCCESS ||
            (st == WICED_BT_GATT_NOT_FOUND && p_data->discovery_complete.disc_type == GATT_DISCOVER_CHARACTERISTIC_DESCRIPTORS)) {
            ble_discover_next();
        } else {
            emit_status(SP1_EVT_BLE_DISCOVERED, st);
        }
    }
    return WICED_BT_GATT_SUCCESS;
}

/* one verdict per write, for a command it only says that the stack took it */
static void handle_ble_write(const uint8_t *pay, uint16_t plen, wiced_bt_gatt_write_type_t type)
{
    uint8_t buf[sizeof(wiced_bt_gatt_value_t) + SP1_BLE_MAX_WRITE_LEN];
    wiced_bt_gatt_value_t *val = (wiced_bt_gatt_value_t *)buf;
    uint16_t vlen = (uint16_t)(plen - 2U);
    wiced_bt_gatt_status_t st;

    if (g_mid.ble_conn_id == 0U || plen < 3U) {
        emit_status(SP1_EVT_BLE_WRITTEN, 1U);
        return;
    }
    if (g_mid.ble_write_inflight || (type == GATT_WRITE && g_mid.ble_write_cooldown)) {
        emit_status(SP1_EVT_BLE_WRITTEN, 2U);
        return;
    }
    if (vlen > SP1_BLE_MAX_WRITE_LEN) {
        emit_status(SP1_EVT_BLE_WRITTEN, 3U);
        return;
    }
    memset(val, 0, sizeof(wiced_bt_gatt_value_t));
    val->handle = btv2_rd_le16(&pay[0]);
    val->len = vlen;
    val->auth_req = GATT_AUTH_REQ_NONE;
    memcpy(val->value, &pay[2], vlen);

    st = wiced_bt_gatt_send_write(g_mid.ble_conn_id, type, val);
    if (st != WICED_BT_GATT_SUCCESS && st != WICED_BT_GATT_PENDING) {
        emit_status(SP1_EVT_BLE_WRITTEN, (uint8_t)st);
        return;
    }
    g_mid.ble_writes_sent++;
    if (type == GATT_WRITE) {
        g_mid.ble_write_inflight = 1U;
        g_mid.ble_write_cooldown = 1U;
        wiced_start_timer(&g_mid.ble_write_timer, SP1_BLE_WRITE_MIN_MS);
    } else {
        emit_status(SP1_EVT_BLE_WRITTEN, 0U);
    }
}
#endif

static uint32_t on_hci_rx(uint8_t *data, uint32_t len)
{
    uint16_t op;
    uint16_t plen;
    const uint8_t *pay;
    wiced_bt_dev_inq_parms_t inq;
    wiced_bt_device_address_t bda;

    if (data == NULL) {
        return WICED_ERROR;
    }
    if (len < 4U || btv2_rd_le16(&data[2]) + 4U > len) {
        wiced_transport_free_buffer(data);
        return WICED_ERROR;
    }
    op = btv2_rd_le16(&data[0]);
    plen = btv2_rd_le16(&data[2]);
    pay = &data[4];

    switch (op) {
    case SP1_CMD_MISC_GET_VERSION:
        emit_version();
        break;

    case SP1_CMD_PUSH_BOND:
        if (plen >= BTV2_CMD_PUSH_BOND_MIN_LEN && pay[0] < BTV2_MAX_BONDS) {
            sp1_bond_entry_t *b = &g_mid.bonds[pay[0]];
            memcpy(b, pay + 1U, offsetof(sp1_bond_entry_t, key_type));
            b->key_type = (plen >= (BTV2_CMD_PUSH_BOND_MIN_LEN + 1U)) ? pay[23] : 0U;
            b->valid = 1U;
            emit_status(SP1_EVT_AUDIO_STATUS, 0U);
        } else {
            emit_status(SP1_EVT_AUDIO_STATUS, 1U);
        }
        break;

    case SP1_CMD_INQUIRY:
        if (plen >= 1U && pay[0] != 0U) {
            if (g_mid.src_streaming && g_mid.snk_streaming) {
                emit_status(SP1_EVT_INQUIRY_COMPLETE, 1U);
                break;
            }
            /* one already runs and reports its end, a second start would only be refused */
            if (g_mid.inq_active && !wiced_is_timer_in_use(&g_mid.inq_timer)) {
                break;
            }
            memset(&inq, 0, sizeof(inq));
            inq.mode = BTM_GENERAL_INQUIRY;
            inq.duration = 5U;
            inq.filter_cond_type = BTM_CLR_INQUIRY_FILTER;
            wiced_stop_timer(&g_mid.inq_timer);
            g_mid.inq_active = 1U;
            if (wiced_bt_start_inquiry(&inq, on_inquiry_result) != WICED_BT_PENDING) {
                g_mid.inq_active = 0U;
                emit_status(SP1_EVT_INQUIRY_COMPLETE, 1U);
            }
        } else if (g_mid.inq_active) {
            stop_inquiry();
        } else {
            emit_status(SP1_EVT_INQUIRY_COMPLETE, 0U);
        }
        break;

    case SP1_CMD_SET_SCAN:
        if (plen >= 1U) {
            uint16_t dur_s = (plen >= 3U) ? btv2_rd_le16(&pay[1]) : SP1_SCAN_MAX_SECONDS;
            if (dur_s == 0U || dur_s > SP1_SCAN_MAX_SECONDS) {
                dur_s = SP1_SCAN_MAX_SECONDS;
            }
            if (pay[0] != 0U) {
                g_mid.user_disc_req = 1U;
                wiced_start_timer(&g_mid.disc_timer, dur_s);
                /* a bonded headset keeps its head start unless somebody asked for the phone */
                if (!g_mid.bonds[BTV2_BOND_SLOT_HEADSET].valid || (plen >= 4U && pay[3] != 0U)) {
                    open_to_phone();
                }
                open_disc();
            } else {
                close_disc();
            }
        }
        break;

    case SP1_CMD_SRC_CONNECT:
        if (plen >= 6U && !g_mid.src_connect_pending && !src_negotiating() && g_mid.src_lcid == 0U) {
            set_peer(LINK_SRC, pay);
            if (g_mid.inq_active) {
                g_mid.src_connect_pending = 1U;
                stop_inquiry();
            } else {
                connect_src();
            }
        }
        break;

    case SP1_CMD_SRC_DISCONNECT:
        g_mid.src_using_xq = 0U;
        g_mid.src_switch = SWITCH_NONE;
        g_mid.src_resume = 0U;
        g_mid.src_starting = (g_mid.src_starting > START_QUEUED) ? START_DROPPED : START_NONE;
        if (g_mid.src_handle != 0U && g_mid.src_lcid != 0U) {
            /* the end of the whole connection names its peer and needs no turn */
            if (!g_mid.src_closing && (g_mid.src_close_owed || src_close() != AVDT_SUCCESS)) {
                hang_up(LINK_SRC);
            }
        } else {
            int had_link = src_negotiating();

            g_mid.src_connect_pending = 0U;
            src_stop_negotiating();
            if (had_link && !bda_is_zero(g_mid.src_peer_bda)) {
                hang_up(LINK_SRC);
            }
        }
        break;

    case SP1_CMD_SRC_START:
        /* the end of a running close tells the host how it goes on, a codec change starts by itself */
        if (g_mid.src_handle != 0U && g_mid.src_lcid != 0U && !g_mid.src_closing && g_mid.src_starting == START_NONE) {
            if (g_mid.src_switch != SWITCH_NONE) {
                g_mid.src_resume = 1U;
            } else {
                src_ask_start();
            }
        }
        break;

    case SP1_CMD_SRC_STOP:
        if (g_mid.src_starting == START_QUEUED) {
            g_mid.src_starting = START_NONE;
        }
        g_mid.src_resume = 0U;
        if (g_mid.src_handle != 0U && g_mid.src_streaming) {
            uint8_t h = g_mid.src_handle;
            wiced_bt_avdt_suspend_req(&h, 1U);
        }
        break;

    case SP1_CMD_SNK_CONNECT:
        if (plen >= 6U) {
            bda_copy(bda, pay);
            wiced_bt_avdt_connect_req(bda, BTM_SEC_NONE, on_avdt_ctrl);
        }
        break;

    case SP1_CMD_SNK_DISCONNECT:
        if (g_mid.active_snk_handle != 0U &&
            wiced_bt_avdt_close_req(g_mid.active_snk_handle) != AVDT_SUCCESS) {
            hang_up(LINK_SNK);
        }
        break;

    case SP1_CMD_SRC_SET_CODEC:
        if (plen >= 1U && pay[0] <= (uint8_t)SP1_SRC_MODE_FORCE_XQ) {
            g_mid.src_mode = pay[0];
            emit_status(SP1_EVT_AUDIO_STATUS, 0U);
        } else {
            emit_status(SP1_EVT_AUDIO_STATUS, 1U);
        }
        break;

    case SP1_CMD_SNK_DELAY_REPORT:
        if (plen >= 2U) {
            g_mid.snk_delay_val = btv2_rd_le16(&pay[0]);
            if (g_mid.active_snk_handle != 0U && g_mid.snk_delay_rpt_on) {
                wiced_bt_avdt_delay_report(g_mid.active_snk_handle,
                                           g_mid.snk_peer_seid,
                                           g_mid.snk_delay_val);
            }
            emit_status(SP1_EVT_AUDIO_STATUS, 0U);
        }
        break;

    case SP1_CMD_FLOW_CTRL:
        if (plen >= 1U) {
            uint32_t key = sp1_irq_save();
            if (pay[0] == BTV2_FLOW_XOFF) {
                g_mid.tx_xoff = 1U;
                g_mid.tx_xoff_hits++;
                sp1_irq_restore(key);
            } else {
                g_mid.tx_xoff = 0U;
                sp1_irq_restore(key);
                drain_tx_ring();
            }
        }
        break;

    case SP1_CMD_GET_STATS:
        emit_stats();
        break;

    case SP1_CMD_AVRC_CT_CONNECT:
        if (plen >= 6U && g_mid.avrc_src_handle == SP1_NO_AVRC) {
            open_avrc(&g_mid.avrc_src_handle, pay, AVRC_CONN_INITIATOR);
        }
        break;

    case SP1_CMD_AVRC_CT_DISCONNECT:
        if (g_mid.avrc_src_handle != SP1_NO_AVRC) {
            wiced_bt_avrc_close(g_mid.avrc_src_handle);
        }
        break;

    case SP1_CMD_AVRC_CT_PLAY:
    case SP1_CMD_AVRC_CT_STOP:
    case SP1_CMD_AVRC_CT_PAUSE:
    case SP1_CMD_AVRC_CT_NEXT:
    case SP1_CMD_AVRC_CT_PREV:
    case SP1_CMD_AVRC_CT_VOL_UP:
    case SP1_CMD_AVRC_CT_VOL_DOWN: {
        uint8_t oid = avrc_op_for_cmd(op);
        uint8_t lbl = next_label();

        if (!g_mid.avrc_snk_up) {
            break;
        }
        send_avrc_pass(g_mid.avrc_snk_handle, lbl, oid, AVRC_STATE_PRESS);
        send_avrc_pass(g_mid.avrc_snk_handle, lbl, oid, AVRC_STATE_RELEASE);
        break;
    }

    case SP1_CMD_AVRC_CT_VOL_LEVEL:
        if (plen >= 3U) {
            uint8_t vol = btv2_pct_to_vol(pay[2]);
            uint8_t tag = (plen >= BTV2_CMD_AVRC_VOL_LEN) ? pay[3] : 0U;

            if (!g_mid.avrc_src_up || btv2_rd_le16(&pay[0]) != g_mid.avrc_src_handle) {
                emit_vol_verdict(BTV2_VOL_REFUSED, tag);
            } else if (g_mid.vol_pending) {
                drop_next_vol();
                g_mid.vol_next = vol;
                g_mid.vol_next_tag = tag;
            } else {
                send_vol(vol, tag);
            }
        }
        break;

    case SP1_CMD_AVRC_TG_VOL_LEVEL:
        /* a level for a phone that is gone says nothing to the next one, not even on the same handle */
        if (plen >= BTV2_CMD_AVRC_VOL_LEN && g_mid.avrc_snk_up &&
            btv2_rd_le16(&pay[0]) == g_mid.avrc_snk_handle && pay[3] == g_mid.avrc_snk_gen) {
            g_mid.phone_vol = btv2_pct_to_vol(pay[2]);
            answer_phone();
        }
        break;

    case SP1_CMD_AVRC_TG_CONNECT:
        if (plen >= 6U && g_mid.avrc_snk_handle == SP1_NO_AVRC) {
            open_avrc(&g_mid.avrc_accept[0], pay, AVRC_CONN_ACCEPTOR);
            g_mid.avrc_snk_handle = g_mid.avrc_accept[0];
        }
        break;

    case SP1_CMD_AVRC_TG_DISCONNECT:
        if (g_mid.avrc_snk_handle != SP1_NO_AVRC) {
            wiced_bt_avrc_close(g_mid.avrc_snk_handle);
        }
        break;

#if SP1_ENABLE_BLE_CENTRAL
    case SP1_CMD_BLE_SCAN:
        if (plen >= 1U && pay[0] != 0U) {
            memset(g_mid.ble_seen, 0, sizeof(g_mid.ble_seen));
            g_mid.ble_seen_next = 0U;
            /* repeats have to get through, a headset may let go of its phone while we listen */
            wiced_bt_ble_scan(BTM_BLE_SCAN_TYPE_HIGH_DUTY, WICED_FALSE, on_ble_scan);
        } else {
            ble_scan_stop();
        }
        break;
    case SP1_CMD_BLE_CONNECT:
        if (plen >= 7U) {
            ble_connect(pay, pay[6]);
        }
        break;
    case SP1_CMD_BLE_DISCONNECT:
        ble_scan_stop();
        if (g_mid.ble_conn_id != 0U) {
            wiced_bt_gatt_disconnect(g_mid.ble_conn_id);
        } else if (g_mid.ble_dial == DIAL_ASKED) {
            (void)wiced_bt_gatt_cancel_connect(g_mid.ble_peer_bda, WICED_TRUE);
        }
        ble_dial_end();
        ble_forget_peer();
        break;
    case SP1_CMD_BLE_DISCOVER:
        if (g_mid.ble_conn_id != 0U) {
            ble_discover_chars();
        }
        break;
    case SP1_CMD_BLE_WRITE:
        handle_ble_write(pay, plen, GATT_WRITE);
        break;
    case SP1_CMD_BLE_WRITE_CMD:
        handle_ble_write(pay, plen, GATT_WRITE_NO_RSP);
        break;
#endif

    default:
        break;
    }

    wiced_transport_free_buffer(data);
    return WICED_SUCCESS;
}

static const wiced_transport_cfg_t g_transport_cfg = {
    .type = WICED_TRANSPORT_UART,
    .cfg = {
        .uart_cfg = {
            .mode = WICED_TRANSPORT_UART_HCI_MODE,
            .baud_rate = SP1_UART_BAUD,
        },
    },
    .rx_buff_pool_cfg = {
        .buffer_size = SP1_RX_POOL_SIZE,
        .buffer_count = SP1_RX_POOL_COUNT,
    },
    .p_status_handler = NULL,
    .p_data_handler = on_hci_rx,
    .p_tx_complete_cback = on_tx_complete,
};

static void register_avdt_endpoints(void)
{
    wiced_bt_avdt_reg_t reg;
    wiced_bt_avdt_cs_t cs;
    wiced_bt_a2d_sbc_cie_t sbc_caps;
    wiced_bt_a2d_m24_cie_t aac_caps;

    memset(&reg, 0, sizeof(reg));
    reg.ctrl_mtu = 672U;
    reg.ret_tout = 4U;
    reg.sig_tout = SP1_SIG_SECONDS;
    reg.idle_tout = 10U;
    wiced_bt_avdt_register(&reg, on_avdt_ctrl);

    /* sep 1: a2dp sink sbc (44.1 / 48 khz, delay reporting, compressed passthrough) */
    memset(&cs, 0, sizeof(cs));
    memset(&sbc_caps, 0, sizeof(sbc_caps));
    sbc_caps.samp_freq = A2D_SBC_IE_SAMP_FREQ_44 | A2D_SBC_IE_SAMP_FREQ_48;
    sbc_caps.ch_mode = A2D_SBC_IE_CH_MD_MONO | A2D_SBC_IE_CH_MD_DUAL |
                       A2D_SBC_IE_CH_MD_STEREO | A2D_SBC_IE_CH_MD_JOINT;
    sbc_caps.block_len = A2D_SBC_IE_BLOCKS_4 | A2D_SBC_IE_BLOCKS_8 |
                         A2D_SBC_IE_BLOCKS_12 | A2D_SBC_IE_BLOCKS_16;
    sbc_caps.num_subbands = A2D_SBC_IE_SUBBAND_4 | A2D_SBC_IE_SUBBAND_8;
    sbc_caps.alloc_mthd = A2D_SBC_IE_ALLOC_MD_S | A2D_SBC_IE_ALLOC_MD_L;
    sbc_caps.min_bitpool = SP1_SBC_MIN_BITPOOL;
    sbc_caps.max_bitpool = SP1_SBC_MAX_BITPOOL;
    cs.tsep = AVDT_TSEP_SNK;
    cs.media_type = AVDT_MEDIA_AUDIO;
    cs.cfg.psc_mask = AVDT_PSC_TRANS | AVDT_PSC_DELAY_RPT;
    cs.cfg.num_codec = 1U;
    wiced_bt_a2d_bld_sbc_info(AVDT_MEDIA_AUDIO, &sbc_caps, cs.cfg.codec_info);
    cs.p_ctrl_cback = on_avdt_ctrl;
    cs.p_data_cback = on_snk_data;
    wiced_bt_avdt_create_stream(&g_mid.snk_sbc_handle, &cs);

    /* sep 2: a2dp sink mpeg-2/4 aac-lc (44.1 / 48 khz stereo vbr, delay reporting) */
    memset(&cs, 0, sizeof(cs));
    memset(&aac_caps, 0, sizeof(aac_caps));
    aac_caps.obj_type = A2D_M24_IE_OBJ_2LC | A2D_M24_IE_OBJ_4LC;
    aac_caps.samp_freq = A2D_M24_IE_SAMP_FREQ_44 | A2D_M24_IE_SAMP_FREQ_48;
    aac_caps.chnl = A2D_M24_IE_CHNL_2;
    aac_caps.vbr = A2D_M24_IE_VBR_MSK;
    aac_caps.bitrate = 264000U;
    cs.tsep = AVDT_TSEP_SNK;
    cs.media_type = AVDT_MEDIA_AUDIO;
    cs.cfg.psc_mask = AVDT_PSC_TRANS | AVDT_PSC_DELAY_RPT;
    cs.cfg.num_codec = 1U;
    wiced_bt_a2d_bld_m24info(AVDT_MEDIA_AUDIO, &aac_caps, cs.cfg.codec_info);
    cs.p_ctrl_cback = on_avdt_ctrl;
    cs.p_data_cback = on_snk_data;
    wiced_bt_avdt_create_stream(&g_mid.snk_aac_handle, &cs);

    /* sep 3: a2dp source (i2s 48 khz -> rom sbc encoder: xq dual-ch or js51) */
    memset(&cs, 0, sizeof(cs));
    build_src_sbc_cfg(0U, SP1_SBC_JS_BP_MAX, &g_mid.src_sbc_cfg, cs.cfg.codec_info);
    sbc_caps = g_mid.src_sbc_cfg;
    sbc_caps.ch_mode |= A2D_SBC_IE_CH_MD_DUAL;
    wiced_bt_a2d_bld_sbc_info(AVDT_MEDIA_AUDIO, &sbc_caps, cs.cfg.codec_info);
    cs.tsep = AVDT_TSEP_SRC;
    cs.media_type = AVDT_MEDIA_AUDIO;
    cs.cfg.psc_mask = AVDT_PSC_TRANS;
    cs.cfg.num_codec = 1U;
    cs.p_ctrl_cback = on_avdt_ctrl;
    wiced_bt_avdt_create_stream(&g_mid.src_handle, &cs);
}

/* a stranger that pairs in the open window is a phone, even while the headset slot is still empty */
static uint8_t bond_slot(const uint8_t bda[6])
{
    if (is_peer(LINK_SRC, bda)) {
        return BTV2_BOND_SLOT_HEADSET;
    }
    if (is_peer(LINK_SNK, bda)) {
        return BTV2_BOND_SLOT_PHONE;
    }
    return is_headset(bda) ? BTV2_BOND_SLOT_HEADSET : BTV2_BOND_SLOT_PHONE;
}

static void set_identity(void)
{
    /* no 0x110a here, a seat that reads a source takes us for a phone, the sdp record still has it */
    static const uint8_t services[] = {
        7U, BT_EIR_COMPLETE_16BITS_UUID_TYPE, 0x0BU, 0x11U, 0x0CU, 0x11U, 0x0EU, 0x11U
    };
    const uint8_t *name = sp1_mid_cfg_settings.device_name;
    uint8_t eir[2U + SP1_EIR_NAME_MAX + sizeof(services)];
    uint8_t n;

    wiced_bt_set_device_class((uint8_t[]){ 0x24, 0x04, 0x18 });
    wiced_bt_dev_set_local_name((char *)name);
    for (n = 0U; n < SP1_EIR_NAME_MAX && name[n] != 0U; n++) {
        eir[2U + n] = name[n];
    }
    eir[0] = (uint8_t)(n + 1U);
    eir[1] = BT_EIR_COMPLETE_LOCAL_NAME_TYPE;
    memcpy(&eir[2U + n], services, sizeof(services));
    wiced_bt_dev_write_eir(eir, (uint16_t)(2U + n + sizeof(services)));
}

static wiced_result_t on_bt_mgmt(wiced_bt_management_evt_t event,
                                 wiced_bt_management_evt_data_t *p_data)
{
    /* the last two are periodic */
    static const struct {
        wiced_timer_t *timer;
        wiced_timer_callback_t expired;
    } timers[] = {
        { &g_mid.inq_timer, on_inq_timer },
        { &g_mid.role_timer, on_role_timer },
        { &g_mid.vol_timer, on_vol_timer },
        { &g_mid.ask_timer, on_ask_timer },
        { &g_mid.src_timer, on_src_timer },
        { &g_mid.snk_timer, on_snk_timer },
        { &g_mid.xq_timer, on_xq_timer },
    };
    uint8_t evt[24];
    uint8_t i;
    uint8_t slot;

    switch (event) {
    case BTM_ENABLED_EVT:
        /* 48 mhz uses pmu_clk_feature_notify and keeps irqs enabled;
         * 96 mhz disables all irqs in wiced_hal_cpu_clk_lib.a so is burst-only
         */
        wiced_update_cpu_clock(WICED_TRUE, WICED_CPU_CLK_48MHZ);
        wiced_bt_sdp_db_init((uint8_t *)sp1_mid_sdp_db, sp1_mid_sdp_db_size);
        wiced_audio_buffer_initialize(sp1_mid_audio_buf_config);
        g_mid.tx_pool = wiced_transport_create_buffer_pool(BTV2_TX_POOL_SLOT_SIZE,
                                                           BTV2_TX_POOL_SLOTS);
        g_mid.ctl_pool = wiced_transport_create_buffer_pool(SP1_CTL_POOL_SIZE,
                                                            SP1_CTL_POOL_COUNT);
        wiced_init_timer(&g_mid.disc_timer, on_disc_timer, 0U, WICED_SECONDS_TIMER);
        wiced_init_timer(&g_mid.ble_write_timer, on_ble_write_timer, 0U,
                         WICED_MILLI_SECONDS_TIMER);
        register_avdt_endpoints();
#if SP1_ENABLE_BLE_CENTRAL
        wiced_bt_gatt_register(on_gatt_evt);
#endif
        for (i = 0U; i < sizeof(timers) / sizeof(timers[0]); i++) {
            wiced_init_timer(timers[i].timer, timers[i].expired, 0U,
                             (i < 5U) ? WICED_MILLI_SECONDS_TIMER : WICED_MILLI_SECONDS_PERIODIC_TIMER);
        }
        set_identity();
        set_visible(BTM_NON_DISCOVERABLE);
        wiced_init_timer(&g_mid.phone_timer, on_phone_timer, 0U, WICED_SECONDS_TIMER);
        set_pageable(BTM_NON_CONNECTABLE);
        wiced_start_timer(&g_mid.phone_timer, SP1_HEADSET_FIRST_SECONDS);
        emit_version();
        emit_status(SP1_EVT_DEVICE_STARTED, 0U);
        break;

    case BTM_PAIRING_IO_CAPABILITIES_BR_EDR_REQUEST_EVT:
        if (p_data != NULL) {
            p_data->pairing_io_capabilities_br_edr_request.local_io_cap = BTM_IO_CAPABILITIES_NONE;
            p_data->pairing_io_capabilities_br_edr_request.oob_data = BTM_OOB_NONE;
            p_data->pairing_io_capabilities_br_edr_request.auth_req =
                BTM_AUTH_SINGLE_PROFILE_GENERAL_BONDING_NO;
        }
        break;

    case BTM_PIN_REQUEST_EVT:
        /* seats and cars without simple pairing, under the same rule as the confirmation below */
        if (p_data != NULL && p_data->pin_request.bd_addr != NULL) {
            uint8_t *peer = *p_data->pin_request.bd_addr;

            wiced_bt_dev_pin_code_reply(peer, (is_headset(peer) || g_mid.user_disc_req) ? WICED_BT_SUCCESS : WICED_BT_ERROR,
                                        4U, (uint8_t *)"0000");
        }
        break;

    case BTM_USER_CONFIRMATION_REQUEST_EVT:
        /* no display: pair only with the headset we page or inside the pairing window */
        if (p_data != NULL) {
            uint8_t *peer = p_data->user_confirmation_request.bd_addr;
            uint8_t ours = (uint8_t)is_headset(peer);
            wiced_bt_dev_confirm_req_reply((ours || g_mid.user_disc_req) ? WICED_BT_SUCCESS : WICED_BT_ERROR,
                                           peer);
        }
        break;

    case BTM_PAIRING_COMPLETE_EVT:
        if (p_data != NULL) {
            bda_copy(evt, p_data->pairing_complete.bd_addr);
            evt[6] = p_data->pairing_complete.pairing_complete_info.br_edr.status;
            emit_evt(SP1_EVT_PAIRING_COMPLETE, evt, 7U);
            if (evt[6] == 0U && !is_headset(evt)) {
                close_disc();
            }
        }
        break;

    case BTM_PAIRED_DEVICE_LINK_KEYS_UPDATE_EVT:
        if (p_data != NULL) {
            sp1_bond_entry_t *b;

            slot = bond_slot(p_data->paired_device_link_keys_update.bd_addr);
            b = &g_mid.bonds[slot];
            bda_copy(b->bda, p_data->paired_device_link_keys_update.bd_addr);
            memcpy(b->link_key, p_data->paired_device_link_keys_update.key_data.br_edr_key, 16U);
            b->key_type = p_data->paired_device_link_keys_update.key_data.br_edr_key_type;
            b->valid = 1U;
            evt[0] = slot;
            memcpy(&evt[1], b, offsetof(sp1_bond_entry_t, valid));
            emit_evt(SP1_EVT_NVRAM_DATA, evt, 24U);
        }
        break;

    case BTM_PAIRED_DEVICE_LINK_KEYS_REQUEST_EVT:
        if (p_data != NULL) {
            for (i = 0U; i < BTV2_MAX_BONDS; i++) {
                if (g_mid.bonds[i].valid &&
                    bda_same(g_mid.bonds[i].bda,
                             p_data->paired_device_link_keys_request.bd_addr)) {
                    /* the stack takes the whole record, with the le address type and keys we have none of */
                    memset(&p_data->paired_device_link_keys_request.key_data, 0,
                           sizeof(p_data->paired_device_link_keys_request.key_data));
                    memcpy(p_data->paired_device_link_keys_request.key_data.br_edr_key,
                           g_mid.bonds[i].link_key, 16U);
                    p_data->paired_device_link_keys_request.key_data.br_edr_key_type =
                        g_mid.bonds[i].key_type;
                    return WICED_BT_SUCCESS;
                }
            }
        }
        return WICED_BT_ERROR;

    default:
        break;
    }
    return WICED_BT_SUCCESS;
}

void wiced_bt_app_start(void)
{
    memset(&g_mid, 0, sizeof(g_mid));
    g_mid.snk_delay_val = SP1_DEFAULT_DELAY;
    g_mid.src_mode = SP1_SRC_MODE_AUTO;
    g_mid.avrc_src_handle = g_mid.avrc_snk_handle = SP1_NO_AVRC;
    g_mid.avrc_accept[0] = g_mid.avrc_accept[1] = SP1_NO_AVRC;
    g_mid.notif_vol = g_mid.vol_sent = g_mid.vol_next = g_mid.vol_late = SP1_NO_VOLUME;
    forget_phone();
    wiced_transport_init(&g_transport_cfg);
    wiced_bt_stack_init(on_bt_mgmt, &sp1_mid_cfg_settings, sp1_mid_cfg_buf_pools);
}

/* the sdk setup asks for no change to any pool, its own version of this only adds debug strings */
void wiced_memory_pre_init(WICED_MEM_PRE_INIT_CONTROL *mem_pre_init)
{
    (void)mem_pre_init;
}

ATTRIBUTE((section(".spar_setup")))
void SPAR_APP_SETUP(void)
{
    extern void (*wiced_bt_app_pre_init)(void);
    wiced_bt_app_pre_init = wiced_bt_app_start;
}
