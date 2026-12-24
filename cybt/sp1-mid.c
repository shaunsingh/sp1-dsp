/* sp1 cyw20706a2 dual-role a2dp sink+source middleman firmware
 * volatile ram-boot only, compressed sink passthrough over 1 mbaud uart0
 * source encodes i2s 48 khz pcm via rom sbc encoder (sbc-xq -> js51 fallback)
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
#include "wiced_timer.h"
#include "wiced_transport.h"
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
#define SP1_SBC_XQ_BP_MAX           38U /* dual ch 48 khz: 164 B/fr = 492 kbps */
#define SP1_SBC_XQ_BP_MIN           35U /* dual ch 48 khz: 152 B/fr = 456 kbps */
#define SP1_SBC_JS_BP_MAX           51U /* joint stereo 48 khz: 115 B/fr = 345 kbps */
#define SP1_FORBIDDEN_SEID          9U
#define SP1_EIR_LEN                 240U
#define SP1_ADV_LEN                 62U

#define SP1_MAX_DISCOVER_SEPS       8U
/* avdtp delay reports count tenths of a millisecond on the wire and the rom call passes the value through
 * 200 ms input buffer, 65 ms i2s and encoder queue, 139 ms headset
 */
#define SP1_DEFAULT_DELAY           4040U
#define SP1_HEADSET_FIRST_SECONDS   8U
#define SP1_BLE_WRITE_MIN_MS        100U
#define SP1_BLE_MAX_WRITE_LEN       244U
#define SP1_SCAN_MAX_SECONDS        120U
/* the sdk does not promise a callback for a cancelled inquiry */
#define SP1_INQ_STOP_MS             200U
#define SP1_EIR_NAME_MAX            31U
/* control channels are numbered from zero */
#define SP1_NO_AVRC                 0xFFU

typedef enum {
    SP1_SRC_MODE_AUTO_XQ = 0,
    SP1_SRC_MODE_FORCE_JS51 = 1,
    SP1_SRC_MODE_FORCE_XQ = 2,
} sp1_src_mode_t;

typedef struct {
    wiced_bt_device_address_t bda;
    uint8_t link_key[16];
    uint8_t key_type;
    uint8_t valid;
} sp1_bond_entry_t;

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

typedef struct {
    uint8_t snk_sbc_handle;
    uint8_t snk_aac_handle;
    uint8_t src_handle;
    uint8_t active_snk_handle;
    uint8_t active_snk_codec; /* btv2 codec id: 1 sbc, 2 aac-latm */
    uint8_t active_snk_rate;  /* btv2 rate id: 1 44.1k, 2 48k */
    uint8_t snk_delay_rpt_on;
    uint8_t snk_peer_seid;
    uint8_t snk_need_start;
    uint8_t snk_streaming;
    uint16_t snk_delay_val;
    uint16_t snk_seq;

    uint8_t src_mode;
    uint8_t src_neg_mode; /* mode the running negotiation started with */
    uint8_t src_using_xq;
    uint8_t src_xq_retried;
    uint8_t src_xq_fail_valid;
    uint8_t src_connecting;
    uint8_t src_discovering;
    uint8_t src_probing;
    uint8_t src_probe_idx;
    uint8_t src_probe_fallback;
    uint8_t src_sep_count;
    uint8_t src_remote_seid;
    uint8_t src_streaming;
    uint8_t src_open_pending;
    uint8_t src_connect_pending;
    uint8_t src_bp;
    uint16_t src_lcid;
    wiced_bt_device_address_t snk_peer_bda;
    wiced_bt_device_address_t src_peer_bda;
    wiced_bt_device_address_t src_xq_fail_bda;
    wiced_bt_a2d_sbc_cie_t src_sbc_cfg;
    wiced_bt_avdt_sep_info_t disc_seps[SP1_MAX_DISCOVER_SEPS];
    sp1_peer_sep_t peer_seps[SP1_MAX_DISCOVER_SEPS];
    wiced_bt_avdt_cfg_t peer_cap;

    uint8_t avrc_snk_handle;
    uint8_t avrc_accept[2];
    uint8_t avrc_src_handle;
    uint8_t avrc_label;
    uint8_t vol_pending;
    uint8_t vol_label;

    uint8_t scan_paused_for_dual;
    uint8_t phone_open;
    uint8_t user_disc_req;
    uint8_t inq_active;

    uint16_t ble_conn_id;
    uint8_t ble_write_inflight;
    uint8_t ble_write_cooldown;
    wiced_timer_t ble_write_timer;
    wiced_timer_t disc_timer;
    wiced_timer_t phone_timer;
    wiced_timer_t inq_timer;

    sp1_bond_entry_t bonds[BTV2_MAX_BONDS];

    wiced_transport_buffer_pool_t *tx_pool;
    wiced_transport_buffer_pool_t *ctl_pool;
    sp1_tx_slot_t tx_ring[BTV2_TX_POOL_SLOTS];
    uint8_t tx_head;
    uint8_t tx_tail;
    uint8_t tx_count;
    uint8_t tx_inflight;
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
} sp1_mid_state_t;

extern const wiced_bt_cfg_settings_t sp1_mid_cfg_settings;
extern const wiced_bt_cfg_buf_pool_t sp1_mid_cfg_buf_pools[WICED_BT_CFG_NUM_BUF_POOLS];
extern const wiced_bt_audio_config_buffer_t sp1_mid_audio_buf_config;
extern const uint8_t sp1_mid_sdp_db[];
extern const uint16_t sp1_mid_sdp_db_size;

static sp1_mid_state_t g_mid;

static inline uint32_t sp1_irq_save(void)
{
    uint32_t primask;

    __asm__ volatile("mrs %0, primask\ncpsid i" : "=r"(primask) :: "memory");
    return primask;
}

static inline void sp1_irq_restore(uint32_t primask)
{
    __asm__ volatile("msr primask, %0" :: "r"(primask) : "memory");
}

static int bda_is_zero(const uint8_t bda[6])
{
    return (bda[0] | bda[1] | bda[2] | bda[3] | bda[4] | bda[5]) == 0;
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

    memcpy(&buf[0], bda, 6U);
    btv2_wr_le16(&buf[6], handle);
    buf[8] = status;
    buf[9] = codec;
    emit_evt(SP1_EVT_AUDIO_CONNECTED, buf, (uint16_t)sizeof(buf));
}

static void emit_avrc_connected(uint16_t opcode, const uint8_t bda[6],
                                uint8_t status, uint16_t handle)
{
    uint8_t buf[BTV2_EVT_AVRC_CONN_LEN];

    if (bda != NULL) {
        memcpy(&buf[0], bda, 6U);
    } else {
        memset(&buf[0], 0, 6U);
    }
    buf[6] = status;
    btv2_wr_le16(&buf[7], handle);
    emit_evt(opcode, buf, (uint16_t)sizeof(buf));
}

static void emit_version(void)
{
    static const uint8_t groups[] = {
        0x00U,
#if SP1_ENABLE_BLE_CENTRAL
        0x02U,
#endif
        0x05U, 0x07U, 0x11U, 0x14U, 0xFFU
    };
    uint8_t buf[BTV2_EVT_VERSION_LEN];
    uint8_t i;

    memset(buf, 0, sizeof(buf));
    buf[0] = BTV2_VERSION;
    buf[1] = 2U;
    buf[2] = 0U;
    buf[3] = BTV2_MAX_PATCHES;
    buf[4] = BTV2_TOTAL_PATCHES;
    btv2_wr_le16(&buf[5], BTV2_MAX_PAYLOAD);
    buf[7] = 0x03U; /* bit0: sbc-xq, bit1: delay reporting */
#if SP1_ENABLE_BLE_CENTRAL
    buf[7] |= 0x04U; /* bit2: ble central */
#endif
    for (i = 0U; i < sizeof(groups); i++) {
        buf[11U + (groups[i] >> 3)] |= (uint8_t)(1U << (groups[i] & 7U));
    }
    emit_evt(SP1_EVT_MISC_VERSION, buf, (uint16_t)sizeof(buf));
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
    btv2_wr_le32(&buf[24], g_mid.ble_writes_sent);
    btv2_wr_le32(&buf[28], g_mid.cap_probes);
    buf[32] = g_mid.active_snk_codec;
    buf[33] = g_mid.active_snk_rate;
    buf[34] = (uint8_t)((g_mid.src_streaming ? 1U : 0U) |
                        (g_mid.src_using_xq ? 2U : 0U) |
                        (g_mid.snk_streaming ? 4U : 0U) |
                        (tx_xoff ? 8U : 0U));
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
            if (wiced_transport_get_buffer_count(g_mid.tx_pool) == 0U) {
                key = sp1_irq_save();
                break;
            }
            dst = (uint8_t *)wiced_transport_allocate_buffer(g_mid.tx_pool);
            if (dst == NULL) {
                key = sp1_irq_save();
                break;
            }

            key = sp1_irq_save();
            if (g_mid.tx_xoff || g_mid.tx_count == 0U || g_mid.tx_inflight >= BTV2_TX_POOL_SLOTS) {
                sp1_irq_restore(key);
                wiced_transport_free_buffer(dst);
                key = sp1_irq_save();
                break;
            }
            slot = &g_mid.tx_ring[g_mid.tx_head];
            len = slot->len;
            if (len < BTV2_HDR_LEN || len > BTV2_MAX_FRAME_LEN) {
                slot->len = 0U;
                g_mid.tx_head = (uint8_t)((g_mid.tx_head + 1U) % BTV2_TX_POOL_SLOTS);
                g_mid.tx_count--;
                g_mid.tx_drops++;
                g_mid.tx_discontinuity = 1U;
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
            slot->len = 0U;
            g_mid.tx_head = (uint8_t)((g_mid.tx_head + 1U) % BTV2_TX_POOL_SLOTS);
            g_mid.tx_count--;
            g_mid.tx_inflight++;
            sp1_irq_restore(key);

            if (wiced_transport_send_buffer(SP1_EVT_AUDIO_DATA, dst, len) != WICED_SUCCESS) {
                /* wiced_trans_send frees dst on failure */
                key = sp1_irq_save();
                if (g_mid.tx_inflight > 0U) {
                    g_mid.tx_inflight--;
                }
                g_mid.tx_drops++;
                g_mid.tx_discontinuity = 1U;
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

static void on_snk_data(uint8_t handle, BT_HDR *p_pkt, uint32_t time_stamp, uint8_t m_pt)
{
    uint16_t pay_len;
    uint8_t flags = 0U;
    uint8_t hdr_bytes[BTV2_HDR_LEN];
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

    pay_len = p_pkt->len;
    if (pay_len > BTV2_MAX_PAYLOAD) {
        key = sp1_irq_save();
        g_mid.tx_drops++;
        g_mid.tx_discontinuity = 1U;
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
            g_mid.tx_drops++;
            g_mid.tx_discontinuity = 1U;
            sp1_irq_restore(key);
            wiced_bt_free_buffer(p_pkt);
            return;
        }
        /* drop oldest queued frame and flag discontinuity */
        g_mid.tx_ring[g_mid.tx_head].len = 0U;
        g_mid.tx_head = (uint8_t)((g_mid.tx_head + 1U) % BTV2_TX_POOL_SLOTS);
        g_mid.tx_count--;
        g_mid.tx_drops++;
        flags |= BTV2_FLAG_DISCONTINUITY;
    }
    need_start = g_mid.snk_need_start;
    disc = g_mid.tx_discontinuity;
    g_mid.snk_need_start = 0U;
    g_mid.tx_discontinuity = 0U;
    seq = g_mid.snk_seq++;
    slot = &g_mid.tx_ring[g_mid.tx_tail];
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

    btv2_wr_le16(&hdr_bytes[BTV2_OFF_SEQ16], seq);
    btv2_wr_le32(&hdr_bytes[BTV2_OFF_TS32], time_stamp);
    btv2_wr_le16(&hdr_bytes[BTV2_OFF_LEN], pay_len);
    hdr_bytes[BTV2_OFF_VERSION] = BTV2_VERSION;
    hdr_bytes[BTV2_OFF_CODEC] = codec;
    hdr_bytes[BTV2_OFF_RATE_ID] = rate;
    hdr_bytes[BTV2_OFF_FLAGS] = flags;
    hdr_bytes[BTV2_OFF_CRC16] = 0U;
    hdr_bytes[BTV2_OFF_CRC16 + 1U] = 0U;
    crc = btv2_frame_crc16(hdr_bytes, src, pay_len);
    btv2_wr_le16(&hdr_bytes[BTV2_OFF_CRC16], crc);
    memcpy(slot->data, hdr_bytes, BTV2_HDR_LEN);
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

static void on_role_switch(void *p_data)
{
    (void)p_data;
}

static void request_link_role(wiced_bt_device_address_t bda, uint8_t desired_role)
{
    uint8_t cur_role = HCI_ROLE_UNKNOWN;

    if (bda_is_zero(bda)) {
        return;
    }
    if (wiced_bt_dev_get_role(bda, &cur_role, BT_TRANSPORT_BR_EDR) == WICED_BT_SUCCESS &&
        cur_role == desired_role) {
        return;
    }
    wiced_bt_dev_switch_role(bda, desired_role, on_role_switch);
}

static void set_visible(uint8_t mode)
{
    wiced_bt_dev_set_discoverability(mode, BTM_DEFAULT_DISC_WINDOW, BTM_DEFAULT_DISC_INTERVAL);
}

static void set_pageable(uint8_t mode)
{
    wiced_bt_dev_set_connectability(mode, BTM_DEFAULT_CONN_WINDOW, BTM_DEFAULT_CONN_INTERVAL);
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
            set_visible(BTM_NON_DISCOVERABLE);
            set_pageable(BTM_NON_CONNECTABLE);
            g_mid.scan_paused_for_dual = 1U;
        }
    } else if (g_mid.scan_paused_for_dual) {
        g_mid.scan_paused_for_dual = 0U;
        if (g_mid.phone_open) {
            set_pageable(BTM_CONNECTABLE);
        }
        if (g_mid.user_disc_req) {
            set_visible(BTM_GENERAL_DISCOVERABLE);
        }
    }
}

/* the request outlives the wait for the headset */
static void open_disc(void)
{
    if (g_mid.user_disc_req && g_mid.phone_open && !g_mid.scan_paused_for_dual) {
        set_visible(BTM_GENERAL_DISCOVERABLE);
    }
}

static void close_disc(void)
{
    g_mid.user_disc_req = 0U;
    wiced_stop_timer(&g_mid.disc_timer);
    set_visible(BTM_NON_DISCOVERABLE);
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

/* the failed xq peer stays remembered, auto must not try xq on it again */
static void src_forget_codec(void)
{
    g_mid.src_using_xq = 0U;
    g_mid.src_xq_retried = 0U;
}

/* the media channel is up, whichever side opened it */
static void src_connected(const uint8_t bda[6], uint16_t lcid)
{
    uint16_t policy = HCI_DISABLE_ALL_LM_MODES;

    memcpy(g_mid.src_peer_bda, bda, 6U);
    g_mid.src_lcid = lcid;
    wiced_bt_dev_cancel_sniff_mode(g_mid.src_peer_bda);
    (void)wiced_bt_dev_set_link_policy(g_mid.src_peer_bda, &policy);
    request_link_role(g_mid.src_peer_bda, HCI_ROLE_CENTRAL);
    emit_audio_connected(bda, g_mid.src_lcid, 0U, BTV2_CODEC_SBC);
    emit_stats();
    open_to_phone();
}

static void src_halt(void)
{
    if (g_mid.src_streaming) {
        wiced_audio_stop(g_mid.src_lcid);
        g_mid.src_streaming = 0U;
    }
    (void)wiced_bt_l2cap_set_acl_priority(g_mid.src_peer_bda, L2CAP_PRIORITY_NORMAL);
}

static void on_disc_timer(uint32_t param)
{
    (void)param;
    close_disc();
}

static void on_ble_write_timer(uint32_t param)
{
    (void)param;
    g_mid.ble_write_cooldown = 0U;
}

static int bda_matches_xq_fail(const uint8_t bda[6])
{
    return g_mid.src_xq_fail_valid && memcmp(g_mid.src_xq_fail_bda, bda, 6U) == 0;
}

static void build_src_sbc_cfg(uint8_t use_xq, uint8_t bp, uint8_t out[AVDT_CODEC_SIZE])
{
    memset(out, 0, AVDT_CODEC_SIZE);
    memset(&g_mid.src_sbc_cfg, 0, sizeof(g_mid.src_sbc_cfg));
    g_mid.src_sbc_cfg.samp_freq = A2D_SBC_IE_SAMP_FREQ_48;
    g_mid.src_sbc_cfg.ch_mode = use_xq ? A2D_SBC_IE_CH_MD_DUAL : A2D_SBC_IE_CH_MD_JOINT;
    g_mid.src_sbc_cfg.block_len = A2D_SBC_IE_BLOCKS_16;
    g_mid.src_sbc_cfg.num_subbands = A2D_SBC_IE_SUBBAND_8;
    g_mid.src_sbc_cfg.alloc_mthd = A2D_SBC_IE_ALLOC_MD_L;
    g_mid.src_sbc_cfg.min_bitpool = SP1_SBC_MIN_BITPOOL;
    g_mid.src_sbc_cfg.max_bitpool = bp;
    wiced_bt_a2d_bld_sbc_info(AVDT_MEDIA_AUDIO, &g_mid.src_sbc_cfg, out);
}

static void open_selected_src(uint8_t seid, uint8_t use_xq, uint8_t bp)
{
    wiced_bt_avdt_cfg_t cfg;
    uint16_t rc;

    memset(&cfg, 0, sizeof(cfg));
    cfg.psc_mask = AVDT_PSC_TRANS;
    cfg.num_codec = 1U;
    build_src_sbc_cfg(use_xq, bp, cfg.codec_info);
    g_mid.src_remote_seid = seid;
    g_mid.src_using_xq = use_xq;
    g_mid.src_bp = bp;
    g_mid.src_open_pending = 1U;
    rc = wiced_bt_avdt_open_req(g_mid.src_handle, g_mid.src_peer_bda, seid, &cfg);
    if (rc != AVDT_SUCCESS) {
        g_mid.src_open_pending = 0U;
        src_failed(SP1_EVT_AUDIO_FAILED, (uint8_t)rc, 3U);
    }
}

/* first endpoint that takes 48 khz sbc in this channel mode, zero when none does */
static uint8_t find_src_sep(uint8_t ch_mode, uint8_t bp_min, uint8_t bp_max, uint8_t *bp)
{
    uint8_t i;

    for (i = 0U; i < g_mid.src_sep_count; i++) {
        const sp1_peer_sep_t *ps = &g_mid.peer_seps[i];
        const wiced_bt_a2d_sbc_cie_t *ie = &ps->sbc_ie;

        if (!ps->is_sbc || ps->seid == SP1_FORBIDDEN_SEID || ps->err_code != 0U) {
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

static int try_src_js_fallback(void)
{
    uint8_t seid;
    uint8_t bp;

    if (!g_mid.src_using_xq || g_mid.src_xq_retried ||
        g_mid.src_neg_mode == SP1_SRC_MODE_FORCE_XQ) {
        return 0;
    }
    g_mid.src_xq_retried = 1U;
    memcpy(g_mid.src_xq_fail_bda, g_mid.src_peer_bda, 6U);
    g_mid.src_xq_fail_valid = 1U;

    seid = find_src_sep(A2D_SBC_IE_CH_MD_JOINT, 0U, SP1_SBC_JS_BP_MAX, &bp);
    if (seid == 0U) {
        return 0;
    }
    open_selected_src(seid, 0U, bp);
    return 1;
}

static void select_and_open_peer_sep(void)
{
    uint8_t mode = g_mid.src_mode;
    uint8_t seid = 0U;
    uint8_t use_xq;
    uint8_t bp;

    g_mid.src_neg_mode = mode;
    if (mode == SP1_SRC_MODE_FORCE_XQ ||
        (mode == SP1_SRC_MODE_AUTO_XQ && !bda_matches_xq_fail(g_mid.src_peer_bda))) {
        seid = find_src_sep(A2D_SBC_IE_CH_MD_DUAL, SP1_SBC_XQ_BP_MIN, SP1_SBC_XQ_BP_MAX, &bp);
    }
    use_xq = (seid != 0U);
    if (!use_xq && mode != SP1_SRC_MODE_FORCE_XQ) {
        seid = find_src_sep(A2D_SBC_IE_CH_MD_JOINT, 0U, SP1_SBC_JS_BP_MAX, &bp);
    }
    if (seid == 0U) {
        src_failed(SP1_EVT_AUDIO_NO_SERVICE, 0U, 6U);
        return;
    }
    g_mid.src_xq_retried = 0U;
    open_selected_src(seid, use_xq, bp);
}

static void on_avdt_ctrl(uint8_t handle, wiced_bt_device_address_t bd_addr,
                         uint8_t event, wiced_bt_avdt_ctrl_t *p_data);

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
        if (g_mid.src_connecting && bd_addr != NULL && memcmp(bd_addr, g_mid.src_peer_bda, 6U) == 0) {
            g_mid.src_connecting = 0U;
            discover_src();
        }
        break;

    case AVDT_DISCONNECT_IND_EVT:
        if (bd_addr == NULL || memcmp(bd_addr, g_mid.src_peer_bda, 6U) != 0) {
            break;
        }
        src_forget_codec();
        if (g_mid.src_streaming || g_mid.src_lcid != 0U) {
            uint16_t closed_lcid = g_mid.src_lcid;

            src_halt();
            g_mid.src_lcid = 0U;
            src_stop_negotiating();
            if (closed_lcid != 0U) {
                emit_handle_byte(SP1_EVT_AUDIO_DISCONN, closed_lcid,
                                 p_data->disconnect_ind.err_code);
            }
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
            if (!parse_snk_config(handle, p_data->config_ind.p_cfg, &codec, &rate)) {
                wiced_bt_avdt_config_rsp(handle, p_data->config_ind.hdr.label,
                                         AVDT_ERR_UNSUP_CFG, 0U);
                break;
            }
            memcpy(g_mid.snk_peer_bda, bd_addr, 6U);
            g_mid.active_snk_handle = handle;
            g_mid.active_snk_codec = codec;
            g_mid.active_snk_rate = rate;
            g_mid.snk_delay_rpt_on = (uint8_t)((p_data->config_ind.p_cfg->psc_mask &
                                                AVDT_PSC_DELAY_RPT) != 0U);
            g_mid.snk_peer_seid = p_data->config_ind.int_seid;
            g_mid.snk_need_start = 1U;
            wiced_bt_avdt_config_rsp(handle, p_data->config_ind.hdr.label, 0U, 0U);
            if (g_mid.snk_delay_rpt_on) {
                wiced_bt_avdt_delay_report(handle, g_mid.snk_peer_seid,
                                           g_mid.snk_delay_val);
            }
            request_link_role(g_mid.snk_peer_bda, HCI_ROLE_PERIPHERAL);
            close_disc();
            emit_audio_connected(bd_addr, (uint16_t)handle, 0U, codec);
        }
        break;

    case AVDT_OPEN_CFM_EVT:
        if (handle == g_mid.src_handle) {
            if (!g_mid.src_open_pending) {
                if (p_data->open_cfm.hdr.err_code == 0U && p_data->open_cfm.lcid != 0U) {
                    wiced_bt_avdt_close_req(handle);
                }
                break;
            }
            g_mid.src_open_pending = 0U;
            if (p_data->open_cfm.hdr.err_code != 0U) {
                if (!try_src_js_fallback()) {
                    src_failed(SP1_EVT_AUDIO_FAILED, p_data->open_cfm.hdr.err_code, 4U);
                }
                break;
            }
            src_connected(bd_addr, p_data->open_cfm.lcid);
        }
        break;

    case AVDT_OPEN_IND_EVT:
        if (handle == g_mid.src_handle) {
            src_connected(bd_addr, p_data->open_ind.lcid);
        }
        break;

    case AVDT_START_IND_EVT:
        if (handle == g_mid.snk_sbc_handle || handle == g_mid.snk_aac_handle) {
            wiced_bt_dev_cancel_sniff_mode(g_mid.snk_peer_bda);
            g_mid.snk_streaming = 1U;
            g_mid.snk_need_start = 1U;
            wiced_bt_avdt_start_resp(handle, p_data->start_ind.label, 0U);
            update_scan_policy();
            emit_handle_byte(SP1_EVT_AUDIO_STARTED, (uint16_t)handle, g_mid.active_snk_codec);
        }
        break;

    case AVDT_START_CFM_EVT:
        if (handle == g_mid.src_handle) {
            /* the stream was closed while the start was on its way */
            if (g_mid.src_lcid == 0U) {
                break;
            }
            if (p_data->start_cfm.err_code != 0U) {
                if (!try_src_js_fallback()) {
                    src_failed(SP1_EVT_AUDIO_FAILED, p_data->start_cfm.err_code, 5U);
                }
                break;
            }
            /* is_master=0 (i2s slave): cs42l42 drives 3.072 mhz bclk / 48 khz lrclk */
            wiced_audio_use_sw_timing(0);
            wiced_bt_dev_cancel_sniff_mode(g_mid.src_peer_bda);
            (void)wiced_bt_l2cap_set_acl_priority(g_mid.src_peer_bda, L2CAP_PRIORITY_HIGH);
            wiced_audio_start(WICED_FALSE, AUDIO_ROUTE_I2S, g_mid.src_lcid, &g_mid.src_sbc_cfg);
            g_mid.src_streaming = 1U;
            update_scan_policy();
            emit_handle_byte(SP1_EVT_AUDIO_STARTED, g_mid.src_lcid, BTV2_CODEC_SBC);
        }
        break;

    case AVDT_SUSPEND_CFM_EVT:
    case AVDT_SUSPEND_IND_EVT:
    case AVDT_CLOSE_IND_EVT:
    case AVDT_CLOSE_CFM_EVT:
        if (handle == g_mid.src_handle && g_mid.src_lcid != 0U) {
            uint16_t closed_lcid = g_mid.src_lcid;

            src_halt();
            if (event == AVDT_CLOSE_IND_EVT || event == AVDT_CLOSE_CFM_EVT) {
                g_mid.src_lcid = 0U;
                src_forget_codec();
                emit_handle_byte(SP1_EVT_AUDIO_DISCONN, closed_lcid, 0U);
            } else {
                emit_handle_byte(SP1_EVT_AUDIO_STOPPED, closed_lcid, 0U);
            }
            update_scan_policy();
        }
        if (handle == g_mid.active_snk_handle && handle != 0U) {
            uint16_t snk_h = (uint16_t)handle;
            g_mid.snk_streaming = 0U;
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
            update_scan_policy();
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

static void open_avrc(uint8_t *handle, const uint8_t *peer, uint8_t conn, uint8_t control)
{
    wiced_bt_device_address_t bda;
    wiced_bt_avrc_conn_cb_t ccb;

    memcpy(bda, peer, 6U);
    memset(&ccb, 0, sizeof(ccb));
    ccb.p_ctrl_cback = on_avrc_ctrl;
    ccb.p_msg_cback = on_avrc_msg;
    ccb.company_id = AVRC_CO_METADATA;
    ccb.conn = conn;
    ccb.control = control;
    if (wiced_bt_avrc_open(handle, &ccb, bda) != AVRC_SUCCESS) {
        *handle = SP1_NO_AVRC;
    }
}

static int is_headset(const uint8_t bda[6])
{
    return (!bda_is_zero(g_mid.src_peer_bda) && memcmp(bda, g_mid.src_peer_bda, 6U) == 0) ||
           (g_mid.bonds[BTV2_BOND_SLOT_HEADSET].valid &&
            memcmp(bda, g_mid.bonds[BTV2_BOND_SLOT_HEADSET].bda, 6U) == 0);
}

static void on_avrc_ctrl(uint8_t handle, uint8_t event, uint16_t result,
                         wiced_bt_device_address_t peer_addr)
{
    if (event == AVRC_OPEN_IND_EVT) {
        if (peer_addr != NULL && is_headset(peer_addr)) {
            /* the headset can come in through the channel waiting for the phone, a second one takes over */
            if (handle == g_mid.avrc_snk_handle) {
                uint8_t *spare = &g_mid.avrc_accept[(handle == g_mid.avrc_accept[0]) ? 1U : 0U];
                if (*spare == SP1_NO_AVRC) {
                    open_avrc(spare, peer_addr, AVRC_CONN_ACCEPTOR, AVRC_CT_TARGET);
                }
                g_mid.avrc_snk_handle = *spare;
            }
            g_mid.avrc_src_handle = handle;
            emit_avrc_connected(SP1_EVT_AVRC_CT_CONNECTED, peer_addr,
                                (uint8_t)(result & 0xFFU), (uint16_t)handle);
        } else {
            g_mid.avrc_snk_handle = handle;
            emit_avrc_connected(SP1_EVT_AVRC_TG_CONNECTED, peer_addr,
                                (uint8_t)(result & 0xFFU), (uint16_t)handle);
        }
    } else if (event == AVRC_CLOSE_IND_EVT) {
        if (handle == g_mid.avrc_src_handle) {
            g_mid.avrc_src_handle = SP1_NO_AVRC;
            g_mid.vol_pending = 0U;
            emit_handle_byte(SP1_EVT_AVRC_CT_DISCONN, (uint16_t)handle, (uint8_t)(result & 0xFFU));
        }
        /* an accepted channel goes back to waiting on its own */
        if (handle == g_mid.avrc_snk_handle) {
            emit_handle_byte(SP1_EVT_AVRC_TG_DISCONN, (uint16_t)handle, (uint8_t)(result & 0xFFU));
        }
    }
}

static void on_avrc_msg(uint8_t handle, uint8_t label, uint8_t opcode,
                        wiced_bt_avrc_msg_t *p_msg)
{
    uint16_t host_evt;
    uint8_t hbuf[BTV2_EVT_AVRC_OP_LEN];

    if (p_msg == NULL) {
        return;
    }
    if (p_msg->hdr.ctype >= AVRC_RSP_NOT_IMPL) {
        /* a peer answering us: only the headset volume needs its verdict */
        if (opcode == AVRC_OP_VENDOR && handle == g_mid.avrc_src_handle && g_mid.vol_pending &&
            label == g_mid.vol_label && p_msg->hdr.ctype != AVRC_RSP_INTERIM) {
            g_mid.vol_pending = 0U;
            emit_status(SP1_EVT_AVRC_CT_STATUS,
                        (p_msg->hdr.ctype == AVRC_RSP_ACCEPT) ? 0U : 7U);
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
        if (wiced_bt_avrc_parse_command(p_msg, &cmd, scratch, sizeof(scratch)) == AVRC_STS_NO_ERROR &&
            cmd.pdu == AVRC_PDU_SET_ABSOLUTE_VOLUME) {
            wiced_bt_avrc_response_t vrsp;
            BT_HDR *pkt = NULL;
            uint8_t vol = (uint8_t)(cmd.volume.volume & 0x7FU);
            uint8_t pct = (uint8_t)(((uint32_t)vol * 100U) / 127U);

            memset(&vrsp, 0, sizeof(vrsp));
            vrsp.volume.pdu = AVRC_PDU_SET_ABSOLUTE_VOLUME;
            vrsp.volume.status = AVRC_STS_NO_ERROR;
            vrsp.volume.opcode = AVRC_OP_VENDOR;
            vrsp.volume.volume = vol;
            if (wiced_bt_avrc_bld_response(handle, &vrsp, &pkt) == AVRC_STS_NO_ERROR && pkt != NULL) {
                if (wiced_bt_avrc_msg_req(handle, label, AVRC_RSP_ACCEPT, pkt) != AVRC_SUCCESS) {
                    wiced_bt_free_buffer(pkt);
                }
            }
            /* phone volume drives sp1, headset volume is set only by sp1 */
            if (handle == g_mid.avrc_snk_handle || handle != g_mid.avrc_src_handle) {
                emit_handle_byte(SP1_EVT_AVRC_TG_VOL_LEVEL, (uint16_t)handle, pct);
            }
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

/* the host parses standard eir fields, forward the first local name, any wp01 service and the audio sink uuid */
static uint16_t copy_eir(uint8_t *dst, uint16_t cap, const uint8_t *eir, uint16_t len, uint8_t *wp01)
{
    static const uint8_t base[12] = {
        0xA4U, 0xD0U, 0x87U, 0xA7U, 0xB4U, 0xD1U, 0x79U, 0x89U, 0x2DU, 0x45U, 0x37U, 0x1CU
    };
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
                   memcmp(&eir[2], base, sizeof(base)) == 0 && eir[16] == 0xD1U && eir[17] == 0x2DU &&
                   (uint16_t)(out + 18U) <= cap) {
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
    memcpy(&evt[0], p_res->remote_bd_addr, 6U);
    /* the stack lists the service byte first, the host reads the class little endian */
    evt[6] = p_res->dev_class[2];
    evt[7] = p_res->dev_class[1];
    evt[8] = p_res->dev_class[0];
    evt[9] = (uint8_t)p_res->rssi;
    len = copy_eir(&evt[10], (uint16_t)(sizeof(evt) - 10U), p_eir, SP1_EIR_LEN, &wp01);
    emit_evt(SP1_EVT_INQUIRY_RESULT, evt, (uint16_t)(10U + len));
}

#if SP1_ENABLE_BLE_CENTRAL
/* control service of a headset, reported without a class and never while a classic inquiry runs */
static void on_ble_scan(wiced_bt_ble_scan_results_t *p_res, uint8_t *p_adv)
{
    uint8_t evt[SP1_CTL_POOL_SIZE];
    uint8_t wp01;
    uint16_t len;

    if (p_res == NULL || p_adv == NULL || p_res->ble_addr_type != BLE_ADDR_PUBLIC || g_mid.inq_active) {
        return;
    }
    memset(evt, 0, sizeof(evt));
    len = copy_eir(&evt[10], (uint16_t)(sizeof(evt) - 10U), p_adv, SP1_ADV_LEN, &wp01);
    if (!wp01) {
        return;
    }
    memcpy(&evt[0], p_res->remote_bd_addr, 6U);
    evt[9] = (uint8_t)p_res->rssi;
    emit_evt(SP1_EVT_INQUIRY_RESULT, evt, (uint16_t)(10U + len));
}

static wiced_bt_gatt_status_t on_gatt_evt(wiced_bt_gatt_evt_t event,
                                          wiced_bt_gatt_event_data_t *p_data)
{
    if (p_data == NULL) {
        return WICED_BT_GATT_INVALID_PDU;
    }
    if (event == GATT_CONNECTION_STATUS_EVT) {
        if (p_data->connection_status.connected) {
            g_mid.ble_conn_id = p_data->connection_status.conn_id;
        } else if (p_data->connection_status.conn_id == g_mid.ble_conn_id) {
            g_mid.ble_conn_id = 0U;
            g_mid.ble_write_inflight = 0U;
        }
    } else if (event == GATT_OPERATION_CPLT_EVT) {
        if (p_data->operation_complete.conn_id == g_mid.ble_conn_id) {
            g_mid.ble_write_inflight = 0U;
        }
    }
    return WICED_BT_GATT_SUCCESS;
}

static void handle_ble_write(const uint8_t *pay, uint16_t plen)
{
    uint8_t buf[sizeof(wiced_bt_gatt_value_t) + SP1_BLE_MAX_WRITE_LEN];
    wiced_bt_gatt_value_t *val = (wiced_bt_gatt_value_t *)buf;
    uint16_t attr_handle;
    uint16_t vlen;
    wiced_bt_gatt_status_t st;

    if (g_mid.ble_conn_id == 0U || plen < 3U) {
        emit_status(SP1_EVT_AUDIO_STATUS, 1U);
        return;
    }
    if (g_mid.ble_write_inflight || g_mid.ble_write_cooldown) {
        emit_status(SP1_EVT_AUDIO_STATUS, 2U);
        return;
    }
    attr_handle = btv2_rd_le16(&pay[0]);
    vlen = (uint16_t)(plen - 2U);
    if (vlen > SP1_BLE_MAX_WRITE_LEN) {
        emit_status(SP1_EVT_AUDIO_STATUS, 3U);
        return;
    }
    memset(val, 0, sizeof(wiced_bt_gatt_value_t));
    val->handle = attr_handle;
    val->len = vlen;
    val->auth_req = GATT_AUTH_REQ_NONE;
    memcpy(val->value, &pay[2], vlen);

    st = wiced_bt_gatt_send_write(g_mid.ble_conn_id, GATT_WRITE, val);
    if (st == WICED_BT_GATT_SUCCESS || st == WICED_BT_GATT_PENDING) {
        g_mid.ble_write_inflight = 1U;
        g_mid.ble_write_cooldown = 1U;
        g_mid.ble_writes_sent++;
        wiced_start_timer(&g_mid.ble_write_timer, SP1_BLE_WRITE_MIN_MS);
        emit_status(SP1_EVT_AUDIO_STATUS, 0U);
    } else {
        emit_status(SP1_EVT_AUDIO_STATUS, (uint8_t)st);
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
    if (len < 4U) {
        wiced_transport_free_buffer(data);
        return WICED_ERROR;
    }
    op = btv2_rd_le16(&data[0]);
    plen = btv2_rd_le16(&data[2]);
    if ((uint32_t)plen + 4U > len) {
        wiced_transport_free_buffer(data);
        return WICED_ERROR;
    }
    pay = &data[4];

    switch (op) {
    case SP1_CMD_MISC_GET_VERSION:
        emit_version();
        break;

    case SP1_CMD_PUSH_BOND:
        if (plen >= BTV2_CMD_PUSH_BOND_MIN_LEN && pay[0] < BTV2_MAX_BONDS) {
            sp1_bond_entry_t *b = &g_mid.bonds[pay[0]];
            memcpy(b->bda, pay + 1U, 6U);
            memcpy(b->link_key, pay + 7U, 16U);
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
            /* with both streams up the request waits for the paused scans to come back */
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
            memcpy(g_mid.src_peer_bda, pay, 6U);
            if (g_mid.inq_active) {
                g_mid.src_connect_pending = 1U;
                stop_inquiry();
            } else {
                connect_src();
            }
        }
        break;

    case SP1_CMD_SRC_DISCONNECT:
        src_forget_codec();
        if (g_mid.src_handle != 0U && g_mid.src_lcid != 0U) {
            wiced_bt_avdt_close_req(g_mid.src_handle);
        } else {
            int had_link = src_negotiating();

            g_mid.src_connect_pending = 0U;
            src_stop_negotiating();
            if (had_link && !bda_is_zero(g_mid.src_peer_bda)) {
                (void)wiced_bt_avdt_disconnect_req(g_mid.src_peer_bda, on_avdt_ctrl);
            }
        }
        break;

    case SP1_CMD_SRC_START:
        if (g_mid.src_handle != 0U && g_mid.src_lcid != 0U) {
            uint8_t h = g_mid.src_handle;
            wiced_bt_avdt_start_req(&h, 1U);
        }
        break;

    case SP1_CMD_SRC_STOP:
        if (g_mid.src_handle != 0U && g_mid.src_streaming) {
            uint8_t h = g_mid.src_handle;
            wiced_bt_avdt_suspend_req(&h, 1U);
        }
        break;

    case SP1_CMD_SNK_CONNECT:
        if (plen >= 6U) {
            memcpy(bda, pay, 6U);
            wiced_bt_avdt_connect_req(bda, BTM_SEC_NONE, on_avdt_ctrl);
        }
        break;

    case SP1_CMD_SNK_DISCONNECT:
        if (g_mid.active_snk_handle != 0U) {
            wiced_bt_avdt_close_req(g_mid.active_snk_handle);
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
            open_avrc(&g_mid.avrc_src_handle, pay, AVRC_CONN_INITIATOR, AVRC_CT_CONTROL);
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
        uint8_t lbl = (uint8_t)(g_mid.avrc_label++ & 0x0FU);
        send_avrc_pass(g_mid.avrc_snk_handle, lbl, oid, AVRC_STATE_PRESS);
        send_avrc_pass(g_mid.avrc_snk_handle, lbl, oid, AVRC_STATE_RELEASE);
        break;
    }

    case SP1_CMD_AVRC_CT_VOL_LEVEL:
        if (plen >= 3U && g_mid.avrc_src_handle != SP1_NO_AVRC) {
            wiced_bt_avrc_command_t cmd;
            BT_HDR *pkt = NULL;
            uint8_t pct = (pay[2] > 100U) ? 100U : pay[2];
            memset(&cmd, 0, sizeof(cmd));
            cmd.volume.pdu = AVRC_PDU_SET_ABSOLUTE_VOLUME;
            cmd.volume.opcode = AVRC_OP_VENDOR;
            cmd.volume.volume = (uint8_t)(((uint32_t)pct * 127U) / 100U);
            if (wiced_bt_avrc_bld_command(&cmd, &pkt) == AVRC_STS_NO_ERROR && pkt != NULL) {
                g_mid.vol_label = (uint8_t)(g_mid.avrc_label++ & 0x0FU);
                g_mid.vol_pending = 1U;
                if (wiced_bt_avrc_msg_req(g_mid.avrc_src_handle, g_mid.vol_label,
                                          AVRC_CMD_CTRL, pkt) != AVRC_SUCCESS) {
                    wiced_bt_free_buffer(pkt);
                    g_mid.vol_pending = 0U;
                    emit_status(SP1_EVT_AVRC_CT_STATUS, 7U);
                }
            }
        }
        break;

    case SP1_CMD_AVRC_TG_CONNECT:
        if (plen >= 6U && g_mid.avrc_snk_handle == SP1_NO_AVRC) {
            open_avrc(&g_mid.avrc_accept[0], pay, AVRC_CONN_ACCEPTOR, AVRC_CT_TARGET);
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
            wiced_bt_ble_scan(BTM_BLE_SCAN_MODE_ACTIVE, WICED_TRUE, on_ble_scan);
        } else {
            wiced_bt_ble_scan(BTM_BLE_SCAN_MODE_NONE, WICED_FALSE, NULL);
        }
        break;
    case SP1_CMD_BLE_CONNECT:
        if (plen >= 7U) {
            memcpy(bda, pay, 6U);
            wiced_bt_gatt_le_connect(bda, pay[6], BLE_CONN_MODE_HIGH_DUTY, WICED_TRUE);
        }
        break;
    case SP1_CMD_BLE_DISCONNECT:
        if (g_mid.ble_conn_id != 0U) {
            wiced_bt_gatt_disconnect(g_mid.ble_conn_id);
        }
        break;
    case SP1_CMD_BLE_WRITE:
        handle_ble_write(pay, plen);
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
    reg.sig_tout = 10U;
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
    build_src_sbc_cfg(0U, SP1_SBC_JS_BP_MAX, cs.cfg.codec_info);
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
    if (!bda_is_zero(g_mid.src_peer_bda) && memcmp(bda, g_mid.src_peer_bda, 6U) == 0) {
        return BTV2_BOND_SLOT_HEADSET;
    }
    if (!bda_is_zero(g_mid.snk_peer_bda) && memcmp(bda, g_mid.snk_peer_bda, 6U) == 0) {
        return BTV2_BOND_SLOT_PHONE;
    }
    return is_headset(bda) ? BTV2_BOND_SLOT_HEADSET : BTV2_BOND_SLOT_PHONE;
}

static void set_identity(void)
{
    static const uint8_t services[] = {
        9U, BT_EIR_COMPLETE_16BITS_UUID_TYPE, 0x0AU, 0x11U, 0x0BU, 0x11U, 0x0CU, 0x11U, 0x0EU, 0x11U
    };
    const uint8_t *name = sp1_mid_cfg_settings.device_name;
    uint8_t eir[2U + SP1_EIR_NAME_MAX + sizeof(services)];
    uint8_t n;

    wiced_bt_set_device_class((uint8_t[]){ 0x24, 0x04, 0x1C });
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
        wiced_init_timer(&g_mid.inq_timer, on_inq_timer, 0U, WICED_MILLI_SECONDS_TIMER);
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
            memcpy(evt, p_data->pairing_complete.bd_addr, 6U);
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
            memcpy(b->bda, p_data->paired_device_link_keys_update.bd_addr, 6U);
            memcpy(b->link_key, p_data->paired_device_link_keys_update.key_data.br_edr_key, 16U);
            b->key_type = p_data->paired_device_link_keys_update.key_data.br_edr_key_type;
            b->valid = 1U;
            evt[0] = slot;
            memcpy(&evt[1], b->bda, 6U);
            memcpy(&evt[7], b->link_key, 16U);
            evt[23] = b->key_type;
            emit_evt(SP1_EVT_NVRAM_DATA, evt, 24U);
        }
        break;

    case BTM_PAIRED_DEVICE_LINK_KEYS_REQUEST_EVT:
        if (p_data != NULL) {
            for (i = 0U; i < BTV2_MAX_BONDS; i++) {
                if (g_mid.bonds[i].valid &&
                    memcmp(g_mid.bonds[i].bda,
                           p_data->paired_device_link_keys_request.bd_addr, 6U) == 0) {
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
    g_mid.src_mode = SP1_SRC_MODE_FORCE_JS51;
    g_mid.avrc_src_handle = g_mid.avrc_snk_handle = SP1_NO_AVRC;
    g_mid.avrc_accept[0] = g_mid.avrc_accept[1] = SP1_NO_AVRC;
    wiced_transport_init(&g_transport_cfg);
    wiced_bt_stack_init(on_bt_mgmt, &sp1_mid_cfg_settings, sp1_mid_cfg_buf_pools);
}

ATTRIBUTE((section(".spar_setup")))
void SPAR_APP_SETUP(void)
{
    extern void (*wiced_bt_app_pre_init)(void);
    wiced_bt_app_pre_init = wiced_bt_app_start;
}
