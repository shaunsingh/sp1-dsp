// the real controller source on a fake stack, built against the vendor headers
#include "sparcommon.h"
// the setup section only exists on the chip
#undef ATTRIBUTE
#define ATTRIBUTE(x)
#include "../cybt/sp1-mid.c"

#include <assert.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>

#define FAKE(ret, name, args, val) ret name args { return val; }
#define QUIET(name, args) void name args {}

enum { HEADSET_LINK = 0x41, PHONE_AVRC = 3, HEADSET_AVRC = 5, STARTED = WICED_BT_PENDING, BUSY = WICED_BT_BUSY, REFUSED = WICED_BT_NO_RESOURCES };
_Static_assert(STARTED == 8100 && BUSY == 8101, "the switch answers in stack codes");

static uint8_t headset[6] = { 0xA0 }, phone[6] = { 0xB0 };

// what the stack was told about each link, headset first
static struct link {
    uint8_t role, priority, direction;
    uint8_t radio; // the priority the controller works with, the sdk also sets it without l2cap
    bool sniffing;
    uint16_t policy;
    unsigned policies, switches;
} links[2];
static uint32_t switch_rc[2];
static wiced_bt_dev_cmpl_cback_t *switch_cb;
static bool settled_policy;
static unsigned hangups, order, policy_at, switch_at;

static struct link *link_of(const uint8_t *bda) { return &links[memcmp(bda, headset, 6) != 0]; }

wiced_result_t wiced_bt_dev_get_role(uint8_t *bda, uint8_t *role, wiced_bt_transport_t transport)
{
    *role = link_of(bda)->role;
    return WICED_BT_SUCCESS;
}

wiced_result_t BTM_SetLinkPolicy(uint8_t *bda, uint16_t *policy)
{
    assert(!(*policy & HCI_ENABLE_SNIFF_MODE) || (link_of(bda) == &links[1] && !g_mid.snk_streaming));
    link_of(bda)->policy = *policy;
    ++link_of(bda)->policies;
    policy_at = ++order;
    settled_policy = false;
    return WICED_BT_SUCCESS;
}

wiced_result_t BTM_SwitchRole(uint8_t *bda, uint8_t role, wiced_bt_dev_cmpl_cback_t *cb)
{
    struct link *l = link_of(bda);

    // the link manager only lets it through while the policy allows it
    assert(role == HCI_ROLE_CENTRAL && l->policy == HCI_ENABLE_ROLE_SWITCH);
    // and only once the policy had its time
    assert(settled_policy);
    ++l->switches;
    switch_at = ++order;
    switch_cb = cb;
    return (wiced_result_t)switch_rc[l - links];
}

wiced_bool_t wiced_bt_l2cap_set_acl_priority_ext(uint8_t *bda, uint8_t priority, uint8_t direction)
{
    assert(direction == (link_of(bda) == links ? L2CAP_DIRECTION_DATA_SOURCE : L2CAP_DIRECTION_DATA_SINK));
    // l2cap may keep what it takes for no change to itself
    if (link_of(bda)->priority != priority) link_of(bda)->radio = priority;
    link_of(bda)->priority = priority;
    link_of(bda)->direction = direction;
    return WICED_TRUE;
}

// asking for more than the link manager grants by itself made the links worse, nobody may
wiced_result_t wiced_bt_dev_set_tx_power(uint8_t *bda, INT8 power) { abort(); }

static int8_t rssi_val;
static bool rssi_auto;
static unsigned rssi_reads;
wiced_result_t wiced_bt_dev_read_rssi(uint8_t *bda, wiced_bt_transport_t transport, wiced_bt_dev_cmpl_cback_t *cb)
{
    assert(transport == BT_TRANSPORT_BR_EDR && cb != NULL);
    ++rssi_reads;
    if (rssi_auto) {
        wiced_bt_dev_rssi_result_t res = { .status = WICED_BT_SUCCESS, .hci_status = 0, .rssi = rssi_val };

        memcpy(res.rem_bda, bda, 6);
        cb(&res);
    }
    return WICED_BT_PENDING;
}

static struct {
    unsigned calls;
    uint8_t bda[6];
    uint16_t min_int, max_int, latency, timeout;
    bool fail;
} ble_params;
wiced_bool_t wiced_bt_l2cap_update_ble_conn_params(wiced_bt_device_address_t bda, uint16_t min_int,
                                                   uint16_t max_int, uint16_t latency, uint16_t timeout)
{
    ++ble_params.calls;
    memcpy(ble_params.bda, bda, 6);
    ble_params.min_int = min_int;
    ble_params.max_int = max_int;
    ble_params.latency = latency;
    ble_params.timeout = timeout;
    return ble_params.fail ? WICED_FALSE : WICED_TRUE;
}

static uint16_t queued; // packets for the headset that wait for the radio
uint16_t wiced_bt_l2cap_flush_channel(uint16_t lcid, uint16_t n)
{
    // zero only counts, anything else would throw audio away
    assert(!n && lcid == g_mid.src_lcid && lcid);
    return queued;
}

// a stream closes on its own, a drop takes the whole connection of that peer
static uint16_t close_rc, start_rc;
static unsigned closings, drops, start_calls;
static uint8_t dropped;
uint16_t wiced_bt_avdt_close_req(uint8_t handle)
{
    ++hangups;
    ++closings;
    return close_rc;
}
uint16_t wiced_bt_avdt_disconnect_req(uint8_t *bda, wiced_bt_avdt_ctrl_cback_t *cb)
{
    ++hangups;
    ++drops;
    dropped = bda[0];
    return AVDT_SUCCESS;
}
uint16_t wiced_bt_avdt_start_req(uint8_t *h, uint8_t n)
{
    assert(n == 1 && *h == g_mid.src_handle);
    ++start_calls;
    return start_rc;
}

static uint8_t streams;
static wiced_bt_avdt_cs_t source;
uint16_t wiced_bt_avdt_create_stream(uint8_t *handle, wiced_bt_avdt_cs_t *cs)
{
    *handle = ++streams;
    if (cs->tsep == AVDT_TSEP_SRC) source = *cs;
    return AVDT_SUCCESS;
}

// what the headset was asked for, and the codec the encoder got
static struct { unsigned count; uint8_t seid; wiced_bt_avdt_cfg_t cfg; } opened;
static uint16_t open_rc;
static wiced_bt_a2d_sbc_cie_t encoder;
uint16_t wiced_bt_avdt_open_req(uint8_t h, uint8_t *bda, uint8_t seid, wiced_bt_avdt_cfg_t *c)
{
    // the stack takes no config for a stream that is still open
    assert(h == g_mid.src_handle && !memcmp(bda, headset, 6) && !g_mid.src_lcid);
    ++opened.count;
    opened.seid = seid;
    opened.cfg = *c;
    return open_rc;
}
static int encodes; // runs of the encoder on the headset link, never two at once
void wiced_audio_start(int master, int route, uint16_t lcid, wiced_bt_a2d_sbc_cie_t *sbc)
{
    assert(lcid == g_mid.src_lcid && ++encodes == 1);
    encoder = *sbc;
}
void wiced_audio_stop(uint16_t lcid) { assert(lcid && --encodes == 0); }

static uint16_t suspend_rc, change_rc;
static unsigned suspends;
uint16_t wiced_bt_avdt_suspend_req(uint8_t *h, uint8_t n)
{
    assert(n == 1 && *h == g_mid.src_handle);
    ++suspends;
    return suspend_rc;
}

// a stream only takes another codec while it is open and quiet
static struct { unsigned count; wiced_bt_avdt_cfg_t cfg; } changed;
uint16_t wiced_bt_avdt_reconfig_req(uint8_t h, wiced_bt_avdt_cfg_t *c)
{
    assert(h == g_mid.src_handle && g_mid.src_lcid && !encodes);
    // the media transport is not to be named again
    assert(!c->psc_mask && c->num_codec == 1);
    ++changed.count;
    changed.cfg = *c;
    return change_rc;
}

// timers only run when a test says so
static struct timer { wiced_timer_t *t; wiced_timer_callback_t cb; uint32_t ms; } timers[12];

static struct timer *timer_of(wiced_timer_t *t)
{
    for (unsigned i = 0; i < 12; ++i) {
        if (timers[i].t == t || !timers[i].t) return &timers[i];
    }
    abort();
}

// in the order the image asks for them
static struct { wiced_timer_t *t; wiced_timer_callback_t cb; uint32_t param; wiced_timer_type_t type; } init[10];
static unsigned inits;
wiced_result_t wiced_init_timer(wiced_timer_t *t, wiced_timer_callback_t cb, uint32_t param, wiced_timer_type_t type)
{
    assert(inits < sizeof(init) / sizeof(init[0]));
    init[inits].t = t;
    init[inits].cb = cb;
    init[inits].param = param;
    init[inits++].type = type;
    *timer_of(t) = (struct timer){ t, cb, 0 };
    return WICED_SUCCESS;
}
wiced_result_t wiced_start_timer(wiced_timer_t *t, uint32_t ms) { timer_of(t)->ms = ms; return WICED_SUCCESS; }
wiced_result_t wiced_stop_timer(wiced_timer_t *t) { timer_of(t)->ms = 0; return WICED_SUCCESS; }
BOOL wiced_is_timer_in_use(wiced_timer_t *t) { return timer_of(t)->ms != 0; }

static void fire_role(uint32_t ms)
{
    struct timer *t = timer_of(&g_mid.role_timer);

    assert(t->ms == ms);
    t->ms = 0;
    settled_policy = true;
    t->cb(0);
}

// the last event of each kind the host got
static struct event { uint16_t op; uint8_t data[64]; unsigned count; } events[40];

static struct event *event(uint16_t op)
{
    for (unsigned i = 0; i < 40; ++i) {
        if (events[i].op == op || !events[i].op) {
            events[i].op = op;
            return &events[i];
        }
    }
    abort();
}

// every verdict in the order it came
static struct { uint8_t status, tag; } settled[1024];
static unsigned settles;

static uint8_t pool;
wiced_transport_buffer_pool_t *wiced_transport_create_buffer_pool(uint32_t size, uint32_t count)
{
    return (wiced_transport_buffer_pool_t *)&pool;
}
void *wiced_transport_allocate_buffer(wiced_transport_buffer_pool_t *p) { return malloc(2048); }
void wiced_transport_free_buffer(void *p) { free(p); }
wiced_result_t wiced_transport_send_buffer(uint16_t op, uint8_t *data, uint16_t n)
{
    struct event *e = event(op);

    if (n > sizeof(e->data)) n = sizeof(e->data);
    memcpy(e->data, data, n);
    ++e->count;
    if (op == SP1_EVT_AVRC_CT_STATUS) {
        assert(n == 2 && settles < 1024);
        settled[settles].status = data[0];
        settled[settles++].tag = data[1];
    }
    if (op == SP1_EVT_AVRC_CT_VOL_LEVEL) assert(n == BTV2_EVT_AVRC_CT_VOL_LEN && data[3] <= 1);
    free(data);
    return WICED_SUCCESS;
}

// a packet is the command or answer itself, so what goes out can be read back
struct packet { BT_HDR hdr; wiced_bt_avrc_command_t cmd; wiced_bt_avrc_response_t rsp; };
static struct sent { uint8_t handle, label, ctype; wiced_bt_avrc_command_t cmd; wiced_bt_avrc_response_t rsp; } sent[64];
static unsigned sends;
static bool send_fails, build_fails, parse_fails;
static wiced_bt_avrc_command_t heard_cmd;
static wiced_bt_avrc_response_t heard_rsp;

wiced_bt_avrc_sts_t wiced_bt_avrc_bld_command(wiced_bt_avrc_command_t *cmd, BT_HDR **pkt)
{
    struct packet *p = calloc(1, sizeof(*p));

    p->cmd = *cmd;
    *pkt = &p->hdr;
    return AVRC_STS_NO_ERROR;
}
wiced_bt_avrc_sts_t wiced_bt_avrc_bld_response(uint8_t handle, wiced_bt_avrc_response_t *rsp, BT_HDR **pkt)
{
    struct packet *p;

    if (build_fails) return AVRC_STS_INTERNAL_ERR;
    p = calloc(1, sizeof(*p));
    p->rsp = *rsp;
    *pkt = &p->hdr;
    return AVRC_STS_NO_ERROR;
}
void wiced_bt_free_buffer(void *p) { free(p); }
uint16_t wiced_bt_avrc_msg_req(uint8_t handle, uint8_t label, uint8_t ctype, BT_HDR *pkt)
{
    struct packet *p = (struct packet *)pkt;

    if (send_fails) return AVRC_NO_RESOURCES;
    assert(sends < 64);
    sent[sends++] = (struct sent){ handle, label, ctype, p->cmd, p->rsp };
    free(p);
    return AVRC_SUCCESS;
}
wiced_bt_avrc_sts_t wiced_bt_avrc_parse_command(wiced_bt_avrc_msg_t *msg, wiced_bt_avrc_command_t *cmd, uint8_t *buf, uint16_t n)
{
    *cmd = heard_cmd;
    return parse_fails ? AVRC_STS_BAD_CMD : AVRC_STS_NO_ERROR;
}
wiced_bt_avrc_sts_t wiced_bt_avrc_parse_response(wiced_bt_avrc_msg_t *msg, wiced_bt_avrc_response_t *rsp, uint8_t *buf, uint16_t n)
{
    *rsp = heard_rsp;
    return parse_fails ? AVRC_STS_BAD_CMD : AVRC_STS_NO_ERROR;
}
static unsigned channels[2]; // by who starts the channel
uint16_t wiced_bt_avrc_open(uint8_t *handle, wiced_bt_avrc_conn_cb_t *cb, uint8_t *bda)
{
    // volume and buttons go both ways on every channel, whoever opened it
    assert(cb->control == (AVRC_CT_CONTROL | AVRC_CT_TARGET) && cb->conn <= AVRC_CONN_ACCEPTOR);
    ++channels[cb->conn];
    *handle = 9;
    return AVRC_SUCCESS;
}

static uint32_t bt_clk; // 312.5 us each, 28 bits
UINT32 hiddcfa_currentNativeBtClk(void) { return bt_clk; }
static void pass(uint32_t clks) { bt_clk = (bt_clk + clks) & 0x0FFFFFFFU; }

// nothing below matters here
void (*wiced_bt_app_pre_init)(void);
static uint8_t class[3];
wiced_result_t BTM_SetDeviceClass(uint8_t *c) { memcpy(class, c, 3); return WICED_BT_SUCCESS; }
FAKE(wiced_result_t, wiced_audio_buffer_initialize, (wiced_bt_audio_config_buffer_t c), WICED_SUCCESS)
QUIET(wiced_audio_use_sw_timing, (int on))
FAKE(wiced_bt_a2d_status_t, wiced_bt_a2d_bld_m24info, (uint8_t m, wiced_bt_a2d_m24_cie_t *ie, uint8_t *out), A2D_SUCCESS)
// the real layout of the sbc codec element
wiced_bt_a2d_status_t wiced_bt_a2d_bld_sbc_info(uint8_t m, wiced_bt_a2d_sbc_cie_t *ie, uint8_t *out)
{
    const uint8_t p[] = { 6, m, A2D_MEDIA_CT_SBC, ie->samp_freq | ie->ch_mode,
                          ie->block_len | ie->num_subbands | ie->alloc_mthd, ie->min_bitpool, ie->max_bitpool };

    memcpy(out, p, sizeof(p));
    return A2D_SUCCESS;
}
FAKE(wiced_bt_a2d_status_t, wiced_bt_a2d_pars_m24info, (wiced_bt_a2d_m24_cie_t *ie, uint8_t *in, wiced_bool_t caps), A2D_FAIL)
wiced_bt_a2d_status_t wiced_bt_a2d_pars_sbc_info(wiced_bt_a2d_sbc_cie_t *ie, uint8_t *in, wiced_bool_t caps)
{
    if (!caps) {
        ie->samp_freq = A2D_SBC_IE_SAMP_FREQ_48;
        return A2D_SUCCESS;
    }
    *ie = (wiced_bt_a2d_sbc_cie_t){ .samp_freq = in[3] & 0xF0, .ch_mode = in[3] & 0x0F, .block_len = in[4] & 0xF0,
                                    .num_subbands = in[4] & 0x0C, .alloc_mthd = in[4] & 0x03,
                                    .min_bitpool = in[5], .max_bitpool = in[6] };
    return A2D_SUCCESS;
}
static uint8_t cfg_rsp_err;
static unsigned cfg_rsp_cnt, avrc_closes;
uint16_t wiced_bt_avdt_config_rsp(uint8_t h, uint8_t label, uint8_t err, uint8_t cat)
{
    (void)h; (void)label; (void)cat;
    cfg_rsp_err = err;
    ++cfg_rsp_cnt;
    return AVDT_SUCCESS;
}
FAKE(uint16_t, wiced_bt_avdt_connect_req, (uint8_t *bda, uint8_t sec, wiced_bt_avdt_ctrl_cback_t *cb), AVDT_SUCCESS)
FAKE(uint16_t, wiced_bt_avdt_delay_report, (uint8_t h, uint8_t seid, uint16_t delay), AVDT_SUCCESS)
FAKE(uint16_t, wiced_bt_avdt_discover_req, (uint8_t *bda, wiced_bt_avdt_sep_info_t *s, uint8_t n, wiced_bt_avdt_ctrl_cback_t *cb), AVDT_SUCCESS)
FAKE(uint16_t, wiced_bt_avdt_get_all_cap_req, (uint8_t *bda, uint8_t seid, wiced_bt_avdt_cfg_t *c, wiced_bt_avdt_ctrl_cback_t *cb), AVDT_SUCCESS)
FAKE(uint16_t, wiced_bt_avdt_get_cap_req, (uint8_t *bda, uint8_t seid, wiced_bt_avdt_cfg_t *c, wiced_bt_avdt_ctrl_cback_t *cb), AVDT_SUCCESS)
QUIET(wiced_bt_avdt_register, (wiced_bt_avdt_reg_t *r, wiced_bt_avdt_ctrl_cback_t *cb))
FAKE(uint16_t, wiced_bt_avdt_start_resp, (uint8_t h, uint8_t label, uint8_t st), AVDT_SUCCESS)
uint16_t wiced_bt_avrc_close(uint8_t h)
{
    (void)h;
    ++avrc_closes;
    return AVRC_SUCCESS;
}
FAKE(uint16_t, wiced_bt_avrc_pass_cmd, (uint8_t h, uint8_t label, wiced_bt_avrc_msg_pass_t *m), AVRC_SUCCESS)
FAKE(uint16_t, wiced_bt_avrc_pass_rsp, (uint8_t h, uint8_t label, wiced_bt_avrc_msg_pass_t *m), AVRC_SUCCESS)
// the control link of the headset, nothing of it may run unless the host asks
static struct { bool scans, stuck; unsigned connects, cancels, hangups, confirms, writes; uint8_t type, find; uint16_t first, last, handle; uint8_t data[32]; uint16_t n; } ble;
static wiced_bt_gatt_status_t gatt_rc;
wiced_result_t wiced_bt_ble_scan(wiced_bt_ble_scan_type_t t, wiced_bool_t dup, wiced_bt_ble_scan_result_cback_t *cb)
{
    // a scan mode is no scan type, the stack turns its 0xff down and scans on
    assert(t <= BTM_BLE_SCAN_TYPE_LOW_DUTY);
    ble.scans = t != BTM_BLE_SCAN_TYPE_NONE || ble.stuck;
    return ble.scans ? WICED_BT_PENDING : WICED_BT_SUCCESS;
}
wiced_bt_ble_scan_type_t wiced_bt_ble_get_current_scan_state(void) { return ble.scans ? BTM_BLE_SCAN_TYPE_HIGH_DUTY : BTM_BLE_SCAN_TYPE_NONE; }
static wiced_bt_hci_trace_cback_t *trace;
void wiced_bt_dev_register_hci_trace(wiced_bt_hci_trace_cback_t *cb) { trace = cb; }
FAKE(wiced_result_t, wiced_bt_cancel_inquiry, (void), WICED_BT_SUCCESS)
wiced_result_t wiced_bt_dev_cancel_sniff_mode(uint8_t *bda)
{
    link_of(bda)->sniffing = false;
    return WICED_BT_SUCCESS;
}
// the last answer to a pairing
static struct { unsigned count; wiced_result_t res; uint8_t peer, pin[4], len; } paired;
void wiced_bt_dev_confirm_req_reply(wiced_result_t res, uint8_t *bda)
{
    ++paired.count;
    paired.res = res;
    paired.peer = bda[0];
}
void wiced_bt_dev_pin_code_reply(uint8_t *bda, wiced_result_t res, uint8_t n, uint8_t *pin)
{
    assert(n == 4);
    wiced_bt_dev_confirm_req_reply(res, bda);
    memcpy(paired.pin, pin, 4);
}
static uint8_t pageable, visible;
wiced_result_t wiced_bt_dev_set_connectability(uint8_t mode, uint16_t w, uint16_t i) { pageable = mode; return WICED_BT_SUCCESS; }
wiced_result_t wiced_bt_dev_set_discoverability(uint8_t mode, uint16_t w, uint16_t i) { visible = mode; return WICED_BT_SUCCESS; }
FAKE(wiced_result_t, wiced_bt_dev_set_local_name, (char *name), WICED_BT_SUCCESS)
static uint8_t eir[SP1_EIR_LEN];
static uint16_t eir_len;
wiced_result_t wiced_bt_dev_write_eir(uint8_t *p, uint16_t n) { memcpy(eir, p, eir_len = n); return WICED_BT_SUCCESS; }
wiced_bt_gatt_status_t wiced_bt_gatt_disconnect(uint16_t id) { ++ble.hangups; return WICED_BT_GATT_SUCCESS; }
wiced_bool_t wiced_bt_gatt_cancel_connect(uint8_t *bda, wiced_bool_t direct) { ++ble.cancels; return WICED_TRUE; }
wiced_bt_gatt_status_t wiced_bt_gatt_send_indication_confirm(uint16_t id, uint16_t h) { ++ble.confirms; return WICED_BT_GATT_SUCCESS; }
wiced_bt_gatt_status_t wiced_bt_gatt_send_discover(uint16_t id, wiced_bt_gatt_discovery_type_t t, wiced_bt_gatt_discovery_param_t *p)
{
    assert(id && (t == GATT_DISCOVER_CHARACTERISTICS ? p->s_handle == 1 && p->e_handle == 0xFFFF
                                                     : p->s_handle > 1 && p->s_handle <= p->e_handle && p->e_handle - p->s_handle < 4));
    ble.find = t;
    ble.first = p->s_handle;
    ble.last = p->e_handle;
    return gatt_rc;
}
static bool no_connect;
wiced_bool_t wiced_bt_gatt_le_connect(uint8_t *bda, wiced_bt_ble_address_type_t t, wiced_bt_ble_conn_mode_t m, wiced_bool_t d) 
{
    // both would share the radio with the streams
    assert((!ble.scans || ble.stuck) && m == BLE_CONN_MODE_HIGH_DUTY && d);
    assert(t == 1 && bda[0] == 0xA0 && trace);
    ++ble.connects;
    return !no_connect;
}
FAKE(wiced_bt_gatt_status_t, wiced_bt_gatt_register, (wiced_bt_gatt_cback_t *cb), WICED_BT_GATT_SUCCESS)
wiced_bt_gatt_status_t wiced_bt_gatt_send_write(uint16_t id, wiced_bt_gatt_write_type_t t, wiced_bt_gatt_value_t *v)
{
    assert(v->len <= sizeof(ble.data));
    ++ble.writes;
    ble.type = t;
    ble.handle = v->handle;
    memcpy(ble.data, v->value, ble.n = v->len);
    return gatt_rc;
}
FAKE(wiced_bool_t, wiced_bt_sdp_db_init, (uint8_t *db, uint16_t n), WICED_TRUE)
FAKE(wiced_result_t, wiced_bt_stack_init, (wiced_bt_management_cback_t *cb, const wiced_bt_cfg_settings_t *s, const wiced_bt_cfg_buf_pool_t *p), WICED_BT_SUCCESS)
FAKE(wiced_result_t, wiced_bt_start_inquiry, (wiced_bt_dev_inq_parms_t *p, wiced_bt_inquiry_result_cback_t *cb), WICED_BT_PENDING)
FAKE(uint32_t, wiced_transport_get_buffer_count, (wiced_transport_buffer_pool_t *p), 1U)
FAKE(wiced_result_t, wiced_transport_init, (const wiced_transport_cfg_t *c), WICED_SUCCESS)
FAKE(wiced_bool_t, wiced_update_cpu_clock, (wiced_bool_t on, wiced_cpu_clk_freq_t f), WICED_TRUE)

static uint16_t channel; // the headset stream gets this one when it opens

static void start(uint8_t role, uint32_t rc)
{
    memset(links, 0, sizeof(links));
    memset(events, 0, sizeof(events));
    memset(timers, 0, sizeof(timers));
    links[0].role = links[1].role = role;
    links[0].policy = links[1].policy = 0xFFFF;
    switch_rc[0] = switch_rc[1] = rc;
    switch_cb = NULL;
    memset(&opened, 0, sizeof(opened));
    memset(&encoder, 0, sizeof(encoder));
    memset(&changed, 0, sizeof(changed));
    open_rc = close_rc = start_rc = suspend_rc = change_rc = AVDT_SUCCESS;
    encodes = 0;
    suspends = 0;
    channel = HEADSET_LINK;
    queued = 0;
    rssi_val = 0;
    rssi_auto = false;
    rssi_reads = 0;
    memset(&ble_params, 0, sizeof(ble_params));
    start_calls = 0;
    memset(&ble, 0, sizeof(ble));
    trace = NULL;
    gatt_rc = WICED_BT_GATT_SUCCESS;
    send_fails = build_fails = parse_fails = false;
    inits = 0;
    settles = hangups = closings = drops = dropped = order = policy_at = switch_at = sends = streams = 0;
    wiced_bt_app_start();
    (void)on_bt_mgmt(BTM_ENABLED_EVT, NULL);
    assert(!trace);
    memcpy(g_mid.src_peer_bda, headset, 6);
}

static void avdt(uint8_t handle, uint8_t *bda, uint8_t ev, wiced_bt_avdt_ctrl_t c) { on_avdt_ctrl(handle, bda, ev, &c); }

static void open_headset(void)
{
    avdt(g_mid.src_handle, headset, AVDT_OPEN_IND_EVT, (wiced_bt_avdt_ctrl_t){ .open_ind.lcid = HEADSET_LINK });
}

static void open_phone(void)
{
    static wiced_bt_avdt_cfg_t cfg = { .num_codec = 1 };

    avdt(g_mid.snk_sbc_handle, phone, AVDT_CONFIG_IND_EVT, (wiced_bt_avdt_ctrl_t){ .config_ind.p_cfg = &cfg });
}

static void answer(unsigned which, uint8_t status)
{
    wiced_bt_dev_switch_role_result_t res = { .status = status };

    memcpy(res.bd_addr, which ? phone : headset, 6);
    if (!status) links[which].role = HCI_ROLE_CENTRAL;
    switch_cb(&res);
}

static void host(uint16_t op, const uint8_t *arg, uint16_t n)
{
    uint8_t *p = malloc(4U + n);

    btv2_wr_le16(p, op);
    btv2_wr_le16(p + 2, n);
    if (n) memcpy(p + 4, arg, n);
    (void)on_hci_rx(p, 4U + n);
}

static const uint8_t *roles(void)
{
    host(SP1_CMD_GET_STATS, NULL, 0);
    return &event(SP1_EVT_STATS)->data[BTV2_STATS_ROLES];
}

static void check_roles(uint8_t a, uint8_t ares, uint8_t b, uint8_t bres)
{
    assert(!memcmp(roles(), (uint8_t[]){ a, ares, b, bres }, 4));
}

static void opens_phone(void)
{
    avdt(g_mid.active_snk_handle, phone, AVDT_OPEN_IND_EVT, (wiced_bt_avdt_ctrl_t){ 0 });
}

static void plays_phone(void)
{
    avdt(g_mid.active_snk_handle, phone, AVDT_START_IND_EVT, (wiced_bt_avdt_ctrl_t){ 0 });
}

static bool awake(void) { return links[1].priority == L2CAP_PRIORITY_NORMAL && links[1].policy == HCI_ENABLE_ROLE_SWITCH; }
static bool sniffs(void) { return links[1].priority == L2CAP_PRIORITY_NORMAL && links[1].policy == (HCI_ENABLE_ROLE_SWITCH | HCI_ENABLE_SNIFF_MODE); }

static void test_roles(void)
{
    // no link reads as zeros, like an image that knows nothing of roles
    start(HCI_ROLE_PERIPHERAL, STARTED);
    memset(g_mid.src_peer_bda, 0, 6);
    check_roles(0, 0, 0, 0);

    // already central needs no switch, only the lock
    start(HCI_ROLE_CENTRAL, STARTED);
    open_headset();
    assert(!links[0].switches && links[0].policy == HCI_ENABLE_ROLE_SWITCH && links[0].policies == 1);

    // two peripheral links switch one after the other, each is locked after its own answer
    start(HCI_ROLE_PERIPHERAL, STARTED);
    open_headset();
    open_phone();
    assert(!links[0].switches && links[0].policy == HCI_ENABLE_ROLE_SWITCH);
    fire_role(SP1_ROLE_SETTLE_MS);
    assert(links[0].switches == 1 && !links[1].switches && links[0].policy == HCI_ENABLE_ROLE_SWITCH);
    // while it is on its way nothing is told yet and the policy stays alone, streams or not
    const unsigned policies = links[0].policies;
    assert(g_mid.roles[LINK_SRC].step == ROLE_ASKED && timer_of(&g_mid.role_timer)->ms == SP1_ROLE_WAIT_MS);
    check_roles(BTV2_ROLE_PERIPHERAL, 0, BTV2_ROLE_PERIPHERAL, 0);
    set_policy(LINK_SRC);
    answer(0, 0);
    assert(g_mid.roles[LINK_SRC].step == ROLE_ANSWERED && links[0].policies == policies && !links[1].switches);
    fire_role(SP1_ROLE_AGAIN_MS);
    assert(g_mid.roles[LINK_SRC].step == ROLE_IDLE && links[0].policies == policies + 1);
    fire_role(SP1_ROLE_SETTLE_MS);
    assert(links[0].policy == HCI_ENABLE_ROLE_SWITCH && links[1].switches == 1);
    answer(1, 0);
    fire_role(SP1_ROLE_AGAIN_MS);
    assert(links[1].policy == (HCI_ENABLE_ROLE_SWITCH | HCI_ENABLE_SNIFF_MODE) && policy_at > switch_at);
    check_roles(BTV2_ROLE_CENTRAL, 0, BTV2_ROLE_CENTRAL, 0);

    // a peer that refuses keeps its role and its link, and the other one still gets its turn
    start(HCI_ROLE_PERIPHERAL, STARTED);
    open_phone();
    open_headset();
    fire_role(SP1_ROLE_SETTLE_MS);
    answer(1, 0x21);
    fire_role(SP1_ROLE_AGAIN_MS);
    fire_role(SP1_ROLE_SETTLE_MS);
    assert(links[1].policy == (HCI_ENABLE_ROLE_SWITCH | HCI_ENABLE_SNIFF_MODE) && links[0].switches == 1);
    // no answer at all ends the wait
    fire_role(SP1_ROLE_WAIT_MS);
    assert(links[0].policy == HCI_ENABLE_ROLE_SWITCH && !hangups);
    check_roles(BTV2_ROLE_PERIPHERAL, BTV2_SWITCH_SILENT, BTV2_ROLE_PERIPHERAL, 0x21);

    // the stack turns it down on the spot, or stays busy
    start(HCI_ROLE_PERIPHERAL, REFUSED);
    open_headset();
    fire_role(SP1_ROLE_SETTLE_MS);
    assert(links[0].switches == 1 && links[0].policy == HCI_ENABLE_ROLE_SWITCH && !hangups);
    check_roles(BTV2_ROLE_PERIPHERAL, (uint8_t)REFUSED, 0, 0);
    start(HCI_ROLE_PERIPHERAL, BUSY);
    open_headset();
    fire_role(SP1_ROLE_SETTLE_MS);
    for (unsigned i = 1; i < SP1_ROLE_TRIES; ++i) {
        assert(links[0].switches == i && links[0].policy == HCI_ENABLE_ROLE_SWITCH);
        fire_role(SP1_ROLE_AGAIN_MS);
    }
    assert(links[0].switches == SP1_ROLE_TRIES && links[0].policy == HCI_ENABLE_ROLE_SWITCH && !hangups);
    check_roles(BTV2_ROLE_PERIPHERAL, (uint8_t)BUSY, 0, 0);

    // a link that goes away in the middle does not block the other
    start(HCI_ROLE_PERIPHERAL, STARTED);
    open_headset();
    open_phone();
    fire_role(SP1_ROLE_SETTLE_MS);
    avdt(0, headset, AVDT_DISCONNECT_IND_EVT, (wiced_bt_avdt_ctrl_t){ 0 });
    fire_role(SP1_ROLE_SETTLE_MS);
    assert(links[1].switches == 1);
    // and is asked again when it returns
    answer(1, 0);
    fire_role(SP1_ROLE_AGAIN_MS);
    open_headset();
    fire_role(SP1_ROLE_SETTLE_MS);
    assert(links[0].switches == 2);

    // an answer that comes after its link ran out of time does not settle the other one
    start(HCI_ROLE_PERIPHERAL, STARTED);
    open_headset();
    open_phone();
    fire_role(SP1_ROLE_SETTLE_MS);
    fire_role(SP1_ROLE_WAIT_MS);
    fire_role(SP1_ROLE_SETTLE_MS);
    assert(links[1].switches == 1 && g_mid.roles[LINK_SNK].step == ROLE_ASKED);
    answer(0, 0x22);
    switch_cb(NULL);
    assert(g_mid.roles[LINK_SNK].step == ROLE_ASKED && links[1].policy == HCI_ENABLE_ROLE_SWITCH);
    assert(g_mid.roles[LINK_SRC].result == BTV2_SWITCH_SILENT && timer_of(&g_mid.role_timer)->ms == SP1_ROLE_WAIT_MS);
    answer(1, 0);
    fire_role(SP1_ROLE_AGAIN_MS);
    check_roles(BTV2_ROLE_PERIPHERAL, BTV2_SWITCH_SILENT, BTV2_ROLE_CENTRAL, 0);
    // nor does one for a link that went away
    start(HCI_ROLE_PERIPHERAL, STARTED);
    open_headset();
    open_phone();
    fire_role(SP1_ROLE_SETTLE_MS);
    avdt(0, headset, AVDT_DISCONNECT_IND_EVT, (wiced_bt_avdt_ctrl_t){ 0 });
    fire_role(SP1_ROLE_SETTLE_MS);
    answer(0, 0);
    assert(links[1].switches == 1 && g_mid.roles[LINK_SNK].step == ROLE_ASKED && g_mid.roles[LINK_SRC].step == ROLE_IDLE);

    // the open or the start of a stream gives a switch that failed one more go, not more
    for (unsigned how = 0; how < 4; ++how) {
        const bool late = how & 1;
        void (*const again)(void) = how & 2 ? plays_phone : opens_phone;

        start(HCI_ROLE_PERIPHERAL, STARTED);
        open_phone();
        if (!late) again();
        fire_role(SP1_ROLE_SETTLE_MS);
        answer(1, 0x35);
        fire_role(SP1_ROLE_AGAIN_MS);
        if (late) again();
        check_roles(BTV2_ROLE_PERIPHERAL, 0, BTV2_ROLE_PERIPHERAL, 0x35);
        fire_role(SP1_ROLE_SETTLE_MS);
        assert(links[1].switches == 2);
        answer(1, 0x35);
        fire_role(SP1_ROLE_AGAIN_MS);
        assert(links[1].switches == 2 && g_mid.roles[LINK_SNK].step == ROLE_IDLE && !timer_of(&g_mid.role_timer)->ms);
    }
    // central needs none, and one without an answer still holds the slot of the stack
    start(HCI_ROLE_CENTRAL, STARTED);
    open_phone();
    opens_phone();
    plays_phone();
    assert(!links[1].switches && !timer_of(&g_mid.role_timer)->ms);
    // one without an answer gets the same single go, whether the stack took it, stays busy or never answers again
    for (unsigned how = 0; how < 3; ++how) {
        start(HCI_ROLE_PERIPHERAL, STARTED);
        open_phone();
        opens_phone();
        plays_phone();
        fire_role(SP1_ROLE_SETTLE_MS);
        fire_role(SP1_ROLE_WAIT_MS);
        assert(links[1].switches == 1 && g_mid.roles[LINK_SNK].step == ROLE_POLICY && g_mid.roles[LINK_SNK].result == BTV2_SWITCH_SILENT);
        if (how == 1) switch_rc[1] = BUSY;
        fire_role(SP1_ROLE_SETTLE_MS);
        if (!how) {
            answer(1, 0);
            fire_role(SP1_ROLE_AGAIN_MS);
        } else if (how == 1) {
            for (unsigned i = 1; i < SP1_ROLE_TRIES; ++i) fire_role(SP1_ROLE_AGAIN_MS);
        } else {
            fire_role(SP1_ROLE_WAIT_MS);
        }
        assert(links[1].switches == (how == 1 ? 1 + SP1_ROLE_TRIES : 2) && g_mid.roles[LINK_SNK].step == ROLE_IDLE && !timer_of(&g_mid.role_timer)->ms);
        check_roles(BTV2_ROLE_PERIPHERAL, 0, how ? BTV2_ROLE_PERIPHERAL : BTV2_ROLE_CENTRAL, !how ? 0 : how == 1 ? (uint8_t)BUSY : BTV2_SWITCH_SILENT);
    }
    // a start never touches a switch on its way, in none of its steps
    start(HCI_ROLE_PERIPHERAL, STARTED);
    open_phone();
    for (unsigned step = ROLE_POLICY; step <= ROLE_ANSWERED; ++step) {
        const uint32_t left = timer_of(&g_mid.role_timer)->ms;
        const unsigned told = links[1].policies, asked = links[1].switches;

        plays_phone();
        assert(g_mid.roles[LINK_SNK].step == step && links[1].policies == told && links[1].switches == asked && timer_of(&g_mid.role_timer)->ms == left);
        if (step == ROLE_POLICY) fire_role(SP1_ROLE_SETTLE_MS);
        if (step == ROLE_ASKED) answer(1, 0);
    }
    fire_role(SP1_ROLE_AGAIN_MS);
    assert(links[1].switches == 1 && g_mid.roles[LINK_SNK].step == ROLE_IDLE);
    // the start of a stream that is not the active one asks for nothing
    start(HCI_ROLE_PERIPHERAL, REFUSED);
    open_phone();
    fire_role(SP1_ROLE_SETTLE_MS);
    avdt(g_mid.snk_aac_handle, phone, AVDT_START_IND_EVT, (wiced_bt_avdt_ctrl_t){ 0 });
    assert(links[1].switches == 1 && g_mid.roles[LINK_SNK].step == ROLE_IDLE);

    // one the peer does not allow is never asked for again on that link, whatever its stream does
    for (unsigned early = 0; early < 2; ++early) {
        start(HCI_ROLE_PERIPHERAL, STARTED);
        open_phone();
        if (early) opens_phone();
        fire_role(SP1_ROLE_SETTLE_MS);
        answer(1, 0x21);
        fire_role(SP1_ROLE_AGAIN_MS);
        assert(sniffs());
        for (unsigned i = 0; i < 3; ++i) {
            open_phone();
            opens_phone();
            assert(sniffs());
            plays_phone();
            assert(awake() && links[1].switches == 1 && g_mid.roles[LINK_SNK].step == ROLE_IDLE && !timer_of(&g_mid.role_timer)->ms);
            avdt(g_mid.active_snk_handle, phone, AVDT_CLOSE_IND_EVT, (wiced_bt_avdt_ctrl_t){ 0 });
        }
        check_roles(BTV2_ROLE_PERIPHERAL, 0, BTV2_ROLE_PERIPHERAL, 0x21);
        // the other link still gets its switch
        open_headset();
        fire_role(SP1_ROLE_SETTLE_MS);
        assert(links[0].switches == 1);
        answer(0, 0);
        fire_role(SP1_ROLE_AGAIN_MS);
        // a new link is asked once more, and so is another phone that comes while the end of the last is still due
        if (early) {
            avdt(0, phone, AVDT_DISCONNECT_IND_EVT, (wiced_bt_avdt_ctrl_t){ 0 });
        } else {
            g_mid.snk_peer_bda[0] ^= 1U;
        }
        open_phone();
        fire_role(SP1_ROLE_SETTLE_MS);
        assert(links[1].switches == 2);
    }

    // whichever link goes away in whichever step, the other one gets its switch and no timer is left over
    for (unsigned how = 0; how < 8; ++how) {
        const unsigned gone = how & 1;
        uint8_t *const peer = gone ? phone : headset;

        start(HCI_ROLE_PERIPHERAL, how >> 1 == 3 ? BUSY : STARTED);
        if (gone) open_phone();
        open_headset();
        if (!gone) open_phone();
        if (how >> 1) fire_role(SP1_ROLE_SETTLE_MS);
        if (how >> 1 == 2) answer(gone, 0x21);
        switch_rc[0] = switch_rc[1] = STARTED;
        avdt(0, peer, AVDT_DISCONNECT_IND_EVT, (wiced_bt_avdt_ctrl_t){ 0 });
        assert(g_mid.roles[gone].step == ROLE_IDLE && g_mid.roles[!gone].step == ROLE_POLICY);
        // back before the other one is through
        if (gone) open_phone(); else open_headset();
        fire_role(SP1_ROLE_SETTLE_MS);
        assert(links[!gone].switches == 1);
        answer(!gone, 0);
        fire_role(SP1_ROLE_AGAIN_MS);
        fire_role(SP1_ROLE_SETTLE_MS);
        answer(gone, 0);
        fire_role(SP1_ROLE_AGAIN_MS);
        check_roles(BTV2_ROLE_CENTRAL, 0, BTV2_ROLE_CENTRAL, 0);
        assert(!timer_of(&g_mid.role_timer)->ms);
    }
    // the last link to go takes the timer with it
    start(HCI_ROLE_PERIPHERAL, STARTED);
    open_phone();
    avdt(0, phone, AVDT_DISCONNECT_IND_EVT, (wiced_bt_avdt_ctrl_t){ 0 });
    assert(!timer_of(&g_mid.role_timer)->ms && !links[1].switches);
}

static void test_priority(void)
{
    start(HCI_ROLE_CENTRAL, STARTED);
    open_headset();
    open_phone();
    const uint8_t handle[2] = { g_mid.src_handle, g_mid.snk_sbc_handle };
    uint8_t *const peer[2] = { headset, phone };

    // a phone without a stream gets nothing extra
    assert(links[0].priority == L2CAP_PRIORITY_HIGH && links[1].priority == L2CAP_PRIORITY_NORMAL);
    assert(links[0].policy == HCI_ENABLE_ROLE_SWITCH && links[1].policy == (HCI_ENABLE_ROLE_SWITCH | HCI_ENABLE_SNIFF_MODE));
    links[1].priority = L2CAP_PRIORITY_HIGH;
    for (unsigned i = 0; i < 2; ++i) {
        const uint8_t begin = i ? AVDT_START_IND_EVT : AVDT_START_CFM_EVT;

        if (!i) host(SP1_CMD_SRC_START, NULL, 0);
        avdt(handle[i], peer[i], begin, (wiced_bt_avdt_ctrl_t){ 0 });
        assert(links[i].priority == (i ? L2CAP_PRIORITY_NORMAL : L2CAP_PRIORITY_HIGH));
        links[i].priority = L2CAP_PRIORITY_HIGH;
        avdt(handle[i], peer[i], AVDT_SUSPEND_IND_EVT, (wiced_bt_avdt_ctrl_t){ 0 });
        assert(links[i].priority == L2CAP_PRIORITY_NORMAL && links[!i].priority == L2CAP_PRIORITY_HIGH);
        if (!i) host(SP1_CMD_SRC_START, NULL, 0);
        avdt(handle[i], peer[i], begin, (wiced_bt_avdt_ctrl_t){ 0 });
        assert(links[i].priority == (i ? L2CAP_PRIORITY_NORMAL : L2CAP_PRIORITY_HIGH));
        links[i].priority = L2CAP_PRIORITY_HIGH;
        avdt(handle[i], peer[i], AVDT_CLOSE_IND_EVT, (wiced_bt_avdt_ctrl_t){ 0 });
        assert(links[i].priority == L2CAP_PRIORITY_NORMAL);
        links[i].priority = L2CAP_PRIORITY_HIGH;
        avdt(0, peer[i], AVDT_DISCONNECT_IND_EVT, (wiced_bt_avdt_ctrl_t){ 0 });
        assert(links[i].priority == L2CAP_PRIORITY_NORMAL);
        links[i].priority = L2CAP_PRIORITY_HIGH;
    }
}

// headphones to whoever looks, the source role only shows in the service records
static void test_identity(void)
{
    static const uint8_t cod[3] = { 0x24, 0x04, 0x18 };
    unsigned at = 0, names = 0, sinks = 0;

    start(HCI_ROLE_CENTRAL, STARTED);
    assert(!memcmp(class, cod, 3) && !memcmp(sp1_mid_cfg_settings.device_class, cod, 3));
    while (at < eir_len) {
        const uint8_t n = eir[at], type = eir[at + 1];

        assert(n && at + n + 1U <= eir_len);
        names += type == BT_EIR_COMPLETE_LOCAL_NAME_TYPE && n == 1U + strlen((char *)sp1_mid_cfg_settings.device_name);
        for (unsigned i = 2; type == BT_EIR_COMPLETE_16BITS_UUID_TYPE && i < n; i += 2) {
            const uint16_t id = btv2_rd_le16(&eir[at + i]);

            assert(id == 0x110B || id == 0x110C || id == 0x110E);
            sinks += id == 0x110B;
        }
        at += n + 1U;
    }
    assert(at == eir_len && names == 1 && sinks == 1);
    unsigned sources = 0;
    for (unsigned i = 0; i + 1U < sp1_mid_sdp_db_size; ++i) sources += sp1_mid_sdp_db[i] == 0x11 && sp1_mid_sdp_db[i + 1] == 0x0A;
    assert(sources == 1);
    // the search for the headset control leaves most of the air to the stream
    assert(sp1_mid_cfg_settings.ble_scan_cfg.high_duty_scan_window == 16 && sp1_mid_cfg_settings.ble_scan_cfg.high_duty_scan_interval == 96);
    assert(sp1_mid_cfg_settings.max_pwr_db_val == 10);
}

static void asks_pin(uint8_t *bda, bool simple)
{
    wiced_bt_management_evt_data_t d = { 0 };

    if (simple) memcpy(d.user_confirmation_request.bd_addr, bda, 6);
    else d.pin_request.bd_addr = (wiced_bt_device_address_t *)bda;
    memset(&paired, 0, sizeof(paired));
    (void)on_bt_mgmt(simple ? BTM_USER_CONFIRMATION_REQUEST_EVT : BTM_PIN_REQUEST_EVT, &d);
}

// an old seat gets the pin under the same rule as the confirmation of a new phone
static void test_pin(void)
{
    static const uint8_t opens[] = { 1, 45, 0, 1 }, closes[] = { 0 };
    static uint8_t stranger[6] = { 0xC0 };

    start(HCI_ROLE_CENTRAL, STARTED);
    for (unsigned simple = 0; simple < 2; ++simple) {
        asks_pin(stranger, simple);
        assert(paired.count == 1 && paired.res == WICED_BT_ERROR && paired.peer == 0xC0);
        asks_pin(headset, simple);
        assert(paired.count == 1 && paired.res == WICED_BT_SUCCESS && paired.peer == 0xA0);
        host(SP1_CMD_SET_SCAN, opens, sizeof(opens));
        asks_pin(stranger, simple);
        assert(paired.count == 1 && paired.res == WICED_BT_SUCCESS && (simple || !memcmp(paired.pin, "0000", 4)));
        host(SP1_CMD_SET_SCAN, closes, sizeof(closes));
        asks_pin(stranger, simple);
        assert(paired.res == WICED_BT_ERROR);
        host(SP1_CMD_SET_SCAN, opens, sizeof(opens));
        timer_of(&g_mid.disc_timer)->cb(0);
        asks_pin(stranger, simple);
        assert(paired.res == WICED_BT_ERROR);
    }
    // the bond names the headset as well, an event without an address has nobody to answer
    memset(g_mid.src_peer_bda, 0, 6);
    asks_pin(headset, false);
    assert(paired.res == WICED_BT_ERROR);
    g_mid.bonds[BTV2_BOND_SLOT_HEADSET].valid = 1;
    memcpy(g_mid.bonds[BTV2_BOND_SLOT_HEADSET].bda, headset, 6);
    asks_pin(headset, false);
    assert(paired.res == WICED_BT_SUCCESS);
    asks_pin(NULL, false);
    (void)on_bt_mgmt(BTM_PIN_REQUEST_EVT, NULL);
    assert(!paired.count);
}

static bool found_and_paged(void) { return visible == BTM_GENERAL_DISCOVERABLE && pageable == BTM_CONNECTABLE; }
static bool hidden(void) { return visible == BTM_NON_DISCOVERABLE && pageable == BTM_NON_CONNECTABLE; }

static void both_play(void)
{
    start(HCI_ROLE_CENTRAL, STARTED);
    open_phone();
    open_headset();
    host(SP1_CMD_SRC_START, NULL, 0);
    avdt(g_mid.src_handle, headset, AVDT_START_CFM_EVT, (wiced_bt_avdt_ctrl_t){ 0 });
    plays_phone();
    assert(hidden() && g_mid.scan_paused_for_dual);
}

// the scans rest while both streams run, except in a window somebody asked for
static void test_user_window(void)
{
    static const uint8_t opens[] = { 1, 45, 0, 1 }, closes[] = { 0 };

    for (unsigned end = 0; end < 4; ++end) {
        wiced_bt_management_evt_data_t d = { 0 };

        both_play();
        host(SP1_CMD_SET_SCAN, opens, sizeof(opens));
        assert(found_and_paged() && timer_of(&g_mid.disc_timer)->ms == 45);
        // a phone that pauses and goes on in between does not close it
        avdt(g_mid.active_snk_handle, phone, AVDT_SUSPEND_IND_EVT, (wiced_bt_avdt_ctrl_t){ 0 });
        assert(found_and_paged());
        plays_phone();
        assert(found_and_paged());
        if (end == 0) host(SP1_CMD_SET_SCAN, closes, sizeof(closes));
        else if (end == 1) timer_of(&g_mid.disc_timer)->cb(0);
        else if (end == 2) {
            d.pairing_complete.bd_addr = phone;
            (void)on_bt_mgmt(BTM_PAIRING_COMPLETE_EVT, &d);
        } else open_phone();
        // and once it ends the air belongs to the streams again
        assert(!g_mid.user_disc_req && !timer_of(&g_mid.disc_timer)->ms && hidden());
        avdt(g_mid.active_snk_handle, phone, AVDT_SUSPEND_IND_EVT, (wiced_bt_avdt_ctrl_t){ 0 });
        assert(visible == BTM_NON_DISCOVERABLE && pageable == BTM_CONNECTABLE);
    }
    // with one stream the end leaves the page scan for the phone we know
    start(HCI_ROLE_CENTRAL, STARTED);
    open_headset();
    host(SP1_CMD_SET_SCAN, opens, sizeof(opens));
    assert(found_and_paged());
    host(SP1_CMD_SET_SCAN, closes, sizeof(closes));
    assert(visible == BTM_NON_DISCOVERABLE && pageable == BTM_CONNECTABLE);
    // the window that opens by itself still waits for a bonded headset
    start(HCI_ROLE_CENTRAL, STARTED);
    g_mid.bonds[BTV2_BOND_SLOT_HEADSET].valid = 1;
    host(SP1_CMD_SET_SCAN, (const uint8_t[]){ 1, 45, 0, 0 }, 4);
    assert(hidden());
    timer_of(&g_mid.phone_timer)->cb(0);
    assert(found_and_paged());
}

// old bonded phone auto-reconnect is rejected while fn+next pairing window is open
static void test_old_phone_window(void)
{
    static const uint8_t opens[] = { 1, 45, 0, 1 };
    static uint8_t ife[6] = { 0xD0, 0xD1, 0xD2, 0xD3, 0xD4, 0xD5 };
    wiced_bt_avdt_cfg_t cfg = { .psc_mask = AVDT_PSC_TRANS, .num_codec = 1,
                                .codec_info = { 6, 0, A2D_MEDIA_CT_SBC, A2D_SBC_IE_SAMP_FREQ_48 | A2D_SBC_IE_CH_MD_JOINT,
                                                A2D_SBC_IE_BLOCKS_16 | A2D_SBC_IE_SUBBAND_8 | A2D_SBC_IE_ALLOC_MD_L, 2, 53 } };

    start(HCI_ROLE_CENTRAL, STARTED);
    g_mid.bonds[BTV2_BOND_SLOT_PHONE].valid = 1;
    memcpy(g_mid.bonds[BTV2_BOND_SLOT_PHONE].bda, phone, 6);
    host(SP1_CMD_SET_SCAN, opens, sizeof(opens));
    assert(g_mid.user_disc_req && found_and_paged());

    // old phone tries to auto-reconnect over a2dp and avrcp: both rejected, window stays open
    const unsigned conns0 = event(SP1_EVT_AUDIO_CONNECTED)->count;
    const unsigned drops0 = drops;
    const unsigned closes0 = avrc_closes;
    const unsigned tg0 = event(SP1_EVT_AVRC_TG_CONNECTED)->count;

    avdt(g_mid.snk_sbc_handle, phone, AVDT_CONFIG_IND_EVT, (wiced_bt_avdt_ctrl_t){ .config_ind = { .p_cfg = &cfg } });
    assert(cfg_rsp_err == AVDT_ERR_BAD_STATE && drops == drops0 + 1 && dropped == phone[0]);
    assert(g_mid.user_disc_req && found_and_paged() && !g_mid.active_snk_handle);
    assert(event(SP1_EVT_AUDIO_CONNECTED)->count == conns0);

    on_avrc_ctrl(PHONE_AVRC, AVRC_OPEN_IND_EVT, AVRC_SUCCESS, phone);
    assert(avrc_closes == closes0 + 1 && !g_mid.avrc_snk_up);
    assert(event(SP1_EVT_AVRC_TG_CONNECTED)->count == tg0);

    // new device (ife seat) connects cleanly and closes the window
    avdt(g_mid.snk_sbc_handle, ife, AVDT_CONFIG_IND_EVT, (wiced_bt_avdt_ctrl_t){ .config_ind = { .p_cfg = &cfg } });
    assert(cfg_rsp_err == 0 && !g_mid.user_disc_req && g_mid.active_snk_handle == g_mid.snk_sbc_handle);
    assert(event(SP1_EVT_AUDIO_CONNECTED)->count == conns0 + 1);

    // once window times out, normal old-phone auto-reconnect works again
    start(HCI_ROLE_CENTRAL, STARTED);
    g_mid.bonds[BTV2_BOND_SLOT_PHONE].valid = 1;
    memcpy(g_mid.bonds[BTV2_BOND_SLOT_PHONE].bda, phone, 6);
    host(SP1_CMD_SET_SCAN, opens, sizeof(opens));
    timer_of(&g_mid.disc_timer)->cb(0);
    assert(!g_mid.user_disc_req);
    avdt(g_mid.snk_sbc_handle, phone, AVDT_CONFIG_IND_EVT, (wiced_bt_avdt_ctrl_t){ .config_ind = { .p_cfg = &cfg } });
    assert(cfg_rsp_err == 0 && g_mid.active_snk_handle == g_mid.snk_sbc_handle);
    on_avrc_ctrl(PHONE_AVRC, AVRC_OPEN_IND_EVT, AVRC_SUCCESS, phone);
    assert(g_mid.avrc_snk_up);

    // re-pairing the old phone clears user_disc_req via pairing_complete, then a2dp succeeds
    start(HCI_ROLE_CENTRAL, STARTED);
    g_mid.bonds[BTV2_BOND_SLOT_PHONE].valid = 1;
    memcpy(g_mid.bonds[BTV2_BOND_SLOT_PHONE].bda, phone, 6);
    host(SP1_CMD_SET_SCAN, opens, sizeof(opens));
    wiced_bt_management_evt_data_t pd = { 0 };

    pd.pairing_complete.bd_addr = phone;
    (void)on_bt_mgmt(BTM_PAIRING_COMPLETE_EVT, &pd);
    assert(!g_mid.user_disc_req);
    avdt(g_mid.snk_sbc_handle, phone, AVDT_CONFIG_IND_EVT, (wiced_bt_avdt_ctrl_t){ .config_ind = { .p_cfg = &cfg } });
    assert(cfg_rsp_err == 0 && g_mid.active_snk_handle == g_mid.snk_sbc_handle);
}

static void hear(uint8_t handle, uint8_t label, uint8_t ctype)
{
    wiced_bt_avrc_msg_t msg = { .hdr.ctype = ctype, .hdr.opcode = AVRC_OP_VENDOR };

    on_avrc_msg(handle, label, AVRC_OP_VENDOR, &msg);
}

static void notice(uint8_t label, uint8_t ctype, uint8_t vol)
{
    heard_rsp = (wiced_bt_avrc_response_t){ .reg_notif = { .pdu = AVRC_PDU_REGISTER_NOTIFICATION, .event_id = AVRC_EVT_VOLUME_CHANGE, .param.volume = vol } };
    hear(HEADSET_AVRC, label, ctype);
}

static const struct sent *last(void) { return &sent[sends - 1]; }

static bool asks(const struct sent *s)
{
    return s->handle == HEADSET_AVRC && s->ctype == AVRC_CMD_NOTIF && s->cmd.pdu == AVRC_PDU_REGISTER_NOTIFICATION &&
           s->cmd.reg_notif.event_id == AVRC_EVT_VOLUME_CHANGE;
}

static void set_volume(uint8_t handle, uint8_t vol)
{
    heard_cmd = (wiced_bt_avrc_command_t){ .volume = { .pdu = AVRC_PDU_SET_ABSOLUTE_VOLUME, .volume = vol } };
    hear(handle, 2, AVRC_CMD_CTRL);
}

static void test_headset(void)
{
    const struct event *turn = NULL;

    start(HCI_ROLE_CENTRAL, STARTED);
    on_avrc_ctrl(HEADSET_AVRC, AVRC_OPEN_IND_EVT, AVRC_SUCCESS, headset);
    assert(sends == 1 && asks(last()));
    turn = event(SP1_EVT_AVRC_CT_VOL_LEVEL);
    // the first level is only where it stands, a turn is reported and asked for again
    notice(last()->label, AVRC_RSP_INTERIM, 64);
    assert(!turn->count && sends == 1);
    notice(last()->label, AVRC_RSP_CHANGED, 127);
    assert(turn->count == 1 && turn->data[0] == HEADSET_AVRC && turn->data[2] == 100 && !turn->data[3] && sends == 2 && asks(last()));
    notice(last()->label, AVRC_RSP_INTERIM, 127);
    assert(turn->count == 1);
    notice(last()->label, AVRC_RSP_CHANGED, 0);
    assert(turn->count == 2 && turn->data[2] == 0 && sends == 3);
    // a turn between two requests shows up in the next first answer
    notice(last()->label, AVRC_RSP_INTERIM, 8);
    assert(turn->count == 3 && turn->data[2] == 6 && !turn->data[3]);
    const uint8_t open = last()->label;

    // commands never take the label the request still holds
    for (unsigned i = 0; i < 40; ++i) {
        host(SP1_CMD_AVRC_CT_VOL_LEVEL, (uint8_t[]){ HEADSET_AVRC, 0, 50 }, 3);
        assert(last()->cmd.pdu == AVRC_PDU_SET_ABSOLUTE_VOLUME && last()->cmd.volume.volume == 64 && last()->label != open);
        hear(HEADSET_AVRC, last()->label, AVRC_RSP_ACCEPT);
        sends = 1;
    }
    assert(event(SP1_EVT_AVRC_CT_STATUS)->count == 40 && turn->count == 3);

    // a headset can also set it with a command, that never looks like the phone
    set_volume(HEADSET_AVRC, 32);
    assert(last()->handle == HEADSET_AVRC && last()->ctype == AVRC_RSP_ACCEPT && last()->rsp.volume.volume == 32);
    assert(turn->count == 4 && turn->data[2] == 25 && turn->data[3] == 1 && !event(SP1_EVT_AVRC_TG_VOL_LEVEL)->count);

    // one that turns the request down is not asked again
    sends = 0;
    notice(open, AVRC_RSP_REJ, 0);
    notice(open, AVRC_RSP_CHANGED, 5);
    assert(!sends && turn->count == 4 && !g_mid.notif_pending);

    // nothing outlives the channel
    on_avrc_ctrl(HEADSET_AVRC, AVRC_OPEN_IND_EVT, AVRC_SUCCESS, headset);
    const uint8_t old = last()->label;

    on_avrc_ctrl(HEADSET_AVRC, AVRC_CLOSE_IND_EVT, 0, headset);
    assert(event(SP1_EVT_AVRC_CT_DISCONN)->count == 1 && !g_mid.notif_pending);
    sends = 0;
    notice(old, AVRC_RSP_CHANGED, 99);
    assert(!sends && turn->count == 4);

    // a stack without room for the request leaves nothing half open
    send_fails = true;
    on_avrc_ctrl(HEADSET_AVRC, AVRC_OPEN_IND_EVT, AVRC_SUCCESS, headset);
    send_fails = false;
    assert(!g_mid.notif_pending);
}

static uint8_t tag; // of the last command

static void set_headset(uint8_t handle, uint8_t pct)
{
    if (!++tag) ++tag;
    host(SP1_CMD_AVRC_CT_VOL_LEVEL, (uint8_t[]){ handle, 0, pct, tag }, 4);
}

static void test_labels(void)
{
    const struct event *verdict = NULL;

    start(HCI_ROLE_CENTRAL, STARTED);
    on_avrc_ctrl(HEADSET_AVRC, AVRC_OPEN_IND_EVT, AVRC_SUCCESS, headset);
    verdict = event(SP1_EVT_AVRC_CT_STATUS);
    uint8_t asked = last()->label;

    set_headset(HEADSET_AVRC, 50);
    const uint8_t held = last()->label;

    // the counter wraps more than once while the headset owes both answers
    assert(held != asked && g_mid.vol_pending && timer_of(&g_mid.vol_timer)->ms == SP1_VOL_WAIT_MS);
    for (unsigned i = 0; i < 40; ++i) {
        sends = 0;
        notice(asked, AVRC_RSP_CHANGED, (uint8_t)i);
        assert(sends == 1 && asks(last()) && last()->label != held);
        asked = last()->label;
    }
    for (unsigned i = 0; i < 40; ++i) {
        const uint8_t next = next_label();

        assert(next != held && next != asked);
    }
    // an interim answer is no verdict, the final one frees the label
    hear(HEADSET_AVRC, held, AVRC_RSP_INTERIM);
    assert(g_mid.vol_pending && !verdict->count);
    hear(HEADSET_AVRC, held, AVRC_RSP_REJ);
    assert(!g_mid.vol_pending && !timer_of(&g_mid.vol_timer)->ms && verdict->count == 1 && verdict->data[0] == 7);

    // so does the end of the wait, which is a failure, and a late answer is nobody's then
    set_headset(HEADSET_AVRC, 60);
    timer_of(&g_mid.vol_timer)->cb(0);
    hear(HEADSET_AVRC, last()->label, AVRC_RSP_ACCEPT);
    assert(!g_mid.vol_pending && verdict->count == 2 && verdict->data[0] == BTV2_VOL_SILENT && verdict->data[1] == tag);
    // and the end of the channel, a new one starts clean
    set_headset(HEADSET_AVRC, 60);
    const uint8_t old = last()->label;

    on_avrc_ctrl(HEADSET_AVRC, AVRC_CLOSE_IND_EVT, 0, headset);
    assert(!g_mid.vol_pending && !timer_of(&g_mid.vol_timer)->ms);
    on_avrc_ctrl(HEADSET_AVRC + 1, AVRC_OPEN_IND_EVT, AVRC_SUCCESS, headset);
    hear(HEADSET_AVRC, old, AVRC_RSP_ACCEPT);
    assert(verdict->count == 2);
    // a level for the closed channel is refused at once
    sends = 0;
    set_headset(HEADSET_AVRC, 70);
    assert(!sends && verdict->count == 3 && verdict->data[0] == 7);
    set_headset(HEADSET_AVRC + 1, 70);
    assert(sends == 1 && last()->handle == HEADSET_AVRC + 1);
}

static void verdicts(uint8_t handle, unsigned label, uint8_t ctype, unsigned count, uint8_t status)
{
    const struct event *v = event(SP1_EVT_AVRC_CT_STATUS);

    hear(handle, (uint8_t)label, ctype);
    assert(v->count == count && (!count || v->data[0] == status));
}

// what the host heard about one command, exactly once or not yet
static int verdict_of(uint8_t which)
{
    int status = -1;

    for (unsigned i = 0; i < settles; ++i) {
        if (settled[i].tag != which) continue;
        assert(status < 0);
        status = settled[i].status;
    }
    return status;
}

static void test_volume_queue(void)
{
    start(HCI_ROLE_CENTRAL, STARTED);
    on_avrc_ctrl(HEADSET_AVRC, AVRC_OPEN_IND_EVT, AVRC_SUCCESS, headset);
    const uint8_t asked = last()->label;

    // the second command waits for the first, and nobody else gets a label that is out
    set_headset(HEADSET_AVRC, 40);
    const uint8_t first = last()->label;

    set_headset(HEADSET_AVRC, 50);
    set_headset(HEADSET_AVRC, 65);
    assert(sends == 2 && g_mid.vol_pending && g_mid.vol_label == first);
    for (unsigned i = 0; i < 40; ++i) {
        const uint8_t next = next_label();

        assert(next != first && next != asked);
    }
    // only the latest one follows, the one it replaced has failed and each gets its own verdict
    assert(verdict_of(tag - 1) == 7 && verdict_of(tag - 2) == -1 && verdict_of(tag) == -1);
    verdicts(HEADSET_AVRC, first, AVRC_RSP_ACCEPT, 2, 0);
    assert(verdict_of(tag - 2) == 0 && verdict_of(tag) == -1);
    assert(sends == 3 && last()->cmd.volume.volume == btv2_pct_to_vol(65) && last()->label != asked && last()->label != first);
    verdicts(HEADSET_AVRC, first, AVRC_RSP_ACCEPT, 2, 0);
    verdicts(HEADSET_AVRC, last()->label, AVRC_RSP_ACCEPT, 3, 0);
    assert(sends == 3 && !g_mid.vol_pending && !timer_of(&g_mid.vol_timer)->ms);

    // a long run of pairs wraps the labels, none is ever out twice
    for (unsigned i = 0; i < 40; ++i) {
        sends = 0;
        set_headset(HEADSET_AVRC, 10);
        const uint8_t one = last()->label;

        set_headset(HEADSET_AVRC, 20);
        for (unsigned k = 0; k < i; ++k) assert(next_label() != one);
        verdicts(HEADSET_AVRC, one, i & 1 ? AVRC_RSP_REJ : AVRC_RSP_ACCEPT, 2 * i + 4, i & 1 ? 7 : 0);
        assert(settled[settles - 1].tag == (uint8_t)(tag - 1));
        assert(sends == 2 && last()->cmd.volume.volume == btv2_pct_to_vol(20) && last()->label != asked);
        verdicts(HEADSET_AVRC, last()->label, AVRC_RSP_ACCEPT, 2 * i + 5, 0);
        assert(settled[settles - 1].tag == tag);
    }

    // an answer that never comes does not hold the next level for ever
    sends = 0;
    set_headset(HEADSET_AVRC, 30);
    const uint8_t lost_label = last()->label;

    set_headset(HEADSET_AVRC, 70);
    timer_of(&g_mid.vol_timer)->cb(0);
    assert(sends == 2 && last()->cmd.volume.volume == btv2_pct_to_vol(70) && last()->label != lost_label);
    assert(g_mid.vol_pending && timer_of(&g_mid.vol_timer)->ms == SP1_VOL_WAIT_MS);
    verdicts(HEADSET_AVRC, lost_label, AVRC_RSP_ACCEPT, 84, BTV2_VOL_SILENT);
    assert(settled[83].tag == (uint8_t)(tag - 1));
    verdicts(HEADSET_AVRC, last()->label, AVRC_RSP_REJ, 85, 7);
    assert(settled[84].tag == tag);

    // one that cannot be sent after its wait is a failure
    set_headset(HEADSET_AVRC, 30);
    set_headset(HEADSET_AVRC, 70);
    send_fails = true;
    verdicts(HEADSET_AVRC, last()->label, AVRC_RSP_ACCEPT, 87, 7);
    send_fails = false;
    assert(!g_mid.vol_pending && !settled[85].status && settled[85].tag == (uint8_t)(tag - 1) && settled[86].tag == tag);

    // neither the running nor the waiting one outlives the channel
    set_headset(HEADSET_AVRC, 30);
    set_headset(HEADSET_AVRC, 70);
    const uint8_t old = last()->label;

    on_avrc_ctrl(HEADSET_AVRC, AVRC_CLOSE_IND_EVT, 0, headset);
    on_avrc_ctrl(HEADSET_AVRC, AVRC_OPEN_IND_EVT, AVRC_SUCCESS, headset);
    sends = 0;
    assert(!g_mid.vol_pending && !timer_of(&g_mid.vol_timer)->ms);
    verdicts(HEADSET_AVRC, old, AVRC_RSP_ACCEPT, 87, 7);
    assert(!sends);
    set_headset(HEADSET_AVRC, 0);
    verdicts(HEADSET_AVRC, last()->label, AVRC_RSP_ACCEPT, 88, 0);
    assert(sends == 1 && !last()->cmd.volume.volume);
}

static void test_late_echo(void)
{
    const struct event *turn = NULL;

    start(HCI_ROLE_CENTRAL, STARTED);
    on_avrc_ctrl(HEADSET_AVRC, AVRC_OPEN_IND_EVT, AVRC_SUCCESS, headset);
    turn = event(SP1_EVT_AVRC_CT_VOL_LEVEL);
    uint8_t open = last()->label;

    notice(open, AVRC_RSP_INTERIM, 20);
    // a ramp whose levels come back while the next one is on its way, before or after its answer
    for (uint8_t vol = 1; vol <= 40; ++vol) {
        if (!g_mid.vol_pending) set_headset(HEADSET_AVRC, vol);
        const uint8_t label = g_mid.vol_label;

        set_headset(HEADSET_AVRC, vol + 1);
        const bool early = vol & 1;

        if (early) {
            notice(open, AVRC_RSP_CHANGED, btv2_pct_to_vol(vol));
            open = last()->label;
        }
        hear(HEADSET_AVRC, label, AVRC_RSP_ACCEPT);
        assert(g_mid.vol_sent == btv2_pct_to_vol(vol + 1));
        if (!early) {
            notice(open, AVRC_RSP_CHANGED, btv2_pct_to_vol(vol));
            open = last()->label;
        }
        notice(open, AVRC_RSP_INTERIM, btv2_pct_to_vol(vol));
        assert(!turn->count);
        sends = 1;
    }
    hear(HEADSET_AVRC, g_mid.vol_label, AVRC_RSP_ACCEPT);

    // back to the level before ours is a turn
    set_headset(HEADSET_AVRC, 40);
    hear(HEADSET_AVRC, g_mid.vol_label, AVRC_RSP_ACCEPT);
    set_headset(HEADSET_AVRC, 65);
    hear(HEADSET_AVRC, g_mid.vol_label, AVRC_RSP_ACCEPT);
    notice(open, AVRC_RSP_CHANGED, btv2_pct_to_vol(40));
    open = last()->label;
    assert(turn->count == 1 && turn->data[2] == 40);

    // a turn is newer than a level that still waits
    set_headset(HEADSET_AVRC, 50);
    set_headset(HEADSET_AVRC, 60);
    sends = 0;
    notice(open, AVRC_RSP_CHANGED, btv2_pct_to_vol(80));
    assert(turn->count == 2 && turn->data[2] == 80 && sends == 1 && asks(last()));
    hear(HEADSET_AVRC, g_mid.vol_label, AVRC_RSP_ACCEPT);
    assert(sends == 1 && !g_mid.vol_pending && g_mid.notif_vol == btv2_pct_to_vol(80));
}

// a command of the headset that we accept always reaches the host, whatever level it names
static void test_headset_command(void)
{
    const struct event *turn = NULL, *verdict = NULL;

    for (unsigned waits = 0; waits < 2; ++waits) {
        start(HCI_ROLE_CENTRAL, STARTED);
        on_avrc_ctrl(HEADSET_AVRC, AVRC_OPEN_IND_EVT, AVRC_SUCCESS, headset);
        turn = event(SP1_EVT_AVRC_CT_VOL_LEVEL);
        verdict = event(SP1_EVT_AVRC_CT_STATUS);
        uint8_t open = last()->label;

        notice(open, AVRC_RSP_INTERIM, btv2_pct_to_vol(20));
        set_headset(HEADSET_AVRC, 40);
        hear(HEADSET_AVRC, g_mid.vol_label, AVRC_RSP_ACCEPT);
        assert(g_mid.notif_vol == btv2_pct_to_vol(40) && verdict->count == 1);

        // back to where it stood before our level was answered
        set_headset(HEADSET_AVRC, 65);
        const uint8_t label = g_mid.vol_label;

        const uint8_t running = tag;

        if (waits) set_headset(HEADSET_AVRC, 70);
        set_volume(HEADSET_AVRC, btv2_pct_to_vol(40));
        assert(last()->ctype == AVRC_RSP_ACCEPT && last()->rsp.volume.volume == btv2_pct_to_vol(40));
        assert(turn->count == 1 && turn->data[0] == HEADSET_AVRC && turn->data[2] == 40 && turn->data[3] == 1);
        // the level that waited is dropped and has failed, the one on the air still waits for its own answer
        assert(verdict_of(running) == -1 && (!waits || (tag != running && verdict_of(tag) == 7)));
        assert(verdict->count == 1 + waits && g_mid.vol_pending && g_mid.vol_tag == running);
        sends = 0;
        hear(HEADSET_AVRC, label, AVRC_RSP_ACCEPT);
        assert(g_mid.notif_vol == btv2_pct_to_vol(40) && turn->count == 1 && !g_mid.vol_pending);
        assert(!sends && verdict->count == 2 + waits && verdict_of(running) == 0 && (!waits || verdict_of(tag) == 7));

        // its own notice of that is an echo, and one that it went to ours after all is not
        notice(open, AVRC_RSP_CHANGED, btv2_pct_to_vol(40));
        open = last()->label;
        assert(turn->count == 1);
        notice(open, AVRC_RSP_CHANGED, btv2_pct_to_vol(65));
        assert(turn->count == 2 && turn->data[2] == 65 && !turn->data[3]);

        // the level we just asked for counts as well when it comes as a command
        set_headset(HEADSET_AVRC, 30);
        set_volume(HEADSET_AVRC, btv2_pct_to_vol(30));
        assert(turn->count == 3 && turn->data[2] == 30 && turn->data[3] == 1);
        hear(HEADSET_AVRC, g_mid.vol_label, AVRC_RSP_REJ);
        assert(g_mid.notif_vol == btv2_pct_to_vol(30) && verdict->data[0] == 7 && verdict->data[1] == tag);
    }
}

// the headset reports our level after it commanded another one, before the verdict or behind it
static void test_crossed_notice(void)
{
    static const uint8_t levels[] = { 30, 0 };
    const struct event *turn = NULL;

    for (unsigned how = 0; how < 32; ++how) {
        const uint8_t pct = levels[how & 1], ours = btv2_pct_to_vol(how & 16 ? 88 : 90);
        const uint8_t ctype = how & 2 ? AVRC_RSP_INTERIM : AVRC_RSP_CHANGED;
        const bool queued = how & 4, timeout = how & 8;

        start(HCI_ROLE_CENTRAL, STARTED);
        on_avrc_ctrl(HEADSET_AVRC, AVRC_OPEN_IND_EVT, AVRC_SUCCESS, headset);
        turn = event(SP1_EVT_AVRC_CT_VOL_LEVEL);
        notice(g_mid.notif_label, AVRC_RSP_INTERIM, btv2_pct_to_vol(50));
        set_headset(HEADSET_AVRC, 90);
        const uint8_t label = g_mid.vol_label, first = tag;

        set_volume(HEADSET_AVRC, btv2_pct_to_vol(pct));
        assert(turn->count == 1 && turn->data[2] == pct && turn->data[3] == 1);
        // the host sends that level itself after a while
        if (queued) set_headset(HEADSET_AVRC, pct);
        notice(g_mid.notif_label, ctype, ours);
        notice(g_mid.notif_label, ctype, ours);
        assert(turn->count == 1 && g_mid.notif_vol == btv2_pct_to_vol(pct) && !settles);
        if (timeout) timer_of(&g_mid.vol_timer)->cb(0);
        else hear(HEADSET_AVRC, label, AVRC_RSP_ACCEPT);
        assert(verdict_of(first) == (timeout ? BTV2_VOL_SILENT : 0) && g_mid.vol_pending == queued);
        if (!queued) set_headset(HEADSET_AVRC, pct);
        // while the level of the headset is on the air the notice of ours is still old
        assert(g_mid.vol_pending && last()->cmd.volume.volume == btv2_pct_to_vol(pct));
        notice(g_mid.notif_label, ctype, ours);
        assert(turn->count == 1 && g_mid.vol_pending && verdict_of(tag) == -1);
        hear(HEADSET_AVRC, g_mid.vol_label, AVRC_RSP_ACCEPT);
        assert(verdict_of(tag) == 0 && !g_mid.vol_pending && g_mid.vol_late == SP1_NO_VOLUME);
        // from here on it is a turn
        notice(g_mid.notif_label, ctype, ours);
        assert(turn->count == 2 && turn->data[2] == btv2_vol_to_pct(ours) && !turn->data[3]);
    }

    // ours as a command, another level, and ours after a mere turn all count
    for (unsigned how = 0; how < 3; ++how) {
        start(HCI_ROLE_CENTRAL, STARTED);
        on_avrc_ctrl(HEADSET_AVRC, AVRC_OPEN_IND_EVT, AVRC_SUCCESS, headset);
        turn = event(SP1_EVT_AVRC_CT_VOL_LEVEL);
        notice(g_mid.notif_label, AVRC_RSP_INTERIM, btv2_pct_to_vol(50));
        set_headset(HEADSET_AVRC, 90);
        if (how < 2) set_volume(HEADSET_AVRC, 0);
        else notice(g_mid.notif_label, AVRC_RSP_CHANGED, 0);
        if (how == 0) set_volume(HEADSET_AVRC, btv2_pct_to_vol(90));
        else notice(g_mid.notif_label, AVRC_RSP_CHANGED, btv2_pct_to_vol(how == 1 ? 60 : 90));
        assert(turn->count == 2 && turn->data[2] == (how == 1 ? 60 : 90) && turn->data[3] == !how);
    }

    // nothing of it outlives the channel
    start(HCI_ROLE_CENTRAL, STARTED);
    on_avrc_ctrl(HEADSET_AVRC, AVRC_OPEN_IND_EVT, AVRC_SUCCESS, headset);
    set_headset(HEADSET_AVRC, 90);
    set_volume(HEADSET_AVRC, 0);
    hear(HEADSET_AVRC, g_mid.vol_label, AVRC_RSP_ACCEPT);
    assert(g_mid.vol_late == btv2_pct_to_vol(90));
    on_avrc_ctrl(HEADSET_AVRC, AVRC_OPEN_IND_EVT, AVRC_SUCCESS, headset);
    turn = event(SP1_EVT_AVRC_CT_VOL_LEVEL);
    notice(g_mid.notif_label, AVRC_RSP_INTERIM, btv2_pct_to_vol(50));
    set_headset(HEADSET_AVRC, 40);
    const unsigned before = turn->count;

    notice(g_mid.notif_label, AVRC_RSP_CHANGED, btv2_pct_to_vol(90));
    assert(turn->count == before + 1);
}

// the smallest steps of a command and a turn between two answers get through, each marked as what it is
static void test_command_steps(void)
{
    static const uint8_t steps[][2] = { { 2, 0 }, { 40, 42 }, { 40, 41 }, { 42, 40 }, { 40, 40 } };
    const struct event *turn = NULL;

    for (unsigned i = 0; i < sizeof(steps) / sizeof(steps[0]); ++i) {
        for (unsigned command = 0; command < 2; ++command) {
            start(HCI_ROLE_CENTRAL, STARTED);
            on_avrc_ctrl(HEADSET_AVRC, AVRC_OPEN_IND_EVT, AVRC_SUCCESS, headset);
            turn = event(SP1_EVT_AVRC_CT_VOL_LEVEL);
            const uint8_t open = last()->label;

            notice(open, AVRC_RSP_INTERIM, 100);
            set_headset(HEADSET_AVRC, steps[i][0]);
            hear(HEADSET_AVRC, g_mid.vol_label, AVRC_RSP_ACCEPT);
            if (command) set_volume(HEADSET_AVRC, btv2_pct_to_vol(steps[i][1]));
            else notice(open, AVRC_RSP_CHANGED, btv2_pct_to_vol(steps[i][1]));
            // only a notice can be an echo
            assert(turn->count == (command || steps[i][0] != steps[i][1]));
            assert(!turn->count || (turn->data[2] == steps[i][1] && turn->data[3] == command));
        }
    }
}

// 11 is on the air, 12 waits, then the headset turns: 12 has failed and 11 gets what the radio says
static void test_cancelled_tag(void)
{
    for (unsigned how = 0; how < 6; ++how) {
        const bool command = how & 1;

        start(HCI_ROLE_CENTRAL, STARTED);
        on_avrc_ctrl(HEADSET_AVRC, AVRC_OPEN_IND_EVT, AVRC_SUCCESS, headset);
        const uint8_t open = last()->label;

        notice(open, AVRC_RSP_INTERIM, 100);
        tag = 10;
        set_headset(HEADSET_AVRC, 90);
        const uint8_t label = g_mid.vol_label;

        set_headset(HEADSET_AVRC, 30);
        if (command) set_volume(HEADSET_AVRC, btv2_pct_to_vol(40));
        else notice(open, AVRC_RSP_CHANGED, btv2_pct_to_vol(40));
        assert(settles == 1 && settled[0].tag == 12 && settled[0].status == 7 && g_mid.vol_tag == 11);
        sends = 0;
        if (how < 4) hear(HEADSET_AVRC, label, how < 2 ? AVRC_RSP_ACCEPT : AVRC_RSP_REJ);
        else timer_of(&g_mid.vol_timer)->cb(0);
        assert(settles == 2 && settled[1].tag == 11 && settled[1].status == (how < 2 ? 0 : how < 4 ? BTV2_VOL_REFUSED : BTV2_VOL_SILENT) && !sends);
    }
}

// each verdict names the command it is about
static void test_volume_tags(void)
{
    const struct event *verdict = NULL;

    start(HCI_ROLE_CENTRAL, STARTED);
    on_avrc_ctrl(HEADSET_AVRC, AVRC_OPEN_IND_EVT, AVRC_SUCCESS, headset);
    verdict = event(SP1_EVT_AVRC_CT_STATUS);
    // the same level twice is still two commands
    for (unsigned i = 1; i <= 300; ++i) {
        sends = 0;
        set_headset(HEADSET_AVRC, 30);
        hear(HEADSET_AVRC, last()->label, i & 1 ? AVRC_RSP_ACCEPT : AVRC_RSP_REJ);
        assert(tag && verdict->count == i && verdict->data[0] == (i & 1 ? 0 : 7) && verdict->data[1] == tag);
    }
    // after a wait it is the one that went out last
    set_headset(HEADSET_AVRC, 40);
    const uint8_t first = g_mid.vol_label;

    set_headset(HEADSET_AVRC, 50);
    set_headset(HEADSET_AVRC, 60);
    assert(verdict->count == 301 && verdict->data[0] == 7 && verdict->data[1] == (uint8_t)(tag - 1));
    hear(HEADSET_AVRC, first, AVRC_RSP_ACCEPT);
    assert(verdict->count == 302 && !verdict->data[0] && verdict->data[1] == (uint8_t)(tag - 2));
    hear(HEADSET_AVRC, g_mid.vol_label, AVRC_RSP_ACCEPT);
    assert(verdict->count == 303 && !verdict->data[0] && verdict->data[1] == tag);
    // and one that never goes out is named too
    send_fails = true;
    set_headset(HEADSET_AVRC, 40);
    assert(verdict->count == 304 && verdict->data[0] == 7 && verdict->data[1] == tag);
    send_fails = false;
    set_headset(HEADSET_AVRC + 1, 40);
    assert(verdict->count == 305 && verdict->data[0] == 7 && verdict->data[1] == tag);
}

static void test_garbage(void)
{
    start(HCI_ROLE_CENTRAL, STARTED);
    on_avrc_ctrl(HEADSET_AVRC, AVRC_OPEN_IND_EVT, AVRC_SUCCESS, headset);
    on_avrc_ctrl(PHONE_AVRC, AVRC_OPEN_IND_EVT, AVRC_SUCCESS, phone);
    const struct event *turn = event(SP1_EVT_AVRC_CT_VOL_LEVEL), *moved = event(SP1_EVT_AVRC_TG_VOL_LEVEL);
    const uint8_t label = last()->label;

    // a broken first answer reports nothing and the request stays open
    parse_fails = true;
    notice(label, AVRC_RSP_INTERIM, 40);
    assert(!turn->count && g_mid.notif_pending && g_mid.notif_vol == SP1_NO_VOLUME && sends == 1);
    // a broken change is used up, so the next one is asked for all the same
    notice(label, AVRC_RSP_CHANGED, 40);
    assert(!turn->count && g_mid.notif_vol == SP1_NO_VOLUME && sends == 2 && asks(last()) && g_mid.notif_pending);
    set_volume(HEADSET_AVRC, 40);
    set_volume(PHONE_AVRC, 40);
    assert(sends == 2 && !turn->count && !moved->count && g_mid.phone_told == SP1_NO_VOLUME);
    parse_fails = false;
    // an answer about something else does not count as a level
    heard_rsp = (wiced_bt_avrc_response_t){ .reg_notif = { .pdu = AVRC_PDU_REGISTER_NOTIFICATION, .event_id = AVRC_EVT_TRACK_CHANGE } };
    hear(HEADSET_AVRC, last()->label, AVRC_RSP_INTERIM);
    assert(!turn->count && g_mid.notif_pending);
    // and a good one still gets through
    notice(last()->label, AVRC_RSP_CHANGED, 127);
    assert(turn->count == 1 && turn->data[2] == 100);
}

static void phone_asks(uint8_t label)
{
    heard_cmd = (wiced_bt_avrc_command_t){ .reg_notif = { .pdu = AVRC_PDU_REGISTER_NOTIFICATION, .event_id = AVRC_EVT_VOLUME_CHANGE } };
    hear(PHONE_AVRC, label, AVRC_CMD_NOTIF);
}

static void tell_channel(uint8_t handle, uint8_t gen, uint8_t pct)
{
    host(SP1_CMD_AVRC_TG_VOL_LEVEL, (uint8_t[]){ handle, 0, pct, gen }, 4);
}
// the host only knows the channel from its connect event
static void tell(uint8_t pct) { tell_channel(PHONE_AVRC, event(SP1_EVT_AVRC_TG_CONNECTED)->data[9], pct); }

static bool showed(const struct sent *s, uint8_t label, uint8_t ctype, uint8_t vol)
{
    return s->handle == PHONE_AVRC && s->label == label && s->ctype == ctype && s->rsp.pdu == AVRC_PDU_REGISTER_NOTIFICATION &&
           s->rsp.reg_notif.event_id == AVRC_EVT_VOLUME_CHANGE && s->rsp.reg_notif.param.volume == vol;
}

static void test_phone(void)
{
    start(HCI_ROLE_CENTRAL, STARTED);
    on_avrc_ctrl(PHONE_AVRC, AVRC_OPEN_IND_EVT, AVRC_SUCCESS, phone);
    assert(!sends);
    heard_cmd = (wiced_bt_avrc_command_t){ .get_caps = { .pdu = AVRC_PDU_GET_CAPABILITIES, .capability_id = AVRC_CAP_EVENTS_SUPPORTED } };
    hear(PHONE_AVRC, 1, AVRC_CMD_STATUS);
    assert(sends == 1 && last()->ctype == AVRC_RSP_IMPL_STBL && last()->rsp.get_caps.count == 1 &&
           last()->rsp.get_caps.param.event_id[0] == AVRC_EVT_VOLUME_CHANGE);

    // the level is known before the phone asks
    tell(50);
    assert(sends == 1);
    phone_asks(4);
    assert(sends == 2 && showed(last(), 4, AVRC_RSP_INTERIM, 64));
    tell(50);
    assert(sends == 2 && !event(SP1_EVT_AVRC_TG_STATUS)->count);
    // one change per request, later ones wait for the next and only the last counts
    tell(60);
    assert(sends == 3 && showed(last(), 4, AVRC_RSP_CHANGED, 76) && event(SP1_EVT_AVRC_TG_STATUS)->count == 1);
    assert(event(SP1_EVT_AVRC_TG_STATUS)->data[0] == 0 && event(SP1_EVT_AVRC_TG_STATUS)->data[1] == 60);
    tell(70);
    tell(80);
    assert(sends == 3);
    phone_asks(5);
    assert(sends == 5 && showed(&sent[3], 5, AVRC_RSP_INTERIM, 76) && showed(last(), 5, AVRC_RSP_CHANGED, 102));
    phone_asks(6);
    assert(sends == 6 && showed(last(), 6, AVRC_RSP_INTERIM, 102));

    // its own slider is taken over and not sent back
    set_volume(PHONE_AVRC, 127);
    assert(sends == 7 && last()->ctype == AVRC_RSP_ACCEPT && event(SP1_EVT_AVRC_TG_VOL_LEVEL)->data[2] == 100);
    assert(!event(SP1_EVT_AVRC_CT_VOL_LEVEL)->count);
    tell(100);
    assert(sends == 7);

    on_avrc_ctrl(PHONE_AVRC, AVRC_CLOSE_IND_EVT, 0, phone);
    tell(10);
    assert(sends == 7);
}

static void test_phone_retry(void)
{
    // a change that cannot be built or sent leaves the request open, label included
    for (unsigned how = 0; how < 2; ++how) {
        start(HCI_ROLE_CENTRAL, STARTED);
        on_avrc_ctrl(PHONE_AVRC, AVRC_OPEN_IND_EVT, AVRC_SUCCESS, phone);
        tell(50);
        phone_asks(4);
        assert(sends == 1);
        *(how ? &send_fails : &build_fails) = true;
        tell(60);
        assert(sends == 1 && !event(SP1_EVT_AVRC_TG_STATUS)->count);
        assert(g_mid.phone_notif == PHONE_AVRC && g_mid.phone_notif_label == 4 && g_mid.phone_told == 64);
        send_fails = build_fails = false;
        // even the same level again is enough
        tell(how ? 60 : 70);
        assert(sends == 2 && showed(last(), 4, AVRC_RSP_CHANGED, how ? 76 : 89) && g_mid.phone_notif == SP1_NO_AVRC);
        assert(event(SP1_EVT_AVRC_TG_STATUS)->count == 1 && event(SP1_EVT_AVRC_TG_STATUS)->data[1] == (how ? 60 : 70));
    }

    // the status names the level that went out, not the one that still waits
    phone_asks(5);
    tell(20);
    tell(30);
    assert(event(SP1_EVT_AVRC_TG_STATUS)->count == 2 && event(SP1_EVT_AVRC_TG_STATUS)->data[1] == 20);
    phone_asks(6);
    assert(event(SP1_EVT_AVRC_TG_STATUS)->count == 3 && event(SP1_EVT_AVRC_TG_STATUS)->data[1] == 30);
}

static void test_phone_swap(void)
{
    enum { NEXT = 7 };
    const struct event *took = NULL;

    // another handle, the same one after a close, and the same one without
    for (unsigned how = 0; how < 3; ++how) {
        const uint8_t now = how ? PHONE_AVRC : NEXT;

        start(HCI_ROLE_CENTRAL, STARTED);
        took = event(SP1_EVT_AVRC_TG_STATUS);
        on_avrc_ctrl(PHONE_AVRC, AVRC_OPEN_IND_EVT, AVRC_SUCCESS, phone);
        const uint8_t before = event(SP1_EVT_AVRC_TG_CONNECTED)->data[9];

        tell(90);
        phone_asks(4);
        if (how == 1) on_avrc_ctrl(PHONE_AVRC, AVRC_CLOSE_IND_EVT, 0, phone);
        on_avrc_ctrl(now, AVRC_OPEN_IND_EVT, AVRC_SUCCESS, phone);
        const uint8_t gen = event(SP1_EVT_AVRC_TG_CONNECTED)->data[9];

        assert(before && gen && gen != before);
        sends = 0;
        // the level of the last phone is not told, and one still on its way to that phone neither
        heard_cmd = (wiced_bt_avrc_command_t){ .reg_notif = { .pdu = AVRC_PDU_REGISTER_NOTIFICATION, .event_id = AVRC_EVT_VOLUME_CHANGE } };
        hear(now, 6, AVRC_CMD_NOTIF);
        tell_channel(PHONE_AVRC, before, 90);
        assert(!sends && !took->count && g_mid.phone_vol == SP1_NO_VOLUME);
        assert(timer_of(&g_mid.ask_timer)->ms == SP1_ASK_WAIT_MS && SP1_ASK_WAIT_MS < 1000);
        // the fresh one answers the request, the next one is a change
        host(SP1_CMD_AVRC_TG_VOL_LEVEL, (uint8_t[]){ now, 0, 30, gen }, 4);
        assert(sends == 1 && last()->handle == now && last()->label == 6 && last()->ctype == AVRC_RSP_INTERIM);
        assert(last()->rsp.reg_notif.param.volume == btv2_pct_to_vol(30) && !timer_of(&g_mid.ask_timer)->ms);
        tell_channel(PHONE_AVRC, before, 90);
        host(SP1_CMD_AVRC_TG_VOL_LEVEL, (uint8_t[]){ now, 1, 90, gen }, 4);
        host(SP1_CMD_AVRC_TG_VOL_LEVEL, (uint8_t[]){ now, 0, 90 }, 3);
        assert(sends == 1 && g_mid.phone_notif == now);
        host(SP1_CMD_AVRC_TG_VOL_LEVEL, (uint8_t[]){ now, 0, 35, gen }, 4);
        assert(sends == 2 && last()->ctype == AVRC_RSP_CHANGED && took->count == 1 && took->data[1] == 35);
    }

    // the number of a channel is never zero and never the one before it
    start(HCI_ROLE_CENTRAL, STARTED);
    for (unsigned i = 0, was = 0; i < 600; ++i) {
        on_avrc_ctrl(PHONE_AVRC, AVRC_OPEN_IND_EVT, AVRC_SUCCESS, phone);
        const uint8_t gen = event(SP1_EVT_AVRC_TG_CONNECTED)->data[9];

        assert(gen && gen != was);
        was = gen;
    }

    // a host that says nothing gets the request turned down in time, no level is made up
    start(HCI_ROLE_CENTRAL, STARTED);
    on_avrc_ctrl(PHONE_AVRC, AVRC_OPEN_IND_EVT, AVRC_SUCCESS, phone);
    phone_asks(4);
    timer_of(&g_mid.ask_timer)->cb(0);
    assert(sends == 1 && last()->ctype == AVRC_RSP_REJ && last()->label == 4 && last()->rsp.reg_notif.status == AVRC_STS_INTERNAL_ERR);
    tell(50);
    assert(sends == 1);
    phone_asks(5);
    assert(sends == 2 && showed(last(), 5, AVRC_RSP_INTERIM, 64));
    // the slider of the phone itself is as good as a level of the host
    start(HCI_ROLE_CENTRAL, STARTED);
    on_avrc_ctrl(PHONE_AVRC, AVRC_OPEN_IND_EVT, AVRC_SUCCESS, phone);
    phone_asks(4);
    set_volume(PHONE_AVRC, 32);
    assert(sends == 2 && sent[0].ctype == AVRC_RSP_ACCEPT && showed(last(), 4, AVRC_RSP_INTERIM, 32));
    // a request that is still open goes with its channel
    start(HCI_ROLE_CENTRAL, STARTED);
    on_avrc_ctrl(PHONE_AVRC, AVRC_OPEN_IND_EVT, AVRC_SUCCESS, phone);
    phone_asks(4);
    on_avrc_ctrl(PHONE_AVRC, AVRC_CLOSE_IND_EVT, 0, phone);
    assert(!timer_of(&g_mid.ask_timer)->ms);
    timer_of(&g_mid.ask_timer)->cb(0);
    tell(50);
    assert(!sends);
}

// every command a phone may send, none of them may do anything on this channel
static void ignored(uint8_t handle)
{
    const unsigned was = sends, moved = event(SP1_EVT_AVRC_TG_VOL_LEVEL)->count, turned = event(SP1_EVT_AVRC_CT_VOL_LEVEL)->count;
    const uint8_t notif = g_mid.phone_notif, label = g_mid.phone_notif_label, vol = g_mid.phone_vol, told = g_mid.phone_told;

    set_volume(handle, 99);
    heard_cmd = (wiced_bt_avrc_command_t){ .get_caps = { .pdu = AVRC_PDU_GET_CAPABILITIES, .capability_id = AVRC_CAP_EVENTS_SUPPORTED } };
    hear(handle, 1, AVRC_CMD_STATUS);
    heard_cmd = (wiced_bt_avrc_command_t){ .reg_notif = { .pdu = AVRC_PDU_REGISTER_NOTIFICATION, .event_id = AVRC_EVT_VOLUME_CHANGE } };
    hear(handle, 9, AVRC_CMD_NOTIF);
    assert(sends == was && event(SP1_EVT_AVRC_TG_VOL_LEVEL)->count == moved && event(SP1_EVT_AVRC_CT_VOL_LEVEL)->count == turned);
    assert(g_mid.phone_notif == notif && g_mid.phone_notif_label == label && g_mid.phone_vol == vol && g_mid.phone_told == told);
}

static void test_handles(void)
{
    enum { LISTENS = 9, OTHER = 7 };

    // a channel that only listens is no phone yet
    start(HCI_ROLE_CENTRAL, STARTED);
    host(SP1_CMD_AVRC_TG_CONNECT, (uint8_t[6]){ 0 }, 6);
    assert(g_mid.avrc_snk_handle == LISTENS && !g_mid.avrc_snk_up && channels[AVRC_CONN_ACCEPTOR] == 1);
    host(SP1_CMD_AVRC_CT_CONNECT, headset, 6);
    assert(g_mid.avrc_src_handle == LISTENS && channels[AVRC_CONN_INITIATOR] == 1);
    g_mid.avrc_src_handle = SP1_NO_AVRC;
    ignored(LISTENS);
    on_avrc_ctrl(LISTENS, AVRC_OPEN_IND_EVT, AVRC_NO_RESOURCES, phone);
    ignored(LISTENS);

    // a command that comes after the headset hung up is not from the phone
    on_avrc_ctrl(HEADSET_AVRC, AVRC_OPEN_IND_EVT, AVRC_SUCCESS, headset);
    on_avrc_ctrl(PHONE_AVRC, AVRC_OPEN_IND_EVT, AVRC_SUCCESS, phone);
    tell(50);
    phone_asks(4);
    on_avrc_ctrl(HEADSET_AVRC, AVRC_CLOSE_IND_EVT, 0, headset);
    ignored(HEADSET_AVRC);
    tell(60);
    assert(showed(last(), 4, AVRC_RSP_CHANGED, 76));

    // a second headset channel takes over from the first, a second phone channel too
    on_avrc_ctrl(HEADSET_AVRC, AVRC_OPEN_IND_EVT, AVRC_SUCCESS, headset);
    on_avrc_ctrl(OTHER, AVRC_OPEN_IND_EVT, AVRC_SUCCESS, headset);
    ignored(HEADSET_AVRC);
    on_avrc_ctrl(HEADSET_AVRC, AVRC_CLOSE_IND_EVT, 0, headset);
    assert(g_mid.avrc_src_up && g_mid.avrc_src_handle == OTHER && g_mid.notif_pending);
    on_avrc_ctrl(LISTENS, AVRC_OPEN_IND_EVT, AVRC_SUCCESS, phone);
    ignored(PHONE_AVRC);
    on_avrc_ctrl(PHONE_AVRC, AVRC_CLOSE_IND_EVT, 0, phone);
    assert(g_mid.avrc_snk_up && !event(SP1_EVT_AVRC_TG_DISCONN)->count);

    // the phone channel goes back to listening
    on_avrc_ctrl(LISTENS, AVRC_CLOSE_IND_EVT, 0, phone);
    assert(event(SP1_EVT_AVRC_TG_DISCONN)->count == 1 && g_mid.avrc_snk_handle == LISTENS && !g_mid.avrc_snk_up);
    ignored(LISTENS);
    on_avrc_ctrl(LISTENS, AVRC_OPEN_IND_EVT, AVRC_SUCCESS, phone);
    set_volume(LISTENS, 127);
    assert(event(SP1_EVT_AVRC_TG_VOL_LEVEL)->count == 1);
}

enum { SEP = 6, JOINT = A2D_SBC_IE_CH_MD_JOINT, DUAL = A2D_SBC_IE_CH_MD_DUAL };

// page the headset and let it list one sbc endpoint
static void negotiate(uint8_t ch, uint8_t bp)
{
    wiced_bt_avdt_sep_info_t sep = { .seid = SEP, .media_type = AVDT_MEDIA_AUDIO, .tsep = AVDT_TSEP_SNK };
    wiced_bt_avdt_cfg_t cap = { .num_codec = 1, .codec_info = { 6, 0, A2D_MEDIA_CT_SBC, 0x30 | ch, 0xFF, 2, bp } };

    host(SP1_CMD_SRC_CONNECT, headset, 6);
    avdt(0, headset, AVDT_CONNECT_IND_EVT, (wiced_bt_avdt_ctrl_t){ 0 });
    avdt(0, headset, AVDT_DISCOVER_CFM_EVT, (wiced_bt_avdt_ctrl_t){ .discover_cfm = { .p_sep_info = &sep, .num_seps = 1 } });
    avdt(0, headset, AVDT_GETCAP_CFM_EVT, (wiced_bt_avdt_ctrl_t){ .getcap_cfm.p_cfg = &cap });
}

static void opens(uint8_t err)
{
    avdt(g_mid.src_handle, headset, AVDT_OPEN_CFM_EVT, (wiced_bt_avdt_ctrl_t){ .open_cfm = { .hdr.err_code = err, .lcid = err ? 0 : channel } });
}

static void starts(uint8_t err)
{
    host(SP1_CMD_SRC_START, NULL, 0);
    avdt(g_mid.src_handle, headset, AVDT_START_CFM_EVT, (wiced_bt_avdt_ctrl_t){ .start_cfm.err_code = err });
}

static void close_answer(uint8_t err)
{
    avdt(g_mid.src_handle, headset, AVDT_CLOSE_CFM_EVT, (wiced_bt_avdt_ctrl_t){ .close_cfm.err_code = err });
}
static void closes(void) { close_answer(0); }
static void hangs_up(void) { avdt(0, headset, AVDT_DISCONNECT_IND_EVT, (wiced_bt_avdt_ctrl_t){ 0 }); }
static void mode(uint8_t m) { host(SP1_CMD_SRC_SET_CODEC, &m, 1); }

static bool asked(unsigned count, uint8_t ch, uint8_t bp)
{
    return opened.count == count && opened.seid == SEP && opened.cfg.codec_info[3] == (A2D_SBC_IE_SAMP_FREQ_48 | ch) &&
           opened.cfg.codec_info[6] == bp;
}

// the stream runs, and the encoder and the stats agree on what it is
static bool runs(uint8_t ch, uint8_t bp)
{
    const uint8_t *st = event(SP1_EVT_STATS)->data;

    host(SP1_CMD_GET_STATS, NULL, 0);
    return encoder.ch_mode == ch && encoder.max_bitpool == bp && (st[34] & 3) == (ch == DUAL ? 3 : 1) && st[35] == bp;
}

static unsigned failed(void) { return event(SP1_EVT_AUDIO_FAILED)->count; }
static unsigned lost(void) { return event(SP1_EVT_AUDIO_DISCONN)->count; }
static unsigned up(void) { return event(SP1_EVT_AUDIO_CONNECTED)->count; }

static void start_answer(uint8_t *peer, uint8_t err)
{
    avdt(g_mid.src_handle, peer, AVDT_START_CFM_EVT, (wiced_bt_avdt_ctrl_t){ .start_cfm.err_code = err });
}

static void media(uint16_t n)
{
    BT_HDR *p = calloc(1, sizeof(*p) + n);

    p->len = n;
    on_snk_data(g_mid.active_snk_handle, p, 0, 0);
    on_tx_complete(g_mid.tx_pool);
}

static void ticks(unsigned n)
{
    while (n--) {
        assert(timer_of(&g_mid.snk_timer)->ms == SP1_SNK_TICK_MS);
        timer_of(&g_mid.snk_timer)->cb(0);
    }
}

static void phone_plays(void) { avdt(g_mid.active_snk_handle, phone, AVDT_START_IND_EVT, (wiced_bt_avdt_ctrl_t){ 0 }); }

static void test_codec(void)
{
    // the source endpoint lists both channel modes from the first connect on, auto starts with xq
    start(HCI_ROLE_CENTRAL, STARTED);
    assert(source.cfg.codec_info[3] == (A2D_SBC_IE_SAMP_FREQ_48 | DUAL | JOINT) && source.cfg.codec_info[6] == 51);
    assert(g_mid.src_mode == SP1_SRC_MODE_AUTO && !SP1_SRC_MODE_AUTO);
    negotiate(0x0F, 53);
    assert(asked(1, DUAL, 35));
    opens(0);
    starts(0);
    assert(runs(DUAL, 35) && !hangups && !failed());

    // js51 follows the headset down, xq is all or nothing, auto only takes js51 when xq does not fit
    enum { AUTO = SP1_SRC_MODE_AUTO, JS = SP1_SRC_MODE_FORCE_JS51, XQ = SP1_SRC_MODE_FORCE_XQ };
    static const struct { uint8_t mode, plays, caps, max, ch, bp; } peers[] = {
        { AUTO, 0, 0x0F, 53, DUAL, 35 },  { AUTO, 0, 0x0F, 35, DUAL, 35 }, { AUTO, 0, 0x0F, 34, JOINT, 34 },
        { AUTO, 0, JOINT, 53, JOINT, 51 }, { AUTO, 0, DUAL, 53, DUAL, 35 }, { AUTO, 0, DUAL, 34, 0, 0 },
        { AUTO, 1, 0x0F, 53, JOINT, 28 }, { AUTO, 1, DUAL, 53, 0, 0 }, { AUTO, 1, 0x0F, 27, JOINT, 27 },
        { JS, 0, 0x0F, 53, JOINT, 51 },   { JS, 1, 0x0F, 53, JOINT, 51 },  { JS, 0, DUAL, 53, 0, 0 },
        { XQ, 0, 0x0F, 53, DUAL, 35 },    { XQ, 1, 0x0F, 38, DUAL, 35 },   { XQ, 0, DUAL, 35, DUAL, 35 },
        { XQ, 0, 0x0F, 34, 0, 0 },        { XQ, 0, JOINT, 53, 0, 0 },
    };
    for (unsigned i = 0; i < sizeof(peers) / sizeof(*peers); ++i) {
        start(HCI_ROLE_CENTRAL, STARTED);
        mode(peers[i].mode);
        open_phone();
        if (peers[i].plays) phone_plays();
        negotiate(peers[i].caps, peers[i].max);
        assert(peers[i].bp ? asked(1, peers[i].ch, peers[i].bp) : !opened.count);
        assert(event(SP1_EVT_AUDIO_NO_SERVICE)->count == !peers[i].bp);
    }
    // next to a phone five joint stereo frames fit a 2-dh3 packet, also with the mic of aes-ccm, one bit more does not
    assert(SP1_SBC_DUAL_BP_MAX == 28 && SP1_SBC_XQ_BP == 35);
    assert(5 * (4 + 8 + (8 + 16 * SP1_SBC_DUAL_BP_MAX + 7) / 8) + 13 + 4 == 362);
    assert(362 + 4 <= 367 && 5 * (4 + 8 + (8 + 16 * (SP1_SBC_DUAL_BP_MAX + 1) + 7) / 8) + 13 + 4 > 367);
    // and nine fit a 2-dh5 packet
    assert(9 * (4 + 8 + (8 + 16 * SP1_SBC_DUAL_BP_MAX + 7) / 8) + 13 + 4 + 4 <= 679);
    // four xq frames fit a 2-dh5 packet with room to spare, 13 bytes of headers and 4 of l2cap
    assert(4 * (4 + 8 + 2 * 16 * SP1_SBC_XQ_BP / 8) + 13 + 4 == 625);

    // a mode counts from the next connect on, an unknown one changes nothing
    start(HCI_ROLE_CENTRAL, STARTED);
    mode(JS);
    negotiate(0x0F, 53);
    opens(0);
    starts(0);
    mode(AUTO);
    assert(runs(JOINT, 51) && !closings);
    host(SP1_CMD_SRC_DISCONNECT, NULL, 0);
    closes();
    assert(lost() == 1);
    negotiate(0x0F, 53);
    assert(asked(2, DUAL, 35));
    mode(3);
    assert(g_mid.src_mode == AUTO && event(SP1_EVT_AUDIO_STATUS)->data[0] == 1);

    // without another codec to fall back to, a config or start turned down is a failure
    for (unsigned i = 0; i < 3; ++i) {
        const uint8_t caps = i == 2 ? DUAL : 0x0F;

        start(HCI_ROLE_CENTRAL, STARTED);
        mode(i == 0 ? JS : i == 1 ? XQ : AUTO);
        negotiate(caps, 53);
        opens(AVDT_ERR_UNSUP_CFG);
        assert(opened.count == 1 && failed() == 1 && event(SP1_EVT_AUDIO_FAILED)->data[1] == 4 && !src_negotiating());
        if (i == 2) continue;
        assert(!g_mid.src_xq_fail_valid);
        negotiate(caps, 53);
        opens(0);
        starts(AVDT_ERR_UNSUP_CFG);
        assert(opened.count == 2 && failed() == 2 && event(SP1_EVT_AUDIO_FAILED)->data[1] == 5 && !closings && !lost());
        // the link stays, so the host may ask again
        starts(0);
        assert(g_mid.src_streaming);
    }
}

// the host heard of no end and no failure, the link it holds is the one that runs
static bool kept(void)
{
    const struct event *e = event(SP1_EVT_AUDIO_CONNECTED);

    return !failed() && !lost() && !event(SP1_EVT_AUDIO_NO_SERVICE)->count && !drops && !closings && !g_mid.src_switch &&
           btv2_rd_le16(e->data + 6) == g_mid.src_lcid && g_mid.src_lcid == channel;
}

static void suspended(uint8_t err)
{
    avdt(g_mid.src_handle, headset, AVDT_SUSPEND_CFM_EVT, (wiced_bt_avdt_ctrl_t){ .suspend_cfm.err_code = err });
}
static void changes(uint8_t err)
{
    avdt(g_mid.src_handle, headset, AVDT_RECONFIG_CFM_EVT, (wiced_bt_avdt_ctrl_t){ .reconfig_cfm.hdr.err_code = err });
}
static unsigned stopped(void) { return event(SP1_EVT_AUDIO_STOPPED)->count; }
static unsigned started(void) { return event(SP1_EVT_AUDIO_STARTED)->count; }

static bool wants(unsigned count, uint8_t bp)
{
    return changed.count == count && changed.cfg.codec_info[3] == (A2D_SBC_IE_SAMP_FREQ_48 | JOINT) &&
           changed.cfg.codec_info[6] == bp;
}

static void test_auto_refused(void)
{
    // the config is turned down: joint stereo follows at once, and the host only sees a link that comes up
    for (unsigned plays = 0; plays < 2; ++plays) {
        start(HCI_ROLE_CENTRAL, STARTED);
        open_phone();
        negotiate(0x0F, 53);
        if (plays) phone_plays();
        opens(AVDT_ERR_UNSUP_CFG);
        assert(asked(2, JOINT, plays ? 28 : 51) && src_negotiating() && !failed() && up() == 1 && !closings);
        opens(0);
        starts(0);
        assert(runs(JOINT, plays ? 28 : 51) && kept() && up() == 2 && !changed.count);
    }
    // it is remembered over a reconnect, but not held against another headset
    start(HCI_ROLE_CENTRAL, STARTED);
    negotiate(0x0F, 53);
    opens(AVDT_ERR_UNSUP_CFG);
    opens(0);
    hangs_up();
    negotiate(0x0F, 53);
    assert(asked(3, JOINT, 51) && bda_matches_xq_fail(headset) && !bda_matches_xq_fail(phone));
    // xq on request still tries
    hangs_up();
    mode(SP1_SRC_MODE_FORCE_XQ);
    negotiate(0x0F, 53);
    assert(asked(4, DUAL, 35));

    // joint stereo is turned down as well
    start(HCI_ROLE_CENTRAL, STARTED);
    negotiate(0x0F, 53);
    opens(AVDT_ERR_UNSUP_CFG);
    opens(AVDT_ERR_UNSUP_CFG);
    assert(opened.count == 2 && failed() == 1 && event(SP1_EVT_AUDIO_FAILED)->data[1] == 4 && !lost() && !src_negotiating());

    // the start is turned down: the open stream takes the other codec and starts by itself
    start(HCI_ROLE_CENTRAL, STARTED);
    negotiate(0x0F, 53);
    opens(0);
    starts(AVDT_ERR_UNSUP_CFG);
    assert(wants(1, 51) && !suspends && !closings && opened.count == 1 && !failed() && bda_matches_xq_fail(headset));
    // a start in between waits for that
    host(SP1_CMD_SRC_START, NULL, 0);
    assert(start_calls == 1);
    changes(0);
    assert(start_calls == 2);
    start_answer(headset, 0);
    assert(runs(JOINT, 51) && kept() && up() == 1 && started() == 1);

    // neither codec starts, or the headset takes no other one: the host hears of it once and may ask again
    for (unsigned how = 0; how < 3; ++how) {
        start(HCI_ROLE_CENTRAL, STARTED);
        negotiate(0x0F, 53);
        opens(0);
        if (how == 2) change_rc = AVDT_BUSY;
        starts(AVDT_ERR_UNSUP_CFG);
        if (how < 2) {
            assert(!failed());
            changes(how ? AVDT_ERR_UNSUP_CFG : 0);
            assert(start_calls == 2);
            start_answer(headset, AVDT_ERR_UNSUP_CFG);
        }
        assert(failed() == 1 && event(SP1_EVT_AUDIO_FAILED)->data[1] == 5 && changed.count == 1);
        assert(g_mid.src_lcid && !g_mid.src_switch && !lost() && !closings);
        change_rc = AVDT_SUCCESS;
        starts(0);
        assert(how ? runs(DUAL, 35) : runs(JOINT, 51));
    }
}

static void play_xq(void)
{
    start(HCI_ROLE_CENTRAL, STARTED);
    open_phone();
    negotiate(0x0F, 53);
    opens(0);
    starts(0);
    assert(runs(DUAL, 35) && !closings);
}

// the open stream goes from xq to joint stereo, the host sees a stop and a start on the same link
static void step_down(unsigned count, uint8_t bp)
{
    const unsigned off = stopped(), on = started(), asks = start_calls;

    assert(g_mid.src_switch == SWITCH_SUSPENDING && !encodes && changed.count == count - 1 && stopped() == off);
    suspended(0);
    assert(wants(count, bp) && stopped() == off + 1 && start_calls == asks);
    // the old codec counts until the headset took the new one
    assert(g_mid.src_using_xq && g_mid.src_bp == 35);
    changes(0);
    assert(start_calls == asks + 1 && !g_mid.src_using_xq && g_mid.src_bp == bp && started() == on);
    start_answer(headset, 0);
    assert(encoder.ch_mode == JOINT && encoder.max_bitpool == bp && started() == on + 1 && encodes == 1);
    assert(event(SP1_EVT_AUDIO_STARTED)->data[0] == channel && kept());
}

static void test_auto_phone(void)
{
    // the phone starts: suspend, reconfigure, start, the link and its channel stay
    play_xq();
    phone_plays();
    assert(suspends == 1);
    phone_plays();
    ticks(1);
    media(100);
    assert(suspends == 1);
    step_down(1, 28);
    host(SP1_CMD_GET_STATS, NULL, 0);
    assert(event(SP1_EVT_STATS)->data[34] == (1 | 4) && event(SP1_EVT_STATS)->data[35] == 28);
    assert(!bda_matches_xq_fail(headset) && opened.count == 1 && up() == 2);
    assert(links[0].priority == L2CAP_PRIORITY_HIGH && links[1].priority == L2CAP_PRIORITY_NORMAL);
    assert(links[0].policy == HCI_ENABLE_ROLE_SWITCH && links[1].policy == HCI_ENABLE_ROLE_SWITCH);
    // the end of the phone does not cut the headset off again, the next connect has xq back
    media(100);
    ticks(SP1_SNK_IDLE_TICKS + 1);
    assert(!g_mid.snk_streaming && suspends == 1 && runs(JOINT, 28));
    hangs_up();
    negotiate(0x0F, 53);
    assert(asked(2, DUAL, 35));

    // an idle phone that comes back with a packet counts like a start
    start(HCI_ROLE_CENTRAL, STARTED);
    open_phone();
    phone_plays();
    ticks(SP1_SNK_IDLE_TICKS);
    negotiate(0x0F, 53);
    opens(0);
    starts(0);
    assert(runs(DUAL, 35) && !suspends);
    media(100);
    step_down(1, 28);

    // a phone that plays first leaves nothing to change
    start(HCI_ROLE_CENTRAL, STARTED);
    open_phone();
    phone_plays();
    negotiate(0x0F, 53);
    assert(asked(1, JOINT, 28));
    opens(0);
    starts(0);
    media(100);
    ticks(1);
    assert(runs(JOINT, 28) && kept() && !suspends && !changed.count);

    // while the headset is still being asked, its answer comes first, and an open stream needs no suspend
    for (unsigned at = 0; at < 3; ++at) {
        start(HCI_ROLE_CENTRAL, STARTED);
        open_phone();
        negotiate(0x0F, 53);
        if (at) opens(0);
        if (at == 2) host(SP1_CMD_SRC_START, NULL, 0);
        phone_plays();
        assert(changed.count == (at == 1) && !suspends);
        if (at == 0) opens(0);
        if (at == 2) {
            start_answer(headset, 0);
            assert(suspends == 1);
            step_down(1, 28);
            continue;
        }
        assert(wants(1, 28) && !suspends && !stopped());
        // the start of the host may come before or after the answer
        if (at) host(SP1_CMD_SRC_START, NULL, 0);
        assert(!start_calls);
        changes(0);
        assert(start_calls == at);
        if (!at) host(SP1_CMD_SRC_START, NULL, 0);
        start_answer(headset, 0);
        assert(runs(JOINT, 28) && kept() && start_calls == 1 && started() == 2);
    }

    // js51 gives way to the phone as well
    start(HCI_ROLE_CENTRAL, STARTED);
    open_phone();
    negotiate(JOINT, 53);
    opens(0);
    starts(0);
    assert(runs(JOINT, 51));
    phone_plays();
    suspended(0);
    assert(wants(1, 28));
    changes(0);
    start_answer(headset, 0);
    assert(runs(JOINT, 28) && kept());

    // the other modes, a headset without joint stereo and a stream the headset opened stay as they are
    for (unsigned i = 0; i < 4; ++i) {
        start(HCI_ROLE_CENTRAL, STARTED);
        open_phone();
        mode(i == 0 ? SP1_SRC_MODE_FORCE_XQ : i == 1 ? SP1_SRC_MODE_FORCE_JS51 : SP1_SRC_MODE_AUTO);
        if (i == 3) {
            // what an older stream was like says nothing of this one
            negotiate(JOINT, 53);
            opens(0);
            hangs_up();
            open_headset();
        } else {
            negotiate(i == 2 ? DUAL : 0x0F, 53);
            opens(0);
        }
        starts(0);
        phone_plays();
        media(100);
        ticks(2);
        assert(!closings && !suspends && !changed.count && encodes == 1);
        assert(encoder.ch_mode == (i & 1 ? JOINT : DUAL) && encoder.max_bitpool == (i & 1 ? 51 : 35));
    }
}

// a headset that takes no other codec plays on with xq, and is not asked again on this link
static void test_auto_stays(void)
{
    for (unsigned how = 0; how < 4; ++how) {
        play_xq();
        if (how == 0) suspend_rc = AVDT_BUSY;
        if (how == 2) change_rc = AVDT_BUSY;
        phone_plays();
        if (how == 1) suspended(AVDT_ERR_BAD_STATE);
        if (how > 1) suspended(0);
        if (how == 3) changes(AVDT_ERR_UNSUP_CFG);
        if (how > 1) {
            assert(start_calls == 2 && stopped() == 1 && !encodes);
            start_answer(headset, 0);
        } else {
            assert(start_calls == 1 && !stopped());
        }
        suspend_rc = change_rc = AVDT_SUCCESS;
        assert(runs(DUAL, 35) && kept() && encodes == 1 && !bda_matches_xq_fail(headset));
        assert(timer_of(&g_mid.xq_timer)->ms == SP1_XQ_TICK_MS && links[0].priority == L2CAP_PRIORITY_HIGH);
        media(100);
        ticks(2);
        phone_plays();
        assert(suspends == 1 && changed.count == how / 2);
    }

    // turned down before the host started: its start goes out as it is
    start(HCI_ROLE_CENTRAL, STARTED);
    open_phone();
    negotiate(0x0F, 53);
    opens(0);
    phone_plays();
    host(SP1_CMD_SRC_START, NULL, 0);
    changes(AVDT_ERR_UNSUP_CFG);
    assert(start_calls == 1);
    start_answer(headset, 0);
    assert(runs(DUAL, 35) && kept() && changed.count == 1);

    // the request does not go out at all, the next tick tries again but not for ever
    start(HCI_ROLE_CENTRAL, STARTED);
    open_phone();
    negotiate(0x0F, 53);
    opens(0);
    change_rc = AVDT_BUSY;
    phone_plays();
    for (unsigned i = 0; i < 10; ++i) {
        media(100);
        ticks(1);
    }
    assert(changed.count == SP1_SWITCH_TRIES && !failed());
    starts(0);
    assert(runs(DUAL, 35) && kept());
}

static void test_auto_crossed(void)
{
    // the host stops and starts while the codec changes, the last word counts
    for (unsigned at = 0; at < 2; ++at) {
        for (unsigned again = 0; again < 2; ++again) {
            play_xq();
            phone_plays();
            if (at) suspended(0);
            host(SP1_CMD_SRC_STOP, NULL, 0);
            if (again) host(SP1_CMD_SRC_START, NULL, 0);
            if (!at) suspended(0);
            assert(wants(1, 28) && start_calls == 1);
            changes(0);
            assert(start_calls == 1 + again && suspends == 1 && stopped() == 1);
            if (!again) host(SP1_CMD_SRC_START, NULL, 0);
            start_answer(headset, 0);
            assert(runs(JOINT, 28) && kept());
        }
    }
    // a stop the headset turns down is still a stop for the host
    play_xq();
    phone_plays();
    host(SP1_CMD_SRC_STOP, NULL, 0);
    suspended(AVDT_ERR_BAD_STATE);
    assert(!encodes && stopped() == 1 && !changed.count && !g_mid.src_switch && start_calls == 1);

    // the headset suspends at the same moment, our own answer comes later
    play_xq();
    phone_plays();
    avdt(g_mid.src_handle, headset, AVDT_SUSPEND_IND_EVT, (wiced_bt_avdt_ctrl_t){ 0 });
    assert(wants(1, 28) && stopped() == 1);
    suspended(0);
    assert(changed.count == 1 && stopped() == 1);
    changes(0);
    start_answer(headset, 0);
    assert(runs(JOINT, 28) && kept());

    // an answer nobody waits for changes nothing, nor does that of another peer
    changes(0);
    changes(AVDT_ERR_UNSUP_CFG);
    assert(runs(JOINT, 28) && start_calls == 2);
    play_xq();
    changes(0);
    assert(runs(DUAL, 35));
    phone_plays();
    changes(0);
    assert(g_mid.src_switch == SWITCH_SUSPENDING);
    avdt(g_mid.src_handle, phone, AVDT_SUSPEND_CFM_EVT, (wiced_bt_avdt_ctrl_t){ 0 });
    assert(!changed.count);
    suspended(0);
    avdt(g_mid.src_handle, phone, AVDT_RECONFIG_CFM_EVT, (wiced_bt_avdt_ctrl_t){ 0 });
    assert(g_mid.src_switch == SWITCH_ASKED && g_mid.src_using_xq);

    // the phone stops halfway: the change still ends
    play_xq();
    phone_plays();
    suspended(0);
    avdt(g_mid.active_snk_handle, phone, AVDT_SUSPEND_IND_EVT, (wiced_bt_avdt_ctrl_t){ 0 });
    changes(0);
    start_answer(headset, 0);
    assert(runs(JOINT, 28) && kept());
}

// whatever goes wrong on the way, the host is told that its link is gone exactly once
static void test_auto_breaks(void)
{
    for (unsigned at = 0; at < 2; ++at) {
        for (unsigned how = 0; how < 4; ++how) {
            play_xq();
            phone_plays();
            if (at) suspended(0);
            if (how == 0) {
                hangs_up();
            } else if (how == 1) {
                avdt(g_mid.src_handle, headset, AVDT_CLOSE_IND_EVT, (wiced_bt_avdt_ctrl_t){ 0 });
            } else {
                host(SP1_CMD_SRC_DISCONNECT, NULL, 0);
                assert(closings == 1 && !g_mid.src_switch);
                if (at) changes(0);
                else suspended(0);
                assert(changed.count == at && start_calls == 1);
                if (how == 2) closes();
                else hangs_up();
            }
            assert(lost() == 1 && event(SP1_EVT_AUDIO_DISCONN)->data[0] == HEADSET_LINK && !failed());
            assert(!g_mid.src_lcid && !g_mid.src_switch && !g_mid.src_resume && !src_negotiating() && !encodes);
            // late answers wake nothing
            const unsigned was = changed.count;

            changes(0);
            suspended(0);
            assert(lost() == 1 && changed.count == was && start_calls == 1 && !encodes);
            // and it can come back
            negotiate(0x0F, 53);
            assert(asked(2, JOINT, 28));
        }
    }
}

static void xq_ticks(unsigned n, uint16_t depth)
{
    queued = depth;
    while (n--) {
        assert(timer_of(&g_mid.xq_timer)->ms == SP1_XQ_TICK_MS);
        timer_of(&g_mid.xq_timer)->cb(0);
    }
}

static void complete_switch(unsigned count, uint8_t ch, uint8_t bp)
{
    const unsigned off = stopped(), on = started(), asks = start_calls;

    assert(g_mid.src_switch == SWITCH_SUSPENDING && !encodes && changed.count == count - 1 && stopped() == off);
    suspended(0);
    assert(changed.count == count && changed.cfg.codec_info[3] == (A2D_SBC_IE_SAMP_FREQ_48 | ch) &&
           changed.cfg.codec_info[6] == bp && stopped() == off + 1 && start_calls == asks);
    changes(0);
    assert(start_calls == asks + 1 && g_mid.src_using_xq == (ch == DUAL) && g_mid.src_bp == bp && started() == on);
    start_answer(headset, 0);
    assert(encoder.ch_mode == ch && encoder.max_bitpool == bp && started() == on + 1 && encodes == 1);
    assert(event(SP1_EVT_AUDIO_STARTED)->data[0] == channel && kept());
}

static void test_auto_backlog(void)
{
    _Static_assert(SP1_ADAPT_DOWN_HITS >= 3U, "step-down needs >= 3 hits");
    _Static_assert(SP1_ADAPT_UP_TICKS * SP1_XQ_TICK_MS >= 45000U &&
                   SP1_ADAPT_UP_TICKS * SP1_XQ_TICK_MS <= 60000U,
                   "step-up hysteresis must stay in 45-60 s");
    // 1-2 congested ticks inside the 4 s window never step down, even repeated with clean gaps
    play_xq();
    xq_ticks(200, 0);
    xq_ticks(200, SP1_XQ_BACKLOG - 1);
    for (unsigned i = 0; i < 40; ++i) {
        xq_ticks(SP1_ADAPT_DOWN_HITS - 1, 14);
        xq_ticks(8, 0);
    }
    assert(!suspends && runs(DUAL, 35));

    // non-consecutive 3 hits inside 4 s (8 ticks) steps xq -> js51, then js51 -> js35, never below js35
    xq_ticks(1, SP1_XQ_BACKLOG);
    xq_ticks(2, 0);
    xq_ticks(1, SP1_XQ_BACKLOG);
    xq_ticks(2, 0);
    assert(!suspends && runs(DUAL, 35));
    xq_ticks(1, SP1_XQ_BACKLOG);
    assert(suspends == 1 && !timer_of(&g_mid.xq_timer)->ms);
    complete_switch(1, JOINT, 51);
    assert(runs(JOINT, 51));

    // counters reset on new rung: 2 congested ticks do not step down yet, 3rd steps js51 -> js35
    xq_ticks(2, SP1_XQ_BACKLOG);
    assert(suspends == 1 && runs(JOINT, 51));
    xq_ticks(1, SP1_XQ_BACKLOG);
    assert(suspends == 2 && !timer_of(&g_mid.xq_timer)->ms);
    complete_switch(2, JOINT, 35);
    assert(runs(JOINT, 35));
    // js35 is the 1-way floor: further congestion never steps below js35, stats queue flags still track
    const uint8_t *st = event(SP1_EVT_STATS)->data;
    const unsigned told = event(SP1_EVT_STATS)->count;
    static const uint16_t depth[] = { 0, 3, 4, 5, 6, 4, 8, 300, 0 };
    static const uint8_t bits[] = { 0, 0, 0x10, 0x10, 0x50, 0x50, 0x70, 0x70, 0x40 };

    for (unsigned i = 0; i < sizeof(bits); ++i) {
        xq_ticks(20, depth[i]);
        assert(event(SP1_EVT_STATS)->count == told + i);
        host(SP1_CMD_GET_STATS, NULL, 0);
        assert(st[34] == (1 | bits[i]) && st[35] == 35 && suspends == 2);
    }
    assert(!bda_matches_xq_fail(headset));

    // step-up hysteresis: < 50 s spotless never steps up, 50 s steps js35 -> js51, then another 50 s -> xq
    // intermittent single congested tick or moderate queue resets spotless without bouncing
    xq_ticks(1, SP1_SRC_Q_LOW);
    assert(suspends == 2 && !g_mid.src_good_ticks);
    xq_ticks(SP1_ADAPT_UP_TICKS - 1, 0);
    assert(suspends == 2 && runs(JOINT, 35));
    xq_ticks(1, SP1_XQ_BACKLOG);
    assert(suspends == 2 && !g_mid.src_good_ticks);
    // weak rssi blocks step-up even with empty queue
    rssi_auto = true;
    rssi_val = SP1_RSSI_GOOD - 1;
    xq_ticks(SP1_ADAPT_UP_TICKS + 20, 0);
    assert(suspends == 2 && runs(JOINT, 35) && !g_mid.src_good_ticks);
    // healthy rssi + 50 s spotless steps js35 -> js51
    rssi_val = SP1_RSSI_GOOD;
    xq_ticks(SP1_ADAPT_UP_TICKS - 1, 0);
    assert(suspends == 2 && runs(JOINT, 35));
    xq_ticks(1, 0);
    assert(suspends == 3);
    complete_switch(3, JOINT, 51);
    assert(runs(JOINT, 51));
    // another 50 s spotless steps js51 -> xq, never above xq
    xq_ticks(SP1_ADAPT_UP_TICKS - 1, 0);
    assert(suspends == 3 && runs(JOINT, 51));
    xq_ticks(1, 0);
    assert(suspends == 4);
    complete_switch(4, DUAL, 35);
    assert(runs(DUAL, 35));
    xq_ticks(SP1_ADAPT_UP_TICKS * 2, 0);
    assert(suspends == 4 && runs(DUAL, 35));

    // severe rssi drop alone also triggers 3-of-8 step-down
    rssi_val = SP1_RSSI_BAD;
    xq_ticks(SP1_ADAPT_DOWN_HITS - 1, 0);
    assert(suspends == 4 && runs(DUAL, 35));
    xq_ticks(1, 0);
    assert(suspends == 5);
    complete_switch(5, JOINT, 51);
    rssi_auto = false;
    rssi_val = 0;

    // headset disconnect/reconnect resets rung and counters back to xq
    xq_ticks(SP1_ADAPT_DOWN_HITS, SP1_XQ_BACKLOG);
    complete_switch(6, JOINT, 35);
    xq_ticks(2, SP1_XQ_BACKLOG);
    hangs_up();
    assert(!g_mid.src_cong_win && !g_mid.src_good_ticks && !g_mid.src_rssi);
    negotiate(0x0F, 53);
    opens(0);
    starts(0);
    assert(runs(DUAL, 35) && !g_mid.src_cong_win && !g_mid.src_good_ticks);

    // a pause resets the congestion window
    xq_ticks(SP1_ADAPT_DOWN_HITS - 1, 14);
    avdt(g_mid.src_handle, headset, AVDT_SUSPEND_IND_EVT, (wiced_bt_avdt_ctrl_t){ 0 });
    assert(!timer_of(&g_mid.xq_timer)->ms && !g_mid.src_cong_win);
    starts(0);
    xq_ticks(SP1_ADAPT_DOWN_HITS - 1, 14);
    assert(suspends == 6 && runs(DUAL, 35));

    // a peer that refused xq recovers js35 -> js51 but never tries xq again
    start(HCI_ROLE_CENTRAL, STARTED);
    negotiate(0x0F, 53);
    opens(AVDT_ERR_UNSUP_CFG);
    opens(0);
    starts(0);
    assert(runs(JOINT, 51) && bda_matches_xq_fail(headset));
    xq_ticks(SP1_ADAPT_DOWN_HITS, SP1_XQ_BACKLOG);
    complete_switch(1, JOINT, 35);
    xq_ticks(SP1_ADAPT_UP_TICKS, 0);
    complete_switch(2, JOINT, 51);
    xq_ticks(SP1_ADAPT_UP_TICKS * 2, 0);
    assert(suspends == 2 && runs(JOINT, 51));

    // 2-way bt locks js28 from any rung (xq, js51, js35) and stays locked while phone streams
    for (unsigned rung = 0; rung < 3; ++rung) {
        play_xq();
        for (unsigned s = 0; s < rung; ++s) {
            xq_ticks(SP1_ADAPT_DOWN_HITS, SP1_XQ_BACKLOG);
            complete_switch(s + 1, JOINT, s == 0 ? 51 : 35);
        }
        phone_plays();
        complete_switch(rung + 1, JOINT, 28);
        assert(runs(JOINT, 28));
        xq_ticks(SP1_ADAPT_UP_TICKS * 2, 0);
        xq_ticks(50, SP1_XQ_BACKLOG);
        assert(suspends == rung + 1 && runs(JOINT, 28));
    }

    // manual xq and js51 overrides stay locked regardless of congestion or spotless time
    for (unsigned m = 0; m < 2; ++m) {
        const uint8_t pref = m ? SP1_SRC_MODE_FORCE_JS51 : SP1_SRC_MODE_FORCE_XQ;

        start(HCI_ROLE_CENTRAL, STARTED);
        mode(pref);
        negotiate(0x0F, 53);
        opens(0);
        starts(0);
        rssi_auto = true;
        rssi_val = SP1_RSSI_BAD;
        xq_ticks(100, 14);
        rssi_val = 0;
        xq_ticks(SP1_ADAPT_UP_TICKS * 2, 0);
        assert(!suspends && runs(m ? JOINT : DUAL, m ? 51 : 35));
    }
    // switching from auto to manual mid-stream also locks the active codec
    play_xq();
    mode(SP1_SRC_MODE_FORCE_JS51);
    xq_ticks(50, 14);
    assert(!suspends && runs(DUAL, 35));
}

static void test_close_fails(void)
{
    // the host is done with the link either way, so one that does not close loses its connection
    for (unsigned late = 0; late < 2; ++late) {
        start(HCI_ROLE_CENTRAL, STARTED);
        negotiate(JOINT, 53);
        opens(0);
        starts(0);
        close_rc = late ? AVDT_SUCCESS : AVDT_BUSY;
        host(SP1_CMD_SRC_DISCONNECT, NULL, 0);
        if (late) {
            assert(!drops);
            close_answer(AVDT_ERR_BAD_STATE);
        }
        assert(drops == 1 && dropped == headset[0] && !lost() && g_mid.src_lcid == HEADSET_LINK && g_mid.src_streaming);
        hangs_up();
        assert(lost() == 1 && !g_mid.src_lcid && !g_mid.src_streaming);
        close_rc = AVDT_SUCCESS;
        negotiate(JOINT, 53);
        assert(opened.count == 2);
    }

    // the same for the phone
    for (unsigned late = 0; late < 2; ++late) {
        start(HCI_ROLE_CENTRAL, STARTED);
        open_phone();
        const uint8_t h = g_mid.active_snk_handle;

        close_rc = late ? AVDT_SUCCESS : AVDT_BUSY;
        host(SP1_CMD_SNK_DISCONNECT, NULL, 0);
        if (late) avdt(h, phone, AVDT_CLOSE_CFM_EVT, (wiced_bt_avdt_ctrl_t){ .close_cfm.err_code = AVDT_ERR_BAD_STATE });
        assert(drops == 1 && dropped == phone[0] && !lost() && g_mid.active_snk_handle == h);
        avdt(h, phone, AVDT_CLOSE_IND_EVT, (wiced_bt_avdt_ctrl_t){ 0 });
        assert(lost() == 1 && !g_mid.active_snk_handle);
    }

    // a page the host gave up on opens all the same and will not close
    start(HCI_ROLE_CENTRAL, STARTED);
    negotiate(JOINT, 53);
    host(SP1_CMD_SRC_DISCONNECT, NULL, 0);
    close_rc = AVDT_BUSY;
    opens(0);
    assert(closings == 1 && drops == 2 && !up() && !g_mid.src_lcid);
}

static void test_late_answers(void)
{
    // the close of a link that went away is answered on the next one
    start(HCI_ROLE_CENTRAL, STARTED);
    negotiate(JOINT, 53);
    opens(0);
    host(SP1_CMD_SRC_DISCONNECT, NULL, 0);
    hangs_up();
    assert(lost() == 1);
    channel = HEADSET_LINK + 1;
    negotiate(JOINT, 53);
    opens(0);
    starts(0);
    closes();
    assert(lost() == 1 && g_mid.src_lcid == channel && g_mid.src_streaming && opened.count == 2);
    // its own close counts
    host(SP1_CMD_SRC_DISCONNECT, NULL, 0);
    closes();
    assert(lost() == 2 && event(SP1_EVT_AUDIO_DISCONN)->data[0] == channel && !g_mid.src_lcid);

    // a start of the old link neither rejects nor starts the new one
    for (unsigned err = 0; err < 2; ++err) {
        start(HCI_ROLE_CENTRAL, STARTED);
        negotiate(JOINT, 53);
        opens(0);
        host(SP1_CMD_SRC_START, NULL, 0);
        hangs_up();
        negotiate(JOINT, 53);
        opens(0);
        avdt(g_mid.src_handle, headset, AVDT_START_CFM_EVT, (wiced_bt_avdt_ctrl_t){ .start_cfm.err_code = err ? AVDT_ERR_UNSUP_CFG : 0 });
        assert(!g_mid.src_streaming && !closings && !failed() && !event(SP1_EVT_AUDIO_STARTED)->count);
        starts(0);
        assert(runs(JOINT, 51));
    }

    // a stop does not swallow the start right behind it
    host(SP1_CMD_SRC_STOP, NULL, 0);
    host(SP1_CMD_SRC_START, NULL, 0);
    avdt(g_mid.src_handle, headset, AVDT_SUSPEND_CFM_EVT, (wiced_bt_avdt_ctrl_t){ 0 });
    avdt(g_mid.src_handle, headset, AVDT_START_CFM_EVT, (wiced_bt_avdt_ctrl_t){ 0 });
    assert(g_mid.src_streaming);
}

static void fire_src(void)
{
    struct timer *t = timer_of(&g_mid.src_timer);

    // later than the stack takes to give up on a command
    assert(t->ms > SP1_SIG_SECONDS * 1000);
    t->ms = 0;
    t->cb(0);
}

// js51 streams in a second connection while the first one still owes the answer to its start
static void restart_owed(void)
{
    start(HCI_ROLE_CENTRAL, STARTED);
    negotiate(JOINT, 53);
    opens(0);
    host(SP1_CMD_SRC_START, NULL, 0);
    hangs_up();
    channel = HEADSET_LINK + 1;
    negotiate(JOINT, 53);
    opens(0);
    host(SP1_CMD_SRC_START, NULL, 0);
    host(SP1_CMD_SRC_START, NULL, 0);
    assert(start_calls == 1 && !g_mid.src_streaming);
}

static void test_owed_start(void)
{
    const struct event *on = NULL;

    // the old answer comes after the new request, whatever it says the new one gets its own
    for (unsigned err = 0; err < 2; ++err) {
        restart_owed();
        on = event(SP1_EVT_AUDIO_STARTED);
        start_answer(headset, err ? AVDT_ERR_UNSUP_CFG : 0);
        assert(start_calls == 2 && !g_mid.src_streaming && !on->count && !failed() && !closings && !timer_of(&g_mid.src_timer)->ms);
        start_answer(headset, 0);
        assert(on->count == 1 && on->data[0] == HEADSET_LINK + 1 && runs(JOINT, 51));
    }
    // it never comes: the request goes out all the same
    restart_owed();
    fire_src();
    assert(start_calls == 2);
    start_answer(headset, 0);
    assert(runs(JOINT, 51));
    // the stack turns the late request down
    restart_owed();
    start_rc = AVDT_BUSY;
    start_answer(headset, 0);
    assert(failed() == 1 && event(SP1_EVT_AUDIO_FAILED)->data[1] == 5 && !g_mid.src_starting);
    // the host takes it back, or the second link goes as well
    for (unsigned how = 0; how < 3; ++how) {
        restart_owed();
        if (how == 0) host(SP1_CMD_SRC_STOP, NULL, 0);
        else if (how == 1) host(SP1_CMD_SRC_DISCONNECT, NULL, 0);
        else hangs_up();
        start_answer(headset, 0);
        assert(start_calls == 1 && !g_mid.src_streaming && !g_mid.src_starting && !event(SP1_EVT_AUDIO_STARTED)->count);
    }
    // a disconnect right after the start, then the connection ends without a word about either
    start(HCI_ROLE_CENTRAL, STARTED);
    negotiate(JOINT, 53);
    opens(0);
    host(SP1_CMD_SRC_START, NULL, 0);
    host(SP1_CMD_SRC_DISCONNECT, NULL, 0);
    hangs_up();
    assert(g_mid.src_start_owed && g_mid.src_close_owed && lost() == 1);
    negotiate(JOINT, 53);
    opens(0);
    host(SP1_CMD_SRC_START, NULL, 0);
    start_answer(headset, 0);
    assert(start_calls == 2 && !g_mid.src_streaming);
    closes();
    start_answer(headset, 0);
    assert(g_mid.src_streaming && lost() == 1);
    // an answered close says nothing of the start before it, that may still come under the next stream
    for (unsigned how = 0; how < 4; ++how) {
        start(HCI_ROLE_CENTRAL, STARTED);
        negotiate(JOINT, 53);
        opens(0);
        host(SP1_CMD_SRC_START, NULL, 0);
        host(SP1_CMD_SRC_DISCONNECT, NULL, 0);
        closes();
        assert(lost() == 1 && g_mid.src_start_owed && !g_mid.src_close_owed && !g_mid.src_starting);
        channel = HEADSET_LINK + 1;
        negotiate(JOINT, 53);
        opens(0);
        host(SP1_CMD_SRC_START, NULL, 0);
        assert(start_calls == 1);
        // the old one took it, refused it, names nobody, or never says so
        if (how == 3) fire_src();
        else start_answer(how == 2 ? NULL : headset, how == 1 ? AVDT_ERR_UNSUP_CFG : 0);
        assert(start_calls == 2 && !g_mid.src_streaming && g_mid.src_starting == START_ASKED && !g_mid.src_start_owed);
        assert(!failed() && closings == 1 && opened.count == 2 && !event(SP1_EVT_AUDIO_STARTED)->count);
        start_answer(headset, 0);
        assert(runs(JOINT, 51) && event(SP1_EVT_AUDIO_STARTED)->data[0] == channel);
    }
    // a close that failed leaves the stream and its start as they were
    start(HCI_ROLE_CENTRAL, STARTED);
    negotiate(JOINT, 53);
    opens(0);
    host(SP1_CMD_SRC_START, NULL, 0);
    host(SP1_CMD_SRC_DISCONNECT, NULL, 0);
    close_answer(AVDT_ERR_BAD_STATE);
    assert(!g_mid.src_start_owed && g_mid.src_starting == START_DROPPED && drops == 1);
    // another headset does not answer for this one, a missing address may
    start(HCI_ROLE_CENTRAL, STARTED);
    negotiate(JOINT, 53);
    opens(0);
    host(SP1_CMD_SRC_START, NULL, 0);
    start_answer(phone, AVDT_ERR_UNSUP_CFG);
    assert(!g_mid.src_streaming && !failed() && !closings);
    start_answer(NULL, 0);
    assert(g_mid.src_streaming);
}

// a close of the first connection is still open, the second one streams
static void reopen_owed(void)
{
    start(HCI_ROLE_CENTRAL, STARTED);
    negotiate(JOINT, 53);
    opens(0);
    host(SP1_CMD_SRC_DISCONNECT, NULL, 0);
    hangs_up();
    assert(closings == 1 && lost() == 1 && !drops);
    channel = HEADSET_LINK + 1;
    negotiate(JOINT, 53);
    opens(0);
}

static void test_owed_close(void)
{
    // the host leaves the second one before the old answer: that goes by the peer and not by the handle
    for (unsigned err = 0; err < 2; ++err) {
        reopen_owed();
        starts(0);
        host(SP1_CMD_SRC_DISCONNECT, NULL, 0);
        assert(closings == 1 && drops == 1 && dropped == headset[0]);
        close_answer(err ? AVDT_ERR_BAD_STATE : 0);
        assert(lost() == 1 && drops == 1 && g_mid.src_lcid == channel && g_mid.src_streaming);
        hangs_up();
        assert(lost() == 2 && event(SP1_EVT_AUDIO_DISCONN)->data[0] == channel && !g_mid.src_lcid);
        assert(!g_mid.src_close_owed && !timer_of(&g_mid.src_timer)->ms);
    }
    // a peer that closes first leaves our close open
    start(HCI_ROLE_CENTRAL, STARTED);
    negotiate(JOINT, 53);
    opens(0);
    host(SP1_CMD_SRC_DISCONNECT, NULL, 0);
    avdt(g_mid.src_handle, headset, AVDT_CLOSE_IND_EVT, (wiced_bt_avdt_ctrl_t){ 0 });
    assert(lost() == 1);
    negotiate(JOINT, 53);
    opens(0);
    closes();
    assert(lost() == 1 && g_mid.src_lcid == channel);
    // a page the host gave up on, its close is answered under the next stream
    start(HCI_ROLE_CENTRAL, STARTED);
    negotiate(JOINT, 53);
    host(SP1_CMD_SRC_DISCONNECT, NULL, 0);
    opens(0);
    assert(closings == 1 && !up());
    negotiate(JOINT, 53);
    opens(0);
    closes();
    assert(up() == 1 && !lost() && g_mid.src_lcid == channel);
    // the close of another headset closes nothing here
    avdt(g_mid.src_handle, phone, AVDT_CLOSE_CFM_EVT, (wiced_bt_avdt_ctrl_t){ 0 });
    assert(!lost() && g_mid.src_lcid == channel);
}

static void test_start_fails(void)
{
    start(HCI_ROLE_CENTRAL, STARTED);
    negotiate(JOINT, 53);
    opens(0);
    start_rc = AVDT_BUSY;
    host(SP1_CMD_SRC_START, NULL, 0);
    assert(failed() == 1 && event(SP1_EVT_AUDIO_FAILED)->data[0] == AVDT_BUSY && event(SP1_EVT_AUDIO_FAILED)->data[1] == 5);
    assert(!lost() && !closings && g_mid.src_lcid == HEADSET_LINK && !g_mid.src_starting);
    start_rc = AVDT_SUCCESS;
    starts(0);
    assert(runs(JOINT, 51) && failed() == 1);
}

// a phone that leaves its stream open without a packet must not take airtime from the headset
static void test_idle_phone(void)
{
    const struct event *on = NULL, *off = NULL;

    start(HCI_ROLE_CENTRAL, STARTED);
    open_phone();
    open_headset();
    open_to_phone();
    host(SP1_CMD_SRC_START, NULL, 0);
    avdt(g_mid.src_handle, headset, AVDT_START_CFM_EVT, (wiced_bt_avdt_ctrl_t){ 0 });
    const uint8_t h = g_mid.active_snk_handle;

    assert(sniffs() && !timer_of(&g_mid.snk_timer)->ms && pageable == BTM_CONNECTABLE);
    avdt(h, phone, AVDT_START_IND_EVT, (wiced_bt_avdt_ctrl_t){ 0 });
    on = event(SP1_EVT_AUDIO_STARTED);
    off = event(SP1_EVT_AUDIO_STOPPED);
    assert(awake() && on->count == 2 && on->data[0] == h && !off->count && pageable == BTM_NON_CONNECTABLE);
    // packets keep it up, gaps below the limit too
    for (unsigned i = 0; i < 20; ++i) {
        media(i & 1 ? 100 : BTV2_MAX_PAYLOAD + 1);
        ticks(SP1_SNK_IDLE_TICKS);
        assert(awake() && g_mid.snk_streaming && !off->count);
    }
    // the first of these ticks still saw the last packet
    ticks(1);
    assert(sniffs() && off->count == 1 && off->data[0] == h && !g_mid.snk_streaming && pageable == BTM_CONNECTABLE);
    assert(!timer_of(&g_mid.snk_timer)->ms && links[0].priority == L2CAP_PRIORITY_HIGH && links[0].policy == HCI_ENABLE_ROLE_SWITCH);
    // the next packet brings it back once, and is the first of a new run
    media(100);
    assert(awake() && on->count == 3 && on->data[0] == h && on->data[2] == BTV2_CODEC_SBC && pageable == BTM_NON_CONNECTABLE);
    assert(event(SP1_EVT_AUDIO_DATA)->data[BTV2_OFF_FLAGS] & BTV2_FLAG_START);
    media(100);
    assert(on->count == 3 && !(event(SP1_EVT_AUDIO_DATA)->data[BTV2_OFF_FLAGS] & BTV2_FLAG_START));

    // a straggler behind a suspend changes nothing, whether the stream was idle before or not
    for (unsigned idle = 0; idle < 2; ++idle) {
        avdt(h, phone, AVDT_START_IND_EVT, (wiced_bt_avdt_ctrl_t){ 0 });
        if (idle) ticks(SP1_SNK_IDLE_TICKS);
        assert(idle ? sniffs() : awake());
        avdt(h, phone, AVDT_SUSPEND_IND_EVT, (wiced_bt_avdt_ctrl_t){ 0 });
        const unsigned was = on->count;

        media(100);
        assert(sniffs() && on->count == was && !g_mid.snk_streaming && !timer_of(&g_mid.snk_timer)->ms);
    }
    // nor does one phone wake the stream of the next
    avdt(h, phone, AVDT_START_IND_EVT, (wiced_bt_avdt_ctrl_t){ 0 });
    ticks(SP1_SNK_IDLE_TICKS);
    avdt(0, phone, AVDT_DISCONNECT_IND_EVT, (wiced_bt_avdt_ctrl_t){ 0 });
    open_phone();
    assert(!g_mid.snk_idle && sniffs());

    // while the role is still open the switch bit stays, afterwards the stream decides
    for (unsigned plays = 0; plays < 2; ++plays) {
        start(HCI_ROLE_PERIPHERAL, STARTED);
        open_phone();
        avdt(g_mid.active_snk_handle, phone, AVDT_START_IND_EVT, (wiced_bt_avdt_ctrl_t){ 0 });
        if (!plays) ticks(SP1_SNK_IDLE_TICKS);
        assert(links[1].policy == HCI_ENABLE_ROLE_SWITCH);
        fire_role(SP1_ROLE_SETTLE_MS);
        answer(1, 0x21);
        fire_role(SP1_ROLE_AGAIN_MS);
        assert(plays ? awake() : sniffs());
    }
}

static void gatt(wiced_bt_gatt_evt_t ev, wiced_bt_gatt_event_data_t d) { (void)on_gatt_evt(ev, &d); }

static void ble_up(bool up)
{
    gatt(GATT_CONNECTION_STATUS_EVT, (wiced_bt_gatt_event_data_t){ .connection_status = { .conn_id = 7, .connected = up, .reason = up ? 0 : 0x13, .transport = BT_TRANSPORT_LE } });
}

static void fire_ble(uint32_t ms)
{
    struct timer *t = timer_of(&g_mid.ble_write_timer);

    assert(t->ms == ms);
    t->ms = 0;
    t->cb(0);
}

static void asks_ble(void) { host(SP1_CMD_BLE_CONNECT, (uint8_t[7]){ 0xA0, 0, 0, 0, 0, 0, 1 }, 7); }
static void connects_ble(void)
{
    asks_ble();
    fire_ble(SP1_BLE_SETTLE_MS);
}

static void ends_ble(uint16_t reason)
{
    gatt(GATT_CONNECTION_STATUS_EVT, (wiced_bt_gatt_event_data_t){ .connection_status = { .bd_addr = (uint8_t[6]){ 0xA0 }, .reason = reason, .transport = BT_TRANSPORT_LE } });
}

static void heard(uint8_t op, uint8_t status, uint16_t handle, uint8_t *data, uint16_t n)
{
    gatt(GATT_OPERATION_CPLT_EVT, (wiced_bt_gatt_event_data_t){ .operation_complete = { .conn_id = 7, .op = op, .status = status,
         .response_data.att_value = { .handle = handle, .len = n, .p_data = data } } });
}

static void finds_char(uint16_t value, uint16_t id)
{
    wiced_bt_gatt_event_data_t d = { .discovery_result = { .conn_id = 7, .discovery_type = GATT_DISCOVER_CHARACTERISTICS } };
    wiced_bt_gatt_char_declaration_t *ch = &d.discovery_result.discovery_data.characteristic_declaration;

    *ch = (wiced_bt_gatt_char_declaration_t){ .characteristic_properties = 0x10, .handle = (uint16_t)(value - 1), .val_handle = value };
    ch->char_uuid.len = id ? LEN_UUID_128 : LEN_UUID_16;
    if (id) {
        memcpy(ch->char_uuid.uu.uuid128, (const uint8_t[]){ 0xA4, 0xD0, 0x87, 0xA7, 0xB4, 0xD1, 0x79, 0x89, 0x2D, 0x45, 0x37, 0x1C,
                                                            (uint8_t)id, (uint8_t)(id >> 8), 0xD1, 0x2D }, 16);
    }
    gatt(GATT_DISCOVERY_RESULT_EVT, d);
}

static void finds_end(uint8_t type, uint8_t status)
{
    gatt(GATT_DISCOVERY_CPLT_EVT, (wiced_bt_gatt_event_data_t){ .discovery_complete = { .conn_id = 7, .disc_type = type, .status = status } });
}

// only the few handles behind what the host watches are asked for, whatever sits next to it
static void test_ble_ranges(void)
{
    enum { CHARS = GATT_DISCOVER_CHARACTERISTICS, DESCS = GATT_DISCOVER_CHARACTERISTIC_DESCRIPTORS };
    const struct event *done, *link;

    start(HCI_ROLE_CENTRAL, STARTED);
    done = event(SP1_EVT_BLE_DISCOVERED);
    link = event(SP1_EVT_BLE_LINK);
    connects_ble();
    ble_up(true);
    for (unsigned again = 0; again < 2; ++again) {
        const unsigned before = done->count;

        host(SP1_CMD_BLE_DISCOVER, NULL, 0);
        assert(ble.find == CHARS);
        finds_char(0x0003, 0);
        finds_char(0x0011, 0x0011);  // room for two before the next one
        finds_char(0x0015, 0x0021);  // nothing fits before the next one
        finds_char(0x0017, 0x2002);  // not watched
        finds_char(0x0030, 0x2001);  // nothing behind it
        finds_char(0xFFFE, 0x2007);  // the end of all handles
        finds_end(CHARS, 0);
        assert(ble.find == DESCS && ble.first == 0x0012 && ble.last == 0x0013 && done->count == before);
        finds_end(DESCS, 0);
        assert(ble.first == 0x0031 && ble.last == 0x0034 && done->count == before);
        // a range without any is no failure
        finds_end(DESCS, WICED_BT_GATT_NOT_FOUND);
        assert(ble.first == 0xFFFF && ble.last == 0xFFFF && done->count == before);
        finds_end(DESCS, 0);
        assert(done->count == before + 1 && !done->data[0]);
    }
    // none of ours, a failure at either step
    host(SP1_CMD_BLE_DISCOVER, NULL, 0);
    finds_char(0x0003, 0);
    finds_end(CHARS, 0);
    assert(ble.find == CHARS && done->count == 3 && !done->data[0]);
    finds_end(CHARS, WICED_BT_GATT_ERROR);
    assert(done->count == 4 && done->data[0] == (uint8_t)WICED_BT_GATT_ERROR);
    host(SP1_CMD_BLE_DISCOVER, NULL, 0);
    finds_char(0x0011, 0x0011);
    finds_char(0x0021, 0x0021);
    gatt_rc = WICED_BT_GATT_BUSY;
    finds_end(CHARS, 0);
    assert(done->count == 5 && done->data[0] == (uint8_t)WICED_BT_GATT_BUSY);
    gatt_rc = WICED_BT_GATT_SUCCESS;
    ble_up(false);

    // a connect that never starts says so at once and leaves nothing to cancel
    const unsigned downs = link->count;
    no_connect = true;
    connects_ble();
    assert(link->count == downs + 1 && !link->data[0] && link->data[1] == 0xFD && bda_is_zero(g_mid.ble_peer_bda) && !trace);
    host(SP1_CMD_BLE_DISCONNECT, NULL, 0);
    assert(!ble.cancels && !ble.hangups);
    no_connect = false;
    // nor does one that failed later
    static const uint16_t reasons[][2] = { { 0x3E, 0x3E }, { 0xFF, 0xFF }, { GATT_CONN_CANCEL, 0xFB }, { 0, 0xFB } };

    _Static_assert(GATT_CONN_CANCEL == 0x100 && HCI_ERR_MAX_ERR < 0xF9, "a cancel does not fit and the reasons of our own are free");
    for (unsigned i = 0; i < 4; ++i) {
        connects_ble();
        ends_ble(reasons[i][0]);
        assert(link->count == downs + 2 + i && !link->data[0] && link->data[1] == reasons[i][1] && bda_is_zero(g_mid.ble_peer_bda));
        assert(!trace && !timer_of(&g_mid.ble_write_timer)->ms && !ble.cancels);
    }
    // a link that was up keeps the stand in for an odd end
    connects_ble();
    ble_up(true);
    ends_ble(GATT_CONN_CANCEL);
    assert(!link->data[0] && link->data[1] == 0xFE);
}

// every connect gets an answer, one that meets a link too
static void test_ble_connect(void)
{
    const struct event *link;

    start(HCI_ROLE_CENTRAL, STARTED);
    link = event(SP1_EVT_BLE_LINK);
    host(SP1_CMD_BLE_SCAN, (uint8_t[]){ 1 }, 1);
    host(SP1_CMD_BLE_SCAN, (uint8_t[]){ 0 }, 1);
    connects_ble();
    assert(!ble.scans && ble.connects == 1 && !link->count);
    ble_up(true);
    assert(link->count == 1 && link->data[0] == 1);
    // a link that is up answers for itself and keeps its write
    host(SP1_CMD_BLE_WRITE, (uint8_t[]){ 0x24, 1, 1, 0 }, 4);
    asks_ble();
    assert(ble.connects == 1 && link->count == 2 && link->data[0] == 1 && !link->data[1] && g_mid.ble_write_inflight && g_mid.ble_conn_id == 7);
    // not for another headset, and not while it closes
    host(SP1_CMD_BLE_CONNECT, (uint8_t[7]){ 0xA1 }, 7);
    assert(ble.connects == 1 && link->count == 3 && !link->data[0] && link->data[1] == 0xFF && g_mid.ble_conn_id == 7);
    host(SP1_CMD_BLE_DISCONNECT, NULL, 0);
    asks_ble();
    assert(ble.connects == 1 && link->count == 4 && !link->data[0] && link->data[1] == 0xFF);
    ble_up(false);
    connects_ble();
    assert(ble.connects == 2 && link->count == 5);
    // the write before left its pause behind, the new link may write at once
    ble_up(true);
    host(SP1_CMD_BLE_WRITE, (uint8_t[]){ 0x24, 1, 1, 0 }, 4);
    assert(ble.writes == 2 && g_mid.ble_write_cooldown);
    fire_ble(SP1_BLE_WRITE_MIN_MS);
    assert(!g_mid.ble_write_cooldown && ble.connects == 2 && !ble.cancels);
}

// a create command, what the controller says to it, and how its connection ends
static void traces(bool sent, uint8_t taken, int done)
{
    uint8_t cmd[28] = { 0x0D, 0x20, 25 }, st[] = { 0x0F, 4, taken, 1, 0x0D, 0x20 }, end[21] = { 0x3E, 19, 1, (uint8_t)done };

    trace(HCI_TRACE_OUTGOING_ACL_DATA, sizeof(cmd), cmd);
    trace(HCI_TRACE_COMMAND, 3, (uint8_t[]){ 0x0C, 0x20, 2 });
    trace(HCI_TRACE_EVENT, 6, (uint8_t[]){ 0x0F, 4, 0x0C, 1, 0x05, 0x04 });
    trace(HCI_TRACE_EVENT, 2, st);
    trace(HCI_TRACE_EVENT, 4, NULL);
    if (!sent) return;
    trace(HCI_TRACE_COMMAND, sizeof(cmd), cmd);
    trace(HCI_TRACE_EVENT, sizeof(st), st);
    if (done >= 0) trace(HCI_TRACE_EVENT, sizeof(end), end);
}

// silence ends before the host gives up, and names how far the connect got
static void test_ble_silence(void)
{
    static const struct { bool stuck, sent; uint8_t taken; int done; uint8_t why; } cases[] = {
        { false, false, 0, -1, 0xFB }, { false, true, 0, -1, 0xFA }, { false, true, 0x0C, -1, 0x0C }, { false, true, 0, 0x3E, 0x3E },
        { false, true, 0, 2, 0xFA }, { false, true, 0, 0, 0xF9 }, { true, true, 0, -1, 0xFC }, { true, true, 0x0C, -1, 0x0C },
    };
    const wiced_bt_cfg_ble_scan_settings_t *c = &sp1_mid_cfg_settings.ble_scan_cfg;
    const struct event *link;

    // zero would never end
    assert(c->high_duty_conn_duration && c->low_duty_conn_duration);
    assert((c->high_duty_conn_duration + c->low_duty_conn_duration) * 1000U < SP1_BLE_CONNECT_MS);
    assert(SP1_BLE_CONNECT_MS + SP1_BLE_SETTLE_TRIES * SP1_BLE_SETTLE_MS < 14500U);

    start(HCI_ROLE_CENTRAL, STARTED);
    link = event(SP1_EVT_BLE_LINK);
    for (unsigned i = 0; i < sizeof(cases) / sizeof(cases[0]); ++i) {
        ble.stuck = ble.scans = cases[i].stuck;
        asks_ble();
        asks_ble(); // a repeat changes nothing
        assert(ble.connects == i && !trace && link->count == i);
        for (unsigned k = 0; k < (cases[i].stuck ? SP1_BLE_SETTLE_TRIES : 1U); ++k) fire_ble(SP1_BLE_SETTLE_MS);
        asks_ble();
        assert(ble.connects == i + 1 && trace && link->count == i);
        traces(cases[i].sent, cases[i].taken, cases[i].done);
        assert(link->count == i && ble.cancels == i);
        fire_ble(SP1_BLE_CONNECT_MS);
        assert(link->count == i + 1 && !link->data[0] && link->data[1] == cases[i].why && ble.cancels == i + 1);
        assert(!trace && !timer_of(&g_mid.ble_write_timer)->ms && bda_is_zero(g_mid.ble_peer_bda));
        ble.stuck = ble.scans = false;
    }

    // another headset does not cut in
    const unsigned told = link->count, asked = ble.connects;
    asks_ble();
    host(SP1_CMD_BLE_CONNECT, (uint8_t[7]){ 0xA1 }, 7);
    assert(link->count == told + 1 && link->data[1] == 0xFF && ble.connects == asked && g_mid.ble_peer_bda[0] == 0xA0);
    // the late end of the one before is not the end of this one
    ends_ble(GATT_CONN_CANCEL);
    assert(link->count == told + 1);
    fire_ble(SP1_BLE_SETTLE_MS);
    assert(ble.connects == asked + 1);
    ble_up(true);
    assert(link->count == told + 2 && link->data[0] == 1 && !link->data[1] && !trace && !timer_of(&g_mid.ble_write_timer)->ms);
    ble_up(false);

    // given up before it was asked, there is nothing to cancel and nothing starts later
    const unsigned cancels = ble.cancels;
    asks_ble();
    host(SP1_CMD_BLE_DISCONNECT, NULL, 0);
    assert(!timer_of(&g_mid.ble_write_timer)->ms && ble.cancels == cancels && bda_is_zero(g_mid.ble_peer_bda));
    // one that comes up after its time is closed
    connects_ble();
    fire_ble(SP1_BLE_CONNECT_MS);
    const unsigned hangs = ble.hangups, ends = link->count;
    ble_up(true);
    assert(ble.hangups == hangs + 1 && link->count == ends);
}

// the stack takes the whole key record, whatever was in it before
static void test_link_keys(void)
{
    wiced_bt_management_evt_data_t d;
    wiced_bt_device_link_keys_t *k = &d.paired_device_link_keys_request;
    uint8_t bond[BTV2_CMD_PUSH_BOND_MIN_LEN + 1U] = { BTV2_BOND_SLOT_HEADSET };
    uint8_t key[16];

    start(HCI_ROLE_CENTRAL, STARTED);
    memcpy(bond + 1, headset, 6);
    memset(bond + 7, 0x5A, 16);
    bond[23] = 5;
    host(SP1_CMD_PUSH_BOND, bond, sizeof(bond));
    memset(key, 0x5A, 16);
    memset(&d, 0xEE, sizeof(d));
    memcpy(k->bd_addr, headset, 6);
    assert(on_bt_mgmt(BTM_PAIRED_DEVICE_LINK_KEYS_REQUEST_EVT, &d) == WICED_BT_SUCCESS);
    assert(!memcmp(k->bd_addr, headset, 6) && k->key_data.br_edr_key_type == 5 && !memcmp(k->key_data.br_edr_key, key, 16));
    assert(!k->key_data.le_keys_available_mask && k->key_data.ble_addr_type == BLE_ADDR_PUBLIC && !k->key_data.static_addr_type);
    for (size_t i = offsetof(wiced_bt_device_sec_keys_t, le_keys_available_mask); i < sizeof(k->key_data); ++i) assert(!((uint8_t *)&k->key_data)[i]);
    // the bond comes back to the host the way it went out, with the key type behind the key
    k->bd_addr[5] ^= 2;
    k->key_data.br_edr_key_type = 4;
    memset(k->key_data.br_edr_key, 0xA5, 16);
    memcpy(bond + 1, k->bd_addr, 6);
    memset(bond + 7, 0xA5, 16);
    bond[23] = 4;
    assert(on_bt_mgmt(BTM_PAIRED_DEVICE_LINK_KEYS_UPDATE_EVT, &d) == WICED_BT_SUCCESS);
    bond[0] = event(SP1_EVT_NVRAM_DATA)->data[0];
    assert(!memcmp(event(SP1_EVT_NVRAM_DATA)->data, bond, sizeof(bond)));
    // a stranger gets none
    k->bd_addr[5] ^= 1;
    assert(on_bt_mgmt(BTM_PAIRED_DEVICE_LINK_KEYS_REQUEST_EVT, &d) == WICED_BT_ERROR);
}

// every opcode group the host may ask for has its bit
static void test_version(void)
{
    static const uint8_t groups[] = { 0x00, 0x02, 0x05, 0x07, 0x11, 0x14, 0xFF };
    uint8_t want[32] = { 0 };

    start(HCI_ROLE_CENTRAL, STARTED);
    host(SP1_CMD_MISC_GET_VERSION, NULL, 0);
    const uint8_t *v = event(SP1_EVT_MISC_VERSION)->data;
    for (unsigned i = 0; i < sizeof(groups); ++i) want[groups[i] / 8] |= (uint8_t)(1U << (groups[i] % 8));
    assert(v[0] == BTV2_VERSION && v[7] == 7 && !memcmp(v + 11, want, sizeof(want)));
}

// each timer keeps its callback, only the two that watch a running stream repeat
static void test_timers(void)
{
    const struct { wiced_timer_t *t; wiced_timer_callback_t cb; wiced_timer_type_t type; } want[] = {
        { &g_mid.disc_timer, on_disc_timer, WICED_SECONDS_TIMER },
        { &g_mid.ble_write_timer, on_ble_write_timer, WICED_MILLI_SECONDS_TIMER },
        { &g_mid.inq_timer, on_inq_timer, WICED_MILLI_SECONDS_TIMER },
        { &g_mid.role_timer, on_role_timer, WICED_MILLI_SECONDS_TIMER },
        { &g_mid.vol_timer, on_vol_timer, WICED_MILLI_SECONDS_TIMER },
        { &g_mid.ask_timer, on_ask_timer, WICED_MILLI_SECONDS_TIMER },
        { &g_mid.src_timer, on_src_timer, WICED_MILLI_SECONDS_TIMER },
        { &g_mid.snk_timer, on_snk_timer, WICED_MILLI_SECONDS_PERIODIC_TIMER },
        { &g_mid.xq_timer, on_xq_timer, WICED_MILLI_SECONDS_PERIODIC_TIMER },
        { &g_mid.phone_timer, on_phone_timer, WICED_SECONDS_TIMER },
    };

    start(HCI_ROLE_CENTRAL, STARTED);
    assert(inits == sizeof(want) / sizeof(want[0]));
    for (unsigned i = 0; i < inits; ++i) {
        assert(init[i].t == want[i].t && init[i].cb == want[i].cb && !init[i].param && init[i].type == want[i].type);
    }
}

// a headset its phone still holds is passed over, with its scan response, until it lets go
static void test_ble_scan(void)
{
    static uint8_t adv[SP1_ADV_LEN] = { 17, 7, 0xA4, 0xD0, 0x87, 0xA7, 0xB4, 0xD1, 0x79, 0x89, 0x2D, 0x45, 0x37, 0x1C, 0x10, 0x00, 0xD1, 0x2D };
    static uint8_t bare[SP1_ADV_LEN] = { 2, 1, 6 };
    static const uint8_t held[] = { BTM_BLE_EVT_NON_CONNECTABLE_ADVERTISEMENT, BTM_BLE_EVT_SCANNABLE_ADVERTISEMENT };
    wiced_bt_ble_scan_results_t zone = { .ble_addr_type = BLE_ADDR_RANDOM, .rssi = -50 }, other = { 0 };
    const struct event *found;

    start(HCI_ROLE_CENTRAL, STARTED);
    found = event(SP1_EVT_BLE_FOUND);
    memcpy(zone.remote_bd_addr, headset, 6);
    for (unsigned i = 0; i < 2; ++i) {
        host(SP1_CMD_BLE_SCAN, (uint8_t[]){ 1 }, 1);
        // the response alone does not tell
        zone.ble_evt_type = BTM_BLE_EVT_SCAN_RSP;
        on_ble_scan(&zone, adv);
        zone.ble_evt_type = held[i];
        on_ble_scan(&zone, adv);
        zone.ble_evt_type = BTM_BLE_EVT_SCAN_RSP;
        on_ble_scan(&zone, adv);
        assert(ble.scans && found->count == i);
        // free, taken again, and free for good
        zone.ble_evt_type = BTM_BLE_EVT_CONNECTABLE_ADVERTISEMENT;
        on_ble_scan(&zone, bare);
        zone.ble_evt_type = held[i];
        on_ble_scan(&zone, bare);
        zone.ble_evt_type = BTM_BLE_EVT_SCAN_RSP;
        on_ble_scan(&zone, adv);
        assert(ble.scans && found->count == i);
        // the same address of the other kind is somebody else
        zone.ble_evt_type = BTM_BLE_EVT_CONNECTABLE_ADVERTISEMENT;
        zone.ble_addr_type = BLE_ADDR_PUBLIC;
        on_ble_scan(&zone, bare);
        zone.ble_addr_type = BLE_ADDR_RANDOM;
        zone.ble_evt_type = BTM_BLE_EVT_SCAN_RSP;
        on_ble_scan(&zone, adv);
        assert(ble.scans && found->count == i);
        zone.ble_evt_type = i ? BTM_BLE_EVT_CONNECTABLE_DIRECTED_ADVERTISEMENT : BTM_BLE_EVT_CONNECTABLE_ADVERTISEMENT;
        on_ble_scan(&zone, bare);
        // seven others in the room do not push it out
        for (uint8_t k = 0; k < 7; ++k) {
            other.remote_bd_addr[5] = k;
            on_ble_scan(&other, bare);
        }
        zone.ble_evt_type = BTM_BLE_EVT_SCAN_RSP;
        on_ble_scan(&zone, adv);
        assert(!ble.scans && found->count == i + 1 && !memcmp(found->data, headset, 6) && found->data[6] == BLE_ADDR_RANDOM);
    }
}

static unsigned gap_ms(void)
{
    const uint8_t *st = event(SP1_EVT_STATS)->data;

    host(SP1_CMD_GET_STATS, NULL, 0);
    // the bytes behind it stay free
    assert(!st[22] && !st[23]);
    return btv2_rd_le16(&st[BTV2_STATS_SNK_GAP]);
}

// the longest wait on the air, start and stop take it back to zero
static void test_phone_gap(void)
{
    start(HCI_ROLE_CENTRAL, STARTED);
    open_phone();
    const uint8_t h = g_mid.active_snk_handle;

    // packets ahead of the start belong to no stream
    media(100);
    pass(3200);
    media(100);
    assert(!gap_ms());
    avdt(h, phone, AVDT_START_IND_EVT, (wiced_bt_avdt_ctrl_t){ 0 });
    // nor does the wait for the first one
    pass(3200);
    media(100);
    assert(!gap_ms());
    pass(64);
    media(100);
    assert(gap_ms() == 20);
    pass(800);
    media(100);
    assert(gap_ms() == 250);
    // a shorter one changes nothing, one that is dropped here still came over the air
    pass(320);
    media(BTV2_MAX_PAYLOAD + 1);
    pass(320);
    media(100);
    assert(gap_ms() == 250);
    // the clock runs over
    bt_clk = 0x0FFFFFFFU - 99U;
    g_mid.snk_clk = bt_clk;
    pass(960);
    media(100);
    assert(bt_clk < 960 && gap_ms() == 300);
    // and the field does not
    pass(65535U * 16U / 5U + 16U);
    media(100);
    assert(gap_ms() == 65535);
    plays_phone();
    assert(!gap_ms());
    pass(3200);
    media(100);
    assert(!gap_ms());
    pass(640);
    media(100);
    assert(gap_ms() == 200);
    avdt(h, phone, AVDT_SUSPEND_IND_EVT, (wiced_bt_avdt_ctrl_t){ 0 });
    assert(!gap_ms());
    pass(640);
    media(100);
    pass(640);
    media(100);
    assert(!gap_ms());
    // the packet that wakes an idle stream is its first
    plays_phone();
    media(100);
    ticks(SP1_SNK_IDLE_TICKS + 1);
    assert(g_mid.snk_idle && !gap_ms());
    pass(32000);
    media(100);
    assert(g_mid.snk_streaming && !gap_ms());
    pass(80);
    media(100);
    assert(gap_ms() == 25);
}

// only the headset is high in the radio while both play, and the phone does not sniff
static bool headset_first(void)
{
    return links[0].radio == L2CAP_PRIORITY_HIGH && links[0].priority == L2CAP_PRIORITY_HIGH &&
           links[0].direction == L2CAP_DIRECTION_DATA_SOURCE && links[1].radio == L2CAP_PRIORITY_NORMAL &&
           links[1].direction == L2CAP_DIRECTION_DATA_SINK && awake() && !links[0].sniffing && !links[1].sniffing;
}

// whichever stream starts first, before or after the roles are settled, and nothing after the start takes that back
static void test_priority_balance(void)
{
    for (unsigned how = 0; how < 4; ++how) {
        const unsigned first = how & 1, settled = how >> 1;

        start(HCI_ROLE_PERIPHERAL, STARTED);
        links[0].role = HCI_ROLE_CENTRAL;
        open_headset();
        open_phone();
        opens_phone();
        // the sdk raises every stream it opens on its own
        links[0].radio = links[1].radio = L2CAP_PRIORITY_HIGH;
        for (unsigned i = 0; i < 3; ++i) {
            // a computer that keeps its own piconet leaves us peripheral there
            if (i == (settled ? 0 : 2)) {
                fire_role(SP1_ROLE_SETTLE_MS);
                answer(1, HCI_ERR_ROLE_CHANGE_NOT_ALLOWED);
                fire_role(SP1_ROLE_AGAIN_MS);
                if (settled) {
                    assert(sniffs());
                    links[1].sniffing = true;
                }
            }
            if (i == 2) break;
            if (i == first) {
                plays_phone();
            } else {
                host(SP1_CMD_SRC_START, NULL, 0);
                avdt(g_mid.src_handle, headset, AVDT_START_CFM_EVT, (wiced_bt_avdt_ctrl_t){ 0 });
            }
        }
        check_roles(BTV2_ROLE_CENTRAL, 0, BTV2_ROLE_PERIPHERAL, HCI_ERR_ROLE_CHANGE_NOT_ALLOWED);
        assert(headset_first());
        for (unsigned i = 0; i < 20; ++i) {
            media(100);
            ticks(1);
            assert(headset_first());
        }
        // a phone that went quiet may sniff, its next packet ends that
        ticks(SP1_SNK_IDLE_TICKS);
        assert(sniffs() && links[0].radio == L2CAP_PRIORITY_HIGH);
        links[1].sniffing = true;
        media(100);
        assert(headset_first());
    }
}

static void test_ble(void)
{
    static uint8_t adv[SP1_ADV_LEN] = { 2, 1, 6, 17, 7, 0xA4, 0xD0, 0x87, 0xA7, 0xB4, 0xD1, 0x79, 0x89, 0x2D, 0x45, 0x37, 0x1C, 0x10, 0x00, 0xD1, 0x2D };
    wiced_bt_ble_scan_results_t res = { .ble_addr_type = BLE_ADDR_RANDOM, .rssi = -50 };
    const struct event *wrote = NULL, *attr = NULL;
    uint8_t blob[100];

    // audio alone never touches it
    start(HCI_ROLE_CENTRAL, STARTED);
    negotiate(JOINT, 53);
    opens(0);
    starts(0);
    open_phone();
    assert(!ble.scans && !ble.connects && !ble.writes && !ble.find);
    host(SP1_CMD_BLE_DISCOVER, NULL, 0);
    host(SP1_CMD_BLE_WRITE_CMD, (uint8_t[]){ 1, 0, 9 }, 3);
    wrote = event(SP1_EVT_BLE_WRITTEN);
    assert(!ble.find && !ble.writes && wrote->count == 1 && wrote->data[0] == 1);

    // the first headset with the service ends the scan, others are skipped
    host(SP1_CMD_BLE_SCAN, (uint8_t[]){ 1 }, 1);
    memcpy(res.remote_bd_addr, headset, 6);
    adv[20] = 0;
    on_ble_scan(&res, adv);
    on_ble_scan(NULL, adv);
    assert(ble.scans && !event(SP1_EVT_BLE_FOUND)->count);
    adv[20] = 0x2D;
    on_ble_scan(&res, adv);
    assert(!ble.scans && event(SP1_EVT_BLE_FOUND)->count == 1 && !memcmp(event(SP1_EVT_BLE_FOUND)->data, headset, 6));
    assert(event(SP1_EVT_BLE_FOUND)->data[6] == BLE_ADDR_RANDOM && !event(SP1_EVT_INQUIRY_RESULT)->count);

    // a page that is given up is cancelled, a link that is up is closed
    connects_ble();
    host(SP1_CMD_BLE_DISCONNECT, NULL, 0);
    assert(ble.connects == 1 && ble.cancels == 1 && !ble.hangups);
    // one that came up all the same is closed and never told as up, the next attempt is not blocked
    ble_up(true);
    assert(ble.hangups == 1 && !event(SP1_EVT_BLE_LINK)->count);
    ble_up(false);
    assert(!g_mid.ble_conn_id && !event(SP1_EVT_BLE_LINK)->data[0]);
    connects_ble();
    ble_up(true);
    assert(ble.connects == 2 && ble.hangups == 1 && event(SP1_EVT_BLE_LINK)->data[0] == 1);

    // characteristics first, then the descriptors
    attr = event(SP1_EVT_BLE_ATTR);
    host(SP1_CMD_BLE_DISCOVER, NULL, 0);
    assert(ble.find == GATT_DISCOVER_CHARACTERISTICS);
    wiced_bt_gatt_event_data_t d = { .discovery_result = { .conn_id = 7, .discovery_type = GATT_DISCOVER_CHARACTERISTICS } };
    d.discovery_result.discovery_data.characteristic_declaration = (wiced_bt_gatt_char_declaration_t){ .characteristic_properties = 0x14, .val_handle = 0x0123, .char_uuid.len = LEN_UUID_128 };
    memcpy(d.discovery_result.discovery_data.characteristic_declaration.char_uuid.uu.uuid128, &adv[5], 16);
    d.discovery_result.discovery_data.characteristic_declaration.char_uuid.uu.uuid128[12] = 0x11;
    gatt(GATT_DISCOVERY_RESULT_EVT, d);
    assert(attr->count == 1 && !memcmp(attr->data, (uint8_t[]){ 0x23, 1, 0x11, 0, 0x14 }, 5));
    d.discovery_result.discovery_data.characteristic_declaration.char_uuid.uu.uuid128[0] ^= 1;
    gatt(GATT_DISCOVERY_RESULT_EVT, d);
    assert(attr->count == 2 && !attr->data[2] && !attr->data[3]);
    gatt(GATT_DISCOVERY_CPLT_EVT, (wiced_bt_gatt_event_data_t){ .discovery_complete = { .conn_id = 7, .disc_type = GATT_DISCOVER_CHARACTERISTICS } });
    assert(ble.find == GATT_DISCOVER_CHARACTERISTIC_DESCRIPTORS && !event(SP1_EVT_BLE_DISCOVERED)->count);
    d = (wiced_bt_gatt_event_data_t){ .discovery_result = { .conn_id = 7, .discovery_type = GATT_DISCOVER_CHARACTERISTIC_DESCRIPTORS } };
    d.discovery_result.discovery_data.char_descr_info = (wiced_bt_gatt_char_descr_info_t){ .type = { .len = LEN_UUID_16, .uu.uuid16 = 0x2902 }, .handle = 0x0124 };
    gatt(GATT_DISCOVERY_RESULT_EVT, d);
    assert(attr->count == 3 && !memcmp(attr->data, (uint8_t[]){ 0x24, 1, 0x02, 0x29, 0 }, 5));
    d.discovery_result.discovery_data.char_descr_info.type.uu.uuid16 = 0x2803;
    gatt(GATT_DISCOVERY_RESULT_EVT, d);
    assert(attr->count == 3);
    gatt(GATT_DISCOVERY_CPLT_EVT, (wiced_bt_gatt_event_data_t){ .discovery_complete = { .conn_id = 7, .disc_type = GATT_DISCOVER_CHARACTERISTIC_DESCRIPTORS } });
    assert(event(SP1_EVT_BLE_DISCOVERED)->count == 1 && !event(SP1_EVT_BLE_DISCOVERED)->data[0]);

    // a request waits for its answer, a command is done at once
    host(SP1_CMD_BLE_WRITE, (uint8_t[]){ 0x24, 1, 1, 0 }, 4);
    assert(ble.type == GATT_WRITE && ble.handle == 0x0124 && ble.n == 2 && wrote->count == 1);
    host(SP1_CMD_BLE_WRITE_CMD, (uint8_t[]){ 0x23, 1, 5 }, 3);
    assert(ble.writes == 1 && wrote->count == 2 && wrote->data[0] == 2);
    heard(GATTC_OPTYPE_WRITE, 5, 0x0124, NULL, 0);
    assert(wrote->count == 3 && wrote->data[0] == 5);
    host(SP1_CMD_BLE_WRITE_CMD, (uint8_t[]){ 0x23, 1, 5 }, 3);
    assert(ble.type == GATT_WRITE_NO_RSP && ble.writes == 2 && wrote->count == 4 && !wrote->data[0]);
    heard(GATTC_OPTYPE_WRITE, 0, 0x0123, NULL, 0);
    assert(wrote->count == 4);
    gatt_rc = WICED_BT_GATT_CONGESTED;
    host(SP1_CMD_BLE_WRITE_CMD, (uint8_t[]){ 0x23, 1, 5 }, 3);
    assert(wrote->count == 5 && wrote->data[0] == (uint8_t)WICED_BT_GATT_CONGESTED);

    // what the headset says goes to the host, an indication is confirmed, more than a buffer is cut
    for (unsigned i = 0; i < sizeof(blob); ++i) blob[i] = (uint8_t)(i + 1);
    heard(GATTC_OPTYPE_NOTIFICATION, 0, 0x0123, blob, 20);
    assert(!memcmp(event(SP1_EVT_BLE_NOTIFY)->data + 2, blob, 20) && !ble.confirms);
    heard(GATTC_OPTYPE_INDICATION, 0, 0x0123, blob, sizeof(blob));
    assert(event(SP1_EVT_BLE_NOTIFY)->count == 2 && ble.confirms == 1);
    heard(GATTC_OPTYPE_NOTIFICATION, 0, 0x0123, NULL, 4);
    assert(event(SP1_EVT_BLE_NOTIFY)->count == 2);

    host(SP1_CMD_BLE_DISCONNECT, NULL, 0);
    assert(ble.hangups == 2);
    ble_up(false);
    assert(!event(SP1_EVT_BLE_LINK)->data[0] && event(SP1_EVT_BLE_LINK)->data[1] == 0x13 && !g_mid.ble_conn_id);
    heard(GATTC_OPTYPE_NOTIFICATION, 0, 0x0123, blob, 20);
    assert(event(SP1_EVT_BLE_NOTIFY)->count == 2);
}

static void test_ble_conn_params(void)
{
    wiced_bt_management_evt_data_t rej = { .ble_connection_param_update = { .status = 1 } };

    _Static_assert(SP1_BLE_PARAM_TICKS * SP1_XQ_TICK_MS >= 8000U &&
                   SP1_BLE_PARAM_TICKS * SP1_XQ_TICK_MS <= 10000U,
                   "ble conn-param settle delay must stay in 8-10 s");
    // not called at ble_up, called once after settle delay with (80, 160, 4, 500), timer stops if idle
    start(HCI_ROLE_CENTRAL, STARTED);
    connects_ble();
    ble_up(true);
    assert(!ble_params.calls && timer_of(&g_mid.xq_timer)->ms == SP1_XQ_TICK_MS);
    xq_ticks(SP1_BLE_PARAM_TICKS - 1, 0);
    assert(!ble_params.calls && timer_of(&g_mid.xq_timer)->ms == SP1_XQ_TICK_MS);
    xq_ticks(1, 0);
    assert(ble_params.calls == 1 && !memcmp(ble_params.bda, headset, 6));
    assert(ble_params.min_int == 80 && ble_params.max_int == 160 &&
           ble_params.latency == 4 && ble_params.timeout == 500);
    assert(!timer_of(&g_mid.xq_timer)->ms);

    // never called a second time on the same connection even when audio starts streaming
    negotiate(0x0F, 53);
    opens(0);
    starts(0);
    xq_ticks(50, 0);
    assert(ble_params.calls == 1 && g_mid.ble_conn_id == 7 && !ble.hangups);

    // peer rejection keeps ble alive
    assert(on_bt_mgmt(BTM_BLE_CONNECTION_PARAM_UPDATE, &rej) == WICED_BT_SUCCESS);
    assert(g_mid.ble_conn_id == 7 && !ble.hangups);
    host(SP1_CMD_BLE_WRITE_CMD, (uint8_t[]){ 0x23, 1, 5 }, 3);
    assert(ble.writes == 1);

    // disconnect resets one-shot flag; reconnect fires again once; false return never drops ble
    ble_up(false);
    assert(!g_mid.ble_conn_id && !g_mid.ble_param_ticks);
    ble_params.fail = true;
    connects_ble();
    ble_up(true);
    assert(ble_params.calls == 1);
    xq_ticks(SP1_BLE_PARAM_TICKS - 1, 0);
    assert(ble_params.calls == 1);
    xq_ticks(1, 0);
    assert(ble_params.calls == 2 && g_mid.ble_conn_id == 7 && !ble.hangups);
    xq_ticks(50, 0);
    assert(ble_params.calls == 2);

    // disconnect before settle stops idle timer and never fires a stale update
    start(HCI_ROLE_CENTRAL, STARTED);
    connects_ble();
    ble_up(true);
    xq_ticks(5, 0);
    ble_up(false);
    assert(!ble_params.calls && !timer_of(&g_mid.xq_timer)->ms);
}

int main(void)
{
    test_version();
    test_timers();
    test_roles();
    test_priority();
    test_identity();
    test_pin();
    test_user_window();
    test_old_phone_window();
    test_headset();
    test_labels();
    test_volume_queue();
    test_late_echo();
    test_headset_command();
    test_crossed_notice();
    test_command_steps();
    test_cancelled_tag();
    test_volume_tags();
    test_garbage();
    test_phone();
    test_phone_retry();
    test_phone_swap();
    test_handles();
    test_codec();
    test_auto_refused();
    test_auto_phone();
    test_auto_stays();
    test_auto_crossed();
    test_auto_breaks();
    test_auto_backlog();
    test_idle_phone();
    test_phone_gap();
    test_priority_balance();
    test_ble();
    test_ble_connect();
    test_ble_silence();
    test_ble_conn_params();
    test_link_keys();
    test_ble_ranges();
    test_ble_scan();
    test_close_fails();
    test_late_answers();
    test_owed_start();
    test_owed_close();
    test_start_fails();
    puts("CONTROLLER ROLE, VOLUME, CODEC, IDLE PHONE AND BLE TESTS: PASS");
    return 0;
}
