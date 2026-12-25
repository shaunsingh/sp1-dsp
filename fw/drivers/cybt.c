// cy_nrst p0.10 held low when unused
#include "cybt.h"
#include "avrcp.h"
#include "btdecode.h"
#include "btv2.h"
#include "hcd.h"
#include "hciuart.h"
#include "ui.h"

#include <errno.h>
#include <string.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/sys/ring_buffer.h>

#define CYBT_SEND_MS            100U
#define CYBT_CONNECT_TIMEOUT_MS 15000U
#define CYBT_PAIR_BOND_MS       4000U
#define CYBT_START_PREROLL_MS   200U
#define CYBT_START_RETRY_MS     1000U
#define CYBT_START_TRIES        5U
#define CYBT_CONTROL_DELAY_MS   500U
#define CYBT_RETRY_MS           10000U
// about three minutes of looking for a lost headset
#define CYBT_RETRIES            18U
#define CYBT_HEADSET_FIRST_MS   8000U
#define CYBT_PAIR_SECONDS       45U
#define CYBT_FIND_MS            30000U
#define CYBT_STOP_SCAN_MS       500U
// how long a loaded controller may take to say that it runs before a pairing gives up on it
#define CYBT_STARTED_MS         5000U
// how long a level we sent may come back as if somebody had set it
#define CYBT_ECHO_MS            350U
// the controller gives a level half a second and one behind it another, with room for a busy link
#define CYBT_VOL_WAIT_MS        1200U
// a level may wait half a second for the one before it and another for its own answer, long after that its tag is free
#define CYBT_TAG_MS             5000U

/* the link thread owns the port, the parser and the audio frames
 * it outranks main and stays under the usb work, everything else waits in a ring for sp1_cybt_poll
 */
#define LINK_PRIO  K_PRIO_PREEMPT(3)
#define LINK_BUSY_MS 100U
#define LINK_REST_MS 2
#define LINK_DRAIN   4096U  // as much as the port holds
K_THREAD_STACK_DEFINE(g_link_stack, 3072);
static struct k_thread g_link_thread;
RING_BUF_DECLARE(g_ctl_rb, 1024);
static cybt_parser_t g_parser;
static uint32_t g_ctl_dropped;

static atomic_t g_epoch;          // main bumps it with every power change
static atomic_val_t g_seen;       // the one the link thread works on
static volatile bool g_power, g_loading, g_v2, g_failed;
static cybt_boot_diag g_boot[2];  // the last load and the one before it
static bool g_xoff;

static uint16_t g_last_opcode;
static cybt_ctx_t g_cybt;
static struct cybt_caps g_caps;
static struct cybt_ct_session g_ct;
static bool g_ct_requested;

static bool g_tg_connected;
static uint16_t g_tg_handle;
static uint32_t g_tg_link;        // counts phone channels, a new one may reuse the handle
static uint8_t g_tg_gen;          // what the controller calls this channel
static bool g_vol_cmd_pending;
static uint8_t g_vol_seq;         // tag of the last volume command, one that failed may still have gone out
static uint8_t g_vol_tag;         // and of the one whose verdict counts, zero once it came
static uint8_t g_vol_sent_pct = 0xFFU; // its level, a turn that crosses it moves only g_headset_pct
static uint32_t g_vol_sent_ms;
static uint32_t g_vol_live[8];    // tags the controller may still answer
static uint32_t g_vol_tag_ms;     // when the last one was given out
// what the headset works on, the controller holds back anything later until its verdict
static struct { uint8_t tag, pct; bool commanded; } g_vol_run;
static uint32_t g_headset_epoch;
static bool g_abs_vol_acked;
static bool g_vol_sync_dirty;
static void (*g_on_tg_media)(uint16_t opcode);
static void (*g_on_tg_vol_pct)(uint8_t pct);
static void (*g_on_phone_vol)(uint8_t was, uint8_t pct);
static void (*g_on_dial)(uint8_t pct, bool command);
static void (*g_on_taken)(uint8_t pct);
// the last level the other side got from us
struct echo {
	bool armed;
	uint8_t pct;
	uint32_t at;
};
static struct echo g_headset_echo, g_phone_echo;
static uint8_t g_phone_vol = 0xFFU;   // where its slider stands as far as we know
static uint8_t g_headset_pct = 0xFFU;

static bool g_auto_stream;
static bool g_start_armed;
static uint8_t g_start_tries;
static uint32_t g_start_due_ms;
static bool g_ready;              // the controller has its bonds and takes commands
static uint32_t g_ready_ms;
static uint32_t g_started_ms;     // since when a pairing waits for a loaded controller
static bool g_pending_scan, g_pending_connect;
static bool g_find, g_find_bonded, g_find_bonded_page;
static uint32_t g_find_deadline_ms;
static uint8_t g_find_bad[8][6], g_find_bad_n;  // sinks that already failed in this search
static uint8_t g_find_once[6];
static bool g_find_once_valid;
static bool g_find_retry_ok;
static bool g_find_retry_pending;
static bool g_connect_after_inq;
static bool g_connect_bonded;
static uint8_t g_connect_bda[6];
static uint32_t g_connect_due_ms;
static uint32_t g_cancel_inq_due_ms;  // zero unless a cancelled scan still owes its end
static bool g_src_cancelled;          // a page went out that nobody waits for any more
static uint16_t g_last_err_op;
static int16_t g_last_status = -1;
static uint8_t g_last_stage;
static uint32_t g_vol_tx, g_vol_rx;
static int16_t g_vol_status = -1;
static sp1_cybt_stats_t g_stats;
static uint8_t g_retries;
static uint32_t g_retry_ms;
static sp1_cybt_event_t g_event;
static uint32_t g_connect_start_ms;
static bool g_control_armed;
static uint32_t g_control_due_ms;
// what the controller reported for this headset link, the counters in g_stats outlive it
static enum { CODEC_UNKNOWN, CODEC_JS51, CODEC_XQ } g_codec;
static uint8_t g_src_codec = 0U;  // auto, the controller runs xq while the headset has the radio alone and js35 next to a phone
static void (*g_on_ble)(uint16_t op, const uint8_t *data, uint16_t n);
static uint16_t g_delay = 5040U;  // tenths of a millisecond
static bool g_phone_page, g_phone_pair;
static uint32_t g_phone_pair_ms;
static bool g_auto_phone_disc;
static uint32_t g_auto_disc_ms;

static int send_avrcp_handle_cmd(uint16_t opcode);
static int send_inquiry_now(void);
static int send_connect_ex(const uint8_t bda[6], bool bonded);
static int send_connect_now(const uint8_t bda[6]);
static int start_connect(void);
static int open_phone(bool user);

static bool live(void) { return atomic_get(&g_epoch) == g_seen; }

static int release_reset(void)
{
	const unsigned key = irq_lock();
	const bool ok = live();

	if (ok) sp1_board_bt_reset(false);
	irq_unlock(key);
	return ok ? 0 : -ECANCELED;
}

static int link_delay(uint32_t ms)
{
	for (; ms && live(); ms -= MIN(ms, 10U)) k_msleep((int32_t)MIN(ms, 10U));
	return live() ? 0 : -ECANCELED;
}

static uint32_t link_now_ms(void) { return (uint32_t)k_uptime_get(); }

static uint32_t g_link_baud = CYBT_BOOT_BAUD;  // what the port opens at after a reset

static int link_baud(uint32_t baud)
{
	if (!live()) return -ECANCELED;
	g_link_baud = baud;
	const int err = sp1_hciuart_open(baud);

	// the controller answers the launch first and changes its own rate after that
	return err || baud != CYBT_RUN_BAUD ? err : link_delay(30U);
}

// main lets go of the pin with every power change, a cancelled load must not drive it again
static int hold_csn(void)
{
	const unsigned key = irq_lock();
	const bool ok = live();

	if (ok) sp1_board_bt_csn(true);
	irq_unlock(key);
	return ok ? 0 : -ECANCELED;
}

// recovery holds the flash deselected and rts low over the reset edge, so the rom waits for a download
// reset comes first, a controller that still runs may drive the flash select itself
static int reset_pulse(bool recovery)
{
	int err;

	if (!recovery) {
		sp1_board_bt_csn(false);
		// reception opens before reset ends, the order the stock image is known to start with
		err = link_baud(CYBT_BOOT_BAUD);
		if (err) return err;
		sp1_board_bt_reset(true);
		err = link_delay(20U);
		return err ? err : release_reset();
	}
	sp1_board_bt_reset(true);
	err = link_delay(2U);
	if (!err) err = sp1_hciuart_rts_strap(true, live);
	if (!err) err = hold_csn();
	if (!err) err = link_delay(20U);
	if (!err) err = release_reset();
	if (!err) err = link_delay(40U);
	sp1_board_bt_csn(false);
	// the straps took the port down, it comes back at the rate the load picked
	if (!err) err = link_baud(g_link_baud);
	if (err) (void)sp1_hciuart_rts_strap(false, NULL);
	return err;
}

static int link_reset(void) { return reset_pulse(true); }

static int link_send(const uint8_t *data, size_t n)
{
	return live() ? sp1_hciuart_send(data, n, CYBT_SEND_MS) : -ECANCELED;
}

static int link_recv(uint8_t *dst, size_t n, uint32_t timeout_ms)
{
	const int64_t end = k_uptime_get() + timeout_ms;

	for (size_t got = 0U;;) {
		if (!live()) return -ECANCELED;
		got += sp1_hciuart_read(dst + got, n - got);
		if (got == n) return 0;
		const int64_t left = end - k_uptime_get();

		if (left <= 0) return -ETIMEDOUT;
		sp1_hciuart_wait((uint32_t)left);
		// a byte that came after the deadline stays in the ring
		if (k_uptime_get() >= end) return -ETIMEDOUT;
	}
}

// our image first, a rom that stays silent at the quick rate gets a fresh reset and the slow download
// the controller's own firmware from its flash whenever that does not come up
static void power_up(void)
{
	static const cybt_link link = { link_reset, link_baud, link_send, link_recv, link_delay, link_now_ms };
	size_t n;
	const uint8_t *store = g_failed ? NULL : sp1_hcd_store(&n);

	for (unsigned i = 0U; store && i < 2U && live(); ++i) {
		cybt_boot_diag diag;
		const cybt_boot_err err = cybt_boot(&link, store, n, i == 0U, &diag);
		const unsigned key = irq_lock();

		// a load that was cut short says nothing about the image
		if (live()) {
			g_boot[1] = i ? g_boot[0] : (cybt_boot_diag){0};
			g_boot[0] = diag;
			g_v2 = err == CYBT_BOOT_OK;
			g_failed = err == CYBT_BOOT_STORE || (err && i);
		}
		irq_unlock(key);
		if (err == CYBT_BOOT_OK) return;
		if (err == CYBT_BOOT_STORE) break;
	}
	if (reset_pulse(false)) {
		sp1_board_bt_reset(true);
		sp1_hciuart_close();
	}
}

static void on_link_frame(void *ctx, const cybt_frame_t *frame)
{
	ARG_UNUSED(ctx);
	if (frame->truncated) return;
	if (frame->opcode == SP1_EVT_AUDIO_DATA) {
		sp1_btdecode_packet(frame->payload, frame->stored, k_uptime_get_32());
		return;
	}
	const uint16_t head[2] = { frame->opcode, frame->stored };
	const unsigned key = irq_lock();

	if (live() && ring_buf_space_get(&g_ctl_rb) >= sizeof(head) + frame->stored) {
		(void)ring_buf_put(&g_ctl_rb, (const uint8_t *)head, sizeof(head));
		(void)ring_buf_put(&g_ctl_rb, frame->payload, frame->stored);
	} else {
		++g_ctl_dropped;
	}
	irq_unlock(key);
}

static void flow_control(void)
{
	const bool full = sp1_btdecode_full(g_xoff);
	uint8_t arg = full ? BTV2_FLOW_XOFF : BTV2_FLOW_XON, tx[CYBT_HDR_LEN + 1U];

	if (full == g_xoff) return;
	const size_t n = cybt_encode_frame(SP1_CMD_FLOW_CTRL, &arg, 1U, tx, sizeof(tx));

	if (sp1_hciuart_send(tx, n, CYBT_SEND_MS) == 0) g_xoff = full;
}

// a unit of decoding takes longer than one read lasts at full rate, so everything that waits goes to the jitter buffer first
// a full one only gets one read per unit, the rest stays in the port, which holds the controller back
static size_t drain_port(void)
{
	static uint8_t rx[512];
	size_t n = 0U, got;

	do {
		got = sp1_hciuart_read(rx, sizeof(rx));
		if (got) cybt_parser_feed(&g_parser, rx, got, on_link_frame, NULL);
		n += got;
	} while (got == sizeof(rx) && n < LINK_DRAIN && !sp1_btdecode_full(false));
	return n;
}

static void link_thread(void *a, void *b, void *c)
{
	uint32_t rested = 0U;

	ARG_UNUSED(a); ARG_UNUSED(b); ARG_UNUSED(c);
	sp1_btdecode_reset();
	for (;;) {
		if (!live()) {
			g_seen = atomic_get(&g_epoch);
			sp1_hciuart_close();
			sp1_btdecode_reset();
			cybt_parser_init(&g_parser);
			g_v2 = g_xoff = false;
			if (g_power) power_up();
			if (live()) g_loading = false;
			continue;
		}
		sp1_hciuart_poll_close();
		if (!g_power) {
			sp1_hciuart_wait(1000U);
			continue;
		}
		const size_t n = drain_port();
		// one unit of decoding between reads keeps the receive ring shallow
		const bool more = g_v2 && sp1_btdecode_work(k_uptime_get_32());

		if (g_v2) flow_control();
		// a decoder that never catches up must still leave time for main, which feeds the watchdog
		if (!more) rested = k_uptime_get_32();
		if (!n && !more) {
			const uint32_t from = k_cycle_get_32();

			sp1_hciuart_wait(g_v2 ? 5U : 100U);
			sp1_btdecode_rested(k_cyc_to_us_floor32(k_cycle_get_32() - from));
		} else if (k_uptime_get_32() - rested >= LINK_BUSY_MS) {
			k_msleep(LINK_REST_MS);
			rested = k_uptime_get_32();
		}
	}
}

static void echo_arm(struct echo *e, uint8_t pct)
{
	*e = (struct echo){ .armed = true, .pct = pct, .at = k_uptime_get_32() };
}

// only the newest level can be an echo, any other one is a real turn and ends the wait
// every percent survives the way through 0..127, so it has to match exactly
// the phone is armed once it took the level, the headset as we send because it may report before its verdict
static bool echo_heard(struct echo *e, uint8_t pct)
{
	e->armed = e->armed && e->pct == pct && k_uptime_get_32() - e->at < CYBT_ECHO_MS;
	return e->armed;
}

static void forget_phone(void)
{
	g_phone_vol = 0xFFU;
	g_phone_echo.armed = false;
}

static void volume_reply(bool acked)
{
	if (g_vol_cmd_pending || acked != g_abs_vol_acked) g_vol_sync_dirty = true;
	g_vol_cmd_pending = false;
	g_abs_vol_acked = acked;
}

// the live tags stay, a level on its way to the controller may still be answered on the next channel
static void drop_volume(void)
{
	volume_reply(false);
	g_vol_tag = g_vol_run.tag = 0U;
	g_headset_pct = g_vol_sent_pct = 0xFFU;
	g_headset_echo.armed = false;
	++g_headset_epoch;
}

// zero while the controller may still answer every one of them
static uint8_t new_tag(void)
{
	const uint32_t now = k_uptime_get_32();

	// a verdict that got lost must not hold its tag for ever
	if (now - g_vol_tag_ms >= CYBT_TAG_MS) memset(g_vol_live, 0, sizeof(g_vol_live));
	for (unsigned i = 0U; i < 255U; ++i) {
		if (!++g_vol_seq) ++g_vol_seq;
		if (g_vol_live[g_vol_seq / 32U] & BIT(g_vol_seq % 32U)) continue;
		g_vol_live[g_vol_seq / 32U] |= BIT(g_vol_seq % 32U);
		g_vol_tag_ms = now;
		return g_vol_seq;
	}
	return 0U;
}

static void tag_done(uint8_t tag, bool taken)
{
	// a controller that names no tag never brings one back
	if (!tag) memset(g_vol_live, 0, sizeof(g_vol_live));
	g_vol_live[tag / 32U] &= ~BIT(tag % 32U);
	// one that waited fails while the one before it goes on, but the headset takes them in order
	if (tag && tag != g_vol_run.tag && !(tag == g_vol_tag && taken)) return;
	g_vol_run.tag = tag && tag != g_vol_tag ? g_vol_tag : 0U;
	g_vol_run.pct = g_vol_sent_pct;
	g_vol_run.commanded = false;
}

// after a command of the headset its notice of the level we had on the air does not count, one after a turn does
// a headset may round to steps of its own, by as much as sp1_dial_taps lets pass
static bool crossed_notice(uint8_t pct)
{
	return g_vol_run.tag && g_vol_run.commanded && k_uptime_get_32() - g_vol_tag_ms < CYBT_TAG_MS &&
	       pct <= g_vol_run.pct + 3U && g_vol_run.pct <= pct + 3U;
}

static void reset_avrcp(void)
{
	drop_volume();
	// v2 reports every control channel itself, they outlive an audio link
	if (g_cybt.v2 && g_ready) return;
	g_ct = (struct cybt_ct_session){0};
	g_ct_requested = false;
	g_tg_connected = false;
	g_tg_handle = 0U;
	forget_phone();
}

// nothing of one headset link may carry over to the next
static void drop_link(void)
{
	g_start_armed = g_control_armed = false;
	g_codec = CODEC_UNKNOWN;
	reset_avrcp();
}

static bool audio_connected(void)
{
	return cybt_audio_up(g_cybt.state);
}

static bool due(uint32_t at) { return (int32_t)(k_uptime_get_32() - at) >= 0; }

static int uart_send_bytes(const uint8_t *buf, size_t len)
{
	if (g_cybt.state == CYBT_STATE_OFF || g_loading) return -ENODEV;
	return sp1_hciuart_send(buf, len, CYBT_SEND_MS);
}

static int send_frame(uint16_t opcode, const void *payload, uint16_t len)
{
	uint8_t tx[CYBT_HDR_LEN + 2U + CYBT_MAX_BOND_LEN];
	const size_t n = cybt_encode_frame(opcode, payload, len, tx, sizeof(tx));

	return n ? uart_send_bytes(tx, n) : -EINVAL;
}

// dual-role builds keep the target role up; never send 0x1101 on tg builds
static void request_controller(void)
{
	if (!audio_connected() || g_ct.connected || g_ct_requested ||
	    cybt_caps_has_group(&g_caps, CYBT_GROUP_AVRC_TARGET)) return;
	uint8_t tx[CYBT_HDR_LEN + 6], addr[6];
	for (size_t i = 0; i < 6; ++i) addr[i] = g_cybt.peer_bda[5 - i];
	int n = cybt_avrc_ct_connect(&g_caps, addr, tx, sizeof(tx));
	if (n > 0) {
		g_ct_requested = true;
		(void)uart_send_bytes(tx, (size_t)n);
	}
}

static void arm_start(uint32_t delay_ms)
{
	g_start_armed = true;
	g_start_due_ms = k_uptime_get_32() + delay_ms;
}

// the bonded headset first, then an inquiry that prefers a zone over other sinks
static int find_step(void)
{
	if (g_find_bonded) {
		g_find_bonded = false;
		return send_connect_ex(cybt_headset(&g_cybt), true);
	}
	return send_inquiry_now();
}

// nothing left to try, unlike a search the user ended this one is reported
static void find_over(void)
{
	sp1_cybt_stop_find();
	// past the last retry, so the poll does not report it again
	g_retries = CYBT_RETRIES + 1U;
	g_event = SP1_CYBT_GONE;
}

static void find_next(void)
{
	if (due(g_find_deadline_ms)) {
		find_over();
		return;
	}
	const int idx = cybt_next_sink(&g_cybt, g_find_bad[0], g_find_bad_n);

	if (idx >= 0) (void)send_connect_now(g_cybt.scan_results[idx].bda);
	else (void)send_inquiry_now();
}

static void forget_retry(void)
{
	g_find_once_valid = g_find_retry_ok = g_find_retry_pending = false;
}

static void find_failed(void)
{
	// retry once after a short backoff if discover_req refused right after cancelling inquiry
	if (g_find_retry_ok && (!g_find_once_valid || memcmp(g_find_once, g_cybt.peer_bda, 6U) != 0) &&
	    g_cybt.state == CYBT_STATE_IDLE && !due(g_find_deadline_ms)) {
		memcpy(g_find_once, g_cybt.peer_bda, 6U);
		g_find_once_valid = true;
		g_find_retry_ok = false;
		g_find_retry_pending = true;
		g_retry_ms = k_uptime_get_32() + 400U;
		return;
	}
	forget_retry();
	if (g_find_bad_n == ARRAY_SIZE(g_find_bad)) {
		find_over();
		return;
	}
	memcpy(g_find_bad[g_find_bad_n++], g_cybt.peer_bda, 6U);
	find_next();
}

static void headset_missed(void)
{
	g_auto_disc_ms = k_uptime_get_32();
	if (g_find) find_failed();
}

static void close_phone_window(void)
{
	const uint8_t off = 0U;

	g_auto_phone_disc = false;
	if (!g_phone_pair) return;
	g_phone_pair = false;
	(void)send_frame(SP1_CMD_SET_SCAN, &off, 1U);
}

static bool from_headset(const uint8_t *bda)
{
	const uint8_t *bonded = cybt_headset(&g_cybt);

	return !memcmp(bda, g_cybt.peer_bda, 6U) || (bonded && !memcmp(bda, bonded, 6U));
}

static void note_failure(const cybt_frame_t *frame)
{
	const uint8_t *p = frame->payload;
	int16_t status = 0;

	switch (frame->opcode) {
	case CYBT_EVT_AUDIO_NO_SERVICE:
	case CYBT_EVT_AUDIO_FAILED:
		g_last_err_op = frame->opcode;
		g_last_status = frame->stored ? p[0] : 0xFF;
		g_last_stage = (frame->opcode == CYBT_EVT_AUDIO_FAILED && frame->stored >= 2U) ? p[1] : 0U;
		g_find_retry_ok = (frame->opcode == CYBT_EVT_AUDIO_FAILED && g_last_stage == 1U);
		return;
	case CYBT_EVT_AUDIO_STATUS:
		if (frame->stored) status = p[0];
		break;
	case CYBT_EVT_AUDIO_CONNECTED:
		if (frame->stored >= 9U && from_headset(p)) status = p[8];
		break;
	case CYBT_EVT_PAIRING_COMPLETE:
		if (frame->stored >= 7U && from_headset(p)) status = p[6];
		break;
	default:
		break;
	}
	if (!status) return;
	g_last_err_op = frame->opcode;
	g_last_status = status;
	g_last_stage = 0U;
}

// controller channels: ct is the headset and takes the volume, tg is the phone and takes the buttons
static void on_v2_avrc(const struct cybt_avrc_evt *evt)
{
	const bool headset = g_ct.connected && evt->handle == g_ct.handle;
	const bool phone = g_tg_connected && evt->handle == g_tg_handle;

	switch (evt->kind) {
	case CYBT_AVRC_EVT_CT_CONNECTED:
		if (evt->status) break;
		// it may replace the last one without an end in between
		drop_volume();
		g_ct = (struct cybt_ct_session){ .connected = true, .handle = evt->handle };
		g_vol_sync_dirty = true;
		break;
	case CYBT_AVRC_EVT_CT_DISCONNECTED:
		if (!headset) break;
		g_ct = (struct cybt_ct_session){0};
		drop_volume();
		break;
	case CYBT_AVRC_EVT_CT_STATUS:
		if (evt->status == CYBT_STATUS_IN_PROGRESS) break;
		tag_done(evt->tag, evt->status == CYBT_STATUS_SUCCESS);
		// a level that waited its turn may be answered after we stopped waiting
		if (g_vol_sent_pct > 100U) break;
		// one for an older level says nothing about this one, an older controller names none
		if (evt->tag && evt->tag != g_vol_tag) break;
		g_vol_tag = 0U;
		if (evt->status == CYBT_STATUS_SUCCESS && g_ct.connected) {
			// the headset answers in order, so it stands at this level and not at one heard before the verdict
			g_headset_pct = g_vol_sent_pct;
			if (g_on_taken) g_on_taken(g_vol_sent_pct);
		} else {
			g_headset_echo.armed = false;
		}
		volume_reply(evt->status == CYBT_STATUS_SUCCESS && g_ct.connected);
		break;
	case CYBT_AVRC_EVT_TG_CONNECTED:
		if (evt->status) break;
		g_tg_connected = true;
		if (!++g_tg_link) ++g_tg_link;
		g_tg_handle = evt->handle;
		g_tg_gen = evt->tag;
		forget_phone();
		break;
	case CYBT_AVRC_EVT_TG_DISCONNECTED:
		if (!phone) break;
		g_tg_connected = false;
		g_tg_handle = 0U;
		forget_phone();
		break;
	case CYBT_AVRC_EVT_TG_VOLUME_LEVEL: {
		const uint8_t pct = MIN(evt->volume, 100U);

		if (!phone || echo_heard(&g_phone_echo, pct)) break;
		const uint8_t was = g_phone_vol;

		// a phone that opens with zero has not told its level yet, the next one is still its first
		if (was > 100U && !pct) break;
		g_phone_vol = pct;
		if (g_on_phone_vol) g_on_phone_vol(was, pct);
		break;
	}
	case CYBT_AVRC_EVT_TG_STATUS:
		// a phone that never spoke keeps its first reading special, that one may only turn down
		if (!g_tg_connected || evt->status != CYBT_STATUS_SUCCESS || evt->volume > 100U || g_phone_vol > 100U) break;
		echo_arm(&g_phone_echo, evt->volume);
		g_phone_vol = evt->volume;
		break;
	case CYBT_AVRC_EVT_CT_VOLUME_LEVEL: {
		const uint8_t pct = MIN(evt->volume, 100U);

		if (!headset) break;
		// a command is never an echo, whatever level it names
		if (evt->command) {
			g_headset_echo.armed = false;
			g_vol_run.commanded = true;
		} else if (echo_heard(&g_headset_echo, pct) || crossed_notice(pct)) {
			break;
		}
		g_headset_pct = pct;
		if (g_on_dial) g_on_dial(pct, evt->command);
		break;
	}
	case CYBT_AVRC_EVT_TG_PLAY:
	case CYBT_AVRC_EVT_TG_STOP:
	case CYBT_AVRC_EVT_TG_PAUSE:
	case CYBT_AVRC_EVT_TG_NEXT_TRACK:
	case CYBT_AVRC_EVT_TG_PREVIOUS_TRACK:
		if (headset && g_on_tg_media) g_on_tg_media(evt->opcode);
		break;
	default:
		break;
	}
}

static int send_delay(void)
{
	uint8_t arg[2];

	cybt_wr16(arg, g_delay);
	return send_frame(SP1_CMD_SNK_DELAY_REPORT, arg, sizeof(arg));
}

static void on_ready(void)
{
	if (g_on_ble) g_on_ble(0U, NULL, 0U);
	cybt_caps_reset(&g_caps);
	g_ready = g_connect_after_inq = g_src_cancelled = g_auto_phone_disc = false;
	g_cancel_inq_due_ms = 0U;
	drop_link();
	memset(g_vol_live, 0, sizeof(g_vol_live));
	(void)send_frame(CYBT_CMD_MISC_GET_VERSION, NULL, 0U);
	if (g_cybt.v2) {
		const uint8_t any[6] = {0};

		for (uint8_t i = 0U; i < 2U; ++i) {
			if (g_cybt.peer_ok & BIT(i)) (void)send_frame(CYBT_CMD_PUSH_BOND, g_cybt.peer[i], CYBT_PEER_LEN);
		}
		(void)send_frame(CYBT_CMD_AVRC_TG_CONNECT, any, sizeof(any));
	} else if (g_cybt.bond.valid) {
		uint8_t tx[CYBT_HDR_LEN + 2U + CYBT_MAX_BOND_LEN];
		const size_t n = cybt_encode_push_bond(&g_cybt.bond, tx, sizeof(tx));

		if (n > 0U) (void)uart_send_bytes(tx, n);
	}
	g_ready = true;
	g_ready_ms = g_retry_ms = k_uptime_get_32();
	g_retries = 0U;
	if (g_cybt.v2) {
		(void)send_delay();
		(void)send_frame(SP1_CMD_SRC_SET_CODEC, &g_src_codec, 1U);
	}
	g_find_bonded_page = g_connect_bonded = false;
	// nobody can find us otherwise, a known phone only needs the page scan
	if (g_phone_pair) {
		// the stock image came up instead and has no phone side
		if (sp1_cybt_phone_pair()) g_phone_pair = false;
	} else if (g_cybt.v2 && !(g_cybt.peer_ok & BIT(CYBT_PEER_PHONE))) {
		g_auto_phone_disc = cybt_headset(&g_cybt) != NULL;
		g_auto_disc_ms = g_ready_ms + CYBT_HEADSET_FIRST_MS;
		if (!g_auto_phone_disc) (void)open_phone(false);
	}
	if (g_find) {
		// loading the image must not eat into the search
		g_find_deadline_ms = k_uptime_get_32() + CYBT_FIND_MS;
		g_find_bonded = cybt_headset(&g_cybt) != NULL;
		(void)find_step();
	} else if (g_pending_connect && cybt_headset(&g_cybt)) {
		(void)send_connect_now(cybt_headset(&g_cybt));
	} else if (g_pending_scan) {
		(void)send_inquiry_now();
	}
	g_pending_scan = g_pending_connect = false;
}

static void on_version(const cybt_frame_t *frame)
{
	(void)cybt_caps_parse_version(&g_caps, frame->payload, frame->stored);
	if (audio_connected()) g_vol_sync_dirty = true;
	if (g_cybt.v2) return;
	if (!cybt_caps_has_group(&g_caps, CYBT_GROUP_AVRC_CONTROLLER)) {
		g_ct = (struct cybt_ct_session){0};
		g_ct_requested = false;
	} else if (g_ct.connected) {
		(void)send_avrcp_handle_cmd(CYBT_CMD_AVRC_CT_GET_PLAY_STATUS);
	}
}

static void on_stats(const cybt_frame_t *frame)
{
	if (frame->stored < BTV2_EVT_STATS_LEN) return;
	const uint8_t *p = frame->payload;
	const unsigned key = irq_lock();

	g_stats = (sp1_cybt_stats_t){
		.seq = g_stats.seq + 1U,
		.rx_pkts = btv2_rd_le32(p + 0),
		.tx_sent = btv2_rd_le32(p + 4),
		.tx_drops = btv2_rd_le32(p + 8),
		.xoff_hits = btv2_rd_le32(p + 12),
		.codec = p[32],
		.rate = p[33],
		.flags = p[34],
		.bp = p[35],
		.role = { p[BTV2_STATS_ROLES], p[BTV2_STATS_ROLES + 2U] },
		.switched = { p[BTV2_STATS_ROLES + 1U], p[BTV2_STATS_ROLES + 3U] },
		.snk_gap_ms = btv2_rd_le16(p + BTV2_STATS_SNK_GAP),
	};
	irq_unlock(key);
	// without a link the controller still reports the codec of the last one
	if (!audio_connected()) return;
	const bool was = sp1_cybt_js51();

	g_codec = p[34] & 2U ? CODEC_XQ : CODEC_JS51;
	if (sp1_cybt_js51() != was) g_vol_sync_dirty = true;
}

static void on_stock_tg(const struct cybt_avrc_evt *evt)
{
	switch (evt->kind) {
	case CYBT_AVRC_EVT_TG_CONNECTED:
		g_tg_connected = true;
		g_tg_handle = evt->handle;
		if (audio_connected()) g_vol_sync_dirty = true;
		break;
	case CYBT_AVRC_EVT_TG_DISCONNECTED:
		g_tg_connected = false;
		g_tg_handle = 0U;
		volume_reply(false);
		break;
	case CYBT_AVRC_EVT_TG_VOLUME_LEVEL:
		volume_reply(true);
		if (g_on_tg_vol_pct) g_on_tg_vol_pct(MIN(evt->volume, 100U));
		break;
	case CYBT_AVRC_EVT_TG_PLAY:
	case CYBT_AVRC_EVT_TG_STOP:
	case CYBT_AVRC_EVT_TG_PAUSE:
	case CYBT_AVRC_EVT_TG_NEXT_TRACK:
	case CYBT_AVRC_EVT_TG_PREVIOUS_TRACK:
		if (g_on_tg_media) g_on_tg_media(evt->opcode);
		break;
	case CYBT_AVRC_EVT_TG_STATUS:
		if (g_vol_cmd_pending && evt->status != CYBT_STATUS_IN_PROGRESS)
			volume_reply(evt->status == CYBT_STATUS_SUCCESS && g_tg_connected);
		break;
	default:
		break;
	}
}

static void on_stock_ct(const struct cybt_avrc_evt *evt)
{
	const bool up = audio_connected();

	if (evt->kind == CYBT_AVRC_EVT_CT_CONNECTED || evt->kind == CYBT_AVRC_EVT_CT_DISCONNECTED ||
	    (evt->kind == CYBT_AVRC_EVT_CT_STATUS && evt->status > CYBT_STATUS_IN_PROGRESS))
		g_ct_requested = false;
	if ((up || g_cybt.state == CYBT_STATE_CONNECTING) && cybt_ct_apply(&g_ct, g_cybt.peer_bda, evt) && up) {
		g_vol_sync_dirty = true;
		(void)send_avrcp_handle_cmd(CYBT_CMD_AVRC_CT_GET_PLAY_STATUS);
	}
	if (evt->kind == CYBT_AVRC_EVT_CT_DISCONNECTED && !g_ct.connected && !g_tg_connected) volume_reply(false);
	if (evt->kind == CYBT_AVRC_EVT_CT_STATUS && g_vol_cmd_pending && evt->status != CYBT_STATUS_IN_PROGRESS)
		volume_reply(evt->status == CYBT_STATUS_SUCCESS && (g_ct.connected || g_tg_connected));
}

// a link closes the window once the phone holds its handle, the headset never does
static bool phone_arrived(const cybt_frame_t *frame)
{
	if (frame->opcode == CYBT_EVT_AUDIO_CONNECTED)
		return frame->stored >= 10U && g_cybt.phone.linked && g_cybt.phone.handle == cybt_rd16(frame->payload + 6);
	return frame->opcode == CYBT_EVT_PAIRING_COMPLETE && frame->stored >= 7U && !frame->payload[6] &&
	       !from_headset(frame->payload);
}

static void on_rx_frame(const cybt_frame_t *frame)
{
	cybt_ctx_t *c = &g_cybt;
	const uint8_t group = (uint8_t)(frame->opcode >> 8);

	c->v2 = g_v2;
	g_last_opcode = frame->opcode;
	if (frame->opcode == CYBT_EVT_MISC_VERSION) {
		on_version(frame);
		return;
	}
	if (c->v2 && group == CYBT_GROUP_GATT) {
		if (g_on_ble) g_on_ble(frame->opcode, frame->payload, frame->stored);
		return;
	}
	if (c->v2 && frame->opcode == SP1_EVT_STATS) {
		on_stats(frame);
		return;
	}
	if (group == CYBT_GROUP_AVRC_TARGET || group == CYBT_GROUP_AVRC_CONTROLLER) {
		struct cybt_avrc_evt evt;

		if (cybt_avrc_decode_event(frame->opcode, frame->payload, frame->stored, &evt) != CYBT_OK) return;
		// stock answers every other command this way too
		if (evt.kind == CYBT_AVRC_EVT_CT_STATUS && evt.status != CYBT_STATUS_IN_PROGRESS && (c->v2 || g_vol_cmd_pending)) {
			++g_vol_rx;
			g_vol_status = evt.status;
		}
		if (c->v2) on_v2_avrc(&evt);
		else if (group == CYBT_GROUP_AVRC_TARGET) on_stock_tg(&evt);
		else on_stock_ct(&evt);
		return;
	}

	cybt_state_t prev_state = c->state;
	const uint16_t prev_handle = c->audio_handle;

	cybt_core_handle_frame(c, frame);
	note_failure(frame);
	if (c->v2 && phone_arrived(frame)) close_phone_window();
	if (g_src_cancelled && frame->opcode == CYBT_EVT_AUDIO_CONNECTED && c->state == CYBT_STATE_CONNECTED) {
		uint8_t tx[8];

		(void)uart_send_bytes(tx, cybt_encode_disconnect(c->audio_handle, tx, sizeof(tx)));
		c->audio_handle = 0U;
		c->state = prev_state == CYBT_STATE_SCANNING ? CYBT_STATE_SCANNING : CYBT_STATE_IDLE;
	}

	if (c->state == CYBT_STATE_IDLE && prev_state != CYBT_STATE_IDLE) {
		g_find_bonded_page = false;
		if (cybt_audio_up(prev_state)) {
			drop_link();
			g_vol_sync_dirty = true;
			if (c->disconnected) g_event = SP1_CYBT_LOST;
			c->disconnected = false;
		}
		g_retry_ms = k_uptime_get_32() + CYBT_RETRY_MS;
		if (prev_state == CYBT_STATE_CONNECTING) headset_missed();
	}
	if (frame->opcode == CYBT_EVT_INQUIRY_COMPLETE) {
		g_cancel_inq_due_ms = 0U;
		if (g_connect_after_inq) (void)start_connect();
		// a refused scan is tried again from the poll, asking right away would spin on the port
		else if (g_find && prev_state == CYBT_STATE_SCANNING && !(frame->stored && frame->payload[0])) find_next();
	} else if (frame->opcode == CYBT_EVT_INQUIRY_RESULT && g_find && c->state == CYBT_STATE_SCANNING && !g_connect_after_inq) {
		const int idx = cybt_next_sink(c, g_find_bad[0], g_find_bad_n);

		// any other sink waits until the whole inquiry had a chance to turn up a better one
		if (idx >= 0 && cybt_sink_rank(&c->scan_results[idx], cybt_headset(c)) > 1U) find_next();
	}
	// auto changes the codec of the open stream, which only shows as a stop and a start on the same handle
	// a headset that turns xq down before the first link is up only shows as a connect that takes longer
	if (frame->opcode == CYBT_EVT_AUDIO_CONNECTED && frame->stored >= 8U && c->state == CYBT_STATE_CONNECTED &&
	    cybt_rd16(frame->payload + 6) == c->audio_handle) {
		g_codec = CODEC_UNKNOWN;
		if (g_auto_stream && !c->streaming_req) {
			g_start_tries = 0U;
			arm_start(CYBT_START_PREROLL_MS);
		}
	}
	if (frame->opcode == CYBT_EVT_AUDIO_CONNECTED && c->state == CYBT_STATE_CONNECTED &&
	    (prev_state != CYBT_STATE_CONNECTED || prev_handle != c->audio_handle)) {
		g_vol_sync_dirty = true;
		g_find = g_find_bonded_page = g_connect_after_inq = false;
		g_auto_disc_ms = k_uptime_get_32();
		g_retries = g_start_tries = 0U;
		if (g_auto_stream) arm_start(CYBT_START_PREROLL_MS);
		if (c->v2) {
			g_control_armed = true;
			g_control_due_ms = k_uptime_get_32() + CYBT_CONTROL_DELAY_MS;
		} else if (g_ct.connected) {
			(void)send_avrcp_handle_cmd(CYBT_CMD_AVRC_CT_GET_PLAY_STATUS);
		}
	}
	// failures only count in a row, a long link must not use up its retries
	if (c->state == CYBT_STATE_STREAMING) g_start_tries = 0U;
	// the link is fine but the stream did not start
	if (c->v2 && frame->opcode == CYBT_EVT_AUDIO_FAILED && c->state == CYBT_STATE_CONNECTED) {
		c->streaming_req = false;
		if (g_auto_stream && g_start_tries < CYBT_START_TRIES) arm_start(CYBT_START_RETRY_MS);
	}
	if (frame->opcode == CYBT_EVT_DEVICE_STARTED) on_ready();
}

int sp1_cybt_init(void)
{
	size_t n;

	cybt_core_init(&g_cybt);
	cybt_caps_reset(&g_caps);
	g_cybt.v2 = sp1_hcd_store(&n) != NULL;
	sp1_board_bt_reset(true);
	const int err = sp1_hciuart_init();

	if (err) return err;
	k_thread_create(&g_link_thread, g_link_stack, K_THREAD_STACK_SIZEOF(g_link_stack), link_thread,
			NULL, NULL, NULL, LINK_PRIO, 0, K_NO_WAIT);
	k_thread_name_set(&g_link_thread, "btlink");
	return 0;
}

void sp1_cybt_set_enabled(bool enable)
{
	if (enable == g_power) return;
	size_t n;

	if (!enable && audio_connected()) g_vol_sync_dirty = true;
	const unsigned key = irq_lock();

	// reset holds the controller silent from here on, the link thread catches up on its own
	sp1_board_bt_reset(true);
	sp1_board_bt_csn(false);
	ring_buf_reset(&g_ctl_rb);
	g_power = enable;
	if (enable) g_loading = true;
	(void)atomic_inc(&g_epoch);
	irq_unlock(key);

	g_ready = false;
	if (g_on_ble) g_on_ble(0U, NULL, 0U);
	cybt_core_power_off(&g_cybt);
	cybt_caps_reset(&g_caps);
	drop_link();
	g_last_opcode = 0U;
	g_pending_scan = g_pending_connect = g_find = g_connect_after_inq = false;
	g_src_cancelled = g_auto_phone_disc = false;
	g_cancel_inq_due_ms = 0U;
	g_last_err_op = 0U;
	g_last_status = g_vol_status = -1;
	g_vol_tx = g_vol_rx = 0U;
	g_phone_page = g_phone_pair = false;
	g_started_ms = k_uptime_get_32();
	g_event = SP1_CYBT_NONE;
	if (enable) {
		g_cybt.v2 = !g_failed && sp1_hcd_store(&n) != NULL;
		cybt_core_power_on(&g_cybt);
	}
	sp1_hciuart_kick();
}

static bool take_frame(cybt_frame_t *frame)
{
	uint16_t head[2];
	const unsigned key = irq_lock();
	const bool have = ring_buf_get(&g_ctl_rb, (uint8_t *)head, sizeof(head)) == sizeof(head);

	if (have) {
		frame->opcode = head[0];
		frame->len = frame->stored = head[1];
		(void)ring_buf_get(&g_ctl_rb, frame->payload, head[1]);
	}
	irq_unlock(key);
	return have;
}

// the phone waits for the headset, two pages at once would starve the one that matters
static bool headset_first(void)
{
	if (g_find || cybt_searching(g_cybt.state)) return true;
	return g_auto_stream && cybt_headset(&g_cybt) && !audio_connected() &&
	       k_uptime_get_32() - g_ready_ms < CYBT_HEADSET_FIRST_MS;
}

static void phone_poll(void)
{
	if (g_phone_pair && due(g_phone_pair_ms)) g_phone_pair = false;
	if (g_auto_phone_disc && due(g_auto_disc_ms)) (void)open_phone(false);
	if (!g_phone_page || headset_first()) return;
	g_phone_page = false;
	if (!g_cybt.phone.linked && (g_cybt.peer_ok & BIT(CYBT_PEER_PHONE))) {
		(void)send_frame(SP1_CMD_SNK_CONNECT, g_cybt.peer[CYBT_PEER_PHONE] + 1, 6U);
	}
}

// a controller that never comes up must not leave a pairing waiting for ever
static void boot_poll(void)
{
	if (g_loading || !sp1_cybt_pair_pending()) {
		g_started_ms = k_uptime_get_32();
	} else if (k_uptime_get_32() - g_started_ms >= CYBT_STARTED_MS) {
		g_phone_pair = false;
		if (g_find) find_over();
	}
}

static void headset_poll(void)
{
	if (g_cybt.state != CYBT_STATE_IDLE || !g_auto_stream || g_find || !cybt_headset(&g_cybt) || !due(g_retry_ms)) return;
	if (g_retries < (g_cybt.v2 ? CYBT_RETRIES : 1U)) {
		++g_retries;
		(void)send_connect_now(cybt_headset(&g_cybt));
	} else if (g_cybt.v2 && g_retries == CYBT_RETRIES) {
		++g_retries;
		g_event = SP1_CYBT_GONE;
	}
}

void sp1_cybt_poll(void)
{
	static cybt_frame_t frame;

	if (g_cybt.state == CYBT_STATE_OFF) return;
	if (g_cybt.state == CYBT_STATE_CONNECTING) {
		const uint32_t limit = g_find_bonded_page ? CYBT_PAIR_BOND_MS : CYBT_CONNECT_TIMEOUT_MS;

		if ((k_uptime_get_32() - g_connect_start_ms) >= limit) {
			g_find_bonded_page = false;
			g_cybt.streaming_req = false;
			g_src_cancelled = true;
			g_cybt.state = CYBT_STATE_IDLE;
			g_retry_ms = k_uptime_get_32() + CYBT_RETRY_MS;
			if (g_cybt.v2) (void)send_frame(SP1_CMD_SRC_DISCONNECT, NULL, 0U);
			headset_missed();
		}
	}
	while (g_cybt.state != CYBT_STATE_OFF && take_frame(&frame)) on_rx_frame(&frame);
	if (!g_ready) {
		boot_poll();
		return;
	}
	if (g_cancel_inq_due_ms && due(g_cancel_inq_due_ms)) {
		g_cancel_inq_due_ms = 0U;
		if (g_cybt.state == CYBT_STATE_SCANNING) g_cybt.state = CYBT_STATE_IDLE;
	}
	if (g_connect_after_inq) {
		if (due(g_connect_due_ms)) (void)start_connect();
	} else if (g_find && ((g_cybt.state == CYBT_STATE_SCANNING && due(g_find_deadline_ms)) ||
			      (g_cybt.state == CYBT_STATE_IDLE && due(g_retry_ms)))) {
		if (g_find_retry_pending && g_cybt.state == CYBT_STATE_IDLE) {
			g_find_retry_pending = false;
			if (due(g_find_deadline_ms)) find_over();
			else (void)send_connect_now(g_find_once);
		} else {
			find_next();
		}
	}
	if (g_vol_cmd_pending && k_uptime_get_32() - g_vol_sent_ms >= CYBT_VOL_WAIT_MS) {
		volume_reply(false);
	}
	if (g_control_armed && due(g_control_due_ms)) {
		g_control_armed = false;
		if (!g_ct.connected && audio_connected()) (void)send_frame(CYBT_CMD_AVRC_CT_CONNECT, g_cybt.peer_bda, 6U);
	}
	if (g_start_armed) {
		if (g_cybt.state != CYBT_STATE_CONNECTED || g_cybt.streaming_req || !g_auto_stream) {
			g_start_armed = false;
		} else if (due(g_start_due_ms)) {
			++g_start_tries;
			(void)sp1_cybt_start_stream();
		}
	}
	headset_poll();
	if (g_cybt.v2) phone_poll();
}

static int send_inquiry_now(void)
{
	uint8_t tx[16];
	size_t n = cybt_encode_inquiry(true, tx, sizeof(tx));

	if (n == 0U) {
		return -EINVAL;
	}
	g_connect_after_inq = false;
	g_cancel_inq_due_ms = 0U;
	g_cybt.scan_count = 0U;
	g_cybt.state = CYBT_STATE_SCANNING;
	return uart_send_bytes(tx, n);
}

static int stop_inquiry(void)
{
	uint8_t tx[8];
	const size_t n = cybt_encode_inquiry(false, tx, sizeof(tx));
	const uint32_t at = k_uptime_get_32() + CYBT_STOP_SCAN_MS;

	g_cancel_inq_due_ms = at ? at : 1U;
	return n ? uart_send_bytes(tx, n) : -EINVAL;
}

// inquiry and page share the radio, so the page waits until the controller has finished the scan
static int send_connect_ex(const uint8_t bda[6], bool bonded)
{
	memcpy(g_connect_bda, bda, sizeof(g_connect_bda));
	g_connect_bonded = bonded;
	if (g_cybt.state != CYBT_STATE_SCANNING) return start_connect();
	g_connect_after_inq = true;
	g_connect_due_ms = k_uptime_get_32() + CYBT_STOP_SCAN_MS;
	return stop_inquiry();
}

static int send_connect_now(const uint8_t bda[6])
{
	return send_connect_ex(bda, false);
}

static int start_connect(void)
{
	const bool bonded = g_connect_bonded;

	g_connect_bonded = false;
	if (g_find && due(g_find_deadline_ms)) {
		find_over();
		return -ETIMEDOUT;
	}
	uint8_t tx[16];
	const size_t n = cybt_encode_connect_i2s(g_connect_bda, tx, sizeof(tx));

	g_connect_after_inq = false;
	g_cancel_inq_due_ms = 0U;
	if (n == 0U) {
		return -EINVAL;
	}
	g_src_cancelled = false;
	g_find_bonded_page = bonded;
	g_find_retry_ok = g_find_retry_pending = false;
	drop_link();
	memcpy(g_cybt.peer_bda, g_connect_bda, 6U);
	g_cybt.state = CYBT_STATE_CONNECTING;
	g_connect_start_ms = k_uptime_get_32();
	return uart_send_bytes(tx, n);
}

static int idle(void)
{
	if (g_cybt.state == CYBT_STATE_OFF) return -ENODEV;
	return audio_connected() || g_cybt.state == CYBT_STATE_CONNECTING ? -EBUSY : 0;
}

int sp1_cybt_scan(void)
{
	const int err = idle();

	if (err) return err;
	if (!g_ready) {
		g_pending_scan = true;
		return 0;
	}
	if (g_cybt.state == CYBT_STATE_SCANNING) return 0;
	return send_inquiry_now();
}

int sp1_cybt_connect_headset(void)
{
	const uint8_t *bda = cybt_headset(&g_cybt);

	if (!bda) return -ENOENT;
	const int err = idle();

	if (err) return err;
	// a link that is still starting connects on its own once it is up
	g_retries = 0U;
	g_retry_ms = k_uptime_get_32();
	if (g_auto_stream) return 0;
	g_pending_connect = !g_ready;
	return g_ready ? send_connect_now(bda) : 0;
}

int sp1_cybt_pair_first(void)
{
	const int err = idle(), idx = cybt_next_sink(&g_cybt, NULL, 0U);

	if (err) return err;
	return idx >= 0 && g_ready ? send_connect_now(g_cybt.scan_results[idx].bda) : -ENOENT;
}

int sp1_cybt_auto_pair(void)
{
	g_src_cancelled = false;
	const int err = idle();

	if (err) return err;
	g_find = true;
	g_find_bad_n = 0U;
	forget_retry();
	g_find_deadline_ms = k_uptime_get_32() + CYBT_FIND_MS;
	g_find_bonded = cybt_headset(&g_cybt) != NULL;
	return g_ready ? find_step() : 0;
}

void sp1_cybt_stop_find(void)
{
	g_find = g_find_bonded_page = g_connect_bonded = g_connect_after_inq = g_find_retry_pending = false;
	if (g_cybt.state == CYBT_STATE_CONNECTING) g_src_cancelled = true;
	if (g_ready && g_cybt.state == CYBT_STATE_SCANNING) (void)stop_inquiry();
}

int sp1_cybt_disconnect(void)
{
	if (!audio_connected()) return -ENOTCONN;
	if (g_ct.seeking) {
		(void)send_avrcp_handle_cmd(cybt_scrub_opcode(g_ct.forward, false));
	}
	if (g_ct.connected && !g_cybt.v2) (void)send_avrcp_handle_cmd(CYBT_CMD_AVRC_CT_DISCONNECT);
	uint8_t tx[8];
	size_t n = cybt_encode_disconnect(g_cybt.audio_handle, tx, sizeof(tx));

	(void)uart_send_bytes(tx, n);
	g_event = SP1_CYBT_CLOSED;
	g_cybt.audio_handle = 0U;
	g_cybt.streaming_req = false;
	drop_link();
	g_vol_sync_dirty = true;
	g_cybt.state = CYBT_STATE_IDLE;
	return 0;
}

int sp1_cybt_start_stream(void)
{
	if (g_cybt.state != CYBT_STATE_CONNECTED) {
		return -ENOTCONN;
	}
	uint8_t tx[16];
	size_t n = cybt_encode_start_stereo(g_cybt.audio_handle, tx, sizeof(tx));

	const int err = uart_send_bytes(tx, n);

	// nobody answers a request that never went out
	g_cybt.streaming_req = err == 0;
	g_start_armed = false;
	if (err && g_auto_stream && g_start_tries < CYBT_START_TRIES) arm_start(CYBT_START_RETRY_MS);
	return err;
}

int sp1_cybt_stop_stream(void)
{
	if (!audio_connected()) return -ENOTCONN;
	uint8_t tx[8];
	size_t n = cybt_encode_stop_stereo(g_cybt.audio_handle, tx, sizeof(tx));

	g_start_armed = false;
	g_cybt.streaming_req = false;
	return uart_send_bytes(tx, n);
}

static int send_avrcp_handle_cmd(uint16_t opcode)
{
	if (g_cybt.state == CYBT_STATE_OFF) {
		return -ENODEV;
	}
	// v2 routes transport commands to the phone whatever the handle says
	if (g_cybt.v2 && !g_tg_connected) return -ENOTCONN;
	if (!g_cybt.v2 && (!audio_connected() || !g_ct.connected)) {
		request_controller();
		return -ENOTCONN;
	}
	uint8_t tx[16];
	int n = cybt_avrc_ct_handle_cmd(&g_caps, opcode, g_cybt.v2 ? g_tg_handle : g_ct.handle, tx, sizeof(tx));

	if (n <= 0) {
		return (n == CYBT_ERR_UNSUPPORTED) ? -ENOTSUP : -EINVAL;
	}
	return uart_send_bytes(tx, (size_t)n);
}

int sp1_cybt_scrub(bool forward, bool begin)
{
	if (g_cybt.v2) return -ENOTSUP;
	if (!begin && (!g_ct.seeking || forward != g_ct.forward)) return 0;
	if (begin && g_ct.seeking) return forward == g_ct.forward ? 0 : -EBUSY;
	int err = send_avrcp_handle_cmd(cybt_scrub_opcode(forward, begin));
	if (!err) {
		g_ct.seeking = begin;
		g_ct.forward = forward;
	}
	return err;
}

int sp1_cybt_avrcp_toggle(void)
{
	if (g_cybt.v2) return g_cybt.phone.streaming ? sp1_cybt_avrcp_pause() : sp1_cybt_avrcp_play();
	int err = send_avrcp_handle_cmd(g_ct.playing ? CYBT_CMD_AVRC_CT_PAUSE : CYBT_CMD_AVRC_CT_PLAY);
	if (!err) {
		g_ct.playing = !g_ct.playing;
		(void)send_avrcp_handle_cmd(CYBT_CMD_AVRC_CT_GET_PLAY_STATUS);
	}
	return err;
}

int sp1_cybt_avrcp_play(void)  { return send_avrcp_handle_cmd(CYBT_CMD_AVRC_CT_PLAY); }
int sp1_cybt_avrcp_pause(void) { return send_avrcp_handle_cmd(CYBT_CMD_AVRC_CT_PAUSE); }
int sp1_cybt_avrcp_next(void)  { return send_avrcp_handle_cmd(CYBT_CMD_AVRC_CT_NEXT_TRACK); }
int sp1_cybt_avrcp_prev(void)  { return send_avrcp_handle_cmd(CYBT_CMD_AVRC_CT_PREVIOUS_TRACK); }

int sp1_cybt_avrcp_set_vol_pct(uint8_t pct)
{
	if (g_cybt.state == CYBT_STATE_OFF) {
		return -ENODEV;
	}
	const bool target = g_tg_connected && !g_cybt.v2;
	if (!audio_connected() || (!target && !g_ct.connected)) return -ENOTCONN;
	uint16_t handle = target ? g_tg_handle : g_ct.handle;
	uint8_t tx[16], tag = 0U;

	if (g_cybt.v2 && !(tag = new_tag())) return -EAGAIN;
	int n = cybt_avrc_ct_set_volume_pct(&g_caps, handle, pct, tag, tx, sizeof(tx));

	if (n <= 0) {
		return (n == CYBT_ERR_UNSUPPORTED) ? -ENOTSUP : -EINVAL;
	}
	int err = uart_send_bytes(tx, (size_t)n);

	if (err == 0) {
		++g_vol_tx;
		g_vol_sent_ms = k_uptime_get_32();
		g_vol_cmd_pending = true;
		g_vol_tag = tag;
		g_headset_pct = g_vol_sent_pct = pct;
		if (!g_vol_run.tag) {
			g_vol_run.tag = tag;
			g_vol_run.pct = pct;
			g_vol_run.commanded = false;
		}
		if (g_cybt.v2) echo_arm(&g_headset_echo, pct);
	}
	return err;
}

uint8_t sp1_cybt_headset_pct(void) { return g_headset_pct; }
uint32_t sp1_cybt_headset_epoch(void) { return g_headset_epoch; }
bool sp1_cybt_phone_control(void) { return g_ready && g_cybt.v2 && g_tg_connected; }
uint32_t sp1_cybt_phone_link(void) { return sp1_cybt_phone_control() ? g_tg_link : 0U; }

int sp1_cybt_tell_phone(uint8_t pct)
{
	uint8_t arg[BTV2_CMD_AVRC_VOL_LEN];

	if (!sp1_cybt_phone_control()) return -ENOTCONN;
	cybt_wr16(arg, g_tg_handle);
	arg[2] = MIN(pct, 100U);
	arg[3] = g_tg_gen;
	return send_frame(SP1_CMD_AVRC_TG_VOL_LEVEL, arg, sizeof(arg));
}

bool sp1_cybt_abs_vol_confirmed(void)
{
	return audio_connected() && g_abs_vol_acked;
}

bool sp1_cybt_vol_pending(void)
{
	return g_vol_cmd_pending;
}

bool sp1_cybt_vol_in_flight(void)
{
	return g_vol_cmd_pending || g_vol_tag;
}

sp1_cybt_event_t sp1_cybt_take_event(void)
{
	const sp1_cybt_event_t event = g_event;

	g_event = SP1_CYBT_NONE;
	return event;
}

bool sp1_cybt_take_vol_sync_dirty(void)
{
	bool dirty = g_vol_sync_dirty;

	g_vol_sync_dirty = false;
	return dirty;
}

void sp1_cybt_set_tg_cbs(void (*on_media)(uint16_t opcode),
			 void (*on_vol_pct)(uint8_t pct),
			 void (*on_phone_vol)(uint8_t was, uint8_t pct),
			 void (*on_dial)(uint8_t pct, bool command),
			 void (*on_taken)(uint8_t pct))
{
	g_on_taken = on_taken;
	g_on_dial = on_dial;
	g_on_phone_vol = on_phone_vol;
	g_on_tg_media = on_media;
	g_on_tg_vol_pct = on_vol_pct;
}

int sp1_cybt_probe_caps(void) { return send_frame(CYBT_CMD_MISC_GET_VERSION, NULL, 0U); }

const struct cybt_caps *sp1_cybt_caps(void)
{
	return &g_caps;
}

void sp1_cybt_diag(sp1_cybt_diag_t *out)
{
	*out = (sp1_cybt_diag_t){
		.rx_bytes = sp1_hciuart_bytes(),
		.frames = g_parser.frames_rx,
		.junk = g_parser.junk_bytes,
		.dropped = g_ctl_dropped,
		.last_op = g_last_opcode,
		.last_err_op = g_last_err_op,
		.last_status = g_last_status,
		.last_stage = g_last_stage,
		.vol_tx = g_vol_tx,
		.vol_rx = g_vol_rx,
		.vol_status = g_vol_status,
		.ct = g_ct.connected,
	};
}

void sp1_cybt_stats(sp1_cybt_stats_t *out)
{
	const unsigned key = irq_lock();

	*out = g_stats;
	irq_unlock(key);
}

void sp1_cybt_boot_diag(cybt_boot_diag out[2])
{
	const unsigned key = irq_lock();

	memcpy(out, g_boot, sizeof(g_boot));
	irq_unlock(key);
}

bool sp1_cybt_avrcp_has_ct(void) { return cybt_caps_has_group(&g_caps, CYBT_GROUP_AVRC_CONTROLLER); }
bool sp1_cybt_avrcp_has_tg(void) { return cybt_caps_has_group(&g_caps, CYBT_GROUP_AVRC_TARGET); }
bool sp1_cybt_avrcp_caps_valid(void) { return g_caps.valid; }

void sp1_cybt_set_auto_stream(bool on)
{
	bool rising = on && !g_auto_stream;

	g_auto_stream = on;
	if (!on) {
		g_start_armed = false;
	} else if (rising) {
		g_src_cancelled = false;
		g_retries = g_start_tries = 0U;
		g_retry_ms = k_uptime_get_32();
		if (g_cybt.state == CYBT_STATE_CONNECTED && !g_cybt.streaming_req) arm_start(CYBT_START_PREROLL_MS);
	}
}

void sp1_cybt_load_bond(const cybt_bond_t *bond)
{
	if (bond) {
		g_cybt.bond = *bond;
		g_cybt.bond_dirty = false;
	}
}

bool sp1_cybt_take_dirty_bond(cybt_bond_t *out)
{
	if (!g_cybt.bond_dirty || !out) {
		return false;
	}
	*out = g_cybt.bond;
	g_cybt.bond_dirty = false;
	return true;
}

const cybt_ctx_t *sp1_cybt_ctx(void)
{
	return &g_cybt;
}

bool sp1_cybt_load_peer(uint8_t slot, const uint8_t rec[CYBT_PEER_LEN]) { return cybt_peer_load(&g_cybt, slot, rec); }

const uint8_t *sp1_cybt_take_dirty_peer(uint8_t slot)
{
	if (!(g_cybt.peer_dirty & BIT(slot))) return NULL;
	g_cybt.peer_dirty &= (uint8_t)~BIT(slot);
	return g_cybt.peer[slot];
}

bool sp1_cybt_loading(void) { return g_loading; }

sp1_cybt_image_t sp1_cybt_image(void)
{
	size_t n;

	if (g_v2) return SP1_CYBT_IMAGE_RUNS;
	if (g_failed) return SP1_CYBT_IMAGE_FAILED;
	return sp1_hcd_store(&n) ? SP1_CYBT_IMAGE_READY : SP1_CYBT_IMAGE_NONE;
}

void sp1_cybt_image_changed(void)
{
	const bool on = g_power;

	sp1_cybt_set_enabled(false);
	g_failed = false;
	memset(g_boot, 0, sizeof(g_boot));
	sp1_cybt_set_enabled(on);
}

bool sp1_cybt_codec_known(void) { return g_cybt.v2 && audio_connected() && g_codec != CODEC_UNKNOWN; }
bool sp1_cybt_js51(void) { return sp1_cybt_codec_known() && g_codec == CODEC_JS51; }

void sp1_cybt_set_delay(uint16_t tenths_ms)
{
	if (tenths_ms == g_delay) return;
	g_delay = tenths_ms;
	if (g_ready && g_cybt.v2) (void)send_delay();
}

static int phone_ready(void)
{
	if (!IS_ENABLED(CONFIG_SP1_BT_SINK)) return -ENOTSUP;
	if (g_cybt.state == CYBT_STATE_OFF) return -ENODEV;
	return g_cybt.v2 ? 0 : -ENOTSUP;
}

int sp1_cybt_phone_connect(void)
{
	const int err = phone_ready();

	if (err) return err;
	if (!(g_cybt.peer_ok & BIT(CYBT_PEER_PHONE))) return -ENOENT;
	g_phone_page = true;
	return 0;
}

static int open_phone(bool user)
{
	const uint8_t arg[4] = { 1U, CYBT_PAIR_SECONDS, 0U, user };
	const int err = phone_ready();

	g_auto_phone_disc = false;
	if (err) return err;
	g_phone_page = false;
	g_phone_pair = true;
	g_phone_pair_ms = k_uptime_get_32() + CYBT_PAIR_SECONDS * 1000U;
	if (!g_ready) return 0;
	// the old phone would hold the one sink there is
	if (user && g_cybt.phone.linked) (void)send_frame(SP1_CMD_SNK_DISCONNECT, NULL, 0U);
	return send_frame(SP1_CMD_SET_SCAN, arg, sizeof(arg));
}

int sp1_cybt_phone_pair(void) { return open_phone(true); }

void sp1_cybt_phone_drop(void)
{
	const uint8_t arg[1] = {0};

	g_phone_page = g_phone_pair = g_auto_phone_disc = false;
	if (phone_ready() || !g_ready) return;
	(void)send_frame(SP1_CMD_SET_SCAN, arg, sizeof(arg));
	if (g_cybt.phone.linked) (void)send_frame(SP1_CMD_SNK_DISCONNECT, NULL, 0U);
}

bool sp1_cybt_phone_pairing(void) { return g_ready && g_phone_pair; }
bool sp1_cybt_pair_pending(void) { return g_cybt.state != CYBT_STATE_OFF && !g_ready && (g_find || g_phone_pair); }
int sp1_cybt_ble_cmd(uint16_t op, const uint8_t *arg, uint16_t n)
{
	return g_ready && g_cybt.v2 && cybt_caps_has_group(&g_caps, CYBT_GROUP_GATT) ? send_frame(op, arg, n) : -ENODEV;
}

void sp1_cybt_set_ble_cb(void (*on_ble)(uint16_t op, const uint8_t *data, uint16_t n)) { g_on_ble = on_ble; }

int sp1_cybt_request_stats(void) { return g_ready && g_cybt.v2 ? send_frame(SP1_CMD_GET_STATS, NULL, 0U) : -ENODEV; }
uint8_t sp1_cybt_src_codec(void) { return g_src_codec; }

int sp1_cybt_set_src_codec(uint8_t mode)
{
	if (mode > 2U) return -EINVAL;
	if (!g_ready || !g_cybt.v2) return -ENODEV;
	const int err = send_frame(SP1_CMD_SRC_SET_CODEC, &mode, 1U);

	if (err == 0) g_src_codec = mode;
	return err;
}

size_t sp1_cybt_stack_unused(void)
{
	size_t unused = 0U;

	(void)k_thread_stack_space_get(&g_link_thread, &unused);
	return unused;
}
