// the real driver on a fake kernel and port, time only moves when a test says so
#include <assert.h>
#include <errno.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#define CONFIG_SP1_BT_SINK 1
#define IS_ENABLED(x) (x)
#define BIT(n) (1U << (n))
#define MIN(a, b) ((a) < (b) ? (a) : (b))
#define ARRAY_SIZE(a) (sizeof(a) / sizeof(*(a)))
#define ARG_UNUSED(x) (void)(x)
#define K_PRIO_PREEMPT(n) (n)
#define K_NO_WAIT 0
#define K_THREAD_STACK_DEFINE(name, n) static uint8_t name[n]
#define K_THREAD_STACK_SIZEOF(s) sizeof(s)
#define RING_BUF_DECLARE(name, n) static struct ring_buf name

typedef long atomic_t, atomic_val_t;
struct k_thread { int unused; };
struct ring_buf { uint8_t data[1024]; uint32_t n; };

static uint32_t now;

static uint32_t k_uptime_get_32(void) { return now; }
static int64_t k_uptime_get(void) { return now; }
static uint32_t k_cycle_get_32(void) { return now; }
static uint32_t k_cyc_to_us_floor32(uint32_t c) { return c; }
static void k_msleep(int32_t ms) { now += (uint32_t)ms; }
static unsigned irq_lock(void) { return 0U; }
static void irq_unlock(unsigned key) { (void)key; }
static atomic_val_t atomic_get(const atomic_t *a) { return *a; }
static atomic_val_t atomic_inc(atomic_t *a) { return (*a)++; }
static uint32_t ring_buf_space_get(struct ring_buf *r) { return (uint32_t)sizeof(r->data) - r->n; }
static uint32_t ring_buf_put(struct ring_buf *r, const uint8_t *p, uint32_t n)
{
	assert(n <= ring_buf_space_get(r));
	memcpy(r->data + r->n, p, n);
	r->n += n;
	return n;
}
static uint32_t ring_buf_get(struct ring_buf *r, uint8_t *p, uint32_t n)
{
	n = MIN(n, r->n);
	memcpy(p, r->data, n);
	r->n -= n;
	memmove(r->data, r->data + n, r->n);
	return n;
}
static void ring_buf_reset(struct ring_buf *r) { r->n = 0U; }
static int k_thread_stack_space_get(struct k_thread *t, size_t *n) { (void)t; *n = 0U; return 0; }
static void k_thread_name_set(struct k_thread *t, const char *name) { (void)t; (void)name; }
#define k_thread_create(t, stack, n, entry, a, b, c, prio, opt, wait) ((void)(t), (void)(stack), (void)(entry))

#include "../fw/drivers/cybt.c"

// the decoder is not part of this build, only its answer matters
static bool jitter_full;
bool sp1_btdecode_full(bool was) { (void)was; return jitter_full; }
void sp1_btdecode_packet(const uint8_t *frame, size_t n, uint32_t now_ms) { (void)frame; (void)n; (void)now_ms; }

static struct sent { uint16_t op; uint8_t arg[8]; } sent[64];
static unsigned sends;
static int port_error;

int sp1_hciuart_send(const uint8_t *data, size_t n, uint32_t timeout_ms)
{
	(void)timeout_ms;
	assert(sends < ARRAY_SIZE(sent) && n >= CYBT_HDR_LEN);
	if (port_error) return port_error;
	sent[sends].op = cybt_rd16(data + 1);
	memcpy(sent[sends++].arg, data + CYBT_HDR_LEN, MIN(n - CYBT_HDR_LEN, sizeof(sent[0].arg)));
	return 0;
}
int sp1_hciuart_init(void) { return 0; }
static uint32_t port_baud;
int sp1_hciuart_open(uint32_t baud) { port_baud = baud; return 0; }
void sp1_hciuart_close(void) {}
int sp1_hciuart_rts_strap(bool hold_low, bool (*keep)(void)) { (void)hold_low; (void)keep; return 0; }
void sp1_hciuart_poll_close(void) {}
static size_t port_waits;
static unsigned port_reads;
size_t sp1_hciuart_read(uint8_t *dst, size_t n)
{
	n = MIN(n, port_waits);
	memset(dst, 0, n);
	port_waits -= n;
	++port_reads;
	return n;
}
void sp1_hciuart_wait(uint32_t timeout_ms) { (void)timeout_ms; }
void sp1_hciuart_kick(void) {}
uint32_t sp1_hciuart_bytes(void) { return 0U; }
void sp1_board_bt_reset(bool assert) { (void)assert; }
void sp1_board_bt_csn(bool high) { (void)high; }
const uint8_t *sp1_hcd_store(size_t *n) { static const uint8_t store[1]; *n = 1U; return store; }

// the first try is the fast one, the second must not depend on the rate change
static unsigned loads, fast_loads;
static cybt_boot_err load_result;
cybt_boot_err cybt_boot(const cybt_link *link, const uint8_t *store, size_t n, bool fast, cybt_boot_diag *diag)
{
	(void)store; (void)n;
	// a reset takes the port down and brings it back at the rate the load picked, whatever ran before
	const uint32_t rates[] = { CYBT_RUN_BAUD, fast ? CYBT_BOOT_FAST_BAUD : CYBT_BOOT_BAUD };

	for (unsigned i = 0U; i < 2U; ++i) {
		assert(link->baud(rates[i]) == 0 && port_baud == rates[i]);
		port_baud = 0U;
		const uint32_t from = now;

		assert(link->reset() == 0 && port_baud == rates[i]);
		assert(i == 0U || now - from == 62U);
	}
	++loads;
	fast_loads += fast;
	*diag = (cybt_boot_diag){ .err = (uint8_t)load_result };
	return load_result;
}

static void rx(uint16_t op, const void *payload, uint16_t n)
{
	static cybt_frame_t frame;

	frame = (cybt_frame_t){ .opcode = op, .len = n, .stored = n };
	if (n) memcpy(frame.payload, payload, n);
	on_rx_frame(&frame);
}

// through the ring instead, the next poll hands over all of them
static void queue(uint16_t op, const void *payload, uint16_t n)
{
	cybt_frame_t frame = { .opcode = op, .len = n, .stored = n };

	memcpy(frame.payload, payload, n);
	g_seen = g_epoch;
	on_link_frame(NULL, &frame);
}

static void rx1(uint16_t op, uint8_t arg) { rx(op, &arg, 1U); }

static void found(uint8_t id, uint32_t cod, int8_t rssi, const char *name)
{
	uint8_t p[48] = { id, 0, 0, 0, 0, 0, (uint8_t)cod, (uint8_t)(cod >> 8), (uint8_t)(cod >> 16), (uint8_t)rssi };
	const size_t n = strlen(name);

	p[10] = (uint8_t)(n + 1U);
	p[11] = 9U;
	memcpy(p + 12, name, n);
	rx(CYBT_EVT_INQUIRY_RESULT, p, (uint16_t)(12U + n));
}

// the controller sends the sink service on in this form
static void service(uint8_t id, uint32_t cod)
{
	const uint8_t p[] = { id, 0, 0, 0, 0, 0, (uint8_t)cod, (uint8_t)(cod >> 8), (uint8_t)(cod >> 16), (uint8_t)-30, 3, 3, 0x0B, 0x11 };

	rx(CYBT_EVT_INQUIRY_RESULT, p, sizeof(p));
}

// the next command is this one, and nothing follows it
static void expect(uint16_t op, uint8_t arg)
{
	assert(sends == 1U && sent[0].op == op && sent[0].arg[0] == arg);
	sends = 0U;
}

static bool did_send(uint16_t op, uint8_t arg)
{
	for (unsigned i = 0U; i < sends; ++i) {
		if (sent[i].op == op && sent[i].arg[0] == arg) return true;
	}
	return false;
}

static const struct sent *sent_scan(void)
{
	for (unsigned i = 0U; i < sends; ++i) {
		if (sent[i].op == SP1_CMD_SET_SCAN) return &sent[i];
	}
	return NULL;
}

static void connected(uint8_t id)
{
	const uint8_t up[] = { id, 0, 0, 0, 0, 0, 0x41, 0, 0, 1 };

	rx(CYBT_EVT_AUDIO_CONNECTED, up, sizeof(up));
}

static void boot(uint8_t peers)
{
	uint8_t rec[2][CYBT_PEER_LEN] = { { 0, 0xA0 }, { 1, 0xB0 } };

	sp1_cybt_set_enabled(false);
	cybt_core_init(&g_cybt);
	for (uint8_t i = 0U; i < 2U; ++i) {
		if (peers & BIT(i)) assert(cybt_peer_load(&g_cybt, i, rec[i]));
	}
	g_auto_stream = false;
	sp1_cybt_set_enabled(true);
	g_loading = false;
	g_v2 = true;
	sends = 0U;
}

static void start(uint8_t peers)
{
	boot(peers);
	rx1(CYBT_EVT_DEVICE_STARTED, 0U);
}

#define ZONE   0x240418U
#define BUDS   0x240404U
#define TV     0x042438U
#define LAPTOP 0x2A010CU

static void search(uint8_t peers)
{
	start(peers);
	sends = 0U;
	assert(sp1_cybt_auto_pair() == 0);
}

static void test_visible(void)
{
	// an unknown phone finds us right away, a known one gets the page scan only
	start(0U);
	assert(did_send(SP1_CMD_SET_SCAN, 1U) && sp1_cybt_phone_pairing());
	assert(!sent_scan()->arg[3]);
	// with a headset to wait for it takes a page that ended either way, or eight seconds
	for (unsigned how = 0U; how < 4U; ++how) {
		start(BIT(CYBT_PEER_HEADSET));
		now += CYBT_HEADSET_FIRST_MS - 1U;
		sp1_cybt_poll();
		assert(!sent_scan() && !sp1_cybt_phone_pairing());
		if (how == 0U) {
			++now;
		} else {
			start(BIT(CYBT_PEER_HEADSET));
			assert(sp1_cybt_connect_headset() == 0);
			sp1_cybt_poll();
			assert(!sent_scan());
			if (how == 1U) connected(0xA0U);
			else if (how == 2U) rx1(CYBT_EVT_AUDIO_FAILED, 4U);
			else now += CYBT_CONNECT_TIMEOUT_MS;
		}
		sp1_cybt_poll();
		assert(did_send(SP1_CMD_SET_SCAN, 1U) && !sent_scan()->arg[3] && sp1_cybt_phone_pairing());
	}
	// somebody who asks does not wait, not even when the image still loads
	start(BIT(CYBT_PEER_HEADSET));
	assert(sp1_cybt_phone_pair() == 0 && did_send(SP1_CMD_SET_SCAN, 1U) && sent_scan()->arg[3]);
	sends = 0U;
	now += CYBT_HEADSET_FIRST_MS;
	sp1_cybt_poll();
	assert(!sends);
	boot(BIT(CYBT_PEER_HEADSET));
	assert(sp1_cybt_phone_pair() == 0 && !sends);
	rx1(CYBT_EVT_DEVICE_STARTED, 0U);
	assert(did_send(SP1_CMD_SET_SCAN, 1U) && sent_scan()->arg[3]);
	start(BIT(CYBT_PEER_HEADSET));
	sp1_cybt_phone_drop();
	sends = 0U;
	now += CYBT_HEADSET_FIRST_MS;
	sp1_cybt_poll();
	assert(!sends);
	start(BIT(CYBT_PEER_PHONE));
	assert(!did_send(SP1_CMD_SET_SCAN, 1U) && !sp1_cybt_phone_pairing());
	sp1_cybt_set_enabled(false);
	assert(!sp1_cybt_phone_pairing());
	// without our image there is no phone side
	boot(0U);
	g_v2 = false;
	rx(CYBT_EVT_DEVICE_STARTED, NULL, 0U);
	assert(!did_send(SP1_CMD_SET_SCAN, 1U) && !sp1_cybt_phone_pairing());
}

static void test_defer(void)
{
	search(0U);
	expect(SP1_CMD_INQUIRY, 1U);
	found(1, TV, -20, "Dyson TV");
	found(2, 0U, -20, "Dyson Zone");
	found(3, BUDS, -30, "buds");
	assert(!sends && g_find);
	// a zone ends the scan early, the page waits for the scan to finish
	found(4, ZONE, -80, "Dyson Zone");
	expect(SP1_CMD_INQUIRY, 0U);
	found(5, BUDS, -10, "late");
	now += 499U;
	sp1_cybt_poll();
	assert(!sends && g_find);
	rx1(CYBT_EVT_INQUIRY_COMPLETE, 0U);
	expect(SP1_CMD_SRC_CONNECT, 4U);
	rx1(CYBT_EVT_INQUIRY_COMPLETE, 0U);
	now += 1000U;
	sp1_cybt_poll();
	assert(!sends && g_find && g_cybt.state == CYBT_STATE_CONNECTING);
	connected(4U);
	assert(g_cybt.state == CYBT_STATE_CONNECTED && !g_find && !g_connect_after_inq);
	// a controller that never says so gets half a second
	search(0U);
	found(4, ZONE, -80, "Dyson Zone");
	sends = 0U;
	now += 500U;
	sp1_cybt_poll();
	expect(SP1_CMD_SRC_CONNECT, 4U);
}

static void test_retry(void)
{
	sp1_cybt_diag_t diag;

	search(0U);
	sp1_cybt_diag(&diag);
	assert(diag.last_status == -1 && !diag.last_err_op);
	found(1, TV, -20, "tv");
	found(2, BUDS, -30, "near");
	found(3, BUDS, -60, "far");
	found(4, LAPTOP, -10, "laptop");
	sends = 0U;
	rx1(CYBT_EVT_INQUIRY_COMPLETE, 0U);
	expect(SP1_CMD_SRC_CONNECT, 2U);
	rx1(CYBT_EVT_AUDIO_FAILED, 4U);
	expect(SP1_CMD_SRC_CONNECT, 3U);
	sp1_cybt_diag(&diag);
	assert(diag.last_status == 4 && diag.last_err_op == CYBT_EVT_AUDIO_FAILED);
	rx(CYBT_EVT_AUDIO_NO_SERVICE, NULL, 0U);
	expect(SP1_CMD_INQUIRY, 1U);
	sp1_cybt_diag(&diag);
	assert(diag.last_status == 255 && diag.last_err_op == CYBT_EVT_AUDIO_NO_SERVICE);
	// what failed stays out, a page that hangs counts as failed too
	found(2, BUDS, -30, "near");
	found(5, ZONE, -70, "Dyson Zone");
	expect(SP1_CMD_INQUIRY, 0U);
	rx1(CYBT_EVT_INQUIRY_COMPLETE, 0U);
	expect(SP1_CMD_SRC_CONNECT, 5U);
	now += CYBT_CONNECT_TIMEOUT_MS;
	sp1_cybt_poll();
	assert(sends == 2U && sent[0].op == SP1_CMD_SRC_DISCONNECT &&
	       sent[1].op == SP1_CMD_INQUIRY && sent[1].arg[0] == 1U);
	sends = 0U;
	found(5, ZONE, -70, "Dyson Zone");
	rx1(CYBT_EVT_INQUIRY_COMPLETE, 0U);
	expect(SP1_CMD_INQUIRY, 1U);
	assert(g_find_bad_n == 3U);
	// a new search forgives everyone
	assert(sp1_cybt_auto_pair() == 0 && !g_find_bad_n);
	sends = 0U;
	// a sync discover_req refusal retries once after 400 ms, then blacklists
	const uint8_t sync_fail[2] = { 4U, 1U };
	found(6, ZONE, -50, "Dyson Zone");
	expect(SP1_CMD_INQUIRY, 0U);
	rx1(CYBT_EVT_INQUIRY_COMPLETE, 0U);
	expect(SP1_CMD_SRC_CONNECT, 6U);
	rx(CYBT_EVT_AUDIO_FAILED, sync_fail, sizeof(sync_fail));
	sp1_cybt_diag(&diag);
	assert(diag.last_status == 4 && diag.last_stage == 1U && !g_find_bad_n && !sends);
	now += 399U;
	sp1_cybt_poll();
	assert(!sends);
	now += 1U;
	sp1_cybt_poll();
	expect(SP1_CMD_SRC_CONNECT, 6U);
	rx(CYBT_EVT_AUDIO_FAILED, sync_fail, sizeof(sync_fail));
	assert(g_find_bad_n == 1U);
}

static void test_bounds(void)
{
	// half a minute, also when the scan never reports back
	search(0U);
	sends = 0U;
	now += CYBT_FIND_MS - 1U;
	rx1(CYBT_EVT_INQUIRY_COMPLETE, 0U);
	expect(SP1_CMD_INQUIRY, 1U);
	sp1_cybt_poll();
	assert(g_find && !sends);
	now += 1U;
	sp1_cybt_poll();
	expect(SP1_CMD_INQUIRY, 0U);
	assert(!g_find);
	rx1(CYBT_EVT_INQUIRY_COMPLETE, 0U);
	assert(!sends && g_cybt.state == CYBT_STATE_IDLE && sp1_cybt_take_event() == SP1_CYBT_GONE);
	// a failure after the deadline ends it as well
	search(0U);
	found(2, BUDS, -30, "near");
	found(3, BUDS, -60, "far");
	rx1(CYBT_EVT_INQUIRY_COMPLETE, 0U);
	sends = 0U;
	now += CYBT_FIND_MS;
	rx1(CYBT_EVT_AUDIO_FAILED, 1U);
	assert(!g_find && !sends && sp1_cybt_take_event() == SP1_CYBT_GONE);
	// and so does the end of a scan, whatever it found
	for (unsigned early = 0U; early < 2U; ++early) {
		search(0U);
		sends = 0U;
		if (!early) found(2, BUDS, -30, "near");
		now += CYBT_FIND_MS;
		if (early) found(4, ZONE, -30, "Dyson Zone");
		else rx1(CYBT_EVT_INQUIRY_COMPLETE, 0U);
		assert(!g_find && !did_send(SP1_CMD_SRC_CONNECT, 2U) && !did_send(SP1_CMD_SRC_CONNECT, 4U));
		assert(!g_connect_after_inq && sp1_cybt_take_event() == SP1_CYBT_GONE);
	}
	// more bad sinks than the list holds, the last one is not tried twice
	search(BIT(CYBT_PEER_PHONE));
	for (uint8_t i = 1U; i <= 9U; ++i) {
		assert(g_find);
		found(i, BUDS, -30, "x");
		sends = 0U;
		rx1(CYBT_EVT_INQUIRY_COMPLETE, 0U);
		expect(SP1_CMD_SRC_CONNECT, i);
		rx1(CYBT_EVT_AUDIO_FAILED, 1U);
	}
	assert(g_find_bad_n == 8U && !g_find && !sends && sp1_cybt_take_event() == SP1_CYBT_GONE);
	now += CYBT_RETRY_MS;
	sp1_cybt_poll();
	assert(!sends && g_cybt.state == CYBT_STATE_IDLE);
	// a bonded headset is not paged behind the back of a search that gave up
	search(BIT(CYBT_PEER_HEADSET) | BIT(CYBT_PEER_PHONE));
	g_auto_stream = true;
	now += CYBT_FIND_MS;
	rx1(CYBT_EVT_AUDIO_FAILED, 1U);
	assert(sp1_cybt_take_event() == SP1_CYBT_GONE);
	sends = 0U;
	now += CYBT_RETRY_MS;
	sp1_cybt_poll();
	assert(!sends && sp1_cybt_take_event() == SP1_CYBT_NONE);
	// a page that waited for the scan does not go out after the deadline, however that scan ends
	for (unsigned quiet = 0U; quiet < 2U; ++quiet) {
		search(0U);
		now += CYBT_FIND_MS - 1U;
		found(4, ZONE, -30, "Dyson Zone");
		assert(g_connect_after_inq);
		sends = 0U;
		now += quiet ? CYBT_STOP_SCAN_MS : 1U;
		if (quiet) sp1_cybt_poll();
		else rx1(CYBT_EVT_INQUIRY_COMPLETE, 0U);
		assert(!sends && !g_find && !g_connect_after_inq && g_cybt.state == CYBT_STATE_IDLE);
		assert(sp1_cybt_take_event() == SP1_CYBT_GONE);
	}
	search(0U);
	sp1_cybt_set_enabled(false);
	assert(!g_find && !g_connect_after_inq);
	// a refused scan waits before it asks again
	search(BIT(CYBT_PEER_PHONE));
	sends = 0U;
	rx1(CYBT_EVT_INQUIRY_COMPLETE, 1U);
	sp1_cybt_poll();
	assert(!sends && g_find);
	now += CYBT_RETRY_MS;
	sp1_cybt_poll();
	expect(SP1_CMD_INQUIRY, 1U);
	// a search asked for while the image loads gets its whole time
	boot(0U);
	assert(sp1_cybt_auto_pair() == 0 && !sends);
	now += 12000U;
	rx1(CYBT_EVT_DEVICE_STARTED, 0U);
	assert(did_send(SP1_CMD_INQUIRY, 1U) && g_find_deadline_ms == now + CYBT_FIND_MS);
}

static void test_leave(void)
{
	search(0U);
	found(4, ZONE, -80, "Dyson Zone");
	sends = 0U;
	sp1_cybt_stop_find();
	expect(SP1_CMD_INQUIRY, 0U);
	rx1(CYBT_EVT_INQUIRY_COMPLETE, 0U);
	now += CYBT_FIND_MS;
	sp1_cybt_poll();
	assert(!sends && g_cybt.state == CYBT_STATE_IDLE && sp1_cybt_take_event() == SP1_CYBT_NONE);
	// a scan that never ends is over after half a second, also when that lands on the wrap
	for (unsigned wrap = 0U; wrap < 2U; ++wrap) {
		const uint32_t was = now;

		search(0U);
		sends = 0U;
		if (wrap) now = 0U - CYBT_STOP_SCAN_MS;
		sp1_cybt_stop_find();
		expect(SP1_CMD_INQUIRY, 0U);
		now += CYBT_STOP_SCAN_MS - 1U;
		sp1_cybt_poll();
		assert(g_cybt.state == CYBT_STATE_SCANNING);
		now += 1U + wrap;
		sp1_cybt_poll();
		assert(!sends && g_cybt.state == CYBT_STATE_IDLE && !g_cancel_inq_due_ms);
		if (wrap) now = was;
	}
	sp1_cybt_stop_find();
	assert(!sends);
	// a scan by hand still pairs without overlapping, asking twice changes nothing
	assert(sp1_cybt_scan() == 0);
	found(3, BUDS, -30, "buds");
	sends = 0U;
	assert(sp1_cybt_scan() == 0 && !sends && g_cybt.scan_count == 1U);
	assert(sp1_cybt_pair_first() == 0);
	expect(SP1_CMD_INQUIRY, 0U);
	const uint32_t cancel = g_cancel_inq_due_ms;

	now += 1U;
	assert(cancel && sp1_cybt_scan() == 0 && !sends && g_cybt.scan_count == 1U);
	assert(g_connect_after_inq && g_cancel_inq_due_ms == cancel);
	rx1(CYBT_EVT_INQUIRY_COMPLETE, 0U);
	expect(SP1_CMD_SRC_CONNECT, 3U);
	// it is as strict as a search, a service without a class is not enough
	start(BIT(CYBT_PEER_PHONE));
	assert(sp1_cybt_scan() == 0);
	service(9U, 0U);
	assert(g_cybt.scan_results[0].is_audio_sink && sp1_cybt_pair_first() == -ENOENT);
	// the bonded headset is paged first
	search(BIT(CYBT_PEER_HEADSET));
	expect(SP1_CMD_SRC_CONNECT, 0xA0U);
	rx1(CYBT_EVT_AUDIO_FAILED, 1U);
	expect(SP1_CMD_INQUIRY, 1U);
}

static void test_late(void)
{
	// the headset answers after the user left, the phone keeps the radio on
	for (unsigned slow = 0U; slow < 2U; ++slow) {
		search(BIT(CYBT_PEER_HEADSET) | BIT(CYBT_PEER_PHONE));
		sends = 0U;
		sp1_cybt_stop_find();
		if (slow) now += CYBT_CONNECT_TIMEOUT_MS;
		sp1_cybt_poll();
		if (slow) {
			assert(sends == 1U && sent[0].op == SP1_CMD_SRC_DISCONNECT && g_src_cancelled);
			sends = 0U;
		} else {
			assert(!sends && g_src_cancelled);
		}
		connected(0xA0U);
		expect(SP1_CMD_SRC_DISCONNECT, 0x41U);
		assert(g_cybt.state == CYBT_STATE_IDLE && !g_cybt.audio_handle && !g_start_armed && !g_control_armed);
		const uint8_t down[] = { 0x41, 0, 0 };
		rx(CYBT_EVT_AUDIO_DISCONN, down, sizeof(down));
		assert(!sends && sp1_cybt_take_event() == SP1_CYBT_NONE);
	}
	// nobody left, but the page hung until the search ran out
	search(BIT(CYBT_PEER_HEADSET) | BIT(CYBT_PEER_PHONE));
	now += CYBT_FIND_MS;
	sends = 0U;
	sp1_cybt_poll();
	assert(sends == 1U && sent[0].op == SP1_CMD_SRC_DISCONNECT &&
	       !g_find && sp1_cybt_take_event() == SP1_CYBT_GONE);
	sends = 0U;
	connected(0xA0U);
	expect(SP1_CMD_SRC_DISCONNECT, 0x41U);
	assert(g_cybt.state == CYBT_STATE_IDLE && !g_cybt.audio_handle);
	// asking again takes the next answer
	assert(sp1_cybt_auto_pair() == 0 && !g_src_cancelled);
	connected(0xA0U);
	assert(g_cybt.state == CYBT_STATE_CONNECTED);
	// coming back before the answer keeps it, by a new search or by the output alone
	for (unsigned output = 0U; output < 2U; ++output) {
		search(BIT(CYBT_PEER_HEADSET) | BIT(CYBT_PEER_PHONE));
		sp1_cybt_stop_find();
		if (output) sp1_cybt_set_auto_stream(true);
		else assert(sp1_cybt_auto_pair() == -EBUSY);
		connected(0xA0U);
		assert(g_cybt.state == CYBT_STATE_CONNECTED);
	}
}

static void test_window(void)
{
	const uint8_t phone[] = { 0xB0, 0, 0, 0, 0, 0, 2, 0, 0, 2 };
	uint8_t paired[] = { 0xB0, 0, 0, 0, 0, 0, 0 };

	for (unsigned pair = 0U; pair < 2U; ++pair) {
		start(0U);
		sends = 0U;
		if (pair) rx(CYBT_EVT_PAIRING_COMPLETE, paired, sizeof(paired));
		else rx(CYBT_EVT_AUDIO_CONNECTED, phone, sizeof(phone));
		expect(SP1_CMD_SET_SCAN, 0U);
		assert(!sp1_cybt_phone_pairing() && g_cybt.phone.linked == !pair);
		rx(CYBT_EVT_AUDIO_CONNECTED, phone, sizeof(phone));
		assert(!sends);
	}
	// the window for a second phone stays open until that one comes
	assert(sp1_cybt_phone_pair() == 0);
	sends = 0U;
	rx1(CYBT_EVT_AUDIO_STATUS, 0U);
	assert(!sends && sp1_cybt_phone_pairing());
	// a failed pairing and the headset leave it open too
	paired[6] = 5U;
	rx(CYBT_EVT_PAIRING_COMPLETE, paired, sizeof(paired));
	search(BIT(CYBT_PEER_HEADSET));
	assert(sp1_cybt_phone_pair() == 0);
	sends = 0U;
	paired[0] = 0xA0U;
	paired[6] = 0U;
	rx(CYBT_EVT_PAIRING_COMPLETE, paired, sizeof(paired));
	assert(!sends && sp1_cybt_phone_pairing());

	// a connected phone makes room for the one that is asked for, not for the window that opens on its own
	assert(CYBT_PAIR_SECONDS == 45U);
	for (unsigned user = 0U; user < 2U; ++user) {
		start(BIT(CYBT_PEER_PHONE));
		rx(CYBT_EVT_AUDIO_CONNECTED, phone, sizeof(phone));
		sends = 0U;
		assert(open_phone(user) == 0 && sends == 1U + user);
		assert(!user || sent[0].op == SP1_CMD_SNK_DISCONNECT);
		assert(sent[user].op == SP1_CMD_SET_SCAN && !memcmp(sent[user].arg, (const uint8_t[]){ 1U, 45U, 0U, (uint8_t)user }, 4U));
		now += 44999U;
		sp1_cybt_poll();
		assert(sp1_cybt_phone_pairing());
		++now;
		sp1_cybt_poll();
		assert(!sp1_cybt_phone_pairing());
	}
}

static void test_service(void)
{
	// an audio device that does not say which kind counts once it lists the sink service
	search(BIT(CYBT_PEER_PHONE));
	found(7, 0x240400U, -30, "plain");
	rx1(CYBT_EVT_INQUIRY_COMPLETE, 0U);
	assert(!did_send(SP1_CMD_SRC_CONNECT, 7U));
	service(7U, 0x240400U);
	sends = 0U;
	rx1(CYBT_EVT_INQUIRY_COMPLETE, 0U);
	expect(SP1_CMD_SRC_CONNECT, 7U);
}

static void test_status(void)
{
	uint8_t up[] = { 0xA0, 0, 0, 0, 0, 0, 0x41, 0, 9, 1 }, paired[] = { 0xA0, 0, 0, 0, 0, 0, 5 };
	sp1_cybt_diag_t diag;

	search(BIT(CYBT_PEER_HEADSET) | BIT(CYBT_PEER_PHONE));
	paired[0] = 0xB0U;
	rx(CYBT_EVT_PAIRING_COMPLETE, paired, sizeof(paired));
	rx1(CYBT_EVT_AUDIO_STATUS, 0U);
	sp1_cybt_diag(&diag);
	assert(diag.last_status == -1 && !diag.last_err_op);
	paired[0] = 0xA0U;
	rx(CYBT_EVT_PAIRING_COMPLETE, paired, sizeof(paired));
	sp1_cybt_diag(&diag);
	assert(diag.last_status == 5 && diag.last_err_op == CYBT_EVT_PAIRING_COMPLETE);
	rx(CYBT_EVT_AUDIO_CONNECTED, up, sizeof(up));
	sp1_cybt_diag(&diag);
	assert(diag.last_status == 9 && diag.last_err_op == CYBT_EVT_AUDIO_CONNECTED);
	rx1(CYBT_EVT_AUDIO_STATUS, 3U);
	sp1_cybt_diag(&diag);
	assert(diag.last_status == 3 && diag.last_err_op == CYBT_EVT_AUDIO_STATUS);
}

static void stats(bool xq)
{
	const uint8_t p[BTV2_EVT_STATS_LEN] = { [34] = xq ? 2U : 0U };

	rx(SP1_EVT_STATS, p, sizeof(p));
}

static void test_codec(void)
{
	const uint8_t phone[] = { 0xB0, 0, 0, 0, 0, 0, 2, 0, 0, 2 }, down[] = { 0x41, 0, 0 };
	sp1_cybt_stats_t st;

	start(BIT(CYBT_PEER_HEADSET) | BIT(CYBT_PEER_PHONE));
	sp1_cybt_stats(&st);
	const uint32_t seq = st.seq;

	// an answer without a link only counts for the diag
	stats(false);
	assert(!sp1_cybt_codec_known() && !sp1_cybt_js51());
	connected(0xA0U);
	assert(!sp1_cybt_codec_known() && !sp1_cybt_js51());
	(void)sp1_cybt_take_vol_sync_dirty();
	stats(false);
	assert(sp1_cybt_codec_known() && sp1_cybt_js51() && sp1_cybt_take_vol_sync_dirty());
	stats(false);
	assert(!sp1_cybt_take_vol_sync_dirty());
	// a phone that joins says nothing about the headset
	rx(CYBT_EVT_AUDIO_CONNECTED, phone, sizeof(phone));
	assert(sp1_cybt_codec_known() && sp1_cybt_js51());
	// the same headset opened again, even on the same handle
	stats(true);
	assert(sp1_cybt_codec_known() && !sp1_cybt_js51());
	connected(0xA0U);
	assert(!sp1_cybt_codec_known());
	stats(false);
	assert(sp1_cybt_codec_known() && sp1_cybt_js51());
	// nothing carries over whichever way the link ends
	for (unsigned how = 0U; how < 4U; ++how) {
		if (how == 0U) rx(CYBT_EVT_AUDIO_DISCONN, down, sizeof(down));
		else if (how == 1U) assert(sp1_cybt_disconnect() == 0);
		else if (how == 2U) rx1(CYBT_EVT_DEVICE_STARTED, 0U);
		else start(BIT(CYBT_PEER_HEADSET) | BIT(CYBT_PEER_PHONE));
		assert(!sp1_cybt_codec_known() && !sp1_cybt_js51());
		stats(false);
		connected(0xA0U);
		assert(!sp1_cybt_codec_known() && !sp1_cybt_js51());
		stats(how & 1U);
		assert(sp1_cybt_codec_known() && sp1_cybt_js51() == !(how & 1U));
	}
	// the counter never starts over
	sp1_cybt_stats(&st);
	assert(st.seq == seq + 13U);
}

static bool sent_codec(void)
{
	for (unsigned i = 0U; i < sends; ++i) {
		if (sent[i].op == SP1_CMD_SRC_SET_CODEC) return true;
	}
	return false;
}

static void test_codec_mode(void)
{
	// auto is sent like any other mode, an older controller starts with js51
	start(0U);
	assert(sp1_cybt_src_codec() == 0U && sent_codec() && did_send(SP1_CMD_SRC_SET_CODEC, 0U));
	// js51 is one command and survives a controller restart, xq too
	for (uint8_t mode = 1U; mode <= 2U; ++mode) {
		sends = 0U;
		assert(sp1_cybt_set_src_codec(mode) == 0 && sp1_cybt_src_codec() == mode);
		expect(SP1_CMD_SRC_SET_CODEC, mode);
		start(0U);
		assert(did_send(SP1_CMD_SRC_SET_CODEC, mode) && sp1_cybt_src_codec() == mode);
	}
	sends = 0U;
	assert(sp1_cybt_set_src_codec(3U) == -EINVAL && !sends && sp1_cybt_src_codec() == 2U);
	assert(sp1_cybt_set_src_codec(0U) == 0);
	expect(SP1_CMD_SRC_SET_CODEC, 0U);
	start(0U);
	assert(sp1_cybt_src_codec() == 0U && did_send(SP1_CMD_SRC_SET_CODEC, 0U));
	// the stock image knows no such command
	boot(0U);
	g_v2 = false;
	rx(CYBT_EVT_DEVICE_STARTED, NULL, 0U);
	assert(!sent_codec());
}

static void test_start_failure(void)
{
	const uint8_t failed[] = { 4U, 5U };

	// a start that never went out is tried again a second later, five times in all
	start(BIT(CYBT_PEER_HEADSET) | BIT(CYBT_PEER_PHONE));
	sp1_cybt_set_auto_stream(true);
	connected(0xA0U);
	now += CYBT_START_PREROLL_MS;
	for (unsigned i = 0U; i < CYBT_START_TRIES; ++i) {
		sends = 0U;
		sp1_cybt_poll();
		assert(did_send(SP1_CMD_SRC_START, 0x41U) && g_cybt.streaming_req);
		rx(CYBT_EVT_AUDIO_FAILED, failed, sizeof(failed));
		assert(!g_cybt.streaming_req && g_cybt.state == CYBT_STATE_CONNECTED);
		now += CYBT_START_RETRY_MS;
	}
	sends = 0U;
	sp1_cybt_poll();
	assert(!did_send(SP1_CMD_SRC_START, 0x41U) && !g_start_armed);
	// picking the output again starts over
	sp1_cybt_set_auto_stream(false);
	sp1_cybt_set_auto_stream(true);
	now += CYBT_START_PREROLL_MS;
	sp1_cybt_poll();
	assert(did_send(SP1_CMD_SRC_START, 0x41U));
	// without auto stream it only takes the request back
	sp1_cybt_set_auto_stream(false);
	rx(CYBT_EVT_AUDIO_FAILED, failed, sizeof(failed));
	assert(!g_cybt.streaming_req && !g_start_armed);

	// a request the port did not take has no answer to wait for
	start(BIT(CYBT_PEER_HEADSET) | BIT(CYBT_PEER_PHONE));
	sp1_cybt_set_auto_stream(true);
	connected(0xA0U);
	now += CYBT_START_PREROLL_MS;
	port_error = -ETIMEDOUT;
	sp1_cybt_poll();
	assert(!g_cybt.streaming_req && g_start_armed);
	port_error = 0;
	sends = 0U;
	now += CYBT_START_RETRY_MS;
	sp1_cybt_poll();
	assert(did_send(SP1_CMD_SRC_START, 0x41U) && g_cybt.streaming_req);

	// failures hours apart on one link do not add up
	const uint8_t started[] = { 0x41, 0, 1 }, stopped[] = { 0x41, 0, 0 };

	for (unsigned i = 0U; i < 3U * CYBT_START_TRIES; ++i) {
		rx(CYBT_EVT_AUDIO_STARTED, started, sizeof(started));
		now += 3600000U;
		rx(CYBT_EVT_AUDIO_STOPPED, stopped, sizeof(stopped));
		assert(!g_cybt.streaming_req);
		rx(CYBT_EVT_AUDIO_FAILED, failed, sizeof(failed));
		sends = 0U;
		now += CYBT_START_RETRY_MS;
		sp1_cybt_poll();
		assert(did_send(SP1_CMD_SRC_START, 0x41U));
	}
}

static void test_reopen(void)
{
	const uint8_t started[] = { 0x41, 0, 1 }, phone[] = { 0xB0, 0, 0, 0, 0, 0, 2, 0, 0, 2 };

	start(BIT(CYBT_PEER_HEADSET) | BIT(CYBT_PEER_PHONE));
	sp1_cybt_set_auto_stream(true);
	connected(0xA0U);
	now += CYBT_START_PREROLL_MS;
	sends = 0U;
	sp1_cybt_poll();
	expect(SP1_CMD_SRC_START, 0x41U);
	assert(g_cybt.streaming_req && !g_start_armed);
	// a phone that joins does not start the headset again
	rx(CYBT_EVT_AUDIO_CONNECTED, phone, sizeof(phone));
	assert(g_cybt.streaming_req && !g_start_armed);
	// xq did not start, the controller comes back on the same handle without a failure in between
	g_start_tries = CYBT_START_TRIES;
	connected(0xA0U);
	assert(g_start_armed && !g_start_tries && !sp1_cybt_codec_known());
	sends = 0U;
	now += CYBT_START_PREROLL_MS - 1U;
	sp1_cybt_poll();
	assert(!did_send(SP1_CMD_SRC_START, 0x41U));
	++now;
	sp1_cybt_poll();
	assert(did_send(SP1_CMD_SRC_START, 0x41U));
	rx(CYBT_EVT_AUDIO_STARTED, started, sizeof(started));
	stats(false);
	assert(g_cybt.state == CYBT_STATE_STREAMING && sp1_cybt_js51());
	// a repeat leaves the running stream alone
	connected(0xA0U);
	assert(g_cybt.state == CYBT_STATE_STREAMING && g_cybt.streaming_req && !g_start_armed && sp1_cybt_js51());
	sends = 0U;
	now += CYBT_START_RETRY_MS;
	sp1_cybt_poll();
	assert(!did_send(SP1_CMD_SRC_START, 0x41U));
	// without auto stream a reopen stays quiet
	sp1_cybt_set_auto_stream(false);
	rx(CYBT_EVT_AUDIO_STOPPED, started, sizeof(started));
	connected(0xA0U);
	assert(g_cybt.state == CYBT_STATE_CONNECTED && !g_start_armed);
}

static bool searched(void)
{
	return did_send(SP1_CMD_INQUIRY, 1U) || did_send(SP1_CMD_SRC_CONNECT, 0xA0U) || g_find || cybt_searching(g_cybt.state);
}

// auto leaves xq while the phone plays: the headset link stays up, the controller stops and starts it by itself
static void test_step_down(void)
{
	const uint8_t stopped[] = { 0x41, 0, 0 }, started[] = { 0x41, 0, 1 }, failed[] = { 1, 5 };

	for (unsigned fails = 0U; fails < 2U; ++fails) {
		start(BIT(CYBT_PEER_HEADSET) | BIT(CYBT_PEER_PHONE));
		sp1_cybt_set_auto_stream(true);
		connected(0xA0U);
		now += CYBT_START_PREROLL_MS;
		sp1_cybt_poll();
		rx(CYBT_EVT_AUDIO_STARTED, started, sizeof(started));
		stats(true);
		assert(g_cybt.state == CYBT_STATE_STREAMING && !sp1_cybt_js51());
		(void)sp1_cybt_take_event();
		(void)sp1_cybt_take_vol_sync_dirty();
		sends = 0U;
		rx(CYBT_EVT_AUDIO_STOPPED, stopped, sizeof(stopped));
		// the headset may take a while to answer
		for (unsigned i = 0U; i < 40U; ++i) {
			now += 100U;
			sp1_cybt_poll();
			assert(sp1_cybt_ctx()->state == CYBT_STATE_CONNECTED && !searched() && !did_send(SP1_CMD_SRC_START, 0x41U));
		}
		stats(false);
		// the level for joint stereo is another one
		assert(sp1_cybt_js51() && sp1_cybt_take_vol_sync_dirty());
		if (fails) {
			// a start that does not work out is tried again on the same link
			rx(CYBT_EVT_AUDIO_FAILED, failed, sizeof(failed));
			now += CYBT_START_RETRY_MS;
			sp1_cybt_poll();
			assert(did_send(SP1_CMD_SRC_START, 0x41U) && !searched());
		}
		rx(CYBT_EVT_AUDIO_STARTED, started, sizeof(started));
		assert(g_cybt.state == CYBT_STATE_STREAMING && sp1_cybt_js51() && sp1_cybt_take_event() == SP1_CYBT_NONE);
	}
}

// a pairing asked for while the controller is off or starts waits for it, and ends in one way or another
static void test_pair_pending(void)
{
	for (unsigned phone = 0U; phone < 2U; ++phone) {
		boot(phone ? BIT(CYBT_PEER_HEADSET) | BIT(CYBT_PEER_PHONE) : BIT(CYBT_PEER_PHONE));
		assert(!sp1_cybt_pair_pending());
		g_loading = true;
		assert((phone ? sp1_cybt_phone_pair() : sp1_cybt_auto_pair()) == 0);
		// a slow load is no failure
		for (unsigned i = 0U; i < 200U; ++i) {
			now += 100U;
			sp1_cybt_poll();
			assert(sp1_cybt_pair_pending() && !sp1_cybt_phone_pairing() && !sends && g_cybt.state == CYBT_STATE_BOOTING);
		}
		g_loading = false;
		now += CYBT_STARTED_MS - 1U;
		sp1_cybt_poll();
		assert(sp1_cybt_pair_pending());
		rx1(CYBT_EVT_DEVICE_STARTED, 0U);
		assert(!sp1_cybt_pair_pending() && sp1_cybt_phone_pairing() == phone);
		if (phone) assert(did_send(SP1_CMD_SET_SCAN, 1U) && sent_scan()->arg[3]);
		else assert(did_send(SP1_CMD_INQUIRY, 1U) && g_cybt.state == CYBT_STATE_SCANNING);

		// it never comes up
		boot(BIT(CYBT_PEER_PHONE));
		assert((phone ? sp1_cybt_phone_pair() : sp1_cybt_auto_pair()) == 0);
		sp1_cybt_poll();
		now += CYBT_STARTED_MS;
		sp1_cybt_poll();
		assert(!sp1_cybt_pair_pending() && !sp1_cybt_phone_pairing() && !g_find && !sends);
		assert(sp1_cybt_take_event() == (phone ? SP1_CYBT_NONE : SP1_CYBT_GONE));

		// taken back, or the radio goes off
		for (unsigned off = 0U; off < 2U; ++off) {
			boot(BIT(CYBT_PEER_PHONE));
			assert((phone ? sp1_cybt_phone_pair() : sp1_cybt_auto_pair()) == 0 && sp1_cybt_pair_pending());
			if (off) sp1_cybt_set_enabled(false);
			else if (phone) sp1_cybt_phone_drop();
			else sp1_cybt_stop_find();
			assert(!sp1_cybt_pair_pending());
			if (off) boot(BIT(CYBT_PEER_PHONE));
			rx1(CYBT_EVT_DEVICE_STARTED, 0U);
			assert(!did_send(SP1_CMD_SET_SCAN, 1U) && !did_send(SP1_CMD_INQUIRY, 1U) && !sp1_cybt_phone_pairing());
		}
	}
	// the stock image comes up instead of ours
	boot(0U);
	assert(sp1_cybt_phone_pair() == 0);
	g_v2 = false;
	rx1(CYBT_EVT_DEVICE_STARTED, 0U);
	assert(!sp1_cybt_pair_pending() && !sp1_cybt_phone_pairing());
}

// what waits in the port is taken in one go, but not more than it holds and nothing the jitter buffer has no room for
static void test_drain(void)
{
	static const struct { size_t waits; bool full; size_t takes; unsigned reads; } runs[] = {
		{ 0U, false, 0U, 1U }, { 100U, false, 100U, 1U }, { 512U, false, 512U, 2U }, { 1500U, false, 1500U, 3U },
		{ 4096U, false, 4096U, 8U }, { 9000U, false, 4096U, 8U }, { 4096U, true, 512U, 1U },
	};

	for (unsigned i = 0U; i < ARRAY_SIZE(runs); ++i) {
		port_waits = runs[i].waits;
		port_reads = 0U;
		jitter_full = runs[i].full;
		assert(drain_port() == runs[i].takes && port_reads == runs[i].reads);
		assert(port_waits == runs[i].waits - runs[i].takes);
	}
	port_waits = 0U;
	jitter_full = false;
}

static void test_load(void)
{
	boot(0U);
	g_v2 = false;
	loads = fast_loads = 0U;
	load_result = CYBT_BOOT_RECORD;
	g_seen = g_epoch;
	power_up();
	// the stock image only knows the first rate
	assert(loads == 2U && fast_loads == 1U && g_failed && !g_v2 && port_baud == CYBT_BOOT_BAUD);
	g_failed = false;
	load_result = CYBT_BOOT_OK;
	power_up();
	assert(loads == 3U && fast_loads == 2U && !g_failed && g_v2);
}

static struct { unsigned dials, moves, takes; uint8_t dial, was, pct, took; bool command; } heard;

static void on_dial(uint8_t pct, bool command) { ++heard.dials; heard.dial = pct; heard.command = command; }
static void on_taken(uint8_t pct) { ++heard.takes; heard.took = pct; }
static void on_phone(uint8_t was, uint8_t pct) { ++heard.moves; heard.was = was; heard.pct = pct; }

static void level(uint16_t op, uint8_t handle, uint8_t pct)
{
	const uint8_t p[] = { handle, 0, pct };

	rx(op, p, sizeof(p));
}

// the headset turned, or commanded the level
static void turned(uint8_t pct, bool command)
{
	rx(SP1_EVT_AVRC_CT_VOL_LEVEL, (const uint8_t[]){ 5U, 0U, pct, command }, BTV2_EVT_AVRC_CT_VOL_LEN);
}

static void control(uint16_t op, uint8_t id, uint8_t handle)
{
	const uint8_t p[] = { id, 0, 0, 0, 0, 0, 0, handle, 0 };

	rx(op, p, sizeof(p));
}

// the controller numbers phone channels in its connect event
static void phone_up(uint8_t handle, uint8_t gen)
{
	const uint8_t p[] = { 0xB0U, 0, 0, 0, 0, 0, 0, handle, 0, gen };

	rx(SP1_EVT_AVRC_TG_CONNECTED, p, sizeof(p));
}

static void verdict(uint8_t status, uint8_t tag) { rx(SP1_EVT_AVRC_CT_STATUS, (const uint8_t[]){ status, tag }, 2U); }

static void phone_took(uint8_t pct) { rx(SP1_EVT_AVRC_TG_STATUS, (const uint8_t[]){ 0U, pct }, 2U); }

static void listen(void)
{
	// protocol two with the headset control group
	const uint8_t version[BTV2_EVT_VERSION_LEN] = { [0] = BTV2_VERSION, [11U + (0x11U >> 3)] = 1U << (0x11U & 7U) };

	memset(&heard, 0, sizeof(heard));
	sp1_cybt_set_tg_cbs(NULL, NULL, on_phone, on_dial, on_taken);
	start(BIT(CYBT_PEER_HEADSET) | BIT(CYBT_PEER_PHONE));
	rx(CYBT_EVT_MISC_VERSION, version, sizeof(version));
}

// both control channels up, and the phone has spoken once
static void controls(void)
{
	listen();
	connected(0xA0U);
	control(SP1_EVT_AVRC_CT_CONNECTED, 0xA0U, 5U);
	control(SP1_EVT_AVRC_TG_CONNECTED, 0xB0U, 3U);
	level(SP1_EVT_AVRC_TG_VOL_LEVEL, 3U, 30U);
	assert(heard.moves == 1U && !heard.dials);
	memset(&heard, 0, sizeof(heard));
}

static void test_dial(void)
{
	listen();
	assert(sp1_cybt_tell_phone(50U) == -ENOTCONN && !sp1_cybt_phone_control() && sp1_cybt_headset_pct() == 255U);
	connected(0xA0U);
	control(SP1_EVT_AVRC_CT_CONNECTED, 0xA0U, 5U);
	control(SP1_EVT_AVRC_TG_CONNECTED, 0xB0U, 3U);
	assert(sp1_cybt_phone_control());

	// the level we sent may come back for a while, from the edge on it counts as a turn
	assert(sp1_cybt_avrcp_set_vol_pct(40U) == 0 && sp1_cybt_headset_pct() == 40U);
	now += CYBT_ECHO_MS - 1U;
	level(SP1_EVT_AVRC_CT_VOL_LEVEL, 5U, 40U);
	assert(!heard.dials && sp1_cybt_headset_pct() == 40U);
	++now;
	level(SP1_EVT_AVRC_CT_VOL_LEVEL, 5U, 47U);
	assert(heard.dials == 1U && heard.dial == 47U && !heard.moves);

	// a new phone speaks first, and its first reading is marked even when we already told it ours
	assert(sp1_cybt_tell_phone(60U) == 0);
	level(SP1_EVT_AVRC_TG_VOL_LEVEL, 3U, 30U);
	assert(heard.moves == 1U && heard.was == 255U && heard.pct == 30U && heard.dials == 1U);
	level(SP1_EVT_AVRC_TG_VOL_LEVEL, 3U, 36U);
	assert(heard.moves == 2U && heard.was == 30U && heard.pct == 36U);
	// one that opens with zero has said nothing, its real level is still the first and a later zero is a mute
	phone_up(3U, 1U);
	level(SP1_EVT_AVRC_TG_VOL_LEVEL, 3U, 0U);
	level(SP1_EVT_AVRC_TG_VOL_LEVEL, 3U, 0U);
	assert(heard.moves == 2U && g_phone_vol == 255U);
	level(SP1_EVT_AVRC_TG_VOL_LEVEL, 3U, 36U);
	assert(heard.moves == 3U && heard.was == 255U && heard.pct == 36U);
	level(SP1_EVT_AVRC_TG_VOL_LEVEL, 3U, 0U);
	assert(heard.moves == 4U && heard.was == 36U && !heard.pct);
	level(SP1_EVT_AVRC_TG_VOL_LEVEL, 3U, 36U);
	memset(&heard, 0, sizeof(heard));
	heard.moves = 2U;
	heard.dials = 1U;

	// from then on a level it took comes back unheard and is the start of the next step
	sends = 0U;
	assert(sp1_cybt_tell_phone(70U) == 0);
	assert(sends == 1U && sent[0].op == SP1_CMD_AVRC_TG_VOL_LEVEL && sent[0].arg[0] == 3U && sent[0].arg[2] == 70U);
	phone_took(70U);
	level(SP1_EVT_AVRC_TG_VOL_LEVEL, 3U, 70U);
	assert(heard.moves == 2U);
	now += CYBT_ECHO_MS;
	level(SP1_EVT_AVRC_TG_VOL_LEVEL, 3U, 75U);
	assert(heard.moves == 3U && heard.was == 70U && heard.pct == 75U);
	// a phone that takes the level silently steps from there too
	assert(sp1_cybt_tell_phone(20U) == 0);
	phone_took(20U);
	now += CYBT_ECHO_MS;
	level(SP1_EVT_AVRC_TG_VOL_LEVEL, 3U, 26U);
	assert(heard.moves == 4U && heard.was == 20U && heard.pct == 26U && heard.dials == 1U);

	// nothing is known once the channels are gone
	const uint8_t gone[2][3] = { { 5 }, { 3 } };

	rx(SP1_EVT_AVRC_CT_DISCONN, gone[0], 3U);
	rx(SP1_EVT_AVRC_TG_DISCONN, gone[1], 3U);
	assert(sp1_cybt_headset_pct() == 255U && !sp1_cybt_phone_control());
	sp1_cybt_set_tg_cbs(NULL, NULL, NULL, NULL, NULL);
}

static void test_echo(void)
{
	// a real turn inside the window is heard at once and ends the wait for the echo
	controls();
	assert(sp1_cybt_avrcp_set_vol_pct(40U) == 0);
	now += 200U;
	level(SP1_EVT_AVRC_CT_VOL_LEVEL, 5U, 65U);
	assert(heard.dials == 1U && heard.dial == 65U && sp1_cybt_headset_pct() == 65U && !g_headset_echo.armed);
	level(SP1_EVT_AVRC_CT_VOL_LEVEL, 5U, 40U);
	assert(heard.dials == 2U && heard.dial == 40U && sp1_cybt_headset_pct() == 40U);

	assert(sp1_cybt_tell_phone(40U) == 0);
	phone_took(40U);
	now += 200U;
	level(SP1_EVT_AVRC_TG_VOL_LEVEL, 3U, 65U);
	assert(heard.moves == 1U && heard.was == 40U && heard.pct == 65U && g_phone_vol == 65U && !g_phone_echo.armed);

	// one percent off is no rounding of ours, every level comes back exactly as it went out
	for (uint8_t pct = 0U; pct <= 100U; ++pct) {
		const uint8_t back = btv2_vol_to_pct(btv2_pct_to_vol(pct)), other = pct ? pct - 1U : 1U;

		controls();
		assert(back == pct && sp1_cybt_avrcp_set_vol_pct(pct) == 0 && sp1_cybt_tell_phone(pct) == 0);
		phone_took(pct);
		level(SP1_EVT_AVRC_CT_VOL_LEVEL, 5U, back);
		level(SP1_EVT_AVRC_TG_VOL_LEVEL, 3U, back);
		assert(!heard.dials && !heard.moves && sp1_cybt_headset_pct() == pct && g_phone_vol == pct);
		level(SP1_EVT_AVRC_CT_VOL_LEVEL, 5U, other);
		level(SP1_EVT_AVRC_TG_VOL_LEVEL, 3U, other);
		assert(heard.dials == 1U && heard.dial == other && heard.moves == 1U && heard.was == pct && heard.pct == other);
	}

	// a ramp whose levels come back before the next one goes out has no turn in it, on neither side
	controls();
	for (uint8_t pct = 40U; pct <= 60U; pct += 4U) {
		assert(sp1_cybt_avrcp_set_vol_pct(pct) == 0 && sp1_cybt_tell_phone(pct) == 0);
		phone_took(pct);
		now += 100U;
		// some say it twice
		for (unsigned i = 0U; i < 2U; ++i) {
			level(SP1_EVT_AVRC_CT_VOL_LEVEL, 5U, pct);
			level(SP1_EVT_AVRC_TG_VOL_LEVEL, 3U, pct);
		}
		assert(sp1_cybt_headset_pct() == pct && g_phone_vol == pct);
	}
	assert(!heard.dials && !heard.moves);

	// back to the level before ours is a turn, however soon it comes
	controls();
	assert(sp1_cybt_avrcp_set_vol_pct(40U) == 0);
	now += 50U;
	assert(sp1_cybt_avrcp_set_vol_pct(65U) == 0);
	now += 50U;
	level(SP1_EVT_AVRC_CT_VOL_LEVEL, 5U, 40U);
	assert(heard.dials == 1U && heard.dial == 40U && sp1_cybt_headset_pct() == 40U);
	assert(sp1_cybt_tell_phone(40U) == 0);
	phone_took(40U);
	now += 50U;
	assert(sp1_cybt_tell_phone(65U) == 0);
	phone_took(65U);
	level(SP1_EVT_AVRC_TG_VOL_LEVEL, 3U, 40U);
	assert(heard.moves == 1U && heard.was == 65U && heard.pct == 40U && g_phone_vol == 40U);

	// a level the phone never took is no echo of ours, whether nothing came back or it failed
	for (unsigned how = 0U; how < 3U; ++how) {
		controls();
		assert(sp1_cybt_tell_phone(60U) == 0);
		if (how == 1U) rx(SP1_EVT_AVRC_TG_STATUS, (const uint8_t[]){ 7U, 60U }, 2U);
		if (how == 2U) rx1(SP1_EVT_AVRC_TG_STATUS, 0U);
		level(SP1_EVT_AVRC_TG_VOL_LEVEL, 3U, 60U);
		assert(heard.moves == 1U && heard.was == 30U && heard.pct == 60U && g_phone_vol == 60U);
	}
	// nor is one the headset refused
	controls();
	assert(sp1_cybt_avrcp_set_vol_pct(60U) == 0);
	verdict(7U, g_vol_tag);
	level(SP1_EVT_AVRC_CT_VOL_LEVEL, 5U, 60U);
	assert(heard.dials == 1U && heard.dial == 60U && !sp1_cybt_abs_vol_confirmed());

	// the verdict for a level that had to wait may come after a second
	controls();
	assert(sp1_cybt_avrcp_set_vol_pct(60U) == 0);
	now += CYBT_VOL_WAIT_MS;
	sp1_cybt_poll();
	assert(!sp1_cybt_vol_pending() && !sp1_cybt_abs_vol_confirmed());
	(void)sp1_cybt_take_vol_sync_dirty();
	verdict(0U, g_vol_tag);
	assert(sp1_cybt_abs_vol_confirmed() && sp1_cybt_take_vol_sync_dirty());
	// a controller from before the tags is still believed
	assert(sp1_cybt_avrcp_set_vol_pct(50U) == 0);
	rx1(SP1_EVT_AVRC_CT_STATUS, 0U);
	assert(!sp1_cybt_vol_pending() && sp1_cybt_abs_vol_confirmed());

	// two levels wait for the phone, the first answer only speaks for the first
	controls();
	assert(sp1_cybt_tell_phone(60U) == 0 && sp1_cybt_tell_phone(70U) == 0);
	phone_took(60U);
	assert(g_phone_vol == 60U);
	now += CYBT_ECHO_MS;
	level(SP1_EVT_AVRC_TG_VOL_LEVEL, 3U, 66U);
	assert(heard.moves == 1U && heard.was == 60U && heard.pct == 66U);
	// the second one arrives long after it was sent, its echo is still one
	controls();
	assert(sp1_cybt_tell_phone(60U) == 0 && sp1_cybt_tell_phone(70U) == 0);
	phone_took(60U);
	now += CYBT_ECHO_MS + 100U;
	phone_took(70U);
	level(SP1_EVT_AVRC_TG_VOL_LEVEL, 3U, 70U);
	assert(!heard.moves && g_phone_vol == 70U);
	// an answer that failed or names no level moves nothing
	rx1(SP1_EVT_AVRC_TG_STATUS, 0U);
	rx(SP1_EVT_AVRC_TG_STATUS, (const uint8_t[]){ 7U, 20U }, 2U);
	assert(g_phone_vol == 70U);
	sp1_cybt_set_tg_cbs(NULL, NULL, NULL, NULL, NULL);
}

static uint8_t set_level(uint8_t pct)
{
	sends = 0U;
	assert(sp1_cybt_avrcp_set_vol_pct(pct) == 0 && sends == 1U && sent[0].op == SP1_CMD_AVRC_CT_VOL_LEVEL);
	assert(sent[0].arg[0] == 5U && sent[0].arg[2] == pct && sent[0].arg[3]);
	return sent[0].arg[3];
}

// what the diag shows of every level, sent and answered
static void test_volume_counts(void)
{
	sp1_cybt_diag_t d;

	controls();
	sp1_cybt_diag(&d);
	const uint32_t tx = d.vol_tx, back = d.vol_rx;

	assert(d.ct);
	const uint8_t a = set_level(50U);

	sp1_cybt_diag(&d);
	assert(d.vol_tx == tx + 1U && d.vol_rx == back);
	verdict(CYBT_STATUS_IN_PROGRESS, a);
	sp1_cybt_diag(&d);
	assert(d.vol_rx == back);
	verdict(BTV2_VOL_SILENT, a);
	sp1_cybt_diag(&d);
	assert(d.vol_rx == back + 1U && d.vol_status == BTV2_VOL_SILENT && !sp1_cybt_abs_vol_confirmed());
	verdict(0U, set_level(60U));
	sp1_cybt_diag(&d);
	assert(d.vol_tx == tx + 2U && d.vol_rx == back + 2U && !d.vol_status && sp1_cybt_abs_vol_confirmed());
	// one that never left is not counted, and without a channel none leaves
	rx(SP1_EVT_AVRC_CT_DISCONN, (const uint8_t[]){ 5U, 0U, 0U }, 3U);
	assert(sp1_cybt_avrcp_set_vol_pct(70U) == -ENOTCONN);
	sp1_cybt_diag(&d);
	assert(d.vol_tx == tx + 2U && !d.ct);
	sp1_cybt_set_enabled(false);
	sp1_cybt_diag(&d);
	assert(!d.vol_tx && !d.vol_rx && d.vol_status == -1 && !d.ct);
	sp1_cybt_set_tg_cbs(NULL, NULL, NULL, NULL, NULL);
}

static void test_verdicts(void)
{
	// the verdict for a level still sits in the ring when the next level goes out
	for (unsigned how = 0U; how < 4U; ++how) {
		controls();
		const uint8_t a = set_level(how & 1U ? 30U : 90U), b = set_level(30U);

		assert(a != b);
		(void)sp1_cybt_take_vol_sync_dirty();
		verdict(how & 2U ? 7U : 0U, a);
		sp1_cybt_poll();
		assert(sp1_cybt_vol_pending() && !sp1_cybt_abs_vol_confirmed() && !sp1_cybt_take_vol_sync_dirty());
		assert(g_headset_echo.armed && sp1_cybt_headset_pct() == 30U);
		if (how & 2U) {
			// its own never comes
			now += CYBT_VOL_WAIT_MS;
			sp1_cybt_poll();
			assert(!sp1_cybt_vol_pending() && !sp1_cybt_abs_vol_confirmed());
			verdict(0U, a);
			assert(!sp1_cybt_abs_vol_confirmed());
		}
		verdict(0U, b);
		assert(!sp1_cybt_vol_pending() && sp1_cybt_abs_vol_confirmed() && sp1_cybt_take_vol_sync_dirty());
		// and nothing older takes that back
		verdict(7U, a);
		assert(sp1_cybt_abs_vol_confirmed());
	}
	// the tag wraps past zero
	controls();
	for (unsigned i = 0U, was = 0U; i < 600U; ++i) {
		const uint8_t tag = set_level(50U);

		assert(tag != was);
		was = tag;
		verdict(0U, tag);
		assert(!sp1_cybt_vol_pending());
	}
	sp1_cybt_set_tg_cbs(NULL, NULL, NULL, NULL, NULL);
}

// a turn that was still in the ring when a level went out does not become the level the headset took
static void test_crossing(void)
{
	for (unsigned how = 0U; how < 8U; ++how) {
		const bool command = how & 1U, ok = how & 2U, late = how & 4U;

		controls();
		verdict(0U, set_level(50U));
		assert(heard.takes == 1U && heard.took == 50U);
		const uint8_t tag = set_level(90U);

		turned(30U, command);
		assert(heard.dials == 1U && heard.dial == 30U && heard.command == command && sp1_cybt_headset_pct() == 30U);
		assert(sp1_cybt_vol_pending() && !g_headset_echo.armed);
		if (late) {
			now += CYBT_VOL_WAIT_MS;
			sp1_cybt_poll();
			assert(!sp1_cybt_vol_pending() && !sp1_cybt_abs_vol_confirmed());
		}
		verdict(ok ? 0U : 7U, tag);
		assert(!sp1_cybt_vol_pending() && sp1_cybt_abs_vol_confirmed() == ok);
		assert(sp1_cybt_headset_pct() == (ok ? 90U : 30U) && heard.takes == 1U + ok && heard.took == (ok ? 90U : 50U));
		// a turn after the verdict counts as ever
		turned(30U, command);
		assert(heard.dials == 2U && sp1_cybt_headset_pct() == 30U && sp1_cybt_abs_vol_confirmed() == ok);
	}

	// the one that waited has failed, what the one before it got is not about the latest level
	controls();
	const uint8_t a = set_level(90U), b = set_level(30U);

	turned(40U, true);
	verdict(7U, b);
	verdict(0U, a);
	assert(!heard.takes && !sp1_cybt_abs_vol_confirmed() && !sp1_cybt_vol_pending() && sp1_cybt_headset_pct() == 40U);
	// and nothing is taken over before anything was sent
	controls();
	turned(40U, false);
	verdict(0U, 0U);
	assert(!heard.takes && !sp1_cybt_abs_vol_confirmed() && sp1_cybt_headset_pct() == 40U);
	sp1_cybt_set_tg_cbs(NULL, NULL, NULL, NULL, NULL);
}

// the wait is over before the headset is turned, the command is not until its verdict
// the controller settles a level within half a second, the wait here ends after that and no sooner
static void test_volume_wait(void)
{
	for (unsigned late = 0U; late < 2U; ++late) {
		controls();
		const uint8_t tag = set_level(60U);

		now += late ? 1200U : 1199U;
		sp1_cybt_poll();
		assert(sp1_cybt_vol_pending() == !late && sp1_cybt_vol_in_flight());
		verdict(0U, tag);
		assert(!sp1_cybt_vol_pending() && sp1_cybt_abs_vol_confirmed());
	}
	sp1_cybt_set_tg_cbs(NULL, NULL, NULL, NULL, NULL);
}

static void test_late_turn(void)
{
	// a rejection comes soon, one that waited behind another level later, both with the same status
	static const struct { uint8_t status; uint32_t turn, verdict; } ends[] = {
		{ 0U, 1300U, 1400U }, { 7U, 1300U, 1400U }, { 7U, 1900U, 2000U },
	};

	for (unsigned i = 0U; i < 2U * ARRAY_SIZE(ends); ++i) {
		const bool command = i & 1U, ok = !ends[i / 2U].status;

		controls();
		assert(!sp1_cybt_vol_in_flight());
		const uint8_t tag = set_level(90U);
		const uint32_t from = now;

		assert(sp1_cybt_vol_pending() && sp1_cybt_vol_in_flight());
		now = from + CYBT_VOL_WAIT_MS;
		sp1_cybt_poll();
		assert(!sp1_cybt_vol_pending() && sp1_cybt_vol_in_flight() && !sp1_cybt_abs_vol_confirmed());
		now = from + ends[i / 2U].turn;
		turned(30U, command);
		assert(heard.dials == 1U && heard.dial == 30U && sp1_cybt_vol_in_flight());
		(void)sp1_cybt_take_vol_sync_dirty();
		now = from + ends[i / 2U].verdict;
		verdict(ends[i / 2U].status, tag);
		assert(!sp1_cybt_vol_in_flight() && sp1_cybt_abs_vol_confirmed() == ok);
		assert(heard.takes == ok && sp1_cybt_headset_pct() == (ok ? 90U : 30U));
		// a verdict counts once
		verdict(ok ? 7U : 0U, tag);
		assert(sp1_cybt_abs_vol_confirmed() == ok && heard.takes == ok);
		// the level the main loop sends after the hold
		now = from + ends[i / 2U].turn + CYBT_ECHO_MS;
		verdict(0U, set_level(30U));
		assert(!sp1_cybt_vol_in_flight() && sp1_cybt_abs_vol_confirmed() && sp1_cybt_headset_pct() == 30U);
	}

	// a level that goes out in between takes over, whatever comes for the old one
	for (unsigned ok = 0U; ok < 2U; ++ok) {
		controls();
		const uint8_t a = set_level(90U);

		now += CYBT_VOL_WAIT_MS;
		sp1_cybt_poll();
		turned(30U, true);
		const uint8_t b = set_level(30U);

		verdict(ok ? 0U : 7U, a);
		assert(sp1_cybt_vol_pending() && sp1_cybt_vol_in_flight() && !heard.takes && sp1_cybt_headset_pct() == 30U);
		verdict(0U, b);
		assert(!sp1_cybt_vol_in_flight() && sp1_cybt_abs_vol_confirmed() && heard.took == 30U);
	}

	// nothing stays open past its channel, its link, or a controller that names no tag
	for (unsigned how = 0U; how < 4U; ++how) {
		controls();
		(void)set_level(90U);
		now += CYBT_VOL_WAIT_MS;
		sp1_cybt_poll();
		assert(sp1_cybt_vol_in_flight());
		if (how == 0U) rx(SP1_EVT_AVRC_CT_DISCONN, (const uint8_t[]){ 5U, 0U, 0U }, 3U);
		if (how == 1U) assert(sp1_cybt_disconnect() == 0);
		if (how == 2U) sp1_cybt_set_enabled(false);
		if (how == 3U) rx1(SP1_EVT_AVRC_CT_STATUS, 0U);
		assert(!sp1_cybt_vol_in_flight() && !sp1_cybt_vol_pending());
	}
	sp1_cybt_set_tg_cbs(NULL, NULL, NULL, NULL, NULL);
}

// our level is on the air, the headset commands another one and reports ours before its verdict
static void test_crossed_notice(void)
{
	static const uint8_t levels[] = { 30U, 0U };

	for (unsigned how = 0U; how < 16U; ++how) {
		const uint8_t pct = levels[how & 1U];
		const bool late = how & 2U, queued = how & 4U, ok = how & 8U;

		controls();
		const uint8_t a = set_level(90U);

		now += 400U;
		if (late) now += 800U;
		sp1_cybt_poll();
		assert(sp1_cybt_vol_pending() == !late && sp1_cybt_vol_in_flight());
		turned(pct, true);
		assert(heard.dials == 1U && heard.dial == pct);
		now += CYBT_ECHO_MS;
		// the level the main loop sends after the hold waits behind ours
		const uint8_t b = queued ? set_level(pct) : 0U;

		now += CYBT_ECHO_MS;
		for (unsigned i = 0U; i < 2U; ++i) turned(90U, false);
		// a headset with sixteen steps
		turned(88U, false);
		assert(heard.dials == 1U && sp1_cybt_headset_pct() == pct && sp1_cybt_vol_in_flight());
		verdict(ok ? 0U : 7U, a);
		assert(heard.takes == (ok && !queued) && sp1_cybt_vol_in_flight() == queued);
		if (queued) verdict(0U, b);
		// after the last verdict it is the main loop that knows whether this is news
		turned(90U, false);
		assert(heard.dials == 2U && heard.dial == 90U && !heard.command);
	}

	// ours again, but as a command, and any other level, are what the headset wants
	for (unsigned command = 0U; command < 2U; ++command) {
		controls();
		const uint8_t a = set_level(90U);

		turned(0U, true);
		turned(command ? 90U : 60U, command);
		assert(heard.dials == 2U && heard.dial == (command ? 90U : 60U) && heard.command == command);
		// that other turn does not make ours a new one
		turned(90U, false);
		assert(heard.dials == 2U);
		verdict(0U, a);
		assert(sp1_cybt_abs_vol_confirmed() && heard.took == 90U);
	}

	// one that still waited fails at once, the notice is about the one before it
	controls();
	const uint8_t first = set_level(40U), next = set_level(90U);

	turned(20U, true);
	verdict(7U, next);
	turned(40U, false);
	assert(heard.dials == 1U && sp1_cybt_headset_pct() == 20U);
	verdict(0U, first);
	turned(40U, false);
	assert(heard.dials == 2U);

	// a verdict that got lost does not keep the headset from being heard, neither does the next one once it came
	for (unsigned how = 0U; how < 3U; ++how) {
		controls();
		(void)set_level(90U);
		turned(20U, true);
		if (how == 1U) verdict(0U, set_level(20U));
		else if (how == 2U) rx1(SP1_EVT_AVRC_CT_STATUS, 0U);
		else now += CYBT_TAG_MS;
		turned(90U, false);
		assert(heard.dials == 2U && heard.dial == 90U);
	}

	// a command from before our level says nothing about its notice, nor does one on another channel
	controls();
	turned(30U, true);
	(void)set_level(90U);
	control(SP1_EVT_AVRC_CT_CONNECTED, 0xA0U, 5U);
	turned(90U, false);
	assert(heard.dials == 2U);
	sp1_cybt_set_tg_cbs(NULL, NULL, NULL, NULL, NULL);
}

// a new control channel starts from nothing, whether the last one ended or not, on any handle
static void test_new_channel(void)
{
	for (unsigned how = 0U; how < 12U; ++how) {
		const bool closed = how & 1U, taken = how & 2U;
		const uint8_t handle = how < 4U ? 5U : 6U;
		const uint8_t channel[] = { 0xA0U, 0, 0, 0, 0, 0, how >= 8U, handle, 0 };

		controls();
		const uint8_t tag = set_level(70U);

		if (taken) verdict(0U, tag);
		assert(sp1_cybt_abs_vol_confirmed() == taken && sp1_cybt_vol_in_flight() == !taken);
		(void)sp1_cybt_take_vol_sync_dirty();
		const uint32_t epoch = sp1_cybt_headset_epoch();

		if (how >= 8U) {
			// one that failed to open replaces nothing
			rx(SP1_EVT_AVRC_CT_CONNECTED, channel, sizeof(channel));
			assert(sp1_cybt_headset_epoch() == epoch && sp1_cybt_headset_pct() == 70U && !sp1_cybt_take_vol_sync_dirty());
			assert(sp1_cybt_abs_vol_confirmed() == taken && sp1_cybt_vol_in_flight() == !taken);
			continue;
		}
		if (closed) queue(SP1_EVT_AVRC_CT_DISCONN, (const uint8_t[]){ 5U, 0U, 0U }, 3U);
		queue(SP1_EVT_AVRC_CT_CONNECTED, channel, sizeof(channel));
		sp1_cybt_poll();
		assert(audio_connected() && g_ct.connected && g_ct.handle == handle && sp1_cybt_headset_epoch() != epoch);
		assert(!sp1_cybt_vol_pending() && !sp1_cybt_vol_in_flight() && !sp1_cybt_abs_vol_confirmed());
		assert(sp1_cybt_headset_pct() == 255U && g_vol_sent_pct == 255U && !g_headset_echo.armed);
		assert(sp1_cybt_take_vol_sync_dirty());
		// what comes for the old one is about nothing
		verdict(0U, tag);
		assert(!sp1_cybt_abs_vol_confirmed() && heard.takes == taken);
		sends = 0U;
		assert(sp1_cybt_avrcp_set_vol_pct(70U) == 0 && sent[0].arg[0] == handle && sent[0].arg[3] != tag);
		verdict(0U, sent[0].arg[3]);
		assert(sp1_cybt_abs_vol_confirmed() && heard.takes == taken + 1U);
		// and the same level as a command, with the channel in the same poll
		const uint32_t before = sp1_cybt_headset_epoch();

		queue(SP1_EVT_AVRC_CT_CONNECTED, channel, sizeof(channel));
		queue(SP1_EVT_AVRC_CT_VOL_LEVEL, (const uint8_t[]){ handle, 0U, 70U, 1U }, BTV2_EVT_AVRC_CT_VOL_LEN);
		sp1_cybt_poll();
		assert(heard.dials == 1U && heard.dial == 70U && heard.command && sp1_cybt_headset_epoch() != before);
		assert(!sp1_cybt_abs_vol_confirmed() && !sp1_cybt_vol_in_flight());
	}
	sp1_cybt_set_tg_cbs(NULL, NULL, NULL, NULL, NULL);
}

// a tag comes back only once the controller has nothing more to say about it
static void test_tag_reuse(void)
{
	// one stays on the air while every later level replaces the one that waits
	controls();
	g_vol_seq = 0U;
	const uint8_t a = set_level(90U);
	uint8_t b = 0U;

	assert(a == 1U);
	for (unsigned i = 0U; i < 600U; ++i) {
		const uint8_t was = b;

		now += 3U;
		b = set_level((uint8_t)(i % 90U));
		assert(b != a && b != was);
		if (was) verdict(7U, was);
	}
	assert(!heard.takes && sp1_cybt_vol_pending());
	verdict(0U, a);
	assert(!heard.takes && !sp1_cybt_abs_vol_confirmed() && sp1_cybt_vol_pending() && g_vol_tag == b);
	verdict(0U, b);
	assert(heard.takes == 1U && heard.took == 599U % 90U && sp1_cybt_abs_vol_confirmed());
	for (unsigned i = 0U; i < ARRAY_SIZE(g_vol_live); ++i) assert(!g_vol_live[i]);
	// once it had its verdict it may be used again
	bool again = false;

	for (unsigned i = 0U; i < 255U; ++i) {
		const uint8_t tag = set_level(50U);

		again |= tag == a;
		verdict(0U, tag);
	}
	assert(again);

	// with every tag out nothing goes, until one is back or none can come any more
	controls();
	uint8_t tag = 0U;

	for (unsigned i = 0U; i < 255U; ++i) tag = set_level(50U);
	const uint8_t old = (uint8_t)(tag == 255U ? 1U : tag + 1U);

	sends = 0U;
	assert(sp1_cybt_avrcp_set_vol_pct(60U) == -EAGAIN && !sends && g_vol_tag == tag && sp1_cybt_headset_pct() == 50U);
	verdict(7U, old);
	assert(set_level(60U) == old);
	now += CYBT_TAG_MS - 1U;
	assert(sp1_cybt_avrcp_set_vol_pct(70U) == -EAGAIN);
	++now;
	b = set_level(70U);
	verdict(0U, b);
	assert(sp1_cybt_abs_vol_confirmed());

	// a controller from before the tags never fills the list
	controls();
	for (unsigned i = 0U; i < 600U; ++i) {
		(void)set_level(50U);
		if (i & 1U) rx1(SP1_EVT_AVRC_CT_STATUS, 0U);
	}
	// a new channel does not free a tag that is still on its way, a controller that starts again does
	controls();
	tag = set_level(50U);
	control(SP1_EVT_AVRC_CT_CONNECTED, 0xA0U, 5U);
	for (unsigned i = 0U; i < 300U; ++i) {
		b = set_level(50U);
		assert(b != tag);
		verdict(0U, b);
	}
	assert(g_vol_live[tag / 32U] & BIT(tag % 32U));
	rx1(CYBT_EVT_DEVICE_STARTED, 0U);
	assert(!(g_vol_live[tag / 32U] & BIT(tag % 32U)));
	sp1_cybt_set_tg_cbs(NULL, NULL, NULL, NULL, NULL);
}

// the headset names a level in the same poll that brings its channel, or after a level that could not go out
static void test_first_command(void)
{
	static const uint8_t levels[] = { 0U, 25U };
	const uint8_t link[] = { 0xA0U, 0, 0, 0, 0, 0, 0x41, 0, 0, 1 }, channel[] = { 0xA0U, 0, 0, 0, 0, 0, 0, 5U, 0 };

	for (unsigned i = 0U; i < 3U * ARRAY_SIZE(levels); ++i) {
		const uint8_t pct = levels[i % ARRAY_SIZE(levels)];
		const unsigned how = i / (unsigned)ARRAY_SIZE(levels);

		listen();
		if (how) connected(0xA0U);
		assert(sp1_cybt_avrcp_set_vol_pct(70U) == -ENOTCONN && !sp1_cybt_vol_in_flight());
		(void)sp1_cybt_take_vol_sync_dirty();
		if (!how) queue(CYBT_EVT_AUDIO_CONNECTED, link, sizeof(link));
		queue(SP1_EVT_AVRC_CT_CONNECTED, channel, sizeof(channel));
		if (how == 2U) {
			sp1_cybt_poll();
			assert(!heard.dials && sp1_cybt_take_vol_sync_dirty());
		}
		queue(SP1_EVT_AVRC_CT_VOL_LEVEL, (const uint8_t[]){ 5U, 0U, pct, 1U }, BTV2_EVT_AVRC_CT_VOL_LEN);
		sends = 0U;
		sp1_cybt_poll();
		assert(heard.dials == 1U && heard.dial == pct && heard.command && sp1_cybt_headset_pct() == pct);
		assert(sp1_cybt_take_vol_sync_dirty() == (how != 2U));
		assert(!did_send(SP1_CMD_AVRC_CT_VOL_LEVEL, 5U) && !sp1_cybt_vol_in_flight() && !sp1_cybt_abs_vol_confirmed());
	}
	sp1_cybt_set_tg_cbs(NULL, NULL, NULL, NULL, NULL);
}

// only a notice can be an echo, a command counts even with the level we just sent
static void test_commands(void)
{
	static const uint8_t steps[][2] = { { 2U, 0U }, { 40U, 42U }, { 40U, 41U }, { 42U, 40U }, { 65U, 65U } };

	for (unsigned i = 0U; i < ARRAY_SIZE(steps); ++i) {
		for (unsigned command = 0U; command < 2U; ++command) {
			const uint8_t was = steps[i][0], pct = steps[i][1];

			controls();
			verdict(0U, set_level(was));
			now += 50U;
			turned(pct, command);
			assert(heard.dials == (command || pct != was) && sp1_cybt_headset_pct() == pct);
			assert(!heard.dials || (heard.dial == pct && heard.command == command));
		}
	}
	// away and back inside the window
	controls();
	verdict(0U, set_level(65U));
	turned(40U, true);
	turned(65U, true);
	assert(heard.dials == 2U && heard.dial == 65U && sp1_cybt_headset_pct() == 65U);
	// a controller from before the mark only sends notices
	level(SP1_EVT_AVRC_CT_VOL_LEVEL, 5U, 40U);
	assert(heard.dials == 3U && !heard.command);
	sp1_cybt_set_tg_cbs(NULL, NULL, NULL, NULL, NULL);
}

// a level goes out with the number of the channel it is meant for
static void test_phone_channel(void)
{
	controls();
	for (uint8_t gen = 254U; gen != 3U; gen = gen == 255U ? 1U : gen + 1U) {
		phone_up(3U, gen);
		sends = 0U;
		assert(sp1_cybt_tell_phone(70U) == 0);
		assert(sends == 1U && sent[0].op == SP1_CMD_AVRC_TG_VOL_LEVEL && sent[0].arg[0] == 3U && sent[0].arg[2] == 70U);
		assert(sent[0].arg[3] == gen);
	}
	sp1_cybt_set_tg_cbs(NULL, NULL, NULL, NULL, NULL);
}

static void test_control_handles(void)
{
	const uint8_t gone[2][3] = { { 5 }, { 3 } };

	// only the channel of the connected phone moves its level
	listen();
	level(SP1_EVT_AVRC_TG_VOL_LEVEL, 0U, 80U);
	assert(!heard.moves && g_phone_vol == 255U);
	controls();
	rx(SP1_EVT_AVRC_CT_DISCONN, gone[0], 3U);
	level(SP1_EVT_AVRC_TG_VOL_LEVEL, 5U, 80U);
	level(SP1_EVT_AVRC_CT_VOL_LEVEL, 5U, 80U);
	assert(!heard.moves && !heard.dials && g_phone_vol == 30U && sp1_cybt_headset_pct() == 255U);
	// the end of an old channel does not touch the new one
	control(SP1_EVT_AVRC_CT_CONNECTED, 0xA0U, 6U);
	control(SP1_EVT_AVRC_TG_CONNECTED, 0xB0U, 4U);
	rx(SP1_EVT_AVRC_CT_DISCONN, gone[0], 3U);
	rx(SP1_EVT_AVRC_TG_DISCONN, gone[1], 3U);
	assert(g_ct.connected && sp1_cybt_phone_control());
	level(SP1_EVT_AVRC_TG_VOL_LEVEL, 3U, 80U);
	assert(!heard.moves && g_phone_vol == 255U);
	level(SP1_EVT_AVRC_TG_VOL_LEVEL, 4U, 80U);
	level(SP1_EVT_AVRC_CT_VOL_LEVEL, 6U, 81U);
	assert(heard.moves == 1U && heard.was == 255U && heard.dials == 1U);
	// a phone that is gone says nothing any more
	rx(SP1_EVT_AVRC_TG_DISCONN, (const uint8_t[]){ 4U, 0U, 0U }, 3U);
	level(SP1_EVT_AVRC_TG_VOL_LEVEL, 4U, 20U);
	phone_took(20U);
	assert(heard.moves == 1U && g_phone_vol == 255U && !sp1_cybt_phone_control());
	// every channel is a new one, even on the same handle, with or without an end in between
	assert(!sp1_cybt_phone_link());
	uint32_t last = 0U;
	for (unsigned i = 0U; i < 4U; ++i) {
		if (i & 1U) rx(SP1_EVT_AVRC_TG_DISCONN, gone[1], 3U);
		control(SP1_EVT_AVRC_TG_CONNECTED, 0xB0U, 3U);
		assert(sp1_cybt_phone_link() && sp1_cybt_phone_link() != last);
		last = sp1_cybt_phone_link();
	}
	level(SP1_EVT_AVRC_TG_VOL_LEVEL, 3U, 20U);
	assert(sp1_cybt_phone_link() == last);
	g_tg_link = UINT32_MAX;
	control(SP1_EVT_AVRC_TG_CONNECTED, 0xB0U, 3U);
	assert(sp1_cybt_phone_link());
	sp1_cybt_set_tg_cbs(NULL, NULL, NULL, NULL, NULL);
}

static void test_link_roles(void)
{
	const uint8_t p[BTV2_EVT_STATS_LEN] = { [BTV2_STATS_ROLES] = BTV2_ROLE_CENTRAL, BTV2_SWITCH_OK, BTV2_ROLE_PERIPHERAL, 0x21, 0x34, 0x12 };
	sp1_cybt_stats_t st;

	start(BIT(CYBT_PEER_HEADSET));
	rx(SP1_EVT_STATS, p, sizeof(p));
	sp1_cybt_stats(&st);
	assert(st.role[0] == BTV2_ROLE_CENTRAL && st.switched[0] == BTV2_SWITCH_OK);
	assert(st.role[1] == BTV2_ROLE_PERIPHERAL && st.switched[1] == 0x21U);
	assert(st.snk_gap_ms == 0x1234U);
	// the counters around it stay where they were
	assert(!st.rx_pkts && !st.tx_sent && !st.tx_drops && !st.xoff_hits && !st.codec && !st.rate && !st.flags && !st.bp);
}

static void test_pair_bond_timeout(void)
{
	// both peers bonded so phone discovery does not mix into the assertion
	search(BIT(CYBT_PEER_HEADSET) | BIT(CYBT_PEER_PHONE));
	expect(SP1_CMD_SRC_CONNECT, 0xA0U);
	now += CYBT_PAIR_BOND_MS - 1U;
	sp1_cybt_poll();
	assert(!sends && g_cybt.state == CYBT_STATE_CONNECTING);
	now += 1U;
	sp1_cybt_poll();
	assert(sends == 2U && sent[0].op == SP1_CMD_SRC_DISCONNECT &&
	       sent[1].op == SP1_CMD_INQUIRY && sent[1].arg[0] == 1U);
	assert(g_find && g_find_bad_n == 1U);
	// pairing started during an active scan keeps the 4 s timeout on the bonded page
	start(BIT(CYBT_PEER_HEADSET) | BIT(CYBT_PEER_PHONE));
	assert(sp1_cybt_scan() == 0);
	sends = 0U;
	assert(sp1_cybt_auto_pair() == 0);
	expect(SP1_CMD_INQUIRY, 0U);
	rx1(CYBT_EVT_INQUIRY_COMPLETE, 0U);
	expect(SP1_CMD_SRC_CONNECT, 0xA0U);
	now += CYBT_PAIR_BOND_MS - 1U;
	sp1_cybt_poll();
	assert(!sends && g_cybt.state == CYBT_STATE_CONNECTING);
	now += 1U;
	sp1_cybt_poll();
	assert(sends == 2U && sent[0].op == SP1_CMD_SRC_DISCONNECT &&
	       sent[1].op == SP1_CMD_INQUIRY && sent[1].arg[0] == 1U);
	// manual pair_first during pending scan cancel clears the bonded timeout
	start(BIT(CYBT_PEER_HEADSET) | BIT(CYBT_PEER_PHONE));
	assert(sp1_cybt_scan() == 0);
	found(2, ZONE, -40, "other");
	sends = 0U;
	assert(sp1_cybt_auto_pair() == 0);
	expect(SP1_CMD_INQUIRY, 0U);
	assert(sp1_cybt_pair_first() == 0);
	sends = 0U;
	now += CYBT_STOP_SCAN_MS;
	sp1_cybt_poll();
	expect(SP1_CMD_SRC_CONNECT, 2U);
	now += CYBT_PAIR_BOND_MS;
	sp1_cybt_poll();
	assert(!sends && g_cybt.state == CYBT_STATE_CONNECTING);
	now += CYBT_CONNECT_TIMEOUT_MS - CYBT_PAIR_BOND_MS;
	sp1_cybt_poll();
	assert(sends == 2U && sent[0].op == SP1_CMD_SRC_DISCONNECT &&
	       sent[1].op == SP1_CMD_INQUIRY && g_cybt.state == CYBT_STATE_SCANNING);
	// a normal reconnect keeps the full connect timeout
	start(BIT(CYBT_PEER_HEADSET) | BIT(CYBT_PEER_PHONE));
	sends = 0U;
	assert(sp1_cybt_connect_headset() == 0);
	sp1_cybt_poll();
	expect(SP1_CMD_SRC_CONNECT, 0xA0U);
	now += CYBT_PAIR_BOND_MS;
	sp1_cybt_poll();
	assert(!sends && g_cybt.state == CYBT_STATE_CONNECTING);
	now += CYBT_CONNECT_TIMEOUT_MS - CYBT_PAIR_BOND_MS;
	sp1_cybt_poll();
	assert(sends == 1U && sent[0].op == SP1_CMD_SRC_DISCONNECT &&
	       g_cybt.state == CYBT_STATE_IDLE);
}

static struct { unsigned n; uint16_t op, len; uint8_t first; } ble;
static void on_ble(uint16_t op, const uint8_t *data, uint16_t n)
{
	++ble.n;
	ble.op = op;
	ble.len = n;
	ble.first = n ? data[0] : 0U;
}

// the control link needs our image with the group in it, and hears of every restart
static void test_control_link(void)
{
	uint8_t version[43] = { 2U };
	const uint8_t on = 1U, note[] = { 0x24, 0, 0x81 };

	sp1_cybt_set_ble_cb(on_ble);
	boot(BIT(CYBT_PEER_HEADSET));
	assert(ble.n && !ble.op && !ble.len);
	ble.n = 0U;
	rx1(CYBT_EVT_DEVICE_STARTED, 0U);
	assert(ble.n == 1U && !ble.op && !ble.len);
	sends = 0U;
	assert(sp1_cybt_ble_cmd(SP1_CMD_BLE_SCAN, &on, 1U) == -ENODEV && !sends);
	rx(CYBT_EVT_MISC_VERSION, version, sizeof(version));
	assert(sp1_cybt_ble_cmd(SP1_CMD_BLE_SCAN, &on, 1U) == -ENODEV && !sends);
	version[11U + CYBT_GROUP_GATT / 8U] = 1U << (CYBT_GROUP_GATT % 8U);
	rx(CYBT_EVT_MISC_VERSION, version, sizeof(version));
	assert(sp1_cybt_ble_cmd(SP1_CMD_BLE_SCAN, &on, 1U) == 0);
	expect(SP1_CMD_BLE_SCAN, 1U);
	rx(SP1_EVT_BLE_NOTIFY, note, sizeof(note));
	assert(ble.n == 2U && ble.op == SP1_EVT_BLE_NOTIFY && ble.len == 3U && ble.first == 0x24U);
	// a restart forgets the groups until they are told again
	rx1(CYBT_EVT_DEVICE_STARTED, 0U);
	assert(ble.n == 3U && !ble.op && sp1_cybt_ble_cmd(SP1_CMD_BLE_SCAN, &on, 1U) == -ENODEV);
	sp1_cybt_set_ble_cb(NULL);
}

int main(void)
{
	// the clock wraps inside the tests
	now = 0xFFFFFFFFU - 20000U;
	assert(sp1_cybt_init() == 0);
	test_visible();
	test_defer();
	test_retry();
	test_bounds();
	test_leave();
	test_late();
	test_window();
	test_service();
	test_status();
	test_codec();
	test_codec_mode();
	test_start_failure();
	test_reopen();
	test_step_down();
	test_pair_pending();
	test_drain();
	test_load();
	test_dial();
	test_echo();
	test_volume_counts();
	test_verdicts();
	test_crossing();
	test_volume_wait();
	test_late_turn();
	test_crossed_notice();
	test_new_channel();
	test_tag_reuse();
	test_first_command();
	test_commands();
	test_phone_channel();
	test_control_handles();
	test_link_roles();
	test_pair_bond_timeout();
	test_control_link();
	puts("HEADSET SEARCH TESTS: PASS");
	return 0;
}
