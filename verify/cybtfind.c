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
struct ring_buf { int unused; };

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
static uint32_t ring_buf_space_get(struct ring_buf *r) { (void)r; return 0U; }
static uint32_t ring_buf_put(struct ring_buf *r, const uint8_t *p, uint32_t n) { (void)r; (void)p; return n; }
static uint32_t ring_buf_get(struct ring_buf *r, uint8_t *p, uint32_t n) { (void)r; (void)p; (void)n; return 0U; }
static void ring_buf_reset(struct ring_buf *r) { (void)r; }
static int k_thread_stack_space_get(struct k_thread *t, size_t *n) { (void)t; *n = 0U; return 0; }
static void k_thread_name_set(struct k_thread *t, const char *name) { (void)t; (void)name; }
#define k_thread_create(t, stack, n, entry, a, b, c, prio, opt, wait) ((void)(t), (void)(stack), (void)(entry))

#include "../fw/drivers/cybt.c"

static struct sent { uint16_t op; uint8_t arg[8]; } sent[64];
static unsigned sends;

int sp1_hciuart_send(const uint8_t *data, size_t n, uint32_t timeout_ms)
{
	(void)timeout_ms;
	assert(sends < ARRAY_SIZE(sent) && n >= CYBT_HDR_LEN);
	sent[sends].op = cybt_rd16(data + 1);
	memcpy(sent[sends++].arg, data + CYBT_HDR_LEN, MIN(n - CYBT_HDR_LEN, sizeof(sent[0].arg)));
	return 0;
}
int sp1_hciuart_init(void) { return 0; }
int sp1_hciuart_open(uint32_t baud) { (void)baud; return 0; }
void sp1_hciuart_close(void) {}
int sp1_hciuart_rts_strap(bool hold_low, bool (*keep)(void)) { (void)hold_low; (void)keep; return 0; }
void sp1_hciuart_poll_close(void) {}
size_t sp1_hciuart_read(uint8_t *dst, size_t n) { (void)dst; (void)n; return 0U; }
void sp1_hciuart_wait(uint32_t timeout_ms) { (void)timeout_ms; }
void sp1_hciuart_kick(void) {}
uint32_t sp1_hciuart_bytes(void) { return 0U; }
void sp1_board_bt_reset(bool assert) { (void)assert; }
void sp1_board_bt_csn(bool high) { (void)high; }
const uint8_t *sp1_hcd_store(size_t *n) { static const uint8_t store[1]; *n = 1U; return store; }

// the image always loads at the reset rate
static unsigned loads;
static cybt_boot_err load_result;
cybt_boot_err cybt_boot(const cybt_link *link, const uint8_t *store, size_t n, bool fast, cybt_boot_diag *diag)
{
	(void)link; (void)store; (void)n;
	assert(!fast);
	++loads;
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

static void test_load(void)
{
	boot(0U);
	g_v2 = false;
	loads = 0U;
	load_result = CYBT_BOOT_RECORD;
	g_seen = g_epoch;
	power_up();
	assert(loads == 2U && g_failed && !g_v2);
	g_failed = false;
	load_result = CYBT_BOOT_OK;
	power_up();
	assert(loads == 3U && !g_failed && g_v2);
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
	test_reopen();
	test_load();
	test_pair_bond_timeout();
	puts("HEADSET SEARCH TESTS: PASS");
	return 0;
}
