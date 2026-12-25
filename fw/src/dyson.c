#include "dyson.h"
#include "btv2.h"
#include "cybt.h"
#include "dysongatt.h"
#include "nvs.h"
#include "safety.h"
#include "zone.h"

#include <errno.h>
#include <string.h>

#define SCAN_MS     15000U
#define LINK_MS     15000U
#define FIND_MS     10000U
#define INFO_MS     4000U // optional, older firmware stays silent
#define AUTH_MS     8000U
#define FRAGMENT_MS 40U
// the controller spaces its requests by 100 ms
#define REQUEST_MS  120U
#define VERDICT_MS  3000U
#define SEND_TRIES  5U

typedef enum { OFF = 0, SCANNING, LINKING, FINDING, WATCHING, ASKING, GREETING, PROVING, READY } state_t;

static const char *const state_names[] = { "off", "scanning", "link", "find", "auth", "auth", "auth", "auth", "ready" };

typedef enum { FINE = 0, ABSENT, LINK_LOST, NO_SERVICE, KEY_REFUSED } result_t;

static const char *const result_names[] = { "ok", "not-found", "link-lost", "no-service", "key-refused" };

enum { AUTH = 0, ATTR, FAN, FAN_AUTO, CUSTOM_EQ, CHARS };

static const uint16_t char_ids[CHARS] = {
	DYSON_CHR_AUTH, DYSON_CHR_ATTR, DYSON_CHR_FAN, DYSON_CHR_FAN_AUTO, DYSON_CHR_CUSTOM_EQ
};

// what is left to send once the session is open, lowest first, a newer value replaces one that waits
enum {
	WATCH_ATTR = 0, WATCH_FAN, WATCH_CUSTOM_EQ, SUB_ANC, SUB_EQ, SET_ANC, SET_EQ, SET_FAN_MANUAL, SET_FAN,
	GET_ANC, GET_EQ, JOBS
};
#define JOB(x) (1U << (x))
#define JOBS_OPEN (JOB(WATCH_ATTR) | JOB(WATCH_FAN) | JOB(WATCH_CUSTOM_EQ) | JOB(SUB_ANC) | JOB(SUB_EQ) | JOB(GET_ANC) | JOB(GET_EQ))

typedef struct { uint16_t value, notify, next; } char_t;

static struct {
	state_t state;
	result_t result;
	uint8_t disc; // why the controller lost the link, zero when it was us
	uint32_t now, due;
	char_t chars[CHARS];
	uint8_t key[DYSON_KEY_LEN], account[16], nonce[16];
	uint32_t jobs;
	uint8_t want[SP1_DYSON_COUNT];
	dyson_rx_t rx[2]; // auth and attributes
	// one message at a time, the next fragment goes once the controller took the last
	uint8_t msg[DYSON_HELLO_LEN];
	uint16_t handle, len;
	uint8_t kind, parts, part, tries;
	bool framed, waits;
	uint32_t send_ms;
	void (*on_live)(sp1_dyson_item_t item, uint8_t value);
} g;

static bool due(uint32_t at) { return (int32_t)(g.now - at) >= 0; }

static void enter(state_t state, uint32_t ms)
{
	g.state = state;
	g.due = g.now + ms;
}

static void forget_keys(void)
{
	dyson_wipe(g.key, sizeof(g.key));
	dyson_wipe(g.account, sizeof(g.account));
	dyson_wipe(g.nonce, sizeof(g.nonce));
	dyson_wipe(g.msg, sizeof(g.msg));
}

static void end(result_t result)
{
	const bool was = g.state != OFF;

	g.state = OFF;
	g.result = result;
	g.jobs = 0U;
	g.parts = 0U;
	g.waits = false;
	memset(g.chars, 0, sizeof(g.chars));
	forget_keys();
	memset(g.rx, 0, sizeof(g.rx));
	if (was) (void)sp1_cybt_ble_cmd(SP1_CMD_BLE_DISCONNECT, NULL, 0U);
}

static void post(uint16_t handle, uint16_t len)
{
	g.handle = handle;
	g.len = len;
	g.framed = false;
	g.parts = 1U;
	g.part = g.tries = 0U;
}

static void post_message(unsigned chr, uint8_t kind, size_t len)
{
	post(g.chars[chr].value, (uint16_t)len);
	g.framed = true;
	g.kind = kind;
	g.parts = (uint8_t)dyson_fragments(len);
}

static bool is_request(void)
{
	for (unsigned i = 0U; i < CHARS; ++i) {
		if (g.chars[i].notify && g.chars[i].notify == g.handle) return true;
	}
	return false;
}

static void watch(unsigned chr)
{
	if (!g.chars[chr].notify) return;
	g.msg[0] = 1U;
	g.msg[1] = 0U;
	post(g.chars[chr].notify, 2U);
}

static void send_part(void)
{
	uint8_t out[2U + DYSON_MTU];
	size_t n = g.len;

	btv2_wr_le16(out, g.handle);
	if (g.framed) n = dyson_fragment(g.kind, g.msg, g.len, g.part, out + 2U);
	else memcpy(out + 2U, g.msg, n);
	if (sp1_cybt_ble_cmd(is_request() ? SP1_CMD_BLE_WRITE : SP1_CMD_BLE_WRITE_CMD, out, (uint16_t)(n + 2U))) {
		end(LINK_LOST);
		return;
	}
	g.waits = true;
	g.send_ms = g.now + VERDICT_MS;
}

static void on_written(uint8_t status)
{
	if (!g.waits) return;
	g.waits = false;
	g.send_ms = g.now + (is_request() ? REQUEST_MS : FRAGMENT_MS);
	if (status) {
		// a full queue clears by itself
		if (++g.tries >= SEND_TRIES) end(LINK_LOST);
		else g.send_ms = g.now + REQUEST_MS;
		return;
	}
	g.tries = 0U;
	if (++g.part == g.parts) g.parts = 0U;
}

static void send_hello(void)
{
	uint8_t iv[16];

	if (!sp1_random(iv, sizeof(iv))) {
		end(LINK_LOST);
		return;
	}
	dyson_auth_hello(g.key, g.account, g.nonce, iv, g.msg);
	post_message(AUTH, DYSON_MSG_HELLO, DYSON_HELLO_LEN);
	enter(GREETING, AUTH_MS);
}

static void on_auth(uint8_t kind, const uint8_t *msg, size_t n)
{
	uint8_t challenge[16], iv[16];

	if (g.state == ASKING && kind == DYSON_MSG_INFO) {
		send_hello();
	} else if (g.state == GREETING && kind == DYSON_MSG_CHALLENGE) {
		if (!dyson_auth_check(g.key, g.nonce, msg, n, challenge)) {
			end(KEY_REFUSED);
		} else if (!sp1_random(iv, sizeof(iv))) {
			end(LINK_LOST);
		} else {
			dyson_auth_proof(g.key, challenge, iv, g.msg);
			post_message(AUTH, DYSON_MSG_PROOF, DYSON_PROOF_LEN);
			enter(PROVING, AUTH_MS);
		}
		dyson_wipe(challenge, sizeof(challenge));
	} else if (g.state == PROVING && kind == DYSON_MSG_OPEN) {
		enter(READY, 0U);
		g.result = FINE;
		g.jobs |= JOBS_OPEN;
		dyson_wipe(g.key, sizeof(g.key));
		dyson_wipe(g.nonce, sizeof(g.nonce));
	}
}

static void on_attr(uint8_t kind, const uint8_t *msg, size_t n)
{
	uint16_t id;
	uint8_t value;

	if (g.state != READY || !dyson_attr_parse(kind, msg, n, &id, &value)) return;
	if (id == DYSON_ATTR_ANC && value <= DYSON_ANC_OFF && !(g.jobs & JOB(SET_ANC))) g.on_live(SP1_DYSON_ANC, value);
	if (id == DYSON_ATTR_EQ && value <= DYSON_EQ_NEUTRAL && !(g.jobs & JOB(SET_EQ))) g.on_live(SP1_DYSON_EQ, value);
}

static void on_notify(const uint8_t *data, uint16_t n)
{
	const uint16_t handle = btv2_rd_le16(data);

	for (unsigned chr = AUTH; chr <= ATTR; ++chr) {
		dyson_rx_t *rx = &g.rx[chr];

		if (handle != g.chars[chr].value) continue;
		if (dyson_reassemble(rx, data + 2U, n - 2U) != DYSON_RX_DONE) return;
		if (chr == AUTH) on_auth(rx->body[0], rx->body + 1U, rx->len - 1U);
		else on_attr(rx->body[0], rx->body + 1U, rx->len - 1U);
		return;
	}
	if (handle == g.chars[FAN].value && g.state == READY && n == 3U && data[2] <= DYSON_FAN_MODERATE &&
	    !(g.jobs & JOB(SET_FAN))) g.on_live(SP1_DYSON_FAN, data[2]);
}

// values come first, so a descriptor belongs to the characteristic right before it
static void on_char(uint16_t handle, uint16_t id)
{
	for (unsigned i = 0U; i < CHARS; ++i) {
		char_t *c = &g.chars[i];

		if (id == BTV2_BLE_ID_CCCD) {
			if (c->value && handle > c->value && (!c->next || handle < c->next)) c->notify = handle;
		} else if (id == char_ids[i]) {
			c->value = handle;
			c->next = 0U;
		} else if (c->value && handle > c->value && (!c->next || handle < c->next)) {
			c->next = handle;
		}
	}
}

static void on_ble(uint16_t op, const uint8_t *p, uint16_t n)
{
	if (g.state == OFF) return;
	if (!op) {
		end(LINK_LOST);
	} else if (op == SP1_EVT_BLE_FOUND && n >= 7U && g.state == SCANNING) {
		enter(LINKING, LINK_MS);
		if (sp1_cybt_ble_cmd(SP1_CMD_BLE_CONNECT, p, 7U)) end(LINK_LOST);
	} else if (op == SP1_EVT_BLE_LINK && n >= 1U) {
		// the end of a link before this one may still be on its way
		if (!p[0]) {
			if (g.state <= SCANNING) return;
			if (n >= 2U) g.disc = p[1];
			end(LINK_LOST);
		} else if (g.state == LINKING) {
			enter(FINDING, FIND_MS);
			(void)sp1_cybt_ble_cmd(SP1_CMD_BLE_DISCOVER, NULL, 0U);
		}
	} else if (op == SP1_EVT_BLE_ATTR && n >= 4U && g.state == FINDING) {
		on_char(btv2_rd_le16(p), btv2_rd_le16(p + 2));
	} else if (op == SP1_EVT_BLE_DISCOVERED && g.state == FINDING) {
		if (!g.chars[AUTH].notify || !g.chars[ATTR].notify) {
			end(NO_SERVICE);
			return;
		}
		watch(AUTH);
		g.send_ms = g.now;
		enter(WATCHING, AUTH_MS);
	} else if (op == SP1_EVT_BLE_WRITTEN && n >= 1U) {
		on_written(p[0]);
	} else if (op == SP1_EVT_BLE_NOTIFY && n > 2U) {
		on_notify(p, n);
	}
}

static void next_job(void)
{
	unsigned job = 0U;

	while (job < JOBS && !(g.jobs & JOB(job))) ++job;
	if (job == JOBS) return;
	g.jobs &= ~JOB(job);
	switch (job) {
	case WATCH_ATTR: watch(ATTR); break;
	case WATCH_FAN: watch(FAN); break;
	case WATCH_CUSTOM_EQ: watch(CUSTOM_EQ); break;
	case SUB_ANC: post_message(ATTR, DYSON_MSG_SUBSCRIBE, dyson_attr_subscribe(DYSON_ATTR_ANC, g.msg)); break;
	case SUB_EQ: post_message(ATTR, DYSON_MSG_SUBSCRIBE, dyson_attr_subscribe(DYSON_ATTR_EQ, g.msg)); break;
	case SET_ANC: post_message(ATTR, DYSON_MSG_SET, dyson_attr_set(DYSON_ATTR_ANC, g.want[SP1_DYSON_ANC], g.msg)); break;
	case SET_EQ: post_message(ATTR, DYSON_MSG_SET, dyson_attr_set(DYSON_ATTR_EQ, g.want[SP1_DYSON_EQ], g.msg)); break;
	// a fan that runs by itself takes no speed
	case SET_FAN_MANUAL:
		g.msg[0] = 0U;
		if (g.chars[FAN_AUTO].value) post(g.chars[FAN_AUTO].value, 1U);
		break;
	case SET_FAN:
		g.msg[0] = g.want[SP1_DYSON_FAN];
		if (g.chars[FAN].value) post(g.chars[FAN].value, 1U);
		break;
	case GET_ANC: post_message(ATTR, DYSON_MSG_GET, dyson_attr_get(DYSON_ATTR_ANC, g.msg)); break;
	default: post_message(ATTR, DYSON_MSG_GET, dyson_attr_get(DYSON_ATTR_EQ, g.msg)); break;
	}
}

void sp1_dyson_init(void (*on_live)(sp1_dyson_item_t item, uint8_t value))
{
	g.on_live = on_live;
	sp1_cybt_set_ble_cb(on_ble);
}

void sp1_dyson_poll(uint32_t now_ms)
{
	g.now = now_ms;
	if (g.state == OFF) return;
	if (g.waits) {
		if (due(g.send_ms)) end(LINK_LOST);
		return;
	}
	if (g.parts) {
		if (due(g.send_ms)) send_part();
		return;
	}
	if (g.state == READY) {
		next_job();
	} else if (g.state == WATCHING) {
		post_message(AUTH, DYSON_MSG_ASK_INFO, 0U);
		enter(ASKING, INFO_MS);
	} else if (due(g.due)) {
		if (g.state == ASKING) send_hello();
		// a headset that does not know the key or the account just goes quiet
		else end(g.state == SCANNING ? ABSENT : g.state < WATCHING ? LINK_LOST : KEY_REFUSED);
	}
}

int sp1_dyson_connect(void)
{
	const uint8_t on = 1U;
	uint8_t ltk[DYSON_KEY_LEN];

	if (g.state != OFF) return 0;
	if (sp1_nvs_load_dyson_ltk(ltk)) return -ENOENT;
	const bool ok = dyson_auth_key(ltk, g.key) && sp1_random(g.nonce, sizeof(g.nonce));

	dyson_wipe(ltk, sizeof(ltk));
	if (!ok) {
		forget_keys();
		return -EIO;
	}
	// without one the headset gets zeros and has the last word
	if (sp1_nvs_load_dyson_account(g.account)) memset(g.account, 0, sizeof(g.account));
	if (sp1_cybt_ble_cmd(SP1_CMD_BLE_SCAN, &on, 1U)) {
		forget_keys();
		return -ENODEV;
	}
	g.disc = 0U;
	enter(SCANNING, SCAN_MS);
	return 0;
}

void sp1_dyson_disconnect(void) { end(FINE); }

void sp1_dyson_set(sp1_dyson_item_t item, uint8_t value, bool open)
{
	static const uint32_t jobs[SP1_DYSON_COUNT] = { JOB(SET_ANC), JOB(SET_EQ), JOB(SET_FAN_MANUAL) | JOB(SET_FAN) };

	if ((unsigned)item >= SP1_DYSON_COUNT || (g.state == OFF && !(open && sp1_dyson_connect() == 0))) return;
	g.want[item] = value;
	g.jobs |= jobs[item];
}

const char *sp1_dyson_state(void) { return state_names[g.state]; }

const char *sp1_dyson_result(void) { return result_names[g.result]; }

uint8_t sp1_dyson_disc(void) { return g.disc; }
