#include "btv2.h"
#include "cybtboot.h"
#include "cybtload.h"
#include "sha256.h"

#include <assert.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>

// a controller that follows the rom download protocol and keeps what was written
static uint8_t patch[0x10000], sram[0x47000], want_patch[sizeof(patch)], want_sram[sizeof(sram)];
// received bytes with the time they arrive, the counters run free
static struct { uint32_t at; uint8_t b; } out[4096];
static uint32_t out_rd, out_wr, replied;
static uint32_t now, lag, sent_at, banner_at;
static uint32_t chip_baud, host_baud, asleep;
static unsigned resets, sends, writes, bauds, delays;
static uint16_t last_op;
static cybt_boot_diag diag;
static bool in_reset_state, launched, waiting, fast, keep_rate, no_reset;

static enum { NONE, DEAF, SLOW_START, NO_FAST, BAD_STATUS, WRONG_OP, LOST_REPLY, CUT_REPLY, OLD_BANNER, NO_BANNER,
              SPLIT_NOISE, MINI_SILENT, EARLY_FRAMES, BABBLE, SEND_FAILS, PORT_FAILS, CANCELLED, MINI_LATE, MINI_REFUSED,
              MINI_TWICE, MINI_NOISE, SLOW_REPLY, STRAY, SHORT_BANNER, HOLED_BANNER, HOLED_THEN_GOOD,
              TAIL_BANNER, NO_FEATURES, BLE_BANNER, LATE_REPLY, EDGE_REPLY, LATE_BANNER } fault;
static unsigned fault_at;

// as the image sends it: 2.0, 125 of 128 patches, 1536 byte payloads, groups 00 05 07 11 14 ff
static const uint8_t version[48] = { 0x19, 0x02, 0xff, 43, 0, 2, 2, 0, 125, 128, 0x00, 0x06, 3, 0, 0, 0,
                                     0xa1, 0, 0x12, [47] = 0x80 };
static const uint8_t started[6] = { 0x19, 0x05, 0x00, 0x01, 0x00, 0x00 };

static void answer(const void *p, size_t n)
{
	const uint8_t *b = p;

	// at the wrong rate the host sees nothing it can use
	if (chip_baud != host_baud) return;
	assert(out_wr - out_rd + n <= 4096);
	for (; n; --n, ++out_wr) {
		uint32_t at = now + lag;

		// one wire, a later byte never overtakes
		if (out_wr != out_rd && (int32_t)(out[(out_wr - 1) % 4096].at - at) > 0) at = out[(out_wr - 1) % 4096].at;
		out[out_wr % 4096].at = at;
		out[out_wr % 4096].b = *b++;
	}
}

static uint32_t now_ms(void) { return now; }

static int reset(void)
{
	++resets;
	last_op = 0;
	// the port is ready at the rate of this load before reset ends
	assert(bauds == 1 && host_baud == (fast ? CYBT_BOOT_FAST_BAUD : CYBT_BOOT_BAUD));
	// only a reset makes the rom look for a rate again
	if (!no_reset) chip_baud = 0;
	in_reset_state = true;
	launched = false;
	asleep = fault == SLOW_START ? fault_at : 0;
	out_rd = out_wr;
	now += 40;
	return 0;
}

// the image opens its own port at 1 mbaud and waits for flow control before it talks
static void talk(void)
{
	static const uint8_t early[] = { 0x00, 0x19, 0xff, 0x19, 0x19, 0x05, 0x00, 0x01, 0x00, 0x00,
	                                 0x19, 0x02, 0xff, 0x01, 0x00, 0x02 };
	uint8_t frame[sizeof(version)];
	size_t n = sizeof(frame);

	chip_baud = CYBT_RUN_BAUD;
	memcpy(frame, version, n);
	if (fault == OLD_BANNER) frame[5] = 1;
	if (fault == SHORT_BANNER) n -= fault_at;
	if (fault == HOLED_BANNER || fault == HOLED_THEN_GOOD) memmove(frame + fault_at, frame + fault_at + 1, --n - fault_at);
	if (fault == TAIL_BANNER) n -= 7;
	if (fault == NO_FEATURES) frame[12] = 0;
	if (fault == BLE_BANNER) {
		frame[12] = 7;
		frame[16] = (uint8_t)fault_at;
	}
	if (fault == EARLY_FRAMES) answer(early, sizeof(early));
	for (unsigned i = 0; fault == STRAY && i < fault_at; ++i) answer(&(uint8_t){(uint8_t)(i % 251)}, 1);
	if (fault == NO_BANNER || fault == BABBLE) return;
	if (fault == LATE_BANNER) {
		answer(frame, --n);
		lag = 2600;
		answer(frame + n, 1);
		return;
	}
	answer(frame, n);
	if (fault == TAIL_BANNER) {
		answer(started, sizeof(started));
		answer("\xff", 1);
	}
	if (fault == HOLED_THEN_GOOD || ((fault == TAIL_BANNER || fault == NO_FEATURES) && fault_at)) answer(version, sizeof(version));
	// must survive for the normal parser
	answer(started, sizeof(started));
}

static int baud(uint32_t b)
{
	host_baud = b;
	out_rd = replied = out_wr;
	if (b == CYBT_RUN_BAUD) now += 30;
	if (++bauds == fault_at && fault == PORT_FAILS) return -1;
	if (launched) talk();
	return 0;
}

static void done(uint16_t op, uint8_t status)
{
	uint8_t evt[7] = { 0x04, 0x0e, 4, 1, (uint8_t)op, (uint8_t)(op >> 8), status };

	if (fault == SPLIT_NOISE) answer("\x00\xff\x13", 3);
	answer(evt, sizeof(evt));
}

static int tx(const uint8_t *p, size_t n)
{
	assert(in_reset_state && !launched && n >= 4 && p[0] == 0x01 && n == 4u + p[3]);
	++sends;
	sent_at = now;
	if (sends == fault_at && fault == SEND_FAILS) return -1;
	if (fault == DEAF || (fault == NO_FAST && host_baud == CYBT_BOOT_FAST_BAUD)) return 0;
	if (asleep) {
		--asleep;
		return 0;
	}
	// the first command after a reset sets the rate
	if (!chip_baud) {
		assert(btv2_rd_le16(p + 1) == 0x0c03);
		chip_baud = host_baud;
	}
	if (chip_baud != host_baud) return 0;
	const uint16_t op = btv2_rd_le16(p + 1), was = last_op;

	last_op = op;
	if (sends == fault_at) {
		if (fault == BAD_STATUS) { done(op, 0x12); return 0; }
		if (fault == WRONG_OP) { done(op ^ 1, 0); return 0; }
		if (fault == LOST_REPLY) return 0;
		if (fault == CUT_REPLY) { answer("\x04\x0e\x04\x01", 4); return 0; }
		if (fault == SLOW_REPLY) {
			answer("\x04\x0e\xff", 3);
			for (unsigned i = 0; i < 255; ++i) {
				lag += 60;
				answer("", 1);
			}
			lag = 1;
			return 0;
		}
		if (fault == LATE_REPLY || fault == EDGE_REPLY) {
			const uint8_t evt[6] = { 0x04, 0x0e, 4, 1, (uint8_t)op, (uint8_t)(op >> 8) };
			const unsigned over = fault == LATE_REPLY ? 1u : 0u;

			answer(evt, sizeof(evt));
			lag = (op == 0xfc2e ? 100u : op == CYBT_WRITE || op == CYBT_LAUNCH ? 500u : 150u) + over;
			answer("", 1);
			lag = 1;
			return 0;
		}
	}
	switch (op) {
	case 0x0c03:
		assert(was == 0 || was == 0x0c03);
		done(op, 0);
		break;
	case 0xfc2e:
		assert(!p[3] && was == 0x0c03);
		if (fault == MINI_SILENT) break;
		if (fault == MINI_NOISE) {
			answer("\x00\xff\x13", 3);
			break;
		}
		if (fault == MINI_LATE || fault == MINI_REFUSED || fault == MINI_TWICE) lag = fault_at;
		done(op, fault == MINI_REFUSED ? 0x0c : 0);
		if (fault == MINI_TWICE) done(op, 0);
		lag = 1;
		break;
	case CYBT_WRITE: {
		assert(delays == 1 && (was == 0xfc2e || was == CYBT_WRITE));
		const uint32_t at = btv2_rd_le32(p + 4);
		const size_t len = p[3] - 4u;
		uint8_t *mem = at >= BTV2_SRAM_LO ? sram + (at - BTV2_SRAM_LO) : patch + (at - BTV2_PATCH_RAM_LO);

		assert(len <= 249 && (at >= BTV2_SRAM_LO ? at + len - 1 <= BTV2_SRAM_HI
		                                         : at >= BTV2_PATCH_RAM_LO && at + len - 1 <= BTV2_PATCH_RAM_HI));
		memcpy(mem, p + 8, len);
		++writes;
		done(op, 0);
		break;
	}
	case CYBT_LAUNCH:
		launched = true;
		done(op, 0);
		replied = out_wr;
		break;
	default:
		fprintf(stderr, "command outside the allowed set\n");
		assert(false);
	}
	return 0;
}

static int rx(uint8_t *dst, size_t n, uint32_t timeout_ms)
{
	const uint32_t end = now + timeout_ms;

	assert(n == 1 && timeout_ms && timeout_ms <= 2500);
	// only what comes after the launch reply counts against the banner
	if (launched && !waiting && (int32_t)(out_rd - replied) >= 0) {
		waiting = true;
		banner_at = now;
	}
	if (launched && fault == BABBLE && out_wr == out_rd) {
		lag = fault_at;
		answer("\x19", 1);
	}
	// a port that wakes late may still hand over what came after the deadline
	const bool late = fault == LATE_REPLY || fault == EDGE_REPLY || fault == LATE_BANNER;

	if (out_wr == out_rd || (!late && (int32_t)(out[out_rd % 4096].at - end) >= 0)) {
		now = end;
		return -1;
	}
	if ((int32_t)(out[out_rd % 4096].at - now) > 0) now = out[out_rd % 4096].at;
	*dst = out[out_rd++ % 4096].b;
	return 0;
}

static int delay(uint32_t ms)
{
	assert(ms == 50);
	++delays;
	now += ms;
	return fault == CANCELLED ? -1 : 0;
}

static const cybt_link link = { reset, baud, tx, rx, delay, now_ms };

static cybt_boot_err run(int f, unsigned at, const uint8_t *store, size_t n)
{
	fault = f;
	fault_at = at;
	resets = sends = writes = bauds = delays = 0;
	// every load runs across the wrap of the clock
	now = 0u - 100u;
	lag = 1;
	waiting = false;
	last_op = 0;
	if (!keep_rate) chip_baud = host_baud = 0;
	launched = false;
	in_reset_state = false;
	memset(sram, 0xa5, sizeof(sram));
	memset(patch, 0xa5, sizeof(patch));
	// stale fields from an earlier load must not survive
	memset(&diag, 0xa5, sizeof(diag));
	const cybt_boot_err err = cybt_boot(&link, store, n, fast, &diag);

	assert(diag.err == err && diag.rx_len <= CYBT_BOOT_RX_CAP);
	return err;
}

static size_t wrap(uint8_t *store, size_t n)
{
	btv2_wr_le32(store, CYBT_MAGIC);
	btv2_wr_le32(store + 4, CYBT_FORMAT);
	btv2_wr_le32(store + 8, (uint32_t)n);
	btv2_wr_le32(store + 12, cybt_crc32(store + CYBT_HEADER, n));
	btv2_wr_le32(store + 16, BTV2_VERSION);
	assert(sp1_sha256(store + CYBT_HEADER, n, store + 20));
	return n + CYBT_HEADER;
}

// what the records say ram must hold, read without any of the loader
static void plan(const uint8_t *p, size_t n)
{
	memset(want_patch, 0xa5, sizeof(want_patch));
	memset(want_sram, 0xa5, sizeof(want_sram));
	for (size_t at = CYBT_HEADER; at < n; at += 3u + p[at + 2]) {
		const uint32_t to = p[at + 3] | (uint32_t)p[at + 4] << 8 | (uint32_t)p[at + 5] << 16 | (uint32_t)p[at + 6] << 24;

		if (p[at] != 0x4c) continue;
		for (size_t i = 0; i < p[at + 2] - 4u; ++i) *(to < 0x200000 ? &want_patch[to - 0xd0000 + i] : &want_sram[to - 0x200000 + i]) = p[at + 7 + i];
	}
}

static bool loaded(void)
{
	return !memcmp(patch, want_patch, sizeof(patch)) && !memcmp(sram, want_sram, sizeof(sram));
}

// the version frame is gone and device started is still there
static bool handed_over(void)
{
	if (out_wr - out_rd != sizeof(started)) return false;
	for (uint32_t i = 0; i < sizeof(started); ++i) {
		if (out[(out_rd + i) % 4096].b != started[i]) return false;
	}
	return true;
}

static void expect(int step, uint32_t rate, unsigned rec, uint16_t op, int status, const void *rx_bytes, size_t len)
{
	assert(diag.step == step && diag.baud == rate && diag.rec == rec && diag.op == op && diag.status == status);
	assert(diag.rx_len == len && !memcmp(diag.rx, rx_bytes, len));
}

static void check(uint8_t *store, size_t n, bool quick, const char *name)
{
	const uint32_t rate = quick ? CYBT_BOOT_FAST_BAUD : CYBT_BOOT_BAUD;
	const unsigned mini = 2, first = mini + 1, tries = quick ? 2 : 6;
	uint8_t old[CYBT_BOOT_RX_CAP];

	fast = quick;
	plan(store, n);
	assert(run(NONE, 0, store, n) == CYBT_BOOT_OK);
	const unsigned total = sends, last = total - first;

	assert(resets == 1 && bauds == 2 && host_baud == CYBT_RUN_BAUD && launched && writes == last);
	assert(diag.load_baud == rate);
	assert(handed_over() && loaded());
	expect(CYBT_STEP_DONE, CYBT_RUN_BAUD, last, SP1_EVT_MISC_VERSION, 0, version, CYBT_BOOT_RX_CAP);
	fault = NONE;
	delays = bauds = 0;
	assert(cybt_boot(&link, store, n, fast, NULL) == CYBT_BOOT_OK);
	assert(run(SLOW_START, tries - 1, store, n) == CYBT_BOOT_OK && sends == total + tries - 1);
	assert(run(SPLIT_NOISE, 0, store, n) == CYBT_BOOT_OK && run(MINI_SILENT, 0, store, n) == CYBT_BOOT_OK && sends == total);
	assert(run(EARLY_FRAMES, 0, store, n) == CYBT_BOOT_OK && handed_over() && diag.rx[0] == 0 && diag.rx[5] == 5);
	assert(run(DEAF, 0, store, n) == CYBT_BOOT_SILENT && sends == tries);
	// reset and all, a quick try that hears nothing is over well within half a second
	assert(!quick || now - (0u - 100u) == 340);
	expect(CYBT_STEP_RESET, rate, 0, 0x0c03, -1, "", 0);
	assert(run(PORT_FAILS, 1, store, n) == CYBT_BOOT_SILENT && !resets && !sends);
	expect(CYBT_STEP_RESET, rate, 0, 0, -3, "", 0);
	// the only other change comes after the launch
	assert(run(PORT_FAILS, 2, store, n) == CYBT_BOOT_RATE && launched);
	assert(diag.step == CYBT_STEP_BAUD && diag.baud == CYBT_RUN_BAUD && diag.status == -3);
	assert(run(CANCELLED, 0, store, n) == CYBT_BOOT_MINI && !writes);
	expect(CYBT_STEP_MINI, rate, 0, 0xfc2e, -3, "\x04\x0e\x04\x01\x2e\xfc\x00", 7);
	assert(run(OLD_BANNER, 0, store, n) == CYBT_BOOT_BANNER && now - banner_at == 2500);
	memcpy(old, version, sizeof(old));
	old[5] = 1;
	expect(CYBT_STEP_BANNER, CYBT_RUN_BAUD, last, SP1_EVT_MISC_VERSION, -2, old, sizeof(old));
	assert(run(NO_BANNER, 0, store, n) == CYBT_BOOT_BANNER && now - banner_at == 2500);
	expect(CYBT_STEP_BANNER, CYBT_RUN_BAUD, last, SP1_EVT_MISC_VERSION, -1, "", 0);
	// endless bytes end at the count when they are quick and at the deadline when they are slow
	assert(run(BABBLE, 0, store, n) == CYBT_BOOT_BANNER && now == banner_at && diag.rx_len == CYBT_BOOT_RX_CAP);
	assert(run(BABBLE, 7, store, n) == CYBT_BOOT_BANNER && now - banner_at == 2500 && diag.status == -2);
	assert(run(STRAY, 600, store, n) == CYBT_BOOT_OK && now - banner_at <= 1 && handed_over());
	assert(run(STRAY, 1024, store, n) == CYBT_BOOT_OK && handed_over());
	assert(run(STRAY, 1025, store, n) == CYBT_BOOT_BANNER && diag.status == -2);

	// a version frame that lost bytes is no banner, even when device started fills it up
	for (unsigned i = 1; i <= 43; ++i) assert(run(SHORT_BANNER, i, store, n) == CYBT_BOOT_BANNER && now - banner_at == 2500);
	expect(CYBT_STEP_BANNER, CYBT_RUN_BAUD, last, SP1_EVT_MISC_VERSION, -2, "\x19\x02\xff\x2b\x00\x19\x05\x00\x01\x00\x00", 11);
	for (unsigned i = 0; i < 48; ++i) {
		assert(run(HOLED_BANNER, i, store, n) == CYBT_BOOT_BANNER && diag.status == -2);
		assert(run(HOLED_THEN_GOOD, i, store, n) == CYBT_BOOT_OK && handed_over());
	}

	// device started and a stray byte fill up a cut version frame, or only the features are gone
	for (int f = TAIL_BANNER; f <= NO_FEATURES; ++f) {
		assert(run(f, 0, store, n) == CYBT_BOOT_BANNER && now - banner_at == 2500 && diag.status == -2);
		assert(run(f, 1, store, n) == CYBT_BOOT_OK && handed_over());
	}
	assert(run(BLE_BANNER, 0xa5, store, n) == CYBT_BOOT_OK && handed_over());
	assert(run(BLE_BANNER, 0xa1, store, n) == CYBT_BOOT_BANNER && diag.status == -2);

	// a last byte after the deadline is a timeout even when the port hands it over
	assert(run(LATE_REPLY, 1, store, n) == CYBT_BOOT_OK && sends == total + 1);
	assert(run(LATE_REPLY, mini, store, n) == CYBT_BOOT_MINI && now - sent_at == 101 && diag.status == -2);
	assert(run(LATE_REPLY, first, store, n) == CYBT_BOOT_RECORD && now - sent_at == 501 && diag.status == -2);
	assert(run(LATE_REPLY, total, store, n) == CYBT_BOOT_LAUNCH && now - sent_at == 501 && diag.status == -2);
	assert(diag.rx_len == 6);
	assert(run(LATE_BANNER, 0, store, n) == CYBT_BOOT_BANNER && now - banner_at > 2500 && diag.status == -2);
	assert(run(EDGE_REPLY, mini, store, n) == CYBT_BOOT_MINI && now - sent_at == 100 && diag.status == -2);
	assert(run(EDGE_REPLY, first, store, n) == CYBT_BOOT_RECORD && now - sent_at == 500 && diag.status == -2);
	assert(run(EDGE_REPLY, total, store, n) == CYBT_BOOT_LAUNCH && now - sent_at == 500 && diag.status == -2);

	// the answer to the download request may come in time, while settling or under the first record
	static const unsigned late[] = { 99, 100, 101, 120, 149, 150, 151, 400 };
	for (size_t i = 0; i < sizeof(late) / sizeof(*late); ++i) {
		assert(run(MINI_LATE, late[i], store, n) == CYBT_BOOT_OK && sends == total && loaded() && handed_over());
		assert(run(MINI_REFUSED, late[i], store, n) == CYBT_BOOT_MINI && writes == (late[i] >= 100));
		expect(CYBT_STEP_MINI, rate, 0, 0xfc2e, 0x0c, "\x04\x0e\x04\x01\x2e\xfc\x0c", 7);
	}
	// both answers share the deadline of the record
	assert(run(MINI_LATE, 700, store, n) == CYBT_BOOT_RECORD && now - sent_at == 500);
	expect(CYBT_STEP_WRITE, rate, 0, CYBT_WRITE, -1, "", 0);
	for (unsigned at = 1; at < 150; at += 119) {
		assert(run(MINI_TWICE, at, store, n) == CYBT_BOOT_RECORD && writes == 1 && diag.op == CYBT_WRITE && diag.status == -2);
	}
	assert(run(MINI_NOISE, 0, store, n) == CYBT_BOOT_MINI && !writes && now - sent_at == 100);
	expect(CYBT_STEP_MINI, rate, 0, 0xfc2e, -2, "\x00\xff\x13", 3);

	// one deadline covers the whole answer however it trickles in
	assert(run(SLOW_REPLY, mini, store, n) == CYBT_BOOT_MINI && now - sent_at == 100 && diag.status == -2);
	assert(run(SLOW_REPLY, first, store, n) == CYBT_BOOT_RECORD && now - sent_at == 500 && diag.status == -2);
	assert(run(SLOW_REPLY, total, store, n) == CYBT_BOOT_LAUNCH && now - sent_at == 500 && diag.status == -2);

	static const struct { int fault, status; const char *rx; uint8_t len; } bad[] = {
		{ BAD_STATUS, 0x12, "\x04\x0e\x04\x01??\x12", 7 }, { WRONG_OP, -2, "\x04\x0e\x04\x01??\x00", 7 },
		{ LOST_REPLY, -1, "", 0 }, { CUT_REPLY, -2, "\x04\x0e\x04\x01", 4 }, { SEND_FAILS, -3, "", 0 },
	};
	for (size_t i = 0; i < sizeof(bad) / sizeof(*bad); ++i) {
		const int f = bad[i].fault;
		char seen[8];

		for (unsigned at = mini; at <= total; at += at < first || at == total ? 1 : 1 + (total - at) / 2) {
			const int step = at == mini ? CYBT_STEP_MINI : at == total ? CYBT_STEP_LAUNCH : CYBT_STEP_WRITE;
			const cybt_boot_err want = at == mini ? CYBT_BOOT_MINI :
			                           at == total ? CYBT_BOOT_LAUNCH : CYBT_BOOT_RECORD;
			const uint16_t op = at == mini ? 0xfc2e : at == total ? CYBT_LAUNCH : CYBT_WRITE;

			// silence is a valid answer to the download request
			if (f == LOST_REPLY && at == mini) {
				assert(run(f, at, store, n) == CYBT_BOOT_OK);
				continue;
			}
			assert(run(f, at, store, n) == want && sends == at && writes == (at > first ? at - first : 0) && !launched);
			memcpy(seen, bad[i].rx, bad[i].len);
			btv2_wr_le16((uint8_t *)seen + 4, f == WRONG_OP ? op ^ 1 : op);
			expect(step, rate, at < first ? 0 : at - first, op, bad[i].status, seen, bad[i].len);
		}
		assert(sends == total);
	}
	// a damaged store must not even reset the chip
	for (size_t at = 0; at < n; at += 1 + n / 97) {
		store[at] ^= 0x10;
		assert(run(NONE, 0, store, n) == CYBT_BOOT_STORE && !resets && !sends && !bauds);
		expect(CYBT_STEP_STORE, 0, 0, 0, 0, "", 0);
		store[at] ^= 0x10;
	}
	printf("controller ram boot %s at %u: PASS (%u commands)\n", name, (unsigned)rate, total);
}

int main(int argc, char **argv)
{
	static uint8_t store[CYBT_HEADER + 126976 + 1];
	uint8_t *p = store + CYBT_HEADER;
	size_t n = 0;

	for (unsigned i = 0; i < 40; ++i) {
		const uint8_t len = (uint8_t)(1 + (i * 37) % 249);

		btv2_wr_le16(p + n, CYBT_WRITE);
		p[n + 2] = (uint8_t)(len + 4);
		btv2_wr_le32(p + n + 3, i & 1 ? 0x000D0000u + i * 256 : 0x00200000u + i * 4096);
		memset(p + n + 7, (int)i + 1, len);
		n += 7u + len;
	}
	btv2_wr_le16(p + n, CYBT_LAUNCH);
	p[n + 2] = 4;
	btv2_wr_le32(p + n + 3, 0xffffffffu);
	check(store, wrap(store, n + 7), true, "synthetic image");
	check(store, CYBT_HEADER + n + 7, false, "synthetic image");
	assert(run(NONE, 0, store, CYBT_HEADER + n + 7) == CYBT_BOOT_OK && sram[0] == 1 && patch[256] == 2);
	// as many records as the store can hold
	for (n = 0; n + 8 + 7 <= 126976; n += 8) {
		btv2_wr_le16(p + n, CYBT_WRITE);
		p[n + 2] = 5;
		btv2_wr_le32(p + n + 3, 0x00200000u + (uint32_t)n);
		p[n + 7] = (uint8_t)(n / 8 * 31);
	}
	memcpy(p + n, "\x4e\xfc\x04\xff\xff\xff\xff", 7);
	plan(store, CYBT_HEADER + n + 7);
	wrap(store, n + 7);
	for (int i = 0; i < 2; ++i) {
		fast = i;
		assert(run(NONE, 0, store, CYBT_HEADER + n + 7) == CYBT_BOOT_OK && writes == n / 8 && loaded() && handed_over());
	}
	printf("controller ram boot of %u records: PASS\n", writes);
	// a rom that cannot find the quick rate still takes the slow download after a reset
	fast = true;
	assert(run(NO_FAST, 0, store, CYBT_HEADER + n + 7) == CYBT_BOOT_SILENT && sends == 2 && !writes);
	assert(diag.step == CYBT_STEP_RESET && diag.baud == CYBT_BOOT_FAST_BAUD && !diag.load_baud);
	fast = false;
	assert(run(NO_FAST, 0, store, CYBT_HEADER + n + 7) == CYBT_BOOT_OK && loaded());
	assert(diag.load_baud == CYBT_BOOT_BAUD && host_baud == CYBT_RUN_BAUD);
	// the first try may also leave the chip at the quick rate or at that of the image
	static const struct { int fault; unsigned at; cybt_boot_err err; uint32_t rate; } stuck[] = {
		{ MINI_NOISE, 0, CYBT_BOOT_MINI, CYBT_BOOT_FAST_BAUD }, { LOST_REPLY, 3, CYBT_BOOT_RECORD, CYBT_BOOT_FAST_BAUD },
		{ NO_BANNER, 0, CYBT_BOOT_BANNER, CYBT_RUN_BAUD },
	};
	for (size_t i = 0; i < sizeof(stuck) / sizeof(*stuck); ++i) {
		for (int dead = 1; dead >= 0; --dead) {
			fast = true;
			assert(run(stuck[i].fault, stuck[i].at, store, CYBT_HEADER + n + 7) == stuck[i].err);
			assert(chip_baud == stuck[i].rate && host_baud == stuck[i].rate);
			fast = false;
			keep_rate = true;
			// without the reset the slow try would talk to a deaf chip
			no_reset = dead;
			assert(run(NONE, 0, store, CYBT_HEADER + n + 7) == (dead ? CYBT_BOOT_SILENT : CYBT_BOOT_OK));
			keep_rate = no_reset = false;
			assert(resets == 1 && (dead ? chip_baud == stuck[i].rate && !writes : loaded() && handed_over()));
			assert(diag.baud == (dead ? CYBT_BOOT_BAUD : CYBT_RUN_BAUD));
		}
	}
	puts("controller ram boot after a try that left another rate: PASS");
	if (argc > 1) {
		FILE *f = fopen(argv[1], "rb");

		assert(f);
		n = fread(p, 1, 126977, f);
		fclose(f);
		check(store, wrap(store, n), true, "real image");
		check(store, CYBT_HEADER + n, false, "real image");
	}
	return 0;
}
