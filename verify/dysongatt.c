// known answers for the crypto, then the real session code against a headset made of the same messages
#include <assert.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#define FUNC_NORETURN _Noreturn
#include "../fw/src/dyson.c"

static size_t hex(const char *s, uint8_t *out)
{
	size_t n = 0U;

	for (; s[0] && s[1]; s += 2) {
		unsigned v = 0U;

		assert(sscanf(s, "%2x", &v) == 1);
		out[n++] = (uint8_t)v;
	}
	return n;
}

static bool is(const uint8_t *got, const char *want)
{
	uint8_t b[128];
	const size_t n = hex(want, b);

	return !memcmp(got, b, n);
}

static void test_hmac(void)
{
	uint8_t key[131], msg[DYSON_MAX_PAYLOAD + 1U], mac[32];

	// rfc 4231 cases 1 to 3 and one with a key longer than a block
	memset(key, 0x0B, 20U);
	assert(dyson_hmac(key, 20U, (const uint8_t *)"Hi There", 8U, mac));
	assert(is(mac, "b0344c61d8db38535ca8afceaf0bf12b881dc200c9833da726e9376c2e32cff7"));
	assert(dyson_hmac((const uint8_t *)"Jefe", 4U, (const uint8_t *)"what do ya want for nothing?", 28U, mac));
	assert(is(mac, "5bdcc146bf60754e6a042426089575c75a003f089d2739839dec58b964ec3843"));
	memset(key, 0xAA, sizeof(key));
	memset(msg, 0xDD, 50U);
	assert(dyson_hmac(key, 20U, msg, 50U, mac));
	assert(is(mac, "773ea91e36800e46854db8ebd09181a72959098b3ef8c122d9635514ced565fe"));
	assert(dyson_hmac(key, sizeof(key), (const uint8_t *)"Test Using Larger Than Block-Size Key - Hash Key First", 54U, mac));
	assert(is(mac, "60e431591ee0b67f0d8a26aacbf5b77f8e0bc6213728c5140546040f0ee37f54"));
	assert(dyson_hmac(key, 20U, msg, DYSON_MAX_PAYLOAD, mac) && !dyson_hmac(key, 20U, msg, sizeof(msg), mac));
}

static void test_hkdf(void)
{
	uint8_t ikm[22], salt[13], info[10], okm[42], again[42], none[32];

	// rfc 5869 case 1, and case 3 without salt and info
	memset(ikm, 0x0B, sizeof(ikm));
	hex("000102030405060708090a0b0c", salt);
	hex("f0f1f2f3f4f5f6f7f8f9", info);
	assert(dyson_hkdf(salt, sizeof(salt), ikm, sizeof(ikm), info, sizeof(info), okm, sizeof(okm)));
	assert(is(okm, "3cb25f25faacd57a90434f64d0362f2a2d2d0a90cf1a5a4c5db02d56ecc4c5bf34007208d5b887185865"));
	assert(dyson_hkdf(NULL, 0U, ikm, sizeof(ikm), NULL, 0U, okm, sizeof(okm)));
	assert(is(okm, "8da4e775a563c18f715f802a063c5a31b8a11f5c5ee1879ec3454e5f3c738d2d9d201395faa4b61a96c8"));
	// an empty salt is a block of zeros, and a shorter output is the start of a longer one
	memset(none, 0, sizeof(none));
	assert(dyson_hkdf(none, sizeof(none), ikm, sizeof(ikm), NULL, 0U, again, 16U) && !memcmp(again, okm, 16U));
	assert(!dyson_hkdf(NULL, 0U, ikm, sizeof(ikm), info, 129U, okm, 16U));
}

static void test_aes(void)
{
	uint8_t key[16], b[80], iv[16], was[80];
	size_t n = 0U;

	// fips 197 appendix b and c.1
	hex("2b7e151628aed2a6abf7158809cf4f3c", key);
	hex("3243f6a8885a308d313198a2e0370734", b);
	dyson_aes_encrypt(key, b);
	assert(is(b, "3925841d02dc09fbdc118597196a0b32"));
	dyson_aes_decrypt(key, b);
	assert(is(b, "3243f6a8885a308d313198a2e0370734"));
	hex("000102030405060708090a0b0c0d0e0f", key);
	hex("00112233445566778899aabbccddeeff", b);
	dyson_aes_encrypt(key, b);
	assert(is(b, "69c4e0d86a7b0430d8cdb78070b4c55a"));
	dyson_aes_decrypt(key, b);
	assert(is(b, "00112233445566778899aabbccddeeff"));

	// sp 800-38a cbc, two blocks chained
	hex("2b7e151628aed2a6abf7158809cf4f3c", key);
	hex("000102030405060708090a0b0c0d0e0f", iv);
	hex("6bc1bee22e409f96e93d7e117393172aae2d8a571e03ac9c9eb76fac45af8e51", b);
	assert(dyson_cbc_encrypt(key, iv, b, 32U));
	assert(is(b, "7649abac8119b246cee98e9b12e9197d5086cb9b507219ee95db113a917678b2"));
	assert(dyson_cbc_decrypt(key, iv, b, 32U));
	assert(is(b, "6bc1bee22e409f96e93d7e117393172aae2d8a571e03ac9c9eb76fac45af8e51"));
	assert(!dyson_cbc_encrypt(key, iv, b, 17U) && !dyson_cbc_decrypt(key, iv, b, 15U));

	// padded round trip of every length
	for (size_t len = 0U; len <= 64U; ++len) {
		for (size_t i = 0U; i < sizeof(b); ++i) b[i] = was[i] = (uint8_t)(i * 7U + len);
		const size_t padded = dyson_pad(b, len, sizeof(b));

		assert(padded > len && padded <= len + 16U && padded % 16U == 0U);
		assert(dyson_cbc_encrypt(key, iv, b, padded) && dyson_cbc_decrypt(key, iv, b, padded));
		assert(dyson_unpad(b, padded, &n) && n == len && !memcmp(b, was, len));
		assert(!dyson_pad(b, len, padded - 1U));
	}
	// every last byte with every padding before it, only the matching ones are good
	for (unsigned pad = 0U; pad < 256U; ++pad) {
		memset(b, 0xEE, sizeof(b));
		for (unsigned i = 0U; i < pad && i < 32U; ++i) b[31U - i] = (uint8_t)pad;
		b[31] = (uint8_t)pad;
		assert(dyson_unpad(b, 32U, &n) == (pad >= 1U && pad <= 16U) && (pad < 1U || pad > 16U || n == 32U - pad));
		if (pad < 2U || pad > 16U) continue;
		for (unsigned i = 1U; i < pad; ++i) {
			b[31U - i] ^= 1U;
			assert(!dyson_unpad(b, 32U, &n));
			b[31U - i] ^= 1U;
		}
	}
	assert(!dyson_unpad(b, 0U, &n) && !dyson_unpad(b, 31U, &n));
	memcpy(was, b, 32U);
	assert(dyson_same(b, was, 32U) && dyson_same(b, was, 0U));
	was[31] ^= 0x80U;
	assert(!dyson_same(b, was, 32U) && dyson_same(b, was, 31U));
}

static void test_fragments(void)
{
	uint8_t payload[DYSON_MAX_PAYLOAD + 1U], frames[16][DYSON_MTU];
	size_t lens[16];
	dyson_rx_t rx = {0};

	for (size_t i = 0U; i < sizeof(payload); ++i) payload[i] = (uint8_t)(i ^ 0x5AU);
	for (size_t len = 0U; len <= DYSON_MAX_PAYLOAD; ++len) {
		const unsigned total = dyson_fragments(len);

		assert(total == (len + 1U + 18U) / 19U && total <= 14U);
		for (unsigned i = 0U; i < total; ++i) {
			lens[i] = dyson_fragment(0x91U, payload, len, i, frames[i]);
			assert(lens[i] >= 2U && lens[i] <= DYSON_MTU && (i + 1U == total || lens[i] == DYSON_MTU));
			assert(frames[i][0] == (i ? i : 0x80U | (total - 1U)));
			assert(dyson_reassemble(&rx, frames[i], lens[i]) == (i + 1U == total ? DYSON_RX_DONE : DYSON_RX_MORE));
		}
		assert(!dyson_fragment(0x91U, payload, len, total, frames[0]));
		assert(rx.len == len + 1U && rx.body[0] == 0x91U && !memcmp(rx.body + 1, payload, len));
		if (total < 3U) continue;

		// a gap, a repeat, a short middle and a stray one all drop the message, the next one is fine again
		(void)dyson_fragment(0x91U, payload, len, 0U, frames[0]);
		assert(dyson_reassemble(&rx, frames[0], lens[0]) == DYSON_RX_MORE);
		assert(dyson_reassemble(&rx, frames[2], lens[2]) == DYSON_RX_BAD);
		assert(dyson_reassemble(&rx, frames[1], lens[1]) == DYSON_RX_BAD);
		assert(dyson_reassemble(&rx, frames[0], lens[0]) == DYSON_RX_MORE);
		assert(dyson_reassemble(&rx, frames[1], lens[1]) == (total == 2U ? DYSON_RX_DONE : DYSON_RX_MORE));
		assert(dyson_reassemble(&rx, frames[1], lens[1]) == DYSON_RX_BAD);
		assert(dyson_reassemble(&rx, frames[0], lens[0] - 1U) == DYSON_RX_BAD);
		// a new first fragment starts over
		assert(dyson_reassemble(&rx, frames[0], lens[0]) == DYSON_RX_MORE);
		for (unsigned i = 0U; i < total; ++i) (void)dyson_reassemble(&rx, frames[i], lens[i]);
		assert(rx.len == len + 1U && !memcmp(rx.body + 1, payload, len));
	}
	assert(!dyson_fragments(sizeof(payload)) && !dyson_fragment(0x91U, payload, sizeof(payload), 0U, frames[0]));
	assert(dyson_reassemble(&rx, (const uint8_t[]){ 0x80 }, 1U) == DYSON_RX_BAD);
	memset(frames[0], 0, DYSON_MTU);
	frames[0][0] = 0x8E;
	assert(dyson_reassemble(&rx, frames[0], DYSON_MTU) == DYSON_RX_BAD);
	frames[0][0] = 0x8D;
	uint8_t big[DYSON_MTU + 1U] = { 0x80 };

	assert(dyson_reassemble(&rx, big, sizeof(big)) == DYSON_RX_BAD);
	// fourteen full ones would be 266 bytes
	assert(dyson_reassemble(&rx, frames[0], DYSON_MTU) == DYSON_RX_MORE);
	dyson_rx_result_t got = DYSON_RX_MORE;

	for (uint8_t i = 1U; i < 14U && got == DYSON_RX_MORE; ++i) {
		frames[0][0] = i;
		got = dyson_reassemble(&rx, frames[0], DYSON_MTU);
	}
	assert(got == DYSON_RX_BAD);
}

// made up for this test
static const uint8_t test_ltk[16] = "synthetic ltk 1", test_account[16] = "synthetic acc 1";

static void test_auth(void)
{
	uint8_t key[16], other[16], nonce[16], iv[16], theirs[16], out[16], hello[DYSON_HELLO_LEN], proof[DYSON_PROOF_LEN];
	uint8_t msg[DYSON_CHALLENGE_LEN] = {0}, block[16], mac[32];

	for (unsigned i = 0U; i < 16U; ++i) {
		nonce[i] = (uint8_t)(0x10U + i);
		iv[i] = (uint8_t)(0x40U + i);
		theirs[i] = (uint8_t)(0x90U + i);
	}
	uint8_t info[17] = "USER_AUTH_AES";

	assert(dyson_auth_key(test_ltk, key));
	// extract and expand by hand
	uint8_t zero[32] = {0}, prk[32];

	info[16] = 1U;
	assert(dyson_hmac(zero, sizeof(zero), test_ltk, 16U, prk) && dyson_hmac(prk, sizeof(prk), info, sizeof(info), mac));
	assert(!memcmp(mac, key, 16U));

	dyson_auth_hello(key, test_account, nonce, iv, hello);
	assert(!memcmp(hello, test_account, 16U) && !hello[16] && !hello[17] && !memcmp(hello + 18, iv, 16U));
	memcpy(block, hello + 34, 16U);
	assert(dyson_hmac(key, 16U, block, 16U, mac) && !memcmp(mac, hello + 50, 32U));
	assert(dyson_cbc_decrypt(key, iv, block, 16U) && !memcmp(block, nonce, 16U));

	memcpy(msg + 2, iv, 16U);
	memcpy(msg + 18, nonce, 16U);
	memcpy(msg + 34, theirs, 16U);
	assert(dyson_cbc_encrypt(key, iv, msg + 18, 32U) && dyson_hmac(key, 16U, msg + 18, 32U, msg + 50));
	assert(dyson_auth_check(key, nonce, msg, sizeof(msg), out) && !memcmp(out, theirs, 16U));
	assert(dyson_auth_check(key, nonce, msg, DYSON_CHALLENGE_MIN, out));
	assert(!dyson_auth_check(key, nonce, msg, DYSON_CHALLENGE_MIN - 1U, out));
	// any flipped bit after the two zeros, another nonce or another key is refused and gives nothing away
	memset(out, 0xAB, sizeof(out));
	for (size_t i = 2U; i < sizeof(msg); ++i) {
		msg[i] ^= 0x10U;
		assert(!dyson_auth_check(key, nonce, msg, sizeof(msg), out));
		msg[i] ^= 0x10U;
	}
	assert(!dyson_auth_check(key, theirs, msg, sizeof(msg), out));
	assert(dyson_auth_key(test_account, other) && !dyson_auth_check(other, nonce, msg, sizeof(msg), out));
	for (unsigned i = 0U; i < 16U; ++i) assert(out[i] == 0xAB);

	dyson_auth_proof(key, theirs, iv, proof);
	memcpy(block, proof + 18, 16U);
	assert(!proof[0] && !proof[1] && dyson_cbc_decrypt(key, proof + 2, block, 16U) && !memcmp(block, theirs, 16U));
	assert(dyson_hmac(key, 16U, proof + 18, 16U, mac) && !memcmp(mac, proof + 34, 32U));
}

static void test_attributes(void)
{
	uint8_t p[8], v = 0U;
	uint16_t id = 0U;

	assert(dyson_attr_get(DYSON_ATTR_ANC, p) == 2U && is(p, "0a40"));
	assert(dyson_attr_subscribe(DYSON_ATTR_EQ, p) == 3U && is(p, "0b4000"));
	static const uint8_t anc[] = { DYSON_ANC_NOISE_CANCELLING, DYSON_ANC_TRANSPARENCY, DYSON_ANC_OFF };
	static const char *const anc_set[] = { "0a40010000", "0a40010002", "0a40010003" };
	static const char *const eq_set[] = { "0b40010000", "0b40010001", "0b40010002" };

	for (unsigned i = 0U; i < 3U; ++i) {
		assert(dyson_attr_set(DYSON_ATTR_ANC, anc[i], p) == 5U && is(p, anc_set[i]));
		// what goes out is what a report brings back
		assert(dyson_attr_parse(DYSON_MSG_REPORT, p, 5U, &id, &v) && id == DYSON_ATTR_ANC && v == anc[i]);
		assert(dyson_attr_set(DYSON_ATTR_EQ, (uint8_t)i, p) == 5U && is(p, eq_set[i]));
		assert(dyson_eq_allowed((uint8_t)i, false) && dyson_eq_allowed((uint8_t)i, true) == (i == DYSON_EQ_ENHANCED));
	}
	assert(dyson_attr_parse(DYSON_MSG_VALUE, (const uint8_t[]){ 0x0A, 0x40, 0, 1, 0, 3 }, 6U, &id, &v) && v == 3U);
	// a bad status, a wrong length, nothing in it, another kind
	assert(!dyson_attr_parse(DYSON_MSG_VALUE, (const uint8_t[]){ 0x0A, 0x40, 1, 1, 0, 3 }, 6U, &id, &v));
	assert(!dyson_attr_parse(DYSON_MSG_VALUE, (const uint8_t[]){ 0x0A, 0x40, 0, 2, 0, 3 }, 6U, &id, &v));
	assert(!dyson_attr_parse(DYSON_MSG_REPORT, (const uint8_t[]){ 0x0A, 0x40, 0, 0 }, 4U, &id, &v));
	assert(!dyson_attr_parse(DYSON_MSG_REPORT, (const uint8_t[]){ 0x0A }, 1U, &id, &v));
	assert(!dyson_attr_parse(DYSON_MSG_SET_ACK, (const uint8_t[]){ 0x0A, 0x40, 0, 1, 0 }, 5U, &id, &v));
	for (uint8_t s = DYSON_FAN_OFF; s <= DYSON_FAN_MODERATE; ++s) assert(s == (uint8_t)(s % 4U));
}

// events arrive before the poll that follows, so a gap may look one tick short
#define TICK_MS 5U

// the headset and the controller between
enum { H_AUTH = 0x20, H_ATTR = 0x24, H_OTHER = 0x28, H_FAN = 0x2C, H_AUTO = 0x30 };

static struct {
	bool there, services, knows_key, knows_account, says_info, radio, has_ltk, has_account, silent;
	bool scans, linked, open;
	unsigned scan_cmds, connects, hangups, refuse_writes, writes;
	uint8_t key[16], challenge[16], watched[256];
	uint8_t anc, eq, fan, fan_auto, seen_eq, seen_anc;
	dyson_rx_t rx[2];
	uint32_t last_ms, now;
} hs;
static void (*to_dyson)(uint16_t op, const uint8_t *data, uint16_t n);
static struct { uint16_t op, n; uint8_t data[64]; } queue[256];
static unsigned q_in, q_out;
static int live[SP1_DYSON_COUNT];

static void event(uint16_t op, const void *p, uint16_t n)
{
	assert(q_in - q_out < 256U && n <= 64U);
	queue[q_in % 256U].op = op;
	queue[q_in % 256U].n = n;
	if (n) memcpy(queue[q_in % 256U].data, p, n);
	++q_in;
}

static void says(uint8_t handle, uint8_t kind, const uint8_t *p, size_t n)
{
	assert(hs.watched[handle + 1]);
	for (unsigned i = 0U; i < dyson_fragments(n); ++i) {
		uint8_t f[2U + DYSON_MTU] = { handle, 0 };

		event(SP1_EVT_BLE_NOTIFY, f, (uint16_t)(2U + dyson_fragment(kind, p, n, i, f + 2)));
	}
}

static void hears(uint8_t handle, uint8_t kind, const uint8_t *p, size_t n)
{
	if (hs.silent) return;
	if (handle == H_AUTH && kind == DYSON_MSG_ASK_INFO && hs.says_info) {
		says(H_AUTH, DYSON_MSG_INFO, (const uint8_t *)"made up", 7U);
	} else if (handle == H_AUTH && kind == DYSON_MSG_HELLO) {
		uint8_t msg[DYSON_CHALLENGE_LEN] = {0};

		assert(n == DYSON_HELLO_LEN);
		hs.knows_account = !memcmp(p, test_account, 16U);
		if (!hs.knows_account) return;
		memcpy(msg + 18, p + 34, 16U);
		assert(dyson_cbc_decrypt(hs.key, p + 18, msg + 18, 16U));
		memset(hs.challenge, 0xC5, sizeof(hs.challenge));
		memcpy(msg + 34, hs.challenge, 16U);
		assert(dyson_cbc_encrypt(hs.key, msg + 2, msg + 18, 32U) && dyson_hmac(hs.key, 16U, msg + 18, 32U, msg + 50));
		says(H_AUTH, DYSON_MSG_CHALLENGE, msg, sizeof(msg));
	} else if (handle == H_AUTH && kind == DYSON_MSG_PROOF) {
		uint8_t block[16];

		assert(n == DYSON_PROOF_LEN);
		memcpy(block, p + 18, 16U);
		assert(dyson_cbc_decrypt(hs.key, p + 2, block, 16U) && !memcmp(block, hs.challenge, 16U));
		hs.open = true;
		says(H_AUTH, DYSON_MSG_OPEN, NULL, 0U);
	} else if (handle == H_ATTR) {
		// nothing on it before the session is open
		assert(hs.open);
		uint8_t *slot = btv2_rd_le16(p) == DYSON_ATTR_ANC ? &hs.anc : &hs.eq;

		if (kind == DYSON_MSG_GET) {
			says(H_ATTR, DYSON_MSG_VALUE, (const uint8_t[]){ p[0], p[1], 0, 1, 0, *slot }, 6U);
		} else if (kind == DYSON_MSG_SET) {
			assert(n == 5U && p[2] == 1U && !p[3]);
			*slot = p[4];
			says(H_ATTR, DYSON_MSG_SET_ACK, (const uint8_t[]){ p[0], p[1], 0 }, 3U);
			says(H_ATTR, DYSON_MSG_REPORT, p, 5U);
		}
	}
}

int sp1_cybt_ble_cmd(uint16_t op, const uint8_t *arg, uint16_t n)
{
	static const struct { uint8_t handle; uint16_t id; } table[] = {
		{ H_AUTH, DYSON_CHR_AUTH }, { H_ATTR, DYSON_CHR_ATTR }, { H_OTHER, BTV2_BLE_ID_NONE },
		{ H_FAN, DYSON_CHR_FAN }, { H_AUTO, DYSON_CHR_FAN_AUTO },
	};

	if (!hs.radio) return -ENODEV;
	switch (op) {
	case SP1_CMD_BLE_SCAN:
		++hs.scan_cmds;
		hs.scans = arg[0] != 0U;
		if (hs.scans && hs.there) event(SP1_EVT_BLE_FOUND, (const uint8_t[]){ 1, 2, 3, 4, 5, 6, 1, 0xC0 }, 8U);
		break;
	case SP1_CMD_BLE_CONNECT:
		assert(n == 7U && arg[0] == 1U && arg[6] == 1U);
		++hs.connects;
		hs.linked = true;
		hs.last_ms = hs.now - FRAGMENT_MS;
		event(SP1_EVT_BLE_LINK, (const uint8_t[]){ 1, 0 }, 2U);
		break;
	case SP1_CMD_BLE_DISCOVER:
		for (unsigned i = 0U; hs.services && i < 5U; ++i) {
			event(SP1_EVT_BLE_ATTR, (const uint8_t[]){ table[i].handle, 0, (uint8_t)table[i].id, (uint8_t)(table[i].id >> 8), 0x14 }, 5U);
		}
		for (unsigned i = 0U; hs.services && i < 5U; ++i) {
			event(SP1_EVT_BLE_ATTR, (const uint8_t[]){ (uint8_t)(table[i].handle + 1U), 0, 0x02, 0x29, 0 }, 5U);
		}
		event(SP1_EVT_BLE_DISCOVERED, (const uint8_t[]){ 0 }, 1U);
		break;
	case SP1_CMD_BLE_DISCONNECT:
		++hs.hangups;
		if (hs.linked) event(SP1_EVT_BLE_LINK, (const uint8_t[]){ 0, 0x16 }, 2U);
		hs.scans = hs.linked = hs.open = false;
		memset(hs.watched, 0, sizeof(hs.watched));
		memset(hs.rx, 0, sizeof(hs.rx));
		break;
	case SP1_CMD_BLE_WRITE:
	case SP1_CMD_BLE_WRITE_CMD:
		assert(hs.linked && n >= 3U && n <= 22U && hs.now - hs.last_ms + TICK_MS >= FRAGMENT_MS);
		hs.last_ms = hs.now;
		++hs.writes;
		if (hs.refuse_writes) {
			--hs.refuse_writes;
			event(SP1_EVT_BLE_WRITTEN, (const uint8_t[]){ 0x8F }, 1U);
			break;
		}
		event(SP1_EVT_BLE_WRITTEN, (const uint8_t[]){ 0 }, 1U);
		if (op == SP1_CMD_BLE_WRITE) {
			assert(n == 4U && arg[2] == 1U && !arg[3]);
			hs.watched[arg[0]] = 1U;
		} else if (arg[0] == H_AUTO) {
			assert(hs.open && n == 3U);
			hs.fan_auto = arg[2];
		} else if (arg[0] == H_FAN) {
			assert(hs.open && n == 3U && !hs.fan_auto);
			hs.fan = arg[2];
			event(SP1_EVT_BLE_NOTIFY, (const uint8_t[]){ H_FAN, 0, arg[2] }, 3U);
		} else {
			dyson_rx_t *rx = &hs.rx[arg[0] == H_ATTR];
			const dyson_rx_result_t got = dyson_reassemble(rx, arg + 2, n - 2U);

			assert(got != DYSON_RX_BAD);
			if (got == DYSON_RX_DONE) hears(arg[0], rx->body[0], rx->body + 1, rx->len - 1U);
		}
		break;
	default: assert(false);
	}
	return 0;
}

void sp1_cybt_set_ble_cb(void (*on_ble_evt)(uint16_t op, const uint8_t *data, uint16_t n)) { to_dyson = on_ble_evt; }
int sp1_nvs_load_dyson_ltk(uint8_t out[16])
{
	if (hs.has_ltk) memcpy(out, test_ltk, 16U);
	return hs.has_ltk ? 0 : -ENOENT;
}
int sp1_nvs_load_dyson_account(uint8_t out[16])
{
	if (hs.has_account) memcpy(out, test_account, 16U);
	return hs.has_account ? 0 : -ENOENT;
}
bool sp1_random(uint8_t *dst, size_t n)
{
	static uint8_t x;

	while (n--) *dst++ = x += 37U;
	return true;
}

static void on_live(sp1_dyson_item_t item, uint8_t value) { live[item] = value; }

static void runs(uint32_t ms)
{
	for (uint32_t t = 0U; t < ms; t += TICK_MS) {
		hs.now += TICK_MS;
		while (q_out != q_in) {
			to_dyson(queue[q_out % 256U].op, queue[q_out % 256U].data, queue[q_out % 256U].n);
			++q_out;
		}
		sp1_dyson_poll(hs.now);
	}
}

static void power_up(void)
{
	memset(&hs, 0, sizeof(hs));
	memset(&g, 0, sizeof(g));
	q_in = q_out = 0U;
	hs.there = hs.services = hs.says_info = hs.radio = hs.has_ltk = hs.has_account = true;
	hs.now = 0xFFFFF000U; // the clock wraps in the middle
	hs.eq = 2U;
	assert(dyson_auth_key(test_ltk, hs.key));
	for (unsigned i = 0U; i < SP1_DYSON_COUNT; ++i) live[i] = -1;
	sp1_dyson_init(on_live);
	sp1_dyson_poll(hs.now);
}

static bool at(const char *state) { return !strcmp(sp1_dyson_state(), state); }
static bool ended(const char *result) { return at("off") && !strcmp(sp1_dyson_result(), result); }

static bool no_keys_left(void)
{
	static const uint8_t none[DYSON_HELLO_LEN];

	return dyson_same(g.key, none, 16U) && dyson_same(g.nonce, none, 16U) && dyson_same(g.account, none, 16U) &&
	       dyson_same(g.msg, none, sizeof(g.msg));
}

static void test_session(void)
{
	// nothing goes on air by itself, nor without a key or a radio
	power_up();
	runs(60000U);
	sp1_dyson_set(SP1_DYSON_EQ, 0U, false);
	assert(at("off") && !hs.scan_cmds && !hs.writes);
	hs.has_ltk = false;
	sp1_dyson_set(SP1_DYSON_ANC, 2U, true);
	assert(sp1_dyson_connect() == -ENOENT && at("off") && !hs.scan_cmds && no_keys_left());
	hs.has_ltk = true;
	hs.radio = false;
	assert(sp1_dyson_connect() == -ENODEV && at("off") && no_keys_left());

	// with one the session opens and the live state comes in, whether the product info is told or not
	for (unsigned info = 0U; info < 2U; ++info) {
		power_up();
		hs.says_info = info;
		hs.anc = 3U;
		assert(!sp1_dyson_connect() && at("scanning") && !sp1_dyson_connect() && hs.scan_cmds == 1U);
		runs(8000U);
		assert(at("ready") && hs.open && live[SP1_DYSON_ANC] == 3 && live[SP1_DYSON_EQ] == 2 && live[SP1_DYSON_FAN] == -1);
		assert(hs.watched[H_AUTH + 1] && hs.watched[H_ATTR + 1] && hs.watched[H_FAN + 1] && !hs.watched[H_OTHER + 1]);
		assert(hs.connects == 1U && !hs.hangups && dyson_same(g.key, (const uint8_t[16]){0}, 16U));

		// settings go through, the last of a row wins
		sp1_dyson_set(SP1_DYSON_ANC, 0U, true);
		sp1_dyson_set(SP1_DYSON_ANC, 2U, true);
		sp1_dyson_set(SP1_DYSON_EQ, 0U, false);
		sp1_dyson_set(SP1_DYSON_FAN, 3U, true);
		hs.fan_auto = 1U;
		runs(2000U);
		assert(hs.anc == 2U && hs.eq == 0U && hs.fan == 3U && !hs.fan_auto);
		assert(live[SP1_DYSON_ANC] == 2 && live[SP1_DYSON_EQ] == 0 && live[SP1_DYSON_FAN] == 3);
		// the wearer turns something on the headset itself
		says(H_ATTR, DYSON_MSG_REPORT, (const uint8_t[]){ 0x0B, 0x40, 1, 0, 1 }, 5U);
		event(SP1_EVT_BLE_NOTIFY, (const uint8_t[]){ H_FAN, 0, 1 }, 3U);
		// garbage of any kind changes nothing
		says(H_ATTR, DYSON_MSG_REPORT, (const uint8_t[]){ 0x0A, 0x40, 1, 0, 9 }, 5U);
		event(SP1_EVT_BLE_NOTIFY, (const uint8_t[]){ H_FAN, 0, 200 }, 3U);
		event(SP1_EVT_BLE_NOTIFY, (const uint8_t[]){ H_ATTR, 0, 7, 7 }, 4U);
		event(SP1_EVT_BLE_NOTIFY, (const uint8_t[]){ H_ATTR, 0 }, 2U);
		event(SP1_EVT_BLE_FOUND, (const uint8_t[]){ 9 }, 1U);
		runs(100U);
		assert(at("ready") && live[SP1_DYSON_EQ] == 1 && live[SP1_DYSON_ANC] == 2 && live[SP1_DYSON_FAN] == 1);
		sp1_dyson_disconnect();
		runs(100U);
		assert(ended("ok") && hs.hangups == 1U && no_keys_left());
		runs(60000U);
		assert(at("off") && hs.scan_cmds == 1U);
	}

	// one press opens the link and is not lost on the way
	power_up();
	sp1_dyson_set(SP1_DYSON_ANC, 2U, true);
	runs(3000U);
	assert(at("ready") && hs.anc == 2U && live[SP1_DYSON_ANC] == 2);

	// a full queue of the controller only delays it
	hs.refuse_writes = SEND_TRIES - 1U;
	sp1_dyson_set(SP1_DYSON_ANC, 3U, true);
	runs(2000U);
	assert(at("ready") && hs.anc == 3U);
	hs.refuse_writes = 100U;
	sp1_dyson_set(SP1_DYSON_ANC, 0U, true);
	runs(3000U);
	assert(ended("link-lost") && no_keys_left());
}

static void test_failures(void)
{
	// nobody there: the scan ends on time and nothing tries again
	power_up();
	hs.there = false;
	assert(!sp1_dyson_connect());
	runs(SCAN_MS - 100U);
	assert(at("scanning") && hs.scans);
	runs(200U);
	assert(ended("not-found") && !hs.scans && hs.hangups == 1U);
	runs(60000U);
	assert(hs.scan_cmds == 1U);

	power_up();
	hs.services = false;
	assert(!sp1_dyson_connect());
	runs(1000U);
	assert(ended("no-service") && !hs.linked);

	// the wrong key is noticed by us, the wrong account by the headset, which says nothing
	power_up();
	hs.key[3] ^= 1U;
	assert(!sp1_dyson_connect());
	runs(4000U);
	assert(ended("key-refused") && !hs.open && !hs.linked && no_keys_left());
	power_up();
	hs.has_account = false;
	assert(!sp1_dyson_connect());
	runs(4000U);
	assert(at("auth"));
	runs(AUTH_MS);
	assert(ended("key-refused") && !hs.open);
	power_up();
	hs.silent = true;
	assert(!sp1_dyson_connect());
	runs(INFO_MS + AUTH_MS + 4000U);
	assert(ended("key-refused"));

	// where it stopped and why, zero when we gave up ourselves
	for (unsigned stage = 0U; stage < 2U; ++stage) {
		for (unsigned lost = 0U; lost < 2U; ++lost) {
			power_up();
			assert(!sp1_dyson_connect() && !sp1_dyson_disc());
			on_ble(SP1_EVT_BLE_FOUND, (const uint8_t[8]){ [0] = 1, [6] = 1 }, 8U);
			assert(at("link"));
			if (stage) on_ble(SP1_EVT_BLE_LINK, (const uint8_t[]){ 1, 0 }, 2U);
			assert(at(stage ? "find" : "link"));
			if (lost) on_ble(SP1_EVT_BLE_LINK, (const uint8_t[]){ 0, 0x3E }, 2U);
			else sp1_dyson_poll(hs.now + LINK_MS);
			assert(ended("link-lost") && sp1_dyson_disc() == (lost ? 0x3EU : 0U));
		}
	}
	assert(!sp1_dyson_connect() && !sp1_dyson_disc());

	// a link or a controller that goes away in any state, and a new try right behind it
	for (unsigned when = 0U; when < 3000U; when += 45U) {
		for (unsigned how = 0U; how < 3U; ++how) {
			power_up();
			assert(!sp1_dyson_connect());
			runs(when);
			if (how == 0U) sp1_dyson_disconnect();
			else if (how == 1U && hs.linked) event(SP1_EVT_BLE_LINK, (const uint8_t[]){ 0, 8 }, 2U);
			else to_dyson(0U, NULL, 0U);
			if (how != 1U) assert(at("off") && no_keys_left() && !hs.linked);
			if (how == 1U) runs(100U);
			assert(!sp1_dyson_connect());
			runs(9000U);
			assert(at("ready"));
		}
	}
}

int main(void)
{
	test_hmac();
	test_hkdf();
	test_aes();
	test_fragments();
	test_auth();
	test_attributes();
	test_session();
	test_failures();
	puts("DYSON CRYPTO, FRAMING AND SESSION TESTS: PASS");
	return 0;
}
