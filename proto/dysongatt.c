#include "dysongatt.h"
#include "sha256.h"

#include <string.h>

#define HMAC_BLOCK 64U

void dyson_wipe(void *p, size_t n)
{
	volatile uint8_t *b = p;

	while (n--) *b++ = 0U;
}

bool dyson_same(const uint8_t *a, const uint8_t *b, size_t n)
{
	uint8_t diff = 0U;

	for (size_t i = 0U; i < n; ++i) diff |= (uint8_t)(a[i] ^ b[i]);
	return diff == 0U;
}

bool dyson_hmac(const uint8_t *key, size_t key_len, const uint8_t *msg, size_t n, uint8_t mac[DYSON_MAC_LEN])
{
	uint8_t pad[HMAC_BLOCK] = {0}, buf[HMAC_BLOCK + DYSON_MAX_PAYLOAD];

	if (n > DYSON_MAX_PAYLOAD) return false;
	if (key_len > HMAC_BLOCK) (void)sp1_sha256(key, key_len, pad);
	else if (key_len) memcpy(pad, key, key_len);
	for (size_t i = 0U; i < HMAC_BLOCK; ++i) buf[i] = pad[i] ^ 0x36U;
	if (n) memcpy(buf + HMAC_BLOCK, msg, n);
	(void)sp1_sha256(buf, HMAC_BLOCK + n, mac);
	for (size_t i = 0U; i < HMAC_BLOCK; ++i) buf[i] = pad[i] ^ 0x5CU;
	memcpy(buf + HMAC_BLOCK, mac, DYSON_MAC_LEN);
	(void)sp1_sha256(buf, HMAC_BLOCK + DYSON_MAC_LEN, mac);
	dyson_wipe(pad, sizeof(pad));
	dyson_wipe(buf, sizeof(buf));
	return true;
}

bool dyson_hkdf(const uint8_t *salt, size_t salt_len, const uint8_t *ikm, size_t ikm_len,
		const uint8_t *info, size_t info_len, uint8_t *okm, size_t n)
{
	uint8_t prk[DYSON_MAC_LEN], t[DYSON_MAC_LEN], buf[DYSON_MAC_LEN + 128U + 1U];
	size_t done = 0U, have = 0U;

	if (info_len > 128U || n > 255U * DYSON_MAC_LEN || !dyson_hmac(salt, salt_len, ikm, ikm_len, prk)) return false;
	for (uint8_t i = 1U; done < n; ++i) {
		const size_t left = n - done, take = left < sizeof(t) ? left : sizeof(t);

		if (have) memcpy(buf, t, have);
		if (info_len) memcpy(buf + have, info, info_len);
		buf[have + info_len] = i;
		(void)dyson_hmac(prk, sizeof(prk), buf, have + info_len + 1U, t);
		have = sizeof(t);
		memcpy(okm + done, t, take);
		done += take;
	}
	dyson_wipe(prk, sizeof(prk));
	dyson_wipe(t, sizeof(t));
	dyson_wipe(buf, sizeof(buf));
	return true;
}

static uint8_t gf_double(uint8_t a) { return (uint8_t)((a << 1) ^ (0x1BU & (0U - (a >> 7)))); }

static uint8_t gf_mul(uint8_t a, uint8_t b)
{
	uint8_t p = 0U;

	for (unsigned i = 0U; i < 8U; ++i) {
		p ^= (uint8_t)(a & (0U - (b & 1U)));
		a = gf_double(a);
		b >>= 1;
	}
	return p;
}

// x^254, computed so no table lookup depends on the key
static uint8_t gf_inv(uint8_t x)
{
	uint8_t y = x;

	for (unsigned i = 0U; i < 6U; ++i) y = gf_mul(gf_mul(y, y), x);
	return gf_mul(y, y);
}

static uint8_t rotl8(uint8_t x, unsigned n) { return (uint8_t)((x << n) | (x >> (8U - n))); }

static uint8_t sbox(uint8_t x)
{
	x = gf_inv(x);
	return (uint8_t)(x ^ rotl8(x, 1U) ^ rotl8(x, 2U) ^ rotl8(x, 3U) ^ rotl8(x, 4U) ^ 0x63U);
}

static uint8_t unsbox(uint8_t x) { return gf_inv((uint8_t)(rotl8(x, 1U) ^ rotl8(x, 3U) ^ rotl8(x, 6U) ^ 0x05U)); }

static void expand_key(const uint8_t key[16], uint8_t rk[176])
{
	uint8_t rcon = 1U;

	memcpy(rk, key, 16U);
	for (unsigned i = 16U; i < 176U; i += 4U) {
		uint8_t t[4];

		memcpy(t, rk + i - 4U, 4U);
		if (i % 16U == 0U) {
			const uint8_t first = t[0];

			t[0] = sbox(t[1]) ^ rcon;
			t[1] = sbox(t[2]);
			t[2] = sbox(t[3]);
			t[3] = sbox(first);
			rcon = gf_double(rcon);
		}
		for (unsigned j = 0U; j < 4U; ++j) rk[i + j] = rk[i + j - 16U] ^ t[j];
	}
}

static void add_key(uint8_t s[16], const uint8_t *rk)
{
	for (unsigned i = 0U; i < 16U; ++i) s[i] ^= rk[i];
}

static void mix(uint8_t s[16], uint8_t a, uint8_t b, uint8_t c, uint8_t d)
{
	for (unsigned i = 0U; i < 16U; i += 4U) {
		uint8_t t[4];

		memcpy(t, s + i, 4U);
		for (unsigned j = 0U; j < 4U; ++j) {
			s[i + j] = gf_mul(t[j], a) ^ gf_mul(t[(j + 1U) % 4U], b) ^
				   gf_mul(t[(j + 2U) % 4U], c) ^ gf_mul(t[(j + 3U) % 4U], d);
		}
	}
}

static void encrypt_block(const uint8_t rk[176], uint8_t s[16])
{
	add_key(s, rk);
	for (unsigned r = 1U; r <= 10U; ++r) {
		uint8_t t[16];

		for (unsigned i = 0U; i < 16U; ++i) t[i] = sbox(s[(i * 5U) % 16U]);
		if (r < 10U) mix(t, 2U, 3U, 1U, 1U);
		add_key(t, rk + 16U * r);
		memcpy(s, t, sizeof(t));
	}
}

static void decrypt_block(const uint8_t rk[176], uint8_t s[16])
{
	for (unsigned r = 10U; r; --r) {
		uint8_t t[16];

		add_key(s, rk + 16U * r);
		if (r < 10U) mix(s, 14U, 11U, 13U, 9U);
		for (unsigned i = 0U; i < 16U; ++i) t[(i * 5U) % 16U] = unsbox(s[i]);
		memcpy(s, t, sizeof(t));
	}
	add_key(s, rk);
}

void dyson_aes_encrypt(const uint8_t key[DYSON_KEY_LEN], uint8_t block[16])
{
	uint8_t rk[176];

	expand_key(key, rk);
	encrypt_block(rk, block);
	dyson_wipe(rk, sizeof(rk));
}

void dyson_aes_decrypt(const uint8_t key[DYSON_KEY_LEN], uint8_t block[16])
{
	uint8_t rk[176];

	expand_key(key, rk);
	decrypt_block(rk, block);
	dyson_wipe(rk, sizeof(rk));
}

bool dyson_cbc_encrypt(const uint8_t key[DYSON_KEY_LEN], const uint8_t iv[16], uint8_t *buf, size_t n)
{
	uint8_t rk[176];

	if (n % 16U) return false;
	expand_key(key, rk);
	for (size_t i = 0U; i < n; i += 16U) {
		add_key(buf + i, i ? buf + i - 16U : iv);
		encrypt_block(rk, buf + i);
	}
	dyson_wipe(rk, sizeof(rk));
	return true;
}

bool dyson_cbc_decrypt(const uint8_t key[DYSON_KEY_LEN], const uint8_t iv[16], uint8_t *buf, size_t n)
{
	uint8_t rk[176];

	if (n % 16U) return false;
	expand_key(key, rk);
	// from the end, so the block before is still ciphertext
	for (size_t i = n; i; i -= 16U) {
		decrypt_block(rk, buf + i - 16U);
		add_key(buf + i - 16U, i > 16U ? buf + i - 32U : iv);
	}
	dyson_wipe(rk, sizeof(rk));
	return true;
}

size_t dyson_pad(uint8_t *buf, size_t n, size_t cap)
{
	const size_t pad = 16U - n % 16U;

	if (n > cap || pad > cap - n) return 0U;
	memset(buf + n, (int)pad, pad);
	return n + pad;
}

bool dyson_unpad(const uint8_t *buf, size_t n, size_t *out)
{
	if (!n || n % 16U) return false;
	const uint32_t pad = buf[n - 1U];
	uint32_t bad = ((pad - 1U) >> 8) | ((16U - pad) >> 8);

	for (uint32_t i = 0U; i < 16U; ++i) bad |= (uint32_t)(buf[n - 1U - i] ^ pad) & ((i - pad) >> 8);
	if (bad) return false;
	*out = n - pad;
	return true;
}

bool dyson_auth_key(const uint8_t ltk[DYSON_KEY_LEN], uint8_t key[DYSON_KEY_LEN])
{
	static const uint8_t info[16] = "USER_AUTH_AES";

	return dyson_hkdf(NULL, 0U, ltk, DYSON_KEY_LEN, info, sizeof(info), key, DYSON_KEY_LEN);
}

// iv, one block and the mac over that block
static void seal(const uint8_t key[DYSON_KEY_LEN], const uint8_t iv[16], const uint8_t block[16], uint8_t out[64])
{
	memcpy(out, iv, 16U);
	memcpy(out + 16U, block, 16U);
	(void)dyson_cbc_encrypt(key, iv, out + 16U, 16U);
	(void)dyson_hmac(key, DYSON_KEY_LEN, out + 16U, 16U, out + 32U);
}

void dyson_auth_hello(const uint8_t key[DYSON_KEY_LEN], const uint8_t account[16], const uint8_t nonce[16],
		      const uint8_t iv[16], uint8_t out[DYSON_HELLO_LEN])
{
	memcpy(out, account, 16U);
	out[16] = out[17] = 0U;
	seal(key, iv, nonce, out + 18U);
}

bool dyson_auth_check(const uint8_t key[DYSON_KEY_LEN], const uint8_t nonce[16], const uint8_t *msg, size_t n,
		      uint8_t challenge[16])
{
	uint8_t plain[32], mac[DYSON_MAC_LEN];
	bool ok = true;

	if (n < DYSON_CHALLENGE_MIN) return false;
	if (n >= DYSON_CHALLENGE_LEN) {
		(void)dyson_hmac(key, DYSON_KEY_LEN, msg + 18U, sizeof(plain), mac);
		ok = dyson_same(mac, msg + 50U, sizeof(mac));
	}
	memcpy(plain, msg + 18U, sizeof(plain));
	(void)dyson_cbc_decrypt(key, msg + 2U, plain, sizeof(plain));
	ok = dyson_same(plain, nonce, 16U) && ok;
	if (ok) memcpy(challenge, plain + 16U, 16U);
	dyson_wipe(plain, sizeof(plain));
	return ok;
}

void dyson_auth_proof(const uint8_t key[DYSON_KEY_LEN], const uint8_t challenge[16], const uint8_t iv[16],
		      uint8_t out[DYSON_PROOF_LEN])
{
	out[0] = out[1] = 0U;
	seal(key, iv, challenge, out + 2U);
}

unsigned dyson_fragments(size_t n) { return n > DYSON_MAX_PAYLOAD ? 0U : (unsigned)(n / (DYSON_MTU - 1U)) + 1U; }

size_t dyson_fragment(uint8_t kind, const uint8_t *payload, size_t n, unsigned index, uint8_t out[DYSON_MTU])
{
	const unsigned total = dyson_fragments(n);

	if (index >= total) return 0U;
	// the kind counts as the first byte of the message
	const size_t from = (size_t)index * (DYSON_MTU - 1U), left = n + 1U - from;
	const size_t take = left < DYSON_MTU - 1U ? left : DYSON_MTU - 1U;

	out[0] = (uint8_t)(index ? index : 0x80U | (total - 1U));
	if (index) {
		memcpy(out + 1U, payload + from - 1U, take);
	} else {
		out[1] = kind;
		if (take > 1U) memcpy(out + 2U, payload, take - 1U);
	}
	return take + 1U;
}

dyson_rx_result_t dyson_reassemble(dyson_rx_t *rx, const uint8_t *frame, size_t n)
{
	const uint8_t total = rx->total;

	// only a good fragment that is not the last keeps the message open
	rx->total = 0U;
	if (n < 2U || n > DYSON_MTU) return DYSON_RX_BAD;
	const uint8_t index = frame[0] & 0x7FU;

	if (frame[0] & 0x80U) {
		if (index > DYSON_MAX_PAYLOAD / (DYSON_MTU - 1U)) return DYSON_RX_BAD;
		rx->next = 0U;
		rx->len = 0U;
	} else if (!total || index != rx->next) {
		return DYSON_RX_BAD;
	}
	const uint8_t want = frame[0] & 0x80U ? (uint8_t)(index + 1U) : total;

	if (rx->len + n - 1U > sizeof(rx->body)) return DYSON_RX_BAD;
	memcpy(rx->body + rx->len, frame + 1U, n - 1U);
	rx->len = (uint16_t)(rx->len + n - 1U);
	if (++rx->next == want) return DYSON_RX_DONE;
	if (n != DYSON_MTU) return DYSON_RX_BAD;
	rx->total = want;
	return DYSON_RX_MORE;
}

static void put16(uint8_t *p, uint16_t v)
{
	p[0] = (uint8_t)v;
	p[1] = (uint8_t)(v >> 8);
}

static uint16_t get16(const uint8_t *p) { return (uint16_t)(p[0] | p[1] << 8); }

size_t dyson_attr_get(uint16_t id, uint8_t out[2])
{
	put16(out, id);
	return 2U;
}

size_t dyson_attr_subscribe(uint16_t id, uint8_t out[3])
{
	put16(out, id);
	out[2] = 0U;
	return 3U;
}

size_t dyson_attr_set(uint16_t id, uint8_t value, uint8_t out[5])
{
	put16(out, id);
	put16(out + 2U, 1U);
	out[4] = value;
	return 5U;
}

bool dyson_attr_parse(uint8_t kind, const uint8_t *payload, size_t n, uint16_t *id, uint8_t *value)
{
	// an answer has a status between the id and the length
	const size_t at = kind == DYSON_MSG_VALUE ? 3U : 2U;

	if ((kind != DYSON_MSG_VALUE && kind != DYSON_MSG_REPORT) || n < at + 3U) return false;
	const uint16_t len = get16(payload + at);

	if ((at == 3U && payload[2]) || !len || len != n - at - 2U) return false;
	*id = get16(payload);
	*value = payload[at + 2U];
	return true;
}
