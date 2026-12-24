#include "sha256.h"

#include <string.h>

static const uint32_t K[64] = {
	0x428a2f98U, 0x71374491U, 0xb5c0fbcfU, 0xe9b5dba5U, 0x3956c25bU, 0x59f111f1U, 0x923f82a4U, 0xab1c5ed5U,
	0xd807aa98U, 0x12835b01U, 0x243185beU, 0x550c7dc3U, 0x72be5d74U, 0x80deb1feU, 0x9bdc06a7U, 0xc19bf174U,
	0xe49b69c1U, 0xefbe4786U, 0x0fc19dc6U, 0x240ca1ccU, 0x2de92c6fU, 0x4a7484aaU, 0x5cb0a9dcU, 0x76f988daU,
	0x983e5152U, 0xa831c66dU, 0xb00327c8U, 0xbf597fc7U, 0xc6e00bf3U, 0xd5a79147U, 0x06ca6351U, 0x14292967U,
	0x27b70a85U, 0x2e1b2138U, 0x4d2c6dfcU, 0x53380d13U, 0x650a7354U, 0x766a0abbU, 0x81c2c92eU, 0x92722c85U,
	0xa2bfe8a1U, 0xa81a664bU, 0xc24b8b70U, 0xc76c51a3U, 0xd192e819U, 0xd6990624U, 0xf40e3585U, 0x106aa070U,
	0x19a4c116U, 0x1e376c08U, 0x2748774cU, 0x34b0bcb5U, 0x391c0cb3U, 0x4ed8aa4aU, 0x5b9cca4fU, 0x682e6ff3U,
	0x748f82eeU, 0x78a5636fU, 0x84c87814U, 0x8cc70208U, 0x90befffaU, 0xa4506cebU, 0xbef9a3f7U, 0xc67178f2U,
};

static inline uint32_t ror(uint32_t x, unsigned n) { return (x >> n) | (x << (32U - n)); }

static void block(uint32_t h[8], const uint8_t *p)
{
	uint32_t w[16], s[8];

	for (unsigned i = 0; i < 16U; ++i)
		w[i] = (uint32_t)p[4 * i] << 24 | (uint32_t)p[4 * i + 1] << 16 |
		       (uint32_t)p[4 * i + 2] << 8 | p[4 * i + 3];
	memcpy(s, h, sizeof(s));
	for (unsigned i = 0; i < 64U; ++i) {
		if (i >= 16U) {
			const uint32_t a = w[(i + 1U) & 15U], b = w[(i + 14U) & 15U];

			w[i & 15U] += (ror(a, 7) ^ ror(a, 18) ^ (a >> 3)) + w[(i + 9U) & 15U] +
				      (ror(b, 17) ^ ror(b, 19) ^ (b >> 10));
		}
		const uint32_t t1 = s[7] + (ror(s[4], 6) ^ ror(s[4], 11) ^ ror(s[4], 25)) +
				    ((s[4] & s[5]) ^ (~s[4] & s[6])) + K[i] + w[i & 15U];
		const uint32_t t2 = (ror(s[0], 2) ^ ror(s[0], 13) ^ ror(s[0], 22)) +
				    ((s[0] & s[1]) ^ (s[0] & s[2]) ^ (s[1] & s[2]));

		memmove(s + 1, s, 7U * sizeof(*s));
		s[4] += t1;
		s[0] = t1 + t2;
	}
	for (unsigned i = 0; i < 8U; ++i) h[i] += s[i];
}

bool sp1_sha256(const uint8_t *data, size_t n, uint8_t digest[32])
{
	uint32_t h[8] = {
		0x6a09e667U, 0xbb67ae85U, 0x3c6ef372U, 0xa54ff53aU, 0x510e527fU, 0x9b05688cU, 0x1f83d9abU, 0x5be0cd19U,
	};
	uint8_t tail[128] = {0};

	if ((!data && n) || !digest) return false;
	const size_t full = n & ~(size_t)63U, rest = n - full, pad = rest < 56U ? 64U : 128U;

	for (size_t i = 0; i < full; i += 64U) block(h, data + i);
	if (rest) memcpy(tail, data + full, rest);
	tail[rest] = 0x80U;
	const uint64_t bits = (uint64_t)n * 8U;

	for (unsigned i = 0; i < 8U; ++i) tail[pad - 1U - i] = (uint8_t)(bits >> (8U * i));
	for (size_t i = 0; i < pad; i += 64U) block(h, tail + i);
	for (unsigned i = 0; i < 32U; ++i) digest[i] = (uint8_t)(h[i / 4U] >> (24U - 8U * (i % 4U)));
	return true;
}
