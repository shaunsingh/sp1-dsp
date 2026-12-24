#include "../fw/src/hcd.h"
#include "btv2.h"
#include "cybtload.h"
#include "sha256.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

// the whole 1 mb part, everything outside the store must stay untouched
#define FLASH 0x100000U
static uint8_t flash[FLASH];
static unsigned erases, fed, stop_after = ~0U, writes;

static int erase(uint32_t addr)
{
	assert(sp1_hcd_range(addr, SP1_HCD_PAGE) && !(addr % SP1_HCD_PAGE));
	assert(fed > erases);
	memset(flash + addr, 0xFF, SP1_HCD_PAGE);
	++erases;
	return 0;
}

// nor flash only clears bits
static int put(uint32_t addr, const void *src, size_t n)
{
	const uint8_t *p = src;

	assert(sp1_hcd_range(addr, n) && !((addr | n) & 3U));
	if (writes++ >= stop_after) return -5;
	for (size_t i = 0; i < n; ++i) flash[addr + i] &= p[i];
	return 0;
}

static void feed(void) { ++fed; }

static const sp1_hcd_io_t io = { erase, put, flash + SP1_HCD_LO, feed };

static bool loads(void)
{
	cybt_loader l;
	size_t n = 0;
	const uint8_t *s = sp1_hcd_store(&n);

	return s && cybt_begin(&l, s, n, SP1_HCD_VERSION, sp1_sha256);
}

static sp1_hcd_err_t upload(const uint8_t *img, uint32_t len, uint32_t crc, const uint8_t sha[32], uint32_t upto)
{
	sp1_hcd_err_t err = sp1_hcd_begin(len, crc, sha, SP1_HCD_VERSION);

	for (uint32_t off = 0; !err && off < upto; off += SP1_HCD_CHUNK) {
		const uint32_t n = len - off < SP1_HCD_CHUNK ? len - off : SP1_HCD_CHUNK;

		err = sp1_hcd_chunk(off, img + off, n);
		if (!err) assert(sp1_hcd_chunk(off, img + off, n) == SP1_HCD_OK);
		assert(!loads());
	}
	return err ? err : sp1_hcd_commit();
}

static void digests(void)
{
	uint8_t d[32];
	const uint8_t abc[] = { 0xba, 0x78, 0x16, 0xbf, 0x8f, 0x01, 0xcf, 0xea, 0x41, 0x41, 0x40, 0xde, 0x5d, 0xae, 0x22, 0x23,
				0xb0, 0x03, 0x61, 0xa3, 0x96, 0x17, 0x7a, 0x9c, 0xb4, 0x10, 0xff, 0x61, 0xf2, 0x00, 0x15, 0xad };
	const uint8_t none[] = { 0xe3, 0xb0, 0xc4, 0x42, 0x98, 0xfc, 0x1c, 0x14, 0x9a, 0xfb, 0xf4, 0xc8, 0x99, 0x6f, 0xb9, 0x24,
				 0x27, 0xae, 0x41, 0xe4, 0x64, 0x9b, 0x93, 0x4c, 0xa4, 0x95, 0x99, 0x1b, 0x78, 0x52, 0xb8, 0x55 };
	const uint8_t two[] = { 0x24, 0x8d, 0x6a, 0x61, 0xd2, 0x06, 0x38, 0xb8, 0xe5, 0xc0, 0x26, 0x93, 0x0c, 0x3e, 0x60, 0x39,
				0xa3, 0x3c, 0xe4, 0x59, 0x64, 0xff, 0x21, 0x67, 0xf6, 0xec, 0xed, 0xd4, 0x19, 0xdb, 0x06, 0xc1 };
	const char *msg = "abcdbcdecdefdefgefghfghighijhijkijkljklmklmnlmnomnopnopq";

	assert(sp1_sha256((const uint8_t *)"abc", 3, d) && !memcmp(d, abc, 32));
	assert(sp1_sha256(NULL, 0, d) && !memcmp(d, none, 32));
	assert(sp1_sha256((const uint8_t *)msg, 56, d) && !memcmp(d, two, 32));
	assert(!sp1_sha256(NULL, 1, d));
}

int main(int argc, char **argv)
{
	static uint8_t img[SP1_HCD_MAX];
	uint32_t len = 0;
	uint8_t sha[32], bad[32];

	digests();
	if (argc > 1) {
		FILE *f = fopen(argv[1], "rb");

		assert(f);
		len = (uint32_t)fread(img, 1, sizeof(img), f);
		assert(len > 7 && fgetc(f) == EOF);
		fclose(f);
	} else {
		for (unsigned r = 0; r < 300; ++r) {
			img[len] = 0x4C;
			img[len + 1] = 0xFC;
			img[len + 2] = (uint8_t)(4 + 1 + r % 249);
			btv2_wr_le32(img + len + 3, BTV2_SRAM_LO + r * 256);
			memset(img + len + 7, (int)r, 1 + r % 249);
			len += 3U + img[len + 2];
		}
		const uint8_t launch[] = { 0x4E, 0xFC, 4, 0xFF, 0xFF, 0xFF, 0xFF };

		memcpy(img + len, launch, sizeof(launch));
		len += sizeof(launch);
	}
	assert(sp1_sha256(img, len, sha));
	const uint32_t crc = cybt_crc32(img, len);

	memset(flash, 0xA5, sizeof(flash));
	assert(sp1_hcd_chunk(0, img, 4) == SP1_HCD_ORDER && sp1_hcd_commit() == SP1_HCD_ORDER);
	assert(sp1_hcd_init(&io) == 0 && !loads());

	// range checks sit under every caller
	assert(!sp1_hcd_range(SP1_HCD_LO - 1, 1) && !sp1_hcd_range(SP1_HCD_HI, 1) && !sp1_hcd_range(SP1_HCD_HI - 4, 8));
	assert(!sp1_hcd_range(UINT32_MAX, 2) && sp1_hcd_range(SP1_HCD_HI - 4096, 4096));
	assert(sp1_hcd_begin(0, crc, sha, 2) == SP1_HCD_ARG && sp1_hcd_begin(SP1_HCD_MAX + 1, crc, sha, 2) == SP1_HCD_ARG);
	assert(sp1_hcd_begin(len, crc, sha, 1) == SP1_HCD_ARG && !erases);

	assert(upload(img, len, crc, sha, len) == SP1_HCD_OK && loads());
	assert(erases == (CYBT_HEADER + len + SP1_HCD_PAGE - 1) / SP1_HCD_PAGE);

	// order, alignment and size
	assert(sp1_hcd_begin(len, crc, sha, 2) == SP1_HCD_OK && !loads());
	assert(sp1_hcd_chunk(256, img + 256, 256) == SP1_HCD_ORDER && sp1_hcd_chunk(0, img, 255) == SP1_HCD_ORDER);
	assert(sp1_hcd_chunk(0, img, 257) == SP1_HCD_ARG && sp1_hcd_chunk(len, img, 1) == SP1_HCD_ARG);
	assert(sp1_hcd_chunk(UINT32_MAX, img, 4) == SP1_HCD_ARG && sp1_hcd_commit() == SP1_HCD_ORDER);
	sp1_hcd_abort();
	assert(sp1_hcd_chunk(0, img, 256) == SP1_HCD_ORDER && !loads());

	// wrong digests, a forbidden record and a dead flash never leave a valid store
	memcpy(bad, sha, 32);
	bad[31] ^= 1;
	assert(upload(img, len, crc, bad, len) == SP1_HCD_DIGEST && !loads());
	assert(upload(img, len, crc ^ 1, sha, len) == SP1_HCD_DIGEST && !loads());
	img[0] ^= 1;
	assert(sp1_sha256(img, len, bad));
	assert(upload(img, len, cybt_crc32(img, len), bad, len) == SP1_HCD_IMAGE && !loads());
	img[0] ^= 1;
	for (unsigned cut = 0; cut <= len / 256; cut += 37) {
		writes = 0;
		stop_after = cut;
		assert(upload(img, len, crc, sha, len) == SP1_HCD_FLASH && !loads());
		stop_after = ~0U;
	}

	// nothing moves while audio runs
	assert(upload(img, len, crc, sha, len) == SP1_HCD_OK && loads());
	erases = 0;
	sp1_hcd_lock(true);
	assert(sp1_hcd_begin(len, crc, sha, 2) == SP1_HCD_BUSY && sp1_hcd_erase() == SP1_HCD_BUSY && !erases && loads());
	sp1_hcd_lock(false);
	fed = 1;
	assert(sp1_hcd_erase() == SP1_HCD_OK && erases == 32 && !loads());

	for (uint32_t i = 0; i < FLASH; ++i)
		if (!sp1_hcd_range(i, 1)) assert(flash[i] == 0xA5);
	printf("controller image store: PASS (%u bytes, flash outside 0xdf000..0xfefff untouched)\n", len);
	return 0;
}
