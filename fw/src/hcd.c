#include "hcd.h"
#include "btv2.h"
#include "cybtload.h"
#include "sha256.h"

#include <string.h>

static const sp1_hcd_io_t *g_io;
static uint32_t g_len, g_pos;
static uint32_t g_head[CYBT_HEADER / 4U];
static bool g_open, g_busy;
static bool (*g_busy_fn)(void);

static bool is_busy(void)
{
	return g_busy_fn ? g_busy_fn() : g_busy;
}

static sp1_hcd_err_t erase(size_t bytes)
{
	for (uint32_t addr = SP1_HCD_LO; addr < SP1_HCD_LO + bytes; addr += SP1_HCD_PAGE) {
		if (!sp1_hcd_range(addr, SP1_HCD_PAGE)) return SP1_HCD_ARG;
		g_io->feed();
		if (g_io->erase(addr)) return SP1_HCD_FLASH;
	}
	g_io->feed();
	return SP1_HCD_OK;
}

static sp1_hcd_err_t write(uint32_t off, const void *src, size_t n)
{
	const uint32_t addr = SP1_HCD_LO + off;

	if (!sp1_hcd_range(addr, n) || ((addr | n) & 3U)) return SP1_HCD_ARG;
	if (g_io->write(addr, src, n) || memcmp(g_io->base + off, src, n)) return SP1_HCD_FLASH;
	return SP1_HCD_OK;
}

void sp1_hcd_lock(bool busy) { g_busy = busy; }
void sp1_hcd_set_busy(bool (*busy)(void)) { g_busy_fn = busy; }

void sp1_hcd_abort(void)
{
	g_open = false;
	g_len = g_pos = 0U;
}

sp1_hcd_err_t sp1_hcd_begin(uint32_t len, uint32_t crc, const uint8_t sha[32], uint32_t version)
{
	if (!g_io) return SP1_HCD_FLASH;
	if (is_busy()) return SP1_HCD_BUSY;
	if (!len || len > SP1_HCD_MAX || !sha || version != SP1_HCD_VERSION) return SP1_HCD_ARG;
	sp1_hcd_abort();
	sp1_hcd_err_t err = erase(CYBT_HEADER + (size_t)len);

	if (err) return err;
	uint8_t *h = (uint8_t *)g_head;

	btv2_wr_le32(h, CYBT_MAGIC);
	btv2_wr_le32(h + 4, CYBT_FORMAT);
	btv2_wr_le32(h + 8, len);
	btv2_wr_le32(h + 12, crc);
	btv2_wr_le32(h + 16, version);
	memcpy(h + 20, sha, 32);
	g_len = len;
	g_open = true;
	return SP1_HCD_OK;
}

sp1_hcd_err_t sp1_hcd_chunk(uint32_t off, const uint8_t *data, size_t n)
{
	uint32_t words[SP1_HCD_CHUNK / 4U];

	if (is_busy()) return SP1_HCD_BUSY;
	if (!g_open) return SP1_HCD_ORDER;
	if (!data || !n || n > SP1_HCD_CHUNK || off > g_len || n > g_len - off) return SP1_HCD_ARG;
	// the host repeats a chunk when it missed the answer
	if (off + n == g_pos && !memcmp(g_io->base + CYBT_HEADER + off, data, n)) return SP1_HCD_OK;
	if (off != g_pos || ((n & 3U) && off + n != g_len)) return SP1_HCD_ORDER;
	const size_t padded = (n + 3U) & ~(size_t)3U;

	memset(words, 0xFF, sizeof(words));
	memcpy(words, data, n);
	sp1_hcd_err_t err = write(CYBT_HEADER + off, words, padded);

	if (err) {
		sp1_hcd_abort();
		return err;
	}
	g_pos += (uint32_t)n;
	return SP1_HCD_OK;
}

sp1_hcd_err_t sp1_hcd_commit(void)
{
	if (is_busy()) return SP1_HCD_BUSY;
	if (!g_open || g_pos != g_len) return SP1_HCD_ORDER;
	const uint8_t *h = (const uint8_t *)g_head, *image = g_io->base + CYBT_HEADER;
	uint8_t digest[32];

	g_open = false;
	g_io->feed();
	if (cybt_crc32(image, g_len) != btv2_rd_le32(h + 12) || !sp1_sha256(image, g_len, digest) ||
	    memcmp(h + 20, digest, sizeof(digest))) return SP1_HCD_DIGEST;
	g_io->feed();
	if (!cybt_preflight(image, g_len, NULL)) return SP1_HCD_IMAGE;
	return write(0U, g_head, sizeof(g_head));
}

sp1_hcd_err_t sp1_hcd_erase(void)
{
	if (!g_io) return SP1_HCD_FLASH;
	if (is_busy()) return SP1_HCD_BUSY;
	sp1_hcd_abort();
	return erase(SP1_HCD_HI - SP1_HCD_LO);
}

const uint8_t *sp1_hcd_store(size_t *n)
{
	if (!g_io || g_open || btv2_rd_le32(g_io->base) != CYBT_MAGIC) return NULL;
	const uint32_t len = btv2_rd_le32(g_io->base + 8);

	if (!len || len > SP1_HCD_MAX) return NULL;
	*n = CYBT_HEADER + (size_t)len;
	return g_io->base;
}

const char *sp1_hcd_error(sp1_hcd_err_t err)
{
	static const char *const text[] = {
		"ok", "busy, stop audio first", "bad argument", "out of order", "flash", "digest mismatch",
		"record not allowed",
	};

	return (unsigned)err < sizeof(text) / sizeof(*text) ? text[err] : "?";
}

#if defined(__ZEPHYR__)
#include <errno.h>
#include <zephyr/device.h>
#include <zephyr/drivers/flash.h>
#include <zephyr/storage/flash_map.h>
#include "safety.h"

#define STORE_NODE DT_NODELABEL(reserved_hi_partition)
BUILD_ASSERT(DT_REG_ADDR(STORE_NODE) == SP1_HCD_LO, "image store start");
BUILD_ASSERT(DT_REG_ADDR(STORE_NODE) + DT_REG_SIZE(STORE_NODE) == SP1_HCD_HI, "image store end");

static const struct device *const g_flash = PARTITION_DEVICE(reserved_hi_partition);

static int flash_page_erase(uint32_t addr)
{
	if (!sp1_hcd_range(addr, SP1_HCD_PAGE) || (addr & (SP1_HCD_PAGE - 1U))) return -EINVAL;
	return flash_erase(g_flash, (off_t)addr, SP1_HCD_PAGE);
}

static int flash_put(uint32_t addr, const void *src, size_t n)
{
	if (!sp1_hcd_range(addr, n)) return -EINVAL;
	return flash_write(g_flash, (off_t)addr, src, n);
}

int sp1_hcd_init(const sp1_hcd_io_t *io)
{
	static const sp1_hcd_io_t flash = {
		.erase = flash_page_erase,
		.write = flash_put,
		.base = (const uint8_t *)SP1_HCD_LO,
		.feed = sp1_safety_wdt_feed_all,
	};

	g_io = NULL;
	if (!io && !device_is_ready(g_flash)) return -ENODEV;
	g_io = io ? io : &flash;
	return 0;
}
#else
int sp1_hcd_init(const sp1_hcd_io_t *io)
{
	sp1_hcd_abort();
	g_busy = false;
	g_io = io;
	return io ? 0 : -1;
}
#endif
