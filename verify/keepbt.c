// the real store on a fake flash
#include <assert.h>
#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <sys/types.h>

#define DT_NODELABEL(x) 0
#define DT_REG_ADDR(n) 0xDD000U
#define DT_REG_SIZE(n) 0x2000U
#define BUILD_ASSERT(x, text) _Static_assert(x, text)
#define PARTITION_DEVICE(x) (&g_dev)
#define PARTITION_OFFSET(x) 0

struct device { int unused; };
struct flash_pages_info { unsigned size; };
struct nvs_fs { const struct device *flash_device; long offset; unsigned sector_size, sector_count; };

static const struct device g_dev;
static struct { uint8_t data[512]; size_t n; } store[64];
static bool stuck;
static unsigned writes, fail_at; // the write that fails, counted from one

static bool device_is_ready(const struct device *d) { return d == &g_dev; }
static int flash_get_page_info_by_offs(const struct device *d, long at, struct flash_pages_info *info)
{
	(void)d; (void)at;
	info->size = 4096U;
	return 0;
}
static int nvs_mount(struct nvs_fs *fs) { return fs->sector_count == 2U ? 0 : -EINVAL; }
static ssize_t nvs_write(struct nvs_fs *fs, uint16_t id, const void *p, size_t n)
{
	(void)fs;
	assert(id < 64U && n <= sizeof(store[0].data));
	++writes;
	if (writes == fail_at) return -ENOSPC;
	memcpy(store[id].data, p, n);
	store[id].n = n;
	return (ssize_t)n;
}
static ssize_t nvs_read(struct nvs_fs *fs, uint16_t id, void *p, size_t n)
{
	(void)fs;
	if (!store[id].n) return -ENOENT;
	memcpy(p, store[id].data, store[id].n < n ? store[id].n : n);
	return (ssize_t)store[id].n;
}
static int nvs_delete(struct nvs_fs *fs, uint16_t id)
{
	(void)fs;
	// like the real one: a key that is not there costs nothing, any other gets an empty record
	if (!store[id].n) return 0;
	++writes;
	if (stuck) return -EIO;
	store[id].n = 0U;
	return 0;
}

#include "../fw/src/nvs.c"

// made up for this test, each one in its own record and none in the prefs
static void test_secrets(void)
{
	static const struct {
		uint16_t id;
		int (*load)(uint8_t *), (*save)(const uint8_t *), (*clear)(void);
	} kinds[] = {
		{ NVS_ID_DYSON_LTK, sp1_nvs_load_dyson_ltk, sp1_nvs_save_dyson_ltk, sp1_nvs_clear_dyson_ltk },
		{ NVS_ID_DYSON_ACC, sp1_nvs_load_dyson_account, sp1_nvs_save_dyson_account, sp1_nvs_clear_dyson_account },
	};
	uint8_t in[2][SP1_DYSON_SECRET_LEN], out[SP1_DYSON_SECRET_LEN];

	for (unsigned i = 0U; i < 2U; ++i) {
		for (unsigned j = 0U; j < sizeof(out); ++j) in[i][j] = (uint8_t)(0x31U + 16U * i + j);
		assert(kinds[i].load(out) == -ENOENT && kinds[i].clear() == 0);
		assert(kinds[i].save(in[i]) == 0 && store[kinds[i].id].n == sizeof(out));
	}
	for (unsigned i = 0U; i < 2U; ++i) assert(kinds[i].load(out) == 0 && !memcmp(out, in[i], sizeof(out)));
	// one of another length counts as none
	store[NVS_ID_DYSON_LTK].n = 15U;
	assert(sp1_nvs_load_dyson_ltk(out) == -ENOENT && sp1_nvs_save_dyson_ltk(in[0]) == 0);
	// clearing one leaves the other, a failed write says so
	assert(sp1_nvs_clear_dyson_ltk() == 0 && sp1_nvs_load_dyson_ltk(out) == -ENOENT && !sp1_nvs_load_dyson_account(out));
	fail_at = writes + 1U;
	assert(sp1_nvs_save_dyson_ltk(in[0]) == -ENOSPC && sp1_nvs_load_dyson_ltk(out) == -ENOENT);
	fail_at = 0U;
	assert(sp1_nvs_clear_dyson_account() == 0 && sp1_nvs_load_dyson_account(out) == -ENOENT);
}

// off until stored, in a record of its own
static void test_eq_lock(void)
{
	assert(!sp1_nvs_load_eq_lock() && sp1_nvs_save_eq_lock(true) == 0);
	assert(store[NVS_ID_EQ_LOCK].n == 1U && sp1_nvs_load_eq_lock() && sp1_nvs_load_eq_lock());
	store[NVS_ID_EQ_LOCK].data[0] = 0xA5U;
	assert(!sp1_nvs_load_eq_lock());
	assert(sp1_nvs_save_eq_lock(false) == 0 && !store[NVS_ID_EQ_LOCK].n && !sp1_nvs_load_eq_lock());
	fail_at = writes + 1U;
	assert(sp1_nvs_save_eq_lock(true) == -ENOSPC && !sp1_nvs_load_eq_lock());
	fail_at = 0U;
}

int main(void)
{
	sp1_prefs_t prefs = { .output_mode = SP1_OUT_BT_TX, .version = SP1_PREFS_VERSION }, back;

	// without a store nothing is kept
	uint8_t secret[SP1_DYSON_SECRET_LEN] = {0};

	assert(sp1_nvs_save_prefs(&prefs) < 0 && sp1_nvs_load_prefs(&back) == -ENOENT && back.usb_mode == 0U && back.surround == SP1_SURROUND_DEFAULT);
	assert(sp1_nvs_save_eq_lock(true) < 0 && !sp1_nvs_load_eq_lock());
	assert(sp1_nvs_load_dyson_ltk(secret) < 0 && sp1_nvs_save_dyson_ltk(secret) < 0 && sp1_nvs_clear_dyson_ltk() < 0);
	assert(sp1_nvs_init() == 0 && !writes);
	assert(sp1_nvs_save_prefs(&prefs) == 0);

	// a slot, its distances and the visualizer share a record with the mode, one that fails leaves the old one
	prefs.usb_mode = 2U;
	prefs.surround = SP1_SURROUND_CUSTOM;
	prefs.custom_dist = 0x1BU;
	prefs.visualizer_off = 1U;
	fail_at = writes + 1U;
	assert(sp1_nvs_save_prefs(&prefs) == -ENOSPC && sp1_nvs_load_prefs(&back) == 0 && back.usb_mode == 0U);
	fail_at = 0U;
	assert(sp1_nvs_save_prefs(&prefs) == 0 && sp1_nvs_load_prefs(&back) == 0 && store[NVS_ID_PREFS].n == 44U);
	assert(back.usb_mode == 2U && back.surround == SP1_SURROUND_CUSTOM && back.custom_dist == 0x1BU && back.visualizer_off);

	assert(sizeof(sp1_prefs_t) == 44U && sp1_nvs_load_prefs(&back) == 0 && back.output_mode == SP1_OUT_BT_TX);
	test_secrets();
	test_eq_lock();
	assert(sp1_nvs_load_prefs(&back) == 0 && back.output_mode == SP1_OUT_BT_TX);
	puts("SETTINGS STORE TESTS: PASS");
	return 0;
}
