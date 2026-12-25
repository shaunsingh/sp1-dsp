// nvs lives inside storage_partition (0xdd000..0xdefff, 8 kb)
#include "nvs.h"
#include "data/presets.h"

#include <errno.h>
#include <string.h>
#include <zephyr/drivers/flash.h>
#include <zephyr/kvss/nvs.h>
#include <zephyr/storage/flash_map.h>

#define NVS_ID_PREFS     1U
#define NVS_ID_BT_BOND   2U
#define NVS_ID_PHONE     3U
#define NVS_ID_HEADSET   5U
// 6 held a restart mark in older images
#define NVS_ID_DYSON_LTK 7U
#define NVS_ID_DYSON_ACC 8U
#define NVS_ID_EQ_LOCK   9U
// key range for tagged slot records
#define NVS_ID_SLOT_BASE 44U

#define STORAGE_NODE DT_NODELABEL(storage_partition)

BUILD_ASSERT(DT_REG_ADDR(STORAGE_NODE) == 0xDD000U,
	     "storage_partition must start at 0xDD000");
BUILD_ASSERT(DT_REG_SIZE(STORAGE_NODE) == 0x2000U,
	     "storage_partition must be 8 KB (0xDD000..0xDEFFF)");

static struct nvs_fs g_fs;
static bool g_ready;

int sp1_nvs_init(void)
{
	struct flash_pages_info info;
	const struct device *flash_dev = PARTITION_DEVICE(storage_partition);

	if (!device_is_ready(flash_dev)) {
		return -ENODEV;
	}
	g_fs.flash_device = flash_dev;
	g_fs.offset = PARTITION_OFFSET(storage_partition);

	int err = flash_get_page_info_by_offs(flash_dev, g_fs.offset, &info);

	if (err) {
		return err;
	}
	if (info.size != 4096) return -EINVAL;
	g_fs.sector_size = info.size;
	g_fs.sector_count = 2U; // 2 x 4 kb = 8 kb

	err = nvs_mount(&g_fs);
	g_ready = (err == 0);
	return err;
}

int sp1_nvs_load_slot(uint8_t slot_idx, sp1_peq_profile_t *out)
{
	if (!out || slot_idx >= 4U) {
		return -EINVAL;
	}
	if (g_ready) {
		ssize_t n = nvs_read(&g_fs, (uint16_t)(NVS_ID_SLOT_BASE + slot_idx),
				     out, sizeof(*out));
		if (n == (ssize_t)sizeof(*out)) {
			return 0;
		}
	}
	// fresh boot / unprogrammed slot: serve flat default (user presets live in sp.fnl)
	*out = g_sp1_default_presets[slot_idx];
	return 0;
}

int sp1_nvs_save_slot(uint8_t slot_idx, const sp1_peq_profile_t *prof)
{
	if (!g_ready || !prof || slot_idx >= 4U) {
		return -EINVAL;
	}
	ssize_t n = nvs_write(&g_fs, (uint16_t)(NVS_ID_SLOT_BASE + slot_idx),
			      prof, sizeof(*prof));

	return (n >= 0) ? 0 : (int)n;
}

int sp1_nvs_load_prefs(sp1_prefs_t *out)
{
	if (!out) {
		return -EINVAL;
	}
	ssize_t n = g_ready ? nvs_read(&g_fs, NVS_ID_PREFS, out, sizeof(*out)) : -ENODEV;
	sp1_prefs_sanitize(out, n > 0 ? (size_t)n : 0);
	return (n > 0) ? 0 : -ENOENT;
}

int sp1_nvs_save_prefs(const sp1_prefs_t *prefs)
{
	if (!g_ready || !prefs) {
		return -EINVAL;
	}
	ssize_t n = nvs_write(&g_fs, NVS_ID_PREFS, prefs, sizeof(*prefs));

	return (n >= 0) ? 0 : (int)n;
}

int sp1_nvs_load_bt_bond(cybt_bond_t *out)
{
	if (!g_ready || !out) {
		return -EINVAL;
	}
	ssize_t n = nvs_read(&g_fs, NVS_ID_BT_BOND, out, sizeof(*out));

	return (n == (ssize_t)sizeof(*out) && out->valid) ? 0 : -ENOENT;
}

int sp1_nvs_save_bt_bond(const cybt_bond_t *bond)
{
	if (!g_ready || !bond) {
		return -EINVAL;
	}
	ssize_t n = nvs_write(&g_fs, NVS_ID_BT_BOND, bond, sizeof(*bond));

	return (n >= 0) ? 0 : (int)n;
}

static uint16_t peer_id(uint8_t slot) { return slot == CYBT_PEER_HEADSET ? NVS_ID_HEADSET : NVS_ID_PHONE; }

int sp1_nvs_load_peer(uint8_t slot, uint8_t rec[CYBT_PEER_LEN])
{
	if (!g_ready) return -EINVAL;
	return nvs_read(&g_fs, peer_id(slot), rec, CYBT_PEER_LEN) == (ssize_t)CYBT_PEER_LEN ? 0 : -ENOENT;
}

int sp1_nvs_save_peer(uint8_t slot, const uint8_t rec[CYBT_PEER_LEN])
{
	if (!g_ready) return -EINVAL;
	const ssize_t n = nvs_write(&g_fs, peer_id(slot), rec, CYBT_PEER_LEN);

	return n >= 0 ? 0 : (int)n;
}

static int load_secret(uint16_t id, uint8_t out[SP1_DYSON_SECRET_LEN])
{
	if (!g_ready) return -EINVAL;
	return nvs_read(&g_fs, id, out, SP1_DYSON_SECRET_LEN) == (ssize_t)SP1_DYSON_SECRET_LEN ? 0 : -ENOENT;
}

static int save_secret(uint16_t id, const uint8_t secret[SP1_DYSON_SECRET_LEN])
{
	if (!g_ready) return -EINVAL;
	const ssize_t n = nvs_write(&g_fs, id, secret, SP1_DYSON_SECRET_LEN);

	return n >= 0 ? 0 : (int)n;
}

int sp1_nvs_load_dyson_ltk(uint8_t out[SP1_DYSON_SECRET_LEN]) { return load_secret(NVS_ID_DYSON_LTK, out); }
int sp1_nvs_save_dyson_ltk(const uint8_t ltk[SP1_DYSON_SECRET_LEN]) { return save_secret(NVS_ID_DYSON_LTK, ltk); }
int sp1_nvs_clear_dyson_ltk(void) { return g_ready ? nvs_delete(&g_fs, NVS_ID_DYSON_LTK) : -EINVAL; }
int sp1_nvs_load_dyson_account(uint8_t out[SP1_DYSON_SECRET_LEN]) { return load_secret(NVS_ID_DYSON_ACC, out); }
int sp1_nvs_save_dyson_account(const uint8_t account[SP1_DYSON_SECRET_LEN]) { return save_secret(NVS_ID_DYSON_ACC, account); }
int sp1_nvs_clear_dyson_account(void) { return g_ready ? nvs_delete(&g_fs, NVS_ID_DYSON_ACC) : -EINVAL; }

static int save_mark(uint16_t id, uint8_t mark)
{
	if (!g_ready) return -EINVAL;
	const ssize_t n = mark ? nvs_write(&g_fs, id, &mark, sizeof(mark)) : nvs_delete(&g_fs, id);

	return n >= 0 ? 0 : (int)n;
}

int sp1_nvs_save_eq_lock(bool on) { return save_mark(NVS_ID_EQ_LOCK, on); }

bool sp1_nvs_load_eq_lock(void)
{
	uint8_t on = 0U;

	return g_ready && nvs_read(&g_fs, NVS_ID_EQ_LOCK, &on, sizeof(on)) == (ssize_t)sizeof(on) && on == 1U;
}
