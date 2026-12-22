/*
 * SPDX-License-Identifier: MIT
 *
 * Persistent NVS settings strictly inside storage_partition (0xDD000..0xDEFFF, 8 KB).
 * Never touches eMMC or 0xFF000 bootloader magic page.
 */
#include "nvs_store.h"
#include "dyson_zone_presets.h"

#include <errno.h>
#include <string.h>
#include <zephyr/drivers/flash.h>
#include <zephyr/fs/nvs.h>
#include <zephyr/storage/flash_map.h>

#define NVS_ID_PREFS     1U
#define NVS_ID_BT_BOND   2U
#define NVS_ID_SLOT_BASE 10U

#define STORAGE_NODE DT_NODELABEL(storage_partition)

/* Compile-time guard enforcing non-negotiable flash invariant */
BUILD_ASSERT(DT_REG_ADDR(STORAGE_NODE) == 0xDD000U,
	     "NVS storage_partition MUST start at 0xDD000");
BUILD_ASSERT(DT_REG_SIZE(STORAGE_NODE) == 0x2000U,
	     "NVS storage_partition MUST be exactly 8 KB (0xDD000..0xDEFFF)");

static struct nvs_fs g_fs;
static bool g_ready;

int sp1_nvs_init(void)
{
	struct flash_pages_info info;
	const struct device *flash_dev = FIXED_PARTITION_DEVICE(storage_partition);

	if (!device_is_ready(flash_dev)) {
		return -ENODEV;
	}
	g_fs.flash_device = flash_dev;
	g_fs.offset = FIXED_PARTITION_OFFSET(storage_partition);

	int err = flash_get_page_info_by_offs(flash_dev, g_fs.offset, &info);

	if (err) {
		return err;
	}
	g_fs.sector_size = info.size;
	g_fs.sector_count = 2U; /* 2 x 4 KB = 8 KB */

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
	/* Fresh boot / unprogrammed slot: serve factory Dyson Zone preset */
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
	memset(out, 0, sizeof(*out));
	out->plug_cap_db = -20;
	out->vol_q8 = (int16_t)(-20 * 256);
	out->class_h_adaptive = true;
	out->loudness_ref_spl_db = 80.0f;

	if (!g_ready) {
		return -ENODEV;
	}
	ssize_t n = nvs_read(&g_fs, NVS_ID_PREFS, out, sizeof(*out));

	return (n == (ssize_t)sizeof(*out)) ? 0 : -ENOENT;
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
