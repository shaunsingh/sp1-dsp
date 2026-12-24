#ifndef SP1_NVS_STORE_H
#define SP1_NVS_STORE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "wiced.h"
#include "dsp.h"

typedef enum {
	SP1_OUT_AUTO = 0,
	SP1_OUT_HP,
	SP1_OUT_SPK,
	SP1_OUT_BT_TX,
} sp1_output_mode_t;

typedef struct {
	uint8_t active_slot;
	uint8_t bypass;
	uint8_t high_gain;
	uint8_t class_h_adaptive;
	uint8_t output_mode;
	uint8_t spatial_mode;    // sp1_spatial_off default
	uint8_t loudness_mode;   // sp1_loudness_off default
	float loudness_ref_spl_db; // default 80.0f
	int8_t plug_cap_db;      // default -20 db safety cap
	int16_t vol_q8;          // default -20 * 256
	uint16_t ladder_cal_ofs;
	uint8_t faders_enabled;     // keep appended for old nvs records
	uint8_t last_spatial_mode;
	uint8_t last_loudness_mode;
	uint8_t usb_mode, atmos_target, version;
	// v6, indexed by output mode - 1 (hp, spk, bt)
	uint8_t route_slot[3], route_bypass[3];
	uint8_t adaptive;        // was padding, zero in every earlier v6 record
	float route_ref_spl_db[3];
} sp1_prefs_t;

_Static_assert(sizeof(sp1_prefs_t) == 44U && offsetof(sp1_prefs_t, adaptive) == 30U, "v6 record layout");

#define SP1_PREFS_VERSION 6
#define SP1_PREFS_V5_SIZE 24U

static inline void sp1_prefs_sanitize(sp1_prefs_t *p, size_t n)
{
	if (n == SP1_PREFS_V5_SIZE && p->version != 5U && p->atmos_target == 4U) {
		// v4 stored version=4 at offset 22 (atmos_target in v5) with 1 byte tail pad
		p->atmos_target = 0U;
		p->version = 5U;
	}
	const bool v5 = n == SP1_PREFS_V5_SIZE && p->version == 5U;
	if (n != 20 && !v5 && (n != sizeof(*p) || p->version != SP1_PREFS_VERSION)) {
		*p = (sp1_prefs_t){ .class_h_adaptive = true, .plug_cap_db = -20,
			.vol_q8 = -20 * 256, .loudness_ref_spl_db = 80, .bypass = true,
			.route_bypass = { true, true, false }, .route_ref_spl_db = { 80, 80, 80 } };
	}
	if (n == 20) {
		p->faders_enabled = false;
		p->last_spatial_mode = p->last_loudness_mode = p->usb_mode = p->atmos_target = 0;
	}
	if (n == 20 || v5) {
		p->adaptive = 0;
		// the dyson zone eq moves to bt, wired outputs start flat, slots and the reference carry over
		for (unsigned r = 0; r < 3U; ++r) {
			p->route_slot[r] = p->active_slot;
			p->route_bypass[r] = r == SP1_OUT_BT_TX - 1U ? p->bypass : true;
			p->route_ref_spl_db[r] = p->loudness_ref_spl_db;
		}
	}
	p->version = SP1_PREFS_VERSION;
	for (unsigned r = 0; r < 3U; ++r) {
		if (p->route_slot[r] >= 4) p->route_slot[r] = 0;
		p->route_bypass[r] = p->route_bypass[r] == 1;
		if (!(p->route_ref_spl_db[r] >= 65 && p->route_ref_spl_db[r] <= 120)) p->route_ref_spl_db[r] = 80;
	}
	p->high_gain = p->high_gain == 1;
	p->class_h_adaptive = p->class_h_adaptive == 1;
	p->bypass = p->bypass == 1;
	p->adaptive = p->adaptive == 1;
	p->faders_enabled = p->faders_enabled == 1;
	if (p->active_slot >= 4) p->active_slot = 0;
	if (p->usb_mode >= 4) p->usb_mode = 0;
	if (p->atmos_target >= 2) p->atmos_target = 0;
	if (p->output_mode > SP1_OUT_BT_TX) p->output_mode = SP1_OUT_AUTO;
	if (p->spatial_mode > 3) p->spatial_mode = 0;
	if (p->loudness_mode > 2) p->loudness_mode = 0;
	if (!p->last_spatial_mode || p->last_spatial_mode > 3) p->last_spatial_mode = 2;
	if (!p->last_loudness_mode || p->last_loudness_mode > 2) p->last_loudness_mode = 1;
	if (!(p->loudness_ref_spl_db >= 65 && p->loudness_ref_spl_db <= 120)) p->loudness_ref_spl_db = 80;
	if (p->vol_q8 < -62 * 256 || p->vol_q8 > 0) p->vol_q8 = -20 * 256;
	if (p->plug_cap_db < -62 || p->plug_cap_db > 0) p->plug_cap_db = -20;
}

int sp1_nvs_init(void);
int sp1_nvs_load_slot(uint8_t slot_idx, sp1_peq_profile_t *out);
int sp1_nvs_save_slot(uint8_t slot_idx, const sp1_peq_profile_t *prof);
int sp1_nvs_load_prefs(sp1_prefs_t *out);
int sp1_nvs_save_prefs(const sp1_prefs_t *prefs);
int sp1_nvs_load_bt_bond(cybt_bond_t *out);
int sp1_nvs_save_bt_bond(const cybt_bond_t *bond);
// v2 controller bonds, headset 0 and phone 1
int sp1_nvs_load_peer(uint8_t slot, uint8_t rec[CYBT_PEER_LEN]);
int sp1_nvs_save_peer(uint8_t slot, const uint8_t rec[CYBT_PEER_LEN]);

#endif // sp1_nvs_store_h
