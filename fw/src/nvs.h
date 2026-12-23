#ifndef SP1_NVS_STORE_H
#define SP1_NVS_STORE_H

#include <stdbool.h>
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
} sp1_prefs_t;

#define SP1_PREFS_VERSION 5

static inline void sp1_prefs_sanitize(sp1_prefs_t *p, size_t n)
{
	if (n == sizeof(*p) && p->version != SP1_PREFS_VERSION && p->atmos_target == 4U) {
		// v4 stored version=4 at offset 22 (atmos_target in v5) with 1 byte tail pad
		p->atmos_target = 0U;
		p->version = SP1_PREFS_VERSION;
	}
	if (n != 20 && (n != sizeof(*p) || p->version != SP1_PREFS_VERSION)) {
		*p = (sp1_prefs_t){ .class_h_adaptive = true, .plug_cap_db = -20,
			.vol_q8 = -20 * 256, .loudness_ref_spl_db = 80 };
	}
	if (n == 20) {
		p->faders_enabled = false;
		p->last_spatial_mode = p->last_loudness_mode = p->usb_mode = p->atmos_target = 0;
	}
	p->version = SP1_PREFS_VERSION;
	p->high_gain = p->high_gain == 1;
	p->class_h_adaptive = p->class_h_adaptive == 1;
	p->bypass = p->bypass == 1;
	p->faders_enabled = p->faders_enabled == 1;
	if (p->active_slot >= 4) p->active_slot = 0;
	if (p->usb_mode >= 4) p->usb_mode = 0;
	if (p->atmos_target >= 2) p->atmos_target = 0;
	if (p->output_mode > SP1_OUT_BT_TX) p->output_mode = SP1_OUT_AUTO;
	if (p->spatial_mode > 3) p->spatial_mode = 0;
	if (p->loudness_mode > 2) p->loudness_mode = 0;
	if (!p->last_spatial_mode || p->last_spatial_mode > 3) p->last_spatial_mode = 2;
	if (!p->last_loudness_mode || p->last_loudness_mode > 2) p->last_loudness_mode = 1;
	if (!(p->loudness_ref_spl_db >= 65 && p->loudness_ref_spl_db <= 95)) p->loudness_ref_spl_db = 80;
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

#endif // sp1_nvs_store_h
