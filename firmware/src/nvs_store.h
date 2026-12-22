/* SPDX-License-Identifier: MIT */
#ifndef SP1_NVS_STORE_H
#define SP1_NVS_STORE_H

#include <stdbool.h>
#include <stdint.h>

#include "sp1_cybt_hci.h"
#include "sp1_dsp_contract.h"

typedef enum {
	SP1_OUT_AUTO = 0,
	SP1_OUT_HP,
	SP1_OUT_SPK,
	SP1_OUT_BT_TX,
} sp1_output_mode_t;

typedef struct {
	uint8_t active_slot;
	bool bypass;
	bool high_gain;
	bool class_h_adaptive;
	uint8_t output_mode;
	uint8_t spatial_mode;    /* SP1_SPATIAL_OFF default */
	uint8_t loudness_mode;   /* SP1_LOUDNESS_OFF default */
	float loudness_ref_spl_db; /* default 80.0f */
	int8_t plug_cap_db;      /* default -20 dB safety cap */
	int16_t vol_q8;          /* default -20 * 256 */
	uint16_t ladder_cal_ofs;
} sp1_prefs_t;

int sp1_nvs_init(void);
int sp1_nvs_load_slot(uint8_t slot_idx, sp1_peq_profile_t *out);
int sp1_nvs_save_slot(uint8_t slot_idx, const sp1_peq_profile_t *prof);
int sp1_nvs_load_prefs(sp1_prefs_t *out);
int sp1_nvs_save_prefs(const sp1_prefs_t *prefs);
int sp1_nvs_load_bt_bond(cybt_bond_t *out);
int sp1_nvs_save_bt_bond(const cybt_bond_t *bond);

#endif /* SP1_NVS_STORE_H */
