/*
 * SPDX-License-Identifier: MIT
 *
 * SP-1 USB-C DAC + WalkPlay SchemeNo16 WebHID (graph.hangout.audio) Firmware
 */
#include "audio_path.h"
#include "board_io.h"
#include "cdc_cli.h"
#include "cs42l42.h"
#include "nvs_store.h"
#include "safety.h"
#include "sp1_cybt_hci.h"
#include "sp1_dsp_contract.h"
#include "tas2505.h"
#include "ui.h"
#include "usb_audio.h"
#include "walkplay_hid.h"

#include <math.h>
#include <zephyr/kernel.h>

static sp1_prefs_t g_prefs;
static bool g_muted;
static bool g_hp_inserted;

static void apply_volume(void)
{
	sp1_cs42l42_vol_split_t split;
	float target_db = (float)g_prefs.vol_q8 / 256.0f;

	sp1_cs42l42_split_volume(target_db, g_muted, !g_prefs.high_gain, &split);
	sp1_dsp_set_digital_trim(sp1_audio_dsp(), split.digital_trim_lin);
	sp1_audio_update_loudness_vol(target_db);
	(void)sp1_cs42l42_set_mixer_vol(split.mixer_vol_reg, split.mixer_vol_reg);
	(void)sp1_cs42l42_set_hp_mute(split.analog_mute);

	/* Route output according to Auto / Force HP / Force SPK / BT-TX (Dyson Zone) */
	bool use_bt  = (g_prefs.output_mode == SP1_OUT_BT_TX);
	bool use_spk = (g_prefs.output_mode == SP1_OUT_SPK) ||
		       (g_prefs.output_mode == SP1_OUT_AUTO && !g_hp_inserted);

	sp1_cybt_set_enabled(use_bt);
	if (use_bt) {
		int pct = (int)((target_db + 62.0f) * (100.0f / 62.0f));

		if (pct < 0) {
			pct = 0;
		} else if (pct > 100) {
			pct = 100;
		}
		(void)sp1_cybt_avrcp_set_vol_pct((uint8_t)pct);
		(void)sp1_cs42l42_set_hp_mute(true);
		(void)sp1_tas2505_set_mute(true);
	} else {
		(void)sp1_tas2505_set_mute(g_muted || !use_spk);
	}
}

static void set_vol_db(float db)
{
	if (db < -62.0f) {
		db = -62.0f;
	}
	if (db > 0.0f) {
		db = 0.0f;
	}
	g_prefs.vol_q8 = (int16_t)llroundf(db * 256.0f);
	apply_volume();
}

static void set_bypass(bool bypass)
{
	g_prefs.bypass = bypass;
	sp1_dsp_set_bypass(sp1_audio_dsp(), bypass);
}

static void select_slot(uint8_t slot)
{
	sp1_peq_profile_t prof;

	if (slot >= 4U) {
		return;
	}
	g_prefs.active_slot = slot;
	if (sp1_nvs_load_slot(slot, &prof) == 0) {
		wp_proto_state_t *wp = sp1_walkplay_hid_state();

		wp->live = prof;
		wp->staged = prof;
		wp->active_slot_idx = slot;
		wp->live.global_bypass = g_prefs.bypass;
		sp1_dsp_set_peq_profile(sp1_audio_dsp(), &wp->live);
	}
}

static void set_output_mode(uint8_t mode)
{
	g_prefs.output_mode = mode % 4U;
	apply_volume();
}

static float get_vol_db(void) { return (float)g_prefs.vol_q8 / 256.0f; }
static bool get_bypass(void) { return g_prefs.bypass; }
static uint8_t get_slot(void) { return g_prefs.active_slot; }
static uint8_t get_output(void) { return g_prefs.output_mode; }
static bool get_muted(void) { return g_muted; }

static void wp_apply_cb(void *ctx, const sp1_peq_profile_t *prof)
{
	ARG_UNUSED(ctx);
	sp1_dsp_set_peq_profile(sp1_audio_dsp(), prof);
}

static void wp_bypass_cb(void *ctx, bool bypass)
{
	ARG_UNUSED(ctx);
	set_bypass(bypass);
}

static void wp_commit_cb(void *ctx, uint8_t slot_idx, const sp1_peq_profile_t *prof)
{
	ARG_UNUSED(ctx);
	(void)sp1_nvs_save_slot(slot_idx, prof);
	(void)sp1_nvs_save_prefs(&g_prefs);
}

static void wp_slot_cb(void *ctx, uint8_t slot_idx)
{
	ARG_UNUSED(ctx);
	select_slot(slot_idx);
}

static void wp_gain_mode_cb(void *ctx, bool high_gain)
{
	ARG_UNUSED(ctx);
	g_prefs.high_gain = high_gain;
	(void)sp1_cs42l42_set_full_scale_minus6(!high_gain);
}

static void wp_work_mode_cb(void *ctx, uint8_t mode)
{
	ARG_UNUSED(ctx);
	g_prefs.class_h_adaptive = (mode == 0U);
	(void)sp1_cs42l42_set_class_h(g_prefs.class_h_adaptive);
}

static const wp_proto_ops_t g_wp_ops = {
	.on_apply_profile = wp_apply_cb,
	.on_set_bypass = wp_bypass_cb,
	.on_commit_nvs = wp_commit_cb,
	.on_select_slot = wp_slot_cb,
	.on_set_gain_mode = wp_gain_mode_cb,
	.on_set_work_mode = wp_work_mode_cb,
};

static void usb_vol_q8_cb(int16_t vol_q8)
{
	g_prefs.vol_q8 = vol_q8;
	apply_volume();
}

static void usb_mute_cb(bool mute)
{
	g_muted = mute;
	apply_volume();
}

static int16_t usb_get_vol_q8_cb(void) { return g_prefs.vol_q8; }
static bool usb_get_mute_cb(void) { return g_muted; }

static const sp1_usb_vol_ops_t g_usb_vol_ops = {
	.on_volume_q8 = usb_vol_q8_cb,
	.on_mute = usb_mute_cb,
	.get_volume_q8 = usb_get_vol_q8_cb,
	.get_mute = usb_get_mute_cb,
};

static void ui_toggle_bypass(void) { set_bypass(!g_prefs.bypass); }
static void ui_cycle_slot(void) { select_slot((uint8_t)((g_prefs.active_slot + 1U) % 4U)); }
static void ui_cycle_output(void) { set_output_mode((uint8_t)(g_prefs.output_mode + 1U)); }
static void ui_toggle_mute(void) { g_muted = !g_muted; apply_volume(); }
static void ui_bt_pair(void) { set_output_mode(SP1_OUT_BT_TX); (void)sp1_cybt_scan(); }
static void ui_cycle_spatial(void)
{
	uint8_t next = (uint8_t)((sp1_audio_get_spatial_mode() + 1U) % SP1_SPATIAL_MODE_COUNT);

	g_prefs.spatial_mode = next;
	sp1_audio_set_spatial_mode((sp1_spatial_mode_t)next);
	(void)sp1_nvs_save_prefs(&g_prefs);
}
static void ui_cycle_loudness(void)
{
	uint8_t next = (uint8_t)((sp1_audio_get_loudness_mode() + 1U) % 3U);

	g_prefs.loudness_mode = next;
	sp1_audio_set_loudness_mode((sp1_loudness_mode_t)next);
	(void)sp1_nvs_save_prefs(&g_prefs);
}
static void ui_vol_step(float delta_db) { set_vol_db(get_vol_db() + delta_db); }

static const sp1_ui_ops_t g_ui_ops = {
	.on_toggle_bypass = ui_toggle_bypass,
	.on_cycle_slot = ui_cycle_slot,
	.on_cycle_output = ui_cycle_output,
	.on_toggle_mute = ui_toggle_mute,
	.on_bt_pair = ui_bt_pair,
	.on_cycle_spatial = ui_cycle_spatial,
	.on_cycle_loudness = ui_cycle_loudness,
	.on_vol_step = ui_vol_step,
	.get_bypass = get_bypass,
	.get_slot = get_slot,
	.get_muted = get_muted,
	.get_vol_db = get_vol_db,
};

static const sp1_cli_ops_t g_cli_ops = {
	.set_vol_db = set_vol_db,
	.set_bypass = set_bypass,
	.select_slot = select_slot,
	.set_output = set_output_mode,
	.get_vol_db = get_vol_db,
	.get_bypass = get_bypass,
	.get_slot = get_slot,
	.get_output = get_output,
	.get_raw_adc = sp1_ui_get_raw_adc,
};

int main(void)
{
	sp1_safety_boot();
	(void)sp1_board_io_init();
	(void)sp1_nvs_init();
	(void)sp1_nvs_load_prefs(&g_prefs);

	(void)sp1_cs42l42_init();
	(void)sp1_tas2505_init();
	(void)sp1_cybt_init();
	{
		cybt_bond_t bond;

		if (sp1_nvs_load_bt_bond(&bond) == 0) {
			sp1_cybt_load_bond(&bond);
		}
	}
	(void)sp1_audio_init();
	sp1_audio_set_spatial_mode((sp1_spatial_mode_t)g_prefs.spatial_mode);
	sp1_audio_set_loudness_ref_spl(g_prefs.loudness_ref_spl_db);
	sp1_audio_set_loudness_mode((sp1_loudness_mode_t)g_prefs.loudness_mode);
	(void)sp1_walkplay_hid_init(&g_wp_ops, NULL);
	select_slot(g_prefs.active_slot);
	apply_volume();

	(void)sp1_ui_init(&g_ui_ops);
	(void)sp1_cdc_cli_init(&g_cli_ops);
	(void)sp1_usb_init(&g_usb_vol_ops);

	for (;;) {
		uint32_t now = k_uptime_get_32();
		bool plug_edge = false;

		sp1_safety_wdt_feed_all();
		g_hp_inserted = sp1_cs42l42_poll_plug_inserted(&plug_edge);
		if (plug_edge) {
			/* Plug-insertion safety cap: prevent ear-splitting blasts on sensitive IEMs */
			float cur_db = get_vol_db();

			if (cur_db > (float)g_prefs.plug_cap_db) {
				set_vol_db((float)g_prefs.plug_cap_db);
			}
		}

		sp1_ui_poll(now);
		sp1_cybt_poll();
		{
			cybt_bond_t dirty_bond;

			if (sp1_cybt_take_dirty_bond(&dirty_bond)) {
				(void)sp1_nvs_save_bt_bond(&dirty_bond);
			}
		}
		sp1_cdc_cli_poll();
		k_msleep(20);
	}
}
