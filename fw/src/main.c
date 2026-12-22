// sp-1 usb-c dac + walkplay schemeno16 webhid (graph.hangout.audio) firmware
#include "audio.h"
#include "cli.h"
#include "cs42l42.h"
#include "cybt.h"
#include "dsp.h"
#include "nvs.h"
#include "safety.h"
#include "tas2505.h"
#include "ui.h"
#include "usb.h"

#include <math.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/atomic.h>

static sp1_prefs_t g_prefs;
static bool g_muted;
static bool g_hp_inserted;

// usb/hid callbacks only set dirty flags; i2c and nvmc flash writes run in main()
static atomic_t g_dirty_vol;
static atomic_t g_dirty_bypass;
static atomic_t g_dirty_apply_prof;
static atomic_t g_dirty_gain;
static atomic_t g_dirty_class_h;
static atomic_t g_dirty_prefs;
static atomic_t g_dirty_slot_mask;
static atomic_t g_pending_slot_select = ATOMIC_INIT(-1);
static struct k_spinlock g_usb_lock;
static int16_t g_pending_vol_q8;
static bool g_pending_muted;
static bool g_pending_bypass;
static bool g_pending_high_gain;
static bool g_pending_class_h;
static sp1_peq_profile_t g_pending_prof;
static sp1_peq_profile_t g_pending_slots[4];

static void apply_volume(void)
{
	sp1_cs42l42_vol_split_t split;
	float target_db = (float)g_prefs.vol_q8 / 256.0f;
	float makeup_db = sp1_audio_update_loudness_vol(target_db);

	sp1_cs42l42_split_volume(target_db + makeup_db, g_muted, !g_prefs.high_gain, &split);
	sp1_audio_set_digital_trim(split.digital_trim_lin);
	if (split.hp_full_scale_minus6) {
		(void)sp1_cs42l42_set_full_scale_minus6(true);
	}
	(void)sp1_cs42l42_set_mixer_vol(split.mixer_vol_reg, split.mixer_vol_reg);
	if (!split.hp_full_scale_minus6) {
		(void)sp1_cs42l42_set_full_scale_minus6(false);
	}
	(void)sp1_tas2505_set_volume_db(target_db + makeup_db);

	// route output according to auto / force hp / force spk / bt-tx (dyson zone)
	bool use_bt  = (g_prefs.output_mode == SP1_OUT_BT_TX);
	bool use_hp  = !use_bt && ((g_prefs.output_mode == SP1_OUT_HP) ||
				   (g_prefs.output_mode == SP1_OUT_AUTO && g_hp_inserted));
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
		(void)sp1_cs42l42_set_hp_mute(split.analog_mute || !use_hp);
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
	wp_proto_state_t *wp = sp1_walkplay_hid_state();
	k_spinlock_key_t key = k_spin_lock(&g_usb_lock);

	g_prefs.bypass = bypass;
	wp->live.global_bypass = bypass;
	wp->staged.global_bypass = bypass;
	k_spin_unlock(&g_usb_lock, key);
	sp1_audio_set_bypass(bypass);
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
		sp1_peq_profile_t live_copy;
		k_spinlock_key_t key = k_spin_lock(&g_usb_lock);

		wp->live = prof;
		wp->staged = prof;
		wp->active_slot_idx = slot;
		wp->active_slot_id = slot ? (uint8_t)(slot + 1U) : WP_DEFAULT_SLOT_ID;
		wp->live.global_bypass = g_prefs.bypass;
		live_copy = wp->live;
		k_spin_unlock(&g_usb_lock, key);
		sp1_audio_set_peq_profile(&live_copy);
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
	k_spinlock_key_t key = k_spin_lock(&g_usb_lock);

	g_pending_prof = *prof;
	atomic_set(&g_dirty_apply_prof, 1);
	k_spin_unlock(&g_usb_lock, key);
}

static void wp_bypass_cb(void *ctx, bool bypass)
{
	ARG_UNUSED(ctx);
	k_spinlock_key_t key = k_spin_lock(&g_usb_lock);

	g_pending_bypass = bypass;
	atomic_set(&g_dirty_bypass, 1);
	k_spin_unlock(&g_usb_lock, key);
}

static void wp_commit_cb(void *ctx, uint8_t slot_idx, const sp1_peq_profile_t *prof)
{
	ARG_UNUSED(ctx);
	k_spinlock_key_t key = k_spin_lock(&g_usb_lock);

	if (slot_idx < 4U) {
		g_pending_slots[slot_idx] = *prof;
		atomic_or(&g_dirty_slot_mask, (atomic_val_t)(1U << slot_idx));
	}
	atomic_set(&g_dirty_prefs, 1);
	k_spin_unlock(&g_usb_lock, key);
}

static void wp_slot_cb(void *ctx, uint8_t slot_idx)
{
	ARG_UNUSED(ctx);
	if (slot_idx < 4U) {
		atomic_set(&g_pending_slot_select, (atomic_val_t)slot_idx);
	}
}

static void wp_gain_mode_cb(void *ctx, bool high_gain)
{
	ARG_UNUSED(ctx);
	k_spinlock_key_t key = k_spin_lock(&g_usb_lock);

	g_pending_high_gain = high_gain;
	atomic_set(&g_dirty_gain, 1);
	k_spin_unlock(&g_usb_lock, key);
}

static void wp_work_mode_cb(void *ctx, uint8_t mode)
{
	ARG_UNUSED(ctx);
	k_spinlock_key_t key = k_spin_lock(&g_usb_lock);

	g_pending_class_h = (mode == 0U);
	atomic_set(&g_dirty_class_h, 1);
	k_spin_unlock(&g_usb_lock, key);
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
	k_spinlock_key_t key = k_spin_lock(&g_usb_lock);

	g_pending_vol_q8 = vol_q8;
	atomic_or(&g_dirty_vol, 1);
	k_spin_unlock(&g_usb_lock, key);
}

static void usb_mute_cb(bool mute)
{
	k_spinlock_key_t key = k_spin_lock(&g_usb_lock);

	g_pending_muted = mute;
	atomic_or(&g_dirty_vol, 2);
	k_spin_unlock(&g_usb_lock, key);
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
	apply_volume();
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
	(void)sp1_cs42l42_set_class_h(g_prefs.class_h_adaptive);
	(void)sp1_walkplay_hid_init(&g_wp_ops, NULL);
	{
		wp_proto_state_t *wp = sp1_walkplay_hid_state();

		wp->high_gain = g_prefs.high_gain;
		wp->dac_work_mode = g_prefs.class_h_adaptive ? 0U : 1U;
	}
	select_slot(g_prefs.active_slot);
	apply_volume();

	(void)sp1_ui_init(&g_ui_ops);
	(void)sp1_cdc_cli_init(&g_cli_ops);
	(void)sp1_usb_init(&g_usb_vol_ops);

	for (;;) {
		uint32_t now = k_uptime_get_32();
		bool plug_edge = false;

		sp1_safety_wdt_feed_all();

		if (atomic_get(&g_dirty_slot_mask) != 0) {
			sp1_peq_profile_t slot_prof;
			for (uint8_t s = 0U; s < 4U; s++) {
				k_spinlock_key_t key = k_spin_lock(&g_usb_lock);
				bool dirty = (atomic_get(&g_dirty_slot_mask) & (atomic_val_t)(1U << s)) != 0;

				if (dirty) {
					slot_prof = g_pending_slots[s];
					atomic_and(&g_dirty_slot_mask, ~(atomic_val_t)(1U << s));
				}
				k_spin_unlock(&g_usb_lock, key);
				if (dirty) {
					(void)sp1_nvs_save_slot(s, &slot_prof);
				}
			}
		}
		if (atomic_get(&g_dirty_apply_prof) != 0) {
			sp1_peq_profile_t prof;
			k_spinlock_key_t key = k_spin_lock(&g_usb_lock);

			prof = g_pending_prof;
			atomic_set(&g_dirty_apply_prof, 0);
			k_spin_unlock(&g_usb_lock, key);
			sp1_audio_set_peq_profile(&prof);
		}
		if (atomic_get(&g_dirty_bypass) != 0) {
			bool bypass;
			k_spinlock_key_t key = k_spin_lock(&g_usb_lock);

			bypass = g_pending_bypass;
			atomic_set(&g_dirty_bypass, 0);
			k_spin_unlock(&g_usb_lock, key);
			set_bypass(bypass);
		}
		atomic_val_t pend_slot = atomic_set(&g_pending_slot_select, -1);

		if (pend_slot >= 0 && pend_slot < 4) {
			select_slot((uint8_t)pend_slot);
		}
		if (atomic_get(&g_dirty_gain) != 0) {
			bool high_gain;
			k_spinlock_key_t key = k_spin_lock(&g_usb_lock);

			high_gain = g_pending_high_gain;
			atomic_set(&g_dirty_gain, 0);
			k_spin_unlock(&g_usb_lock, key);
			g_prefs.high_gain = high_gain;
			apply_volume();
		}
		if (atomic_get(&g_dirty_class_h) != 0) {
			bool class_h;
			k_spinlock_key_t key = k_spin_lock(&g_usb_lock);

			class_h = g_pending_class_h;
			atomic_set(&g_dirty_class_h, 0);
			k_spin_unlock(&g_usb_lock, key);
			g_prefs.class_h_adaptive = class_h;
			(void)sp1_cs42l42_set_class_h(g_prefs.class_h_adaptive);
		}
		if (atomic_get(&g_dirty_vol) != 0) {
			k_spinlock_key_t key = k_spin_lock(&g_usb_lock);
			atomic_val_t kind = atomic_set(&g_dirty_vol, 0);

			if ((kind & 1) != 0) {
				g_prefs.vol_q8 = g_pending_vol_q8;
			}
			if ((kind & 2) != 0) {
				g_muted = g_pending_muted;
			}
			k_spin_unlock(&g_usb_lock, key);
			apply_volume();
		}
		if (atomic_cas(&g_dirty_prefs, 1, 0)) {
			(void)sp1_nvs_save_prefs(&g_prefs);
		}

		bool prev_hp = g_hp_inserted;

		g_hp_inserted = sp1_cs42l42_poll_plug_inserted(&plug_edge);
		if (g_hp_inserted != prev_hp) {
			if (g_hp_inserted) {
				// plug-insertion safety cap: prevent ear-splitting blasts on sensitive iems
				float cur_db = get_vol_db();

				if (cur_db > (float)g_prefs.plug_cap_db) {
					g_prefs.vol_q8 = (int16_t)llroundf((float)g_prefs.plug_cap_db * 256.0f);
				}
			}
			apply_volume();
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
