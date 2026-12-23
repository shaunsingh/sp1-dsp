#include "peq.h"
#include "audio.h"
#include "avrcp.h"
#include "btn.h"
#include "cli.h"
#include "cs42l42.h"
#include "cybt.h"
#include "dsp.h"
#include "nvs.h"
#include "route.h"
#include "safety.h"
#include "tas2505.h"
#include "ui.h"
#include "usb.h"

#include <errno.h>
#include <math.h>
#include <stdio.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/sys/reboot.h>

#include "zone.h"

static sp1_prefs_t g_prefs;
static sp1_peq_profile_t g_slots[4];
static bool g_muted;
static bool g_hp_inserted;
static uint8_t g_hp_det_polls;
static bool g_hp_det_valid;
static uint8_t g_dyson_anc = DYSON_ANC_NOISE_CANCELLING;
static uint8_t g_dyson_eq = DYSON_EQ_ENHANCED;
static uint8_t g_dyson_fan = DYSON_FAN_OFF;
static bool g_dyson_visor_present;

// callbacks only enqueue; i2c and flash run in main
#define SP1_WP_CMD_Q_LEN 16U
#define SP1_WP_CMD_SELECT 1U
#define SP1_WP_CMD_COMMIT 2U

typedef struct {
	uint8_t kind;
	uint8_t slot;
} wp_cmd_t;

static atomic_t g_dirty_vol;
static atomic_t g_dirty_bypass;
static atomic_t g_dirty_apply_prof;
static atomic_t g_dirty_gain;
static atomic_t g_dirty_class_h;
static atomic_t g_dirty_prefs;
static bool g_reboot_pending;
static struct k_spinlock g_usb_lock;
static int16_t g_pending_vol_q8;
static bool g_pending_muted;
static bool g_pending_bypass;
static bool g_pending_high_gain;
static bool g_pending_class_h;
static sp1_peq_profile_t g_pending_prof;
static wp_cmd_t g_wp_cmd_q[SP1_WP_CMD_Q_LEN];
static uint8_t g_wp_cmd_rd;
static uint8_t g_wp_cmd_wr;
static uint8_t g_bt_last_pct = 0xFFU;

static bool bt_output(void) { return g_prefs.output_mode == SP1_OUT_BT_TX; }
static cybt_state_t bt_state(void) { return sp1_cybt_ctx()->state; }

static void apply_volume_ex(bool sync_bt)
{
	sp1_cs42l42_vol_split_t split;
	float target_db = (float)g_prefs.vol_q8 / 256.0f;

	sp1_output_mode_t route = sp1_route(g_prefs.output_mode, bt_state(), g_hp_inserted);
	bool use_bt = route == SP1_OUT_BT_TX;
	bool use_hp = route == SP1_OUT_HP && g_hp_inserted;
	bool use_spk = route == SP1_OUT_SPK;
	bool wait_for_jack = !g_hp_det_valid && !use_bt &&
		(g_prefs.output_mode == SP1_OUT_AUTO || bt_output());

	float makeup_db = sp1_audio_update_loudness_vol(target_db);
	float net_db = fminf(0.0f, target_db + makeup_db);
	float hw_db = net_db + fmaxf(0.0f, sp1_audio_reserve_db());

	// mute inactive output before changing active gain
	sp1_cybt_set_auto_stream(bt_output());
	if (!use_hp || wait_for_jack) {
		(void)sp1_cs42l42_set_hp_mute(true);
	}
	if (!use_spk || wait_for_jack) {
		(void)sp1_tas2505_set_mute(true);
	}

	if (use_bt) {
		uint8_t pct = g_muted ? 0U : sp1_bt_pct(hw_db);
		if (sync_bt && pct != g_bt_last_pct && sp1_cybt_avrcp_set_vol_pct(pct) == 0) {
			g_bt_last_pct = pct;
		}
		float trim_db = sp1_bt_effective_trim_db(hw_db, sp1_cybt_abs_vol_confirmed(),
							 sp1_cybt_vol_pending(), g_bt_last_pct,
							 sp1_audio_reserve_db());
		sp1_audio_set_digital_trim(g_muted ? 0.0f : powf(10.0f, trim_db * 0.05f));
		return;
	}
	g_bt_last_pct = 0xFFU;

	float extra_db = fmaxf(0.0f, hw_db);
	float extra_lin = (extra_db > 0.0f) ? powf(10.0f, extra_db * 0.05f) : 1.0f;
	hw_db = fminf(hw_db, 0.0f);
	if (wait_for_jack) {
		sp1_audio_set_digital_trim(0.0f);
		return;
	}

	if (use_spk) {
		// split spk gain to 0.5 db hw steps
		float tas_db = ceilf(hw_db * 2.0f) * 0.5f;
		if (tas_db > 0.0f) {
			tas_db = 0.0f;
		} else if (tas_db < -63.5f) {
			tas_db = -63.5f;
		}
		float fine_db = hw_db - tas_db;
		if (fine_db > 0.0f) {
			fine_db = 0.0f;
		}
		float trim_lin = g_muted ? 0.0f : powf(10.0f, (fine_db + extra_db) * 0.05f);
		sp1_audio_set_digital_trim(trim_lin);
		int err = sp1_tas2505_set_volume_db(tas_db);
		(void)sp1_tas2505_set_mute(err || g_muted);
		return;
	}

	sp1_cs42l42_split_volume(hw_db, g_muted, !g_prefs.high_gain, &split);
	float trim_lin = g_muted ? 0.0f : (split.digital_trim_lin * extra_lin);
	sp1_audio_set_digital_trim(trim_lin);
	int err = sp1_cs42l42_set_full_scale_minus6(split.hp_full_scale_minus6);
	if (!err) err = sp1_cs42l42_set_mixer_vol(split.mixer_vol_reg, split.mixer_vol_reg);
	(void)sp1_cs42l42_set_hp_mute(err || split.analog_mute || !use_hp);
}

static void apply_volume(void)
{
	apply_volume_ex(true);
}

static void set_vol_db(float db)
{
	if (!isfinite(db)) return;
	if (db < -62.0f) {
		db = -62.0f;
	}
	if (db > 0.0f) {
		db = 0.0f;
	}
	if (db > -62.0f) g_muted = false;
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
	apply_volume();
	// lock dyson onboard eq to enhanced whenever sp-1 peq is active
	if (!bypass) {
		g_dyson_eq = DYSON_EQ_ENHANCED;
		sp1_cdc_cli_emit("DYSON CMD eq=0\r\n");
	}
}

static void select_slot(uint8_t slot)
{
	if (slot >= 4U) {
		return;
	}
	wp_proto_state_t *wp = sp1_walkplay_hid_state();
	sp1_peq_profile_t live_copy;
	k_spinlock_key_t key = k_spin_lock(&g_usb_lock);

	g_prefs.active_slot = slot;
	wp->live = g_slots[slot];
	wp->staged = g_slots[slot];
	wp->active_slot_idx = slot;
	wp->active_slot_id = slot ? (uint8_t)(slot + 1U) : WP_DEFAULT_SLOT_ID;
	wp->live.global_bypass = g_prefs.bypass;
	live_copy = wp->live;
	k_spin_unlock(&g_usb_lock, key);
	sp1_audio_set_peq_profile(&live_copy);
	apply_volume();
}

static void set_output_mode(uint8_t mode)
{
	g_prefs.output_mode = mode % 4U;
	sp1_cybt_set_enabled(g_prefs.output_mode == SP1_OUT_BT_TX);
	apply_volume();
}

static float get_vol_db(void) { return (float)g_prefs.vol_q8 / 256.0f; }
static bool get_bypass(void) { return g_prefs.bypass; }
static uint8_t get_slot(void) { return g_prefs.active_slot; }
static uint8_t get_output(void) { return g_prefs.output_mode; }
static uint8_t get_spatial_level(void)
{
	if (sp1_audio_channels() > 2U) {
		return sp1_audio_get_atmos_mode() == SP1_ATMOS_OFF ? 0U : 2U;
	}
	sp1_spatial_mode_t m = sp1_audio_get_spatial_mode();

	if (m == SP1_SPATIAL_OFF) return 0U;
	if (m == SP1_SPATIAL_DOLBY) return 2U;
	return 1U;
}
static bool get_loudness_on(void) { return sp1_audio_get_loudness_mode() != SP1_LOUDNESS_OFF; }
static bool get_faders_enabled(void) { return g_prefs.faders_enabled; }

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

static void wp_cmd_push_locked(uint8_t kind, uint8_t slot)
{
	uint8_t next = (uint8_t)((g_wp_cmd_wr + 1U) % SP1_WP_CMD_Q_LEN);
	if (next == g_wp_cmd_rd) {
		g_wp_cmd_rd = (uint8_t)((g_wp_cmd_rd + 1U) % SP1_WP_CMD_Q_LEN);
	}
	g_wp_cmd_q[g_wp_cmd_wr] = (wp_cmd_t){ .kind = kind, .slot = slot };
	g_wp_cmd_wr = next;
}

static void wp_commit_cb(void *ctx, uint8_t slot_idx, const sp1_peq_profile_t *prof)
{
	ARG_UNUSED(ctx);
	k_spinlock_key_t key = k_spin_lock(&g_usb_lock);

	if (slot_idx < 4U) {
		// update ram cache now, commit to nvs in order
		g_slots[slot_idx] = *prof;
		wp_cmd_push_locked(SP1_WP_CMD_COMMIT, slot_idx);
	}
	atomic_set(&g_dirty_prefs, 1);
	k_spin_unlock(&g_usb_lock, key);
}

static void wp_slot_cb(void *ctx, uint8_t slot_idx)
{
	ARG_UNUSED(ctx);
	if (slot_idx >= 4U) {
		return;
	}
	wp_proto_state_t *wp = sp1_walkplay_hid_state();
	k_spinlock_key_t key = k_spin_lock(&g_usb_lock);

	// swap ram cache immediately so follow-on pull/temp writes see new slot
	wp->live = g_slots[slot_idx];
	wp->staged = g_slots[slot_idx];
	wp->live.global_bypass = g_prefs.bypass;
	wp->active_slot_idx = slot_idx;
	wp->active_slot_id = slot_idx ? (uint8_t)(slot_idx + 1U) : WP_DEFAULT_SLOT_ID;
	g_pending_prof = wp->live;
	wp_cmd_push_locked(SP1_WP_CMD_SELECT, slot_idx);
	atomic_set(&g_dirty_apply_prof, 1);
	atomic_set(&g_dirty_prefs, 1);
	k_spin_unlock(&g_usb_lock, key);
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

static int16_t usb_get_vol_q8_cb(void)
{
	k_spinlock_key_t key = k_spin_lock(&g_usb_lock);
	int16_t v = ((atomic_get(&g_dirty_vol) & 1) != 0) ? g_pending_vol_q8 : g_prefs.vol_q8;

	k_spin_unlock(&g_usb_lock, key);
	return v;
}

static bool usb_get_mute_cb(void)
{
	k_spinlock_key_t key = k_spin_lock(&g_usb_lock);
	bool m = ((atomic_get(&g_dirty_vol) & 2) != 0) ? g_pending_muted : g_muted;

	k_spin_unlock(&g_usb_lock, key);
	return m;
}

static const sp1_usb_vol_ops_t g_usb_vol_ops = {
	.on_volume_q8 = usb_vol_q8_cb,
	.on_mute = usb_mute_cb,
	.get_volume_q8 = usb_get_vol_q8_cb,
	.get_mute = usb_get_mute_cb,
};

static float g_fader_val[4] = { 0.5f, 0.0f, 0.0f, 0.0f };

static void apply_fader_dsp(void)
{
	if (!g_prefs.faders_enabled) {
		sp1_audio_set_spatial_strength(1.0f);
		sp1_audio_set_tone_db(0U, 0.0f);
		sp1_audio_set_tone_db(1U, 0.0f);
		sp1_audio_set_tone_db(2U, 0.0f);
	} else {
		sp1_audio_set_spatial_strength(sp1_spatial_fader_gain(g_fader_val[0]));
		for (uint8_t i = 0; i < 3; ++i)
			sp1_audio_set_tone_db(i, sp1_tone_gain(i, g_fader_val[i + 1U]));
	}
	apply_volume();
}

static void graceful_codec_mute(void)
{
	(void)sp1_usb_cc_hold(0x7fU, false);
	(void)sp1_cs42l42_soft_ramp_mute();
	(void)sp1_tas2505_set_mute(true);
	k_msleep(20);
	if (atomic_cas(&g_dirty_prefs, 1, 0)) {
		(void)sp1_nvs_save_prefs(&g_prefs);
	}
}

static void ui_media_play(void)
{
	if (bt_output() && !sp1_usb_cc_ready()) {
		(void)sp1_cybt_avrcp_toggle();
	} else {
		(void)sp1_usb_cc_tap(0x01U);
	}
}

static void ui_media_next(void)
{
	if (bt_output() && !sp1_usb_cc_ready()) {
		(void)sp1_cybt_avrcp_next();
	} else {
		(void)sp1_usb_cc_tap(0x02U);
	}
}

static void ui_media_prev(void)
{
	if (bt_output() && !sp1_usb_cc_ready()) {
		(void)sp1_cybt_avrcp_prev();
	} else {
		(void)sp1_usb_cc_tap(0x04U);
	}
}

static void cybt_tg_media_cb(uint16_t opcode)
{
	switch (opcode) {
	case CYBT_EVT_AVRC_TG_PLAY:
	case CYBT_EVT_AVRC_TG_PAUSE:
	case CYBT_EVT_AVRC_TG_STOP:
		(void)sp1_usb_cc_tap(0x01U);
		break;
	case CYBT_EVT_AVRC_TG_NEXT_TRACK:
		(void)sp1_usb_cc_tap(0x02U);
		break;
	case CYBT_EVT_AVRC_TG_PREVIOUS_TRACK:
		(void)sp1_usb_cc_tap(0x04U);
		break;
	default:
		break;
	}
}

static void cybt_tg_vol_cb(uint8_t pct)
{
	if (pct > 100U) {
		pct = 100U;
	}
	if (pct == g_bt_last_pct) return;
	g_muted = (pct == 0U);
	float hw_db = -62.0f + (float)pct * 0.62f;
	float makeup_db = sp1_audio_update_loudness_vol(hw_db - fmaxf(0.0f, sp1_audio_reserve_db()));
	float remote_db = fmaxf(-62.0f, fminf(0.0f, hw_db - fmaxf(0.0f, sp1_audio_reserve_db()) - makeup_db));
	g_prefs.vol_q8 = (int16_t)llroundf(remote_db * 256.0f);
	g_bt_last_pct = pct;
	apply_volume_ex(false);
	sp1_ui_notify_volume(k_uptime_get_32());
}

static void emit_dyson_cmd(const char *key, uint8_t val)
{
	char line[32];

	snprintf(line, sizeof(line), "DYSON CMD %s=%u\r\n", key, val);
	sp1_cdc_cli_emit(line);
}

static uint8_t dyson_anc_select(uint8_t mode)
{
	if (mode == DYSON_ANC_NOISE_CANCELLING) return 1U;
	if (mode == DYSON_ANC_TRANSPARENCY) return 2U;
	return 0U;
}

static sp1_cycle_state_t g_cycle;

static void set_dyson_anc(uint8_t mode)
{
	g_dyson_anc = mode;
	sp1_ui_show_top_select(dyson_anc_select(mode), k_uptime_get_32());
	emit_dyson_cmd("anc", mode);
}

static void set_dyson_eq(uint8_t mode)
{
	uint32_t now = k_uptime_get_32();

	// keep dyson eq flat/enhanced while sp-1 peq is active to avoid double-eq
	if (!g_prefs.bypass && mode != DYSON_EQ_ENHANCED) {
		sp1_ui_flash_top_all(now);
		sp1_cdc_cli_emit("DYSON EQ LOCKED (peq active)\r\n");
		return;
	}
	g_dyson_eq = mode;
	sp1_ui_show_top_select((uint8_t)(mode + 1U), now);
	emit_dyson_cmd("eq", mode);
}

static void set_dyson_fan(uint8_t speed)
{
	uint32_t now = k_uptime_get_32();

	if (!g_dyson_visor_present) {
		sp1_ui_flash_top_all(now);
		sp1_cdc_cli_emit("DYSON FAN UNAVAILABLE (no visor)\r\n");
		return;
	}
	g_dyson_fan = (uint8_t)(speed % 4U);
	sp1_ui_show_top_bar(g_dyson_fan, now);
	emit_dyson_cmd("fan", g_dyson_fan);
}

static void set_dyson_visor(bool present)
{
	g_dyson_visor_present = present;
	if (!present) g_dyson_fan = DYSON_FAN_OFF;
}
static uint8_t get_dyson_anc(void) { return g_dyson_anc; }
static uint8_t get_dyson_eq(void) { return g_dyson_eq; }
static uint8_t get_dyson_fan(void) { return g_dyson_fan; }
static bool get_dyson_visor(void) { return g_dyson_visor_present; }

static void ui_dyson_anc(void)
{
	uint8_t next = (g_dyson_anc == DYSON_ANC_OFF) ? DYSON_ANC_NOISE_CANCELLING :
		       (g_dyson_anc == DYSON_ANC_NOISE_CANCELLING) ? DYSON_ANC_TRANSPARENCY :
		       DYSON_ANC_OFF;
	set_dyson_anc(next);
}

static void ui_dyson_eq(void)
{
	if (!g_prefs.bypass) {
		sp1_ui_flash_top_all(k_uptime_get_32());
		sp1_cdc_cli_emit("DYSON EQ LOCKED (peq active)\r\n");
		return;
	}
	set_dyson_eq((uint8_t)((g_dyson_eq + 1U) % 3U));
}

static void ui_dyson_fan(void)
{
	uint8_t next = sp1_cycle_should_reset(&g_cycle, 4U, g_dyson_fan != DYSON_FAN_OFF,
					      k_uptime_get_32()) ?
		       DYSON_FAN_OFF : (uint8_t)((g_dyson_fan + 1U) % 4U);

	set_dyson_fan(next);
}

static void ui_toggle_spatial(void)
{
	uint32_t now = k_uptime_get_32();

	if (sp1_audio_channels() > 2U) {
		sp1_atmos_binaural_mode_t cur = sp1_audio_get_atmos_mode();
		sp1_atmos_binaural_mode_t next = SP1_ATMOS_OFF;

		if (!sp1_cycle_should_reset(&g_cycle, 1U, cur != SP1_ATMOS_OFF, now)) {
			next = cur == SP1_ATMOS_OFF ? SP1_ATMOS_NEAR :
			       cur == SP1_ATMOS_NEAR ? SP1_ATMOS_MID :
			       cur == SP1_ATMOS_MID ? SP1_ATMOS_FAR : SP1_ATMOS_OFF;
		}
		sp1_audio_set_atmos_mode(next);
		sp1_ui_show_top_select((uint8_t)next, now);
		return;
	}
	sp1_spatial_mode_t cur = sp1_audio_get_spatial_mode();
	sp1_spatial_mode_t next = (cur == SP1_SPATIAL_OFF) ? SP1_SPATIAL_APPLE :
				  (cur == SP1_SPATIAL_APPLE) ? SP1_SPATIAL_DOLBY :
				  SP1_SPATIAL_OFF;
	if (next != SP1_SPATIAL_OFF) g_prefs.last_spatial_mode = (uint8_t)next;
	g_prefs.spatial_mode = (uint8_t)next;
	sp1_audio_set_spatial_mode(next);
	apply_volume();
	atomic_set(&g_dirty_prefs, 1);
}

static uint8_t get_usb_mode(void) { return g_prefs.usb_mode; }

static int set_usb_mode(uint8_t mode)
{
	if (mode >= 4U) return -EINVAL;
	uint8_t prev_mode = g_prefs.usb_mode;
	if (mode == prev_mode) return 0;

	g_prefs.usb_mode = mode;
	// clear before saving, a flag raised by a usb callback mid-write must survive
	bool dirty = atomic_set(&g_dirty_prefs, 0) != 0;
	int err = sp1_nvs_save_prefs(&g_prefs);
	if (err) {
		g_prefs.usb_mode = prev_mode;
		if (dirty) atomic_set(&g_dirty_prefs, 1);
		return err;
	}
	sp1_ui_show_top_select((uint8_t)(mode + 1U), k_uptime_get_32());
	g_reboot_pending = true;
	return 0;
}

static void reboot_usb_mode(void)
{
	graceful_codec_mute();
	(void)sp1_usb_stop();
	k_msleep(40);
	sys_reboot(SYS_REBOOT_COLD);
}

static void ui_cycle_usb_mode(void)
{
	if (set_usb_mode((uint8_t)((g_prefs.usb_mode + 1U) % 4U)) != 0) {
		sp1_ui_flash_top_all(k_uptime_get_32());
	}
}

static void leave_bt(void)
{
	if (cybt_audio_up(bt_state())) (void)sp1_cybt_disconnect();
	sp1_cybt_set_enabled(false);
	g_prefs.output_mode = SP1_OUT_AUTO;
	atomic_set(&g_dirty_prefs, 1);
}

static void ui_pair(void)
{
	if (sp1_pair_exits(g_prefs.output_mode, bt_state())) {
		leave_bt();
	} else {
		g_prefs.output_mode = SP1_OUT_BT_TX;
		(void)sp1_cybt_auto_pair();
		atomic_set(&g_dirty_prefs, 1);
	}
	apply_volume();
	sp1_ui_flash_top_all(k_uptime_get_32());
}

static void ui_toggle_loudness(void)
{
	sp1_loudness_mode_t cur = sp1_audio_get_loudness_mode();

	if (cur != SP1_LOUDNESS_OFF) {
		g_prefs.last_loudness_mode = (uint8_t)cur;
		g_prefs.loudness_mode = (uint8_t)SP1_LOUDNESS_OFF;
	} else {
		uint8_t restore = g_prefs.last_loudness_mode;

		if (restore == (uint8_t)SP1_LOUDNESS_OFF || restore > (uint8_t)SP1_LOUDNESS_FULL) {
			restore = (uint8_t)SP1_LOUDNESS_APPLE;
		}
		g_prefs.loudness_mode = restore;
	}
	sp1_audio_set_loudness_mode((sp1_loudness_mode_t)g_prefs.loudness_mode);
	apply_volume();
	atomic_set(&g_dirty_prefs, 1);
}

static void ui_cycle_profile(void)
{
	uint32_t now = k_uptime_get_32();
	bool in_burst = sp1_cycle_in_burst(&g_cycle, 2U, now);

	if (!in_burst) {
		if (!g_prefs.bypass && g_prefs.active_slot == 0U) {
			select_slot(1U);
		} else {
			if (g_prefs.bypass) {
				set_bypass(false);
			}
			select_slot(0U);
		}
	} else if (g_prefs.bypass) {
		set_bypass(false);
		select_slot(0U);
	} else if (g_prefs.active_slot >= 3U) {
		set_bypass(true);
	} else {
		select_slot((uint8_t)(g_prefs.active_slot + 1U));
	}
	atomic_set(&g_dirty_prefs, 1);
}

static void ui_toggle_faders(void)
{
	g_prefs.faders_enabled = !g_prefs.faders_enabled;
	apply_fader_dsp();
	atomic_set(&g_dirty_prefs, 1);
}

static void ui_fader_change(uint8_t fader_idx, float val)
{
	if (fader_idx >= 4U || !g_prefs.faders_enabled) {
		return;
	}
	g_fader_val[fader_idx] = val;
	if (fader_idx == 0U) {
		sp1_audio_set_spatial_strength(sp1_spatial_fader_gain(val));
	} else {
		uint8_t band = (uint8_t)(fader_idx - 1U);
		sp1_audio_set_tone_db(band, sp1_tone_gain(band, val));
		apply_volume();
	}
}

static void ui_vol_step(float dir)
{
	int cur = g_muted ? 0 : (int)llroundf((get_vol_db() + 62.0f) * (16.0f / 62.0f));

	if (cur < 0) cur = 0;
	if (cur > 16) cur = 16;
	int delta = (dir > 0.0f) ? 1 : ((dir < 0.0f) ? -1 : 0);
	int next = cur + delta;

	if (next < 0) next = 0;
	if (next > 16) next = 16;
	if (next == 0) {
		g_muted = true;
		set_vol_db(-62.0f);
	} else {
		set_vol_db(-62.0f + (float)next * SP1_VOL_STEP_DB);
	}
}

static void on_atmos_target(uint8_t target)
{
	g_prefs.atmos_target = target < 2U ? target : 0U;
	atomic_set(&g_dirty_prefs, 1);
}

static void ui_dfu(void)
{
	graceful_codec_mute();
	sp1_safety_enter_dfu();
}

static void ui_system_off(void)
{
	graceful_codec_mute();
	sp1_safety_system_off();
}

static const sp1_ui_ops_t g_ui_ops = {
	.bt_output = bt_output,
	.bt_state = bt_state,
	.on_media_play = ui_media_play,
	.on_media_next = ui_media_next,
	.on_media_prev = ui_media_prev,
	.on_vol_step = ui_vol_step,
	.on_toggle_spatial = ui_toggle_spatial,
	.on_toggle_loudness = ui_toggle_loudness,
	.on_cycle_profile = ui_cycle_profile,
	.on_toggle_faders = ui_toggle_faders,
	.on_dyson_anc = ui_dyson_anc,
	.on_dyson_eq = ui_dyson_eq,
	.on_dyson_fan = ui_dyson_fan,
	.on_cycle_usb_mode = ui_cycle_usb_mode,
	.on_pair = ui_pair,
	.on_fader_change = ui_fader_change,
	.on_dfu = ui_dfu,
	.on_system_off = ui_system_off,
	.get_bypass = get_bypass,
	.get_slot = get_slot,
	.get_spatial_level = get_spatial_level,
	.get_loudness_on = get_loudness_on,
	.get_faders_enabled = get_faders_enabled,
	.get_vol_db = get_vol_db,
};

static const sp1_cli_ops_t g_cli_ops = {
	.set_vol_db = set_vol_db,
	.set_bypass = set_bypass,
	.select_slot = select_slot,
	.set_output = set_output_mode,
	.set_dyson_anc = set_dyson_anc,
	.set_dyson_eq = set_dyson_eq,
	.set_dyson_fan = set_dyson_fan,
	.set_dyson_visor = set_dyson_visor,
	.get_dyson_anc = get_dyson_anc,
	.get_dyson_eq = get_dyson_eq,
	.get_dyson_fan = get_dyson_fan,
	.get_dyson_visor = get_dyson_visor,
	.get_vol_db = get_vol_db,
	.get_bypass = get_bypass,
	.get_slot = get_slot,
	.get_output = get_output,
	.get_usb_mode = get_usb_mode,
	.set_usb_mode = set_usb_mode,
	.get_raw_adc = sp1_ui_get_raw_adc,
	.on_gain_changed = apply_volume,
	.on_atmos_target = on_atmos_target,
	.on_dfu = ui_dfu,
};

int main(void)
{
	sp1_safety_boot();
	(void)sp1_board_io_init();
	(void)sp1_nvs_init();
	(void)sp1_nvs_load_prefs(&g_prefs);
	if (g_prefs.output_mode == SP1_OUT_BT_TX) {
		g_prefs.output_mode = SP1_OUT_AUTO;
		atomic_set(&g_dirty_prefs, 1);
	}
	for (uint8_t s = 0U; s < 4U; s++) {
		(void)sp1_nvs_load_slot(s, &g_slots[s]);
	}

	(void)sp1_cs42l42_init();
	(void)sp1_tas2505_init();
	// let cs42l42 mclk/bclk settle before starting i2s slave rx
	k_msleep(5);
	(void)sp1_cybt_init();
	sp1_cybt_set_tg_cbs(cybt_tg_media_cb, cybt_tg_vol_cb);
	{
		cybt_bond_t bond;

		if (sp1_nvs_load_bt_bond(&bond) == 0) {
			sp1_cybt_load_bond(&bond);
		}
	}
	sp1_cybt_set_enabled(g_prefs.output_mode == SP1_OUT_BT_TX);
	(void)sp1_audio_init(g_prefs.usb_mode);
	sp1_audio_set_atmos_target((sp1_atmos_target_t)g_prefs.atmos_target);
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
	if (!g_prefs.bypass) {
		sp1_cdc_cli_emit("DYSON CMD eq=0\r\n");
	}

	(void)sp1_ui_init(&g_ui_ops);
	(void)sp1_cdc_cli_init(&g_cli_ops);
	(void)sp1_usb_init(g_prefs.usb_mode, &g_usb_vol_ops);

	uint32_t last_reinit_ms = 0U;
	bool was_streaming = false;

	for (;;) {
		uint32_t now = k_uptime_get_32();
		bool streaming = sp1_usb_is_streaming();

		sp1_safety_wdt_feed_all();

		if ((last_reinit_ms == 0U || (now - last_reinit_ms) >= 1000U) &&
		    sp1_audio_begin_reinit()) {
			last_reinit_ms = now;
			g_hp_det_valid = false;
			g_hp_det_polls = 0;
			g_hp_inserted = false;
			(void)sp1_cs42l42_init();
			(void)sp1_tas2505_init();
			(void)sp1_cs42l42_set_class_h(g_prefs.class_h_adaptive);
			sp1_audio_end_reinit();
			apply_volume();
		}

		if (!streaming) {
			for (;;) {
				wp_cmd_t cmd;
				sp1_peq_profile_t slot_copy;
				bool have = false;
				k_spinlock_key_t key = k_spin_lock(&g_usb_lock);

				if (g_wp_cmd_rd != g_wp_cmd_wr) {
					cmd = g_wp_cmd_q[g_wp_cmd_rd];
					g_wp_cmd_rd = (uint8_t)((g_wp_cmd_rd + 1U) % SP1_WP_CMD_Q_LEN);
					if (cmd.kind == SP1_WP_CMD_COMMIT && cmd.slot < 4U) {
						slot_copy = g_slots[cmd.slot];
					}
					have = true;
				}
				k_spin_unlock(&g_usb_lock, key);
				if (!have) {
					break;
				}
				if (cmd.kind == SP1_WP_CMD_COMMIT && cmd.slot < 4U) {
					(void)sp1_nvs_save_slot(cmd.slot, &slot_copy);
				} else if (cmd.kind == SP1_WP_CMD_SELECT && cmd.slot < 4U) {
					g_prefs.active_slot = cmd.slot;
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
			apply_volume();
		}
		if (atomic_get(&g_dirty_bypass) != 0) {
			bool bypass;
			k_spinlock_key_t key = k_spin_lock(&g_usb_lock);

			bypass = g_pending_bypass;
			atomic_set(&g_dirty_bypass, 0);
			k_spin_unlock(&g_usb_lock, key);
			set_bypass(bypass);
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
			g_muted = sp1_usb_mute((unsigned)kind, g_pending_vol_q8, g_muted, g_pending_muted);
			k_spin_unlock(&g_usb_lock, key);
			apply_volume();
			sp1_ui_notify_volume(now);
		}
		// defer nvs flash erases while streaming to avoid dropping 1 ms iso packets
		if ((!streaming || (was_streaming && !streaming)) &&
		    atomic_cas(&g_dirty_prefs, 1, 0)) {
			(void)sp1_nvs_save_prefs(&g_prefs);
		}
		was_streaming = streaming;

		bool prev_hp = g_hp_inserted;
		bool prev_det_valid = g_hp_det_valid;

		if (!sp1_cs42l42_is_online()) {
			g_hp_det_polls = 0;
			g_hp_det_valid = false;
			g_hp_inserted = false;
		} else if (sp1_cs42l42_poll_plug_inserted(&g_hp_inserted) == 0) {
			if (!g_hp_det_valid && ++g_hp_det_polls >= 3U) g_hp_det_valid = true;
		}
		if (g_hp_inserted != prev_hp || g_hp_det_valid != prev_det_valid) {
			if (g_hp_inserted && !prev_hp) {
				if (sp1_plug_leaves_bt(bt_output(), prev_det_valid)) leave_bt();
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
		bool sync_dirty = sp1_cybt_take_vol_sync_dirty();
		if (sp1_cybt_take_disconn_event() && bt_output()) {
			leave_bt();
			apply_volume();
		} else if (sync_dirty) {
			apply_volume_ex(g_bt_last_pct == 0xFFU);
		}
		if (!streaming) {
			cybt_bond_t dirty_bond;

			if (sp1_cybt_take_dirty_bond(&dirty_bond)) {
				(void)sp1_nvs_save_bt_bond(&dirty_bond);
			}
		}
		sp1_cdc_cli_poll();
		if (g_reboot_pending) reboot_usb_mode();
		k_msleep(5);
	}
}
