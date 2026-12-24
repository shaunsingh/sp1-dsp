#include "peq.h"
#include "ahead.h"
#include "audio.h"
#include "avrcp.h"
#include "btdecode.h"
#include "btn.h"
#include "cli.h"
#include "cs42l42.h"
#include "cybt.h"
#include "dsp.h"
#include "hcd.h"
#include "headroom.h"
#include "nvs.h"
#include "route.h"
#include "safety.h"
#include "tas2505.h"
#include "ui.h"
#include "usb.h"

#include <errno.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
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
static uint8_t g_route;
// level and address of the last bt headset, positive means none yet
static float g_bt_vol_db = 1.0f;
static uint8_t g_bt_peer[6];
static uint8_t g_input = SP1_IN_AUTO;
static bool g_sink_on;   // the radio also stays up for a phone
static bool g_from_bt;
static bool g_hold;      // the headset went away, nothing else starts playing until play is pressed
static bool g_hp_minus6;
static bool g_hp_minus6_stale = true;

static bool bt_output(void) { return g_prefs.output_mode == SP1_OUT_BT_TX; }
static cybt_state_t bt_state(void) { return sp1_cybt_ctx()->state; }
static bool phone_playing(void) { return g_from_bt && sp1_cybt_ctx()->phone.streaming; }
static bool audio_live(void) { return sp1_usb_is_streaming() || phone_playing(); }
static bool hcd_busy(void) { return audio_live() || sp1_cybt_loading(); }
// phone audio is stereo whatever layout the computer uses
static unsigned source_channels(void) { return g_from_bt ? 2U : sp1_audio_channels(); }

// media keys go to the phone when it is heard, or when no computer listens for them
static bool media_over_bt(void) { return g_from_bt || (bt_output() && !sp1_usb_cc_ready()); }

static void set_bypass_now(bool bypass)
{
	wp_proto_state_t *wp = sp1_walkplay_hid_state();
	k_spinlock_key_t key = k_spin_lock(&g_usb_lock);

	g_prefs.bypass = bypass;
	wp->live.global_bypass = bypass;
	wp->staged.global_bypass = bypass;
	k_spin_unlock(&g_usb_lock, key);
	sp1_audio_set_bypass(bypass);
	// lock dyson onboard eq to enhanced whenever sp1 peq is active
	if (!bypass) {
		g_dyson_eq = DYSON_EQ_ENHANCED;
		sp1_cdc_cli_emit("DYSON CMD eq=0\r\n");
	}
}

static void load_slot_locked(uint8_t slot)
{
	wp_proto_state_t *wp = sp1_walkplay_hid_state();

	wp->live = g_slots[slot];
	wp->staged = g_slots[slot];
	wp->live.global_bypass = g_prefs.bypass;
	wp->active_slot_idx = slot;
	wp->active_slot_id = slot ? (uint8_t)(slot + 1U) : WP_DEFAULT_SLOT_ID;
}

static void select_slot_now(uint8_t slot)
{
	sp1_peq_profile_t live_copy;
	k_spinlock_key_t key = k_spin_lock(&g_usb_lock);

	g_prefs.active_slot = slot;
	load_slot_locked(slot);
	live_copy = sp1_walkplay_hid_state()->live;
	k_spin_unlock(&g_usb_lock, key);
	sp1_audio_set_peq_profile(&live_copy);
}

static void remember_route(void)
{
	if (g_route < SP1_OUT_HP || g_route > SP1_OUT_BT_TX) return;
	const unsigned r = g_route - 1U;

	if (g_prefs.route_slot[r] == g_prefs.active_slot && g_prefs.route_bypass[r] == g_prefs.bypass &&
	    g_prefs.route_ref_spl_db[r] == g_prefs.loudness_ref_spl_db) return;
	g_prefs.route_slot[r] = g_prefs.active_slot;
	g_prefs.route_bypass[r] = g_prefs.bypass;
	g_prefs.route_ref_spl_db[r] = g_prefs.loudness_ref_spl_db;
	atomic_set(&g_dirty_prefs, 1);
}

static void adopt_route_prefs(unsigned r)
{
	const uint8_t slot = g_prefs.route_slot[r];
	const bool bypass = g_prefs.route_bypass[r];
	const float ref = g_prefs.route_ref_spl_db[r];

	if (bypass != (bool)g_prefs.bypass) set_bypass_now(bypass);
	if (slot != g_prefs.active_slot && slot < 4U) select_slot_now(slot);
	if (ref != g_prefs.loudness_ref_spl_db) {
		g_prefs.loudness_ref_spl_db = ref;
		sp1_audio_set_loudness_ref_spl(ref);
	}
}

// each output keeps its own slot, bypass and loudness reference
static void follow_route(sp1_output_mode_t route)
{
	if (route == g_route) return;
	const uint8_t *peer = sp1_cybt_ctx()->peer_bda;
	const float vol_db = (float)g_prefs.vol_q8 / 256.0f;
	const float next_db = sp1_route_vol_db(vol_db, g_route, (uint8_t)route,
					       !memcmp(g_bt_peer, peer, sizeof(g_bt_peer)),
					       g_bt_vol_db, (float)g_prefs.plug_cap_db);

	if (g_route == SP1_OUT_BT_TX) g_bt_vol_db = vol_db;
	else if (route == SP1_OUT_BT_TX) memcpy(g_bt_peer, peer, sizeof(g_bt_peer));
	g_prefs.vol_q8 = (int16_t)llroundf(next_db * 256.0f);
	g_route = (uint8_t)route;
	g_hp_minus6_stale = true;
	sp1_audio_set_route((uint8_t)route);
	adopt_route_prefs(route - 1U);
	atomic_set(&g_dirty_prefs, 1);
}

static void apply_volume_ex(bool sync_bt)
{
	sp1_cs42l42_vol_split_t split;

	sp1_output_mode_t route = sp1_route(g_prefs.output_mode, bt_state(), g_hp_inserted);
	bool use_bt = route == SP1_OUT_BT_TX;
	bool use_hp = route == SP1_OUT_HP && g_hp_inserted;
	bool use_spk = route == SP1_OUT_SPK;
	bool wait_for_jack = !g_hp_det_valid && !use_bt &&
		(g_prefs.output_mode == SP1_OUT_AUTO || bt_output());

	if (use_bt) g_hold = false;
	const bool quiet = g_muted || g_hold;

	if (!wait_for_jack) follow_route(route);
	const float target_db = (float)g_prefs.vol_q8 / 256.0f;
	const float cinema_db = use_bt ? sp1_cinema_db(target_db, source_channels(), g_prefs.adaptive) : 0.0f;
	float makeup_db = sp1_audio_update_loudness_vol(fminf(0.0f, target_db + cinema_db));
	float net_db = fminf(cinema_db, target_db + cinema_db + makeup_db);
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
		uint8_t pct = quiet ? 0U : sp1_bt_pct(hw_db);
		if (sync_bt && pct != g_bt_last_pct && sp1_cybt_avrcp_set_vol_pct(pct) == 0) {
			g_bt_last_pct = pct;
		}
		const float room_db = sp1_audio_reserve_db() + cinema_db;
		const float ceiling_db = sp1_bt_codec_ceiling_db(sp1_cybt_js51());
		float trim_db = sp1_bt_effective_trim_db(hw_db, sp1_cybt_abs_vol_confirmed(),
							 sp1_cybt_vol_pending(), g_bt_last_pct, room_db);
		// stereo masters sit at full scale, plain attenuation beats limiting every peak
		if (source_channels() <= 2U) trim_db = sp1_bt_ceiling_db(trim_db, room_db, ceiling_db);
		sp1_audio_set_ceiling(powf(10.0f, ceiling_db * 0.05f));
		sp1_audio_set_digital_trim(quiet ? 0.0f : powf(10.0f, trim_db * 0.05f));
		return;
	}
	g_bt_last_pct = 0xFFU;
	sp1_audio_set_ceiling(SP1_AHEAD_CEILING);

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
		float trim_lin = quiet ? 0.0f : powf(10.0f, (fine_db + extra_db) * 0.05f);
		sp1_audio_set_digital_trim(trim_lin);
		int err = sp1_tas2505_set_volume_db(tas_db);
		(void)sp1_tas2505_set_mute(err || quiet);
		return;
	}

	// the full-scale switch clicks, pick it once per plug and drop it only for the top 6 db
	if (g_hp_minus6_stale) {
		g_hp_minus6 = !g_prefs.high_gain && hw_db <= -6.0f;
		g_hp_minus6_stale = false;
	} else if (hw_db > -6.0f) {
		g_hp_minus6 = false;
	}
	sp1_cs42l42_split_volume(hw_db, quiet, g_hp_minus6, &split);
	float trim_lin = quiet ? 0.0f : (split.digital_trim_lin * extra_lin);
	sp1_audio_set_digital_trim(trim_lin);
	int err = sp1_cs42l42_set_full_scale_minus6(split.hp_full_scale_minus6);
	if (!err) err = sp1_cs42l42_set_mixer_vol(split.mixer_vol_reg, split.mixer_vol_reg);
	(void)sp1_cs42l42_set_hp_mute(err || split.analog_mute || !use_hp);
}

static void apply_volume(void)
{
	apply_volume_ex(true);
}

static float get_vol_db(void) { return (float)g_prefs.vol_q8 / 256.0f; }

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
	set_bypass_now(bypass);
	remember_route();
	apply_volume();
}

static void select_slot(uint8_t slot)
{
	if (slot >= 4U) {
		return;
	}
	select_slot_now(slot);
	remember_route();
	apply_volume();
}

static void set_loudness_ref(float spl)
{
	sp1_audio_set_loudness_ref_spl(spl);
	g_prefs.loudness_ref_spl_db = sp1_audio_get_loudness_ref_spl();
	remember_route();
	atomic_set(&g_dirty_prefs, 1);
	apply_volume();
}

static void set_loudness_adaptive(bool on)
{
	g_prefs.adaptive = on;
	sp1_audio_set_adaptive(on);
	atomic_set(&g_dirty_prefs, 1);
	apply_volume();
}

static void update_radio(void) { sp1_cybt_set_enabled(bt_output() || g_sink_on); }

static void set_output_mode(uint8_t mode)
{
	g_hold = false;
	g_prefs.output_mode = mode % 4U;
	if (!bt_output()) sp1_cybt_stop_find();
	update_radio();
	apply_volume();
}

static bool get_bypass(void) { return g_prefs.bypass; }
static uint8_t get_slot(void) { return g_prefs.active_slot; }
static uint8_t get_output(void) { return g_prefs.output_mode; }
static uint8_t get_route(void) { return g_route; }
static uint8_t get_spatial_level(void)
{
	if (source_channels() > 2U) {
		return sp1_audio_get_atmos_mode() == SP1_ATMOS_OFF ? 0U : 2U;
	}
	sp1_spatial_mode_t m = sp1_audio_get_spatial_mode();

	if (m == SP1_SPATIAL_OFF || sp1_audio_spatial_held()) return 0U;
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
	k_spinlock_key_t key = k_spin_lock(&g_usb_lock);

	// swap ram cache immediately so follow-on pull/temp writes see new slot
	load_slot_locked(slot_idx);
	g_pending_prof = sp1_walkplay_hid_state()->live;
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
	if (g_hold) {
		g_hold = false;
		apply_volume();
		if (audio_live()) return;
	}
	if (media_over_bt()) (void)sp1_cybt_avrcp_toggle();
	else (void)sp1_usb_cc_tap(0x01U);
}

static void ui_media_next(void)
{
	if (media_over_bt()) (void)sp1_cybt_avrcp_next();
	else (void)sp1_usb_cc_tap(0x02U);
}

static void ui_media_prev(void)
{
	if (media_over_bt()) (void)sp1_cybt_avrcp_prev();
	else (void)sp1_usb_cc_tap(0x04U);
}

// headset buttons go wherever the sound comes from
static void cybt_tg_media_cb(uint16_t opcode)
{
	switch (opcode) {
	case CYBT_EVT_AVRC_TG_PLAY:
	case CYBT_EVT_AVRC_TG_PAUSE:
	case CYBT_EVT_AVRC_TG_STOP:
		if (!g_from_bt) (void)sp1_usb_cc_tap(0x01U);
		else if (opcode == CYBT_EVT_AVRC_TG_PLAY) (void)sp1_cybt_avrcp_play();
		else (void)sp1_cybt_avrcp_pause();
		break;
	case CYBT_EVT_AVRC_TG_NEXT_TRACK:
		if (g_from_bt) (void)sp1_cybt_avrcp_next();
		else (void)sp1_usb_cc_tap(0x02U);
		break;
	case CYBT_EVT_AVRC_TG_PREVIOUS_TRACK:
		if (g_from_bt) (void)sp1_cybt_avrcp_prev();
		else (void)sp1_usb_cc_tap(0x04U);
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
	float remote_db = sp1_bt_remote_vol_db((float)g_prefs.vol_q8 / 256.0f, g_bt_last_pct, pct,
					       sp1_audio_reserve_db(), source_channels(), g_prefs.adaptive);
	g_prefs.vol_q8 = (int16_t)llroundf(remote_db * 256.0f);
	g_bt_last_pct = pct;
	apply_volume_ex(false);
	sp1_ui_notify_volume(k_uptime_get_32());
}

static void phone_vol_cb(uint8_t was, uint8_t pct)
{
	if (!g_from_bt) return;
	g_muted = pct == 0U;
	g_prefs.vol_q8 = (int16_t)llroundf(sp1_phone_vol_db(get_vol_db(), was, pct) * 256.0f);
	apply_volume();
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

	// keep dyson eq flat/enhanced while sp1 peq is active to avoid double-eq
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

	if (source_channels() > 2U) {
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
	sp1_cybt_stop_find();
	if (cybt_audio_up(bt_state())) (void)sp1_cybt_disconnect();
	g_prefs.output_mode = SP1_OUT_AUTO;
	update_radio();
	atomic_set(&g_dirty_prefs, 1);
}

static bool image_usable(void)
{
	const sp1_cybt_image_t image = sp1_cybt_image();

	return image == SP1_CYBT_IMAGE_READY || image == SP1_CYBT_IMAGE_RUNS;
}

static void sink_off(void)
{
	sp1_cybt_phone_drop();
	g_sink_on = false;
	if (g_input == SP1_IN_BT) g_input = SP1_IN_AUTO;
	update_radio();
}

static int sink_on(bool pair)
{
	if (!IS_ENABLED(CONFIG_SP1_BT_SINK) || !image_usable()) return -ENOTSUP;
	g_sink_on = true;
	update_radio();
	return pair ? sp1_cybt_phone_pair() : sp1_cybt_phone_connect();
}

static int source_on(bool pair)
{
	int err = pair || cybt_headset(sp1_cybt_ctx()) ? 0 : -ENOENT;

	if (err) return err;
	g_hold = false;
	g_prefs.output_mode = SP1_OUT_BT_TX;
	atomic_set(&g_dirty_prefs, 1);
	update_radio();
	apply_volume();
	err = pair ? sp1_cybt_auto_pair() : sp1_cybt_connect_headset();
	// a link that is up or on its way is what was asked for
	return err == -EBUSY ? 0 : err;
}

static int bt_role(bool sink, sp1_bt_action_t action)
{
	if (action != SP1_BT_OFF) return sink ? sink_on(action == SP1_BT_PAIR) : source_on(action == SP1_BT_PAIR);
	if (sink) {
		sink_off();
	} else if (bt_output()) {
		leave_bt();
		apply_volume();
	}
	return 0;
}

static int select_input(uint8_t mode)
{
	if (mode == SP1_IN_USB) {
		sink_off();
	} else if (mode == SP1_IN_BT) {
		// a phone we do not know yet gets the pairing window right away
		int err = sink_on(false);

		if (err == -ENOENT) err = sink_on(true);
		if (err) return err;
	}
	g_input = mode;
	return 0;
}

static void ui_cycle_input(void)
{
	const uint32_t now = k_uptime_get_32();

	if (select_input((uint8_t)((g_input + 1U) % SP1_IN_COUNT))) {
		g_input = SP1_IN_AUTO;
		sp1_ui_alert(now);
		return;
	}
	sp1_ui_show_top_select((uint8_t)(g_input + 1U), now);
}

static void ui_cycle_output(void)
{
	if (bt_output()) {
		leave_bt();
		apply_volume();
	} else {
		(void)source_on(cybt_headset(sp1_cybt_ctx()) == NULL);
	}
	sp1_ui_show_top_select(bt_output() ? 2U : 1U, k_uptime_get_32());
}

static void ui_pair_phone(void)
{
	if (sink_on(true)) sp1_ui_alert(k_uptime_get_32());
	else sp1_ui_flash_top_all(k_uptime_get_32());
}

static void follow_input(void)
{
	const bool bt = g_sink_on && sp1_input_bt(g_input, sp1_usb_is_streaming(), sp1_cybt_ctx()->phone.streaming, g_from_bt);

	sp1_audio_hold_spatial(bt && sp1_btdecode_heavy());
	if (bt == g_from_bt) return;
	g_from_bt = bt;
	sp1_btdecode_select(bt);
	sp1_audio_set_input(bt);
	apply_volume();
}

static void follow_link(void)
{
	static sp1_cybt_image_t image;
	const sp1_cybt_image_t was = image;

	image = sp1_cybt_image();
	if (image == SP1_CYBT_IMAGE_FAILED && was != image) {
		if (g_sink_on) sink_off();
		sp1_ui_alert(k_uptime_get_32());
	}
	switch (sp1_cybt_take_event()) {
	case SP1_CYBT_LOST:
		if (!bt_output()) return;
		// nobody expects the speaker to take over
		g_hold = true;
		if (g_from_bt) (void)sp1_cybt_avrcp_pause();
		if (!sp1_cybt_ctx()->v2) leave_bt();
		break;
	case SP1_CYBT_CLOSED:
	case SP1_CYBT_GONE:
		if (!bt_output()) return;
		leave_bt();
		break;
	default:
		return;
	}
	apply_volume();
}

static void ui_pair(void)
{
	int err = 0;

	if (sp1_pair_exits(g_prefs.output_mode, bt_state())) {
		leave_bt();
	} else {
		err = source_on(true);
	}
	apply_volume();
	if (err) sp1_ui_alert(k_uptime_get_32());
	else sp1_ui_flash_top_all(k_uptime_get_32());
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
	sp1_cybt_set_enabled(false);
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
	.on_input = ui_cycle_input,
	.on_output = ui_cycle_output,
	.on_pair_phone = ui_pair_phone,
	.on_fader_change = ui_fader_change,
	.on_dfu = ui_dfu,
	.on_system_off = ui_system_off,
	.audio_live = audio_live,
	.phone_pairing = sp1_cybt_phone_pairing,
	.get_bypass = get_bypass,
	.get_slot = get_slot,
	.get_spatial_level = get_spatial_level,
	.get_loudness_on = get_loudness_on,
	.get_faders_enabled = get_faders_enabled,
	.get_vol_db = get_vol_db,
};

static uint8_t get_input(void) { return (uint8_t)(g_input | (g_from_bt ? 0x80U : 0U)); }

static int set_input_mode(uint8_t mode)
{
	if (mode >= SP1_IN_COUNT) return -EINVAL;
	const int err = select_input(mode);

	if (err) return err;
	follow_input();
	return 0;
}

static void set_route_pref(uint8_t route, uint8_t slot, bool bypass, float ref_spl)
{
	if (route < SP1_OUT_HP || route > SP1_OUT_BT_TX || slot >= 4U) return;
	if (!(ref_spl >= 65.0f && ref_spl <= 120.0f)) ref_spl = 80.0f;
	const unsigned r = route - 1U;

	g_prefs.route_slot[r] = slot;
	g_prefs.route_bypass[r] = bypass;
	g_prefs.route_ref_spl_db[r] = ref_spl;
	if (g_route == route) {
		adopt_route_prefs(r);
		apply_volume();
	}
	atomic_set(&g_dirty_prefs, 1);
}

static const sp1_cli_ops_t g_cli_ops = {
	.set_vol_db = set_vol_db,
	.set_bypass = set_bypass,
	.select_slot = select_slot,
	.set_output = set_output_mode,
	.bt_role = bt_role,
	.set_input = set_input_mode,
	.set_route_pref = set_route_pref,
	.get_input = get_input,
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
	.get_route = get_route,
	.get_usb_mode = get_usb_mode,
	.set_usb_mode = set_usb_mode,
	.get_raw_adc = sp1_ui_get_raw_adc,
	.on_gain_changed = apply_volume,
	.on_atmos_target = on_atmos_target,
	.set_loudness_ref = set_loudness_ref,
	.set_loudness_adaptive = set_loudness_adaptive,
	.on_dfu = ui_dfu,
};

static bool pop_wp_cmd(wp_cmd_t *cmd, sp1_peq_profile_t *slot)
{
	k_spinlock_key_t key = k_spin_lock(&g_usb_lock);
	const bool have = g_wp_cmd_rd != g_wp_cmd_wr;

	if (have) {
		*cmd = g_wp_cmd_q[g_wp_cmd_rd];
		*slot = g_slots[cmd->slot];
		g_wp_cmd_rd = (uint8_t)((g_wp_cmd_rd + 1U) % SP1_WP_CMD_Q_LEN);
	}
	k_spin_unlock(&g_usb_lock, key);
	return have;
}

static void run_wp_cmds(void)
{
	wp_cmd_t cmd;
	sp1_peq_profile_t slot;

	while (pop_wp_cmd(&cmd, &slot)) {
		if (cmd.kind == SP1_WP_CMD_SELECT) {
			g_prefs.active_slot = cmd.slot;
			remember_route();
			continue;
		}
		k_spinlock_key_t key = k_spin_lock(&g_usb_lock);
		const float floor_db = sp1_match_floor_for(g_slots, 4U);
		const sp1_peq_profile_t active = sp1_walkplay_hid_state()->live;

		k_spin_unlock(&g_usb_lock, key);
		if (sp1_audio_set_match_floor(floor_db, &active)) apply_volume();
		(void)sp1_nvs_save_slot(cmd.slot, &slot);
	}
}

static bool take_pending(atomic_t *dirty, const bool *pending, bool *out)
{
	if (atomic_get(dirty) == 0) return false;
	k_spinlock_key_t key = k_spin_lock(&g_usb_lock);

	*out = *pending;
	atomic_set(dirty, 0);
	k_spin_unlock(&g_usb_lock, key);
	return true;
}

// what the usb callbacks left behind
static void run_usb_changes(uint32_t now)
{
	bool on;

	if (atomic_get(&g_dirty_apply_prof) != 0) {
		k_spinlock_key_t key = k_spin_lock(&g_usb_lock);
		const sp1_peq_profile_t prof = g_pending_prof;

		atomic_set(&g_dirty_apply_prof, 0);
		k_spin_unlock(&g_usb_lock, key);
		sp1_audio_set_peq_profile(&prof);
		apply_volume();
	}
	if (take_pending(&g_dirty_bypass, &g_pending_bypass, &on)) set_bypass(on);
	if (take_pending(&g_dirty_gain, &g_pending_high_gain, &on)) {
		g_prefs.high_gain = on;
		g_hp_minus6_stale = true;
		apply_volume();
	}
	if (take_pending(&g_dirty_class_h, &g_pending_class_h, &on)) {
		g_prefs.class_h_adaptive = on;
		(void)sp1_cs42l42_set_class_h(on);
	}
	if (atomic_get(&g_dirty_vol) != 0) {
		k_spinlock_key_t key = k_spin_lock(&g_usb_lock);
		atomic_val_t kind = atomic_set(&g_dirty_vol, 0);

		if ((kind & 1) != 0) g_prefs.vol_q8 = g_pending_vol_q8;
		g_muted = sp1_usb_mute((unsigned)kind, g_pending_vol_q8, g_muted, g_pending_muted);
		k_spin_unlock(&g_usb_lock, key);
		apply_volume();
		sp1_ui_notify_volume(now);
	}
}

static void poll_jack(void)
{
	const bool prev_hp = g_hp_inserted;
	const bool prev_det_valid = g_hp_det_valid;

	if (!sp1_cs42l42_is_online()) {
		g_hp_det_polls = 0;
		g_hp_det_valid = false;
		g_hp_inserted = false;
	} else if (sp1_cs42l42_poll_plug_inserted(&g_hp_inserted) == 0) {
		if (!g_hp_det_valid && ++g_hp_det_polls >= 3U) g_hp_det_valid = true;
	}
	if (g_hp_inserted == prev_hp && g_hp_det_valid == prev_det_valid) return;
	if (g_hp_inserted && !prev_hp) {
		g_hp_minus6_stale = true;
		if (sp1_plug_leaves_bt(bt_output(), prev_det_valid)) leave_bt();
		// plug-insertion safety cap: prevent ear-splitting blasts on sensitive iems
		if (get_vol_db() > (float)g_prefs.plug_cap_db) {
			g_prefs.vol_q8 = (int16_t)llroundf((float)g_prefs.plug_cap_db * 256.0f);
		}
	}
	apply_volume();
}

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
	float boot_floor = sp1_match_floor_for(g_slots, 4U);

	(void)sp1_cs42l42_init();
	(void)sp1_tas2505_init();
	// let cs42l42 mclk/bclk settle before starting i2s slave rx
	k_msleep(5);
	(void)sp1_hcd_init(NULL);
	(void)sp1_cybt_init();
	sp1_cybt_set_tg_cbs(cybt_tg_media_cb, cybt_tg_vol_cb, phone_vol_cb);
	{
		cybt_bond_t bond;

		if (sp1_nvs_load_bt_bond(&bond) == 0) {
			sp1_cybt_load_bond(&bond);
		}
		for (uint8_t i = 0U; i < 2U; ++i) {
			uint8_t rec[CYBT_PEER_LEN];

			if (sp1_nvs_load_peer(i, rec) == 0) (void)sp1_cybt_load_peer(i, rec);
		}
		const uint8_t *headset = cybt_headset(sp1_cybt_ctx());

		if (headset) memcpy(g_bt_peer, headset, sizeof(g_bt_peer));
	}
	(void)sp1_audio_init(g_prefs.usb_mode);
	(void)sp1_audio_set_match_floor(boot_floor, NULL);
	sp1_audio_set_atmos_target((sp1_atmos_target_t)g_prefs.atmos_target);
	sp1_audio_set_spatial_mode((sp1_spatial_mode_t)g_prefs.spatial_mode);
	sp1_audio_set_loudness_ref_spl(g_prefs.loudness_ref_spl_db);
	sp1_audio_set_loudness_mode((sp1_loudness_mode_t)g_prefs.loudness_mode);
	sp1_audio_set_adaptive(g_prefs.adaptive);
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
	sp1_hcd_set_busy(hcd_busy);

	for (;;) {
		uint32_t now = k_uptime_get_32();
		bool streaming = audio_live();

		sp1_safety_wdt_feed_all();
		// flash work stalls the core for milliseconds and the loader reads the image in place
		sp1_hcd_lock(hcd_busy());

		if ((last_reinit_ms == 0U || (now - last_reinit_ms) >= 1000U) &&
		    sp1_audio_begin_reinit()) {
			last_reinit_ms = now;
			g_hp_det_valid = false;
			g_hp_det_polls = 0;
			g_hp_inserted = false;
			g_hp_minus6_stale = true;
			(void)sp1_cs42l42_init();
			(void)sp1_tas2505_init();
			(void)sp1_cs42l42_set_class_h(g_prefs.class_h_adaptive);
			sp1_audio_end_reinit();
			apply_volume();
		}

		if (!streaming && !sp1_cybt_loading()) run_wp_cmds();
		run_usb_changes(now);
		// defer nvs flash erases while streaming or booting the bt controller
		if (!streaming && !sp1_cybt_loading() && atomic_cas(&g_dirty_prefs, 1, 0)) {
			(void)sp1_nvs_save_prefs(&g_prefs);
		}

		poll_jack();
		sp1_ui_poll(now);
		sp1_cybt_poll();
		if (sp1_cybt_take_vol_sync_dirty()) apply_volume_ex(g_bt_last_pct == 0xFFU);
		follow_link();
		follow_input();
		sp1_cybt_set_delay(sp1_phone_delay((sp1_output_mode_t)g_route));
		// persist newly paired bonds immediately so power loss while streaming keeps them
		if (!sp1_cybt_loading()) {
			for (uint8_t i = 0U; i < 2U; ++i) {
				const uint8_t *rec = sp1_cybt_take_dirty_peer(i);

				if (rec) (void)sp1_nvs_save_peer(i, rec);
			}
		}
		if (!streaming && !sp1_cybt_loading()) {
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
