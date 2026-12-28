#include "chain.h"
#include "hot.h"

#include <math.h>
#include <stddef.h>

static const sp1_controls_t *current(const sp1_chain_t *c) { return &c->mailbox.slots[c->mailbox.read]; }

static bool stereo_input(const sp1_chain_t *c, bool phone) { return phone || c->channels == 2U; }

void sp1_chain_init(sp1_chain_t *c)
{
	sp1_dsp_init(c->dsp);
	sp1_ahead_init(c->ahead);
	c->dsp->ahead = c->ahead;
	sp1_program_init(&c->program);
	sp1_spatial_init(c->spatial);
	c->mailbox.write = 1;
	c->mailbox.read = 2;
	atomic_store(&c->mailbox.middle, 0);
	if (c->atmos) sp1_atmos_init(c->atmos);
	c->seed = c->dsp->rng_state;
	c->quiet = 0U;
}

void sp1_chain_clear_bed(sp1_chain_t *c)
{
	sp1_zero((uint8_t *)c->atmos + offsetof(sp1_atmos_state_t, bq_lfe),
		 sizeof(*c->atmos) - offsetof(sp1_atmos_state_t, bq_lfe));
}

void sp1_chain_restart(sp1_chain_t *c)
{
	sp1_program_restart(&c->program);
	if (c->channels <= 2U) return;
	sp1_chain_clear_bed(c);
	c->atmos->last_l = c->atmos->last_r = 0.0f;
	c->atmos->xfade_off_l = c->atmos->xfade_off_r = 0.0f;
	c->atmos->lfe_current = c->atmos->lfe_gain_lin;
	c->atmos->lfe_remaining = 0;
	c->atmos->xfade_arm = false;
	c->atmos->xfade_pos = SP1_ATMOS_XFADE_FRAMES;
}

void sp1_chain_measure_lfe(sp1_chain_t *c)
{
	for (unsigned i = 0; i < SP1_ATMOS_TARGET_COUNT; ++i) {
		sp1_atmos_set_target(c->atmos, (sp1_atmos_target_t)i);
		c->lfe[i].db = c->atmos->lfe_gain_db;
		c->lfe[i].gain = c->atmos->lfe_gain_lin;
	}
}

static void apply_bed(sp1_chain_t *c, const sp1_controls_t *now, sp1_atmos_binaural_mode_t mode)
{
	sp1_atmos_state_t *a = c->atmos;

	if (a->mode != mode || a->target != now->target) {
		a->xfade_arm = true;
		a->xfade_pos = 0;
	}
	if (a->mode != mode) {
		if (mode == SP1_ATMOS_OFF) sp1_chain_clear_bed(c);
		a->mode = mode;
	}
	if (a->target != now->target) {
		a->target = now->target;
		a->lfe_gain_db = c->lfe[now->target].db;
		a->lfe_gain_lin = c->lfe[now->target].gain;
		a->lfe_step = (a->lfe_gain_lin - a->lfe_current) / SP1_ATMOS_XFADE_FRAMES;
		a->lfe_remaining = SP1_ATMOS_XFADE_FRAMES;
	}
	sp1_atmos_use_room(a, &now->room);
}

static void apply_input_gain(sp1_chain_t *c)
{
	const sp1_controls_t *now = current(c);
	sp1_input_t *in = &c->input;

	// a deferred profile still has the old bank playing, keep its headroom
	if (in->db < in->held_db &&
	    (c->profile_id != now->profile_id || sp1_input_fading(c->dsp, c->spatial, c->loud))) return;
	in->held_db = in->db;
	in->target = now->input_gain * c->program.gain;
}

void sp1_chain_set_seed(sp1_chain_t *c, uint32_t seed)
{
	if (!seed) return;
	c->seed = seed;
	if (c->dsp->rng_state) c->dsp->rng_state = seed;
}

// a zero xorshift state never moves, so the dithered kernel keeps its knee and adds exact zeros
static void set_dither(sp1_chain_t *c, bool on)
{
	if (on == (c->dsp->rng_state != 0U)) return;
	c->dsp->rng_state = on ? c->seed : 0U;
	c->dsp->rng_prev = 0U;
}

// the mono speaker folds binaural and upmix cues into comb notches, it gets the plain mix
static void apply_spatial(sp1_chain_t *c, const sp1_controls_t *now)
{
	sp1_spatial_set_mode(c->spatial, now->route == SP1_OUT_SPK ? SP1_SPATIAL_OFF : now->spatial);
	sp1_spatial_set_strength(c->spatial, now->strength);
}

void sp1_chain_switch_input(sp1_chain_t *c, bool phone)
{
	if (c->channels == 2U) return;
	if (!phone) {
		sp1_spatial_set_mode(c->spatial, SP1_SPATIAL_OFF);
		return;
	}
	c->spatial->last_l = c->spatial->last_r = 0.0f;
	apply_spatial(c, current(c));
}

void sp1_chain_take(sp1_chain_t *c, bool phone)
{
	const sp1_controls_t *fresh = sp1_controls_take(&c->mailbox);
	const sp1_controls_t *now = current(c);
	// a bed target fade runs the c renderer for a block, the peq crossfade waits for the next one
	const bool bed_fade = !stereo_input(c, phone) && (c->atmos->lfe_remaining || c->atmos->target != now->target);

	if (c->profile_id != now->profile_id) {
		if (!bed_fade) {
			c->profile_id = now->profile_id;
			sp1_dsp_apply_peq_profile(c->dsp, &now->bank);
		}
	} else if (fresh && c->dsp->bypass_target != fresh->bank.global_bypass) {
		sp1_dsp_set_bypass(c->dsp, fresh->bank.global_bypass);
	}
	if (!fresh) return;
	sp1_apply_tone(c->dsp, fresh);
	sp1_apply_loudness(c->loud, &fresh->loud);
	if (c->channels > 2U) apply_bed(c, fresh, fresh->route == SP1_OUT_SPK ? SP1_ATMOS_OFF : fresh->mode);
	if (stereo_input(c, phone)) apply_spatial(c, fresh);
	// bt requantizes to 16 bits, a 24-bit dither only adds noise there
	set_dither(c, fresh->route != SP1_OUT_BT_TX);
	c->ahead->ceiling = fresh->ceiling;
	if (fresh->adaptive != c->program.on) {
		sp1_program_init(&c->program);
		c->program.on = fresh->adaptive;
	}
	c->input.db = fresh->reserve_db;
	apply_input_gain(c);
}

bool sp1_chain_busy(const sp1_chain_t *c)
{
	return sp1_input_fading(c->dsp, c->spatial, c->loud) || c->dsp->tone_fade ||
	       c->dsp->digital_trim_rem || c->dsp->queued || c->input.current != c->input.target ||
	       c->dsp->digital_trim_target != current(c)->trim;
}

// a step over bt meets the amp of the headset on its way, a mute, the first sound after one and the wired outputs do not wait
static float slew_trim(sp1_chain_t *c, const sp1_controls_t *now)
{
	const bool jump = now->route != SP1_OUT_BT_TX || now->trim == 0.0f || c->dsp->digital_trim_cur == 0.0f || c->trim.gain == 0.0f;

	// a new reserve brings a trim that undoes it, only what is left of the two is a step
	if (!jump && now->input_gain != c->trim.gain) c->trim.cur *= c->trim.gain / now->input_gain;
	if (jump) {
		c->trim.cur = now->trim;
		c->trim.left = 0U;
	} else if (now->trim != c->trim.goal || now->input_gain != c->trim.gain) {
		c->trim.left = SP1_TRIM_BLOCKS;
		c->trim.step = (now->trim - c->trim.cur) / (float)SP1_TRIM_BLOCKS;
	}
	c->trim.goal = now->trim;
	c->trim.gain = now->input_gain;
	if (c->trim.left) c->trim.cur = --c->trim.left ? c->trim.cur + c->trim.step : c->trim.goal;
	return c->trim.cur;
}

static void follow_trim(sp1_chain_t *c)
{
	const sp1_controls_t *now = current(c);
	const float trim = sp1_output_trim(&c->net, &c->input, now->input_gain * c->program.gain, slew_trim(c, now));

	if (trim == c->dsp->digital_trim_target) return;
	// The headset tops out at 100%; return the unused reserve before the limiter
	if (trim > 1.0f) {
		c->dsp->digital_trim_target = trim;
		c->dsp->digital_trim_rem = SP1_XFADE_FRAMES;
		c->dsp->digital_trim_step = (trim - c->dsp->digital_trim_cur) / SP1_XFADE_FRAMES;
	} else {
		sp1_dsp_set_digital_trim(c->dsp, trim);
	}
}

void sp1_chain_shape(sp1_chain_t *c, float *lr, bool phone, bool meter)
{
	if (c->program.on && meter && sp1_program_update(&c->program, lr, c->channels > 2U ? 8.0f : 1.0f)) apply_input_gain(c);
	sp1_input_trim(&c->input, lr, SP1_BLOCK_FRAMES);
	follow_trim(c);
	if (stereo_input(c, phone) || c->spatial->xfade_pos < SP1_SPATIAL_XFADE_FRAMES)
		sp1_spatial_process_stereo_block(c->spatial, lr, lr, SP1_BLOCK_FRAMES);
}

static bool dither_floor(const int32_t *x)
{
	uint32_t over = 0U;
	for (unsigned i = 0; i < 2U * SP1_BLOCK_FRAMES; ++i) over |= (uint32_t)(x[i] + 2) > 4U;
	return !over;
}

void sp1_chain_emit(sp1_chain_t *c, const float *lr, int32_t *out, bool awake)
{
	sp1_dsp_process_unified(c->dsp, c->loud, lr, out, SP1_BLOCK_FRAMES);
	c->quiet = awake || !dither_floor(out) ? 0U : c->quiet + 1U;
}

void sp1_chain_end(sp1_chain_t *c)
{
	if (c->input.held_db != c->input.db) apply_input_gain(c);
}

void sp1_chain_block(sp1_chain_t *c, float *lr, int32_t *out, bool live)
{
	sp1_chain_take(c, false);
	const bool awake = live || sp1_chain_busy(c);

	if (awake || !sp1_chain_gated(c)) {
		sp1_chain_shape(c, lr, false, live);
		sp1_chain_emit(c, lr, out, awake);
	} else {
		sp1_zero(out, 2U * SP1_BLOCK_FRAMES * sizeof(*out));
	}
	sp1_chain_end(c);
}

static float live_peak_db(const sp1_panel_t *p) { return p->ctl.bank.global_bypass ? 0.0f : p->ctl.bank.peak_db; }

void sp1_panel_publish(sp1_panel_t *p)
{
	const float base = sp1_input_reserve_with_floor(live_peak_db(p), p->match_floor_db, &p->ctl.loud);
	const float reserve = base + sp1_tone_reserve(sp1_dsp_get_tone_target_peak_db(&p->design), base, p->vol_db);

	if (reserve != p->ctl.reserve_db || p->ctl.input_gain == 0.0f) {
		p->ctl.reserve_db = reserve;
		p->ctl.input_gain = powf(10.0f, -reserve * 0.05f);
	}
	sp1_controls_publish(&p->chain->mailbox, &p->ctl);
}

// the room is designed here, so the audio thread only copies it
static void set_distance(sp1_panel_t *p, float distance)
{
	p->distance = distance;
	sp1_atmos_design_room(&p->ctl.room, p->ctl.target, p->custom ? 1.0f : p->distance, p->pair_dist);
	if (p->chain->channels == 2U && p->chain->atmos) sp1_atmos_use_room(p->chain->atmos, &p->ctl.room);
}

void sp1_panel_init(sp1_panel_t *p, sp1_chain_t *c)
{
	*p = (sp1_panel_t){ .chain = c };
	sp1_dsp_init(&p->design);
	p->ctl.trim = p->ctl.strength = 1.0f;
	p->ctl.ceiling = SP1_AHEAD_CEILING;
	p->ctl.mode = SP1_ATMOS_MID;
	for (unsigned i = 0; i < SP1_ATMOS_PAIR_COUNT; ++i) p->pair_dist[i] = SP1_ATMOS_MID;
	sp1_loudness_init(&p->ctl.loud, SP1_LOUDNESS_OFF, SP1_LOUDNESS_DEFAULT_REF_SPL_DB);
	*c->loud = p->ctl.loud;
	set_distance(p, 1.0f);
	sp1_panel_publish(p);
	c->input = (sp1_input_t){ p->ctl.input_gain, p->ctl.input_gain, p->ctl.reserve_db, p->ctl.reserve_db };
}

void sp1_panel_set_route(sp1_panel_t *p, uint8_t route)
{
	if (route == p->ctl.route) return;
	p->ctl.route = route;
	sp1_panel_publish(p);
}

void sp1_panel_set_spatial_mode(sp1_panel_t *p, sp1_spatial_mode_t mode)
{
	if (mode >= SP1_SPATIAL_MODE_COUNT) mode = SP1_SPATIAL_OFF;
	p->ctl.spatial = mode;
	sp1_panel_publish(p);
}

void sp1_panel_set_strength(sp1_panel_t *p, float strength, bool bed)
{
	if (!(strength >= 0.0f)) strength = 0.0f;
	else if (strength > 2.0f) strength = 2.0f;
	if (!bed) {
		p->ctl.strength = strength;
	} else {
		// the fader takes over from a fixed near or far
		if (p->ctl.mode != SP1_ATMOS_OFF && !p->custom) p->ctl.mode = SP1_ATMOS_MID;
		set_distance(p, strength);
	}
	sp1_panel_publish(p);
}

void sp1_panel_set_tone_db(sp1_panel_t *p, uint8_t idx, float gain_db)
{
	if (idx >= 3) return;
	sp1_dsp_set_tone_db(&p->design, idx, gain_db);
	if (p->ctl.tone_db[idx] == p->design.target_tone_db[idx]) return;
	p->ctl.tone_db[idx] = p->design.target_tone_db[idx];
	p->ctl.tone[idx] = p->design.target_tone_bq[idx];
	p->ctl.mask[idx] = p->design.tone_active_mask[idx];
	sp1_panel_publish(p);
}

bool sp1_panel_set_match_floor(sp1_panel_t *p, float floor_db, const sp1_peq_profile_t *active)
{
	floor_db = sp1_clamp_floor(floor_db);
	if (floor_db == p->match_floor_db) return false;
	p->match_floor_db = floor_db;
	if (active) {
		sp1_prepare_profile_with_floor(active, p->match_floor_db, &p->ctl.bank);
		++p->ctl.profile_id;
	}
	sp1_panel_publish(p);
	return true;
}

void sp1_panel_set_peq_profile(sp1_panel_t *p, const sp1_peq_profile_t *prof)
{
	if (!prof) return;
	sp1_prepare_profile_with_floor(prof, p->match_floor_db, &p->ctl.bank);
	++p->ctl.profile_id;
	sp1_panel_publish(p);
}

void sp1_panel_set_bypass(sp1_panel_t *p, bool bypass)
{
	p->ctl.bank.global_bypass = bypass;
	sp1_panel_publish(p);
}

void sp1_panel_set_digital_trim(sp1_panel_t *p, float linear_gain)
{
	if (!isfinite(linear_gain) || linear_gain < 0.0f) linear_gain = 0.0f;
	if (linear_gain == p->ctl.trim) return;
	p->ctl.trim = linear_gain;
	sp1_panel_publish(p);
}

void sp1_panel_set_ceiling(sp1_panel_t *p, float linear)
{
	if (linear == p->ctl.ceiling) return;
	p->ctl.ceiling = linear;
	sp1_panel_publish(p);
}

void sp1_panel_set_adaptive(sp1_panel_t *p, bool on)
{
	if (on == p->ctl.adaptive) return;
	p->ctl.adaptive = on;
	sp1_panel_publish(p);
}

void sp1_panel_set_loudness_mode(sp1_panel_t *p, sp1_loudness_mode_t mode)
{
	sp1_loudness_set_mode(&p->ctl.loud, mode);
	sp1_panel_publish(p);
}

void sp1_panel_set_loudness_ref_spl(sp1_panel_t *p, float ref_spl_db)
{
	sp1_loudness_set_ref_spl(&p->ctl.loud, ref_spl_db);
	sp1_panel_publish(p);
}

float sp1_panel_set_volume_db(sp1_panel_t *p, float target_db, bool bt)
{
	const float level_db = sp1_loudness_level_db(target_db, sp1_base_reserve(live_peak_db(p), p->match_floor_db), bt);

	if (fminf(0.0f, target_db) != p->vol_db || level_db != p->ctl.loud.volume_db) {
		p->vol_db = fminf(0.0f, target_db);
		sp1_loudness_update(&p->ctl.loud, level_db, NULL);
		sp1_panel_publish(p);
	}
	return p->ctl.loud.makeup_preamp_db;
}

void sp1_panel_set_atmos_mode(sp1_panel_t *p, sp1_atmos_binaural_mode_t mode)
{
	if ((unsigned)mode >= SP1_ATMOS_MODE_COUNT) mode = SP1_ATMOS_OFF;
	if (p->custom && mode != SP1_ATMOS_OFF) mode = SP1_ATMOS_MID;
	const bool fixed = p->ctl.mode == SP1_ATMOS_NEAR || p->ctl.mode == SP1_ATMOS_FAR;

	// mid leaves the distance to the fader, it only takes back a fixed near or far
	if (mode == SP1_ATMOS_NEAR || mode == SP1_ATMOS_FAR || (mode == SP1_ATMOS_MID && fixed))
		set_distance(p, (float)mode - (float)SP1_ATMOS_NEAR);
	p->ctl.mode = mode;
	if (p->chain->channels > 2U) {
		sp1_panel_publish(p);
	} else if (p->chain->atmos) {
		sp1_atmos_set_mode(p->chain->atmos, mode);
		sp1_atmos_use_room(p->chain->atmos, &p->ctl.room);
	}
}

void sp1_panel_set_atmos_target(sp1_panel_t *p, sp1_atmos_target_t target)
{
	if ((unsigned)target >= SP1_ATMOS_TARGET_COUNT) target = SP1_ATMOS_TARGET_DOLBY;
	p->ctl.target = target;
	if (p->chain->channels == 2U && p->chain->atmos) sp1_atmos_set_target(p->chain->atmos, target);
	// each target has its own room
	set_distance(p, p->distance);
	if (p->chain->channels > 2U) sp1_panel_publish(p);
}

void sp1_panel_set_atmos_custom(sp1_panel_t *p, const sp1_atmos_binaural_mode_t dist[SP1_ATMOS_PAIR_COUNT])
{
	p->custom = dist != NULL;
	for (unsigned i = 0; i < SP1_ATMOS_PAIR_COUNT; ++i) p->pair_dist[i] = dist ? dist[i] : SP1_ATMOS_MID;
	if (p->custom && (p->ctl.mode == SP1_ATMOS_NEAR || p->ctl.mode == SP1_ATMOS_FAR)) p->ctl.mode = SP1_ATMOS_MID;
	set_distance(p, p->distance);
	if (p->chain->channels > 2U) sp1_panel_publish(p);
}
