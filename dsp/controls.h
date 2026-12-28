#ifndef SP1_CONTROLS_H
#define SP1_CONTROLS_H

#include "atmos.h"
#include "loudness.h"
#include "peq.h"
#include "spatial.h"
#include <stdatomic.h>
#include <string.h>

// Main owns write, audio owns read. Only the middle slot changes hands
#define SP1_PENDING 4U
_Static_assert(ATOMIC_INT_LOCK_FREE == 2, "control exchange must be lock free");

typedef struct {
	sp1_peq_prepared_t bank;
	uint32_t profile_id;
	float tone_db[3];
	sp1_biquad_f32_t tone[3];
	uint8_t mask[3];
	sp1_loudness_state_t loud;
	float reserve_db, input_gain, trim, strength, ceiling;
	sp1_spatial_mode_t spatial;
	sp1_atmos_binaural_mode_t mode;
	sp1_atmos_room_t room;
	sp1_atmos_target_t target;
	uint8_t route;
	bool adaptive;
} sp1_controls_t;

typedef struct {
	sp1_controls_t slots[3];
	unsigned write, read;
	atomic_uint middle;
} sp1_mailbox_t;

static inline void sp1_controls_publish(sp1_mailbox_t *m, const sp1_controls_t *c)
{
	m->slots[m->write] = *c;
	m->write = atomic_exchange(&m->middle, m->write | SP1_PENDING) & ~SP1_PENDING;
}

static inline const sp1_controls_t *sp1_controls_take(sp1_mailbox_t *m)
{
	if (!(atomic_load(&m->middle) & SP1_PENDING)) return NULL;
	m->read = atomic_exchange(&m->middle, m->read) & ~SP1_PENDING;
	return &m->slots[m->read];
}

static inline void sp1_apply_tone(sp1_dsp_pipeline_t *p, const sp1_controls_t *c)
{
	if (!memcmp(p->target_tone_db, c->tone_db, sizeof(c->tone_db))) return;
	memcpy(p->target_tone_db, c->tone_db, sizeof(c->tone_db));
	memcpy(p->target_tone_bq, c->tone, sizeof(c->tone));
	if (p->tone_fade) return;
	memcpy(p->old_tone, p->tone_bq, sizeof(p->old_tone));
	memcpy(p->old_d1, p->tone_d1, sizeof(p->old_d1));
	memcpy(p->old_d2, p->tone_d2, sizeof(p->old_d2));
	memcpy(p->old_mask, p->tone_active_mask, sizeof(p->old_mask));
	p->old_tone_peak_db = sp1_dsp_get_tone_peak_db(p);
	p->tone_fade = SP1_XFADE_FRAMES;
	for (unsigned i = 0; i < 3; ++i) {
		if (p->tone_db[i] == c->tone_db[i]) continue;
		p->tone_db[i] = c->tone_db[i];
		p->tone_bq[i] = c->tone[i];
		p->tone_active_mask[i] = c->mask[i];
		memset(p->tone_d1[i], 0, sizeof(p->tone_d1[i]));
		memset(p->tone_d2[i], 0, sizeof(p->tone_d2[i]));
	}
}

static inline void sp1_apply_loudness(sp1_loudness_state_t *s, const sp1_loudness_state_t *c)
{
	const bool flat = c->mode == SP1_LOUDNESS_OFF || c->target_att_db <= 0.0f;

	// a bypass that stays one has nothing to glide
	if ((s->target_att_db != c->target_att_db || s->mode != c->mode) && !(s->bypass_active && flat)) {
		s->ramping = 1;
		s->bypass_active = 0;
	}
	s->mode = c->mode;
	s->volume_db = c->volume_db;
	s->ref_spl_db = c->ref_spl_db;
	s->target_att_db = c->target_att_db;
	s->ls_target = c->ls_target;
	s->hs_target = c->hs_target;
	s->peak_boost_db = c->peak_boost_db;
	s->makeup_preamp_db = c->makeup_preamp_db;
}

#endif
