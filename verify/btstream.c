#include "../fw/src/btstream.h"
#include "random.h"

#include <math.h>

// one player: packets arrive with jitter and loss, 64 frame blocks leave every 4/3 ms
static sp1_btstream_t s;
static uint8_t packet[1600];
static int bad;

static int16_t tone(uint32_t ts) { return (int16_t)lrintf(12000.0f * sinf(6.2831853f * (float)(ts % 441U) / 441.0f)); }

static void decode(sp1_btstream_t *b, const sp1_btrec_t *rec, const uint8_t *payload)
{
	int16_t pcm[2 * SP1_BT_LONGEST];
	uint32_t ts;

	assert(rec->len >= 4U);
	memcpy(&ts, payload, 4);
	if (bad) {
		--bad;
		return;
	}
	for (uint32_t i = 0; i < rec->frames; ++i) pcm[2 * i] = pcm[2 * i + 1] = tone(ts + i);
	sp1_bt_pcm(b, pcm, rec->frames, 2);
}

typedef struct {
	uint32_t hz, frames;
	double ppm, jitter;       // seconds of arrival spread
	double loss;              // probability per packet
	bool air;                 // loss shows only in the rtp clock
	bool stuck;               // sender never advances the rtp clock
	double hole, hole_at;     // seconds of nothing, packets come late in a burst
	bool drop_hole;           // or never
	double seconds;
	double swing;             // slow wander of the arrival, either way
	uint16_t bytes;           // of one packet, 600 when not given
} plan_t;

typedef struct {
	uint32_t least, most, xoff, used;
	double step, silence, start, ppm, reach;
} result_t;

static result_t play(const plan_t *p)
{
	result_t r = {.least = UINT32_MAX};
	const double dt = 64.0 / 48000.0;
	double next = 0, tick = 0, last = 0;
	unsigned turn = 0;
	uint32_t ts = 7000, sent = 0;
	uint16_t seq = 65500;
	float prev = 0;

	memset(&s, 0, sizeof(s));
	sp1_btstream_init(&s);
	for (double t = 0; t < p->seconds; t += dt) {
		while (next <= t) {
			const double made = sent * p->frames / (p->hz * (1 + p->ppm * 1e-6));
			const bool lost = sent > 20 && (rnd() % 100000U) < p->loss * 100000;
			sp1_btrec_t rec = {.ts = p->stuck ? 5U : ts, .len = p->bytes ? p->bytes : 600, .frames = (uint16_t)p->frames, .seq = seq,
			                   .codec = 2, .rate = p->hz == 44100U ? 1 : 2, .flags = sent == 0};
			uint8_t body[1536] = {0};

			memcpy(body, &ts, 4);
			const bool in_hole = p->hole > 0 && made >= p->hole_at && made < p->hole_at + p->hole;

			if (!lost && !(in_hole && p->drop_hole) && !sp1_jitter_put(&s.jitter, &rec, body)) ++s.count.overflows;
			if (s.jitter.used >= SP1_BT_XOFF) ++r.xoff;
			if (s.jitter.used > r.used) r.used = s.jitter.used;
			ts += p->frames;
			if (!((lost || (in_hole && p->drop_hole)) && p->air)) ++seq;
			++sent;
			const double when = sent * p->frames / (p->hz * (1 + p->ppm * 1e-6));
			double late = p->jitter * (rnd() % 1000U) * 1e-3 + p->swing * (1 + sin(when * 0.785));

			if (p->hole > 0 && !p->drop_hole && when >= p->hole_at && when < p->hole_at + p->hole) late = p->hole_at + p->hole - when;
			next = fmax(last, when + late);
			last = next;
		}
		while (sp1_bt_step(&s, packet, decode)) {}
		if (++turn % 4 == 0) sp1_bt_sample(&s);
		if (t >= tick) {
			sp1_bt_tick(&s);
			tick += 0.25;
			// after the first minute, while the queue swings by 25 ms
			if (t > 60) r.reach = fmax(r.reach, fabs(s.rate.ppm));
		}
		float out[128];
		const size_t got = sp1_bt_pull(&s, out, 64);

		if (got && r.start == 0) r.start = t;
		if (r.start == 0) continue;
		for (size_t i = 0; i < 64; ++i) {
			const float x = i < got ? out[2 * i] : 0.0f;

			r.step = fmax(r.step, fabsf(x - prev));
			prev = x;
		}
		if (got < 64) r.silence += dt;
		if (t > r.start + 1 && s.play && !s.ending) {
			if (s.fifo.level < r.least) r.least = s.fifo.level;
			if (sp1_bt_buffered(&s) > r.most) r.most = sp1_bt_buffered(&s);
		}
	}
	r.ppm = s.rate.ppm;
	return r;
}

static void show(const char *name, const result_t *r)
{
	printf("  %-26s start %.0f ms, least queued %u, step %.3f, silent %.0f ms, ppm %+.0f, losses %u, "
	       "rebuffers %u, underruns %u, overflows %u\n", name, r->start * 1e3, r->least, r->step, r->silence * 1e3, r->ppm,
	       s.count.losses, s.count.rebuffers, s.count.underruns, s.count.overflows);
}

static void rings(void)
{
	static sp1_jitter_t j;
	uint8_t in[1536], back[1536];
	sp1_btrec_t rec, got;
	unsigned pending = 0;
	uint8_t first = 0, next = 0;

	for (unsigned i = 0; i < 200000; ++i) {
		if (rnd() & 1) {
			const uint16_t len = (uint16_t)(rnd() % 1537U);

			memset(in, next, sizeof(in));
			rec = (sp1_btrec_t){.len = len, .frames = 128, .seq = next};
			const bool room = sizeof(rec) + len <= SP1_BT_JITTER - j.used;

			assert(sp1_jitter_put(&j, &rec, in) == room);
			if (room) ++next, ++pending;
		} else if (sp1_jitter_peek(&j, &got)) {
			sp1_jitter_take(&j, back);
			assert(pending-- && got.seq == first);
			for (unsigned k = 0; k < got.len; ++k) assert(back[k] == first);
			++first;
		} else {
			assert(!pending);
		}
		assert(j.used <= SP1_BT_JITTER && j.frames == pending * 128U);
	}
}

static void clock_gaps(void)
{
	sp1_bttime_t t = {0};
	sp1_btrec_t r = {.frames = 1024, .seq = 65534, .ts = UINT32_MAX - 3000};

	assert(!sp1_bt_gap(&t, &r, true));
	for (int i = 0; i < 12; ++i) {
		++r.seq, r.ts += 1024;
		assert(!sp1_bt_gap(&t, &r, false));
	}
	// lost over the air, the controller never saw it
	++r.seq, r.ts += 3 * 1024;
	assert(sp1_bt_gap(&t, &r, false) == 2048);
	// dropped on the wire
	r.seq = (uint16_t)(r.seq + 2), r.ts += 2 * 1024;
	assert(sp1_bt_gap(&t, &r, false) == 1024);
	// clock jumped back, resync without a gap
	++r.seq, r.ts -= 500000;
	assert(!sp1_bt_gap(&t, &r, false));
	// a clock that stopped proving itself falls back to counting packets
	r.seq = (uint16_t)(r.seq + 3), r.ts += 77;
	assert(sp1_bt_gap(&t, &r, false) == 2048);
	r.seq = (uint16_t)(r.seq + 5000);
	assert(!sp1_bt_gap(&t, &r, false));
}

int main(void)
{
	rings();
	clock_gaps();
	// a 100 hz tone at 12000 moves 0.0048 per sample at 48 khz, a click would stand out
	const double smooth = 0.012;
	result_t r;

	for (unsigned k = 0; k < 4; ++k) {
		const plan_t p = {.hz = k & 1 ? 48000 : 44100, .frames = k & 2 ? 640 : 1024, .ppm = k & 1 ? 200 : -200, .jitter = 0.06, .seconds = 240};

		r = play(&p);
		show(k & 2 ? "sbc, 200 ppm, 60 ms" : "aac, 200 ppm, 60 ms", &r);
		assert(!s.count.losses && !s.count.rebuffers && !s.count.underruns && !s.count.overflows);
		assert(r.least > 960 && r.step < smooth && r.silence == 0 && r.start < 0.4);
	}
	for (int k = -1; k <= 1; k += 2) {
		r = play(&(plan_t){.hz = 44100, .frames = 1024, .ppm = 200 * k, .jitter = 0.002, .seconds = 240});
		show("aac, 200 ppm, steady air", &r);
		assert(fabs(r.ppm - 200 * k) < 60 && r.step < smooth && r.silence == 0);
	}
	r = play(&(plan_t){.hz = 44100, .frames = 1024, .swing = 0.025, .seconds = 240});
	show("aac, 25 ms wander", &r);
	assert(r.reach < 150 && !s.count.rebuffers && r.step < smooth && r.silence == 0);
	// the richest streams a phone sends, 60 ms early to 60 ms late, never hold the controller back
	static const struct { const char *name; uint32_t hz, frames; uint16_t bytes; } rich[] = {
		{"aac 256k, 60 ms swing", 44100, 1024, 743}, {"aac 320k, 60 ms swing", 44100, 1024, 929},
		{"sbc 328k, 60 ms swing", 44100, 640, 595}, {"sbc 345k, 60 ms swing", 48000, 640, 575},
	};
	for (unsigned i = 0; i < 8; ++i) {
		const double ppm = i & 4 ? 200 : -200;

		r = play(&(plan_t){.hz = rich[i & 3].hz, .frames = rich[i & 3].frames, .bytes = rich[i & 3].bytes, .ppm = ppm, .jitter = 0.01, .swing = 0.06, .seconds = 240});
		show(rich[i & 3].name, &r);
		printf("  %-26s most queued %u B\n", "", r.used);
		assert(!r.xoff && !s.count.losses && !s.count.rebuffers && !s.count.underruns && !s.count.overflows);
		assert(r.least > 960 && r.used < SP1_BT_XON && r.silence == 0 && r.step < smooth);
	}
	// everything a stall held back may come at once, half a second of it still fits
	for (unsigned ms = 200; ms <= 500; ms += 100) {
		r = play(&(plan_t){.hz = 44100, .frames = 640, .bytes = 595, .hole = ms * 1e-3, .hole_at = 5, .seconds = 12});
		printf("  sbc 328k, %u ms stall       most queued %u B, losses %u, rebuffers %u\n", ms, r.used, s.count.losses, s.count.rebuffers);
		assert(!s.count.overflows && !s.count.losses && !s.count.underruns && s.count.rebuffers <= 1);
	}
	r = play(&(plan_t){.hz = 44100, .frames = 1024, .jitter = 0.02, .loss = 0.02, .air = true, .seconds = 120});
	show("aac, 2% lost over the air", &r);
	assert(s.count.losses > 60 && !s.count.rebuffers && !s.count.underruns && r.step < smooth && r.silence == 0);
	r = play(&(plan_t){.hz = 48000, .frames = 640, .jitter = 0.02, .loss = 0.02, .stuck = true, .seconds = 120});
	show("sbc, 2% lost, dead clock", &r);
	assert(s.count.losses > 60 && !s.count.rebuffers && !s.count.underruns && r.step < smooth && r.silence == 0);
	r = play(&(plan_t){.hz = 44100, .frames = 1024, .hole = 0.15, .hole_at = 5, .drop_hole = true, .seconds = 10});
	show("150 ms lost", &r);
	assert(s.count.losses == 1 && !s.count.rebuffers && !s.count.underruns && r.silence == 0 && r.step < smooth);
	r = play(&(plan_t){.hz = 44100, .frames = 1024, .hole = 0.6, .hole_at = 5, .seconds = 10});
	show("600 ms stall", &r);
	assert(s.count.rebuffers == 1 && !s.count.underruns && r.step < smooth && r.silence > 0.2 && r.silence < 0.6);
	// two links share the radio: bursts as late as the queue and its tail are long only shift the sound
	for (unsigned ms = 200; ms <= 300; ms += 10) {
		r = play(&(plan_t){.hz = 44100, .frames = 1024, .jitter = 0.01, .hole = ms * 1e-3, .hole_at = 5, .seconds = 12});
		if (ms == 250) show("250 ms late burst", &r);
		if (ms == 300) show("300 ms late burst", &r);
		assert(!s.count.rebuffers && !s.count.underruns && !s.count.losses && !s.count.overflows);
		assert(r.silence == 0 && r.step < smooth && sp1_bt_buffered(&s) < SP1_BT_TARGET + SP1_BT_TAIL + 1024U);
		// one bridge once the wait is longer than the queue above its low mark, a burst in mid stream is never thrown away
		assert(s.count.late == (ms * 441U / 10U > SP1_BT_TARGET - SP1_BT_LOW) && !s.count.trim);
	}
	// what never comes stops the sound once and leaves no extra delay behind
	for (unsigned ms = 290; ms <= 1150; ms += 86) {
		r = play(&(plan_t){.hz = 44100, .frames = 1024, .hole = ms * 1e-3, .hole_at = 5, .drop_hole = true, .air = ms & 1U, .seconds = 12});
		if (ms == 376) show("376 ms lost", &r);
		assert(s.count.rebuffers == (ms > 310) && !s.count.underruns && r.step < smooth);
		assert(r.silence < ms * 1e-3 + 0.05 && sp1_bt_buffered(&s) < SP1_BT_TARGET + SP1_BT_TAIL + 1024U);
	}
	r = play(&(plan_t){.hz = 44100, .frames = 1024, .hole = 5, .hole_at = 5, .drop_hole = true, .seconds = 20});
	show("pause for 5 s", &r);
	assert(s.count.rebuffers == 1 && !s.count.underruns && r.step < smooth && r.silence > 4.5 && r.silence < 5.3);

	// damaged frames are concealed and keep their time, a flush fades out
	memset(&s, 0, sizeof(s));
	sp1_btstream_init(&s);
	for (uint32_t i = 0; i < 13; ++i) {
		sp1_btrec_t rec = {.ts = i * 1024, .len = 4, .frames = 1024, .seq = (uint16_t)i, .codec = 2, .rate = 1, .flags = !i};
		assert(sp1_jitter_put(&s.jitter, &rec, (const uint8_t *)&rec.ts));
	}
	bad = 2;
	while (sp1_bt_step(&s, packet, decode)) {}
	assert(s.count.losses == 2 && s.play && sp1_bt_buffered(&s) == 13 * 1024);
	assert(!s.count.trim && !s.count.late);
	// what BT DIAG shows as con, every frame that was made up and no other
	assert(s.count.concealed == 2 * 1024);
	sp1_bt_flush(&s);
	while (sp1_bt_step(&s, packet, decode)) {}
	assert(s.ending && !s.jitter.used && s.fifo.level == SP1_BT_LOW + SP1_BT_TAIL);
	float out[128];
	unsigned blocks = 0;

	s.step = 1ULL << 32;
	while (sp1_bt_pull(&s, out, 64) == 64) ++blocks;
	assert(blocks == (SP1_BT_LOW + SP1_BT_TAIL) / 64 && fabsf(out[0]) < 0.03f && !s.count.underruns && !s.play);
	sp1_bt_step(&s, packet, decode);
	assert(!s.ending && !s.fifo.level);

	// variable aac subframe count (2048 then 3072) must start playback instead of deadlocking
	memset(&s, 0, sizeof(s));
	sp1_btstream_init(&s);
	s.primed = true;
	uint32_t vts = 0;
	for (uint32_t i = 0; i < 5; ++i) {
		const uint16_t frames = i == 0 ? 2048 : 3072;
		uint8_t body[900] = {0};
		sp1_btrec_t rec = {.ts = vts, .len = sizeof(body), .frames = frames, .seq = (uint16_t)i,
		                   .codec = 2, .rate = 1, .flags = !i};
		memcpy(body, &vts, 4);
		assert(sp1_jitter_put(&s.jitter, &rec, body));
		vts += frames;
	}
	for (int k = 0; k < 4; ++k) sp1_bt_step(&s, packet, decode);
	assert(s.play && s.fifo.level == 2048 && s.held);

	// a burst at the start loses its oldest packets, every frame of them is counted once and the count outlives the stream
	memset(&s, 0, sizeof(s));
	sp1_btstream_init(&s);
	for (uint32_t i = 0; i < 20; ++i) {
		sp1_btrec_t rec = {.ts = i * 1024, .len = 4, .frames = 1024, .seq = (uint16_t)i, .codec = 2, .rate = 1, .flags = !i};
		assert(sp1_jitter_put(&s.jitter, &rec, (const uint8_t *)&rec.ts));
	}
	while (sp1_bt_step(&s, packet, decode)) {}
	assert(s.play && s.count.trim == 7 * 1024 && sp1_bt_buffered(&s) == 13 * 1024 && !s.count.losses);
	// nothing more comes: one late packet, one tail, then one rebuffer
	s.step = 1ULL << 32;
	while (sp1_bt_pull(&s, out, 64) == 64) {
		while (sp1_bt_step(&s, packet, decode)) {}
	}
	assert(s.count.late == 1 && s.count.rebuffers == 1 && s.count.concealed == SP1_BT_TAIL);
	sp1_btstream_init(&s);
	assert(s.count.late == 1 && s.count.trim == 7 * 1024);
	puts("bt stream: PASS");
	return 0;
}
