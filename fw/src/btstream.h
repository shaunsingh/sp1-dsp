#ifndef SP1_BTSTREAM_H
#define SP1_BTSTREAM_H

#include "btasrc.h"
#include "btrate.h"
#include "bytes.h"
#include "hot.h"

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

// one thread writes, the audio thread preempts it and only pulls
#ifndef SP1_BT_LOCK
#define SP1_BT_LOCK() 0U
#define SP1_BT_UNLOCK(key) ((void)(key))
#endif

// at 328 kbit/s sbc the ring holds 9.7 KB of the target and 60 ms of phone wander 2.5 KB more, so only half a second of backlog holds the controller
#define SP1_BT_JITTER   24576U
#define SP1_BT_XOFF     20480U
#define SP1_BT_XON      14336U
#define SP1_BT_FIFO     4096U
#define SP1_BT_FILL     3072U
#define SP1_BT_STEP     1024U
#define SP1_BT_TARGET   BTRATE_TARGET
#define SP1_BT_LOW      960U
#define SP1_BT_FADE     240U
#define SP1_BT_TAIL     1440U
#define SP1_BT_MIRROR   480U
#define SP1_BT_LONGEST  3072U
// the most that can be missing while the queue and its tail still play
#define SP1_BT_REBUFFER (SP1_BT_TARGET + SP1_BT_TAIL + SP1_BT_LONGEST)

typedef struct {
	uint32_t ts;
	uint16_t len, frames, seq;
	uint8_t codec, rate, flags, pad[3];
} sp1_btrec_t;

typedef struct {
	uint8_t data[SP1_BT_JITTER];
	uint32_t rd, used, frames;
} sp1_jitter_t;

// media time across packets, frames to fill in before this one
typedef struct {
	uint32_t ts;
	uint16_t seq, frames;
	uint8_t trust;
	bool have;
} sp1_bttime_t;

typedef struct {
	uint32_t losses, gaps, concealed, rebuffers, underruns, overflows;
	uint32_t late, trim; // bridges begun, frames a burst at the start had too many
} sp1_btcount_t;

typedef struct {
	btasrc fifo;
	int16_t plane[2][SP1_BT_FIFO];
	uint64_t step;
	btrate rate;
	uint32_t hz;
	uint32_t sum, samples;
	volatile bool play;
	bool primed, finish, ending, held;
	uint32_t lost;
	uint32_t bridge; // frames played in place of a packet that is late
	uint32_t anchor, mirror, fade;
	sp1_bttime_t time;
	sp1_btcount_t count;
	sp1_jitter_t jitter;
	sp1_btrec_t rec;
} sp1_btstream_t;

// writes rec->frames or fewer through sp1_bt_write, anything missing is concealed
typedef void (*sp1_btdecode_fn)(sp1_btstream_t *s, const sp1_btrec_t *rec, const uint8_t *payload);

static inline void sp1_jitter_copy(sp1_jitter_t *j, uint32_t at, void *buf, size_t n, bool in)
{
	at %= SP1_BT_JITTER;
	const size_t first = n < SP1_BT_JITTER - at ? n : SP1_BT_JITTER - at;

	if (in) {
		sp1_bytes(j->data + at, buf, first);
		sp1_bytes(j->data, (uint8_t *)buf + first, n - first);
	} else {
		sp1_bytes(buf, j->data + at, first);
		sp1_bytes((uint8_t *)buf + first, j->data, n - first);
	}
}

static inline bool sp1_jitter_put(sp1_jitter_t *j, const sp1_btrec_t *rec, const uint8_t *payload)
{
	if (sizeof(*rec) + rec->len > SP1_BT_JITTER - j->used) return false;
	sp1_btrec_t copy = *rec;

	sp1_jitter_copy(j, j->rd + j->used, &copy, sizeof(copy), true);
	sp1_jitter_copy(j, j->rd + j->used + sizeof(copy), (uint8_t *)(uintptr_t)payload, rec->len, true);
	j->used += (uint32_t)sizeof(copy) + rec->len;
	j->frames += rec->frames;
	return true;
}

static inline bool sp1_jitter_peek(sp1_jitter_t *j, sp1_btrec_t *rec)
{
	if (!j->used) return false;
	sp1_jitter_copy(j, j->rd, rec, sizeof(*rec), false);
	return true;
}

static inline void sp1_jitter_take(sp1_jitter_t *j, uint8_t *payload)
{
	sp1_btrec_t rec;

	if (!sp1_jitter_peek(j, &rec)) return;
	if (payload) sp1_jitter_copy(j, j->rd + (uint32_t)sizeof(rec), payload, rec.len, false);
	j->rd = (j->rd + (uint32_t)sizeof(rec) + rec.len) % SP1_BT_JITTER;
	j->used -= (uint32_t)sizeof(rec) + rec.len;
	j->frames -= rec.frames;
}

// the rtp clock also shows packets lost over the air, but some phones do not count it in samples
static inline uint32_t sp1_bt_gap(sp1_bttime_t *t, const sp1_btrec_t *rec, bool start)
{
	const uint16_t missed = (uint16_t)(rec->seq - t->seq);
	const uint32_t ahead = rec->ts - t->ts;
	uint32_t gap = 0U;

	if (t->have && !start) {
		if (!missed && !ahead) {
			if (t->trust < 8U) ++t->trust;
		} else if (t->trust >= 8U && ahead && ahead <= 48000U) {
			gap = ahead;
		} else {
			if (missed && missed <= 64U) gap = (uint32_t)missed * t->frames;
			if (ahead != gap) t->trust = 0U;
		}
	}
	if (start) t->trust = 0U;
	t->have = true;
	t->seq = (uint16_t)(rec->seq + 1U);
	t->ts = rec->ts + rec->frames;
	// fragments of one frame carry their length on the last
	if (rec->frames) t->frames = rec->frames;
	return gap;
}

static inline void sp1_btstream_init(sp1_btstream_t *s)
{
	const sp1_btcount_t count = s->count;

	memset(s, 0, sizeof(*s));
	s->count = count;
	s->fifo.plane[0] = s->plane[0];
	s->fifo.plane[1] = s->plane[1];
	s->fifo.capacity = SP1_BT_FIFO;
	s->mirror = SP1_BT_TAIL;
	s->fade = SP1_BT_FADE;
}

static inline uint32_t sp1_bt_buffered(const sp1_btstream_t *s)
{
	return s->jitter.frames + s->fifo.level + s->lost + (s->held ? s->rec.frames : 0U);
}

// the last frames played backwards join without a step, then fade out
static inline int32_t sp1_bt_mirror(const sp1_btstream_t *s, unsigned ch)
{
	if (s->mirror >= SP1_BT_TAIL) return 0;
	const uint32_t m = s->mirror % (2U * SP1_BT_MIRROR);
	const uint32_t back = m < SP1_BT_MIRROR ? m : 2U * SP1_BT_MIRROR - 1U - m;
	const int32_t x = s->plane[ch][(s->anchor - 1U - back) % SP1_BT_FIFO];

	return x * (int32_t)(SP1_BT_TAIL - s->mirror) / (int32_t)SP1_BT_TAIL;
}

// interleaved stereo or one channel, null conceals
static inline size_t sp1_bt_write(sp1_btstream_t *s, const int16_t *pcm, size_t n, unsigned channels)
{
	unsigned key = SP1_BT_LOCK();
	const uint32_t room = SP1_BT_FIFO - s->fifo.level;
	uint32_t tail = (s->fifo.head + s->fifo.level) % SP1_BT_FIFO;

	SP1_BT_UNLOCK(key);
	if (n > room) n = room;
	size_t i = 0;

	// nothing to blend, which is every block of a healthy stream
	if (pcm && channels == 2U && !s->fade) {
		while (i < n) {
			const size_t run = n - i < SP1_BT_FIFO - tail ? n - i : SP1_BT_FIFO - tail;
			int16_t *l = s->plane[0] + tail, *r = s->plane[1] + tail;
			const int16_t *x = pcm + 2U * i, *const end = x + 2U * run;

			for (; x != end; x += 2) {
				*l++ = x[0];
				*r++ = x[1];
			}
			i += run;
			tail = (tail + (uint32_t)run) % SP1_BT_FIFO;
		}
	}
	for (; i < n; ++i) {
		for (unsigned ch = 0; ch < 2U; ++ch) {
			int32_t x = pcm ? pcm[i * channels + (channels > 1U ? ch : 0U)] : sp1_bt_mirror(s, ch);

			if (pcm && s->fade) {
				const int32_t old = (int32_t)s->fade;

				x = (x * ((int32_t)SP1_BT_FADE - old) + sp1_bt_mirror(s, ch) * old) / (int32_t)SP1_BT_FADE;
			}
			s->plane[ch][tail] = (int16_t)x;
		}
		if (!pcm || s->fade) {
			if (s->mirror < SP1_BT_TAIL) ++s->mirror;
			if (pcm) --s->fade;
		}
		tail = (tail + 1U) % SP1_BT_FIFO;
	}
	key = SP1_BT_LOCK();
	s->fifo.level += (uint32_t)n;
	SP1_BT_UNLOCK(key);
	return n;
}

static inline void sp1_bt_conceal(sp1_btstream_t *s, size_t n, bool first)
{
	if (first) {
		const unsigned key = SP1_BT_LOCK();

		s->anchor = s->fifo.head + s->fifo.level + SP1_BT_FIFO;
		SP1_BT_UNLOCK(key);
		// too little written since a restart, older frames are from another place
		s->mirror = s->play || s->fifo.level >= SP1_BT_MIRROR ? 0U : SP1_BT_TAIL;
	}
	s->count.concealed += (uint32_t)sp1_bt_write(s, NULL, n, 2U);
	s->fade = SP1_BT_FADE;
}

// an underrun ends the stream from the audio thread, never restart over that
static inline void sp1_bt_go(sp1_btstream_t *s)
{
	if (!s->ending) s->play = true;
}

// fade out after what is queued, then wait for a full buffer again
static inline void sp1_bt_end(sp1_btstream_t *s)
{
	s->held = false;
	if (!s->play) {
		s->lost = 0U;
		s->ending = true;
		return;
	}
	sp1_bt_conceal(s, 0U, true);
	s->lost = SP1_BT_TAIL;
	s->finish = true;
}

// drop everything queued and fade out what is audible, a new stream starts clean
static inline void sp1_bt_flush(sp1_btstream_t *s)
{
	s->jitter.rd = s->jitter.used = s->jitter.frames = 0U;
	s->time.have = false;
	if (s->ending) return;
	const unsigned key = SP1_BT_LOCK();

	if (s->fifo.level > SP1_BT_LOW) s->fifo.level = SP1_BT_LOW;
	SP1_BT_UNLOCK(key);
	sp1_bt_end(s);
}

// packets make the queue a sawtooth, sample it evenly and steer on the mean
static inline void sp1_bt_sample(sp1_btstream_t *s)
{
	s->sum += sp1_bt_buffered(s);
	++s->samples;
}

static inline void sp1_bt_tick(sp1_btstream_t *s)
{
	const bool hold = !s->play || s->ending || s->lost || s->bridge;
	const uint32_t level = s->samples ? s->sum / s->samples : sp1_bt_buffered(s);
	const uint64_t step = btrate_tick(&s->rate, s->hz, level, hold);

	s->sum = s->samples = 0U;
	const unsigned key = SP1_BT_LOCK();

	s->step = step;
	SP1_BT_UNLOCK(key);
}

// one unit of work, false when there is nothing to do until more arrives or plays out
static inline bool sp1_bt_step(sp1_btstream_t *s, uint8_t *packet, sp1_btdecode_fn decode)
{
	if (s->ending) {
		if (s->play) return false;
		s->ending = s->finish = s->primed = s->held = false;
		s->lost = s->bridge = 0U;
		// whatever was missed is over, the next packet starts a timeline of its own
		s->time.have = false;
		s->fifo.level = 0U;
		memset(s->fifo.history, 0, sizeof(s->fifo.history));
		s->mirror = SP1_BT_TAIL;
		s->fade = SP1_BT_FADE;
	}
	if (!s->primed) {
		// large sbc packets fill the ring before they add up to the target, the decoded queue holds the rest
		if (s->jitter.frames < SP1_BT_TARGET - SP1_BT_FILL && s->jitter.used < SP1_BT_XOFF) return false;
		sp1_btrec_t rec;

		// a burst at the start would stay as extra delay for minutes
		while (sp1_jitter_peek(&s->jitter, &rec) && s->jitter.frames - rec.frames >= SP1_BT_TARGET) {
			s->count.trim += rec.frames;
			sp1_jitter_take(&s->jitter, NULL);
			s->time.have = false;
		}
		s->rate.ema = 0.0f;
		s->primed = true;
	}
	if (!s->play && (sp1_bt_buffered(s) >= SP1_BT_TARGET || s->jitter.used >= SP1_BT_XOFF) &&
	    (s->fifo.level > SP1_BT_FILL - SP1_BT_STEP ||
	     (s->held && SP1_BT_FIFO - s->fifo.level < s->rec.frames))) s->play = true;
	if (s->lost) {
		if (s->fifo.level > SP1_BT_FILL) return false;
		const uint32_t n = s->lost < SP1_BT_STEP ? s->lost : SP1_BT_STEP;

		sp1_bt_conceal(s, n, false);
		s->lost -= n;
		if (s->finish && !s->lost) s->ending = true;
		return true;
	}
	if (!s->held) {
		if (!sp1_jitter_peek(&s->jitter, &s->rec)) {
			if (!s->play || s->fifo.level >= SP1_BT_LOW) return false;
			// a late burst joins the fading tail, only a tail that ran out makes it a stall
			if (s->bridge < SP1_BT_TAIL) {
				if (!s->bridge) ++s->count.late;
				sp1_bt_conceal(s, SP1_BT_FADE, !s->bridge);
				s->bridge += SP1_BT_FADE;
			} else {
				++s->count.rebuffers;
				s->ending = true;
			}
			return true;
		}
		const uint32_t hz = s->rec.rate == 1U ? 44100U : 48000U;

		if (hz != s->hz) {
			if (s->play || s->fifo.level) {
				sp1_bt_go(s);
				sp1_bt_end(s);
				return true;
			}
			s->hz = hz;
			s->rate = (btrate){0};
			sp1_bt_tick(s);
		}
		sp1_jitter_take(&s->jitter, packet);
		s->held = true;
		uint32_t gap = sp1_bt_gap(&s->time, &s->rec, (s->rec.flags & 1U) != 0U);

		gap = gap > s->bridge ? gap - s->bridge : 0U;
		s->bridge = 0U;
		if (gap) {
			++s->count.losses;
			++s->count.gaps;
			if (gap > SP1_BT_REBUFFER) {
				++s->count.rebuffers;
				sp1_bt_go(s);
				sp1_bt_end(s);
				return true;
			}
			sp1_bt_conceal(s, 0U, true);
			s->lost = gap;
			return true;
		}
	}
	if (s->fifo.level > SP1_BT_FILL || SP1_BT_FIFO - s->fifo.level < s->rec.frames) return false;
	s->held = false;
	s->lost = s->rec.frames;
	decode(s, &s->rec, packet);
	if (s->lost) {
		++s->count.losses;
		sp1_bt_conceal(s, 0U, true);
	}
	return true;
}

// decoder output, trims whatever exceeds the announced length
static inline void sp1_bt_pcm(sp1_btstream_t *s, const int16_t *pcm, size_t n, unsigned channels)
{
	if (n > s->lost) n = s->lost;
	s->lost -= (uint32_t)sp1_bt_write(s, pcm, n, channels);
}

// audio thread, the rest of dst is left alone
static inline size_t sp1_bt_pull(sp1_btstream_t *s, float *dst, size_t n)
{
	if (!s->play) return 0U;
	const size_t got = SP1_ICODE(btasrc_pull)(&s->fifo, s->step, dst, n);

	if (got < n) {
		if (!s->ending) {
			++s->count.underruns;
			s->ending = true;
		}
		s->play = false;
	}
	return got;
}

#endif
