#ifndef SP1_VISUAL_H
#define SP1_VISUAL_H

#include "btn.h"

#include <stdatomic.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

// four bands from bass to treble, one byte each, a byte step is 0.38 db and 255 is full scale
#define SP1_VISUAL_SILENT  96U   // -60 dbfs
#define SP1_VISUAL_SPAN    48    // 18 db from dark to full
#define SP1_VISUAL_REF_MIN 120
#define SP1_VISUAL_DECAY_MS 350U
#define SP1_VISUAL_BLANK_MS 1000U
#define SP1_VISUAL_FADE_MS 400U
#define SP1_VISUAL_GAP_MS  60U
#define SP1_VISUAL_CAP     160U  // through the gamma table this ends at 36 percent duty

typedef struct { float low, mid, last; } sp1_visual_tap_t;

static inline uint32_t sp1_visual_level(float power)
{
	uint32_t bits;

	memcpy(&bits, &power, sizeof(bits));
	// exponent and three bits of mantissa, a logarithm good enough for a led
	const int32_t level = (int32_t)(bits >> 20) - ((127 - 32) << 3);

	return level < 0 ? 0U : level > 255 ? 255U : (uint32_t)level;
}

// scale is the squared gain back to full scale, corners at 150, 800 and 3000 hz, the last one is a sum and a difference
// every fourth frame as an average, what folds down from above 6 khz still counts as treble
static inline uint32_t sp1_visual_measure(sp1_visual_tap_t *t, const float *lr, unsigned frames, float scale)
{
	float a = t->low, b = t->mid, last = t->last;
	float e0 = 0.0f, e1 = 0.0f, e2 = 0.0f, e3 = 0.0f;

	for (unsigned i = 0U; i + 3U < frames; i += 4U, lr += 8) {
		const float x = 0.125f * (lr[0] + lr[1] + lr[2] + lr[3] + lr[4] + lr[5] + lr[6] + lr[7]);

		a += 0.0755f * (x - a);
		b += 0.342f * (x - b);
		const float c = 0.5f * (x + last), d = x - c;

		last = x;
		e0 += a * a;
		e1 += (b - a) * (b - a);
		e2 += (c - b) * (c - b);
		e3 += d * d;
	}
	t->low = a;
	t->mid = b;
	t->last = last;
	scale *= 4.0f / (float)frames;
	return sp1_visual_level(e0 * scale) | sp1_visual_level(e1 * scale) << 8 |
	       sp1_visual_level(e2 * scale) << 16 | sp1_visual_level(e3 * scale) << 24;
}

// the loudest of each band stays until it is taken
static inline void sp1_visual_post(atomic_uint *box, uint32_t bands)
{
	unsigned was = atomic_load_explicit(box, memory_order_relaxed), next;

	do {
		next = 0U;
		for (unsigned i = 0U; i < 32U; i += 8U) {
			const unsigned x = was >> i & 255U, y = bands >> i & 255U;

			next |= (x > y ? x : y) << i;
		}
	} while (!atomic_compare_exchange_weak_explicit(box, &was, next, memory_order_relaxed, memory_order_relaxed));
}

typedef struct {
	uint32_t last_ms, quiet_ms, fade_ms;
	int32_t ref[4];   // level each band usually peaks at, 8 fraction bits
	uint32_t show[4]; // 16 fraction bits
	bool seen;
} sp1_visual_t;

// out runs from the bottom led to the top one, the strongest band at the bottom whichever it is
static inline void sp1_visual_step(sp1_visual_t *v, uint32_t bands, uint32_t now_ms, uint8_t out[4])
{
	uint32_t dt = now_ms - v->last_ms;

	v->last_ms = now_ms;
	if (!v->seen || dt > SP1_VISUAL_GAP_MS) {
		// something else had the leds, what piled up meanwhile is old
		*v = (sp1_visual_t){ .last_ms = now_ms, .seen = true,
				     .ref = { v->ref[0], v->ref[1], v->ref[2], v->ref[3] } };
		out[0] = out[1] = out[2] = out[3] = 0U;
		return;
	}
	bool quiet = true;

	v->fade_ms = v->fade_ms + dt < SP1_VISUAL_FADE_MS ? v->fade_ms + dt : SP1_VISUAL_FADE_MS;
	for (unsigned i = 0U; i < 4U; ++i) {
		const int32_t level = (int32_t)(bands >> (8U * i) & 255U);
		int32_t ref = v->ref[i];
		uint32_t norm = 0U;

		// up within a beat or two, down by 3 db a second, so quiet and loud passages both move
		if (level * 256 > ref) ref += (level * 256 - ref) * (int32_t)dt / 64;
		else ref -= 2 * (int32_t)dt;
		if (ref < SP1_VISUAL_REF_MIN * 256) ref = SP1_VISUAL_REF_MIN * 256;
		v->ref[i] = ref;
		if (level >= (int32_t)SP1_VISUAL_SILENT) {
			const int32_t top = ref / 256;
			const int32_t low = top - SP1_VISUAL_SPAN > (int32_t)SP1_VISUAL_SILENT ? top - SP1_VISUAL_SPAN : (int32_t)SP1_VISUAL_SILENT;

			quiet = false;
			if (level >= top) norm = 65536U;
			else if (level > low) norm = (uint32_t)(level - low) * 65536U / (uint32_t)(top - low);
		}
		const uint32_t fall = dt * 65536U / SP1_VISUAL_DECAY_MS;
		const uint32_t held = v->show[i] > fall ? v->show[i] - fall : 0U;

		v->show[i] = norm > held ? norm : held;
	}
	v->quiet_ms = quiet ? v->quiet_ms + dt : 0U;
	if (v->quiet_ms >= SP1_VISUAL_BLANK_MS) {
		v->quiet_ms = SP1_VISUAL_BLANK_MS;
		memset(v->show, 0, sizeof(v->show));
	}
	for (unsigned i = 0U; i < 4U; ++i)
		out[i] = sp1_led_gamma((v->show[i] >> 8) * SP1_VISUAL_CAP / 256U * v->fade_ms / SP1_VISUAL_FADE_MS);
	for (unsigned i = 1U; i < 4U; ++i) {
		for (unsigned j = i; j && out[j] > out[j - 1U]; --j) {
			const uint8_t up = out[j];

			out[j] = out[j - 1U];
			out[j - 1U] = up;
		}
	}
}

#endif
