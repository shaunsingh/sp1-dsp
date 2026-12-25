#ifndef SP1_CONSUMER_H
#define SP1_CONSUMER_H

#include <stdint.h>
#include <stdbool.h>

typedef struct {
	uint8_t held, count, queue[8];
} sp1_consumer_t;

static inline void sp1_cc_push(sp1_consumer_t *s, uint8_t mask, bool down)
{
	if (down) s->held |= mask;
	else s->held &= (uint8_t)~mask;
	// the newest release must survive a stalled endpoint
	if (s->count == sizeof(s->queue)) s->count--;
	s->queue[s->count++] = s->held;
}

static inline uint8_t sp1_cc_pop(sp1_consumer_t *s)
{
	uint8_t bits = s->queue[0];
	--s->count;
	for (uint8_t i = 0; i < s->count; ++i) s->queue[i] = s->queue[i + 1U];
	return bits;
}

#define SP1_CC_FF  0x08U
#define SP1_CC_REW 0x10U
#define SP1_CC_VOL_UP   0x20U
#define SP1_CC_VOL_DOWN 0x40U

typedef struct {
	uint8_t held;
	bool bt;
} sp1_scrub_t;

// release on original transport even if output changed mid-hold
static inline void sp1_scrub_set(sp1_scrub_t *s, uint8_t bit, bool bt,
				 int (*usb_hold)(uint8_t, bool), int (*bt_hold)(bool, bool))
{
	if (s->held) {
		if (s->bt) (void)bt_hold(s->held == SP1_CC_FF, false);
		else (void)usb_hold(s->held, false);
	}
	s->held = bit;
	s->bt = bt;
	if (!bit) return;
	if (bt) {
		if (bt_hold(bit == SP1_CC_FF, true)) s->held = 0U;
	} else {
		// failed submission can still be queued for retry
		(void)usb_hold(bit, true);
	}
}

#endif
