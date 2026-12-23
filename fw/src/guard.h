#ifndef SP1_GUARD_H
#define SP1_GUARD_H

#include <stdbool.h>
#include <stdint.h>

// refilling all six dma blocks takes at most 133 ms at 95% load, only real overload lasts longer
#define SP1_GUARD_TICKS (160U * 16000U)
// 32 us, an interrupt can free a block between the empty check and the pend, so a wait has to be timed
#define SP1_GUARD_SLEPT 512U

typedef struct {
	uint32_t since;
	bool busy;
} sp1_guard_t;

// true once the audio thread has gone the whole window without blocking, now in 16 mhz ticks
static inline bool sp1_guard_step(sp1_guard_t *g, uint32_t slept, uint32_t now)
{
	const bool waited = slept >= SP1_GUARD_SLEPT;

	if (waited || !g->busy) {
		g->busy = !waited;
		g->since = now;
		return false;
	}
	if (now - g->since < SP1_GUARD_TICKS) return false;
	g->busy = false;
	return true;
}

#endif
