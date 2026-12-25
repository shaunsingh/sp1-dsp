# spatial throttle (retired)

the bt sink used to drop the `2.0` spatial room by itself when a phone codec left the decoder thread too little time. it is gone: a chosen spatial mode now always plays, and the time comes from faster decoding instead.

## why it existed

the audio thread outranks the decoder thread. on the 64 mhz part the `2.0` room plus an aac or sbc phone stream left so little time that the decoded queue ran low, although packets were waiting. two checks caught that and set one bit per codec:

- **rest:** after the first settled second, less than `20 %` of the time was spare, which is about a tenth of the processor
- **late:** packets were waiting, but fewer than `1536` decoded frames were left for `100 ms`

a set bit held the room back while the phone was the input. the chosen mode stayed stored, `bt status` showed `spatial_held=1`, and the spatial light went dark. choosing a mode or resetting the radio cleared the bits.

## why it was retired

- the room vanished in the middle of a song and only came back by hand
- one bad second was enough, so a short radio burst could cost the room for the whole session
- listeners took the dark light for a fault

## what replaced it

- the `20` tap resampler table `sp1_btasrc_q15` sits in ram, so the kernel reads it without flash wait states. it costs `5160 B` of ram and nothing in `.ramfunc`
- `btdecode.c`, `latm.c` and `a2dpsbc.c` build with `-O2`
- `rest=` in `bt status` still shows the spare time, it no longer changes the sound

if `rest=` stays near zero and `losses=` or the underruns climb, the processor is the limit again. look for time in the kernels before bringing this back.

## the code

decoder side, called once per pass of the link thread:

```c
#define SP1_BT_LATE      1536U
#define SP1_BT_LATE_MS   100U
#define SP1_BT_REST_MS   1000U
#define SP1_BT_REST_PCT  20U

// codecs that need the time of the 2.0 room, one bit each
static volatile uint8_t g_heavy;

// packets are waiting, yet the decoded queue ran low: the processor is the bottleneck, not the radio
static inline bool sp1_bt_late(const sp1_btstream_t *s)
{
	return s->play && !s->ending && !s->finish && !s->lost && s->jitter.used && s->fifo.level < SP1_BT_LATE;
}

static void mark_heavy(void) { g_heavy |= (uint8_t)(1U << (g_bt.rec.codec & 7U)); }

// the first second still fills the queue
static void measure_rest(uint32_t now_ms)
{
	const uint32_t span = now_ms - g_rest_ms;

	if (!span) return;
	if (g_bt.play && span < SP1_BT_REST_MS) return;
	if (!g_bt.play) {
		g_settled = false;
	} else {
		g_rest_pct = (uint8_t)(g_rest_us / (span * 10U));
		if (g_settled && g_rest_pct < SP1_BT_REST_PCT) mark_heavy();
		g_settled = true;
	}
	g_rest_ms = now_ms;
	g_rest_us = 0U;
}

	// a late burst from the radio also finds the queue low, but only until it is decoded
	if (!sp1_bt_late(&g_bt)) g_low_ms = now_ms;
	else if (now_ms - g_low_ms >= SP1_BT_LATE_MS) mark_heavy();

bool sp1_btdecode_heavy(void)
{
	return g_heavy >> (g_bt.rec.codec & 7U) & 1U;
}

void sp1_btdecode_retry(void) { g_heavy = 0U; }
```

audio side, in `publish_controls`, with the setter that main called:

```c
	// the choice stays with the listener, only what the audio thread gets is held back
	const sp1_spatial_mode_t chosen = g_ctl.spatial;

	if (g_hold_spatial) g_ctl.spatial = SP1_SPATIAL_OFF;
	sp1_controls_publish(&g_mailbox, &g_ctl);
	g_ctl.spatial = chosen;

void sp1_audio_hold_spatial(bool hold)
{
	if (hold == g_hold_spatial) return;
	g_hold_spatial = hold;
	publish_controls();
}
```

main loop, in `follow_input`:

```c
	sp1_audio_hold_spatial(bt && sp1_btdecode_heavy());
```
