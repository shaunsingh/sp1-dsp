#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "../fw/src/btn.h"
#include "../fw/src/consumer.h"
#include "../fw/src/route.h"
#include "../fw/src/controls.h"
#include "../fw/src/guard.h"
#include "../fw/src/line.h"
#include "../fw/src/visual.h"
#include "avrcp.h"

static unsigned run_lines(sp1_line_t *line, const char *in, size_t n, char last[sizeof(((sp1_line_t *)0)->text)], unsigned *bad)
{
	unsigned ready = 0U;

	*bad = 0U;
	for (size_t i = 0U; i < n; ++i) {
		sp1_line_event_t e = sp1_line_feed(line, in[i]);
		if (e == SP1_LINE_READY && line->text[0]) {
			++ready;
			memcpy(last, line->text, sizeof(line->text));
		}
		*bad += e == SP1_LINE_BAD;
	}
	return ready;
}

static void test_lines(void)
{
	static sp1_line_t line;
	static char last[sizeof(line.text)], text[sizeof(line.text) + 80];
	unsigned bad;

	assert(run_lines(&line, "status\r\nperf\n", 13, last, &bad) == 2U && bad == 0U && !strcmp(last, "perf"));
	// a full upload chunk fits, sent in usb packets
	const int head = snprintf(text, sizeof(text), "bt load-hcd chunk 126720 ");
	memset(text + head, 'a', 512);
	text[head + 512] = '\n';
	unsigned ready = 0;
	for (int at = 0; at <= head + 512; at += 64) {
		const int n = head + 513 - at < 64 ? head + 513 - at : 64;
		ready += run_lines(&line, text + at, (size_t)n, last, &bad);
		assert(!bad);
	}
	assert(ready == 1U && strlen(last) == (size_t)head + 512U);
	// one character too many drops the line, its tail never runs as a command
	const size_t cap = sizeof(line.text);
	memset(text, 'a', sizeof(text));
	text[cap - 1U] = '\n';
	assert(run_lines(&line, text, cap, last, &bad) == 1U && strlen(last) == cap - 1U && !bad);
	text[cap - 1U] = 'a';
	memcpy(text + cap, "dfu\n", 4);
	assert(run_lines(&line, text, cap + 4U, last, &bad) == 0U && bad == 1U);
	assert(run_lines(&line, "dfu\n", 4, last, &bad) == 1U && !strcmp(last, "dfu"));
}

// six dma blocks, one consumed every 1333 us, the producer needs load percent of that
static unsigned guard_fires(unsigned load, unsigned queued, unsigned seconds, unsigned spike)
{
	const double period = 16e6 * 64 / 48000;
	double now = 0, drained = 0;
	sp1_guard_t g = {0};
	unsigned fired = 0, fill = queued;

	for (unsigned b = 0; now < 16e6 * seconds; ++b) {
		while (drained + period <= now) {
			drained += period;
			if (fill) --fill;
		}
		double asked = now;
		if (fill >= 6U) {
			drained += period;
			now = drained;
			--fill;
		}
		const uint32_t woke = (uint32_t)(uint64_t)now, slept = (uint32_t)(now - asked);
		now += period * load / 100;
		if (spike && b % spike == 0U) now += period * 0.4;
		++fill;
		if (sp1_guard_step(&g, slept, woke)) {
			++fired;
			now += 16.6e3;
		}
	}
	return fired;
}

static void test_overload_guard(void)
{
	for (unsigned load = 50; load <= 95; ++load)
		for (unsigned queued = 0; queued <= 6; ++queued)
			assert(guard_fires(load, queued, 20, 0) == 0U);
	// a profile switch every second costs most of a block extra
	assert(guard_fires(85, 2, 20, 750) == 0U && guard_fires(95, 6, 20, 750) == 0U);
	// at and past full load the lower priorities get a slot at least every 170 ms
	for (unsigned load = 100; load <= 130; load += 5) assert(guard_fires(load, 6, 10, 0) >= 10000U / 170U);

	// every block finds the slab empty and dma frees one before the thread can pend
	const uint32_t block = 64U * 16000U / 48U;
	for (uint32_t race = 0; race < SP1_GUARD_SLEPT; race += 73U) {
		sp1_guard_t g = {0};
		uint32_t now = UINT32_MAX - 1000000U, start = now, fired = 0;
		for (unsigned b = 0; b < 6400U; ++b, now += block) {
			if (!sp1_guard_step(&g, race, now)) continue;
			if (!fired++) assert(now - start >= SP1_GUARD_TICKS && now - start < SP1_GUARD_TICKS + block);
			now += 16600U;
		}
		assert(fired >= 6400U / 122U);
	}
	// one real wait restarts the window
	sp1_guard_t g = {0};
	assert(!sp1_guard_step(&g, 0, 0));
	assert(!sp1_guard_step(&g, SP1_GUARD_SLEPT, SP1_GUARD_TICKS - 1U));
	assert(!sp1_guard_step(&g, 0, SP1_GUARD_TICKS));
	assert(!sp1_guard_step(&g, 0, 2U * SP1_GUARD_TICKS - 1U));
	assert(sp1_guard_step(&g, 0, 2U * SP1_GUARD_TICKS));
}

static uint32_t stable(sp1_btn_state_t *s, int16_t a, int16_t b, bool fn, uint32_t t)
{
	uint32_t first = sp1_btn_step(s, a, b, fn, t);
	return first | sp1_btn_step(s, a, b, fn, t + 1U);
}

static sp1_consumer_t hid;
static uint16_t bt_op;

static int usb_hold(uint8_t mask, bool down)
{
	sp1_cc_push(&hid, mask, down);
	return -1;
}

static int bt_hold(bool forward, bool begin)
{
	bt_op = cybt_scrub_opcode(forward, begin);
	return 0;
}

static void test_scrub_release(void)
{
	sp1_scrub_t state = {0};
	for (unsigned i = 0; i < 2; ++i) {
		uint8_t bit = i ? SP1_CC_FF : SP1_CC_REW;
		bt_op = 0;
		sp1_scrub_set(&state, bit, false, usb_hold, bt_hold);
		sp1_scrub_set(&state, 0, true, usb_hold, bt_hold);
		assert(!bt_op && hid.count == 2);
		assert(sp1_cc_pop(&hid) == (i ? 8 : 16));
		assert(sp1_cc_pop(&hid) == 0);
		sp1_scrub_set(&state, bit, true, usb_hold, bt_hold);
		assert(bt_op == (i ? 0x1106 : 0x1108));
		sp1_scrub_set(&state, 0, false, usb_hold, bt_hold);
		assert(!hid.count && bt_op == (i ? 0x1107 : 0x1109));
	}
}

static void test_route(void)
{
	for (cybt_state_t state = CYBT_STATE_OFF; state <= CYBT_STATE_STREAMING; ++state) {
		bool linked = state == CYBT_STATE_CONNECTED || state == CYBT_STATE_STREAMING;
		bool search = state == CYBT_STATE_SCANNING || state == CYBT_STATE_CONNECTING;
		for (uint8_t mode = SP1_OUT_AUTO; mode <= SP1_OUT_BT_TX; ++mode) {
			assert(sp1_pair_exits(mode, state) == (mode == SP1_OUT_BT_TX && (linked || search)));
			for (unsigned hp = 0; hp < 2; ++hp) {
				sp1_output_mode_t route = sp1_route(mode, state, hp != 0);
				if (mode == SP1_OUT_HP || mode == SP1_OUT_SPK) assert(route == mode);
				else if (mode == SP1_OUT_BT_TX && linked) assert(route == SP1_OUT_BT_TX);
				else assert(route == (hp ? SP1_OUT_HP : SP1_OUT_SPK));
			}
		}
	}
	assert(sp1_usb_mute(1, -62 * 256, true, false));
	assert(!sp1_usb_mute(1, -62 * 256 + 1, true, true));
	assert(sp1_usb_mute(3, -256, false, true));
	assert(!sp1_usb_mute(2, -256, true, false));
	assert(sp1_bt_pct(NAN) == 0);
	for (int db = -62; db <= 22; ++db) {
		float target = (float)db;
		uint8_t pct = sp1_bt_pct(target);
		float trim = sp1_bt_trim_db(target, pct, false);
		assert(pct <= 100 && trim > -0.621f);
		assert(fabsf((float)pct * 0.62f - 62.0f + trim - target) < 0.0001f);
		assert(sp1_bt_trim_db(target, pct, true) == fminf(0, target));
		if (db >= 0) assert(pct == 100 && trim == target);
	}
	// an unknown remote level counts as full scale: never louder than asked, never short of the reserve
	assert(sp1_bt_effective_trim_db(-40.0f, false, false, 36, 6.0f) == -40.0f);
	assert(sp1_bt_effective_trim_db(-40.0f, false, true, 36, 6.0f) == -40.0f);
	assert(sp1_bt_effective_trim_db(-40.0f, true, true, 0xFFU, 6.0f) == -40.0f);
	assert(sp1_bt_effective_trim_db(-40.0f, true, false, 0xFFU, 6.0f) == -40.0f);
	assert(sp1_bt_effective_trim_db(3.0f, false, false, 100, 6.0f) == 3.0f);
	assert(sp1_bt_effective_trim_db(22.0f, true, true, 100, 21.5f) == 21.5f);
	assert(sp1_bt_effective_trim_db(-30.0f, true, false, 36, 6.0f) == 6.0f);
	// 76 percent on its way used to cost 14.9 db until the answer came
	assert(fabsf(sp1_bt_effective_trim_db(-14.9f, true, true, 76, 6.0f) + 0.02f) < 0.001f);
	// a level that waits or is on the air is the one to count on, unless a hand on the dial was quicker
	assert(sp1_bt_trim_pct(true, false, 76U, 70U) == 76U && sp1_bt_trim_pct(true, false, 70U, 76U) == 70U);
	assert(sp1_bt_trim_pct(true, true, 76U, 70U) == 70U && sp1_bt_trim_pct(false, false, 76U, 70U) == 70U);
	assert(sp1_bt_trim_pct(true, true, 76U, 0xFFU) == 0xFFU);
	// one key is 3.875 db, no part of it may show up in the trim on the way
	for (int key = 1; key < 16; ++key) {
		const float from = (float)key * -3.875f, to = from + 3.875f;
		const uint8_t last = sp1_bt_pct(from), sent = sp1_bt_pct(to);
		const float before = sp1_bt_effective_trim_db(from, true, false, last, 0.0f);
		const float on_way = sp1_bt_effective_trim_db(to, true, true, sp1_bt_trim_pct(true, false, sent, last), 0.0f);

		assert(fabsf(on_way - before) < 0.63f && on_way == sp1_bt_effective_trim_db(to, true, false, sent, 0.0f));
		assert(sp1_bt_effective_trim_db(to, false, true, sp1_bt_trim_pct(true, false, sent, last), 0.0f) == to);
	}
	assert(!sp1_bt_vol_due(50U, 40U, 0U) && !sp1_bt_vol_due(50U, 40U, 59U) && sp1_bt_vol_due(50U, 40U, 60U));
	assert(sp1_bt_vol_due(0U, 40U, 0U) && sp1_bt_vol_due(50U, 0xFFU, 0U));
	const float reserves[] = { 0.0f, 3.0f, 6.0f, 18.06f };
	for (size_t ri = 0; ri < 4; ++ri) {
		float res = reserves[ri];
		for (uint8_t pct = 0; pct <= 100; ++pct) {
			float remote_db = -62.0f + (float)pct * 0.62f - res;
			float clamped_db = fmaxf(-62.0f, fminf(0.0f, remote_db));
			int16_t q8 = (int16_t)llroundf(clamped_db * 256.0f);
			float hw_db = (float)q8 / 256.0f + res;
			float trim = sp1_bt_effective_trim_db(hw_db, true, false, pct, res);
			// the answer to a level never steps the trim, without one the level stays at or under what was asked
			assert(sp1_bt_effective_trim_db(hw_db, true, true, pct, res) == trim);
			for (unsigned wait = 0; wait < 2; ++wait) {
				assert(sp1_bt_effective_trim_db(hw_db, false, wait, pct, res) == fminf(hw_db, res));
				assert(sp1_bt_effective_trim_db(hw_db, true, wait, 0xFFU, res) == fminf(hw_db, res));
			}
			float net = -62.0f + (float)pct * 0.62f + trim;
			float target = (remote_db >= -62.0f) ? hw_db : (res - 62.0f);
			assert(trim <= res + 0.0001f);
			if (remote_db >= -62.0f && remote_db <= 0.0f)
				assert(fabsf(net - target) < 0.005f);
		}
	}
	// F2: codec reinit (prev_det_valid=false) must not leave BT mode
	assert(!sp1_plug_leaves_bt(true, false));
	assert(!sp1_plug_leaves_bt(false, true));
	assert(sp1_plug_leaves_bt(true, true));
	// the encoder ceiling only bites near full scale and still undoes the reserve
	assert(sp1_bt_codec_ceiling_db(false) == -1.5f && sp1_bt_codec_ceiling_db(true) == -3.0f);
	for (unsigned js = 0; js < 2; ++js) {
		const float top = sp1_bt_codec_ceiling_db(js != 0U);
		assert(sp1_bt_ceiling_db(0.0f, 0.0f, top) == top);
		assert(sp1_bt_ceiling_db(-20.0f, 0.0f, top) == -20.0f);
		assert(sp1_bt_ceiling_db(6.0f, 6.0f, top) == 6.0f + top);
		assert(sp1_bt_ceiling_db(2.5f, 6.0f, top) == 2.5f);
		assert(sp1_bt_ceiling_db(-1.0f, -3.0f, top) == top);
		for (size_t ri = 0; ri < 4; ++ri) {
			for (uint8_t pct = 0; pct <= 100; ++pct) {
				float hw_db = -62.0f + (float)pct * 0.62f + reserves[ri];
				float trim = sp1_bt_effective_trim_db(hw_db, true, false, pct, reserves[ri]);
				float out = sp1_bt_ceiling_db(trim, reserves[ri], top);
				assert(out <= trim && out <= reserves[ri] + top + 0.0001f);
			}
		}
	}
}

// what reaches the listener after input reserve, digital trim and the headset gain
static float bt_net_db(float vol_db, float reserve_db, unsigned channels, uint8_t *pct, bool confirmed)
{
	const float cinema = sp1_cinema_db(vol_db, channels, false);
	const float hw_db = fminf(cinema, vol_db + cinema) + reserve_db;

	if (*pct > 100U) *pct = sp1_bt_pct(hw_db);
	float trim = sp1_bt_effective_trim_db(hw_db, confirmed, false, *pct, reserve_db + cinema);
	if (channels <= 2U) trim = sp1_bt_ceiling_db(trim, reserve_db, SP1_BT_CEILING_DB);
	return trim - reserve_db + ((float)*pct - 100.0f) * 0.62f;
}

static void test_bt_cinema(void)
{
	const float bed = 18.0618f + 4.0f;

	// the makeup only exists for beds, fades in with the volume and never moves backwards
	float last = -100.0f;
	for (float vol = -62.0f; vol <= 0.0f; vol += 0.25f) {
		const float m = sp1_cinema_db(vol, 8, false);
		assert(m >= 0.0f && m <= SP1_CINEMA_DB && vol + m > last);
		assert(sp1_cinema_db(vol, 2, false) == 0.0f && sp1_cinema_db(vol, 8, true) == 0.0f);
		if (vol <= -30.0f) assert(m == 0.0f);
		last = vol + m;
		uint8_t pct = 0xFF;
		assert(fabsf(bt_net_db(vol, bed, 8, &pct, true) - (vol + m)) < 0.01f);
		// a headset without absolute volume gets the same digital level and nothing above it
		uint8_t full = 100;
		assert(bt_net_db(vol, bed, 8, &full, false) <= vol + m + 0.01f);
	}
	uint8_t pct = 0xFF;
	assert(fabsf(bt_net_db(0.0f, bed, 8, &pct, true) - SP1_CINEMA_DB) < 0.01f && pct == 100);
	pct = 0xFF;
	assert(fabsf(bt_net_db(0.0f, 4.0f, 2, &pct, true) - SP1_BT_CEILING_DB) < 0.01f);

	// headset buttons: one press is one step, and the way back lands where it started
	float vol = 0.0f;
	vol = sp1_bt_remote_vol_db(vol, 100, 94, bed, 8, false);
	assert(fabsf(vol + 3.72f) < 0.001f);
	vol = sp1_bt_remote_vol_db(vol, 94, 100, bed, 8, false);
	assert(fabsf(vol) < 0.001f);
	assert(sp1_bt_remote_vol_db(-1.0f, 50, 100, bed, 8, false) == 0.0f);
	assert(sp1_bt_remote_vol_db(-60.0f, 50, 0, bed, 8, false) == -62.0f);
	// without a known starting point the reading is absolute and stays on the quiet side
	for (uint8_t p = 0; p <= 100; ++p) {
		vol = sp1_bt_remote_vol_db(0.0f, 0xFF, p, bed, 8, false);
		assert(vol + sp1_cinema_db(vol, 8, false) <= fmaxf(-62.0f, -62.0f + (float)p * 0.62f - bed) + 0.001f);
	}

	// volume safety when the listener changes
	assert(sp1_route_vol_db(0.0f, SP1_OUT_BT_TX, SP1_OUT_HP, true, 1.0f, -20.0f) == -20.0f);
	assert(sp1_route_vol_db(-30.0f, SP1_OUT_BT_TX, SP1_OUT_SPK, true, 1.0f, -20.0f) == -30.0f);
	assert(sp1_route_vol_db(-5.0f, SP1_OUT_HP, SP1_OUT_BT_TX, false, -3.0f, -20.0f) == -20.0f);
	assert(sp1_route_vol_db(-25.0f, SP1_OUT_HP, SP1_OUT_BT_TX, true, -3.0f, -20.0f) == -3.0f);
	assert(sp1_route_vol_db(-25.0f, 0, SP1_OUT_BT_TX, true, 1.0f, -20.0f) == -25.0f);
	assert(sp1_route_vol_db(-5.0f, SP1_OUT_SPK, SP1_OUT_HP, false, 1.0f, -20.0f) == -5.0f);
	// headphones found while bt comes back: its level is kept for the headset, and they still start at the cap
	const float kept = sp1_plug_vol_db(-3.0f, SP1_OUT_BT_TX, -20.0f);

	assert(kept == -3.0f && sp1_route_vol_db(kept, SP1_OUT_BT_TX, SP1_OUT_HP, true, 1.0f, -20.0f) == -20.0f);
	assert(sp1_route_vol_db(-20.0f, SP1_OUT_HP, SP1_OUT_BT_TX, true, kept, -20.0f) == -3.0f);
	assert(sp1_plug_vol_db(-3.0f, SP1_OUT_SPK, -20.0f) == -20.0f && sp1_plug_vol_db(-30.0f, 0, -20.0f) == -30.0f);
}

static void test_phone_input(void)
{
	for (unsigned k = 0; k < 8; ++k) {
		const bool usb = k & 1U, phone = k & 2U, was = k & 4U;
		assert(!sp1_input_bt(SP1_IN_USB, usb, phone, was) && sp1_input_bt(SP1_IN_BT, usb, phone, was));
		// the computer wins, a pause on both sides stays put
		assert(sp1_input_bt(SP1_IN_AUTO, usb, phone, was) == (usb ? false : phone ? true : was));
	}
	// the relay is reported in tenths of a millisecond
	assert(sp1_phone_delay(SP1_OUT_BT_TX) == 5040U && sp1_phone_delay(SP1_OUT_HP) == 3080U && sp1_phone_delay(SP1_OUT_SPK) == 3080U);
	// the first slider position never raises the level, after that steps count
	assert(sp1_phone_vol_db(-40.0f, 0xFF, 100) == -40.0f);
	assert(sp1_phone_vol_db(-10.0f, 0xFF, 50) == -31.0f);
	assert(fabsf(sp1_phone_vol_db(-40.0f, 80, 86) + 36.28f) < 0.001f);
	assert(sp1_phone_vol_db(-1.0f, 50, 100) == 0.0f && sp1_phone_vol_db(-60.0f, 50, 0) == -62.0f);
}

static void test_prefs(void)
{
	sp1_prefs_t p;

	// v5 record: bt keeps the old bypass, wired outputs start flat
	memset(&p, 0, sizeof(p));
	p.active_slot = 2;
	p.loudness_ref_spl_db = 100;
	p.vol_q8 = -10 * 256;
	p.version = 5;
	sp1_prefs_sanitize(&p, SP1_PREFS_V5_SIZE);
	assert(p.version == SP1_PREFS_VERSION && p.active_slot == 2 && !p.bypass);
	for (unsigned r = 0; r < 3; ++r) {
		assert(p.route_slot[r] == 2 && p.route_ref_spl_db[r] == 100);
		assert(p.route_bypass[r] == (r != SP1_OUT_BT_TX - 1U));
	}
	// v4 record has its version byte where v5 keeps the atmos target
	memset(&p, 0, sizeof(p));
	p.active_slot = 1;
	p.bypass = 1;
	p.loudness_ref_spl_db = 80;
	p.atmos_target = 4;
	sp1_prefs_sanitize(&p, SP1_PREFS_V5_SIZE);
	assert(p.atmos_target == 0 && p.version == SP1_PREFS_VERSION);
	assert(p.route_slot[1] == 1 && p.route_bypass[2] == 1);
	// unknown size resets to defaults
	memset(&p, 0xA5, sizeof(p));
	sp1_prefs_sanitize(&p, 7);
	assert(p.bypass && p.route_bypass[0] && p.route_bypass[1] && !p.route_bypass[2]);
	assert(p.route_ref_spl_db[0] == 80 && p.loudness_ref_spl_db == 80 && p.vol_q8 == -20 * 256);
	// current record keeps per-route state and clamps junk
	p.route_slot[0] = 3;
	p.route_slot[1] = 9;
	p.route_bypass[0] = 0;
	p.route_bypass[1] = 7;
	p.route_ref_spl_db[0] = 120;
	p.route_ref_spl_db[1] = NAN;
	p.route_ref_spl_db[2] = 121;
	assert(!p.atmos_off);
	p.atmos_off = 1;
	sp1_prefs_sanitize(&p, sizeof(p));
	assert(p.atmos_off == 1);
	assert(p.route_slot[0] == 3 && p.route_slot[1] == 0);
	assert(!p.route_bypass[0] && !p.route_bypass[1] && !p.route_bypass[2]);
	assert(p.route_ref_spl_db[0] == 120 && p.route_ref_spl_db[1] == 80 && p.route_ref_spl_db[2] == 80);
}

// byte 31 was only atmos_off and byte 20 a mode nobody read, both sides of an update can load the other record
static void test_surround_prefs(void)
{
	sp1_prefs_t p;

	for (unsigned usb = 0; usb < 4U; ++usb) {
		for (unsigned off = 0; off < 2U; ++off) {
			uint8_t raw[sizeof(p)] = {0};

			memset(&p, 0, sizeof(p));
			p.version = SP1_PREFS_VERSION;
			p.usb_mode = usb & 3U;
			p.vol_q8 = -7 * 256;
			memcpy(raw, &p, sizeof(p));
			raw[offsetof(sp1_prefs_t, custom_dist)] = 2U;
			raw[31] = (uint8_t)off;
			memcpy(&p, raw, sizeof(p));
			sp1_prefs_sanitize(&p, sizeof(p));
			assert(p.surround == (usb ? usb : SP1_SURROUND_DEFAULT) && p.custom_dist == SP1_CUSTOM_DEFAULT);
			assert(!p.atmos_off && !p.visualizer_off && p.usb_mode == usb && p.vol_q8 == -7 * 256);
			// from here on every choice stays, and an older image only looks for a one in byte 31
			p.atmos_off = p.visualizer_off = 1U;
			p.custom_dist = 0x1BU;
			const sp1_prefs_t want = p;
			sp1_prefs_sanitize(&p, sizeof(p));
			assert(!memcmp(&p, &want, sizeof(p)));
			memcpy(raw, &p, sizeof(p));
			assert(raw[31] > 1U && raw[offsetof(sp1_prefs_t, custom_dist)] == 0x1BU);
		}
	}
	for (unsigned slot = 1; slot <= SP1_SURROUND_SLOTS; ++slot) {
		for (unsigned usb = 0; usb < 4U; ++usb) {
			memset(&p, 0, sizeof(p));
			p.version = SP1_PREFS_VERSION;
			p.surround = slot & 7U;
			p.usb_mode = usb & 3U;
			sp1_prefs_t set = p;
			sp1_prefs_sanitize(&p, sizeof(p));
			// a slot that cannot play in the stored mode gives way, 2.0 fits all of them
			assert(p.surround == (!usb || sp1_surround_usb((uint8_t)slot) == usb ? slot : usb));
			sp1_prefs_set_usb_mode(&set, (uint8_t)usb);
			assert(set.usb_mode == usb && set.surround == p.surround);
		}
	}
	const uint8_t c = SP1_CUSTOM_DEFAULT;
	assert(sp1_custom_get(c, SP1_ATMOS_PAIR_FRONT) == SP1_ATMOS_NEAR && sp1_custom_get(c, SP1_ATMOS_PAIR_FC) == SP1_ATMOS_NEAR);
	assert(sp1_custom_get(c, SP1_ATMOS_PAIR_SIDE) == SP1_ATMOS_MID && sp1_custom_get(c, SP1_ATMOS_PAIR_AUX) == SP1_ATMOS_MID);
	// fresh and v5 records start the same way
	memset(&p, 0xA5, sizeof(p));
	sp1_prefs_sanitize(&p, 0);
	assert(p.surround == 2U && p.custom_dist == c && !p.visualizer_off && !p.usb_mode);
	memset(&p, 0xFF, sizeof(p));
	p.version = 5U;
	p.usb_mode = 3U;
	sp1_prefs_sanitize(&p, SP1_PREFS_V5_SIZE);
	assert(p.surround == 3U && p.custom_dist == c && !p.visualizer_off && !p.atmos_off);
}

static uint32_t bands_of(sp1_visual_tap_t *t, float hz, float amp, float scale, unsigned ms)
{
	uint32_t got = 0;

	for (unsigned at = 0; at < 48U * ms; at += 64U) {
		float lr[128];

		for (unsigned i = 0; i < 64U; ++i) lr[2 * i] = lr[2 * i + 1] = amp * sinf(6.2831853f * hz * (float)(at + i) / 48000.0f);
		got = sp1_visual_measure(t, lr, 64U, scale);
	}
	return got;
}

static uint8_t band(uint32_t bands, unsigned i) { return (uint8_t)(bands >> (8U * i)); }

static void test_visual(void)
{
	static const float hz[4] = { 60.0f, 400.0f, 1700.0f, 5000.0f };

	// a full-scale tone lands in its own band, one step is three eighths of a db
	for (unsigned i = 0; i < 4U; ++i) {
		sp1_visual_tap_t t = {0};
		const uint32_t loud = bands_of(&t, hz[i], 1.0f, 1.0f, 200U);

		assert(band(loud, i) >= 212U);
		for (unsigned k = 0; k < 4U; ++k) assert(k == i || band(loud, k) < band(loud, i));
		// a kick must not reach the treble led
		if (!i) assert(band(loud, 0) - band(loud, 3) > 60);
		// the bed scale comes back out, and -40 db is 106 steps
		t = (sp1_visual_tap_t){0};
		assert(abs((int)band(bands_of(&t, hz[i], 0.125f, 64.0f, 200U), i) - (int)band(loud, i)) <= 1);
		t = (sp1_visual_tap_t){0};
		assert(abs((int)band(loud, i) - 106 - (int)band(bands_of(&t, hz[i], 0.01f, 1.0f, 200U), i)) <= 3);
	}
	assert(sp1_visual_level(0.0f) == 0U && sp1_visual_level(1e-6f) >= SP1_VISUAL_SILENT && sp1_visual_level(0.9e-6f) <= SP1_VISUAL_SILENT);
	assert(sp1_visual_level(100.0f) == 255U && sp1_visual_level(1e-12f) == 0U);

	atomic_uint box = 0;
	sp1_visual_post(&box, 0x10FF0220U);
	sp1_visual_post(&box, 0x20010330U);
	assert(atomic_load(&box) == 0x20FF0330U);

	// silence never lights anything, whatever the clock is
	sp1_visual_t v = {0};
	uint8_t out[4], last[4];
	uint32_t now = UINT32_MAX - 900U;
	for (unsigned t = 0; t < 2000U; t += 5U, now += 5U) {
		sp1_visual_step(&v, t & 8U ? 0x5F5F5F5FU : 0U, now, out);
		assert(!out[0] && !out[1] && !out[2] && !out[3]);
	}
	// it is already running, so a beat is at the top in the very first frame, and stays dim
	sp1_visual_step(&v, 0x000000E0U, now, out);
	assert(out[0] >= 30U && out[0] <= 36U && !out[1] && !out[2] && !out[3]);
	// then falls without a step up, and is gone after the decay
	for (unsigned t = 5; t <= SP1_VISUAL_DECAY_MS + 5U; t += 5U) {
		memcpy(last, out, sizeof(last));
		sp1_visual_step(&v, 0U, now + t, out);
		assert(out[0] <= last[0] && (t > 100U || out[0]));
	}
	assert(!out[0]);
	now += SP1_VISUAL_DECAY_MS + 5U;
	// a steady rhythm keeps moving at any level above the floor
	for (unsigned level = 130U; level <= 250U; level += 40U) {
		uint8_t low = 100U, high = 0U;

		for (unsigned t = 0; t < 8000U; t += 5U) {
			now += 5U;
			sp1_visual_step(&v, t % 500U < 60U ? level * 0x01010101U : (level - 34U) * 0x01010101U, now, out);
			if (t < 5000U) continue;
			if (out[1] < low) low = out[1];
			if (out[1] > high) high = out[1];
		}
		assert(high >= 30U && high <= 36U && low <= 8U);
	}
	// fully dark a second after the sound, for good
	for (unsigned t = 0; t < 3000U; t += 5U) {
		now += 5U;
		sp1_visual_step(&v, 0U, now, out);
		if (t >= SP1_VISUAL_BLANK_MS) assert(!out[0] && !out[1] && !out[2] && !out[3]);
	}
	// after something else had the leds it fades in from dark, old peaks do not count
	for (unsigned t = 0; t < 1000U; t += 5U) sp1_visual_step(&v, 0xE0E0E0E0U, now += 5U, out);
	assert(out[2] >= 30U);
	now += 1500U;
	sp1_visual_step(&v, 0xFFFFFFFFU, now, out);
	assert(!out[0] && !out[1] && !out[2] && !out[3]);
	memcpy(last, out, sizeof(last));
	for (unsigned t = 5; t <= SP1_VISUAL_FADE_MS; t += 5U) {
		sp1_visual_step(&v, 0xE0E0E0E0U, now + t, out);
		assert(out[2] >= last[2] && out[2] <= last[2] + 3U && (t > 100U || out[2] <= 4U));
		memcpy(last, out, sizeof(last));
	}
	assert(out[2] >= 30U);
	// whichever band is the strongest, it has the bottom led, and no band gets lost
	for (unsigned pick = 0; pick < 256U; ++pick) {
		static const uint8_t level[4] = { 0x90U, 0xA8U, 0xB8U, 0xD0U };
		uint32_t in = 0U, want = 0U, sum = 0U;

		for (unsigned i = 0; i < 4U; ++i) in |= (uint32_t)level[pick >> (2U * i) & 3U] << (8U * i);
		v = (sp1_visual_t){0};
		for (unsigned t = 0; t < 1500U; t += 5U) {
			sp1_visual_step(&v, t % 500U < 60U ? 0xE0E0E0E0U : in, now += 5U, out);
			assert(out[0] >= out[1] && out[1] >= out[2] && out[2] >= out[3]);
		}
		for (unsigned i = 0; i < 4U; ++i) {
			want += sp1_led_gamma((v.show[i] >> 8) * SP1_VISUAL_CAP / 256U);
			sum += out[i];
		}
		assert(sum == want);
	}
}

static void test_bt_leds(void)
{
	uint8_t out[4], repeat[4];
	const unsigned path[] = {0, 1, 2, 3, 2, 1, 0};
	const cybt_state_t search[] = {CYBT_STATE_SCANNING, CYBT_STATE_CONNECTING};
	uint32_t start = UINT32_MAX - 105U;
	sp1_bt_led_t led = {0};
	assert(!sp1_led_bt(&led, CYBT_STATE_IDLE, start, out));
	for (unsigned k = 0; k < 2; ++k) {
		unsigned step = k ? 75U : 100U;
		for (unsigned t = 0; t <= 6 * step; ++t) {
			assert(sp1_led_bt(&led, search[k], start + t, out));
			unsigned peak = 0;
			for (unsigned i = 0; i < 4; ++i) {
				assert(out[i] <= 100);
				if (out[i] > out[peak]) peak = i;
			}
			assert(out[peak] >= 50);
			if (t % step == 0) {
				assert(peak == path[t / step] && out[peak] == 100);
				if (t) {
					uint8_t tail = out[path[t / step - 1]];
					assert(tail > 0 && tail < out[peak]);
				}
			}
		}
	}
	for (unsigned t = 0; t < 600; ++t) {
		sp1_led_compute_bt_sweep(out, t);
		sp1_led_compute_bt_sweep(repeat, t + 600U);
		assert(!memcmp(out, repeat, sizeof(out)));
	}
	uint8_t previous = 0;
	for (unsigned t = 0; t < 1200; ++t) {
		cybt_state_t state = t < 200 ? CYBT_STATE_CONNECTED : CYBT_STATE_STREAMING;
		assert(sp1_led_bt(&led, state, start + t, out));
		assert(out[0] == out[1] && out[1] == out[2] && out[2] == out[3]);
		assert(t <= 600 ? out[0] >= previous : out[0] <= previous);
		if (t == 600) assert(out[0] == 100);
		previous = out[0];
	}
	assert(!sp1_led_bt(&led, CYBT_STATE_CONNECTED, start + 1200U, out));
	assert(!sp1_led_bt(&led, CYBT_STATE_IDLE, start + 1201U, out));
}

static void test_pairing_leds(void)
{
	uint8_t out[4];

	// the alert is exactly three blinks
	unsigned blinks = 0;
	bool on = false;
	for (unsigned t = 0; t < 1200; ++t) {
		const sp1_top_mode_t mode = sp1_overlay_mode(SP1_TOP_ALERT, t);
		sp1_led_compute_top(out, mode, 0, false, true, false, 0, 0, t);
		assert(out[0] == out[3]);
		blinks += out[0] && !on;
		on = out[0] != 0;
	}
	assert(blinks == 3 && !on);

	// a pairing first waits for the controller: one steady dim led, whatever the link says, and then the sweep
	sp1_bt_led_t led = {0};
	uint8_t sweep[4];

	assert(!sp1_led_side(&led, CYBT_STATE_OFF, false, false, 5000U, out));
	for (unsigned k = 0; k < 4; ++k) {
		const bool phone = k & 1U;

		for (unsigned t = 0; t < 3000; ++t) {
			assert(sp1_led_side(&led, k & 2U ? CYBT_STATE_BOOTING : CYBT_STATE_OFF, true, phone, 5000U + t, out));
			assert(out[0] == SP1_LED_HALF_PCT && !out[1] && !out[2] && !out[3]);
		}
		unsigned seen = 0;
		for (unsigned t = 3000; t < 3600; ++t) {
			assert(sp1_led_side(&led, phone ? CYBT_STATE_IDLE : CYBT_STATE_SCANNING, false, phone, 5000U + t, out));
			sp1_led_compute_bt_sweep(sweep, phone ? 5000U + t : t - 3000U);
			assert(!memcmp(out, sweep, sizeof(out)));
			for (unsigned i = 0; i < 4; ++i) seen |= out[i] == 100U ? 1U << i : 0U;
		}
		assert(seen == 15U);
		// given up or done
		assert(!sp1_led_side(&led, CYBT_STATE_IDLE, false, false, 9000U, out));
		assert(!sp1_led_side(&led, CYBT_STATE_OFF, false, false, 9001U, out));
	}
	// booting alone shows nothing
	assert(!sp1_led_side(&led, CYBT_STATE_BOOTING, false, false, 9002U, out));
}

static void test_side_chords(void)
{
	const int16_t next = 1380, prev = 450;
	sp1_btn_state_t st;

	for (unsigned k = 0; k < 2; ++k) {
		const int16_t key = k ? prev : next;
		const uint32_t want = k ? SP1_BTN_OUTPUT : SP1_BTN_INPUT;

		sp1_btn_init(&st);
		assert(!stable(&st, 0, 0, false, 0) && !stable(&st, 0, 0, true, 100));
		assert(!stable(&st, 0, key, true, 200) && !stable(&st, 0, key, true, 900));
		assert(stable(&st, 0, 0, true, 1000) == want);
		// a second tap under the same fn, no fast forward in between
		assert(!stable(&st, 0, 0, true, 5000) && !stable(&st, 0, key, true, 5100));
		// fn may go first
		assert(!stable(&st, 0, key, false, 5200));
		assert(stable(&st, 0, 0, false, 5300) == want && !stable(&st, 0, 0, false, 5400));
		// without fn both stay plain transport keys
		assert(stable(&st, 0, key, false, 6000) == (k ? SP1_BTN_MEDIA_PREV : SP1_BTN_MEDIA_NEXT));
		assert(!stable(&st, 0, key, true, 6100) && !stable(&st, 0, 0, true, 6200) && !stable(&st, 0, 0, false, 6300));
	}
	// two seconds on next pair a phone once and swallow the tap, prev has no long press
	for (unsigned k = 0; k < 2; ++k) {
		const int16_t key = k ? prev : next;

		sp1_btn_init(&st);
		assert(!stable(&st, 0, 0, false, 0) && !stable(&st, 0, 0, true, 100));
		unsigned fired = 0;
		uint32_t first = 0;
		assert(!stable(&st, 0, key, true, 200));
		for (uint32_t t = 205; t < 9000; t += 5) {
			const uint32_t ev = sp1_btn_step(&st, 0, key, true, t);
			assert(!(ev & ~(uint32_t)SP1_BTN_PAIR_PHONE));
			if (ev && !fired++) first = t;
		}
		assert(fired == (k ? 0U : 1U) && (k || (first >= 201 + SP1_PAIR_MS && first < 210 + SP1_PAIR_MS)));
		assert(stable(&st, 0, 0, true, 9100) == (k ? SP1_BTN_OUTPUT : 0U) && !stable(&st, 0, 0, false, 9200));
	}
	// a face key cancels, a running fast forward ends first
	sp1_btn_init(&st);
	assert(!stable(&st, 0, 0, false, 0) && !stable(&st, 0, 0, true, 100) && !stable(&st, 0, next, true, 200));
	assert(!(stable(&st, 455, next, true, 300) & (SP1_BTN_INPUT | SP1_BTN_PAIR_PHONE)));
	assert(!(stable(&st, 0, 0, true, 400) & SP1_BTN_INPUT) && !stable(&st, 0, 0, false, 500));
	assert(!stable(&st, 0, 0, true, 1000) && stable(&st, 0, 0, true, 1600) == SP1_BTN_FF);
	assert(stable(&st, 0, next, true, 1700) == SP1_BTN_SCRUB_END && stable(&st, 0, 0, true, 1800) == SP1_BTN_INPUT);
}

// function alone and short is the light saver, anything else that involves it is not
static void test_saver_tap(void)
{
	const int16_t face[] = { 241, 455, 819, 1365, 2048 }, side[] = { 450, 850, 1380, 1930 };
	sp1_btn_state_t st;

	assert(SP1_BTN_SAVER == 1U << 23);
	for (uint32_t step = 5U; step <= 20U; step += 15U) {
		for (uint32_t hold = step; hold < 900U; hold += step) {
			uint32_t seen = 0U, t = UINT32_MAX - 400U;
			unsigned taps = 0U;

			sp1_btn_init(&st);
			assert(!stable(&st, 0, 0, false, t - 50U));
			for (uint32_t end = t + hold; t != end; t += step) seen |= sp1_btn_step(&st, 0, 0, true, t);
			for (unsigned i = 0U; i < 200U; ++i, t += step) {
				const uint32_t ev = sp1_btn_step(&st, 0, 0, false, t);

				seen |= ev;
				taps += (ev & SP1_BTN_SAVER) != 0U;
			}
			assert(taps == (hold >= SP1_FN_TAP_MIN_MS && hold < SP1_FN_SOLO_MS));
			// past 550 ms it is fast forward alone, and never both
			assert(!(seen & ~(uint32_t)(SP1_BTN_SAVER | SP1_BTN_FF | SP1_BTN_SCRUB_END)));
			assert(!(seen & SP1_BTN_FF) == (hold - step < SP1_FN_SOLO_MS));
		}
	}
	// a release nobody looked at in time is neither
	sp1_btn_init(&st);
	assert(!stable(&st, 0, 0, false, 0) && !stable(&st, 0, 0, true, 100) && !stable(&st, 0, 0, false, 700));
	// contacts that bounce at both ends count once
	unsigned taps = 0U;

	for (uint32_t t = 1000U; t < 1400U; t += 5U) {
		const bool fn = t >= 1010U && t < 1160U ? t != 1015U : t == 1165U || t == 1170U;

		taps += (sp1_btn_step(&st, 0, 0, fn, t) & SP1_BTN_SAVER) != 0U;
	}
	assert(taps == 1U);
	// every other key, before function, during it or still down after it, for one sample or many
	for (unsigned k = 0U; k < 9U; ++k) {
		for (unsigned order = 0U; order < 4U; ++order) {
			for (unsigned len = 1U; len <= 20U; ++len) {
				const int16_t l1 = k < 5U ? face[k] : 0, l2 = k < 5U ? 0 : side[k - 5U];
				const unsigned from = order == 0U ? 5U : order == 1U ? 12U : order == 2U ? 15U : 10U;
				uint32_t t = 0U;

				sp1_btn_init(&st);
				assert(!stable(&st, 0, 0, false, t));
				for (unsigned i = 0U; i < 60U; ++i) {
					const bool key = i >= from && i < from + len, fn = i >= 10U && i < 25U;

					// a key that was let go before function went down has no part in it
					if (order == 0U && len <= 5U) break;
					assert(!(sp1_btn_step(&st, key ? l1 : 0, key ? l2 : 0, fn, t += 10U) & SP1_BTN_SAVER));
				}
			}
		}
	}
	// after all that a plain tap works again
	assert(!stable(&st, 0, 0, false, 9000) && !stable(&st, 0, 0, true, 9100) && stable(&st, 0, 0, false, 9200) == SP1_BTN_SAVER);
}

typedef struct {
	sp1_saver_t saver;
	sp1_bt_led_t bt;
	sp1_visual_t visual;
	sp1_top_mode_t top_mode;
	uint32_t top_start_ms;
	uint8_t top_bar_count;
	bool vol_bar, fader_bar, pwm_on;
	uint32_t vol_until, vol_stamp, fader_until, fader_stamp;
	uint8_t top[4], side[4];
} saver_panel_t;

static void panel_render(saver_panel_t *p, cybt_state_t bt_state, bool audio_live, uint32_t bands, uint32_t now_ms)
{
	uint8_t bt_side[4];
	const bool show_bt = sp1_led_side(&p->bt, bt_state, false, false, now_ms, bt_side);

	if (!sp1_saver_leds_on(&p->saver, now_ms)) {
		p->bt.pulsing = false;
		p->vol_bar = p->fader_bar = false;
		p->top_mode = SP1_TOP_STEADY;
		p->pwm_on = false;
		memset(p->top, 0, sizeof(p->top));
		memset(p->side, 0, sizeof(p->side));
		return;
	}
	p->pwm_on = true;
	const uint32_t elapsed = now_ms - p->top_start_ms;
	p->top_mode = sp1_overlay_mode(p->top_mode, elapsed);
	sp1_led_compute_top(p->top, p->top_mode, 2U, true, false, true, 1U, p->top_bar_count, elapsed);

	if (p->fader_bar && (int32_t)(p->fader_until - now_ms) <= 0) p->fader_bar = false;
	if (p->vol_bar && (int32_t)(p->vol_until - now_ms) <= 0) p->vol_bar = false;
	const uint8_t bar = sp1_side_bar_pick(p->vol_bar, p->vol_stamp, p->fader_bar, p->fader_stamp);
	if (bar) {
		p->side[0] = p->side[1] = p->side[2] = p->side[3] = 75U;
		return;
	}
	if (show_bt) {
		memcpy(p->side, bt_side, sizeof(p->side));
		return;
	}
	memset(p->side, 0, sizeof(p->side));
	if (sp1_saver_idle_side(&p->saver) && audio_live && p->top_mode == SP1_TOP_STEADY) {
		uint8_t vis[4] = {0};

		sp1_visual_step(&p->visual, bands, now_ms, vis);
		for (unsigned i = 0U; i < 4U; ++i) p->side[3U - i] = vis[i];
	}
}

static void panel_set_saver(saver_panel_t *p, bool on)
{
	sp1_saver_set(&p->saver, on);
	p->bt.pulsing = false;
	p->vol_bar = p->fader_bar = false;
	p->top_mode = SP1_TOP_STEADY;
	p->visual.seen = false;
	p->pwm_on = !on;
	if (on) {
		memset(p->top, 0, sizeof(p->top));
		memset(p->side, 0, sizeof(p->side));
	}
}

static bool any_lit(const uint8_t led[4])
{
	return led[0] || led[1] || led[2] || led[3];
}

// light saver: zero right-side p1..p4 flash on toggle, dark when idle, temporary wake on setting changes
static void test_saver_ux(void)
{
	assert(SP1_SAVER_WAKE_MS == SP1_PRESET_OVERLAY_MS && SP1_SAVER_WAKE_MS == 1800U);
	saver_panel_t p = { .pwm_on = true };
	uint32_t t = 1000U;

	// light saver off renders steady top leds and visualizer normally
	for (unsigned i = 0U; i < 120U; ++i, t += 5U) {
		panel_render(&p, CYBT_STATE_IDLE, true, 0x80A0C0E0U, t);
	}
	assert(p.pwm_on && any_lit(p.top) && any_lit(p.side) && sp1_saver_idle_side(&p.saver));

	// fn solo short-tap toggles light saver on: immediate dark, zero p1..p4 flash
	sp1_btn_state_t st;
	sp1_btn_init(&st);
	assert(!stable(&st, 0, 0, false, t));
	t += 20U;
	assert(!stable(&st, 0, 0, true, t));
	t += 100U;
	assert(stable(&st, 0, 0, false, t) == SP1_BTN_SAVER);
	panel_set_saver(&p, true);
	for (unsigned i = 0U; i < 200U; ++i, t += 20U) {
		// bt connects while dark: tracked silently without lighting any led
		const cybt_state_t bts = i < 20U ? CYBT_STATE_IDLE : CYBT_STATE_STREAMING;

		panel_render(&p, bts, true, 0xE0E0E0E0U, t);
		assert(!p.pwm_on && !any_lit(p.top) && !any_lit(p.side) && !sp1_saver_idle_side(&p.saver));
	}

	// setting changes (t1..t4, vol, fader, fn+chords, cli wake) wake leds for 1.8 s then return dark
	const int16_t face[] = { 241, 455, 819, 1365 };
	const uint32_t taps[] = {
		SP1_BTN_TOGGLE_SPATIAL, SP1_BTN_TOGGLE_LOUD,
		SP1_BTN_CYCLE_PROFILE, SP1_BTN_TOGGLE_FADERS,
	};
	const uint32_t chords[] = {
		SP1_BTN_USB_MODE, SP1_BTN_DYSON_ANC,
		SP1_BTN_DYSON_EQ, SP1_BTN_DYSON_FAN,
	};
	for (unsigned i = 0U; i < 4U; ++i) {
		// face tap t1..t4
		assert(!stable(&st, face[i], 0, false, t));
		t += 40U;
		assert(stable(&st, 0, 0, false, t) == taps[i]);
		if (taps[i] == SP1_BTN_CYCLE_PROFILE) {
			p.top_mode = SP1_TOP_PRESET;
			p.top_start_ms = t;
		}
		sp1_saver_wake(&p.saver, t);
		panel_render(&p, CYBT_STATE_STREAMING, true, 0xE0E0E0E0U, t);
		assert(p.pwm_on && any_lit(p.top) && !any_lit(p.side));
		panel_render(&p, CYBT_STATE_STREAMING, true, 0xE0E0E0E0U, t + SP1_SAVER_WAKE_MS - 1U);
		assert(p.pwm_on && any_lit(p.top) && !any_lit(p.side));
		t += SP1_SAVER_WAKE_MS;
		panel_render(&p, CYBT_STATE_STREAMING, true, 0xE0E0E0E0U, t);
		assert(!p.pwm_on && !any_lit(p.top) && !any_lit(p.side));

		// fn+t1..t4 chord
		assert(stable(&st, face[i], 0, true, t) == chords[i]);
		p.top_mode = SP1_TOP_SELECT;
		p.top_start_ms = t;
		p.top_bar_count = (uint8_t)(i + 1U);
		sp1_saver_wake(&p.saver, t);
		panel_render(&p, CYBT_STATE_STREAMING, true, 0xE0E0E0E0U, t);
		assert(p.pwm_on && p.top[i] == SP1_LED_ACTIVE_PCT && !any_lit(p.side));
		assert(!stable(&st, 0, 0, false, t + 40U));
		t += SP1_SAVER_WAKE_MS;
		panel_render(&p, CYBT_STATE_STREAMING, true, 0xE0E0E0E0U, t);
		assert(!p.pwm_on && !any_lit(p.top) && !any_lit(p.side));
	}

	// volume button wakes top leds and side volume bar, then returns completely dark
	assert(stable(&st, 0, 1930, false, t) == SP1_BTN_VOL_UP);
	p.vol_bar = true;
	p.vol_stamp = t;
	p.vol_until = t + 1500U;
	sp1_saver_wake(&p.saver, t);
	panel_render(&p, CYBT_STATE_STREAMING, true, 0xE0E0E0E0U, t);
	assert(p.pwm_on && any_lit(p.top) && any_lit(p.side));
	assert(stable(&st, 0, 0, false, t + 40U) == SP1_BTN_VOL_REL);
	// after 1500 ms side bar clears while top finishes wake, at 1800 ms all dark
	panel_render(&p, CYBT_STATE_STREAMING, true, 0xE0E0E0E0U, t + 1500U);
	assert(p.pwm_on && any_lit(p.top) && !any_lit(p.side));
	t += SP1_SAVER_WAKE_MS;
	panel_render(&p, CYBT_STATE_STREAMING, true, 0xE0E0E0E0U, t);
	assert(!p.pwm_on && !any_lit(p.top) && !any_lit(p.side));

	// slider movement wakes top leds and side fader bar, then returns completely dark
	sp1_fader_t f = {0};
	float fv = 0.0f;
	for (unsigned i = 0U; i < 6U; ++i) assert(sp1_fader_poll(&f, 2000, true, &fv) == SP1_FADER_IDLE);
	bool moved = false;
	for (unsigned i = 0U; i < 20U; ++i) {
		if (sp1_fader_poll(&f, 3400, true, &fv) == SP1_FADER_MOVED) {
			moved = true;
			break;
		}
	}
	assert(moved);
	p.fader_bar = true;
	p.fader_stamp = t;
	p.fader_until = t + 900U;
	sp1_saver_wake(&p.saver, t);
	panel_render(&p, CYBT_STATE_STREAMING, true, 0xE0E0E0E0U, t);
	assert(p.pwm_on && any_lit(p.top) && any_lit(p.side));
	t += SP1_SAVER_WAKE_MS;
	panel_render(&p, CYBT_STATE_STREAMING, true, 0xE0E0E0E0U, t);
	assert(!p.pwm_on && !any_lit(p.top) && !any_lit(p.side));

	// cli setting change wake refreshes window and returns dark across uint32 wraparound
	t = UINT32_MAX - 500U;
	sp1_saver_wake(&p.saver, t);
	panel_render(&p, CYBT_STATE_STREAMING, true, 0xE0E0E0E0U, t);
	assert(p.pwm_on && any_lit(p.top) && !any_lit(p.side));
	t += 1000U;
	sp1_saver_wake(&p.saver, t);
	panel_render(&p, CYBT_STATE_STREAMING, true, 0xE0E0E0E0U, t + SP1_SAVER_WAKE_MS - 1U);
	assert(p.pwm_on && any_lit(p.top) && !any_lit(p.side));
	t += SP1_SAVER_WAKE_MS;
	panel_render(&p, CYBT_STATE_STREAMING, true, 0xE0E0E0E0U, t);
	assert(!p.pwm_on && !any_lit(p.top) && !any_lit(p.side));

	// toggling light saver off emits zero p1..p4 flash burst and resumes normal steady rendering
	panel_set_saver(&p, false);
	panel_render(&p, CYBT_STATE_STREAMING, true, 0xE0E0E0E0U, t);
	assert(p.pwm_on && any_lit(p.top) && !any_lit(p.side) && sp1_saver_idle_side(&p.saver));
	// visualizer fades in smoothly rather than flashing
	for (unsigned i = 1U; i <= 100U; ++i) {
		panel_render(&p, CYBT_STATE_STREAMING, true, 0xE0E0E0E0U, t + i * 5U);
		if (i == 1U) assert(p.side[3] <= 2U && !p.side[0]);
	}
	assert(p.pwm_on && any_lit(p.top) && any_lit(p.side));
}

static uint8_t spatial_led(sp1_spatial_mode_t mode)
{
	uint8_t top[4];

	sp1_led_compute_top(top, SP1_TOP_STEADY, sp1_spatial_level(mode), false, true, false, 0, 0, 0);
	return top[0];
}

static void test_spatial_tap(void)
{
	const sp1_spatial_mode_t want[] = {SP1_SPATIAL_APPLE, SP1_SPATIAL_DOLBY, SP1_SPATIAL_OFF, SP1_SPATIAL_APPLE};
	const uint8_t duty[] = {32, 100, 0, 32};

	assert(spatial_led(SP1_SPATIAL_CROSSFEED) == 32);
	assert(sp1_spatial_next(SP1_SPATIAL_CROSSFEED) == SP1_SPATIAL_OFF);
	for (unsigned t = 0; t < SP1_ATMOS_TARGET_COUNT; ++t) {
		sp1_prefs_t p = { .atmos_target = (uint8_t)t };

		for (unsigned i = 0; i < 4; ++i) {
			sp1_prefs_set_spatial(&p, sp1_spatial_next((sp1_spatial_mode_t)p.spatial_mode));
			assert(p.spatial_mode == want[i] && spatial_led(want[i]) == duty[i]);
		}
	}
}

static sp1_spatial_mode_t bed_choice(const sp1_prefs_t *p)
{
	return sp1_bed_spatial(p->atmos_off ? SP1_ATMOS_OFF : SP1_ATMOS_MID, (sp1_atmos_target_t)p->atmos_target);
}

// 2.0 and the beds hold one choice, a bed plays dolby where 2.0 has nothing it could follow
static void test_spatial_shared(void)
{
	for (unsigned start = 0; start <= SP1_SPATIAL_DOLBY; ++start) {
		for (unsigned m = 0; m <= SP1_SPATIAL_DOLBY; ++m) {
			sp1_prefs_t p = { .version = SP1_PREFS_VERSION, .surround = 1U };

			sp1_prefs_set_spatial(&p, (sp1_spatial_mode_t)start);
			sp1_prefs_set_spatial(&p, (sp1_spatial_mode_t)m);
			assert(p.spatial_mode == m && bed_choice(&p) == (m == SP1_SPATIAL_APPLE ? SP1_SPATIAL_APPLE : SP1_SPATIAL_DOLBY));
			sp1_prefs_sanitize(&p, sizeof(p));
			assert(p.spatial_mode == m && !p.atmos_off);
			// a bed off by hand is remembered next to it
			p.atmos_off = 1U;
			sp1_prefs_set_spatial(&p, (sp1_spatial_mode_t)m);
			assert(bed_choice(&p) == SP1_SPATIAL_OFF && p.spatial_mode == m);
		}
		for (unsigned t = 0; t < SP1_ATMOS_TARGET_COUNT; ++t) {
			sp1_prefs_t p = {0};
			const bool apple = t == SP1_ATMOS_TARGET_APPLE;

			sp1_prefs_set_spatial(&p, (sp1_spatial_mode_t)start);
			sp1_prefs_set_target(&p, (sp1_atmos_target_t)t);
			assert(p.atmos_target == t);
			assert(p.spatial_mode == (apple ? SP1_SPATIAL_APPLE : start == SP1_SPATIAL_APPLE ? SP1_SPATIAL_DOLBY : start));
		}
	}
}

static int16_t fader_raw(float u) { return (int16_t)(SP1_FADER_RAW_MIN + u * (SP1_FADER_RAW_MAX - SP1_FADER_RAW_MIN)); }

// counts events while the slider settles at u
static void slide(sp1_fader_t *f, float u, bool live, unsigned *moved, unsigned *locked)
{
	*moved = *locked = 0U;
	for (unsigned i = 0; i < 40; ++i) {
		float v = -1.0f;
		const sp1_fader_evt_t e = sp1_fader_poll(f, fader_raw(u), live, &v);

		*moved += e == SP1_FADER_MOVED;
		*locked += e == SP1_FADER_LOCKED;
		if (e == SP1_FADER_MOVED) assert(v == f->val);
	}
}

static void test_tone_faders(void)
{
	sp1_fader_t f[4] = {0};
	unsigned moved, locked;

	for (uint8_t i = 0; i < 4; ++i) {
		assert(sp1_fader_live(i, true) && sp1_fader_live(i, false) == (i == 0U));
		slide(&f[i], 0.5f, true, &moved, &locked);
		assert(!moved && !locked);
		slide(&f[i], 0.7f, true, &moved, &locked);
		assert(moved && !locked);
	}
	// tone off locks f2..f4 only
	for (uint8_t i = 0; i < 4; ++i) {
		slide(&f[i], 0.3f, sp1_fader_live(i, false), &moved, &locked);
		assert(i ? !moved && locked : moved && !locked);
	}
	// tone back on: a 2.5% nudge moves f1 at once, f2..f4 wait for 4%
	sp1_fader_park_tone(f);
	for (uint8_t i = 0; i < 4; ++i) {
		slide(&f[i], f[i].val + 0.025f, sp1_fader_live(i, true), &moved, &locked);
		assert(!locked && (moved != 0U) == (i == 0U));
		slide(&f[i], f[i].anchor + 0.08f, sp1_fader_live(i, true), &moved, &locked);
		assert(i == 0U || moved);
	}
}

// a first sample that is far off must not take the fader over, wherever it really stands
static void test_fader_glitch(void)
{
	for (unsigned at = 0; at < 3U; ++at) {
		for (int bad = 0; bad <= 4095; bad += 455) {
			sp1_fader_t f = {0};
			float v = -1.0f;

			for (unsigned i = 0; i < 200U; ++i) {
				assert(sp1_fader_poll(&f, i == at ? (int16_t)bad : 2000, true, &v) == SP1_FADER_IDLE);
			}
			assert(!f.caught && fabsf(f.anchor - sp1_fader_norm(2000)) < 1e-4f);
		}
	}
}

// the ends snap, the travel to pick a fader up does not
static void test_fader_ends(void)
{
	static const struct { float from, to; bool caught; } way[] = {
		{ 0.039f, 0.042f, false }, { 0.039f, 0.081f, true }, { 0.0f, 0.038f, false }, { 0.0f, 0.045f, true },
		{ 0.961f, 0.958f, false }, { 0.961f, 0.919f, true }, { 1.0f, 0.962f, false }, { 1.0f, 0.955f, true },
		{ 0.5f, 0.538f, false }, { 0.5f, 0.543f, true }, { 0.081f, 0.03f, true }, { 0.919f, 0.97f, true },
	};

	for (unsigned i = 0; i < sizeof(way) / sizeof(way[0]); ++i) {
		// at boot, and after the tone faders were off
		for (unsigned parked = 0; parked < 2; ++parked) {
			sp1_fader_t f[4] = {0};
			unsigned moved, locked;

			slide(&f[1], parked ? 0.5f : way[i].from, true, &moved, &locked);
			if (parked) {
				slide(&f[1], way[i].from, false, &moved, &locked);
				assert(!moved);
				sp1_fader_park_tone(f);
			}
			slide(&f[1], way[i].to, true, &moved, &locked);
			assert((moved != 0U) == way[i].caught && !locked && f[1].caught == way[i].caught);
			if (way[i].to < SP1_FADER_SNAP_LO) assert(f[1].val == 0.0f);
			else if (way[i].to > SP1_FADER_SNAP_HI) assert(f[1].val == 1.0f);
			else if (moved) assert(fabsf(f[1].val - way[i].to) < SP1_FADER_DEADBAND);
		}
	}
}

static void test_mailbox(void)
{
	sp1_mailbox_t m = { .write = 1, .read = 2 };
	sp1_controls_t c = {0};
	assert(!sp1_controls_take(&m));
	for (unsigned i = 1; i < 1000; ++i) {
		c.profile_id = i;
		sp1_controls_publish(&m, &c);
		const sp1_controls_t *active = sp1_controls_take(&m);
		assert(active && active->profile_id == i);
		for (unsigned j = 0; j < 3; ++j) {
			c.profile_id = i + j + 1;
			sp1_controls_publish(&m, &c);
			assert(active->profile_id == i);
		}
		assert(sp1_controls_take(&m)->profile_id == i + 3);
		assert(!sp1_controls_take(&m));
	}
}
int main(void)
{
	test_lines();
	test_overload_guard();
	test_route();
	test_bt_cinema();
	test_phone_input();
	test_prefs();
	test_bt_leds();
	test_pairing_leds();
	test_side_chords();
	test_saver_tap();
	test_saver_ux();
	test_mailbox();
	test_spatial_tap();
	test_spatial_shared();
	test_surround_prefs();
	test_visual();
	test_tone_faders();
	test_fader_glitch();
	test_fader_ends();
	// ratiometric 12-bit ladder decode bounds (full scale 4096)
	assert(sp1_btn_decode_l1(-5) == SP1_L1_NONE);
	assert(sp1_btn_decode_l1(0) == SP1_L1_NONE);
	assert(sp1_btn_decode_l1(119) == SP1_L1_NONE);
	const int16_t face[] = {241, 455, 819, 1365};
	const sp1_l1_btn_t face_keys[] = {SP1_L1_T1, SP1_L1_T2, SP1_L1_T3, SP1_L1_T4};
	for (int i = 0; i < 4; ++i) assert(sp1_btn_decode_l1(face[i]) == face_keys[i]);
	assert(sp1_btn_decode_l1(1475) == SP1_L1_T1_T4);
	assert(sp1_btn_decode_l1(2048) == SP1_L1_PLAY);
	assert(sp1_btn_decode_l1(2200) == SP1_L1_NONE);

	assert(sp1_btn_decode_l2(0) == SP1_L2_NONE);
	assert(sp1_btn_decode_l2(226) == SP1_L2_NONE);
	const int16_t side[] = {450, 850, 1380, 1930};
	const sp1_l2_btn_t side_keys[] = {SP1_L2_PREV, SP1_L2_VOL_DN, SP1_L2_NEXT, SP1_L2_VOL_UP};
	for (int i = 0; i < 4; ++i) assert(sp1_btn_decode_l2(side[i]) == side_keys[i]);
	assert(sp1_btn_decode_l2(2200) == SP1_L2_NONE);

	sp1_btn_state_t st;
	sp1_btn_init(&st);
	assert(!stable(&st, 1365, 0, false, 0));
	assert(!stable(&st, 1365, 0, false, 6000));
	assert(!stable(&st, 0, 0, true, 6100));
	assert(!stable(&st, 0, 0, true, 7000));
	assert(!stable(&st, 0, 0, false, 7100));
	assert(!sp1_btn_step(&st, 241, 0, false, 7200));
	assert(!stable(&st, 0, 0, false, 7220));

	// solo face taps commit on release; fn+t1..t4 fire manual chords
	const uint32_t taps[] = {
		SP1_BTN_TOGGLE_SPATIAL, SP1_BTN_TOGGLE_LOUD,
		SP1_BTN_CYCLE_PROFILE, SP1_BTN_TOGGLE_FADERS
	};
	const uint32_t chords[] = {
		SP1_BTN_USB_MODE, SP1_BTN_DYSON_ANC,
		SP1_BTN_DYSON_EQ, SP1_BTN_DYSON_FAN
	};
	for (int i = 0; i < 4; ++i) {
		assert(stable(&st, face[i], 0, false, 0) == 0U);
		assert(!stable(&st, face[i], 0, false, 50));
		assert(stable(&st, 0, 0, false, 80) == taps[i]);
		assert(stable(&st, face[i], 0, true, 100) == chords[i]);
		assert(!stable(&st, 0, 0, true, 130));
		assert(!stable(&st, 0, 0, true, 5000));
		assert(!stable(&st, 0, 0, false, 5010));
	}

	// stagger: t1/t2/t3 landing before fn fires chord without solo misfire
	for (int i = 0; i < 4; ++i) {
		assert(stable(&st, face[i], 0, false, 0) == 0U);
		assert(stable(&st, face[i], 0, true, 10) == chords[i]);
		assert(!stable(&st, 0, 0, false, 40));
	}

	// fn+t4 is dyson fan, never dfu even when held > 3 s
	assert(stable(&st, 1365, 0, true, 0) == SP1_BTN_DYSON_FAN);
	assert(!sp1_btn_step(&st, 1365, 0, true, 4000));
	assert(!stable(&st, 0, 0, false, 4020));

	// side ladder works solo, under fn the media keys turn into input and output on release
	const uint32_t edges[] = {SP1_BTN_MEDIA_PREV, SP1_BTN_VOL_DN, SP1_BTN_MEDIA_NEXT, SP1_BTN_VOL_UP};
	for (int i = 0; i < 4; ++i) {
		assert(stable(&st, 0, side[i], false, 20) == edges[i]);
		assert(!stable(&st, 0, side[i], false, 30));
		assert(stable(&st, 0, 0, false, 40) == (i % 2 ? SP1_BTN_VOL_REL : 0U));
		assert(stable(&st, 0, side[i], true, 60) == 0U);
		assert(stable(&st, 0, 0, false, 80) == (i == 0 ? SP1_BTN_OUTPUT : i == 2 ? SP1_BTN_INPUT : 0U));
	}

	// vol+/- does not cancel play rewind scrub (350 ms hold)
	assert(SP1_SCRUB_MS == 350U && SP1_FN_SOLO_MS == 550U);
	assert(!stable(&st, 2048, 0, false, 100));
	assert(!sp1_btn_step(&st, 2048, 0, false, 450));
	assert(sp1_btn_step(&st, 2048, 0, false, 451) == SP1_BTN_REW);
	assert(stable(&st, 2048, 1930, false, 500) == SP1_BTN_VOL_UP);
	assert(stable(&st, 2048, 0, false, 550) == SP1_BTN_VOL_REL);
	assert(stable(&st, 0, 0, false, 600) == SP1_BTN_SCRUB_END);

	// play tap and fn ff (550 ms hold) / fn+play pair
	assert(!stable(&st, 2048, 0, false, 200));
	assert(stable(&st, 0, 0, false, 240) == SP1_BTN_MEDIA_PLAY);
	assert(!stable(&st, 0, 0, true, 900));
	assert(!sp1_btn_step(&st, 0, 0, true, 1449));
	assert(sp1_btn_step(&st, 0, 0, true, 1450) == SP1_BTN_FF);
	assert(!stable(&st, 0, 0, true, 6000));
	assert(stable(&st, 0, 0, false, 6010) == SP1_BTN_SCRUB_END);
	assert(!stable(&st, 0, 0, true, 6100));
	assert(sp1_btn_step(&st, 0, 0, true, 6650) == SP1_BTN_FF);
	assert(stable(&st, 2048, 0, true, 6750) == SP1_BTN_SCRUB_END);
	assert(sp1_btn_step(&st, 2048, 0, true, 8751) == SP1_BTN_PAIR);
	assert(!stable(&st, 0, 0, false, 8850));

	// pair -> t1+t4 dfu transition clears fired latch
	assert(!stable(&st, 2048, 0, true, 0));
	assert(sp1_btn_step(&st, 2048, 0, true, 2001) == SP1_BTN_PAIR);
	assert(!stable(&st, 1475, 0, false, 2050));
	assert(sp1_btn_step(&st, 1475, 0, false, 5051) == SP1_BTN_DFU);
	assert(!stable(&st, 0, 0, false, 5100));

	// +-10 lsb schmitt hysteresis keeps t4 power-off from jittering into dfu
	for (int hold = 0; hold < 2; ++hold) {
		assert(!stable(&st, 1412, 0, false, 0));
		uint32_t end = hold ? SP1_BTN_OFF_MS : 1500U;
		for (uint32_t age = 5; age <= end; age += 5) {
			int16_t code = (age % 10U) ? 1412 : 1428;
			assert(sp1_btn_step(&st, code, 0, false, age + 1U) ==
			       (age == SP1_BTN_OFF_MS ? SP1_BTN_SYSTEM_OFF : 0U));
			assert(st.off_hold_ms == age);
		}
		assert(stable(&st, 0, 0, false, end + 10U) == (hold ? 0U : SP1_BTN_TOGGLE_FADERS));
	}

	// t1+t4 sole dfu trigger (staggered entry)
	assert(!stable(&st, 241, 0, false, 0));
	assert(!stable(&st, 1475, 0, false, 15));
	assert(sp1_btn_step(&st, 1475, 0, false, 3016) == SP1_BTN_DFU);
	assert(!stable(&st, 241, 0, false, 3040));
	assert(!stable(&st, 0, 0, false, 3060));

	// uint32 wraparound on power-off hold
	assert(SP1_BTN_OFF_MS == 3000U);
	assert(!stable(&st, 1365, 0, false, UINT32_MAX - 100U));
	assert(!sp1_btn_step(&st, 1365, 0, false, SP1_BTN_OFF_MS - 102U));
	assert(sp1_btn_step(&st, 1365, 0, false, SP1_BTN_OFF_MS - 100U) == SP1_BTN_SYSTEM_OFF);
	assert(!stable(&st, 0, 0, false, 5000));

	// invalid ladder values cannot count as idle or function alone
	assert(!stable(&st, 1365, 0, false, 6000));
	assert(!stable(&st, 1600, 0, false, 6100));
	assert(!stable(&st, 1365, 0, false, 6200));
	assert(!stable(&st, 1365, 0, false, 12000));
	assert(!stable(&st, 0, 0, false, 12100));
	assert(!stable(&st, 0, 0, true, 13000));
	assert(!stable(&st, 1600, 0, true, 13500));
	assert(!stable(&st, 1600, 0, true, 14500));
	assert(!stable(&st, 0, 0, true, 14600));
	assert(!stable(&st, 0, 0, false, 15700));

	// chord arriving at scrub deadline takes priority
	assert(!stable(&st, 0, 0, true, 16000));
	assert(stable(&st, 241, 0, true, 16550) == SP1_BTN_USB_MODE);
	assert(!stable(&st, 0, 0, false, 16650));

	test_scrub_release();

	// apple/ios grid-aligned volume repeat: 400 ms delay, 125 ms period
	assert(SP1_VOL_RPT_DELAY_MS == 400U && SP1_VOL_RPT_PERIOD_MS == 125U);
	uint32_t next = 0;
	for (uint32_t t = 400; t <= 650; t += 125) {
		assert(!sp1_repeat_due(t - 1, 0, &next));
		assert(sp1_repeat_due(t, 0, &next));
	}
	assert(sp1_repeat_due(998, 0, &next));
	assert(!sp1_repeat_due(1122, 0, &next));
	assert(sp1_repeat_due(1123, 0, &next));

	// 16-step apple/ios volume grid across -62..0 dB with mute at step 0
	const uint8_t ios_pct[17] = { 0, 6, 13, 19, 25, 31, 38, 44, 50, 56, 63, 69, 75, 81, 88, 94, 100 };
	assert(fabsf(SP1_VOL_STEP_DB - 3.875f) < 1e-6f);
	for (int s = 0; s <= 16; ++s) {
		float db = -62.0f + (float)s * SP1_VOL_STEP_DB;
		int16_t vol_q8 = (int16_t)llroundf(db * 256.0f);
		float rt_db = (float)vol_q8 / 256.0f;
		int pct = (s == 0) ? 0 : (int)llroundf((rt_db + 62.0f) * (100.0f / 62.0f));
		int step_back = (s == 0) ? 0 : (int)llroundf((rt_db + 62.0f) * (16.0f / 62.0f));
		assert(pct == (int)ios_pct[s]);
		assert(step_back == s);
		// round-trip through 1% quantized bt echo keeps exact step
		float echo_db = -62.0f + (float)pct * 0.62f;
		int echo_step = (pct == 0) ? 0 : (int)llroundf((echo_db + 62.0f) * (16.0f / 62.0f));
		assert(echo_step == s);
	}

	uint8_t top[4];
	const uint8_t level[] = {0, SP1_LED_HALF_PCT, SP1_LED_ACTIVE_PCT};
	for (uint8_t i = 0; i < 3; ++i) {
		sp1_led_compute_top(top, SP1_TOP_STEADY, i, i != 0, false, i != 0, 1, 0, 0);
		uint8_t binary = i ? SP1_LED_ACTIVE_PCT : 0;
		assert(top[0] == level[i] && top[1] == binary && top[2] == SP1_LED_ACTIVE_PCT && top[3] == binary);
	}
	for (uint8_t i = 0; i < 4; ++i) {
		sp1_led_compute_top(top, SP1_TOP_STEADY, 0U, false, false, false, i, 0, 0);
		assert(top[2] == SP1_LED_ACTIVE_PCT);
		sp1_led_compute_top(top, SP1_TOP_STEADY, 0U, false, true, false, i, 0, 0);
		assert(top[2] == 0U);
	}

	assert(SP1_PRESET_OVERLAY_MS == 1800U);
	const sp1_top_mode_t overlays[] = {SP1_TOP_PRESET, SP1_TOP_BAR, SP1_TOP_FLASH};
	for (unsigned i = 0; i < 3; ++i) {
		uint32_t duration = i == 2 ? 360U : SP1_PRESET_OVERLAY_MS;
		assert(sp1_overlay_mode(overlays[i], duration - 1U) == overlays[i]);
		sp1_top_mode_t mode = sp1_overlay_mode(overlays[i], duration);
		assert(mode == SP1_TOP_STEADY);
		sp1_led_compute_top(top, mode, 0U, false, false, false, 2, 4, duration);
		assert(top[2] == SP1_LED_ACTIVE_PCT && !top[0] && !top[1] && !top[3]);
	}

	// peq off overlay turns all 4 top leds off
	sp1_led_compute_top(top, SP1_TOP_PRESET, 1U, true, true, true, 1U, 0U, 0U);
	assert(top[0] == 0U && top[1] == 0U && top[2] == 0U && top[3] == 0U);

	// presets are zero-based, bar and selector reserve zero for off
	const sp1_top_mode_t indicators[] = {SP1_TOP_PRESET, SP1_TOP_BAR, SP1_TOP_SELECT};
	for (size_t i = 0; i < 3; ++i) {
		sp1_top_mode_t mode = indicators[i];
		bool preset = mode == SP1_TOP_PRESET;
		for (uint8_t n = 0; n <= (preset ? 3 : 4); ++n) {
			sp1_led_compute_top(top, mode, 2, true, false, true, preset ? n : 0, preset ? 0 : n, 0);
			for (uint8_t j = 0; j < 4; ++j) {
				bool lit = mode == SP1_TOP_BAR ? j < n : j + !preset == n;
				assert(top[j] == (lit ? SP1_LED_ACTIVE_PCT : 0U));
			}
		}
	}

	// settled press on active cycled control resets to off; rapid burst advances
	sp1_cycle_state_t cyc = {0};
	assert(!sp1_cycle_in_burst(&cyc, 1U, 0U));
	assert(sp1_cycle_in_burst(&cyc, 1U, 400U));
	assert(sp1_cycle_in_burst(&cyc, 1U, 2199U));
	assert(!sp1_cycle_in_burst(&cyc, 1U, 3999U));
	cyc = (sp1_cycle_state_t){0};
	assert(!sp1_cycle_should_reset(&cyc, 1U, false, 0U));
	assert(!sp1_cycle_should_reset(&cyc, 1U, true, 400U));
	assert(!sp1_cycle_should_reset(&cyc, 1U, true, 2199U));
	assert(sp1_cycle_should_reset(&cyc, 1U, true, 3999U));
	// switching to a different control resets if active
	assert(sp1_cycle_should_reset(&cyc, 2U, true, 4100U));
	// wraparound safety
	cyc.last_id = 3U;
	cyc.last_ms = UINT32_MAX - 100U;
	assert(!sp1_cycle_should_reset(&cyc, 3U, true, 500U));
	assert(sp1_cycle_should_reset(&cyc, 3U, true, 2400U));

	// t3 peq cycle: settled starts at mode 1 (or mode 2 if already on 1); burst steps 1->2->3->4->off->1
	sp1_cycle_state_t t3 = {0};
	bool byp = true;
	uint8_t sl = 0U;
	const uint32_t times[] = { 0U, 400U, 800U, 1200U, 1600U, 2000U, 4000U, 6000U, 8000U, 8500U, 11000U };
	const bool exp_byp[]   = { false, false, false, false, true, false, false, false, false, false, false };
	const uint8_t exp_sl[] = { 0U, 1U, 2U, 3U, 3U, 0U, 1U, 0U, 1U, 2U, 0U };
	for (size_t i = 0; i < sizeof(times) / sizeof(times[0]); ++i) {
		bool in_burst = sp1_cycle_in_burst(&t3, 2U, times[i]);
		if (!in_burst) {
			if (!byp && sl == 0U) sl = 1U;
			else { byp = false; sl = 0U; }
		} else if (byp) { byp = false; sl = 0U; }
		else if (sl >= 3U) byp = true;
		else sl++;
		assert(byp == exp_byp[i] && sl == exp_sl[i]);
	}

	for (uint32_t t = 0; t <= 200; t += 100) {
		sp1_led_compute_top(top, SP1_TOP_FLASH, 2, true, false, true, 0, 0, t);
		uint8_t expected = t == 100 ? 0 : SP1_LED_ACTIVE_PCT;
		assert(top[0] == expected && top[3] == expected);
	}

	// side bar priority
	assert(sp1_side_bar_pick(true, 0U, false, 0U) == 1U);
	assert(sp1_side_bar_pick(true, 100U, true, 50U) == 1U);
	assert(sp1_side_bar_pick(true, 100U, true, 120U) == 2U);
	assert(sp1_side_bar_pick(true, 100U, true, 100U) == 1U);
	assert(sp1_side_bar_pick(false, 200U, true, 120U) == 2U);
	assert(sp1_side_bar_pick(false, 0U, false, 0U) == 0U);
	assert(sp1_side_bar_pick(true, 10U, true, 0xFFFFFFF0U) == 1U);

	sp1_consumer_t cc = {0};
	sp1_cc_push(&cc, 8, true);
	sp1_cc_push(&cc, 32, true);
	sp1_cc_push(&cc, 8, false);
	sp1_cc_push(&cc, 32, false);
	assert(sp1_cc_pop(&cc) == 8 && sp1_cc_pop(&cc) == 40);
	assert(sp1_cc_pop(&cc) == 32 && sp1_cc_pop(&cc) == 0);
	for (int i = 0; i < 20; i++) sp1_cc_push(&cc, 16, true);
	sp1_cc_push(&cc, 16, false);
	while (cc.count > 1) (void)sp1_cc_pop(&cc);
	assert(sp1_cc_pop(&cc) == 0);
	for (unsigned i = 0; i < 4; ++i) {
		assert(cybt_scrub_opcode(i < 2, !(i & 1)) == 0x1106 + i);
	}

	assert(SP1_CC_VOL_UP == 0x20U && SP1_CC_VOL_DOWN == 0x40U);
	for (int was = 0; was <= 100; ++was) {
		for (int pct = 0; pct <= 100; ++pct) {
			const int step = pct - was, size = step < 0 ? -step : step;
			const int taps = sp1_dial_taps((uint8_t)was, (uint8_t)pct);

			assert((taps < 0 ? -taps : taps) == (size <= 3 ? 0 : size < 9 ? 1 : 2));
			assert(!taps || (taps > 0) == (step > 0));
		}
	}

	sp1_fader_t fd = { 0 };
	float val = -1.0f;
	assert(!sp1_fader_step(&fd, 4050, &val));
	assert(val == 1.0f);
	assert(!sp1_fader_step(&fd, 100, &val));
	assert(!sp1_fader_step(&fd, 4050, &val));
	for (int i = 0; i < 20; i++) {
		(void)sp1_fader_step(&fd, 40, &val);
	}
	assert(fd.val == 0.0f);
	assert(!sp1_fader_step(&fd, 70, &val));
	bool moved = false;
	for (int i = 0; i < 20; i++) {
		moved |= sp1_fader_step(&fd, 2041, &val);
	}
	assert(moved && fabsf(fd.val - sp1_fader_norm(2041)) < SP1_FADER_DEADBAND);
	for (int i = 0; i < 20; i++) {
		(void)sp1_fader_step(&fd, 4050, &val);
	}
	assert(fd.val == 1.0f);

	puts("SP1 UI LADDER & BUTTON TESTS: PASS");
	return 0;
}
