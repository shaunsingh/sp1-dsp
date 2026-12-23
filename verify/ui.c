#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "../fw/src/btn.h"
#include "../fw/src/consumer.h"
#include "../fw/src/route.h"
#include "../fw/src/controls.h"
#include "../fw/src/guard.h"
#include "../fw/src/line.h"
#include "avrcp.h"

// 128 byte receive ring as filled by the usb callback and drained by the main loop
static unsigned run_lines(const char *in, size_t n, char last[96], unsigned *bad)
{
	static sp1_line_t line;
	const size_t put = n > 128U ? 128U : n;
	unsigned ready = 0U;

	*bad = 0U;
	for (size_t i = 0U; i < put; ++i) {
		sp1_line_event_t e = sp1_line_feed(&line, in[i]);
		if (e == SP1_LINE_READY && line.text[0]) {
			++ready;
			memcpy(last, line.text, sizeof(line.text));
		}
		*bad += e == SP1_LINE_BAD;
	}
	if (put < n) sp1_line_lost(&line);
	return ready;
}

static void test_line_loss(void)
{
	char last[96] = "", flood[130];
	unsigned bad;

	// the tail of dfuX is lost in the full ring, the next newline must not run dfu
	memset(flood, '\n', 125);
	memcpy(flood + 125, "dfuX\n", 5);
	assert(run_lines(flood, 130, last, &bad) == 0U && bad == 0U);
	assert(run_lines("\n", 1, last, &bad) == 0U && bad == 1U);
	assert(run_lines("status\r\nperf\n", 13, last, &bad) == 2U && bad == 0U && !strcmp(last, "perf"));
	// a loss right after a carriage return still needs a fresh terminator
	memset(flood, 'x', 40);
	memset(flood + 40, '\r', 90);
	assert(run_lines(flood, 130, last, &bad) == 1U);
	assert(run_lines("dfu\n", 4, last, &bad) == 0U && bad == 1U);
	assert(run_lines("dfu\n", 4, last, &bad) == 1U && !strcmp(last, "dfu"));
	char longest[120];
	memset(longest, 'a', sizeof(longest));
	longest[95] = longest[119] = '\n';
	assert(run_lines(longest, 96, last, &bad) == 1U && strlen(last) == 95U);
	memset(longest, 'a', 119);
	assert(run_lines(longest, 120, last, &bad) == 0U && bad == 1U);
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
		bool waited = fill >= 6U;
		if (waited) {
			drained += period;
			now = drained;
			--fill;
		}
		now += period * load / 100;
		if (spike && b % spike == 0U) now += period * 0.4;
		++fill;
		if (sp1_guard_step(&g, waited, (uint32_t)(uint64_t)now)) {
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
	// F1 / D-A: safe when unconfirmed/pending/unknown, no double-attenuation across Q8 round-trip
	assert(sp1_bt_effective_trim_db(-40.0f, false, false, 36, 6.0f) == -40.0f);
	assert(sp1_bt_effective_trim_db(-40.0f, true, true, 36, 6.0f) == -40.0f);
	assert(sp1_bt_effective_trim_db(-40.0f, true, false, 0xFFU, 6.0f) == -40.0f);
	assert(sp1_bt_effective_trim_db(3.0f, false, false, 100, 6.0f) == 0.0f);
	assert(sp1_bt_effective_trim_db(-30.0f, true, false, 36, 6.0f) == 6.0f);
	const float reserves[] = { 0.0f, 3.0f, 6.0f, 18.06f };
	for (size_t ri = 0; ri < 4; ++ri) {
		float res = reserves[ri];
		for (uint8_t pct = 0; pct <= 100; ++pct) {
			float remote_db = -62.0f + (float)pct * 0.62f - res;
			float clamped_db = fmaxf(-62.0f, fminf(0.0f, remote_db));
			int16_t q8 = (int16_t)llroundf(clamped_db * 256.0f);
			float hw_db = (float)q8 / 256.0f + res;
			float trim = sp1_bt_effective_trim_db(hw_db, true, false, pct, res);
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
	test_line_loss();
	test_overload_guard();
	test_route();
	test_bt_leds();
	test_mailbox();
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

	// side ladder works solo and ignores media edges while fn is held
	const uint32_t edges[] = {SP1_BTN_MEDIA_PREV, SP1_BTN_VOL_DN, SP1_BTN_MEDIA_NEXT, SP1_BTN_VOL_UP};
	for (int i = 0; i < 4; ++i) {
		assert(stable(&st, 0, side[i], false, 20) == edges[i]);
		assert(!stable(&st, 0, side[i], false, 30));
		assert(stable(&st, 0, 0, false, 40) == (i % 2 ? SP1_BTN_VOL_REL : 0U));
		assert(stable(&st, 0, side[i], true, 60) == 0U);
		assert(!stable(&st, 0, 0, false, 80));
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
		uint32_t end = hold ? 5000U : 1500U;
		for (uint32_t age = 5; age <= end; age += 5) {
			int16_t code = (age % 10U) ? 1412 : 1428;
			assert(sp1_btn_step(&st, code, 0, false, age + 1U) ==
			       (age == 5000U ? SP1_BTN_SYSTEM_OFF : 0U));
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
	assert(!stable(&st, 1365, 0, false, UINT32_MAX - 100U));
	assert(sp1_btn_step(&st, 1365, 0, false, 4900) == SP1_BTN_SYSTEM_OFF);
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

	puts("SP-1 UI LADDER & BUTTON TESTS: PASS");
	return 0;
}
