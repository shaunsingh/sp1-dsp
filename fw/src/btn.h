#ifndef SP1_BTN_H
#define SP1_BTN_H

#include <stdbool.h>
#include <stdint.h>

typedef enum {
	SP1_L1_NONE = 0,
	SP1_L1_PLAY,
	SP1_L1_T1,
	SP1_L1_T2,
	SP1_L1_T3,
	SP1_L1_T4,
	SP1_L1_T1_T4,
} sp1_l1_btn_t;

typedef enum {
	SP1_L2_NONE = 0,
	SP1_L2_VOL_UP,
	SP1_L2_VOL_DN,
	SP1_L2_NEXT,
	SP1_L2_PREV,
} sp1_l2_btn_t;

typedef enum {
	SP1_BTN_NONE = 0,
	SP1_BTN_TOGGLE_BYPASS = 1U << 0,
	SP1_BTN_CYCLE_SLOT    = 1U << 1,
	SP1_BTN_CYCLE_OUTPUT  = 1U << 2,
	SP1_BTN_TOGGLE_LOCK   = 1U << 3,
	SP1_BTN_TOGGLE_MUTE   = 1U << 4,
	SP1_BTN_CYCLE_SPATIAL = 1U << 5,
	SP1_BTN_CYCLE_LOUD    = 1U << 6,
	SP1_BTN_VOL_UP        = 1U << 7,
	SP1_BTN_VOL_DN        = 1U << 8,
	SP1_BTN_BT_PAIR       = 1U << 9,
	SP1_BTN_DFU           = 1U << 10,
	SP1_BTN_SYSTEM_OFF    = 1U << 11,
} sp1_btn_evt_t;

typedef struct {
	sp1_l1_btn_t l1_prev, l1_cand;
	uint8_t l1_cnt;
	sp1_l2_btn_t l2_prev, l2_cand;
	uint8_t l2_cnt;
	uint32_t fn_down_ms;
	bool fn_was_down;
	uint32_t t14_down_ms;
	bool t14_was_down;
} sp1_btn_state_t;

static inline sp1_l1_btn_t sp1_btn_decode_l1(int16_t raw)
{
	if (raw < 110) return SP1_L1_NONE;
	if (raw <= 307) return SP1_L1_T1;
	if (raw <= 487) return SP1_L1_T2;
	if (raw >= 650 && raw <= 794) return SP1_L1_T3;
	if (raw >= 1154 && raw <= 1255) return SP1_L1_T4;
	if (raw >= 1256 && raw <= 1346) return SP1_L1_T1_T4;
	if (raw >= 1773 && raw <= 1839) return SP1_L1_PLAY;
	return SP1_L1_NONE;
}

static inline sp1_l2_btn_t sp1_btn_decode_l2(int16_t raw)
{
	if (raw < 200) return SP1_L2_NONE;
	if (raw < 560) return SP1_L2_PREV;
	if (raw < 950) return SP1_L2_VOL_DN;
	if (raw < 1500) return SP1_L2_NEXT;
	if (raw <= 1909) return SP1_L2_VOL_UP;
	return SP1_L2_NONE;
}

static inline uint32_t sp1_btn_step(sp1_btn_state_t *st, int16_t raw_l1, int16_t raw_l2,
				    bool fn, uint32_t now_ms)
{
	uint32_t ev = 0U;
	sp1_l1_btn_t l1_raw = sp1_btn_decode_l1(raw_l1);
	sp1_l2_btn_t l2_raw = sp1_btn_decode_l2(raw_l2);

	// 2-sample debounce ignores mid-transition ladder values
	if (l1_raw == st->l1_cand) {
		if (st->l1_cnt < 2U) st->l1_cnt++;
	} else {
		st->l1_cand = l1_raw;
		st->l1_cnt = 1U;
	}
	if (l2_raw == st->l2_cand) {
		if (st->l2_cnt < 2U) st->l2_cnt++;
	} else {
		st->l2_cand = l2_raw;
		st->l2_cnt = 1U;
	}
	sp1_l1_btn_t l1 = (st->l1_cnt >= 2U) ? st->l1_cand : st->l1_prev;
	sp1_l2_btn_t l2 = (st->l2_cnt >= 2U) ? st->l2_cand : st->l2_prev;

	if (l1 == SP1_L1_T1_T4) {
		if (!st->t14_was_down) {
			st->t14_was_down = true;
			st->t14_down_ms = now_ms;
		} else if ((now_ms - st->t14_down_ms) >= 3000U) {
			ev |= SP1_BTN_DFU;
		}
	} else {
		st->t14_was_down = false;
	}

	if (fn) {
		if (!st->fn_was_down) {
			st->fn_was_down = true;
			st->fn_down_ms = now_ms;
		} else if (l1 == SP1_L1_PLAY && (now_ms - st->fn_down_ms) >= 2000U) {
			ev |= SP1_BTN_BT_PAIR;
			st->fn_down_ms = now_ms;
		} else if ((now_ms - st->fn_down_ms) >= 3000U) {
			if (l1 == SP1_L1_T4) ev |= SP1_BTN_DFU;
			else if (l1 == SP1_L1_NONE && l2 == SP1_L2_NONE) ev |= SP1_BTN_SYSTEM_OFF;
		}
	} else {
		st->fn_was_down = false;
	}

	if (l1 != st->l1_prev) {
		if (fn && l1 == SP1_L1_T1) ev |= SP1_BTN_CYCLE_SPATIAL;
		else if (fn && l1 == SP1_L1_T2) ev |= SP1_BTN_CYCLE_LOUD;
		else if (!fn) {
			switch (l1) {
			case SP1_L1_T1:   ev |= SP1_BTN_TOGGLE_BYPASS; break;
			case SP1_L1_T2:   ev |= SP1_BTN_CYCLE_SLOT; break;
			case SP1_L1_T3:   ev |= SP1_BTN_CYCLE_OUTPUT; break;
			case SP1_L1_T4:   ev |= SP1_BTN_TOGGLE_LOCK; break;
			case SP1_L1_PLAY: ev |= SP1_BTN_TOGGLE_MUTE; break;
			default: break;
			}
		}
	}
	st->l1_prev = l1;

	if (l2 != st->l2_prev) {
		if (l2 == SP1_L2_VOL_UP) ev |= SP1_BTN_VOL_UP;
		else if (l2 == SP1_L2_VOL_DN) ev |= SP1_BTN_VOL_DN;
	}
	st->l2_prev = l2;
	return ev;
}

#endif
