#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "../fw/src/btn.h"

int main(void)
{
	// raw ladder decode bounds
	assert(sp1_btn_decode_l1(-5) == SP1_L1_NONE);
	assert(sp1_btn_decode_l1(0) == SP1_L1_NONE);
	assert(sp1_btn_decode_l1(109) == SP1_L1_NONE);
	assert(sp1_btn_decode_l1(200) == SP1_L1_T1);
	assert(sp1_btn_decode_l1(400) == SP1_L1_T2);
	assert(sp1_btn_decode_l1(720) == SP1_L1_T3);
	assert(sp1_btn_decode_l1(1200) == SP1_L1_T4);
	assert(sp1_btn_decode_l1(1300) == SP1_L1_T1_T4);
	assert(sp1_btn_decode_l1(1800) == SP1_L1_PLAY);
	assert(sp1_btn_decode_l1(2200) == SP1_L1_NONE);

	assert(sp1_btn_decode_l2(0) == SP1_L2_NONE);
	assert(sp1_btn_decode_l2(199) == SP1_L2_NONE);
	assert(sp1_btn_decode_l2(400) == SP1_L2_PREV);
	assert(sp1_btn_decode_l2(750) == SP1_L2_VOL_DN);
	assert(sp1_btn_decode_l2(1200) == SP1_L2_NEXT);
	assert(sp1_btn_decode_l2(1700) == SP1_L2_VOL_UP);
	assert(sp1_btn_decode_l2(2200) == SP1_L2_NONE);

	// 2-sample debounce rejects single-sample noise glitch
	sp1_btn_state_t st = { 0 };
	assert(sp1_btn_step(&st, 200, 0, false, 0) == 0U);
	assert(sp1_btn_step(&st, 0, 0, false, 20) == 0U);
	// steady t1 press triggers once on edge
	assert(sp1_btn_step(&st, 200, 0, false, 40) == 0U);
	assert(sp1_btn_step(&st, 200, 0, false, 60) == SP1_BTN_TOGGLE_BYPASS);
	assert(sp1_btn_step(&st, 200, 0, false, 80) == 0U);
	// release
	assert(sp1_btn_step(&st, 0, 0, false, 100) == 0U);
	assert(sp1_btn_step(&st, 0, 0, false, 120) == 0U);

	// all single taps
	memset(&st, 0, sizeof(st));
	(void)sp1_btn_step(&st, 400, 0, false, 0);
	assert(sp1_btn_step(&st, 400, 0, false, 20) == SP1_BTN_CYCLE_SLOT);
	(void)sp1_btn_step(&st, 720, 0, false, 40);
	assert(sp1_btn_step(&st, 720, 0, false, 60) == SP1_BTN_CYCLE_OUTPUT);
	(void)sp1_btn_step(&st, 1200, 0, false, 80);
	assert(sp1_btn_step(&st, 1200, 0, false, 100) == SP1_BTN_TOGGLE_LOCK);
	(void)sp1_btn_step(&st, 1800, 0, false, 120);
	assert(sp1_btn_step(&st, 1800, 0, false, 140) == SP1_BTN_TOGGLE_MUTE);

	// volume steps
	memset(&st, 0, sizeof(st));
	(void)sp1_btn_step(&st, 0, 1700, false, 0);
	assert(sp1_btn_step(&st, 0, 1700, false, 20) == SP1_BTN_VOL_UP);
	(void)sp1_btn_step(&st, 0, 750, false, 40);
	assert(sp1_btn_step(&st, 0, 750, false, 60) == SP1_BTN_VOL_DN);

	// fn alone 3s -> system_off (never dfu)
	memset(&st, 0, sizeof(st));
	assert(sp1_btn_step(&st, 0, 0, true, 1000) == 0U);
	assert(sp1_btn_step(&st, 0, 0, true, 3999) == 0U);
	uint32_t ev = sp1_btn_step(&st, 0, 0, true, 4000);
	assert((ev & SP1_BTN_SYSTEM_OFF) != 0U && (ev & SP1_BTN_DFU) == 0U);

	// fn+t4 3s -> dfu (never system_off)
	memset(&st, 0, sizeof(st));
	assert(sp1_btn_step(&st, 1200, 0, true, 1000) == 0U);
	assert(sp1_btn_step(&st, 1200, 0, true, 1020) == 0U);
	ev = sp1_btn_step(&st, 1200, 0, true, 4000);
	assert((ev & SP1_BTN_DFU) != 0U && (ev & SP1_BTN_SYSTEM_OFF) == 0U);

	// t1+t4 3s -> dfu
	memset(&st, 0, sizeof(st));
	assert(sp1_btn_step(&st, 1300, 0, false, 100) == 0U);
	assert(sp1_btn_step(&st, 1300, 0, false, 120) == 0U);
	assert(sp1_btn_step(&st, 1300, 0, false, 3119) == 0U);
	assert((sp1_btn_step(&st, 1300, 0, false, 3120) & SP1_BTN_DFU) != 0U);

	// fn+play 2s -> bt pair
	memset(&st, 0, sizeof(st));
	assert(sp1_btn_step(&st, 1800, 0, true, 0) == 0U);
	assert(sp1_btn_step(&st, 1800, 0, true, 20) == 0U);
	assert(sp1_btn_step(&st, 1800, 0, true, 1999) == 0U);
	assert((sp1_btn_step(&st, 1800, 0, true, 2000) & SP1_BTN_BT_PAIR) != 0U);

	printf("SP-1 UI LADDER & BUTTON TESTS: PASS\n");
	return 0;
}
