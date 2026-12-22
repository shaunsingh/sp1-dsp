/*
 * SPDX-License-Identifier: MIT
 *
 * Single-resistor-ladder-safe SP-1 physical UX:
 *   T1 tap          -> Instant PEQ A/B bypass toggle
 *   T2 tap          -> Cycle preset slot (0..3)
 *   T3 tap          -> Output select cycle (Auto -> HP -> SPK)
 *   T4 tap          -> Fader lock/unlock toggle (DEFAULT: LOCKED)
 *   Vol+ / Vol-     -> +/-0.25 dB (synced bidirectionally with UAC2 FU)
 *   Play tap        -> Soft-ramp mute/unmute
 *   FUNCTION+T4 3s  -> Software DFU entry
 *   FUNCTION 3s     -> Clean SYSTEM_OFF power-down
 */
#include "ui.h"
#include "board_io.h"
#include "safety.h"

#include <zephyr/device.h>
#include <zephyr/drivers/adc.h>
#include <zephyr/kernel.h>

static const struct adc_dt_spec adc_chs[7] = {
	ADC_DT_SPEC_GET_BY_IDX(DT_PATH(zephyr_user), 0), /* LADDER1: Play + T1..T4 */
	ADC_DT_SPEC_GET_BY_IDX(DT_PATH(zephyr_user), 1), /* LADDER2: Vol+/-, Prev/Next */
	ADC_DT_SPEC_GET_BY_IDX(DT_PATH(zephyr_user), 2), /* Fader 1 */
	ADC_DT_SPEC_GET_BY_IDX(DT_PATH(zephyr_user), 3), /* Fader 2 */
	ADC_DT_SPEC_GET_BY_IDX(DT_PATH(zephyr_user), 4), /* Fader 3 */
	ADC_DT_SPEC_GET_BY_IDX(DT_PATH(zephyr_user), 5), /* Fader 4 */
	ADC_DT_SPEC_GET_BY_IDX(DT_PATH(zephyr_user), 6), /* VBATT */
};

enum l1_btn { L1_NONE = 0, L1_PLAY, L1_T1, L1_T2, L1_T3, L1_T4 };
enum l2_btn { L2_NONE = 0, L2_VOL_UP, L2_VOL_DN, L2_NEXT, L2_PREV };

static const sp1_ui_ops_t *g_ops;
static int16_t g_raw_adc[7];
static bool g_faders_unlocked; /* Default LOCKED so AutoEQ curves are pocket-safe */
static enum l1_btn g_l1_prev = L1_NONE;
static enum l2_btn g_l2_prev = L2_NONE;
static uint32_t g_fn_down_ms;
static bool g_fn_was_down;
static uint32_t g_vol_bar_until_ms;

static enum l1_btn decode_l1(int16_t mv)
{
	/* Wide drift-tolerant bands for single-ladder Track + Play buttons */
	if (mv > 2800) {
		return L1_NONE;
	}
	if (mv > 2200) {
		return L1_PLAY;
	}
	if (mv > 1650) {
		return L1_T1;
	}
	if (mv > 1150) {
		return L1_T2;
	}
	if (mv > 650) {
		return L1_T3;
	}
	return L1_T4;
}

static enum l2_btn decode_l2(int16_t mv)
{
	if (mv > 2800) {
		return L2_NONE;
	}
	if (mv > 2100) {
		return L2_VOL_UP;
	}
	if (mv > 1400) {
		return L2_VOL_DN;
	}
	if (mv > 750) {
		return L2_NEXT;
	}
	return L2_PREV;
}

static void read_all_adc(void)
{
	for (size_t i = 0; i < ARRAY_SIZE(adc_chs); i++) {
		int16_t sample = 0;
		struct adc_sequence seq = {
			.buffer = &sample,
			.buffer_size = sizeof(sample),
		};

		if (adc_is_ready_dt(&adc_chs[i]) &&
		    adc_sequence_init_dt(&adc_chs[i], &seq) == 0 &&
		    adc_read_dt(&adc_chs[i], &seq) == 0) {
			int32_t mv = sample;

			(void)adc_raw_to_millivolts_dt(&adc_chs[i], &mv);
			g_raw_adc[i] = (int16_t)mv;
		}
	}
}

static void update_leds(uint32_t now_ms)
{
	if (!g_ops) {
		return;
	}
	bool bypass = g_ops->get_bypass ? g_ops->get_bypass() : false;
	uint8_t slot = g_ops->get_slot ? g_ops->get_slot() : 0U;
	bool muted = g_ops->get_muted ? g_ops->get_muted() : false;

	/* Front LEDs: T1=PEQ active, T2=slot indicator pulse, T4=faders unlocked */
	sp1_led_set(0, bypass ? 8U : 60U);
	sp1_led_set(1, (slot == 1U) ? 60U : 0U);
	sp1_led_set(2, (slot == 2U) ? 60U : 0U);
	sp1_led_set(3, g_faders_unlocked ? 60U : 0U);

	/* Side/Play LEDs: volume bar briefly on adjust, breathe on mute */
	if (now_ms < g_vol_bar_until_ms && g_ops->get_vol_db) {
		float v = g_ops->get_vol_db();
		int lit = (int)((v + 62.0f) / 15.5f);

		for (uint8_t i = 0; i < 4U; i++) {
			sp1_led_set((uint8_t)(4U + i), (i <= lit) ? 65U : 0U);
		}
	} else if (muted) {
		uint8_t breath = (uint8_t)((now_ms / 16U) % 50U);

		if (breath > 25U) {
			breath = (uint8_t)(50U - breath);
		}
		sp1_led_set(4, 0U);
		sp1_led_set(5, breath);
		sp1_led_set(6, breath);
		sp1_led_set(7, 0U);
	} else {
		for (uint8_t i = 0; i < 4U; i++) {
			sp1_led_set((uint8_t)(4U + i), (i == slot) ? 25U : 0U);
		}
	}
}

int sp1_ui_init(const sp1_ui_ops_t *ops)
{
	g_ops = ops;
	g_faders_unlocked = false;

	for (size_t i = 0; i < ARRAY_SIZE(adc_chs); i++) {
		if (adc_is_ready_dt(&adc_chs[i])) {
			(void)adc_channel_setup_dt(&adc_chs[i]);
		}
	}
	return 0;
}

void sp1_ui_poll(uint32_t now_ms)
{
	read_all_adc();

	bool fn = sp1_board_fn_pressed();
	enum l1_btn l1 = decode_l1(g_raw_adc[0]);
	enum l2_btn l2 = decode_l2(g_raw_adc[1]);

	/* FUNCTION holds: FUNCTION+Play 2s -> BT pair; FUNCTION+T4 3s -> DFU; FUNCTION alone 3s -> SYSTEM_OFF */
	if (fn) {
		if (!g_fn_was_down) {
			g_fn_was_down = true;
			g_fn_down_ms = now_ms;
		} else if (l1 == L1_PLAY && (now_ms - g_fn_down_ms) >= 2000U) {
			if (g_ops && g_ops->on_bt_pair) {
				g_ops->on_bt_pair();
			}
			g_fn_down_ms = now_ms;
		} else if ((now_ms - g_fn_down_ms) >= 3000U) {
			if (l1 == L1_T4) {
				for (uint8_t k = 0; k < 2U; k++) {
					for (uint8_t i = 0; i < 8U; i++) {
						sp1_led_set(i, 80U);
					}
					k_msleep(80);
					sp1_leds_clear();
					k_msleep(80);
				}
				sp1_safety_enter_dfu();
			} else if (l1 == L1_NONE && l2 == L2_NONE) {
				sp1_safety_system_off();
			}
		}
	} else {
		g_fn_was_down = false;
	}

	/* Single-press edges on LADDER1 (FUNCTION+T1 spatial, FUNCTION+T2 loudness) */
	if (l1 != g_l1_prev && g_ops) {
		if (fn && l1 == L1_T1) {
			if (g_ops->on_cycle_spatial) {
				g_ops->on_cycle_spatial();
			}
			for (uint8_t i = 0; i < 4U; i++) {
				sp1_led_set(i, 70U);
			}
			k_msleep(60);
			sp1_leds_clear();
		} else if (fn && l1 == L1_T2) {
			if (g_ops->on_cycle_loudness) {
				g_ops->on_cycle_loudness();
			}
			sp1_led_set(1, 70U);
			sp1_led_set(2, 70U);
			k_msleep(60);
			sp1_leds_clear();
		} else if (!fn) {
			switch (l1) {
			case L1_T1:
				if (g_ops->on_toggle_bypass) {
					g_ops->on_toggle_bypass();
				}
				break;
			case L1_T2:
				if (g_ops->on_cycle_slot) {
					g_ops->on_cycle_slot();
				}
				break;
			case L1_T3:
				if (g_ops->on_cycle_output) {
					g_ops->on_cycle_output();
				}
				break;
			case L1_T4:
				g_faders_unlocked = !g_faders_unlocked;
				break;
			case L1_PLAY:
				if (g_ops->on_toggle_mute) {
					g_ops->on_toggle_mute();
				}
				break;
			default:
				break;
			}
		}
	}
	g_l1_prev = l1;

	/* Volume +/- on LADDER2 */
	if (l2 != g_l2_prev && g_ops && g_ops->on_vol_step) {
		if (l2 == L2_VOL_UP) {
			g_ops->on_vol_step(0.25f);
			g_vol_bar_until_ms = now_ms + 1200U;
		} else if (l2 == L2_VOL_DN) {
			g_ops->on_vol_step(-0.25f);
			g_vol_bar_until_ms = now_ms + 1200U;
		}
	}
	g_l2_prev = l2;

	/* Faders 1-4: completely ignored while T4 lock is engaged */
	if (g_faders_unlocked && g_ops && g_ops->on_fader_trim) {
		for (uint8_t i = 0; i < 4U; i++) {
			float norm = ((float)g_raw_adc[2U + i] - 1650.0f) / 1650.0f;

			if (norm > 1.0f) {
				norm = 1.0f;
			}
			if (norm < -1.0f) {
				norm = -1.0f;
			}
			g_ops->on_fader_trim(i, norm * 6.0f);
		}
	}

	update_leds(now_ms);
}

void sp1_ui_get_raw_adc(int16_t out[7])
{
	for (size_t i = 0; i < 7U; i++) {
		out[i] = g_raw_adc[i];
	}
}
