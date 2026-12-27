#ifndef SP1_UI_H
#define SP1_UI_H

#include <stdbool.h>
#include <stdint.h>
#include "wiced.h"

int sp1_board_io_init(void);
void sp1_board_osc_enable(bool on);
void sp1_board_cs42_reset(bool assert);
void sp1_board_tas_reset(bool assert);
void sp1_board_bt_reset(bool assert);
// drive high to deselect flash, otherwise leave the pin floating
void sp1_board_bt_csn(bool high);
void sp1_board_btn_supply(bool on);
void sp1_board_codecs_kill(void);
void sp1_board_prepare_system_off(void);

bool sp1_board_fn_pressed(void);
bool sp1_board_l1_high(void);
bool sp1_board_charging(void);
bool sp1_board_pgood(void);
bool sp1_board_usb_vbus(void);
int sp1_board_chg_iset_raw(void);

// 0..3 top (t1..t4), 4..7 side (p1 top .. p4 bottom)
void sp1_led_set(uint8_t idx, uint8_t duty_pct);
void sp1_leds_clear(void);

typedef struct {
	bool (*bt_output)(void);
	cybt_state_t (*bt_state)(void);
	void (*on_media_play)(void);
	void (*on_media_next)(void);
	void (*on_media_prev)(void);
	void (*on_vol_step)(float delta_db);
	void (*on_toggle_spatial)(void);
	void (*on_toggle_loudness)(void);
	void (*on_cycle_profile)(void);
	void (*on_toggle_faders)(void);
	void (*on_dyson_anc)(void);
	void (*on_dyson_eq)(void);
	void (*on_dyson_fan)(void);
	void (*on_toggle_surround)(void);
	void (*on_pair)(void);
	void (*on_input)(void);
	void (*on_output)(void);
	void (*on_pair_phone)(void);
	void (*on_saver)(void);
	void (*on_fader_change)(uint8_t fader_idx, float val);
	void (*on_dfu)(void);
	void (*on_system_off)(void);
	bool (*audio_live)(void);
	bool (*phone_pairing)(void);
	bool (*pair_pending)(void);
	bool (*get_bypass)(void);
	uint8_t (*get_slot)(void);
	uint8_t (*get_spatial_level)(void);
	bool (*get_loudness_on)(void);
	bool (*get_faders_enabled)(void);
	float (*get_vol_db)(void);
	bool (*get_visualizer)(void);
	uint32_t (*take_visual)(void); // see visual.h
} sp1_ui_ops_t;

int sp1_ui_init(const sp1_ui_ops_t *ops);
void sp1_ui_poll(uint32_t now_ms);
void sp1_ui_notify_volume(uint32_t now_ms);
void sp1_ui_show_top_bar(uint8_t count, uint32_t now_ms);
void sp1_ui_show_top_select(uint8_t idx, uint32_t now_ms);
void sp1_ui_flash_top_all(uint32_t now_ms);
// three slow blinks, the bluetooth controller image is missing or refused
void sp1_ui_alert(uint32_t now_ms);
void sp1_ui_get_raw_adc(int16_t out[7]);
// all leds and both pwm blocks off when idle, wakes briefly on setting changes, not stored
void sp1_ui_set_saver(bool on, uint32_t now_ms);
void sp1_ui_wake(uint32_t now_ms);
bool sp1_ui_get_saver(void);
uint32_t sp1_ui_activity(void);

#endif
