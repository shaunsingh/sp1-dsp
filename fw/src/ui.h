#ifndef SP1_UI_H
#define SP1_UI_H

#include <stdbool.h>
#include <stdint.h>

int sp1_board_io_init(void);
void sp1_board_osc_enable(bool on);
void sp1_board_cs42_reset(bool assert);
void sp1_board_tas_reset(bool assert);
void sp1_board_bt_reset(bool assert);
void sp1_board_btn_supply(bool on);
void sp1_board_codecs_kill(void);
void sp1_board_prepare_system_off(void);

bool sp1_board_fn_pressed(void);
bool sp1_board_charging(void);
bool sp1_board_pgood(void);
bool sp1_board_usb_vbus(void);
int sp1_board_chg_iset_raw(void);

// 8 pwm leds: 0..3 front/track (t1..t4), 4..7 side/play (p1..p4)
void sp1_led_set(uint8_t idx, uint8_t duty_pct);
void sp1_leds_clear(void);

typedef struct {
	void (*on_toggle_bypass)(void);
	void (*on_cycle_slot)(void);
	void (*on_cycle_output)(void);
	void (*on_toggle_mute)(void);
	void (*on_bt_pair)(void);
	void (*on_cycle_spatial)(void);
	void (*on_cycle_loudness)(void);
	void (*on_vol_step)(float delta_db);
	void (*on_fader_trim)(uint8_t fader_idx, float db);
	bool (*get_bypass)(void);
	uint8_t (*get_slot)(void);
	bool (*get_muted)(void);
	float (*get_vol_db)(void);
} sp1_ui_ops_t;

int sp1_ui_init(const sp1_ui_ops_t *ops);
void sp1_ui_poll(uint32_t now_ms);
void sp1_ui_get_raw_adc(int16_t out[7]);

#endif
