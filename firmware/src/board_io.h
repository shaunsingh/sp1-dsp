/* SPDX-License-Identifier: MIT */
#ifndef SP1_BOARD_IO_H
#define SP1_BOARD_IO_H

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

/* 8 PWM LEDs: 0..3 front/track (T1..T4), 4..7 side/play (P1..P4) */
void sp1_led_set(uint8_t idx, uint8_t duty_pct);
void sp1_leds_clear(void);

#endif /* SP1_BOARD_IO_H */
