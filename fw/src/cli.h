#ifndef SP1_CDC_CLI_H
#define SP1_CDC_CLI_H

#include <stdbool.h>
#include <stdint.h>

typedef enum { SP1_BT_PAIR, SP1_BT_CONNECT, SP1_BT_OFF } sp1_bt_action_t;

typedef struct {
	void (*set_vol_db)(float db);
	void (*set_bypass)(bool bypass);
	void (*select_slot)(uint8_t slot);
	void (*set_output)(uint8_t mode);
	int (*bt_role)(bool sink, sp1_bt_action_t action);
	int (*set_input)(uint8_t mode); // sp1_input_mode_t
	void (*set_route_pref)(uint8_t route, uint8_t slot, bool bypass, float ref_spl);
	uint8_t (*get_input)(void); // sp1_input_mode_t, bit 7 while the phone is heard
	void (*set_dyson_anc)(uint8_t mode);
	void (*set_dyson_eq)(uint8_t mode);
	void (*set_dyson_eq_lock)(bool on); // persists, holds enhanced while the peq is active
	void (*set_dyson_fan)(uint8_t speed);
	void (*set_dyson_visor)(bool present);
	uint8_t (*get_dyson_anc)(void);
	uint8_t (*get_dyson_eq)(void);
	bool (*get_dyson_eq_lock)(void);
	uint8_t (*get_dyson_fan)(void);
	bool (*get_dyson_visor)(void);
	float (*get_vol_db)(void);
	bool (*get_bypass)(void);
	uint8_t (*get_slot)(void);
	uint8_t (*get_output)(void);
	uint8_t (*get_route)(void); // resolved active route: 0=none, 1=hp, 2=spk, 3=bt
	uint8_t (*get_usb_mode)(void);
	int (*set_usb_mode)(uint8_t mode); // the main loop swaps it once this reply is out
	void (*get_raw_adc)(int16_t out[7]);
	void (*on_gain_changed)(void);
	void (*set_surround)(uint8_t slot); // 1..4, only remembered while in 2.0
	uint8_t (*get_surround)(void);
	void (*set_custom_dist)(uint8_t pair, uint8_t dist); // of slot 4, persists
	void (*set_visualizer)(bool on);
	bool (*get_visualizer)(void);
	void (*set_saver)(bool on); // leds off until the next restart
	bool (*get_saver)(void);
	// both choices persist, 2.0 and the beds share the target
	void (*set_spatial)(uint8_t mode);
	void (*set_atmos_target)(uint8_t target);
	void (*set_atmos_mode)(uint8_t mode);
	void (*set_loudness_ref)(float spl); // persists for the active output
	void (*set_loudness_adaptive)(bool on);
	void (*on_dfu)(void);
} sp1_cli_ops_t;

int sp1_cdc_cli_init(const sp1_cli_ops_t *ops);
void sp1_cdc_cli_poll(void);
void sp1_cdc_cli_emit(const char *line);
void sp1_cdc_cli_reset(void);
uint32_t sp1_cli_activity(void);

#endif // sp1_cdc_cli_h
