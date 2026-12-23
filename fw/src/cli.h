#ifndef SP1_CDC_CLI_H
#define SP1_CDC_CLI_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
	void (*set_vol_db)(float db);
	void (*set_bypass)(bool bypass);
	void (*select_slot)(uint8_t slot);
	void (*set_output)(uint8_t mode);
	void (*set_dyson_anc)(uint8_t mode);
	void (*set_dyson_eq)(uint8_t mode);
	void (*set_dyson_fan)(uint8_t speed);
	void (*set_dyson_visor)(bool present);
	uint8_t (*get_dyson_anc)(void);
	uint8_t (*get_dyson_eq)(void);
	uint8_t (*get_dyson_fan)(void);
	bool (*get_dyson_visor)(void);
	float (*get_vol_db)(void);
	bool (*get_bypass)(void);
	uint8_t (*get_slot)(void);
	uint8_t (*get_output)(void);
	uint8_t (*get_usb_mode)(void);
	int (*set_usb_mode)(uint8_t mode); // reboots from the main loop once saved
	void (*get_raw_adc)(int16_t out[7]);
	void (*on_gain_changed)(void);
	void (*on_atmos_target)(uint8_t target);
	void (*on_dfu)(void);
} sp1_cli_ops_t;

int sp1_cdc_cli_init(const sp1_cli_ops_t *ops);
void sp1_cdc_cli_poll(void);
void sp1_cdc_cli_emit(const char *line);

#endif // sp1_cdc_cli_h
