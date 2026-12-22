/* SPDX-License-Identifier: MIT */
#ifndef SP1_CDC_CLI_H
#define SP1_CDC_CLI_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
	void (*set_vol_db)(float db);
	void (*set_bypass)(bool bypass);
	void (*select_slot)(uint8_t slot);
	void (*set_output)(uint8_t mode);
	float (*get_vol_db)(void);
	bool (*get_bypass)(void);
	uint8_t (*get_slot)(void);
	uint8_t (*get_output)(void);
	void (*get_raw_adc)(int16_t out[7]);
} sp1_cli_ops_t;

int sp1_cdc_cli_init(const sp1_cli_ops_t *ops);
void sp1_cdc_cli_poll(void);

#endif /* SP1_CDC_CLI_H */
