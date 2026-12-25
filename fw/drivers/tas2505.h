#ifndef SP1_TAS2505_H
#define SP1_TAS2505_H

#include <stdbool.h>
#include <stdint.h>

#define TAS2505_I2C_ADDR 0x18U

int sp1_tas2505_init(void);
int sp1_tas2505_set_mute(bool mute);
int sp1_tas2505_set_pll_pdn(bool pdn); // -ebusy unless muted, coming back takes 15 ms
int sp1_tas2505_set_volume(uint8_t atten_reg); // 0x00=0db .. 0x7f=mute (p1/r46)
int sp1_tas2505_set_volume_db(float db); // p0/r65 signed 0.5db steps (-63.5..0)
bool sp1_tas2505_is_online(void);

#endif // sp1_tas2505_h
