#ifndef SP1_CS42L42_H
#define SP1_CS42L42_H

#include <stdbool.h>
#include <stdint.h>

#define CS42L42_I2C_ADDR          0x48U
#define CS42L42_REG_SFTRAMP_RATE  0x100AU
#define CS42L42_REG_PWR_CTL1      0x1101U
#define CS42L42_REG_DET_STATUS1   0x1B77U
#define CS42L42_REG_HP_CTL        0x2001U
#define CS42L42_REG_CLASSH_CTL    0x2101U
#define CS42L42_REG_MIXER_CHA_VOL 0x2301U
#define CS42L42_REG_MIXER_CHB_VOL 0x2303U

int sp1_cs42l42_init(void);
int sp1_cs42l42_set_mixer_vol(uint8_t left_reg, uint8_t right_reg);
int sp1_cs42l42_set_hp_mute(bool mute);
int sp1_cs42l42_set_hp_pdn(bool pdn); // -ebusy unless muted, wake settles 25 ms
// A scale change leaves HP muted until both mixer writes succeed
int sp1_cs42l42_set_full_scale_minus6(bool minus6_db);
int sp1_cs42l42_set_class_h(bool adaptive_class_h);
int sp1_cs42l42_soft_ramp_mute(void);
int sp1_cs42l42_poll_plug_inserted(bool *inserted);
bool sp1_cs42l42_plug_inserted(void);
bool sp1_cs42l42_is_online(void);
uint8_t sp1_cs42l42_osc_stat(void);
uint8_t sp1_cs42l42_init_step(void);
uint8_t sp1_cs42l42_det_status(void);

#endif // sp1_cs42l42_h
