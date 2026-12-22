/*
 * SPDX-License-Identifier: MIT
 *
 * Thin, datasheet-audited CS42L42 HAL driver (Cirrus Logic DS1083F8, I2C 0x48).
 * Real HP playback volume uses MIXER_CHA_VOL (0x2301) / MIXER_CHB_VOL (0x2303)
 * in 1.0 dB steps (0x00=0 dB .. 0x3E=-62 dB, 0x3F=Mute).
 */
#include "cs42l42.h"
#include "board_io.h"
#include "safety.h"

#include <errno.h>
#include <zephyr/drivers/i2c.h>
#include <zephyr/kernel.h>

static const struct device *const i2c = DEVICE_DT_GET(DT_NODELABEL(i2c0));
static K_MUTEX_DEFINE(cs42_lock);

static bool g_online;
static uint8_t g_hp_ctl_cache = 0x0DU; /* ANA_MUTE_B/A=1, FULL_SCALE=0 */
static uint8_t g_plug_stable_cnt;
static bool g_plug_debounced;

struct cs42_reg {
	uint16_t reg;
	uint8_t val;
};

static int cs42_write(uint16_t reg, uint8_t val)
{
	uint8_t page[2] = { 0x00U, (uint8_t)(reg >> 8) };
	uint8_t data[2] = { (uint8_t)(reg & 0xFFU), val };
	int err;

	k_mutex_lock(&cs42_lock, K_FOREVER);
	err = i2c_write(i2c, page, sizeof(page), CS42L42_I2C_ADDR);
	if (!err) {
		err = i2c_write(i2c, data, sizeof(data), CS42L42_I2C_ADDR);
	}
	k_mutex_unlock(&cs42_lock);
	return err;
}

static int cs42_read(uint16_t reg, uint8_t *val)
{
	uint8_t page[2] = { 0x00U, (uint8_t)(reg >> 8) };
	uint8_t r = (uint8_t)(reg & 0xFFU);
	int err;

	k_mutex_lock(&cs42_lock, K_FOREVER);
	err = i2c_write(i2c, page, sizeof(page), CS42L42_I2C_ADDR);
	if (!err) {
		err = i2c_write_read(i2c, CS42L42_I2C_ADDR, &r, 1, val, 1);
	}
	k_mutex_unlock(&cs42_lock);
	return err;
}

static int cs42_write_seq(const struct cs42_reg *seq, size_t n)
{
	for (size_t i = 0; i < n; i++) {
		int err = cs42_write(seq[i].reg, seq[i].val);

		if (err) {
			return err;
		}
	}
	return 0;
}

/* DS1083F8 §5.1 PLL & internal MCLK setup from 3.072 MHz SCLK */
static const struct cs42_reg cs42_clock_seq[] = {
	{ 0x1508, 0x10 }, /* PLL_CTL3 */
	{ 0x1504, 0x80 }, /* PLL_DIV_FRAC */
	{ 0x1505, 0x3E }, /* PLL_DIV_INT */
	{ 0x150A, 0x7D }, /* PLL_CAL_RATIO */
	{ 0x1009, 0x00 }, /* MCLK_CTL */
	{ 0x1201, 0x01 }, /* MCLK_SRC_SEL: PLL */
	{ 0x120A, 0x01 }, /* ASRC_IN_CLK */
	{ 0x120B, 0x01 }, /* ASRC_OUT_CLK */
	{ 0x1501, 0x01 }, /* PLL_CTL1 */
	{ 0x1107, 0x01 }, /* OSC_SWITCH */
};

static const struct cs42_reg cs42_port_seq[] = {
	{ 0x1007, 0x13 }, /* SRC_CTL (EQ_BYPASS=1) */
	{ 0x100A, 0xA4 }, /* SFTRAMP_RATE: ASR=1010 (33 Fs), DSR=0100 (8 Fs) */
	{ 0x100B, 0x70 }, /* SLOW_START_EN: soft ramp enabled */
	{ 0x1203, 0x1F }, /* FSYNC pulse width */
	{ 0x1205, 0x3F }, /* FSYNC period: 64 SCLK */
	{ 0x1207, 0x34 }, /* ASP_CLK_CFG1: LRCLK master */
	{ 0x1208, 0x1A }, /* ASP_FRAME_CFG */
	{ 0x2A02, 0x02 }, /* ASP RX CH1: 24-bit */
	{ 0x2A05, 0x42 }, /* ASP RX CH2: phase, 24-bit */
	{ 0x2601, 0x4C }, /* SRC_SDIN_FS */
	{ 0x2609, 0x4C }, /* SRC_SDOUT_FS */
	{ 0x2A01, 0x0C }, /* ASP RX enable */
	{ 0x240E, 0x01 }, /* EQ_MUTE_CTL */
	{ CS42L42_REG_CLASSH_CTL,    0x07 }, /* ADPTPWR=111 (adaptive Class H) */
	{ CS42L42_REG_HP_CTL,        0x0D }, /* muted, 0 dB FS */
	{ CS42L42_REG_MIXER_CHA_VOL, 0x14 }, /* start at safe -20 dB */
	{ CS42L42_REG_MIXER_CHB_VOL, 0x14 }, /* start at safe -20 dB */
	{ 0x1101, 0x96 }, /* PWR_CTL1: power up DAC/HP */
	{ 0x1121, 0x41 }, /* HS_SWITCH_CTL */
	{ 0x1B74, 0x03 }, /* misc detect ctl */
	{ 0x1129, 0x01 }, /* HS clamp disable */
	{ 0x1F06, 0x86 }, /* DAC_CTL2: DC blocking HPF on */
	{ 0x1B73, 0xC2 }, /* tip sense ctl 2 */
	{ 0x1B75, 0x9F }, /* mic detect ctl 1 */
};

int sp1_cs42l42_init(void)
{
	if (!device_is_ready(i2c)) {
		return -ENODEV;
	}

	sp1_board_osc_enable(false);
	sp1_board_cs42_reset(true);
	k_msleep(5);
	sp1_board_cs42_reset(false);
	k_msleep(5);
	sp1_board_osc_enable(true);
	k_msleep(2);
	sp1_safety_wdt_feed_all();

	int err = cs42_write_seq(cs42_clock_seq, ARRAY_SIZE(cs42_clock_seq));

	if (err) {
		g_online = false;
		return err;
	}
	k_msleep(10);
	err = cs42_write_seq(cs42_port_seq, ARRAY_SIZE(cs42_port_seq));
	g_online = (err == 0);
	g_hp_ctl_cache = 0x0DU;
	return err;
}

int sp1_cs42l42_set_mixer_vol(uint8_t left_reg, uint8_t right_reg)
{
	if (!g_online) {
		return -ENODEV;
	}
	if (left_reg > 0x3FU) {
		left_reg = 0x3FU;
	}
	if (right_reg > 0x3FU) {
		right_reg = 0x3FU;
	}
	int err = cs42_write(CS42L42_REG_MIXER_CHA_VOL, left_reg);

	if (!err) {
		err = cs42_write(CS42L42_REG_MIXER_CHB_VOL, right_reg);
	}
	return err;
}

int sp1_cs42l42_set_hp_mute(bool mute)
{
	if (!g_online) {
		return -ENODEV;
	}
	if (mute) {
		g_hp_ctl_cache |= 0x0CU; /* ANA_MUTE_B | ANA_MUTE_A */
	} else {
		g_hp_ctl_cache &= ~0x0CU;
	}
	return cs42_write(CS42L42_REG_HP_CTL, g_hp_ctl_cache);
}

int sp1_cs42l42_set_full_scale_minus6(bool minus6_db)
{
	if (!g_online) {
		return -ENODEV;
	}
	/* Zero-pop DS1083F8 requirement: mute BEFORE toggling FULL_SCALE_VOL (bit 1) */
	const bool was_muted = (g_hp_ctl_cache & 0x0CU) == 0x0CU;

	if (!was_muted) {
		(void)sp1_cs42l42_set_hp_mute(true);
		k_msleep(2);
	}
	if (minus6_db) {
		g_hp_ctl_cache |= 0x02U;
	} else {
		g_hp_ctl_cache &= ~0x02U;
	}
	int err = cs42_write(CS42L42_REG_HP_CTL, g_hp_ctl_cache);

	if (!was_muted) {
		k_msleep(2);
		(void)sp1_cs42l42_set_hp_mute(false);
	}
	return err;
}

int sp1_cs42l42_set_class_h(bool adaptive_class_h)
{
	if (!g_online) {
		return -ENODEV;
	}
	/* DS1083F8 CLASSH_CTL (0x2101) bits 2:0: 111=adaptive tracking, 001=fixed +/-2.5V */
	return cs42_write(CS42L42_REG_CLASSH_CTL, adaptive_class_h ? 0x07U : 0x01U);
}

int sp1_cs42l42_soft_ramp_mute(void)
{
	if (!g_online) {
		return -ENODEV;
	}
	int err = sp1_cs42l42_set_mixer_vol(0x3FU, 0x3FU);

	k_msleep(10);
	err |= sp1_cs42l42_set_hp_mute(true);
	return err;
}

bool sp1_cs42l42_poll_plug_inserted(bool *inserted_edge)
{
	if (inserted_edge) {
		*inserted_edge = false;
	}
	if (!g_online) {
		return g_plug_debounced;
	}
	uint8_t raw = 0;

	if (cs42_read(CS42L42_REG_TSRS_PLUG, &raw) != 0) {
		return g_plug_debounced;
	}
	bool present = (raw & 0x03U) != 0U;

	if (present != g_plug_debounced) {
		g_plug_stable_cnt++;
		if (g_plug_stable_cnt >= 3U) {
			g_plug_stable_cnt = 0U;
			g_plug_debounced = present;
			if (present && inserted_edge) {
				*inserted_edge = true;
			}
		}
	} else {
		g_plug_stable_cnt = 0U;
	}
	return g_plug_debounced;
}

bool sp1_cs42l42_is_online(void)
{
	return g_online;
}
