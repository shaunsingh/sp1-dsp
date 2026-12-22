// thin, datasheet-audited cs42l42 hal driver (cirrus logic ds1083f8, i2c 0x48)
// real hp playback volume uses mixer_cha_vol (0x2301) / mixer_chb_vol (0x2303)
// in 1.0 db steps (0x00=0 db .. 0x3e=-62 db, 0x3f=mute)
#include "cs42l42.h"
#include "ui.h"
#include "safety.h"

#include <errno.h>
#include <zephyr/drivers/i2c.h>
#include <zephyr/kernel.h>

static const struct device *const i2c = DEVICE_DT_GET(DT_NODELABEL(i2c0));
static K_MUTEX_DEFINE(cs42_lock);

static bool g_online;
static uint8_t g_osc_stat;
static uint8_t g_init_step;
static uint8_t g_det_status;
static uint8_t g_hp_ctl_cache = 0x0DU; // ana_mute_b/a=1, full_scale=0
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

// ds1083f8 §5.1 pll & internal mclk setup from 3.072 mhz sclk
static const struct cs42_reg cs42_clock_seq[] = {
	{ 0x1101, 0xFF }, // pwr_ctl1: all pdn
	{ 0x1501, 0x00 }, // pll_start = 0 before reconfig
	{ 0x1102, 0x83 }, // pwr_ctl2: src/asp on, filt+ unclamped
	{ 0x1508, 0x10 }, // pll_ctl3
	{ 0x1504, 0x80 }, // pll_div_frac
	{ 0x1505, 0x3E }, // pll_div_int
	{ 0x150A, 0x7D }, // pll_cal_ratio
	{ 0x1009, 0x00 }, // mclk_ctl
	{ 0x1201, 0x01 }, // mclk_src_sel: pll
	{ 0x120A, 0x01 }, // asrc_in_clk
	{ 0x120B, 0x01 }, // asrc_out_clk
	{ 0x1501, 0x01 }, // pll_start
	{ 0x1107, 0x01 }, // osc_switch
};

static const struct cs42_reg cs42_port_seq[] = {
	{ 0x1007, 0x13 }, // src_ctl (eq_bypass=1)
	{ 0x100A, 0xA4 }, // sftramp_rate: asr=1010 (33 fs), dsr=0100 (8 fs)
	{ 0x100B, 0x70 }, // slow_start_en: soft ramp enabled
	{ 0x1203, 0x1F }, // fsync pulse width
	{ 0x1205, 0x3F }, // fsync period: 64 sclk
	{ 0x1207, 0x34 }, // asp_clk_cfg1: lrclk master
	{ 0x1208, 0x1A }, // asp_frame_cfg
	{ 0x2A02, 0x02 }, // asp rx ch1: 24-bit
	{ 0x2A05, 0x42 }, // asp rx ch2: phase, 24-bit
	{ 0x2601, 0x4C }, // src_sdin_fs
	{ 0x2609, 0x4C }, // src_sdout_fs
	{ 0x2A01, 0x0C }, // asp rx enable
	{ 0x240E, 0x01 }, // eq_mute_ctl
	{ CS42L42_REG_CLASSH_CTL,    0x07 }, // adptpwr=111 (adaptive class h)
	{ CS42L42_REG_MIXER_CHA_VOL, 0x14 }, // start at safe -20 db
	{ CS42L42_REG_MIXER_CHB_VOL, 0x14 }, // start at safe -20 db
	{ 0x1101, 0x96 }, // pwr_ctl1: power up dac/hp
};

static const struct cs42_reg cs42_hp_seq[] = {
	{ 0x1121, 0x41 }, // hs_switch_ctl
	{ 0x1B74, 0x03 }, // misc detect ctl
	{ 0x1129, 0x01 }, // hs clamp disable
	{ CS42L42_REG_HP_CTL, 0x0D }, // muted, 0 db fs
	{ 0x1F06, 0x86 }, // dac_ctl2: dc blocking hpf on
	{ 0x1B75, 0x9F }, // latch_to_vp=1 before tip_sense_ctl
	{ 0x1B73, 0xC2 }, // tip sense ctl 2
};

static int cs42_init_once(uint32_t reset_ms, uint32_t settle_ms)
{
	int err;
	uint8_t osc = 0U;

	g_init_step = 0U;
	g_osc_stat = 0U;
	sp1_board_osc_enable(false);
	sp1_board_cs42_reset(true);
	k_msleep(reset_ms);
	sp1_board_osc_enable(true);
	sp1_board_cs42_reset(false);
	k_msleep(settle_ms);
	sp1_safety_wdt_feed_all();

	g_init_step = 1U;
	err = cs42_write_seq(cs42_clock_seq, ARRAY_SIZE(cs42_clock_seq));
	if (err) {
		return err;
	}

	// ds1083f8 §4.7.1.1: no i2c during the 150us osc_switch window
	k_msleep(1);
	// poll 0x1109 (osc_switch_status) instead of masked irq reg 0x130e
	g_init_step = 2U;
	bool switched = false;

	for (int i = 0; i < 20; i++) {
		if (cs42_read(0x1109, &osc) == 0) {
			g_osc_stat = osc;
			if ((osc & 0x07U) == 0x02U) {
				switched = true;
				break;
			}
		}
		k_msleep(1);
	}
	if (!switched) {
		return -ETIMEDOUT;
	}

	g_init_step = 3U;
	err = cs42_write_seq(cs42_port_seq, ARRAY_SIZE(cs42_port_seq));
	if (err) {
		return err;
	}

	k_msleep(10);
	sp1_safety_wdt_feed_all();

	g_init_step = 4U;
	err = cs42_write_seq(cs42_hp_seq, ARRAY_SIZE(cs42_hp_seq));
	if (!err) {
		g_init_step = 5U;
	}
	return err;
}

int sp1_cs42l42_init(void)
{
	if (!device_is_ready(i2c)) {
		return -ENODEV;
	}

	int err = cs42_init_once(1U, 3U);

	if (err) {
		err = cs42_init_once(5U, 10U);
	}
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
		g_hp_ctl_cache |= 0x0CU; // ana_mute_b | ana_mute_a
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
	bool cur = (g_hp_ctl_cache & 0x02U) != 0U;

	if (cur == minus6_db) {
		return 0;
	}
	// zero-pop ds1083f8 requirement: mute before toggling full_scale_vol (bit 1)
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
	// ds1083f8 classh_ctl (0x2101) bits 2:0: 111=adaptive tracking, 001=fixed +/-2.5v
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

	if (cs42_read(CS42L42_REG_DET_STATUS1, &raw) != 0) {
		return g_plug_debounced;
	}
	g_det_status = raw;
	bool present = (raw & 0x80U) != 0U;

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

uint8_t sp1_cs42l42_osc_stat(void)
{
	return g_osc_stat;
}

uint8_t sp1_cs42l42_init_step(void)
{
	return g_init_step;
}

uint8_t sp1_cs42l42_det_status(void)
{
	return g_det_status;
}
