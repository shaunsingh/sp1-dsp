#include "cs42l42.h"
#include "ui.h"
#include "safety.h"

#include <errno.h>
#include <zephyr/drivers/i2c.h>
#include <zephyr/kernel.h>

static const struct device *const i2c = DEVICE_DT_GET(DT_NODELABEL(i2c0));
static K_MUTEX_DEFINE(cs42_lock);

static bool g_online;
static uint8_t g_page = 0xFFU;
static uint8_t g_osc_stat;
static uint8_t g_init_step;
static uint8_t g_det_status;
static uint8_t g_hp_ctl_cache = 0x0DU;
static bool g_hp_pdn_known;
static bool g_hp_pdn;
static uint8_t g_plug_stable_cnt;
static bool g_plug_debounced;

// 0x1101 pwr_ctl1: bit6 asp_dai, bit5 mixer, bit3 hp, bit0 pdn_all
#define CS42L42_PWR_CTL1_HP_ON  0x96U
#define CS42L42_PWR_CTL1_HP_OFF 0xBEU // mixer_pdn=1, hp_pdn=1; asp_dai=0 and pdn_all=0 untouched

struct cs42_reg {
	uint16_t reg;
	uint8_t val;
};

static int cs42_write(uint16_t reg, uint8_t val)
{
	uint8_t page = (uint8_t)(reg >> 8);
	uint8_t data[2] = { (uint8_t)(reg & 0xFFU), val };
	int err = 0;

	k_mutex_lock(&cs42_lock, K_FOREVER);
	if (g_page != page) {
		uint8_t p[2] = { 0x00U, page };

		err = i2c_write(i2c, p, sizeof(p), CS42L42_I2C_ADDR);
		if (!err) {
			g_page = page;
		}
	}
	if (!err) {
		err = i2c_write(i2c, data, sizeof(data), CS42L42_I2C_ADDR);
	}
	if (err) {
		g_page = 0xFFU;
	}
	k_mutex_unlock(&cs42_lock);
	return err;
}

static int cs42_read(uint16_t reg, uint8_t *val)
{
	uint8_t page = (uint8_t)(reg >> 8);
	uint8_t r = (uint8_t)(reg & 0xFFU);
	int err = 0;

	k_mutex_lock(&cs42_lock, K_FOREVER);
	if (g_page != page) {
		uint8_t p[2] = { 0x00U, page };

		err = i2c_write(i2c, p, sizeof(p), CS42L42_I2C_ADDR);
		if (!err) {
			g_page = page;
		}
	}
	if (!err) {
		err = i2c_write_read(i2c, CS42L42_I2C_ADDR, &r, 1, val, 1);
	}
	if (err) {
		g_page = 0xFFU;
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

static const struct cs42_reg cs42_clock_seq[] = {
	{ 0x1101, 0xFF },
	{ 0x1501, 0x00 },
	{ 0x1102, 0x83 },
	{ 0x1508, 0x10 },
	{ 0x1504, 0x80 },
	{ 0x1505, 0x3E },
	{ 0x150A, 0x7D },
	{ 0x1009, 0x00 },
	{ 0x1201, 0x01 },
	{ 0x120A, 0x01 },
	{ 0x120B, 0x01 },
	{ 0x1501, 0x01 },
	{ 0x1107, 0x01 },
};

static const struct cs42_reg cs42_port_seq[] = {
	{ 0x1007, 0x13 },
	{ 0x100A, 0xA4 },
	{ 0x100B, 0x70 },
	{ 0x1203, 0x1F },
	{ 0x1205, 0x3F },
	{ 0x1207, 0x34 },
	{ 0x1208, 0x0A }, // asp_stp=0 avoids 20.8us l/r skew
	{ 0x2A02, 0x02 },
	{ 0x2A05, 0x42 },
	{ 0x2601, 0x4C },
	{ 0x2609, 0x4C },
	{ 0x2A01, 0x0C },
	{ 0x240E, 0x01 },
	{ CS42L42_REG_CLASSH_CTL,    0x07 },
	{ CS42L42_REG_MIXER_CHA_VOL, 0x14 },
	{ CS42L42_REG_MIXER_CHB_VOL, 0x14 },
	{ 0x2302, 0x3F },
	{ 0x1F01, 0x00 },
	{ 0x1101, 0x96 },
};

static const struct cs42_reg cs42_hp_seq[] = {
	{ 0x1121, 0x41 },
	{ 0x1B74, 0x03 },
	{ 0x1129, 0x01 },
	{ CS42L42_REG_HP_CTL, 0x0D },
	{ 0x1F06, 0x02 }, // keep hpout ground clamp and dc hpf enabled
	{ 0x1B75, 0x9F }, // latch_to_vp before tip_sense_ctl
	{ 0x1B73, 0xC2 },
};

static int cs42_init_once(uint32_t reset_ms, uint32_t settle_ms, int64_t deadline_ms)
{
	int err;
	uint8_t osc = 0U;

	if (k_uptime_get() >= deadline_ms) {
		return -ETIMEDOUT;
	}
	k_mutex_lock(&cs42_lock, K_FOREVER);
	g_page = 0xFFU;
	k_mutex_unlock(&cs42_lock);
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

	// no i2c for 150us during osc switch
	k_msleep(1);
	// poll 0x1109, irq reg 0x130e is masked
	g_init_step = 2U;
	bool switched = false;

	for (int i = 0; i < 20; i++) {
		if (k_uptime_get() >= deadline_ms) {
			return -ETIMEDOUT;
		}
		if (cs42_read(0x1109, &osc) == 0) {
			g_osc_stat = osc;
			if ((osc & 0x07U) == 0x02U) {
				switched = true;
				break;
			}
		}
		sp1_safety_wdt_feed_all();
		k_msleep(1);
	}
	if (!switched) {
		return -ETIMEDOUT;
	}

	g_init_step = 3U;
	sp1_safety_wdt_feed_all();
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
	g_online = false;
	g_hp_pdn_known = false;
	g_hp_pdn = false;
	g_plug_stable_cnt = 0;
	g_plug_debounced = false;
	if (!device_is_ready(i2c)) {
		return -ENODEV;
	}

	// cap total i2c timeout under wdt
	const int64_t deadline_ms = k_uptime_get() + 2500;
	int err = cs42_init_once(1U, 3U, deadline_ms);

	if (err && k_uptime_get() < deadline_ms) {
		sp1_safety_wdt_feed_all();
		err = cs42_init_once(5U, 10U, deadline_ms);
	}
	g_online = (err == 0);
	g_hp_ctl_cache = 0x0DU;
	g_hp_pdn_known = (err == 0);
	g_hp_pdn = false;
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

int sp1_cs42l42_set_hp_pdn(bool pdn)
{
	if (!g_online) {
		return -ENODEV;
	}
	if (g_hp_pdn_known && g_hp_pdn == pdn) {
		return 0;
	}
	if (pdn && (g_hp_ctl_cache & 0x0CU) != 0x0CU) {
		return -EBUSY;
	}
	int err = cs42_write(CS42L42_REG_PWR_CTL1,
			     pdn ? CS42L42_PWR_CTL1_HP_OFF : CS42L42_PWR_CTL1_HP_ON);

	g_hp_pdn_known = !err;
	g_hp_pdn = pdn;
	if (!err && !pdn) {
		// hp amp and charge pump turn-on settle before unmute
		k_msleep(25);
	}
	return err;
}

int sp1_cs42l42_set_hp_mute(bool mute)
{
	if (!g_online) {
		return -ENODEV;
	}
	if (!mute) {
		int perr = sp1_cs42l42_set_hp_pdn(false);

		if (perr != 0) {
			return perr;
		}
	}
	uint8_t next = mute ? (uint8_t)(g_hp_ctl_cache | 0x0CU)
			    : (uint8_t)(g_hp_ctl_cache & ~0x0CU);
	int err = cs42_write(CS42L42_REG_HP_CTL, next);

	if (err == 0) {
		g_hp_ctl_cache = next;
	}
	return err;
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
	// mute across full_scale toggle to avoid pop
	const bool was_muted = (g_hp_ctl_cache & 0x0CU) == 0x0CU;

	if (!was_muted) {
		int merr = sp1_cs42l42_set_hp_mute(true);

		if (merr != 0) {
			return merr;
		}
		k_msleep(2);
	}
	uint8_t next = minus6_db ? (uint8_t)(g_hp_ctl_cache | 0x02U)
				 : (uint8_t)(g_hp_ctl_cache & ~0x02U);
	int err = cs42_write(CS42L42_REG_HP_CTL, next);

	if (err != 0) {
		return err;
	}
	g_hp_ctl_cache = next;
	k_msleep(2);
	return 0;
}

int sp1_cs42l42_set_class_h(bool adaptive_class_h)
{
	if (!g_online) {
		return -ENODEV;
	}
	return cs42_write(CS42L42_REG_CLASSH_CTL, adaptive_class_h ? 0x07U : 0x01U);
}

int sp1_cs42l42_soft_ramp_mute(void)
{
	if (!g_online) {
		return -ENODEV;
	}
	int err = sp1_cs42l42_set_mixer_vol(0x3FU, 0x3FU);

	// 0x100a=0xa4 gives 750 db/s digital ramp, so -62 db needs ~83 ms
	k_msleep(85);
	int merr = sp1_cs42l42_set_hp_mute(true);

	return err ? err : merr;
}

int sp1_cs42l42_poll_plug_inserted(bool *inserted)
{
	if (!inserted) return -EINVAL;
	if (!g_online) return -ENODEV;
	uint8_t raw;
	int err = cs42_read(CS42L42_REG_DET_STATUS1, &raw);
	if (err) return err;
	g_det_status = raw;
	bool present = (raw & 0x80U) != 0U;

	if (present != g_plug_debounced) {
		g_plug_stable_cnt++;
		if (g_plug_stable_cnt >= 3U) {
			g_plug_stable_cnt = 0U;
			g_plug_debounced = present;
		}
	} else {
		g_plug_stable_cnt = 0U;
	}
	*inserted = g_plug_debounced;
	return 0;
}

bool sp1_cs42l42_plug_inserted(void)
{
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
