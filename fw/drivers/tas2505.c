#include "tas2505.h"
#include "ui.h"
#include "safety.h"
#include "peq.h"

#include <errno.h>
#include <math.h>
#include <zephyr/drivers/i2c.h>
#include <zephyr/kernel.h>

static const struct device *const i2c = DEVICE_DT_GET(DT_NODELABEL(i2c0));
static K_MUTEX_DEFINE(tas_lock);

static uint8_t g_cur_page = 0xFFU;
static uint8_t g_dac_vol_reg = (uint8_t)(int8_t)(-40); // -20.0 db default
static bool g_online;
static bool g_mute_known;
static bool g_muted;
static bool g_pll_known;
static bool g_pll_off;

#define TAS_PLL_ON  0x94U // p = 1, r = 4
#define TAS_PLL_OFF 0x14U

static int tas_transfer_locked(const uint8_t *buf, size_t len)
{
	int err = i2c_write(i2c, buf, len, TAS2505_I2C_ADDR);
	if (err) g_cur_page = 0xFFU;
	return err;
}

static int tas_select_page_locked(uint8_t page)
{
	if (g_cur_page == page) {
		return 0;
	}
	uint8_t buf[2] = { 0x00U, page };
	int err = tas_transfer_locked(buf, sizeof(buf));

	if (!err) {
		k_busy_wait(20);
		g_cur_page = page;
	}
	return err;
}

static int tas_write(uint8_t page, uint8_t reg, uint8_t val)
{
	uint8_t buf[2] = { reg, val };
	int err;

	k_mutex_lock(&tas_lock, K_FOREVER);
	err = tas_select_page_locked(page);
	if (!err) {
		err = tas_transfer_locked(buf, sizeof(buf));
	}
	k_mutex_unlock(&tas_lock);
	return err;
}

int sp1_tas2505_init(void)
{
	g_online = false;
	g_mute_known = false;
	g_pll_known = false;
	if (!device_is_ready(i2c)) {
		return -ENODEV;
	}

	sp1_board_tas_reset(true);
	k_msleep(2);
	sp1_board_tas_reset(false);
	k_msleep(2);
	g_cur_page = 0xFFU;

	int err = tas_write(0, 1, 0x01); // sw reset

	if (err) return -EIO;
	k_msleep(2);
	if ((err = tas_write(1, 2, 0x04)) != 0 || // ldo
	    (err = tas_write(0, 4, 0x07)) != 0 || // pll clk = bclk
	    (err = tas_write(0, 5, TAS_PLL_ON)) != 0 ||
	    (err = tas_write(0, 6, 0x07)) != 0 ||
	    (err = tas_write(0, 7, 0x00)) != 0 ||
	    (err = tas_write(0, 8, 0x00)) != 0) {
		return -EIO;
	}
	k_msleep(15);
	sp1_safety_wdt_feed_all();

	if ((err = tas_write(0, 11, 0x82)) != 0 || // ndac = 2
	    (err = tas_write(0, 12, 0x87)) != 0 || // mdac = 7
	    (err = tas_write(0, 13, 0x00)) != 0 || // dosr
	    (err = tas_write(0, 14, 0x80)) != 0 ||
	    (err = tas_write(0, 27, 0x20)) != 0 || // i2s, 24-bit
	    (err = tas_write(0, 28, 0x00)) != 0 ||
	    (err = tas_write(0, 60, 0x03)) != 0) { // prb_p3 (1st-order iir + 6 biquads)
		return -EIO;
	}

	// load te stock 5-biquad aac/dirac speaker protection eq from dsp/ into page 44
	sp1_tas2505_bq_q23_t stock_bqs[5];

	sp1_tas2505_stock_speaker_eq(stock_bqs);
	k_mutex_lock(&tas_lock, K_FOREVER);
	err = tas_select_page_locked(44);
	for (uint8_t bq = 0U; bq < 5U && !err; bq++) {
		uint8_t reg_bytes[15];
		uint8_t base_reg = (uint8_t)(0x0CU + bq * 20U);

		sp1_tas2505_encode_reg_bytes(&stock_bqs[bq], reg_bytes);
		for (uint8_t k = 0U; k < 5U && !err; k++) {
			uint8_t buf[4] = {
				(uint8_t)(base_reg + k * 4U),
				reg_bytes[k * 3U + 0U],
				reg_bytes[k * 3U + 1U],
				reg_bytes[k * 3U + 2U],
			};
			err = tas_transfer_locked(buf, sizeof(buf));
		}
	}
	k_mutex_unlock(&tas_lock);
	if (err) {
		return -EIO;
	}
	sp1_safety_wdt_feed_all();

	if ((err = tas_write(1, 1, 0x10)) != 0 ||
	    (err = tas_write(1, 10, 0x00)) != 0 ||
	    (err = tas_write(1, 12, 0x04)) != 0 ||
	    (err = tas_write(1, 24, 0x80)) != 0 ||
	    (err = tas_write(1, 45, 0x00)) != 0 || // class-d off
	    (err = tas_write(1, 46, 0x7F)) != 0 || // start muted
	    (err = tas_write(0, 64, 0x0C)) != 0) { // dac muted
		return -EIO;
	}

	g_online = true;
	g_mute_known = true;
	g_muted = true;
	g_pll_known = true;
	g_pll_off = false;
	return 0;
}

int sp1_tas2505_set_volume(uint8_t atten_reg)
{
	if (!g_online) {
		return -ENODEV;
	}
	return tas_write(1, 46, (atten_reg > 0x7FU) ? 0x7FU : atten_reg);
}

int sp1_tas2505_set_volume_db(float db)
{
	if (!g_online) {
		return -ENODEV;
	}
	int v = (int)llroundf(db * 2.0f);

	if (v > 0) {
		v = 0;
	} else if (v < -127) {
		v = -127;
	}
	g_dac_vol_reg = (uint8_t)(int8_t)v;
	return tas_write(0, 65, g_dac_vol_reg);
}

// the dac runs on this pll and nothing else does, the registers stay reachable without it
int sp1_tas2505_set_pll_pdn(bool pdn)
{
	if (!g_online) {
		return -ENODEV;
	}
	if (g_pll_known && g_pll_off == pdn) {
		return 0;
	}
	if (pdn) {
		if (!g_mute_known || !g_muted) {
			return -EBUSY;
		}
		// the dac still needs its clock to power down
		k_msleep(2);
	}
	int err = tas_write(0, 5, pdn ? TAS_PLL_OFF : TAS_PLL_ON);

	g_pll_known = !err;
	g_pll_off = pdn;
	if (!err && !pdn) {
		k_msleep(15);
	}
	return err;
}

int sp1_tas2505_set_mute(bool mute)
{
	if (!g_online) {
		return -ENODEV;
	}
	if (g_mute_known && g_muted == mute) {
		return 0;
	}
	int err = 0;

	if (mute) {
		// disable class-d before dac mute/pdn
		err = tas_write(1, 45, 0x00);
		if (!err) err = tas_write(1, 46, 0x7F);
		if (!err) err = tas_write(0, 64, 0x0C);
		if (!err) err = tas_write(0, 63, 0x30);
	} else {
		// power/unmute dac before enabling class-d
		err = sp1_tas2505_set_pll_pdn(false);
		if (!err) err = tas_write(0, 64, 0x0C);
		if (!err) err = tas_write(0, 63, 0xB0); // (l+r)/2 mono mix, soft stepping
		if (!err) err = tas_write(0, 65, g_dac_vol_reg);
		if (!err) err = tas_write(0, 64, 0x04);
		if (!err) err = tas_write(1, 46, 0x00);
		if (!err) err = tas_write(1, 48, 0x20); // safe +12 db class-d gain
		if (!err) err = tas_write(1, 45, 0x02);
	}
	if (!err) {
		g_mute_known = true;
		g_muted = mute;
	} else {
		g_mute_known = false;
	}
	return err;
}

bool sp1_tas2505_is_online(void)
{
	return g_online;
}
