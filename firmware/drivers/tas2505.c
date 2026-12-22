/*
 * SPDX-License-Identifier: MIT
 *
 * Thin, datasheet-audited TAS2505 HAL driver (TI SLAU472D, I2C 0x18).
 * Selects PRB_P3 (P0/R60 = 0x03), loads TE's decoded 5-biquad AAC/Dirac Q1.23
 * excursion-protection table into Buffer A (Page 44), and supports adaptive
 * double-buffered swaps via P44/R1 (Buffer B mirrors on Page 62).
 */
#include "tas2505.h"
#include "board_io.h"
#include "safety.h"
#include "sp1_dsp_state.h"

#include <errno.h>
#include <zephyr/drivers/i2c.h>
#include <zephyr/kernel.h>

static const struct device *const i2c = DEVICE_DT_GET(DT_NODELABEL(i2c0));
static K_MUTEX_DEFINE(tas_lock);

static uint8_t g_cur_page = 0xFFU;
static bool g_online;

static int tas_select_page_locked(uint8_t page)
{
	if (g_cur_page == page) {
		return 0;
	}
	uint8_t buf[2] = { 0x00U, page };
	int err = i2c_write(i2c, buf, sizeof(buf), TAS2505_I2C_ADDR);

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
		err = i2c_write(i2c, buf, sizeof(buf), TAS2505_I2C_ADDR);
	}
	k_mutex_unlock(&tas_lock);
	return err;
}

static int tas_read(uint8_t page, uint8_t reg, uint8_t *val)
{
	int err;

	k_mutex_lock(&tas_lock, K_FOREVER);
	err = tas_select_page_locked(page);
	if (!err) {
		err = i2c_write_read(i2c, TAS2505_I2C_ADDR, &reg, 1, val, 1);
	}
	k_mutex_unlock(&tas_lock);
	return err;
}

int sp1_tas2505_init(void)
{
	if (!device_is_ready(i2c)) {
		return -ENODEV;
	}

	sp1_board_tas_reset(true);
	k_msleep(2);
	sp1_board_tas_reset(false);
	k_msleep(2);
	g_cur_page = 0xFFU;

	int err = 0;

	err |= tas_write(0, 1, 0x01); /* SW reset */
	k_msleep(2);
	err |= tas_write(1, 2, 0x04); /* LDO */
	err |= tas_write(0, 4, 0x07); /* PLL clk = BCLK */
	err |= tas_write(0, 5, 0x94);
	err |= tas_write(0, 6, 0x07);
	err |= tas_write(0, 7, 0x00);
	err |= tas_write(0, 8, 0x00);
	k_msleep(15);
	sp1_safety_wdt_feed_all();

	err |= tas_write(0, 11, 0x82); /* NDAC = 2 */
	err |= tas_write(0, 12, 0x87); /* MDAC = 7 */
	err |= tas_write(0, 13, 0x00); /* DOSR */
	err |= tas_write(0, 14, 0x80);
	err |= tas_write(0, 27, 0x20); /* I2S, 24-bit */
	err |= tas_write(0, 28, 0x00);
	err |= tas_write(0, 60, 0x03); /* PRB_P3 (1st-order IIR + 6 biquads) */

	/* Load TE stock 5-biquad AAC/Dirac speaker protection EQ from dsp/ into Page 44 */
	sp1_tas2505_bq_q23_t stock_bqs[5];

	sp1_tas2505_stock_speaker_eq(stock_bqs);
	k_mutex_lock(&tas_lock, K_FOREVER);
	err |= tas_select_page_locked(44);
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
			err |= i2c_write(i2c, buf, sizeof(buf), TAS2505_I2C_ADDR);
		}
	}
	k_mutex_unlock(&tas_lock);

	err |= tas_write(44, 1, 0x04); /* Enable adaptive double buffering (D2=1) */
	err |= tas_write(1, 1, 0x10);
	err |= tas_write(1, 10, 0x00);
	err |= tas_write(1, 12, 0x04);
	err |= tas_write(1, 24, 0x80);
	err |= tas_write(1, 46, 0x7F); /* Start muted */

	g_online = (err == 0);
	return err ? -EIO : 0;
}

int sp1_tas2505_set_volume(uint8_t atten_reg)
{
	if (!g_online) {
		return -ENODEV;
	}
	return tas_write(1, 46, (atten_reg > 0x7FU) ? 0x7FU : atten_reg);
}

int sp1_tas2505_set_mute(bool mute)
{
	if (!g_online) {
		return -ENODEV;
	}
	if (mute) {
		return tas_write(1, 46, 0x7F) |
		       tas_write(0, 63, 0x30) |
		       tas_write(1, 45, 0x00);
	}
	return tas_write(1, 46, 0x00) |
	       tas_write(1, 48, 0x20) | /* safe +12 dB Class-D gain */
	       tas_write(1, 45, 0x02) |
	       tas_write(0, 63, 0xB0) | /* (L+R)/2 mono mix, soft stepping */
	       tas_write(0, 65, 0x00) | /* 0 dB digital vol */
	       tas_write(0, 64, 0x04);
}

int sp1_tas2505_adaptive_swap_biquad(uint8_t bq_index, const uint8_t reg_bytes[15])
{
	if (!g_online || !reg_bytes || bq_index > 5U) {
		return -EINVAL;
	}
	uint8_t ctrl = 0;
	int err = tas_read(44, 1, &ctrl);

	if (err) {
		return err;
	}
	/* D1=0 -> Buffer A active, write Buffer B (Page 62). D1=1 -> write Page 44. */
	uint8_t target_page = (ctrl & 0x02U) ? 44U : 62U;
	uint8_t base_reg = (uint8_t)(0x0CU + bq_index * 20U);

	for (int i = 0; i < 5; i++) {
		uint8_t r = (uint8_t)(base_reg + i * 4U);
		uint8_t p = target_page;

		if (r >= 0x80U) {
			p++;
			r = (uint8_t)(0x08U + (r - 0x80U));
		}
		err |= tas_write(p, r + 0U, reg_bytes[i * 3 + 0]);
		err |= tas_write(p, r + 1U, reg_bytes[i * 3 + 1]);
		err |= tas_write(p, r + 2U, reg_bytes[i * 3 + 2]);
	}
	/* Request atomic frame-boundary buffer swap (D0 self-clears) */
	err |= tas_write(44, 1, 0x05U);
	return err ? -EIO : 0;
}

bool sp1_tas2505_is_online(void)
{
	return g_online;
}
