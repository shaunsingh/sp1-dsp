/* SPDX-License-Identifier: MIT */
#include "board_io.h"

#include <errno.h>
#include <zephyr/device.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/pwm.h>
#include <zephyr/init.h>
#include <hal/nrf_gpio.h>
#include <nrf.h>
#include <soc/nrfx_coredep.h>
#include <soc_nrf_common.h>

#define USER DT_PATH(zephyr_user)

static const struct gpio_dt_spec fn_btn    = GPIO_DT_SPEC_GET(USER, fn_gpios);
static const struct gpio_dt_spec btn_com   = GPIO_DT_SPEC_GET(USER, btn_com_gpios);
static const struct gpio_dt_spec osc_en    = GPIO_DT_SPEC_GET(USER, osc_en_gpios);
static const struct gpio_dt_spec cs42_rst  = GPIO_DT_SPEC_GET(USER, cs42_rst_gpios);
static const struct gpio_dt_spec tas_rst   = GPIO_DT_SPEC_GET(USER, tas_rst_gpios);
static const struct gpio_dt_spec chg_iset  = GPIO_DT_SPEC_GET(USER, chg_iset_gpios);
static const struct gpio_dt_spec chg_en    = GPIO_DT_SPEC_GET(USER, chg_en_gpios);
static const struct gpio_dt_spec chg_stat  = GPIO_DT_SPEC_GET(USER, chg_stat_gpios);
static const struct gpio_dt_spec pgood     = GPIO_DT_SPEC_GET(USER, pgood_gpios);
static const struct gpio_dt_spec emmc_vccq = GPIO_DT_SPEC_GET(USER, emmc_vccq_gpios);
static const struct gpio_dt_spec emmc_rst  = GPIO_DT_SPEC_GET(USER, emmc_rst_gpios);
static const struct gpio_dt_spec bt_rst    = GPIO_DT_SPEC_GET(USER, bt_rst_gpios);

static const struct pwm_dt_spec leds[8] = {
	PWM_DT_SPEC_GET(DT_NODELABEL(led_t1)),
	PWM_DT_SPEC_GET(DT_NODELABEL(led_t2)),
	PWM_DT_SPEC_GET(DT_NODELABEL(led_t3)),
	PWM_DT_SPEC_GET(DT_NODELABEL(led_t4)),
	PWM_DT_SPEC_GET(DT_NODELABEL(led_p1)),
	PWM_DT_SPEC_GET(DT_NODELABEL(led_p2)),
	PWM_DT_SPEC_GET(DT_NODELABEL(led_p3)),
	PWM_DT_SPEC_GET(DT_NODELABEL(led_p4)),
};

static const uint32_t led_pins[8] = {
	NRF_GPIO_PIN_MAP(0, 29), NRF_GPIO_PIN_MAP(0, 26),
	NRF_GPIO_PIN_MAP(1, 15), NRF_GPIO_PIN_MAP(1, 14),
	NRF_GPIO_PIN_MAP(1, 13), NRF_GPIO_PIN_MAP(0, 0),
	NRF_GPIO_PIN_MAP(1, 12), NRF_GPIO_PIN_MAP(0, 1),
};

static const uint32_t emmc_bus_pins[] = {
	NRF_GPIO_PIN_MAP(0, 6), NRF_GPIO_PIN_MAP(0, 7), NRF_GPIO_PIN_MAP(0, 8),
};

/* Quiesce peripherals left running by the stock TE bootloader before Zephyr init */
static int sp1_quiesce_bootloader(void)
{
	NRF_PWM_Type *const pwm[] = { NRF_PWM0, NRF_PWM1, NRF_PWM2, NRF_PWM3 };

	for (size_t i = 0; i < ARRAY_SIZE(NVIC->ICER); i++) {
		NVIC->ICER[i] = 0xFFFFFFFFU;
		NVIC->ICPR[i] = 0xFFFFFFFFU;
	}
	for (size_t i = 0; i < ARRAY_SIZE(pwm); i++) {
		pwm[i]->INTENCLR = 0xFFFFFFFFU;
		pwm[i]->TASKS_STOP = 1;
		pwm[i]->ENABLE = 0;
		for (int c = 0; c < 4; c++) {
			pwm[i]->PSEL.OUT[c] = PWM_PSEL_OUT_CONNECT_Disconnected
					      << PWM_PSEL_OUT_CONNECT_Pos;
		}
	}
	NRF_SAADC->INTENCLR = 0xFFFFFFFFU;
	if (NRF_SAADC->ENABLE) {
		NRF_SAADC->EVENTS_STOPPED = 0;
		NRF_SAADC->TASKS_STOP = 1;
		for (int n = 0; n < 10000 && !NRF_SAADC->EVENTS_STOPPED; n++) {
		}
		NRF_SAADC->ENABLE = 0;
	}
	return 0;
}

SYS_INIT(sp1_quiesce_bootloader, PRE_KERNEL_1, 0);

int sp1_board_io_init(void)
{
	int err = 0;

	err |= gpio_pin_configure_dt(&osc_en, GPIO_OUTPUT_INACTIVE);
	err |= gpio_pin_configure_dt(&cs42_rst, GPIO_OUTPUT_ACTIVE);
	err |= gpio_pin_configure_dt(&tas_rst, GPIO_OUTPUT_ACTIVE);
	err |= gpio_pin_configure_dt(&bt_rst, GPIO_OUTPUT_ACTIVE);
	err |= gpio_pin_configure_dt(&emmc_rst, GPIO_OUTPUT_ACTIVE);
	err |= gpio_pin_configure_dt(&emmc_vccq, GPIO_OUTPUT_INACTIVE);
	for (size_t i = 0; i < ARRAY_SIZE(emmc_bus_pins); i++) {
		nrf_gpio_cfg_default(emmc_bus_pins[i]);
	}

	/* BQ24232: keep charging enabled (/CE active low), leave P1.00 input for audit */
	err |= gpio_pin_configure_dt(&chg_en, GPIO_OUTPUT_ACTIVE);
	err |= gpio_pin_configure_dt(&chg_stat, GPIO_INPUT);
	err |= gpio_pin_configure_dt(&pgood, GPIO_INPUT);
	err |= gpio_pin_configure_dt(&chg_iset, GPIO_INPUT);

	err |= gpio_pin_configure_dt(&btn_com, GPIO_OUTPUT_ACTIVE);
	err |= gpio_pin_configure_dt(&fn_btn, GPIO_INPUT);

	sp1_leds_clear();
	return err ? -EIO : 0;
}

void sp1_board_osc_enable(bool on) { gpio_pin_set_dt(&osc_en, on); }
void sp1_board_cs42_reset(bool assert) { gpio_pin_set_dt(&cs42_rst, assert); }
void sp1_board_tas_reset(bool assert) { gpio_pin_set_dt(&tas_rst, assert); }
void sp1_board_bt_reset(bool assert) { gpio_pin_set_dt(&bt_rst, assert); }
void sp1_board_btn_supply(bool on) { gpio_pin_set_dt(&btn_com, on); }

void sp1_board_codecs_kill(void)
{
	static const uint32_t pins[] = {
		NRF_DT_GPIOS_TO_PSEL(USER, cs42_rst_gpios),
		NRF_DT_GPIOS_TO_PSEL(USER, tas_rst_gpios),
		NRF_DT_GPIOS_TO_PSEL(USER, osc_en_gpios),
	};

	for (size_t i = 0; i < ARRAY_SIZE(pins); i++) {
		nrf_gpio_pin_clear(pins[i]);
		nrf_gpio_cfg_output(pins[i]);
	}
	nrfx_coredep_delay_us(50);
}

void sp1_board_prepare_system_off(void)
{
	NRF_PWM0->ENABLE = 0;
	NRF_PWM1->ENABLE = 0;
	for (size_t i = 0; i < ARRAY_SIZE(led_pins); i++) {
		nrf_gpio_pin_clear(led_pins[i]);
		nrf_gpio_cfg_output(led_pins[i]);
	}

	gpio_pin_set_dt(&osc_en, 0);
	gpio_pin_set_dt(&btn_com, 0);
	gpio_pin_set_dt(&cs42_rst, 1);
	gpio_pin_set_dt(&tas_rst, 1);
	gpio_pin_set_dt(&emmc_vccq, 0);
	gpio_pin_set_dt(&bt_rst, 1);

	/* Arm P0.27 (FUNCTION, active-low) wake sense cleanly */
	nrf_gpio_cfg_sense_input(NRF_GPIO_PIN_MAP(0, 27),
				 NRF_GPIO_PIN_PULLUP,
				 NRF_GPIO_PIN_SENSE_LOW);
}

bool sp1_board_fn_pressed(void) { return gpio_pin_get_dt(&fn_btn) > 0; }
bool sp1_board_charging(void)   { return gpio_pin_get_dt(&chg_stat) > 0; }
bool sp1_board_pgood(void)      { return gpio_pin_get_dt(&pgood) > 0; }
bool sp1_board_usb_vbus(void)   { return (NRF_POWER->USBREGSTATUS & POWER_USBREGSTATUS_VBUSDETECT_Msk) != 0; }
int  sp1_board_chg_iset_raw(void) { return gpio_pin_get_raw(chg_iset.port, chg_iset.pin); }

void sp1_led_set(uint8_t idx, uint8_t duty_pct)
{
	if (idx >= ARRAY_SIZE(leds) || !pwm_is_ready_dt(&leds[idx])) {
		return;
	}
	if (duty_pct > 100U) {
		duty_pct = 100U;
	}
	uint32_t pulse = (leds[idx].period * (uint32_t)duty_pct) / 100U;

	(void)pwm_set_pulse_dt(&leds[idx], pulse);
}

void sp1_leds_clear(void)
{
	for (uint8_t i = 0; i < ARRAY_SIZE(leds); i++) {
		sp1_led_set(i, 0U);
	}
}
