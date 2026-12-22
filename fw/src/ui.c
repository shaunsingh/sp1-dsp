#include "ui.h"
#include "safety.h"

#include <errno.h>
#include <zephyr/device.h>
#include <zephyr/drivers/adc.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/pwm.h>
#include <zephyr/init.h>
#include <zephyr/kernel.h>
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

// quiesce peripherals left running by the stock te bootloader before zephyr init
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
	NRF_SAADC->EVENTS_STARTED = 0;
	NRF_SAADC->EVENTS_END = 0;
	NRF_SAADC->EVENTS_DONE = 0;
	NRF_SAADC->EVENTS_RESULTDONE = 0;
	NRF_SAADC->EVENTS_STOPPED = 0;
	if (NRF_SAADC->ENABLE) {
		NRF_SAADC->TASKS_STOP = 1;
		for (int n = 0; n < 10000 && !NRF_SAADC->EVENTS_STOPPED; n++) {
		}
		NRF_SAADC->EVENTS_STOPPED = 0;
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

	// bq24232: keep charging enabled (/ce active low), leave p1.00 input for audit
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
	NRF_PWM_Type *const pwm[] = { NRF_PWM0, NRF_PWM1, NRF_PWM2, NRF_PWM3 };

	for (size_t i = 0; i < ARRAY_SIZE(pwm); i++) {
		pwm[i]->INTENCLR = 0xFFFFFFFFU;
		pwm[i]->TASKS_STOP = 1;
		pwm[i]->ENABLE = 0;
		for (int c = 0; c < 4; c++) {
			pwm[i]->PSEL.OUT[c] = PWM_PSEL_OUT_CONNECT_Disconnected
					      << PWM_PSEL_OUT_CONNECT_Pos;
		}
	}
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

	// arm p0.27 (function, active-low) wake sense cleanly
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

// single-resistor-ladder-safe sp-1 physical ux:
// t1 tap          -> instant peq a/b bypass toggle
// t2 tap          -> cycle preset slot (0..3)
// t3 tap          -> output select cycle (auto -> hp -> spk)
// t4 tap          -> fader lock/unlock toggle (default: locked)
// vol+ / vol-     -> +/-0.25 db (synced bidirectionally with uac2 fu)
// play tap        -> soft-ramp mute/unmute
// function+t4 3s  -> software dfu entry
// function 3s     -> clean system_off power-down

static const struct adc_dt_spec adc_chs[7] = {
	ADC_DT_SPEC_GET_BY_IDX(DT_PATH(zephyr_user), 0), // ladder1: play + t1..t4
	ADC_DT_SPEC_GET_BY_IDX(DT_PATH(zephyr_user), 1), // ladder2: vol+/-, prev/next
	ADC_DT_SPEC_GET_BY_IDX(DT_PATH(zephyr_user), 2), // fader 1
	ADC_DT_SPEC_GET_BY_IDX(DT_PATH(zephyr_user), 3), // fader 2
	ADC_DT_SPEC_GET_BY_IDX(DT_PATH(zephyr_user), 4), // fader 3
	ADC_DT_SPEC_GET_BY_IDX(DT_PATH(zephyr_user), 5), // fader 4
	ADC_DT_SPEC_GET_BY_IDX(DT_PATH(zephyr_user), 6), // vbatt
};

enum l1_btn { L1_NONE = 0, L1_PLAY, L1_T1, L1_T2, L1_T3, L1_T4 };
enum l2_btn { L2_NONE = 0, L2_VOL_UP, L2_VOL_DN, L2_NEXT, L2_PREV };

static const sp1_ui_ops_t *g_ops;
static int16_t g_raw_adc[7];
static bool g_faders_unlocked; // default locked so autoeq curves are pocket-safe
static enum l1_btn g_l1_prev = L1_NONE;
static enum l2_btn g_l2_prev = L2_NONE;
static uint32_t g_fn_down_ms;
static bool g_fn_was_down;
static uint32_t g_vol_bar_until_ms;

static enum l1_btn decode_l1(int16_t mv)
{
	// wide drift-tolerant bands for single-ladder track + play buttons
	if (mv > 2800) {
		return L1_NONE;
	}
	if (mv > 2200) {
		return L1_PLAY;
	}
	if (mv > 1650) {
		return L1_T1;
	}
	if (mv > 1150) {
		return L1_T2;
	}
	if (mv > 650) {
		return L1_T3;
	}
	return L1_T4;
}

static enum l2_btn decode_l2(int16_t mv)
{
	if (mv > 2800) {
		return L2_NONE;
	}
	if (mv > 2100) {
		return L2_VOL_UP;
	}
	if (mv > 1400) {
		return L2_VOL_DN;
	}
	if (mv > 750) {
		return L2_NEXT;
	}
	return L2_PREV;
}

static void read_all_adc(void)
{
	for (size_t i = 0; i < ARRAY_SIZE(adc_chs); i++) {
		int16_t sample = 0;
		struct adc_sequence seq = {
			.buffer = &sample,
			.buffer_size = sizeof(sample),
		};

		if (adc_is_ready_dt(&adc_chs[i]) &&
		    adc_sequence_init_dt(&adc_chs[i], &seq) == 0 &&
		    adc_read_dt(&adc_chs[i], &seq) == 0) {
			int32_t mv = sample;

			(void)adc_raw_to_millivolts_dt(&adc_chs[i], &mv);
			g_raw_adc[i] = (int16_t)mv;
		}
	}
}

static void update_leds(uint32_t now_ms)
{
	if (!g_ops) {
		return;
	}
	bool bypass = g_ops->get_bypass ? g_ops->get_bypass() : false;
	uint8_t slot = g_ops->get_slot ? g_ops->get_slot() : 0U;
	bool muted = g_ops->get_muted ? g_ops->get_muted() : false;

	// front leds: t1=peq active, t2=slot indicator pulse, t4=faders unlocked
	sp1_led_set(0, bypass ? 8U : 60U);
	sp1_led_set(1, (slot == 1U) ? 60U : 0U);
	sp1_led_set(2, (slot == 2U) ? 60U : 0U);
	sp1_led_set(3, g_faders_unlocked ? 60U : 0U);

	// side/play leds: volume bar briefly on adjust, breathe on mute
	if (now_ms < g_vol_bar_until_ms && g_ops->get_vol_db) {
		float v = g_ops->get_vol_db();
		int lit = (int)((v + 62.0f) / 15.5f);

		for (uint8_t i = 0; i < 4U; i++) {
			sp1_led_set((uint8_t)(4U + i), (i <= lit) ? 65U : 0U);
		}
	} else if (muted) {
		uint8_t breath = (uint8_t)((now_ms / 16U) % 50U);

		if (breath > 25U) {
			breath = (uint8_t)(50U - breath);
		}
		sp1_led_set(4, 0U);
		sp1_led_set(5, breath);
		sp1_led_set(6, breath);
		sp1_led_set(7, 0U);
	} else {
		for (uint8_t i = 0; i < 4U; i++) {
			sp1_led_set((uint8_t)(4U + i), (i == slot) ? 25U : 0U);
		}
	}
}

int sp1_ui_init(const sp1_ui_ops_t *ops)
{
	g_ops = ops;
	g_faders_unlocked = false;

	for (size_t i = 0; i < ARRAY_SIZE(adc_chs); i++) {
		if (adc_is_ready_dt(&adc_chs[i])) {
			(void)adc_channel_setup_dt(&adc_chs[i]);
		}
	}
	return 0;
}

void sp1_ui_poll(uint32_t now_ms)
{
	read_all_adc();

	bool fn = sp1_board_fn_pressed();
	enum l1_btn l1 = decode_l1(g_raw_adc[0]);
	enum l2_btn l2 = decode_l2(g_raw_adc[1]);

	// function holds: function+play 2s -> bt pair; function+t4 3s -> dfu; function alone 3s -> system_off
	if (fn) {
		if (!g_fn_was_down) {
			g_fn_was_down = true;
			g_fn_down_ms = now_ms;
		} else if (l1 == L1_PLAY && (now_ms - g_fn_down_ms) >= 2000U) {
			if (g_ops && g_ops->on_bt_pair) {
				g_ops->on_bt_pair();
			}
			g_fn_down_ms = now_ms;
		} else if ((now_ms - g_fn_down_ms) >= 3000U) {
			if (l1 == L1_T4) {
				for (uint8_t k = 0; k < 2U; k++) {
					for (uint8_t i = 0; i < 8U; i++) {
						sp1_led_set(i, 80U);
					}
					k_msleep(80);
					sp1_leds_clear();
					k_msleep(80);
				}
				sp1_safety_enter_dfu();
			} else if (l1 == L1_NONE && l2 == L2_NONE) {
				sp1_safety_system_off();
			}
		}
	} else {
		g_fn_was_down = false;
	}

	// single-press edges on ladder1 (function+t1 spatial, function+t2 loudness)
	if (l1 != g_l1_prev && g_ops) {
		if (fn && l1 == L1_T1) {
			if (g_ops->on_cycle_spatial) {
				g_ops->on_cycle_spatial();
			}
			for (uint8_t i = 0; i < 4U; i++) {
				sp1_led_set(i, 70U);
			}
			k_msleep(60);
			sp1_leds_clear();
		} else if (fn && l1 == L1_T2) {
			if (g_ops->on_cycle_loudness) {
				g_ops->on_cycle_loudness();
			}
			sp1_led_set(1, 70U);
			sp1_led_set(2, 70U);
			k_msleep(60);
			sp1_leds_clear();
		} else if (!fn) {
			switch (l1) {
			case L1_T1:
				if (g_ops->on_toggle_bypass) {
					g_ops->on_toggle_bypass();
				}
				break;
			case L1_T2:
				if (g_ops->on_cycle_slot) {
					g_ops->on_cycle_slot();
				}
				break;
			case L1_T3:
				if (g_ops->on_cycle_output) {
					g_ops->on_cycle_output();
				}
				break;
			case L1_T4:
				g_faders_unlocked = !g_faders_unlocked;
				break;
			case L1_PLAY:
				if (g_ops->on_toggle_mute) {
					g_ops->on_toggle_mute();
				}
				break;
			default:
				break;
			}
		}
	}
	g_l1_prev = l1;

	// volume +/- on ladder2
	if (l2 != g_l2_prev && g_ops && g_ops->on_vol_step) {
		if (l2 == L2_VOL_UP) {
			g_ops->on_vol_step(0.25f);
			g_vol_bar_until_ms = now_ms + 1200U;
		} else if (l2 == L2_VOL_DN) {
			g_ops->on_vol_step(-0.25f);
			g_vol_bar_until_ms = now_ms + 1200U;
		}
	}
	g_l2_prev = l2;

	// faders 1-4: completely ignored while t4 lock is engaged
	if (g_faders_unlocked && g_ops && g_ops->on_fader_trim) {
		for (uint8_t i = 0; i < 4U; i++) {
			float norm = ((float)g_raw_adc[2U + i] - 1650.0f) / 1650.0f;

			if (norm > 1.0f) {
				norm = 1.0f;
			}
			if (norm < -1.0f) {
				norm = -1.0f;
			}
			g_ops->on_fader_trim(i, norm * 6.0f);
		}
	}

	update_leds(now_ms);
}

void sp1_ui_get_raw_adc(int16_t out[7])
{
	for (size_t i = 0; i < 7U; i++) {
		out[i] = g_raw_adc[i];
	}
}
