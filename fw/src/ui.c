#include "ui.h"
#include "btn.h"
#include "consumer.h"
#include "safety.h"
#include "usb.h"
#include "visual.h"
#include "cybt.h"

#include <errno.h>
#include <string.h>
#include <zephyr/device.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/pwm.h>
#include <zephyr/init.h>
#include <zephyr/kernel.h>
#include <hal/nrf_gpio.h>
#include <nrfx.h>
#include <lib/nrfx_coredep.h>
#include <soc_nrf_common.h>

#define USER DT_PATH(zephyr_user)

#define SP1_LED_BAR_PCT        75U
#define SP1_LED_BATT_PCT       15U
#define SP1_TOGGLE_ACK_MS      90U
#define SP1_FADER_BAR_MS       900U
#define SP1_VOL_BAR_MS         1500U
#define SP1_BATT_RAW_MIN       1950
#define SP1_BATT_RAW_MAX       2480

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
static const struct gpio_dt_spec bt_csn    = GPIO_DT_SPEC_GET(USER, bt_csn_gpios);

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
	// the driver skips a disconnect on a pin it never used, the bootloader may have left it driven
	nrf_gpio_cfg_default(NRF_DT_GPIOS_TO_PSEL(USER, bt_csn_gpios));
	err |= gpio_pin_configure_dt(&bt_csn, GPIO_DISCONNECTED);
	err |= gpio_pin_configure_dt(&bt_rst, GPIO_OUTPUT_ACTIVE);
	err |= gpio_pin_configure_dt(&emmc_rst, GPIO_OUTPUT_ACTIVE);
	err |= gpio_pin_configure_dt(&emmc_vccq, GPIO_OUTPUT_INACTIVE);
	for (size_t i = 0; i < ARRAY_SIZE(emmc_bus_pins); i++) {
		nrf_gpio_cfg_default(emmc_bus_pins[i]);
	}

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
void sp1_board_bt_csn(bool high) { (void)gpio_pin_configure_dt(&bt_csn, high ? GPIO_OUTPUT_ACTIVE : GPIO_DISCONNECTED); }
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
	// a background scan can still own the saadc
	NRF_SAADC->TASKS_STOP = 1;
	for (int n = 0; n < 10000 && !NRF_SAADC->EVENTS_STOPPED; n++) {
	}
	NRF_SAADC->EVENTS_STOPPED = 0;
	NRF_SAADC->ENABLE = 0;

	gpio_pin_set_dt(&osc_en, 0);
	gpio_pin_set_dt(&btn_com, 1);
	gpio_pin_set_dt(&cs42_rst, 1);
	gpio_pin_set_dt(&tas_rst, 1);
	gpio_pin_set_dt(&emmc_vccq, 0);
	gpio_pin_set_dt(&bt_rst, 1);
	sp1_board_bt_csn(false);
	// controller rts and tx, a recovery cut short may still drive them
	nrf_gpio_cfg_default(NRF_GPIO_PIN_MAP(1, 1));
	nrf_gpio_cfg_default(NRF_GPIO_PIN_MAP(1, 2));

	nrf_gpio_cfg_sense_input(NRF_GPIO_PIN_MAP(0, 27),
				 NRF_GPIO_PIN_PULLUP,
				 NRF_GPIO_PIN_SENSE_LOW);

	// lpcomp on ain0 (p0.02) wakes from systemoff on t4 (vdd/3 > vdd/4)
	NRF_LPCOMP->ENABLE = 0U;
	NRF_LPCOMP->PSEL = LPCOMP_PSEL_PSEL_AnalogInput0;
	NRF_LPCOMP->REFSEL = LPCOMP_REFSEL_REFSEL_Ref2_8Vdd;
	NRF_LPCOMP->ANADETECT = LPCOMP_ANADETECT_ANADETECT_Up;
	NRF_LPCOMP->EXTREFSEL = 0U;
	NRF_LPCOMP->HYST = LPCOMP_HYST_HYST_Enabled;
	NRF_LPCOMP->EVENTS_READY = 0U;
	NRF_LPCOMP->EVENTS_UP = 0U;
	NRF_LPCOMP->EVENTS_DOWN = 0U;
	NRF_LPCOMP->EVENTS_CROSS = 0U;
	NRF_LPCOMP->ENABLE = 1U;
	NRF_LPCOMP->TASKS_START = 1U;
	for (uint32_t i = 0U; i < 10000U && !NRF_LPCOMP->EVENTS_READY; i++) {
	}
	NRF_LPCOMP->EVENTS_UP = 0U;
}

bool sp1_board_fn_pressed(void) { return gpio_pin_get_dt(&fn_btn) > 0; }
bool sp1_board_charging(void)   { return gpio_pin_get_dt(&chg_stat) > 0; }
bool sp1_board_pgood(void)      { return gpio_pin_get_dt(&pgood) > 0; }
bool sp1_board_usb_vbus(void)   { return (NRF_POWER->USBREGSTATUS & POWER_USBREGSTATUS_VBUSDETECT_Msk) != 0; }
int  sp1_board_chg_iset_raw(void) { return gpio_pin_get_raw(chg_iset.port, chg_iset.pin); }

static NRF_PWM_Type *const led_pwm[2] = { NRF_PWM0, NRF_PWM1 };
static struct { uint32_t inten, enable, psel[4]; } g_pwm_saved[2];
static bool g_pwm_off;

// the driver reads the pins from the registers and keeps the rest of its setup there
static void led_pwm_off(void)
{
	if (g_pwm_off) return;
	sp1_leds_clear();
	// the driver learns from an interrupt that a period of 0.5 ms ended, without it the next pulse would wait for ever
	k_msleep(1);
	for (size_t i = 0; i < ARRAY_SIZE(led_pwm); i++) {
		NRF_PWM_Type *const pwm = led_pwm[i];

		g_pwm_saved[i].inten = pwm->INTEN;
		g_pwm_saved[i].enable = pwm->ENABLE;
		pwm->INTENCLR = 0xFFFFFFFFU;
		pwm->TASKS_STOP = 1;
		pwm->ENABLE = 0;
		for (int c = 0; c < 4; c++) {
			g_pwm_saved[i].psel[c] = pwm->PSEL.OUT[c];
			pwm->PSEL.OUT[c] = PWM_PSEL_OUT_CONNECT_Disconnected << PWM_PSEL_OUT_CONNECT_Pos;
		}
	}
	for (size_t i = 0; i < ARRAY_SIZE(led_pins); i++) {
		nrf_gpio_pin_clear(led_pins[i]);
		nrf_gpio_cfg_output(led_pins[i]);
	}
	g_pwm_off = true;
}

static void led_pwm_on(void)
{
	if (!g_pwm_off) return;
	for (size_t i = 0; i < ARRAY_SIZE(led_pins); i++) {
		nrf_gpio_pin_clear(led_pins[i]);
		nrf_gpio_cfg_output(led_pins[i]);
	}
	for (size_t i = 0; i < ARRAY_SIZE(led_pwm); i++) {
		NRF_PWM_Type *const pwm = led_pwm[i];

		// pins only change while the block is off
		for (int c = 0; c < 4; c++) pwm->PSEL.OUT[c] = g_pwm_saved[i].psel[c];
		pwm->EVENTS_STOPPED = 0;
		pwm->ENABLE = g_pwm_saved[i].enable;
		pwm->INTENSET = g_pwm_saved[i].inten;
	}
	g_pwm_off = false;
}

void sp1_led_set(uint8_t idx, uint8_t duty_pct)
{
	if (g_pwm_off || idx >= ARRAY_SIZE(leds) || !pwm_is_ready_dt(&leds[idx])) {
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

// direct polled saadc channel inputs matching sp1.dts (ain0/1/3/6/2/7/4)
static const uint32_t saadc_pselp[7] = {
	SAADC_CH_PSELP_PSELP_AnalogInput0, // ladder1: play + t1..t4
	SAADC_CH_PSELP_PSELP_AnalogInput1, // ladder2: vol+/-, prev/next
	SAADC_CH_PSELP_PSELP_AnalogInput3, // fader 1
	SAADC_CH_PSELP_PSELP_AnalogInput6, // fader 2
	SAADC_CH_PSELP_PSELP_AnalogInput2, // fader 3
	SAADC_CH_PSELP_PSELP_AnalogInput7, // fader 4
	SAADC_CH_PSELP_PSELP_AnalogInput4, // vbatt
};

static const sp1_ui_ops_t *g_ops;
static int16_t g_raw_adc[7];
static int16_t g_adc_dma[8] __aligned(4);
static bool g_adc_busy;

// audio owns ppi channels 0 and 1
#define SP1_ADC_PPI_CH 2U
static sp1_btn_state_t g_btn;
static sp1_fader_t g_faders[4];
static uint8_t g_adc_fail;

static sp1_top_mode_t g_top_mode;
static uint32_t g_top_start_ms;
static uint8_t g_top_bar_count;
static bool g_ack_active;
static uint32_t g_ack_until_ms;
static uint8_t g_ack_idx;
static uint8_t g_ack_duty;
static sp1_saver_t g_saver;
static sp1_bt_led_t g_bt_led;
static sp1_visual_t g_visual;
static uint32_t g_ui_act_seq;

static bool g_fader_bar_active;
static uint8_t g_fader_bar_idx;
static uint32_t g_fader_bar_until_ms;
static uint32_t g_fader_bar_stamp_ms;
static float g_fader_bar_val;
static bool g_vol_bar_active;
static uint32_t g_vol_bar_until_ms;
static uint32_t g_vol_bar_stamp_ms;

static bool g_vol_hid_active;
static bool g_vol_local_fb;
static uint32_t g_vol_uac_seq;
static uint32_t g_vol_press_ms;
static uint32_t g_vol_start, g_vol_next;
static float g_vol_dir;
static float g_vol_tap_dir;
static uint32_t g_vol_tap_seq;
static uint32_t g_vol_tap_due_ms;

static bool saadc_wait_event(volatile uint32_t *evt, uint32_t timeout_us)
{
	for (uint32_t i = 0U; i < timeout_us; i += 10U) {
		if (*evt) {
			return true;
		}
		k_busy_wait(10);
	}
	return *evt != 0U;
}

static void saadc_hw_init(void)
{
	NVIC_DisableIRQ(SAADC_IRQn);
	NRF_SAADC->INTENCLR = 0xFFFFFFFFU;
	NRF_SAADC->ENABLE = 0U;
	NRF_SAADC->RESOLUTION = SAADC_RESOLUTION_VAL_12bit;
	NRF_SAADC->OVERSAMPLE = SAADC_OVERSAMPLE_OVERSAMPLE_Over4x;
	NRF_SAADC->SAMPLERATE = SAADC_SAMPLERATE_MODE_Task;

	const uint32_t ratio_cfg =
		(SAADC_CH_CONFIG_RESP_Bypass << SAADC_CH_CONFIG_RESP_Pos) |
		(SAADC_CH_CONFIG_RESN_Bypass << SAADC_CH_CONFIG_RESN_Pos) |
		(SAADC_CH_CONFIG_GAIN_Gain1_4 << SAADC_CH_CONFIG_GAIN_Pos) |
		(SAADC_CH_CONFIG_REFSEL_VDD1_4 << SAADC_CH_CONFIG_REFSEL_Pos) |
		(SAADC_CH_CONFIG_TACQ_20us << SAADC_CH_CONFIG_TACQ_Pos) |
		(SAADC_CH_CONFIG_MODE_SE << SAADC_CH_CONFIG_MODE_Pos) |
		(SAADC_CH_CONFIG_BURST_Enabled << SAADC_CH_CONFIG_BURST_Pos);
	const uint32_t batt_cfg =
		(SAADC_CH_CONFIG_RESP_Bypass << SAADC_CH_CONFIG_RESP_Pos) |
		(SAADC_CH_CONFIG_RESN_Bypass << SAADC_CH_CONFIG_RESN_Pos) |
		(SAADC_CH_CONFIG_GAIN_Gain1_6 << SAADC_CH_CONFIG_GAIN_Pos) |
		(SAADC_CH_CONFIG_REFSEL_Internal << SAADC_CH_CONFIG_REFSEL_Pos) |
		(SAADC_CH_CONFIG_TACQ_20us << SAADC_CH_CONFIG_TACQ_Pos) |
		(SAADC_CH_CONFIG_MODE_SE << SAADC_CH_CONFIG_MODE_Pos) |
		(SAADC_CH_CONFIG_BURST_Enabled << SAADC_CH_CONFIG_BURST_Pos);

	for (size_t i = 0; i < 6U; i++) {
		NRF_SAADC->CH[i].PSELP = saadc_pselp[i];
		NRF_SAADC->CH[i].PSELN = SAADC_CH_PSELN_PSELN_NC;
		NRF_SAADC->CH[i].CONFIG = ratio_cfg;
	}
	NRF_SAADC->CH[6].PSELP = saadc_pselp[6];
	NRF_SAADC->CH[6].PSELN = SAADC_CH_PSELN_PSELN_NC;
	NRF_SAADC->CH[6].CONFIG = batt_cfg;
	NRF_SAADC->CH[7].PSELP = SAADC_CH_PSELP_PSELP_NC;
	NRF_SAADC->CH[7].PSELN = SAADC_CH_PSELN_PSELN_NC;
	NRF_PPI->CH[SP1_ADC_PPI_CH].EEP = (uint32_t)&NRF_SAADC->EVENTS_STARTED;
	NRF_PPI->CH[SP1_ADC_PPI_CH].TEP = (uint32_t)&NRF_SAADC->TASKS_SAMPLE;
	NRF_PPI->CHENSET = 1UL << SP1_ADC_PPI_CH;
}

// polled scan avoids nrfx_saadc irq hang under 1 khz usb sof, ppi samples once started
static void adc_start(void)
{
	NRF_SAADC->ENABLE = 1U;
	NRF_SAADC->EVENTS_STARTED = 0U;
	NRF_SAADC->EVENTS_END = 0U;
	NRF_SAADC->EVENTS_STOPPED = 0U;
	NRF_SAADC->RESULT.PTR = (uint32_t)(uintptr_t)g_adc_dma;
	NRF_SAADC->RESULT.MAXCNT = 7U;
	NRF_SAADC->TASKS_START = 1U;
	g_adc_busy = true;
}

// true when a whole scan landed, the scan has ended or overrun so stopped follows within cycles
static bool adc_finish(void)
{
	bool complete = NRF_SAADC->EVENTS_END && NRF_SAADC->RESULT.AMOUNT == 7U;

	NRF_SAADC->TASKS_STOP = 1U;
	for (int n = 0; n < 1000 && !NRF_SAADC->EVENTS_STOPPED; n++) {
	}
	bool stopped = NRF_SAADC->EVENTS_STOPPED != 0U;

	NRF_SAADC->EVENTS_STARTED = 0U;
	NRF_SAADC->EVENTS_END = 0U;
	NRF_SAADC->EVENTS_STOPPED = 0U;
	NRF_SAADC->ENABLE = 0U;
	g_adc_busy = false;
	if (!complete || !stopped) return false;
	memcpy(g_raw_adc, g_adc_dma, sizeof(g_raw_adc));
	return true;
}

// collect the scan started by the last poll, then start the next one
static bool adc_poll(void)
{
	bool fresh = g_adc_busy && adc_finish();

	adc_start();
	return fresh;
}

static bool read_all_adc(void)
{
	if (g_adc_busy) (void)adc_finish();
	adc_start();
	(void)saadc_wait_event(&NRF_SAADC->EVENTS_END, 3000U);
	return adc_finish();
}

bool sp1_board_l1_high(void)
{
	return read_all_adc() && g_raw_adc[0] >= SP1_L1_NONE_MAX;
}

// bottom-up bar on side leds (idx 7 bottom .. 4 top)
static void set_side_bar(float norm, uint8_t max_duty)
{
	if (norm < 0.0f) norm = 0.0f;
	else if (norm > 1.0f) norm = 1.0f;
	float scaled = norm * 4.0f;

	for (uint8_t step = 0U; step < 4U; step++) {
		float seg = scaled - (float)step;
		uint8_t duty = 0U;

		if (seg >= 1.0f) {
			duty = max_duty;
		} else if (seg > 0.0f) {
			duty = (uint8_t)(seg * (float)max_duty);
		}
		sp1_led_set((uint8_t)(7U - step), duty);
	}
}

static void update_leds(uint32_t now_ms)
{
	if (!g_ops) {
		return;
	}
	uint8_t side[4];
	// keep bt link state tracked while dark so waking never triggers a stale connect pulse
	const bool show_bt = sp1_led_side(&g_bt_led, g_ops->bt_state ? g_ops->bt_state() : CYBT_STATE_OFF,
					  g_ops->pair_pending && g_ops->pair_pending(),
					  g_ops->phone_pairing && g_ops->phone_pairing(), now_ms, side);

	if (g_btn.off_hold_ms >= SP1_BTN_OFF_MS / 4U) {
		sp1_saver_wake(&g_saver, now_ms);
	}
	if (!sp1_saver_leds_on(&g_saver, now_ms)) {
		g_bt_led.pulsing = false;
		g_fader_bar_active = false;
		g_vol_bar_active = false;
		g_ack_active = false;
		g_top_mode = SP1_TOP_STEADY;
		led_pwm_off();
		return;
	}
	if (g_pwm_off) {
		led_pwm_on();
	}
	bool bypass = g_ops->get_bypass ? g_ops->get_bypass() : false;
	uint8_t slot = g_ops->get_slot ? g_ops->get_slot() : 0U;
	uint8_t spatial_level = g_ops->get_spatial_level ? g_ops->get_spatial_level() : 0U;
	bool loud_on = g_ops->get_loudness_on ? g_ops->get_loudness_on() : false;
	bool faders_on = g_ops->get_faders_enabled ? g_ops->get_faders_enabled() : true;

	uint32_t elapsed = now_ms - g_top_start_ms;
	g_top_mode = sp1_overlay_mode(g_top_mode, elapsed);
	if (g_ack_active && (int32_t)(g_ack_until_ms - now_ms) <= 0) {
		g_ack_active = false;
	}

	uint8_t top[4];

	sp1_led_compute_top(top, g_top_mode, spatial_level, loud_on, bypass, faders_on,
			    slot, g_top_bar_count, elapsed);
	if (g_top_mode == SP1_TOP_STEADY && g_ack_active && g_ack_idx < 4U) {
		top[g_ack_idx] = g_ack_duty;
	}
	for (uint8_t i = 0U; i < 4U; i++) {
		sp1_led_set(i, top[i]);
	}

	// a t4 tap toggles the tone faders, so the countdown waits a quarter of the hold, then p1..p4 drop in four even steps
	if (g_btn.off_hold_ms >= SP1_BTN_OFF_MS / 4U) {
		uint32_t stage = (g_btn.off_hold_ms - SP1_BTN_OFF_MS / 4U) * 4U / (SP1_BTN_OFF_MS - SP1_BTN_OFF_MS / 4U);

		if (stage < 3U) {
			for (uint8_t i = 0U; i < 4U; i++) {
				sp1_led_set((uint8_t)(4U + i), (i >= stage) ? SP1_LED_BAR_PCT : 0U);
			}
		} else {
			uint8_t pulse = (uint8_t)((now_ms / 8U) % 70U);
			if (pulse > 35U) pulse = (uint8_t)(70U - pulse);
			sp1_led_set(4U, 0U);
			sp1_led_set(5U, 0U);
			sp1_led_set(6U, 0U);
			sp1_led_set(7U, (uint8_t)(20U + pulse * 2U));
		}
		return;
	}

	if (g_fader_bar_active && (!sp1_fader_live(g_fader_bar_idx, faders_on) || (int32_t)(g_fader_bar_until_ms - now_ms) <= 0)) {
		g_fader_bar_active = false;
	}
	if (g_vol_bar_active && (int32_t)(g_vol_bar_until_ms - now_ms) <= 0) {
		g_vol_bar_active = false;
	}
	uint8_t bar = sp1_side_bar_pick(g_vol_bar_active && g_ops->get_vol_db, g_vol_bar_stamp_ms,
					g_fader_bar_active, g_fader_bar_stamp_ms);
	if (bar == 1U) {
		set_side_bar((g_ops->get_vol_db() + 62.0f) / 62.0f, SP1_LED_BAR_PCT);
		return;
	}
	if (bar == 2U) {
		set_side_bar(g_fader_bar_val, SP1_LED_BAR_PCT);
		return;
	}
	if (show_bt) {
		static uint32_t last_frame;
		if (now_ms - last_frame < 20U) return;
		last_frame = now_ms;
		for (uint8_t i = 0; i < 4; ++i) sp1_led_set((uint8_t)(4U + i), side[i]);
		return;
	}
	if (sp1_saver_idle_side(&g_saver) && (!g_ops->audio_live || !g_ops->audio_live())) {
		int raw = g_raw_adc[6];
		int lit = 1;

		if (raw > SP1_BATT_RAW_MIN) {
			lit = 1 + ((raw - SP1_BATT_RAW_MIN) * 3) / (SP1_BATT_RAW_MAX - SP1_BATT_RAW_MIN);
			if (lit > 4) lit = 4;
		}
		uint8_t top_duty = SP1_LED_BATT_PCT;

		if (sp1_board_charging()) {
			uint8_t p = (uint8_t)((now_ms / 40U) % 24U);
			if (p > 12U) p = (uint8_t)(24U - p);
			top_duty = (uint8_t)(6U + p);
		}
		for (uint8_t step = 0U; step < 4U; step++) {
			uint8_t duty = 0U;

			if ((int)step < lit) {
				duty = ((int)step == lit - 1) ? top_duty : SP1_LED_BATT_PCT;
			}
			sp1_led_set((uint8_t)(7U - step), duty);
		}
		return;
	}
	uint8_t bars[4] = {0};

	// a top overlay gets the panel to itself, the visualizer fades back in once its calls resume
	if (sp1_saver_idle_side(&g_saver) && g_top_mode == SP1_TOP_STEADY && g_ops->get_visualizer &&
	    g_ops->get_visualizer() && g_ops->take_visual)
		sp1_visual_step(&g_visual, g_ops->take_visual(), now_ms, bars);
	for (uint8_t i = 0U; i < 4U; i++) sp1_led_set((uint8_t)(7U - i), bars[i]);
}

static void arm_toggle_ack(uint8_t idx, bool now_on, uint32_t now_ms)
{
	if (!g_ops || idx >= 4U) return;
	g_top_mode = SP1_TOP_STEADY;
	g_ack_active = true;
	g_ack_idx = idx;
	g_ack_duty = now_on ? SP1_LED_ACTIVE_PCT : 0U;
	g_ack_until_ms = now_ms + SP1_TOGGLE_ACK_MS;
}

static void scrub(uint8_t bit)
{
	static sp1_scrub_t state;
	bool bt = g_ops && g_ops->bt_output && g_ops->bt_output() && !sp1_usb_cc_ready();

	sp1_scrub_set(&state, bit, bt, sp1_usb_cc_hold, sp1_cybt_scrub);
}

static void handle_volume_press(float dir, uint8_t cc_bit, uint32_t now_ms)
{
	g_vol_tap_dir = 0.0f;
	g_vol_dir = dir;
	g_vol_press_ms = now_ms;
	g_vol_start = now_ms;
	g_vol_next = 0U;
	g_vol_uac_seq = sp1_usb_uac_vol_seq();
	g_vol_local_fb = false;
	sp1_ui_notify_volume(now_ms);
	g_vol_hid_active = sp1_usb_cc_ready();
	if (g_vol_hid_active) {
		(void)sp1_usb_cc_hold(cc_bit, true);
	} else {
		g_vol_local_fb = true;
		if (g_ops && g_ops->on_vol_step) g_ops->on_vol_step(dir);
	}
}

static void handle_volume_release(void)
{
	if (g_vol_hid_active) {
		(void)sp1_usb_cc_hold(0x60U, false);
		if (!g_vol_local_fb && sp1_usb_uac_vol_seq() == g_vol_uac_seq) {
			g_vol_tap_dir = g_vol_dir;
			g_vol_tap_seq = g_vol_uac_seq;
			g_vol_tap_due_ms = g_vol_press_ms + 120U;
		}
	}
	g_vol_hid_active = false;
	g_vol_local_fb = false;
	g_vol_dir = 0.0f;
}

static void tick_volume(uint32_t now_ms)
{
	if (g_vol_tap_dir != 0.0f) {
		if (sp1_usb_uac_vol_seq() != g_vol_tap_seq) {
			g_vol_tap_dir = 0.0f;
		} else if ((int32_t)(now_ms - g_vol_tap_due_ms) >= 0) {
			float dir = g_vol_tap_dir;

			g_vol_tap_dir = 0.0f;
			sp1_ui_notify_volume(now_ms);
			if (g_ops && g_ops->on_vol_step) g_ops->on_vol_step(dir);
		}
	}
	if (g_vol_dir == 0.0f) return;
	if (g_vol_hid_active && !sp1_usb_cc_ready()) {
		g_vol_hid_active = false;
		g_vol_local_fb = true;
	}
	if (g_vol_hid_active) {
		if (sp1_usb_uac_vol_seq() != g_vol_uac_seq) {
			g_vol_local_fb = false;
			return;
		}
		if (!g_vol_local_fb && (now_ms - g_vol_press_ms) >= 120U) {
			g_vol_local_fb = true;
			g_vol_start = now_ms;
			g_vol_next = 0U;
			sp1_ui_notify_volume(now_ms);
			if (g_ops && g_ops->on_vol_step) g_ops->on_vol_step(g_vol_dir);
			return;
		}
		if (!g_vol_local_fb) return;
	}
	if (!sp1_repeat_due(now_ms, g_vol_start, &g_vol_next)) return;
	sp1_ui_notify_volume(now_ms);
	if (g_ops && g_ops->on_vol_step) g_ops->on_vol_step(g_vol_dir);
}

int sp1_ui_init(const sp1_ui_ops_t *ops)
{
	g_ops = ops;
	g_top_mode = SP1_TOP_STEADY;
	g_ack_active = false;
	g_fader_bar_active = false;
	g_vol_bar_active = false;
	g_vol_bar_stamp_ms = 0U;
	g_fader_bar_stamp_ms = 0U;
	g_vol_hid_active = false;
	g_vol_local_fb = false;
	g_vol_dir = 0.0f;
	g_vol_tap_dir = 0.0f;
	g_saver = (sp1_saver_t){0};
	g_bt_led = (sp1_bt_led_t){0};
	g_visual = (sp1_visual_t){0};
	if (g_pwm_off) led_pwm_on();
	sp1_btn_init(&g_btn);
	saadc_hw_init();
	adc_start();
	return 0;
}

void sp1_ui_wake(uint32_t now_ms)
{
	sp1_saver_wake(&g_saver, now_ms);
}

void sp1_ui_notify_volume(uint32_t now_ms)
{
	g_vol_bar_active = true;
	g_vol_bar_stamp_ms = now_ms;
	g_vol_bar_until_ms = now_ms + SP1_VOL_BAR_MS;
	sp1_ui_wake(now_ms);
}

void sp1_ui_show_top_bar(uint8_t count, uint32_t now_ms)
{
	g_top_mode = SP1_TOP_BAR;
	g_top_start_ms = now_ms;
	g_top_bar_count = (count > 4U) ? 4U : count;
	sp1_ui_wake(now_ms);
}

void sp1_ui_show_top_select(uint8_t idx, uint32_t now_ms)
{
	g_top_mode = SP1_TOP_SELECT;
	g_top_start_ms = now_ms;
	g_top_bar_count = (idx > 4U) ? 0U : idx;
	sp1_ui_wake(now_ms);
}

void sp1_ui_flash_top_all(uint32_t now_ms)
{
	g_top_mode = SP1_TOP_FLASH;
	g_top_start_ms = now_ms;
	sp1_ui_wake(now_ms);
}

void sp1_ui_alert(uint32_t now_ms)
{
	g_top_mode = SP1_TOP_ALERT;
	g_top_start_ms = now_ms;
	sp1_ui_wake(now_ms);
}

void sp1_ui_poll(uint32_t now_ms)
{
	uint32_t ev = 0U;
	if (adc_poll()) {
		g_adc_fail = 0U;
		const bool fn = sp1_board_fn_pressed();

		ev = sp1_btn_step(&g_btn, g_raw_adc[0], g_raw_adc[1], fn, now_ms);
		if (ev != 0U || fn || g_vol_dir != 0.0f) {
			++g_ui_act_seq;
		}
	} else {
		if (++g_adc_fail >= 10U) {
			g_adc_fail = 0U;
			ev = SP1_BTN_VOL_REL | SP1_BTN_SCRUB_END;
			sp1_btn_init(&g_btn);
		} else {
			sp1_usb_cc_retry();
			tick_volume(now_ms);
			update_leds(k_uptime_get_32());
			return;
		}
	}
	if (ev & SP1_BTN_SCRUB_END) scrub(0U);
	if (ev & SP1_BTN_REW) scrub(SP1_CC_REW);
	if (ev & SP1_BTN_FF) scrub(SP1_CC_FF);
	if (ev & SP1_BTN_PAIR) {
		sp1_ui_wake(now_ms);
		if (g_ops && g_ops->on_pair) g_ops->on_pair();
		else (void)sp1_cybt_pair_first();
	}
	sp1_usb_cc_retry();

	if ((ev & SP1_BTN_DFU) != 0U) {
		if (g_ops && g_ops->on_dfu) g_ops->on_dfu();
		else sp1_safety_enter_dfu();
	}
	if ((ev & SP1_BTN_SYSTEM_OFF) != 0U) {
		if (g_ops && g_ops->on_system_off) g_ops->on_system_off();
		else sp1_safety_system_off();
	}

	if (g_ops) {
		if ((ev & SP1_BTN_MEDIA_PLAY) != 0U && g_ops->on_media_play) g_ops->on_media_play();
		if ((ev & SP1_BTN_MEDIA_NEXT) != 0U && g_ops->on_media_next) g_ops->on_media_next();
		if ((ev & SP1_BTN_MEDIA_PREV) != 0U && g_ops->on_media_prev) g_ops->on_media_prev();

		if ((ev & SP1_BTN_VOL_REL) != 0U) handle_volume_release();
		if ((ev & SP1_BTN_VOL_UP) != 0U) handle_volume_press(1.0f, 0x20U, now_ms);
		if ((ev & SP1_BTN_VOL_DN) != 0U) handle_volume_press(-1.0f, 0x40U, now_ms);
		tick_volume(now_ms);

		if ((ev & SP1_BTN_TOGGLE_SPATIAL) != 0U && g_ops->on_toggle_spatial) {
			g_top_mode = SP1_TOP_STEADY;
			g_ack_active = false;
			g_ops->on_toggle_spatial();
			sp1_ui_wake(now_ms);
		}
		if ((ev & SP1_BTN_TOGGLE_LOUD) != 0U && g_ops->on_toggle_loudness) {
			g_top_mode = SP1_TOP_STEADY;
			g_ack_active = false;
			g_ops->on_toggle_loudness();
			sp1_ui_wake(now_ms);
		}
		if ((ev & SP1_BTN_CYCLE_PROFILE) != 0U && g_ops->on_cycle_profile) {
			g_ops->on_cycle_profile();
			g_top_mode = SP1_TOP_PRESET;
			g_top_start_ms = now_ms;
			g_ack_active = false;
			sp1_ui_wake(now_ms);
		}
		if ((ev & SP1_BTN_USB_MODE) != 0U && g_ops->on_toggle_surround) {
			g_ops->on_toggle_surround();
			sp1_ui_wake(now_ms);
		}
		if ((ev & SP1_BTN_INPUT) != 0U && g_ops->on_input) {
			g_ops->on_input();
			sp1_ui_wake(now_ms);
		}
		if ((ev & SP1_BTN_OUTPUT) != 0U && g_ops->on_output) {
			g_ops->on_output();
			sp1_ui_wake(now_ms);
		}
		if ((ev & SP1_BTN_PAIR_PHONE) != 0U && g_ops->on_pair_phone) {
			g_ops->on_pair_phone();
			sp1_ui_wake(now_ms);
		}
		if ((ev & SP1_BTN_SAVER) != 0U && g_ops->on_saver) g_ops->on_saver();
		if ((ev & SP1_BTN_DYSON_ANC) != 0U && g_ops->on_dyson_anc) {
			g_ops->on_dyson_anc();
			sp1_ui_wake(now_ms);
		}
		if ((ev & SP1_BTN_DYSON_EQ) != 0U && g_ops->on_dyson_eq) {
			g_ops->on_dyson_eq();
			sp1_ui_wake(now_ms);
		}
		if ((ev & SP1_BTN_DYSON_FAN) != 0U && g_ops->on_dyson_fan) {
			g_ops->on_dyson_fan();
			sp1_ui_wake(now_ms);
		}
		if ((ev & SP1_BTN_TOGGLE_FADERS) != 0U && g_ops->on_toggle_faders) {
			g_ops->on_toggle_faders();
			bool now_on = g_ops->get_faders_enabled && g_ops->get_faders_enabled();

			if (now_on) sp1_fader_park_tone(g_faders);
			g_top_mode = SP1_TOP_STEADY;
			g_ack_active = false;
			sp1_ui_wake(now_ms);
		}
	}

	bool faders_on = g_ops && g_ops->get_faders_enabled && g_ops->get_faders_enabled();

	if (!g_btn.armed) {
		update_leds(k_uptime_get_32());
		return;
	}
	for (uint8_t i = 0U; i < 4U; i++) {
		float v = 0.0f;
		sp1_fader_evt_t e = sp1_fader_poll(&g_faders[i], g_raw_adc[2U + i],
						   sp1_fader_live(i, faders_on), &v);

		if (e == SP1_FADER_LOCKED) {
			++g_ui_act_seq;
			arm_toggle_ack(3U, false, now_ms);
			sp1_ui_wake(now_ms);
		}
		if (e != SP1_FADER_MOVED) continue;
		++g_ui_act_seq;
		if (g_ops && g_ops->on_fader_change) {
			g_ops->on_fader_change(i, v);
			g_fader_bar_idx = i;
			g_fader_bar_val = v;
			g_fader_bar_active = true;
			g_fader_bar_stamp_ms = now_ms;
			g_fader_bar_until_ms = now_ms + SP1_FADER_BAR_MS;
			sp1_ui_wake(now_ms);
		}
	}

	// callbacks can start an overlay after this poll's timestamp
	update_leds(k_uptime_get_32());
}

void sp1_ui_set_saver(bool on, uint32_t now_ms)
{
	(void)now_ms;
	if (on == g_saver.on && (!on || !g_saver.awake)) return;
	sp1_saver_set(&g_saver, on);
	g_bt_led.pulsing = false;
	g_fader_bar_active = false;
	g_vol_bar_active = false;
	g_ack_active = false;
	g_top_mode = SP1_TOP_STEADY;
	g_visual.seen = false;
	if (on) {
		led_pwm_off();
	} else {
		led_pwm_on();
	}
}

bool sp1_ui_get_saver(void) { return g_saver.on; }
uint32_t sp1_ui_activity(void) { return g_ui_act_seq; }

void sp1_ui_get_raw_adc(int16_t out[7])
{
	for (size_t i = 0; i < 7U; i++) {
		out[i] = g_raw_adc[i];
	}
}
