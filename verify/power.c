// the real led and fader poll and the real speaker codec driver on fake registers
#include <assert.h>
#include <errno.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define ARRAY_SIZE(a) (sizeof(a) / sizeof(*(a)))
#define __aligned(n)
#define FUNC_NORETURN _Noreturn
#define BIT(n) (1U << (n))

static uint32_t now;
static void tick(uint32_t us);
static uint32_t k_uptime_get_32(void) { return now; }
static int64_t k_uptime_get(void) { return (int64_t)now; }
static void k_busy_wait(uint32_t us) { tick(us); }
static void k_msleep(int32_t ms) { now += (uint32_t)ms; tick((uint32_t)ms * 1000U); }
#define nrfx_coredep_delay_us k_busy_wait

// only the pwm behaves like the chip, the rest is memory
enum { led_t1, led_t2, led_t3, led_t4, led_p1, led_p2, led_p3, led_p4, i2c0 };
#define DT_NODELABEL(x) x
#define DT_PATH(x) x
#define NRF_DT_GPIOS_TO_PSEL(node, prop) 0U
#define NRF_GPIO_PIN_MAP(port, pin) ((port) * 32U + (pin))
struct device { int unused; };
static const struct device board;
struct gpio_dt_spec { const struct device *port; uint8_t pin; };
#define GPIO_DT_SPEC_GET(node, prop) { &board, 0U }
enum { GPIO_INPUT, GPIO_OUTPUT_ACTIVE, GPIO_OUTPUT_INACTIVE, GPIO_DISCONNECTED };
static bool fn_down;
static int gpio_pin_configure_dt(const struct gpio_dt_spec *g, int flags) { (void)g; (void)flags; return 0; }
static int gpio_pin_set_dt(const struct gpio_dt_spec *g, int v) { (void)g; (void)v; return 0; }
static int gpio_pin_get_dt(const struct gpio_dt_spec *g) { (void)g; return fn_down; }
static int gpio_pin_get_raw(const struct device *p, uint8_t pin) { (void)p; (void)pin; return 0; }
#define SYS_INIT(fn, level, prio)

static struct { bool output, high; } pins[64];
static void nrf_gpio_pin_clear(uint32_t p) { pins[p].high = false; }
static void nrf_gpio_cfg_output(uint32_t p) { pins[p].output = true; }
static void nrf_gpio_cfg_default(uint32_t p) { pins[p].output = false; }
enum { NRF_GPIO_PIN_PULLUP, NRF_GPIO_PIN_SENSE_LOW };
static void nrf_gpio_cfg_sense_input(uint32_t p, int pull, int sense) { (void)p; (void)pull; (void)sense; }

typedef struct {
	volatile uint32_t INTEN, INTENSET, INTENCLR, TASKS_STOP, EVENTS_STOPPED, ENABLE;
	struct { volatile uint32_t OUT[4]; } PSEL;
} NRF_PWM_Type;
static NRF_PWM_Type pwm_regs[4];
#define NRF_PWM0 (&pwm_regs[0])
#define NRF_PWM1 (&pwm_regs[1])
#define NRF_PWM2 (&pwm_regs[2])
#define NRF_PWM3 (&pwm_regs[3])
#define PWM_PSEL_OUT_CONNECT_Disconnected 1U
#define PWM_PSEL_OUT_CONNECT_Pos 31U
#define STOPPED_INT BIT(1)

typedef struct {
	volatile uint32_t INTENCLR, ENABLE, RESOLUTION, OVERSAMPLE, SAMPLERATE, EVENTS_STARTED, EVENTS_END, EVENTS_DONE,
		EVENTS_RESULTDONE, EVENTS_STOPPED, TASKS_START, TASKS_STOP, TASKS_SAMPLE;
	struct { volatile uint32_t PSELP, PSELN, CONFIG; } CH[8];
	struct { volatile uint32_t PTR, MAXCNT, AMOUNT; } RESULT;
} saadc_t;
static saadc_t saadc;
#define NRF_SAADC (&saadc)
static struct { struct { volatile uint32_t EEP, TEP; } CH[20]; volatile uint32_t CHENSET; } ppi;
#define NRF_PPI (&ppi)
static struct { volatile uint32_t ICER[2], ICPR[2]; } nvic;
#define NVIC (&nvic)
static struct { volatile uint32_t USBREGSTATUS; } power;
#define NRF_POWER (&power)
static struct { volatile uint32_t ENABLE, PSEL, REFSEL, ANADETECT, EXTREFSEL, HYST, EVENTS_READY, EVENTS_UP, EVENTS_DOWN,
	EVENTS_CROSS, TASKS_START; } lpcomp;
#define NRF_LPCOMP (&lpcomp)
enum { SAADC_IRQn };
static void NVIC_DisableIRQ(int n) { (void)n; }
enum {
	SAADC_CH_PSELP_PSELP_NC, SAADC_CH_PSELP_PSELP_AnalogInput0, SAADC_CH_PSELP_PSELP_AnalogInput1, SAADC_CH_PSELP_PSELP_AnalogInput2,
	SAADC_CH_PSELP_PSELP_AnalogInput3, SAADC_CH_PSELP_PSELP_AnalogInput4, SAADC_CH_PSELP_PSELP_AnalogInput6,
	SAADC_CH_PSELP_PSELP_AnalogInput7, SAADC_CH_PSELN_PSELN_NC = 0, SAADC_RESOLUTION_VAL_12bit = 0,
	SAADC_OVERSAMPLE_OVERSAMPLE_Over4x = 0, SAADC_SAMPLERATE_MODE_Task = 0, SAADC_CH_CONFIG_RESP_Bypass = 0,
	SAADC_CH_CONFIG_RESP_Pos = 0, SAADC_CH_CONFIG_RESN_Bypass = 0, SAADC_CH_CONFIG_RESN_Pos = 0, SAADC_CH_CONFIG_GAIN_Gain1_4 = 0,
	SAADC_CH_CONFIG_GAIN_Gain1_6 = 0, SAADC_CH_CONFIG_GAIN_Pos = 0, SAADC_CH_CONFIG_REFSEL_VDD1_4 = 0,
	SAADC_CH_CONFIG_REFSEL_Internal = 0, SAADC_CH_CONFIG_REFSEL_Pos = 0, SAADC_CH_CONFIG_TACQ_20us = 0, SAADC_CH_CONFIG_TACQ_Pos = 0,
	SAADC_CH_CONFIG_MODE_SE = 0, SAADC_CH_CONFIG_MODE_Pos = 0, SAADC_CH_CONFIG_BURST_Enabled = 0, SAADC_CH_CONFIG_BURST_Pos = 0,
	POWER_USBREGSTATUS_VBUSDETECT_Msk = 1, LPCOMP_PSEL_PSEL_AnalogInput0 = 0, LPCOMP_REFSEL_REFSEL_Ref2_8Vdd = 0,
	LPCOMP_ANADETECT_ANADETECT_Up = 0, LPCOMP_HYST_HYST_Enabled = 0,
};

// what the stock pwm driver does with the block, a stop only counts once its interrupt came
struct pwm_dt_spec { uint8_t id; uint32_t period; };
#define PWM_DT_SPEC_GET(node) { node, 500000U }
static struct { uint32_t needed, stop_us; bool powered, stop_requested; } drv[2];
static uint32_t pulse[8];
static bool pwm_is_ready_dt(const struct pwm_dt_spec *s) { (void)s; return true; }

static void registers(unsigned i)
{
	NRF_PWM_Type *const r = &pwm_regs[i];

	r->INTEN = (r->INTEN & ~r->INTENCLR) | r->INTENSET;
	r->INTENCLR = r->INTENSET = 0U;
}

static void tick(uint32_t us)
{
	for (unsigned i = 0U; i < 2U; ++i) {
		registers(i);
		if (!drv[i].stop_us) continue;
		drv[i].stop_us -= us < drv[i].stop_us ? us : drv[i].stop_us;
		if (drv[i].stop_us) continue;
		pwm_regs[i].EVENTS_STOPPED = 1U;
		if (!(pwm_regs[i].INTEN & STOPPED_INT)) continue;
		pwm_regs[i].EVENTS_STOPPED = 0U;
		drv[i].powered = false;
	}
}

static int pwm_set_pulse_dt(const struct pwm_dt_spec *s, uint32_t ns)
{
	const unsigned i = s->id / 4U, c = s->id % 4U;

	// a write to a block that is off would light nothing and confuse the driver
	assert(!(pwm_regs[i].PSEL.OUT[c] >> 31));
	registers(i);
	pulse[s->id] = ns;
	drv[i].needed = ns && ns < s->period ? drv[i].needed | BIT(c) : drv[i].needed & ~BIT(c);
	if (!drv[i].needed) {
		if (drv[i].powered && !drv[i].stop_us) drv[i].stop_us = 500U;
		drv[i].stop_requested = true;
		return 0;
	}
	if (drv[i].stop_requested) {
		drv[i].stop_requested = false;
		tick(500U);
		// the real one spins here until the interrupt came
		assert(!drv[i].powered);
	}
	drv[i].powered = true;
	pwm_regs[i].ENABLE = 1U;
	pwm_regs[i].INTENSET = STOPPED_INT;
	registers(i);
	return 0;
}

#include "../fw/src/ui.c"

bool sp1_usb_cc_ready(void) { return false; }
int sp1_usb_cc_hold(uint8_t bits, bool down) { (void)bits; (void)down; return 0; }
void sp1_usb_cc_retry(void) {}
uint32_t sp1_usb_uac_vol_seq(void) { return 0U; }
int sp1_cybt_scrub(bool forward, bool begin) { (void)forward; (void)begin; return 0; }
int sp1_cybt_pair_first(void) { return 0; }
_Noreturn void sp1_safety_enter_dfu(void) { abort(); }
_Noreturn void sp1_safety_system_off(void) { abort(); }

static unsigned fader_moves, vol_steps, plays, spatial_toggles, loud_toggles, profile_cycles, fader_toggles, surround_toggles;
static cybt_state_t fake_bt = CYBT_STATE_IDLE;
static bool yes(void) { return true; }
static cybt_state_t get_bt(void) { return fake_bt; }
static void on_fader(uint8_t i, float v) { (void)i; (void)v; ++fader_moves; }
static void on_step(float db) { (void)db; ++vol_steps; }
static void on_play(void) { ++plays; }
static void on_spatial(void) { ++spatial_toggles; }
static void on_loud(void) { ++loud_toggles; }
static void on_profile(void) { ++profile_cycles; }
static void on_faders(void) { ++fader_toggles; }
static void on_surround(void) { ++surround_toggles; sp1_ui_show_top_select(2U, now); }
static void on_saver(void) { sp1_ui_set_saver(!sp1_ui_get_saver(), now); }
// a half lit led needs the first block too, without one it stands still
static uint8_t half;
static uint8_t spatial(void) { return half; }
static float vol(void) { return -20.0f; }
static uint32_t bands(void) { return 0x80A0C0E0U; }
static const sp1_ui_ops_t ops = {
	.bt_state = get_bt, .on_fader_change = on_fader, .on_vol_step = on_step, .on_media_play = on_play,
	.on_toggle_spatial = on_spatial, .on_toggle_loudness = on_loud, .on_cycle_profile = on_profile,
	.on_toggle_faders = on_faders, .on_toggle_surround = on_surround, .on_saver = on_saver,
	.get_vol_db = vol, .get_spatial_level = spatial, .audio_live = yes,
	.get_loudness_on = yes, .get_faders_enabled = yes, .get_visualizer = yes, .take_visual = bands,
};

static int16_t adc[7] = { 0, 0, 2000, 2000, 2000, 2000, 2400 };

static void ui_runs(unsigned n)
{
	while (n--) {
		memcpy(g_adc_dma, adc, sizeof(adc));
		saadc.EVENTS_END = saadc.EVENTS_STOPPED = 1U;
		saadc.RESULT.AMOUNT = 7U;
		// the fake cannot end a scan later, the stop is there at once
		sp1_ui_poll(now);
		k_msleep(sp1_ui_get_saver() ? 20 : 5);
	}
}

static unsigned lit(unsigned from)
{
	unsigned n = 0U;

	for (unsigned i = from; i < from + 4U; ++i) n += pulse[i] != 0U;
	return n;
}

static void tap_fn(unsigned polls)
{
	fn_down = true;
	ui_runs(polls);
	fn_down = false;
	ui_runs(1U);
}

static void assert_pwm_dark(const uint32_t psel[2][4])
{
	assert(g_pwm_off && !lit(0U) && !lit(4U));
	for (unsigned i = 0U; i < 2U; ++i) {
		registers(i);
		assert(!pwm_regs[i].ENABLE && !pwm_regs[i].INTEN && !drv[i].powered);
		for (unsigned c = 0U; c < 4U; ++c) {
			assert(pwm_regs[i].PSEL.OUT[c] >> 31);
			assert(pins[psel[i][c]].output && !pins[psel[i][c]].high);
		}
	}
}

static void test_saver(void)
{
	static const uint32_t psel[2][4] = { { 29, 26, 47, 46 }, { 45, 0, 44, 1 } };

	for (unsigned i = 0U; i < 2U; ++i)
		for (unsigned c = 0U; c < 4U; ++c) pwm_regs[i].PSEL.OUT[c] = psel[i][c];
	assert(sp1_ui_init(&ops) == 0 && !sp1_ui_get_saver());
	ui_runs(200U);
	assert(lit(0U) == 3U && lit(4U) && !fader_moves);
	// the strongest band is at the bottom
	assert(pulse[7] >= pulse[6] && pulse[6] >= pulse[5] && pulse[5] >= pulse[4] && pulse[7]);

	for (unsigned round = 0U; round < 10U; ++round) {
		half = round % 3U == 0U;
		fake_bt = CYBT_STATE_IDLE;
		ui_runs(2U);
		// fn solo tap toggles light saver on: immediate dark, zero p1..p4 flash
		tap_fn(20U + round);
		assert(sp1_ui_get_saver());
		assert_pwm_dark(psel);
		ui_runs(10U);
		assert_pwm_dark(psel);

		// bt link connects while dark: stays dark, tracked silently so no later connect flash
		fake_bt = CYBT_STATE_STREAMING;
		ui_runs(20U);
		assert_pwm_dark(psel);

		// media play key works without waking leds
		const unsigned was_plays = plays;
		const uint32_t act0 = sp1_ui_activity();

		adc[0] = 2048;
		ui_runs(4U);
		adc[0] = 0;
		ui_runs(4U);
		assert(plays == was_plays + 1U && sp1_ui_activity() > act0);
		assert_pwm_dark(psel);

		// t1..t4 tap wakes top leds with p1..p4 dark (visualizer suppressed), then returns dark
		const int16_t face[] = { 241, 455, 819, 1365 };
		const unsigned idx = round % 4U;
		const unsigned sp0 = spatial_toggles, ld0 = loud_toggles, pr0 = profile_cycles, fd0 = fader_toggles;

		adc[0] = face[idx];
		ui_runs(3U);
		adc[0] = 0;
		ui_runs(3U);
		assert((idx == 0U && spatial_toggles == sp0 + 1U) || (idx == 1U && loud_toggles == ld0 + 1U) ||
		       (idx == 2U && profile_cycles == pr0 + 1U) || (idx == 3U && fader_toggles == fd0 + 1U));
		assert(!g_pwm_off && lit(0U) && !lit(4U));
		ui_runs(100U);
		assert_pwm_dark(psel);

		// volume key wakes top + side bar, then returns dark
		const unsigned steps = vol_steps;

		adc[1] = 1930;
		ui_runs(3U);
		assert(vol_steps == steps + 1U && !g_pwm_off && lit(0U) && lit(4U));
		adc[1] = 0;
		ui_runs(100U);
		assert_pwm_dark(psel);

		// fader move changes setting, wakes side bar, then returns dark
		const unsigned moves = fader_moves;

		adc[2] = (round & 1U) ? 2000 : 3500;
		ui_runs(10U);
		assert(fader_moves > moves && !g_pwm_off && lit(0U) && lit(4U));
		ui_runs(100U);
		assert_pwm_dark(psel);

		// fn+t1 chord wakes top select overlay with p1..p4 dark, then returns dark
		const unsigned sur0 = surround_toggles;

		fn_down = true;
		adc[0] = 241;
		ui_runs(3U);
		fn_down = false;
		adc[0] = 0;
		ui_runs(3U);
		assert(surround_toggles == sur0 + 1U && !g_pwm_off && pulse[1] && !lit(4U));
		ui_runs(100U);
		assert_pwm_dark(psel);

		// cli wake call wakes top leds with p1..p4 dark, then returns dark
		sp1_ui_wake(now);
		ui_runs(2U);
		assert(!g_pwm_off && lit(0U) && !lit(4U));
		ui_runs(100U);
		assert_pwm_dark(psel);

		// led writes while dark are ignored
		sp1_led_set(0U, 100U);
		sp1_leds_clear();
		assert(!lit(0U) && !lit(4U));

		// toggle saver off: zero p1..p4 flash burst, steady top leds resume immediately
		if (round & 1U) {
			sp1_ui_set_saver(false, now);
			ui_runs(1U);
		} else {
			tap_fn(3U);
		}
		assert(!sp1_ui_get_saver() && !g_pwm_off && lit(0U) == 3U + half && !lit(4U));
		for (unsigned i = 0U; i < 2U; ++i)
			for (unsigned c = 0U; c < 4U; ++c) assert(pwm_regs[i].PSEL.OUT[c] == psel[i][c]);
		ui_runs(120U);
		for (unsigned i = half ? 0U : 1U; i < 2U; ++i) assert(pwm_regs[i].ENABLE && (pwm_regs[i].INTEN & STOPPED_INT) && drv[i].powered);
		assert(lit(0U) == 3U + half && lit(4U));
	}
	// rapid on -> wake -> explicit on goes dark immediately; rapid on -> off resumes cleanly with zero side flash
	sp1_ui_set_saver(true, now);
	assert_pwm_dark(psel);
	sp1_ui_wake(now);
	ui_runs(2U);
	assert(!g_pwm_off && lit(0U) && !lit(4U));
	sp1_ui_set_saver(true, now);
	assert_pwm_dark(psel);
	sp1_ui_set_saver(false, now);
	ui_runs(1U);
	assert(!g_pwm_off && lit(0U) == 3U + half && !lit(4U));
	ui_runs(120U);
	assert(!g_pwm_off && lit(0U) == 3U + half && lit(4U));
	// function held is fast forward and leaves the leds alone
	tap_fn(200U);
	assert(!sp1_ui_get_saver());
}

// the speaker codec, everything it is sent
struct k_mutex { int unused; };
#define K_MUTEX_DEFINE(name) struct k_mutex name
#define K_FOREVER 0
static int k_mutex_lock(struct k_mutex *m, int t) { (void)m; (void)t; return 0; }
static int k_mutex_unlock(struct k_mutex *m) { (void)m; return 0; }
#define DEVICE_DT_GET(node) (&board)
static bool device_is_ready(const struct device *d) { (void)d; return true; }
void sp1_safety_wdt_feed_all(void) {}
static uint8_t reg[256][128], page;
static uint8_t cs42_reg[256][256], cs42_page;
static unsigned writes, fail_at;
static uint32_t pll_at, cs42_pdn_at;
static int i2c_write(const struct device *d, const uint8_t *p, size_t n, uint8_t addr)
{
	(void)d;
	++writes;
	if (fail_at && !--fail_at) return -EIO;
	if (addr == 0x48U) {
		if (!p[0]) {
			cs42_page = p[1];
			return 0;
		}
		for (size_t i = 1U; i < n; ++i) {
			uint8_t r = (uint8_t)(p[0] + i - 1U);
			uint8_t prev = cs42_reg[cs42_page][r];
			cs42_reg[cs42_page][r] = p[i];
			if (cs42_page == 0x11U && r == 0x01U && (prev & 0x08U) && !(p[i] & 0x08U)) cs42_pdn_at = now;
			// hp must never be unmuted while powered down or before settle time
			if (cs42_page == 0x20U && r == 0x01U && (p[i] & 0x0CU) != 0x0CU) {
				assert(!(cs42_reg[0x11U][0x01U] & 0x08U));
				assert(now - cs42_pdn_at >= 25U);
			}
		}
		return 0;
	}
	assert(addr == 0x18U);
	if (!p[0]) {
		page = p[1];
		return 0;
	}
	if (page == 0U && p[0] == 5U && (p[1] & 0x80U) && !(reg[0][5] & 0x80U)) pll_at = now;
	if (page == 0U && p[0] == 1U) memset(reg, 0, sizeof(reg));
	for (size_t i = 1U; i < n; ++i) reg[page][p[0] + i - 1U] = p[i];
	// the dac and the amplifier only ever run on a pll that had its time to lock
	if ((reg[0][63] & 0x80U) || reg[1][45]) assert((reg[0][5] & 0x80U) && now - pll_at >= 15U);
	return 0;
}

static int i2c_write_read(const struct device *d, uint8_t addr, const void *wb, size_t wn, void *rb, size_t rn)
{
	(void)d;
	assert(addr == 0x48U && wn == 1U && rn == 1U);
	uint8_t r = *(const uint8_t *)wb;
	uint8_t *out = (uint8_t *)rb;
	if (cs42_page == 0x11U && r == 0x09U) {
		*out = 0x02U;
		return 0;
	}
	*out = cs42_reg[cs42_page][r];
	return 0;
}

#include "../fw/drivers/tas2505.c"
#define i2c cs42_i2c
#define g_online cs42_online
#include "../fw/drivers/cs42l42.c"
#undef i2c
#undef g_online
#include "route.h"

static void test_speaker_pll(void)
{
	assert(sp1_tas2505_set_pll_pdn(true) == -ENODEV);
	assert(sp1_tas2505_init() == 0 && reg[0][5] == 0x94U);
	assert(sp1_tas2505_set_pll_pdn(true) == 0 && reg[0][5] == 0x14U);
	// every volume step asks again, that costs nothing on the bus
	writes = 0U;
	assert(sp1_tas2505_set_pll_pdn(true) == 0 && !writes);
	// the volume still arrives without it
	assert(sp1_tas2505_set_volume_db(-12.0f) == 0 && reg[0][65] == (uint8_t)-24);

	const uint32_t from = now;

	assert(sp1_tas2505_set_pll_pdn(false) == 0 && reg[0][5] == 0x94U && now - from >= 15U);
	assert(sp1_tas2505_set_mute(false) == 0 && reg[1][45] == 2U && reg[0][63] == 0xB0U);
	assert(sp1_tas2505_set_pll_pdn(true) == -EBUSY && reg[0][5] == 0x94U);
	assert(sp1_tas2505_set_mute(true) == 0 && sp1_tas2505_set_pll_pdn(true) == 0 && reg[0][5] == 0x14U);
	// a caller that forgets it gets it back with the sound
	assert(sp1_tas2505_set_mute(false) == 0 && reg[0][5] == 0x94U && reg[1][45] == 2U);

	// a mute that failed leaves it running, one lost write is made up for by the next call
	fail_at = 1U;
	assert(sp1_tas2505_set_mute(true) && sp1_tas2505_set_pll_pdn(true) == -EBUSY && reg[0][5] == 0x94U);
	assert(sp1_tas2505_set_mute(true) == 0);
	fail_at = 1U;
	assert(sp1_tas2505_set_pll_pdn(true) && sp1_tas2505_set_pll_pdn(true) == 0 && reg[0][5] == 0x14U);
	fail_at = 1U;
	assert(sp1_tas2505_set_mute(false) && !reg[1][45]);
	assert(sp1_tas2505_set_mute(false) == 0 && reg[1][45] == 2U);
	// a reset of the codec starts over
	assert(sp1_tas2505_init() == 0 && reg[0][5] == 0x94U && sp1_tas2505_set_pll_pdn(true) == 0);
}

static void test_cs42l42_hp_pdn(void)
{
	assert(sp1_cs42l42_set_hp_pdn(true) == -ENODEV);
	assert(sp1_cs42l42_init() == 0);
	assert(cs42_reg[0x11U][0x01U] == 0x96U);
	assert(cs42_reg[0x1FU][0x06U] == 0x02U);
	assert(cs42_reg[0x15U][0x01U] == 0x01U);
	assert(cs42_reg[0x21U][0x01U] == 0x07U);

	// save clock, asp, osc and 0x1f06 registers to verify they remain untouched
	const uint8_t saved_1501 = cs42_reg[0x15U][0x01U];
	const uint8_t saved_1f06 = cs42_reg[0x1FU][0x06U];
	uint8_t saved_asp[8];

	memcpy(saved_asp, &cs42_reg[0x12U][0x01U], sizeof(saved_asp));

	// muted after init, so hp power-down succeeds and sets hp_pdn + mixer_pdn only
	assert(sp1_cs42l42_set_hp_pdn(true) == 0);
	assert(cs42_reg[0x11U][0x01U] == 0xBEU);
	assert((cs42_reg[0x11U][0x01U] & 0x01U) == 0U); // pdn_all bit 0 untouched
	assert((cs42_reg[0x11U][0x01U] & 0x40U) == 0U); // asp_dai_pdn bit 6 untouched

	// repeated calls are cached and cost zero i2c traffic
	writes = 0U;
	assert(sp1_cs42l42_set_hp_pdn(true) == 0 && writes == 0U);

	// wake restores 0x96 with 25 ms settle delay before unmute
	const uint32_t from = now;

	assert(sp1_cs42l42_set_hp_pdn(false) == 0);
	assert(cs42_reg[0x11U][0x01U] == 0x96U && now - from >= 25U);

	// unmuting while active succeeds; power-down while unmuted is refused
	assert(sp1_cs42l42_set_hp_mute(false) == 0 && cs42_reg[0x20U][0x01U] == 0x01U);
	assert(sp1_cs42l42_set_hp_pdn(true) == -EBUSY && cs42_reg[0x11U][0x01U] == 0x96U);

	// mute then power down, then unmute auto-wakes with 25 ms settle first
	assert(sp1_cs42l42_set_hp_mute(true) == 0 && sp1_cs42l42_set_hp_pdn(true) == 0);
	assert(cs42_reg[0x11U][0x01U] == 0xBEU);
	const uint32_t wake_from = now;

	assert(sp1_cs42l42_set_hp_mute(false) == 0);
	assert(cs42_reg[0x11U][0x01U] == 0x96U && now - wake_from >= 25U);

	// i2c error on power-down leaves cache unknown so the next call retries
	assert(sp1_cs42l42_set_hp_mute(true) == 0);
	fail_at = 1U;
	assert(sp1_cs42l42_set_hp_pdn(true) != 0);
	assert(sp1_cs42l42_set_hp_pdn(true) == 0 && cs42_reg[0x11U][0x01U] == 0xBEU);

	// class-h adaptive vs fixed verification
	assert(sp1_cs42l42_set_class_h(true) == 0 && cs42_reg[0x21U][0x01U] == 0x07U);
	assert(sp1_cs42l42_set_class_h(false) == 0 && cs42_reg[0x21U][0x01U] == 0x01U);
	assert(sp1_cs42l42_set_class_h(true) == 0 && cs42_reg[0x21U][0x01U] == 0x07U);

	// master clocks, asp and 0x1f06 untouched throughout
	assert(cs42_reg[0x15U][0x01U] == saved_1501);
	assert(cs42_reg[0x1FU][0x06U] == saved_1f06);
	assert(memcmp(&cs42_reg[0x12U][0x01U], saved_asp, sizeof(saved_asp)) == 0);
}

static void test_idle_auto_off(void)
{
	sp1_idle_off_t s = { 0 };
	uint32_t t = 1000U;

	// plugged in never arms or fires, even after 40 minutes
	assert(!sp1_idle_off_due(&s, t, true, false, false, false));
	t += 2400000U;
	assert(!sp1_idle_off_due(&s, t, true, false, false, false));
	assert(!s.armed);

	// unplugging arms timer; 1,199,999 ms is false, 1,200,000 ms is true
	assert(!sp1_idle_off_due(&s, t, false, false, false, false));
	assert(s.armed);
	assert(!sp1_idle_off_due(&s, t + 1199999U, false, false, false, false));
	assert(sp1_idle_off_due(&s, t + 1200000U, false, false, false, false));

	// usb stream resets timer
	t += 2000000U;
	s = (sp1_idle_off_t){ 0 };
	assert(!sp1_idle_off_due(&s, t, false, false, false, false));
	assert(!sp1_idle_off_due(&s, t + 1100000U, false, true, false, false));
	assert(!s.armed);
	assert(!sp1_idle_off_due(&s, t + 1100005U, false, false, false, false));
	assert(!sp1_idle_off_due(&s, t + 1100005U + 1199999U, false, false, false, false));
	assert(sp1_idle_off_due(&s, t + 1100005U + 1200000U, false, false, false, false));

	// phone stream resets timer
	t += 5000000U;
	s = (sp1_idle_off_t){ 0 };
	assert(!sp1_idle_off_due(&s, t, false, false, false, false));
	assert(!sp1_idle_off_due(&s, t + 1000000U, false, false, true, false));
	assert(!s.armed);
	assert(!sp1_idle_off_due(&s, t + 1000010U, false, false, false, false));
	assert(!sp1_idle_off_due(&s, t + 1000010U + 1199999U, false, false, false, false));
	assert(sp1_idle_off_due(&s, t + 1000010U + 1200000U, false, false, false, false));

	// button press, fader move or cli activity resets timer
	t += 5000000U;
	s = (sp1_idle_off_t){ 0 };
	assert(!sp1_idle_off_due(&s, t, false, false, false, false));
	assert(!sp1_idle_off_due(&s, t + 1199999U, false, false, false, true));
	assert(!s.armed);
	assert(!sp1_idle_off_due(&s, t + 1200000U, false, false, false, false));
	assert(!sp1_idle_off_due(&s, t + 1200000U + 1199999U, false, false, false, false));
	assert(sp1_idle_off_due(&s, t + 1200000U + 1200000U, false, false, false, false));

	// plugging back in resets timer
	t += 5000000U;
	s = (sp1_idle_off_t){ 0 };
	assert(!sp1_idle_off_due(&s, t, false, false, false, false));
	assert(!sp1_idle_off_due(&s, t + 1199999U, true, false, false, false));
	assert(!sp1_idle_off_due(&s, t + 1200000U, false, false, false, false));
	assert(!sp1_idle_off_due(&s, t + 1200000U + 1199999U, false, false, false, false));
	assert(sp1_idle_off_due(&s, t + 1200000U + 1200000U, false, false, false, false));

	// uint32 uptime wrap-around safety
	s = (sp1_idle_off_t){ 0 };
	t = 0xFFF00000U;
	assert(!sp1_idle_off_due(&s, t, false, false, false, false));
	assert(!sp1_idle_off_due(&s, t + 1199999U, false, false, false, false));
	assert(sp1_idle_off_due(&s, t + 1200000U, false, false, false, false));
}

int main(void)
{
	test_saver();
	test_speaker_pll();
	test_cs42l42_hp_pdn();
	test_idle_auto_off();
	puts("LIGHT SAVER, CODEC POWER AND IDLE AUTO-OFF TESTS: PASS");
	return 0;
}
