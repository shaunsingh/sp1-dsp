// the real main loop and audio thread on a fake board, each case is one power-up in its own process
#include <assert.h>
#include <errno.h>
#include <math.h>
#include <pthread.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/wait.h>
#include <unistd.h>

#define CONFIG_SP1_BT_SINK 1
#define IS_ENABLED(x) (x)
#define ARG_UNUSED(x) ((void)(x))
#define FUNC_NORETURN _Noreturn

#include "audio.h"
#include "btdecode.h"
#include "btn.h"
#include "cli.h"
#include "consumer.h"
#include "cs42l42.h"
#include "cybt.h"
#include "dyson.h"
#include "hcd.h"
#include "nvs.h"
#include "peq.h"
#include "tas2505.h"
#include "ui.h"
#include "usb.h"

// one task runs at a time and hands back after its turns, so every run is the same
enum { SCRIPT, FIRMWARE, AUDIO };
static pthread_mutex_t baton = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t moved = PTHREAD_COND_INITIALIZER;
static int holder = SCRIPT;
static unsigned turns;
static _Thread_local int me = SCRIPT;
static uint32_t now_ms = 1000U;

static void wait_turn(void)
{
	pthread_mutex_lock(&baton);
	while (holder != me) pthread_cond_wait(&moved, &baton);
	pthread_mutex_unlock(&baton);
}

static void hand_to(int task)
{
	pthread_mutex_lock(&baton);
	holder = task;
	pthread_cond_broadcast(&moved);
	pthread_mutex_unlock(&baton);
}

static void turn_over(void)
{
	if (--turns) return;
	hand_to(SCRIPT);
	wait_turn();
}

static void run(int task, unsigned n)
{
	turns = n;
	hand_to(task);
	wait_turn();
}

// kernel
typedef long atomic_t, atomic_val_t;
struct k_spinlock { int unused; };
struct k_mutex { int unused; };
struct k_mem_slab { int unused; };
struct k_thread { pthread_t id; };
struct device { int unused; };
typedef int k_spinlock_key_t;
struct i2s_config {
	unsigned word_size, channels, format, options, frame_clk_freq;
	struct k_mem_slab *mem_slab;
	size_t block_size;
	int timeout;
};
enum { I2S_DIR_TX, I2S_TRIGGER_START, I2S_TRIGGER_DROP };

#define I2S_FMT_DATA_FORMAT_I2S 0
#define I2S_OPT_FRAME_CLK_TARGET 0
#define I2S_OPT_BIT_CLK_TARGET 0
#define DT_NODELABEL(x) 0
#define DEVICE_DT_GET(x) (&i2s_dev)
#define K_PRIO_PREEMPT(x) (x)
#define K_MSEC(x) (x)
#define K_FOREVER (-1)
#define K_NO_WAIT 0
#define K_MEM_SLAB_DEFINE_STATIC(name, size, count, align) static struct k_mem_slab name
#define K_THREAD_STACK_DEFINE(name, size) static char name[size]
#define K_THREAD_STACK_SIZEOF(name) sizeof(name)
#define K_MUTEX_DEFINE(name) struct k_mutex name
#define __DMB() ((void)0)

static const struct device i2s_dev;
static int32_t block[2U * SP1_BLOCK_FRAMES], pcm[2U * SP1_BLOCK_FRAMES];

static atomic_val_t atomic_get(const atomic_t *a) { return *a; }
static atomic_val_t atomic_set(atomic_t *a, atomic_val_t v)
{
	const atomic_val_t was = *a;

	*a = v;
	return was;
}
static atomic_val_t atomic_or(atomic_t *a, atomic_val_t v) { return atomic_set(a, *a | v); }
static atomic_val_t atomic_inc(atomic_t *a) { return atomic_set(a, *a + 1); }
static bool atomic_cas(atomic_t *a, atomic_val_t was, atomic_val_t v)
{
	if (*a != was) return false;
	*a = v;
	return true;
}
static k_spinlock_key_t k_spin_lock(struct k_spinlock *l) { (void)l; return 0; }
static void k_spin_unlock(struct k_spinlock *l, k_spinlock_key_t key) { (void)l; (void)key; }
static int k_mutex_lock(struct k_mutex *m, int wait) { (void)m; (void)wait; return 0; }
static void k_mutex_unlock(struct k_mutex *m) { (void)m; }
static unsigned irq_lock(void) { return 0U; }
static void irq_unlock(unsigned key) { (void)key; }
static uint32_t k_uptime_get_32(void) { return now_ms; }
static void k_msleep(int ms)
{
	if (me != FIRMWARE) return;
	now_ms += (uint32_t)ms;
	turn_over();
}
static int k_mem_slab_alloc(struct k_mem_slab *s, void **out, int wait)
{
	(void)s; (void)wait;
	*out = block;
	return 0;
}
static void k_mem_slab_free(struct k_mem_slab *s, void *p) { (void)s; (void)p; }
static unsigned k_mem_slab_num_used_get(struct k_mem_slab *s) { (void)s; return 0U; }

static void (*audio_entry)(void *a, void *b, void *c);
static void *audio_task(void *arg)
{
	(void)arg;
	me = AUDIO;
	wait_turn();
	audio_entry(NULL, NULL, NULL);
	return NULL;
}
static void k_thread_create(struct k_thread *t, char *stack, size_t size, void (*entry)(void *, void *, void *),
			    void *a, void *b, void *c, int prio, int opts, int delay)
{
	(void)stack; (void)size; (void)a; (void)b; (void)c; (void)prio; (void)opts; (void)delay;
	audio_entry = entry;
	assert(!pthread_create(&t->id, NULL, audio_task, NULL));
}
static void k_thread_name_set(struct k_thread *t, const char *name) { (void)t; (void)name; }
static void k_thread_abort(struct k_thread *t) { (void)t; }
static int k_thread_stack_space_get(const struct k_thread *t, size_t *n) { (void)t; *n = 0U; return 0; }
static bool device_is_ready(const struct device *d) { return d == &i2s_dev; }
static int i2s_configure(const struct device *d, int dir, const struct i2s_config *c)
{
	(void)d; (void)dir;
	return c->word_size == 24U && c->block_size == sizeof(block) ? 0 : -EINVAL;
}
static int i2s_trigger(const struct device *d, int dir, int what) { (void)d; (void)dir; (void)what; return 0; }

// nrf
#define TIMER_BITMODE_BITMODE_32Bit 0
#define RNG_CONFIG_DERCEN_Msk 1
static struct { uint32_t TASKS_CAPTURE[4], CC[4], BITMODE, PRESCALER, TASKS_START; } timer2;
static struct { struct { uint32_t EEP, TEP; } CH[2]; uint32_t CHENSET; } ppi;
static struct { uint32_t CONFIG, EVENTS_VALRDY, TASKS_START, TASKS_STOP, VALUE; } rng;
static struct { uint32_t EVENTS_SOF; } usbd;
static struct { uint32_t EVENTS_TXPTRUPD; } i2s;
#define NRF_TIMER2 (&timer2)
#define NRF_PPI (&ppi)
#define NRF_RNG (&rng)
#define NRF_USBD (&usbd)
#define NRF_I2S (&i2s)

static void set_clock(double seconds)
{
	const uint32_t ticks = (uint32_t)(uint64_t)llround(seconds * 16e6);

	for (unsigned i = 0; i < 4U; ++i) timer2.CC[i] = ticks;
}

// a tone on the left only, whatever reaches the right was put there by the spatial engine
static bool phone_sounds, computer_sounds;
static double phone_at, computer_at, blocks_out;

static size_t pull_tone(float *lr, size_t n)
{
	if (!phone_sounds) return 0U;
	for (size_t i = 0; i < n; ++i, ++phone_at) {
		lr[2U * i] = 0.1f * (float)sin(2.0 * 3.14159265358979 * 1500.0 * phone_at / 48000.0);
		lr[2U * i + 1U] = 0.0f;
	}
	return n;
}

static void send_usb(void)
{
	while (computer_sounds && computer_at + 48.0 <= blocks_out * SP1_BLOCK_FRAMES) {
		uint8_t data[48U * 18U] = {0};
		const unsigned channels = sp1_audio_channels();
		const unsigned bytes = channels == 8U ? 2U : 3U, stride = channels * bytes;

		for (unsigned i = 0; i < 48U; ++i) {
			const double x = 0.1 * sin(2.0 * 3.14159265358979 * 1000.0 * (computer_at + i) / 48000.0);
			const int32_t v = (int32_t)(x * (bytes == 2U ? 32767.0 : 8388607.0));

			for (unsigned b = 0; b < bytes; ++b) data[i * stride + b] = (uint8_t)((uint32_t)v >> (8U * b));
		}
		set_clock(computer_at / 48000.0);
		assert(sp1_audio_usb_rx(data, 48U * stride) == SP1_RX_ACCEPTED);
		computer_at += 48.0;
	}
	set_clock(blocks_out * SP1_BLOCK_FRAMES / 48000.0);
}

static int i2s_write(const struct device *d, void *data, size_t n)
{
	(void)d;
	assert(n == sizeof(pcm));
	memcpy(pcm, data, n);
	++blocks_out;
	turn_over();
	return 0;
}

#define sp1_btdecode_pull(lr, n) pull_tone(lr, n)
void sp1_btdecode_select(bool on) { (void)on; }
void sp1_btdecode_leave(void) {}

// the part of the image that already runs from ram is not mapped here
static int code_differs(const void *a, const void *b, size_t n)
{
	return (uintptr_t)a == 0x00800000U ? 1 : memcmp(a, b, n);
}
#pragma clang diagnostic push
#pragma clang diagnostic ignored "-Wpointer-to-int-cast"
#pragma clang diagnostic ignored "-Wfloat-conversion"
#define memcmp code_differs
#include "../fw/src/audio.c"
#undef memcmp
#pragma clang diagnostic pop

// board
static const sp1_ui_ops_t *ui;
static const sp1_cli_ops_t *cli;
static sp1_prefs_t stored;
static bool bonded, jack, spk_on, hp_on, codec_off, pref_change;
static float loudest = -100.0f; // level while a wired output was open
static cybt_ctx_t radio;
static sp1_cybt_event_t event;
static uint32_t phone_link;
static int phone_error;
static unsigned phone_told;
static uint8_t phone_pct = 255U, headset_pct = 255U;
static wp_proto_state_t walkplay;

static void output_opens(void)
{
	if (ui) loudest = fmaxf(loudest, ui->get_vol_db());
}

// the clock of the speaker codec, no sound may come out without it
static bool pll_off;
static unsigned pll_errors;
int sp1_tas2505_init(void) { pll_off = false; return 0; }
int sp1_tas2505_set_pll_pdn(bool pdn)
{
	if (pdn && spk_on) return -EBUSY;
	if (!pdn && pll_errors) {
		--pll_errors;
		return -EIO;
	}
	pll_off = pdn;
	return 0;
}
static float spk_db;
int sp1_tas2505_set_volume_db(float db) { spk_db = db; return db <= 0.0f ? 0 : -EINVAL; }
int sp1_tas2505_set_mute(bool mute)
{
	assert(mute || !pll_off);
	spk_on = !mute;
	if (spk_on) output_opens();
	return 0;
}
static bool class_h, class_h_error, hp_pdn;
int sp1_cs42l42_init(void) { class_h = true; hp_pdn = false; return 0; }
bool sp1_cs42l42_is_online(void) { return !codec_off; }
int sp1_cs42l42_poll_plug_inserted(bool *in) { *in = jack; return 0; }
int sp1_cs42l42_set_mixer_vol(uint8_t l, uint8_t r) { return l == r ? 0 : -EINVAL; }
int sp1_cs42l42_set_full_scale_minus6(bool on) { (void)on; return 0; }
int sp1_cs42l42_set_class_h(bool on)
{
	assert(!hp_on || class_h == on || pref_change);
	if (class_h_error) return -EIO;
	class_h = on;
	return 0;
}
int sp1_cs42l42_set_hp_pdn(bool pdn)
{
	if (pdn) assert(!hp_on);
	hp_pdn = pdn;
	return 0;
}
int sp1_cs42l42_soft_ramp_mute(void) { return 0; }
int sp1_cs42l42_set_hp_mute(bool mute)
{
	assert(mute || !hp_pdn);
	hp_on = !mute;
	if (hp_on) output_opens();
	return 0;
}

int sp1_nvs_init(void) { return 0; }
int sp1_nvs_load_prefs(sp1_prefs_t *out) { *out = stored; return 0; }
// every record a power loss could leave behind, one that lost the headset must not hold its level
static float record_cap = 0.0f;
static unsigned saves, save_errors;
static int save(const sp1_prefs_t *p)
{
	++saves;
	assert(p->output_mode == SP1_OUT_BT_TX || p->vol_q8 <= record_cap * 256.0f);
	if (save_errors) {
		--save_errors;
		return -EIO;
	}
	stored = *p;
	return 0;
}
int sp1_nvs_save_prefs(const sp1_prefs_t *p) { return save(p); }
static bool stored_eq_lock;
int sp1_nvs_save_eq_lock(bool on) { stored_eq_lock = on; return 0; }
bool sp1_nvs_load_eq_lock(void) { return stored_eq_lock; }
int sp1_nvs_load_slot(uint8_t i, sp1_peq_profile_t *out) { (void)i; memset(out, 0, sizeof(*out)); return -ENOENT; }
int sp1_nvs_save_slot(uint8_t i, const sp1_peq_profile_t *p) { (void)i; (void)p; return 0; }
int sp1_nvs_load_bt_bond(cybt_bond_t *out) { (void)out; return -ENOENT; }
int sp1_nvs_save_bt_bond(const cybt_bond_t *b) { (void)b; return 0; }
int sp1_nvs_save_peer(uint8_t slot, const uint8_t rec[CYBT_PEER_LEN]) { (void)slot; (void)rec; return 0; }
int sp1_nvs_load_peer(uint8_t slot, uint8_t rec[CYBT_PEER_LEN])
{
	if (slot != CYBT_PEER_HEADSET || !bonded) return -ENOENT;
	memset(rec, 0, CYBT_PEER_LEN);
	memset(rec + 1, 0x11, 6);
	return 0;
}

// the headset end of the driver: what sits in its ring is handed over by the poll of the main loop
static void (*on_turn)(uint8_t pct, bool command);
static void (*on_taken)(uint8_t pct);
static struct { enum { TURN, COMMAND, TOOK, FAILED, LINK, CHANNEL } what; uint8_t pct; } ring[4];
static unsigned rings, headset_sends, keys;
static bool unanswered, in_flight, refused, vol_dirty, cc_ready, no_channel;
static uint32_t sent_at;
static uint8_t highest; // of all levels sent
static uint32_t epoch;
static unsigned phone_drops;
static unsigned full; // tries the driver still turns down

int sp1_cybt_init(void) { radio.v2 = true; return 0; }
void sp1_cybt_set_tg_cbs(void (*media)(uint16_t), void (*vol)(uint8_t), void (*phone)(uint8_t, uint8_t),
			 void (*dial)(uint8_t, bool), void (*taken)(uint8_t))
{
	(void)media; (void)vol; (void)phone;
	on_turn = dial;
	on_taken = taken;
}
void sp1_cybt_load_bond(const cybt_bond_t *b) { (void)b; }
bool sp1_cybt_load_peer(uint8_t slot, const uint8_t rec[CYBT_PEER_LEN]) { return cybt_peer_load(&radio, slot, rec); }
const cybt_ctx_t *sp1_cybt_ctx(void) { return &radio; }
bool sp1_cybt_loading(void) { return false; }
sp1_cybt_image_t sp1_cybt_image(void) { return SP1_CYBT_IMAGE_READY; }
void sp1_cybt_set_auto_stream(bool on) { (void)on; }
void sp1_cybt_poll(void)
{
	for (unsigned i = 0U; i < rings; ++i) {
		if (ring[i].what == TURN || ring[i].what == COMMAND) {
			on_turn(ring[i].pct, ring[i].what == COMMAND);
			continue;
		}
		if (ring[i].what == LINK || ring[i].what == CHANNEL) {
			if (ring[i].what == LINK) radio.state = CYBT_STATE_STREAMING;
			else no_channel = unanswered = in_flight = false;
			if (ring[i].what == CHANNEL) ++epoch;
			refused = vol_dirty = true;
			continue;
		}
		refused = ring[i].what == FAILED;
		if (!refused) on_taken(ring[i].pct);
		unanswered = in_flight = false;
		vol_dirty = true;
	}
	rings = 0U;
	// the wait ends before the command does
	if (unanswered && now_ms - sent_at >= 1200U) {
		unanswered = false;
		refused = vol_dirty = true;
	}
}
bool sp1_cybt_take_vol_sync_dirty(void)
{
	const bool dirty = vol_dirty;

	vol_dirty = false;
	return dirty;
}
sp1_cybt_event_t sp1_cybt_take_event(void)
{
	const sp1_cybt_event_t e = event;

	event = SP1_CYBT_NONE;
	return e;
}
void sp1_cybt_set_delay(uint16_t t) { (void)t; }
const uint8_t *sp1_cybt_take_dirty_peer(uint8_t slot) { (void)slot; return NULL; }
bool sp1_cybt_take_dirty_bond(cybt_bond_t *out) { (void)out; return false; }
bool sp1_cybt_js51(void) { return false; }
// what the last verdict said, a level on its way does not take that back
bool sp1_cybt_abs_vol_confirmed(void) { return !refused; }
bool sp1_cybt_vol_pending(void) { return unanswered; }
bool sp1_cybt_vol_in_flight(void) { return in_flight; }
uint32_t sp1_cybt_headset_epoch(void) { return epoch; }
static bool answers_later;
int sp1_cybt_avrcp_set_vol_pct(uint8_t pct)
{
	if (no_channel) return -ENOTCONN;
	if (full) {
		--full;
		return -EAGAIN;
	}
	++headset_sends;
	headset_pct = pct;
	if (pct > highest) highest = pct;
	sent_at = now_ms;
	unanswered = in_flight = answers_later;
	if (!answers_later) refused = false;
	return 0;
}
int sp1_cybt_avrcp_play(void) { return 0; }
int sp1_cybt_avrcp_pause(void) { return 0; }
int sp1_cybt_avrcp_toggle(void) { return 0; }
int sp1_cybt_avrcp_next(void) { return 0; }
int sp1_cybt_avrcp_prev(void) { return 0; }
// what the driver keeps of a request until the controller is up
static bool wants_headset, wants_phone;
int sp1_cybt_auto_pair(void)
{
	if (radio.state == CYBT_STATE_OFF) return -ENODEV;
	wants_headset = true;
	return 0;
}
int sp1_cybt_connect_headset(void) { return 0; }
static unsigned radio_cuts;
int sp1_cybt_disconnect(void) { ++radio_cuts; return 0; }
int sp1_cybt_phone_connect(void) { return 0; }
int sp1_cybt_phone_pair(void)
{
	if (radio.state == CYBT_STATE_OFF) return -ENODEV;
	wants_phone = true;
	return 0;
}
void sp1_cybt_phone_drop(void) { ++phone_drops; wants_phone = false; }
void sp1_cybt_stop_find(void) { wants_headset = false; }
static bool controller_up;
bool sp1_cybt_phone_pairing(void) { return controller_up && wants_phone; }
bool sp1_cybt_pair_pending(void) { return !controller_up && (wants_headset || wants_phone); }
void sp1_cybt_set_enabled(bool on)
{
	if (on == (radio.state != CYBT_STATE_OFF)) return;
	++radio_cuts;
	wants_headset = wants_phone = controller_up = false;
	radio.state = on ? CYBT_STATE_BOOTING : CYBT_STATE_OFF;
}
uint32_t sp1_cybt_phone_link(void) { return phone_link; }
int sp1_cybt_tell_phone(uint8_t pct)
{
	++phone_told;
	if (!phone_error) phone_pct = pct;
	return phone_error;
}

static void (*zone_says)(sp1_dyson_item_t item, uint8_t value);
static struct { unsigned sends, polls; uint8_t value; bool open; } zone[SP1_DYSON_COUNT];
void sp1_dyson_init(void (*on_live)(sp1_dyson_item_t item, uint8_t value)) { zone_says = on_live; }
void sp1_dyson_poll(uint32_t now) { zone[0].polls += now == now_ms; }
void sp1_dyson_set(sp1_dyson_item_t item, uint8_t value, bool open)
{
	++zone[item].sends;
	zone[item].value = value;
	zone[item].open = open;
}

void sp1_safety_boot(void) {}
static unsigned feeds;
void sp1_safety_wdt_feed_all(void) { ++feeds; }
_Noreturn void sp1_safety_enter_dfu(void) { abort(); }
_Noreturn void sp1_safety_system_off(void) { abort(); }
int sp1_hcd_init(const sp1_hcd_io_t *io) { (void)io; return 0; }
void sp1_hcd_lock(bool busy) { (void)busy; }
void sp1_hcd_set_busy(bool (*busy)(void)) { (void)busy; }

int sp1_board_io_init(void) { return 0; }
static bool vbus_on = true;
bool sp1_board_usb_vbus(void) { return vbus_on; }
static uint32_t ui_act_seq, cli_act_seq;
uint32_t sp1_ui_activity(void) { return ui_act_seq; }
uint32_t sp1_cli_activity(void) { return cli_act_seq; }
// the select overlay alone, timed and drawn by the real helpers
static uint8_t selected;
static uint32_t selected_at;
static unsigned ui_polls;
int sp1_ui_init(const sp1_ui_ops_t *ops) { ui = ops; selected = 0U; return 0; }
void sp1_ui_poll(uint32_t now) { (void)now; ++ui_polls; }
// one-based led that is lit, zero once the overlay is over
static uint8_t dot(void)
{
	uint8_t led[4], lit = 0U;

	if (!selected || sp1_overlay_mode(SP1_TOP_SELECT, now_ms - selected_at) != SP1_TOP_SELECT) return 0U;
	sp1_led_compute_top(led, SP1_TOP_SELECT, 2U, true, false, true, 0U, selected, 0U);
	for (uint8_t i = 0U; i < 4U; ++i) {
		if (!led[i]) continue;
		assert(!lit);
		lit = (uint8_t)(i + 1U);
	}
	return lit;
}
void sp1_ui_notify_volume(uint32_t now) { (void)now; }
void sp1_ui_show_top_bar(uint8_t n, uint32_t now) { (void)n; (void)now; }
void sp1_ui_show_top_select(uint8_t n, uint32_t now) { selected = n; selected_at = now; }
void sp1_ui_flash_top_all(uint32_t now) { (void)now; }
void sp1_ui_alert(uint32_t now) { (void)now; }
static bool dark;
void sp1_ui_set_saver(bool on, uint32_t now) { (void)now; dark = on; }
void sp1_ui_wake(uint32_t now) { (void)now; }
bool sp1_ui_get_saver(void) { return dark; }
void sp1_ui_get_raw_adc(int16_t out[7]) { memset(out, 0, 7U * sizeof(*out)); }
static unsigned cli_resets;
void sp1_cdc_cli_reset(void) { ++cli_resets; }
int sp1_cdc_cli_init(const sp1_cli_ops_t *ops) { cli = ops; return 0; }
void sp1_cdc_cli_poll(void) {}
static unsigned eq_resets, eq_refusals;
void sp1_cdc_cli_emit(const char *line)
{
	eq_resets += !strcmp(line, "DYSON CMD eq=0\r\n");
	eq_refusals += !strcmp(line, "DYSON EQ LOCKED (peq active)\r\n");
}

int sp1_walkplay_hid_init(const wp_proto_ops_t *ops, void *ctx) { (void)ops; (void)ctx; return 0; }
wp_proto_state_t *sp1_walkplay_hid_state(void) { return &walkplay; }
// the host leaves with the bus, whatever it was playing
static unsigned usb_stops, usb_starts, start_errors;
static uint32_t usb_stopped_ms, usb_started_ms;
static int bus_mode = -1;
void sp1_usb_stop(void)
{
	++usb_stops;
	usb_stopped_ms = now_ms;
	bus_mode = -1;
	computer_sounds = false;
	sp1_audio_set_streaming(false);
}
int sp1_usb_start(unsigned mode)
{
	assert(bus_mode < 0 && !sp1_audio_streaming());
	assert(sp1_audio_channels() == (mode == 0U ? 2U : mode == 1U ? 6U : 8U));
	++usb_starts;
	usb_started_ms = now_ms;
	if (start_errors) {
		--start_errors;
		return -EIO;
	}
	bus_mode = (int)mode;
	return 0;
}
int sp1_usb_init(unsigned mode, const sp1_usb_vol_ops_t *ops) { (void)ops; return sp1_usb_start(mode); }
bool sp1_usb_is_streaming(void) { return computer_sounds; }
bool sp1_usb_cc_ready(void) { return cc_ready; }
int sp1_usb_cc_tap(uint8_t bits) { keys += bits == SP1_CC_VOL_UP || bits == SP1_CC_VOL_DOWN; return 0; }
int sp1_usb_cc_hold(uint8_t bits, bool down) { (void)bits; (void)down; return 0; }

#define main firmware_main
#include "../fw/src/main.c"
#undef main

static void *firmware_task(void *arg)
{
	(void)arg;
	me = FIRMWARE;
	wait_turn();
	(void)firmware_main();
	return NULL;
}

static void polls(unsigned n) { run(FIRMWARE, n); }
static void blocks(unsigned n)
{
	while (n--) {
		send_usb();
		run(AUDIO, 1U);
	}
}

static void power_on(unsigned passes)
{
	static pthread_t id;

	assert(!pthread_create(&id, NULL, firmware_task, NULL));
	polls(passes);
	assert(ui && cli);
}

// the jack counts after three readings
static void boot(void) { power_on(20U); }

static uint8_t layout;

static void set_defaults(void)
{
	stored = (sp1_prefs_t){ .version = SP1_PREFS_VERSION, .usb_mode = layout, .bypass = true, .plug_cap_db = -20, .vol_q8 = -20 * 256,
		.surround = layout ? layout : SP1_SURROUND_DEFAULT, .custom_dist = SP1_CUSTOM_DEFAULT, .last_loudness_mode = SP1_LOUDNESS_APPLE,
		.loudness_ref_spl_db = 80.0f, .route_bypass = { true, true, true },
		.route_ref_spl_db = { 80.0f, 80.0f, 80.0f } };
}

typedef struct { double l, r; } heard_t;

static heard_t listen(void)
{
	heard_t h = {0};

	blocks(200U);
	for (unsigned b = 0; b < 30U; ++b) {
		blocks(1U);
		for (unsigned i = 0; i < SP1_BLOCK_FRAMES; ++i) {
			h.l += (double)pcm[2U * i] * pcm[2U * i];
			h.r += (double)pcm[2U * i + 1U] * pcm[2U * i + 1U];
		}
	}
	h.l = sqrt(h.l / (30.0 * SP1_BLOCK_FRAMES));
	h.r = sqrt(h.r / (30.0 * SP1_BLOCK_FRAMES));
	return h;
}

static bool same(heard_t a, heard_t b)
{
	return fabs(a.l - b.l) <= 0.01 * a.l + 4.0 && fabs(a.r - b.r) <= 0.01 * a.r + 4.0;
}

static bool silent(void)
{
	for (unsigned i = 0; i < 2U * SP1_BLOCK_FRAMES; ++i) {
		if (pcm[i]) return false;
	}
	return true;
}

// what the first led shows for the press
static uint8_t tap(uint32_t pause_ms)
{
	uint8_t led[4];

	now_ms += pause_ms;
	ui->on_toggle_spatial();
	sp1_led_compute_top(led, SP1_TOP_STEADY, ui->get_spatial_level(), false, true, false, 0U, 0U, 0U);
	return led[0];
}

static void to_phone(void)
{
	phone_sounds = radio.phone.streaming = true;
	computer_sounds = false;
	sp1_audio_set_streaming(false);
	assert(cli->set_input(SP1_IN_BT) == 0 && ui->get_vol_db() <= 0.0f);
	polls(2U);
}

static void to_computer(bool plays)
{
	assert(cli->set_input(SP1_IN_USB) == 0);
	phone_sounds = radio.phone.streaming = false;
	computer_sounds = plays;
	computer_at = blocks_out * SP1_BLOCK_FRAMES;
	sp1_audio_set_streaming(plays);
	polls(2U);
}

static void phone_spatial(uint8_t usb_mode)
{
	set_defaults();
	stored.usb_mode = usb_mode;
	if (usb_mode) stored.surround = usb_mode & 7U;
	stored.spatial_mode = SP1_SPATIAL_DOLBY;
	jack = true;
	boot();
	assert(sp1_audio_channels() == (usb_mode == 0U ? 2U : usb_mode == 1U ? 6U : 8U));
	assert(hp_on && !spk_on);

	const bool bed = usb_mode != 0U;

	to_computer(true);
	assert(ui->get_spatial_level() == 2U);
	if (bed) ui->on_fader_change(0U, 0.3f);
	const heard_t before = listen();
	assert(before.l > 1000.0);

	// each press moves the light and the sound one step, however long ago the last one was
	to_phone();
	const heard_t dolby = listen();
	assert(tap(10000U) == 0U);
	const heard_t off = listen();
	assert(ui->get_spatial_level() == 0U && off.l > 1000.0 && off.r < 4.0);
	assert(tap(10000U) == SP1_LED_HALF_PCT);
	assert(sp1_audio_get_spatial_mode() == SP1_SPATIAL_APPLE);
	const heard_t apple = listen();
	assert(apple.r > 100.0 && dolby.r > 100.0 && !same(apple, off) && !same(dolby, apple));
	// the bed took the same choice
	assert(sp1_audio_get_atmos_target() == SP1_ATMOS_TARGET_APPLE);
	assert(tap(10000U) == SP1_LED_ACTIVE_PCT);
	assert(sp1_audio_get_spatial_mode() == SP1_SPATIAL_DOLBY && same(dolby, listen()));

	// so does the first fader
	ui->on_fader_change(0U, 0.0f);
	const heard_t weak = listen();
	ui->on_fader_change(0U, 1.0f);
	const heard_t strong = listen();
	assert(!same(weak, strong));

	to_computer(true);
	assert(ui->get_spatial_level() == 2U);
	if (bed) {
		assert(sp1_audio_get_atmos_mode() == SP1_ATMOS_MID);
		// nobody moved the fader back, the room is as strong as it was
		assert(same(before, listen()));
		to_phone();
		ui->on_fader_change(0U, 0.0f);
		(void)listen();
		to_computer(true);
		assert(same(before, listen()));
		// here the fader moves the room again, and leaves the phone alone
		ui->on_fader_change(0U, 1.0f);
		assert(!same(before, listen()));
		to_phone();
		assert(same(weak, listen()));
		to_computer(true);
		ui->on_fader_change(0U, 0.3f);
		assert(same(before, listen()));
	} else {
		assert(!same(before, listen()));
	}
	// after the tail nothing keeps the chain awake
	to_computer(false);
	blocks(1500U);
	assert(silent());

	// the mode of the phone is still there when it comes back, and the third press turns it off
	to_phone();
	assert(same(bed ? weak : strong, listen()));
	ui->on_fader_change(0U, 0.5f);
	assert(ui->get_spatial_level() == 2U && same(dolby, listen()));
	assert(tap(5000U) == 0U && same(off, listen()));

	// off is a choice for 2.0 and the phone, a bed keeps its dolby room
	to_computer(true);
	if (bed) {
		assert(ui->get_spatial_level() == 2U && sp1_audio_get_atmos_mode() == SP1_ATMOS_MID);
		assert(sp1_audio_get_atmos_target() == SP1_ATMOS_TARGET_DOLBY && same(before, listen()));
		to_phone();
	} else {
		// a press while the computer plays counts for the phone too
		assert(ui->get_spatial_level() == 0U);
	}
	// settled or in a burst
	assert(tap(10000U) == SP1_LED_HALF_PCT && tap(10000U) == SP1_LED_ACTIVE_PCT);
	assert(tap(300U) == 0U && tap(300U) == SP1_LED_HALF_PCT);
	to_phone();
	assert(ui->get_spatial_level() == 1U && same(apple, listen()));

	// one speaker gets no spatial cues, though the chosen mode stays
	cli->set_output(SP1_OUT_SPK);
	polls(2U);
	const heard_t plain = listen();
	assert(spk_on && !hp_on && plain.l > 1000.0 && plain.r < 4.0 && ui->get_spatial_level() == 1U);
}

// one power cycle in its own process, what it stores is what the next one starts from
static sp1_prefs_t power_cycled(const sp1_prefs_t *from, void (*run)(uint8_t a, uint8_t b), uint8_t a, uint8_t b)
{
	int fd[2], status = 1;
	sp1_prefs_t out;

	assert(!pipe(fd));
	const pid_t child = fork();
	assert(child >= 0);
	if (!child) {
		alarm(60U);
		stored = *from;
		jack = true;
		boot();
		to_computer(false);
		run(a, b);
		_exit(write(fd[1], &stored, sizeof(stored)) != (ssize_t)sizeof(stored));
	}
	assert(waitpid(child, &status, 0) == child && !status);
	assert(read(fd[0], &out, sizeof(out)) == (ssize_t)sizeof(out));
	close(fd[0]);
	close(fd[1]);
	return out;
}

static sp1_spatial_mode_t now_heard(void)
{
	if (sp1_audio_channels() <= 2U) return sp1_audio_get_spatial_mode();
	return sp1_bed_spatial(sp1_audio_get_atmos_mode(), sp1_audio_get_atmos_target());
}

static uint8_t usb_slot(uint8_t usb_mode) { return usb_mode ? usb_mode : SP1_SURROUND_DEFAULT; }

static void pick_and_leave(uint8_t mode, uint8_t usb_mode)
{
	cli->set_spatial(mode);
	assert(cli->set_usb_mode(usb_mode) == 0);
	polls(2U);
	assert(stored.usb_mode == usb_mode && stored.spatial_mode == mode);
}

// the phone hears the choice itself, a bed the target that belongs to it
static void starts_in(uint8_t mode, uint8_t usb_mode)
{
	const sp1_spatial_mode_t bed = mode == SP1_SPATIAL_APPLE ? SP1_SPATIAL_APPLE : SP1_SPATIAL_DOLBY;

	assert(sp1_audio_channels() == (usb_mode == 0U ? 2U : usb_mode == 1U ? 6U : 8U));
	assert(now_heard() == (usb_mode ? bed : (sp1_spatial_mode_t)mode) && sp1_audio_get_spatial_mode() == (sp1_spatial_mode_t)mode);
	assert(ui->get_spatial_level() == sp1_spatial_level(now_heard()));
}

static void spatial_survives_usb_modes(void)
{
	for (uint8_t from = 0U; from < 4U; ++from) {
		for (uint8_t to = 0U; to < 4U; ++to) {
			for (uint8_t mode = SP1_SPATIAL_OFF; to != from && mode <= SP1_SPATIAL_DOLBY; ++mode) {
				set_defaults();
				stored.usb_mode = from;
				stored.surround = usb_slot(from) & 7U;
				const sp1_prefs_t left = power_cycled(&stored, pick_and_leave, mode, to);
				(void)power_cycled(&left, starts_in, mode, to);
			}
		}
	}
}

static void set_from_computer(uint8_t usb_mode)
{
	set_defaults();
	stored.usb_mode = usb_mode;
	stored.spatial_mode = SP1_SPATIAL_CROSSFEED;
	jack = true;
	boot();
	to_computer(false);
	// crossfeed already is the dolby one
	cli->set_atmos_target(SP1_ATMOS_TARGET_DOLBY);
	polls(2U);
	assert(stored.spatial_mode == SP1_SPATIAL_CROSSFEED);
	cli->set_atmos_target(SP1_ATMOS_TARGET_APPLE);
	polls(2U);
	assert(stored.spatial_mode == SP1_SPATIAL_APPLE && now_heard() == SP1_SPATIAL_APPLE);
	// a bed switched off by hand is no spatial choice, 2.0 goes on
	cli->set_atmos_mode(SP1_ATMOS_OFF);
	polls(2U);
	assert(stored.spatial_mode == SP1_SPATIAL_APPLE && stored.atmos_off);
	assert(now_heard() == (usb_mode ? SP1_SPATIAL_OFF : SP1_SPATIAL_APPLE));
	cli->set_atmos_target(SP1_ATMOS_TARGET_DOLBY);
	assert(sp1_audio_get_atmos_mode() == SP1_ATMOS_OFF && sp1_audio_get_spatial_mode() == SP1_SPATIAL_DOLBY);
	cli->set_atmos_mode(SP1_ATMOS_FAR);
	polls(2U);
	assert(now_heard() == SP1_SPATIAL_DOLBY && sp1_audio_get_atmos_mode() == SP1_ATMOS_FAR && !stored.atmos_off);
	// another target keeps a fixed distance, a tap takes it back
	cli->set_spatial(SP1_SPATIAL_APPLE);
	polls(2U);
	assert(stored.atmos_target == SP1_ATMOS_TARGET_APPLE && now_heard() == SP1_SPATIAL_APPLE && sp1_audio_get_atmos_mode() == SP1_ATMOS_FAR);
	assert(tap(10000U) == (usb_mode ? SP1_LED_HALF_PCT : SP1_LED_ACTIVE_PCT));
	if (usb_mode) assert(sp1_audio_get_atmos_mode() == SP1_ATMOS_MID);
}
static void set_from_computer_20(void) { set_from_computer(0U); }
static void set_from_computer_512(void) { set_from_computer(2U); }

static void surround_51(void) { phone_spatial(1U); }
static void surround_512(void) { phone_spatial(2U); }
static void surround_71(void) { phone_spatial(3U); }
static void stereo(void) { phone_spatial(0U); }

// the first fader walks a bed from close over mid to far, and lands on the three fixed distances
static void fader_distance(void)
{
	static const sp1_atmos_binaural_mode_t fixed[3] = { SP1_ATMOS_NEAR, SP1_ATMOS_MID, SP1_ATMOS_FAR };
	heard_t at[3];

	set_defaults();
	stored.usb_mode = 2U;
	stored.spatial_mode = SP1_SPATIAL_DOLBY;
	jack = true;
	boot();
	to_computer(true);
	assert(sp1_audio_get_atmos_mode() == SP1_ATMOS_MID);
	const heard_t parked = listen();
	for (unsigned i = 0; i < 3U; ++i) {
		ui->on_fader_change(0U, 0.5f * (float)i);
		at[i] = listen();
	}
	assert(same(parked, at[1]) && !same(at[0], at[1]) && !same(at[1], at[2]) && !same(at[0], at[2]));

	// a fixed distance counts from wherever the fader is, not on top of it
	for (unsigned i = 0; i < 3U; ++i) {
		ui->on_fader_change(0U, i == 2U ? 0.0f : 1.0f);
		if (fixed[i] == SP1_ATMOS_MID) sp1_audio_set_atmos_mode(SP1_ATMOS_NEAR);
		sp1_audio_set_atmos_mode(fixed[i]);
		assert(same(at[i], listen()));
	}

	// a move of the fader takes over again, and a tap leaves it where it is
	ui->on_fader_change(0U, 0.0f);
	assert(sp1_audio_get_atmos_mode() == SP1_ATMOS_MID && same(at[0], listen()));
	sp1_audio_set_atmos_mode(SP1_ATMOS_OFF);
	(void)listen();
	sp1_audio_set_atmos_mode(SP1_ATMOS_MID);
	assert(same(at[0], listen()));
}

// a replaced phone gets the level in the same pass, a send that fails is tried again
static void phone_swap(void)
{
	set_defaults();
	boot();
	assert(!phone_told);
	phone_link = 1U;
	polls(1U);
	assert(phone_told == 1U && phone_pct == sp1_bt_pct(-20.0f));
	polls(5U);
	assert(phone_told == 1U);

	phone_pct = 255U;
	phone_link = 2U;
	polls(1U);
	assert(phone_told == 2U && phone_pct == sp1_bt_pct(-20.0f));

	phone_pct = 255U;
	phone_error = -ENOSPC;
	phone_link = 3U;
	polls(3U);
	assert(phone_told == 5U && phone_pct == 255U);
	phone_error = 0;
	polls(3U);
	assert(phone_told == 6U && phone_pct == sp1_bt_pct(-20.0f));

	phone_link = 0U;
	polls(2U);
	phone_link = 4U;
	polls(2U);
	assert(phone_told == 7U);
}

static void set_bt(bool bond, float vol_db)
{
	set_defaults();
	stored.output_mode = SP1_OUT_BT_TX;
	stored.vol_q8 = (int16_t)(vol_db * 256.0f);
	bonded = bond;
	record_cap = (float)stored.plug_cap_db;
}

static void quiet_speaker(void)
{
	assert(ui->get_vol_db() == -20.0f && loudest == -20.0f && spk_on && !hp_on && !ui->bt_output());
	assert(stored.output_mode == SP1_OUT_AUTO && stored.vol_q8 == -20 * 256);
}

static void bond_missing(void) { set_bt(false, -3.0f); boot(); quiet_speaker(); }
static void power_cycle(void) { set_bt(true, -3.0f); boot(); quiet_speaker(); }

static void bond_missing_plugged(void)
{
	set_bt(false, -3.0f);
	jack = true;
	boot();
	assert(ui->get_vol_db() == -20.0f && loudest == -20.0f && hp_on && !spk_on);
}

static void quieter_stays(void)
{
	set_bt(false, -35.0f);
	boot();
	assert(ui->get_vol_db() == -35.0f && spk_on);
}

static void other_output_stays(void)
{
	set_defaults();
	stored.vol_q8 = -5 * 256;
	boot();
	assert(ui->get_vol_db() == -5.0f && spk_on);
}

static void headset_streams(void)
{
	memset(radio.peer_bda, 0x11, sizeof(radio.peer_bda));
	assert(cli->bt_role(false, SP1_BT_CONNECT) == 0);
	radio.state = CYBT_STATE_STREAMING;
	cli->on_gain_changed();
}

// a headset that is lost for good leaves silence until play is pressed, and the speaker at its cap
static void headset_gone(void)
{
	set_bt(true, -3.0f);
	boot();
	headset_streams();
	assert(ui->get_vol_db() == -3.0f && headset_pct <= 100U && !spk_on && !hp_on);
	radio.state = CYBT_STATE_CONNECTING;
	event = SP1_CYBT_LOST;
	polls(3U);
	event = SP1_CYBT_GONE;
	polls(3U);
	assert(!spk_on && !hp_on);
	ui->on_media_play();
	polls(3U);
	quiet_speaker();
}

// the power may go before the jack is known, what is stored by then is what the next start plays at
static void early_record(void)
{
	assert(saves && stored.output_mode == SP1_OUT_AUTO && stored.vol_q8 == -20 * 256 && !spk_on && !hp_on);
	polls(20U);
	quiet_speaker();
}
static void bond_missing_cut(void) { set_bt(false, -3.0f); power_on(2U); early_record(); }
static void power_cycle_cut(void) { set_bt(true, -3.0f); power_on(2U); early_record(); }

// a store that fails keeps the old record and is asked again, but not in every pass
static void save_retried(void)
{
	set_bt(true, -3.0f);
	save_errors = 2U;
	boot();
	assert(saves == 1U && stored.output_mode == SP1_OUT_BT_TX && stored.vol_q8 == -3 * 256);
	now_ms += SP1_SAVE_RETRY_MS;
	polls(2U);
	assert(saves == 2U && stored.output_mode == SP1_OUT_BT_TX);
	now_ms += SP1_SAVE_RETRY_MS;
	polls(2U);
	assert(saves == 3U);
	quiet_speaker();
	polls(20U);
	assert(saves == 3U);
}

// without the codec the jack is never known, so the level stays the one of the headset for good
static void codec_missing(void)
{
	codec_off = true;
	set_bt(true, -3.0f);
	boot();
	assert(saves && stored.output_mode == SP1_OUT_AUTO && stored.vol_q8 == -20 * 256 && !spk_on && !hp_on);
	assert(cli->set_usb_mode(2U) == 0);
	polls(2U);
	assert(stored.usb_mode == 2U && stored.vol_q8 == -20 * 256);
}

// the headset of a start that fell back still gets its own level when it is picked again
static void headset_picked_again(void)
{
	set_bt(true, -3.0f);
	boot();
	quiet_speaker();
	headset_streams();
	assert(ui->get_vol_db() == -3.0f && !spk_on && !hp_on);
}

static void radio_says(int what, uint8_t pct)
{
	ring[rings].what = what;
	ring[rings++].pct = pct;
}

static float trim_db(void) { return 20.0f * log10f(g_panel.ctl.trim); }

// the trim that is right while the headset stands at that level, and the one for a level nobody knows
static bool compensated(uint8_t pct)
{
	const float room = sp1_audio_reserve_db(), db = ui->get_vol_db() + room + (100.0f - (float)pct) * 0.62f;

	return fabsf(trim_db() - fminf(db, room - 1.5f)) < 0.01f;
}
static bool careful(void) { return compensated(100U); }

// a volume that asks the headset for this level
static float vol_for(uint8_t pct) { return -62.0f + 0.62f * (float)pct - 0.1f - sp1_audio_reserve_db(); }

// the next level goes out at once again
static void rest(void) { now_ms += SP1_BT_VOL_COALESCE_MS; }

// a headset that plays the phone or the computer, its level taken
static void headset_on(bool phone, uint8_t pct)
{
	set_bt(true, -20.0f);
	boot();
	headset_streams();
	polls(3U);
	if (phone) to_phone();
	else to_computer(true);
	cc_ready = !phone;
	phone_link = phone;
	cli->set_vol_db(vol_for(pct));
	rest();
	polls(2U);
	assert(headset_pct == pct && g_bt_last_pct == pct && compensated(pct));
	rest();
	headset_sends = keys = 0U;
}

// 30 waits in the ring, the computer asks for 90, and the headset takes that
static void turn_crosses_level(void)
{
	headset_on(false, 50U);
	// a boosted tone leaves room above the volume, a wrong level would fill it
	ui->on_toggle_faders();
	ui->on_fader_change(1U, 1.0f);
	assert(sp1_audio_reserve_db() > 5.0f);
	for (unsigned how = 0U; how < 4U; ++how) {
		const bool phone = how & 1U, command = how & 2U;

		cc_ready = !phone;
		if (phone) to_phone();
		else to_computer(true);
		now_ms += SP1_DIAL_HOLD_MS;
		cli->set_vol_db(vol_for(50U));
		polls(2U);
		answers_later = true;
		headset_sends = 0U;
		rest();
		radio_says(command ? COMMAND : TURN, 30U);
		usb_vol_q8_cb((int16_t)(vol_for(90U) * 256.0f));
		polls(1U);
		assert(headset_sends == 1U && headset_pct == 90U && g_bt_last_pct == 30U && unanswered);
		// nothing is made up for before the verdict
		assert(careful() && !compensated(30U));
		radio_says(TOOK, 90U);
		polls(1U);
		assert(g_bt_last_pct == 90U && compensated(90U) && !compensated(30U));

		// the turn moved the volume unless it became keys, then it goes out once it has settled
		answers_later = false;
		assert(headset_sends == 1U);
		now_ms += SP1_DIAL_HOLD_MS;
		polls(3U);
		const uint8_t end = sp1_bt_pct(ui->get_vol_db() + sp1_audio_reserve_db());

		assert(end == (phone || command ? 30U : 90U) && headset_sends == (end == 90U ? 1U : 2U));
		assert(headset_pct == end && g_bt_last_pct == end && compensated(end));
		// and that was the last of it
		now_ms += 5000U;
		polls(5U);
		assert(headset_sends == (end == 90U ? 1U : 2U));
		// one that comes after the verdict simply counts
		radio_says(COMMAND, 35U);
		polls(1U);
		assert(g_bt_last_pct == 35U && compensated(35U));
	}
}

// a turn cancelled our level, or it was refused: nothing is made up for until one is taken again
static void turn_cancels_level(void)
{
	headset_on(true, 50U);
	answers_later = true;
	cli->set_vol_db(-20.0f);
	assert(unanswered);
	radio_says(COMMAND, 40U);
	radio_says(FAILED, 0U);
	polls(1U);
	assert(g_bt_last_pct == 40U && refused && careful());
	headset_sends = 0U;
	polls(5U);
	assert(!headset_sends);
	now_ms += SP1_DIAL_HOLD_MS;
	polls(2U);
	assert(headset_sends == 1U && headset_pct == 40U && unanswered);
	radio_says(TOOK, 40U);
	polls(2U);
	assert(compensated(40U));
	now_ms += 5000U;
	polls(5U);
	assert(headset_sends == 1U);
}

// the wait for the verdict is over when the headset is turned, but the verdict still comes and counts
static void turn_after_wait(void)
{
	static const struct { uint32_t turn, verdict; int what; } ends[] = {
		{ 1300U, 1400U, TOOK }, { 1300U, 1400U, FAILED }, { 1900U, 2000U, FAILED }, { 1300U, 2000U, FAILED },
	};

	headset_on(true, 50U);
	for (unsigned i = 0U; i < 4U * sizeof(ends) / sizeof(ends[0]); ++i) {
		const bool phone = i & 1U, command = i & 2U, took = ends[i / 4U].what == TOOK;
		const bool superseded = ends[i / 4U].verdict >= ends[i / 4U].turn + SP1_DIAL_HOLD_MS;

		cc_ready = !phone;
		if (phone) to_phone();
		else to_computer(true);
		answers_later = false;
		now_ms += SP1_DIAL_HOLD_MS;
		cli->set_vol_db(vol_for(50U));
		polls(2U);
		answers_later = true;
		headset_sends = 0U;
		rest();
		cli->set_vol_db(vol_for(90U));
		const uint32_t from = now_ms;

		assert(headset_sends == 1U && headset_pct == 90U && unanswered);
		now_ms = from + 1200U;
		polls(2U);
		assert(!unanswered && in_flight && careful() && headset_sends == 1U);
		now_ms = from + ends[i / 4U].turn;
		radio_says(command ? COMMAND : TURN, 30U);
		polls(1U);
		assert(g_bt_last_pct == 30U && careful() && headset_sends == 1U);
		const uint8_t end = phone || command ? 30U : 90U;

		// the new level replaces the one without a verdict, the driver drops what comes for the old one
		if (superseded) {
			now_ms = from + ends[i / 4U].turn + SP1_DIAL_HOLD_MS;
			polls(1U);
			assert(headset_sends == 2U && headset_pct == end && unanswered);
			now_ms = from + ends[i / 4U].verdict;
			polls(1U);
		} else {
			now_ms = from + ends[i / 4U].verdict;
			radio_says(ends[i / 4U].what, 90U);
			polls(1U);
			assert(headset_sends == 1U && g_bt_last_pct == (took ? 90U : 30U));
			now_ms = from + ends[i / 4U].turn + SP1_DIAL_HOLD_MS - 1U;
			polls(1U);
			assert(headset_sends == 1U);
			polls(1U);
		}
		// only a headset that already took the end level needs no other
		const unsigned sends = took && end == 90U ? 1U : 2U;

		assert(headset_sends == sends && headset_pct == end);
		if (sends == 2U) radio_says(TOOK, end);
		polls(1U);
		assert(g_bt_last_pct == end && sp1_bt_pct(ui->get_vol_db()) == end && compensated(end));
		now_ms += 5000U;
		polls(5U);
		assert(headset_sends == sends);
	}
}

// what is heard is never more than the volume says, and less only by the room the encoder needs
static void sounds_like_volume(uint8_t pct)
{
	const float out = trim_db() - sp1_audio_reserve_db() - (100.0f - (float)pct) * 0.62f;
	const float want = g_bt_hw_db - sp1_audio_reserve_db();

	assert(out < want + 0.01f && out > want - 1.6f);
	assert(trim_db() <= sp1_audio_reserve_db() + 0.01f);
}

// a command below what the reserve leaves of the scale stays what it is
static void low_commands(bool phone)
{
	static const uint8_t low[] = { 1U, 2U, 5U, 10U };

	headset_on(phone, 50U);
	for (unsigned i = 0U; i < 4U * 10U; ++i) {
		const uint8_t pct = low[i % 4U];
		const unsigned how = i / 4U;
		const bool crossing = how >= 5U, tone = how % 5U == 4U;

		now_ms += SP1_DIAL_HOLD_MS;
		answers_later = false;
		sp1_audio_set_loudness_mode(how % 5U < 4U ? (sp1_loudness_mode_t)(how % 5U) : SP1_LOUDNESS_OFF);
		if (tone != ui->get_faders_enabled()) ui->on_toggle_faders();
		ui->on_fader_change(1U, 1.0f);
		cli->set_vol_db(-50.0f);
		polls(2U);
		answers_later = crossing;
		rest();
		if (crossing) cli->set_vol_db(-40.0f);
		assert(in_flight == crossing);
		highest = 0U;
		headset_sends = 0U;
		const unsigned told = phone_told;

		radio_says(COMMAND, pct);
		polls(1U);
		assert(g_bt_last_pct == pct && !g_muted && !headset_sends);
		if (phone) assert(phone_told == told + 1U && phone_pct && phone_pct <= pct);
		// at the end of our scale the slider of the phone shows the headset
		if (phone && ui->get_vol_db() == -62.0f) assert(phone_pct == pct);
		answers_later = false;
		if (crossing) {
			radio_says(TOOK, 60U);
			polls(1U);
		}
		now_ms += SP1_DIAL_HOLD_MS;
		polls(3U);
		cli->on_gain_changed();
		assert(headset_sends == crossing && highest <= pct && g_bt_last_pct == pct);
		sounds_like_volume(pct);
		// nor does a reserve that grows later raise it, and a new phone hears of the same level
		if (!tone) ui->on_toggle_faders();
		sp1_audio_set_loudness_mode(SP1_LOUDNESS_FULL);
		cli->on_gain_changed();
		phone_pct = 255U;
		phone_link += 2U;
		polls(3U);
		assert(highest <= pct && g_bt_last_pct <= pct && phone_pct && phone_pct <= pct);
		sounds_like_volume(g_bt_last_pct);
	}

	// the volume or the mute of anybody else ends it, one that does not move the volume does not
	for (unsigned how = 0U; how < 5U; ++how) {
		now_ms += SP1_DIAL_HOLD_MS;
		cli->set_vol_db(-25.0f);
		radio_says(COMMAND, 2U);
		polls(1U);
		now_ms += SP1_DIAL_HOLD_MS;
		assert(ui->get_vol_db() == -62.0f && g_bt_last_pct == 2U);
		headset_sends = 0U;
		if (how == 0U) usb_vol_q8_cb(-62 * 256);
		if (how == 1U) usb_vol_q8_cb(-58 * 256);
		if (how == 2U) usb_mute_cb(true);
		if (how == 3U) ui->on_vol_step(1.0f);
		if (how == 4U && phone) phone_vol_cb(2U, 8U);
		else if (how == 4U) cli->set_vol_db(-55.0f);
		polls(2U);
		const uint8_t asked = sp1_bt_pct(g_bt_hw_db);

		assert(asked > 10U);
		assert(headset_sends == (how != 0U) && g_bt_last_pct == (how == 0U ? 2U : how == 2U ? 0U : asked));
		if (how != 2U) continue;
		usb_mute_cb(false);
		rest();
		polls(2U);
		assert(!g_muted && g_bt_last_pct == asked);
	}
	if (!phone) return;

	// a turn past the end of our scale stays where it is too
	radio_says(COMMAND, 20U);
	radio_says(TURN, 8U);
	polls(1U);
	now_ms += SP1_DIAL_HOLD_MS;
	headset_sends = 0U;
	cli->on_gain_changed();
	assert(ui->get_vol_db() == -62.0f && g_bt_last_pct == 8U && !headset_sends && phone_pct == 8U);
}
static void low_commands_phone(void) { low_commands(true); }
static void low_commands_usb(void) { low_commands(false); }
static void low_commands_phone_512(void) { layout = 2U; low_commands(true); }
static void low_commands_512(void) { layout = 2U; low_commands(false); }

// the headset names a level before ours ever reached it
static void first_level(bool phone)
{
	static const uint8_t levels[] = { 0U, 25U, 2U, 100U };

	headset_on(phone, 50U);
	for (unsigned i = 0U; i < 3U * sizeof(levels); ++i) {
		const uint8_t pct = levels[i % sizeof(levels)];
		const unsigned how = i / sizeof(levels);

		// a new link whose control channel is still missing
		radio.state = CYBT_STATE_IDLE;
		no_channel = refused = vol_dirty = true;
		answers_later = false;
		polls(2U);
		assert(g_route != SP1_OUT_BT_TX);
		now_ms += SP1_DIAL_HOLD_MS;
		if (how) radio.state = CYBT_STATE_STREAMING;
		cli->set_vol_db(-20.0f);
		polls(2U);
		if (how) cli->set_vol_db(-20.0f);
		assert(g_bt_last_pct == 0xFFU);
		headset_sends = 0U;
		highest = 0U;
		answers_later = true;
		// a turn has nothing to start from
		const float before = ui->get_vol_db();

		radio_says(TURN, 70U);
		polls(1U);
		assert(ui->get_vol_db() == before && g_bt_last_pct == 0xFFU);
		if (how == 0U) radio_says(LINK, 0U);
		if (how < 2U) radio_says(CHANNEL, 0U);
		else no_channel = false;
		radio_says(COMMAND, pct);
		polls(1U);
		assert(g_route == SP1_OUT_BT_TX && !headset_sends && g_bt_last_pct == pct && g_muted == !pct);
		assert(sp1_bt_pct(g_bt_hw_db) == pct || ui->get_vol_db() == -62.0f);
		assert(!phone || phone_pct == pct || layout);
		// the same level is confirmed once the hand is off, then the trim may count on it
		assert(pct ? careful() : g_panel.ctl.trim == 0.0f);
		now_ms += SP1_DIAL_HOLD_MS;
		polls(1U);
		assert(headset_sends == 1U && headset_pct == pct && highest == pct);
		radio_says(TOOK, pct);
		polls(1U);
		assert(pct ? compensated(pct) : g_panel.ctl.trim == 0.0f);
		now_ms += 5000U;
		polls(5U);
		assert(headset_sends == 1U);
	}
}
static void first_level_phone(void) { first_level(true); }
static void first_level_usb(void) { first_level(false); }
static void first_level_phone_512(void) { layout = 2U; first_level(true); }

// the control channel of the headset is replaced while its audio plays on
static void new_channel(bool phone)
{
	enum { ALONE, NOTICED, SAME, OTHER, SILENT, CROSSED, APART, HOWS };

	headset_on(phone, 70U);
	for (unsigned i = 0U; i < 2U * HOWS; ++i) {
		const unsigned how = i % HOWS;
		const bool command = how == SAME || how == OTHER || how == SILENT;
		const uint8_t pct = how == OTHER || how == CROSSED ? 30U : how == SILENT ? 0U : how == APART ? 45U : 70U;

		answers_later = false;
		now_ms += SP1_DIAL_HOLD_MS;
		cli->set_vol_db(vol_for(70U));
		polls(2U);
		assert(g_bt_last_pct == 70U && compensated(70U) && g_route == SP1_OUT_BT_TX);
		answers_later = true;
		if (how == CROSSED) {
			rest();
			cli->set_vol_db(vol_for(90U));
			radio_says(COMMAND, 30U);
			polls(1U);
			assert(g_crossed && g_bt_last_pct == 30U);
		}
		if (how == APART) {
			// gone for a while, what is asked for meanwhile waits for the next channel
			no_channel = refused = vol_dirty = true;
			++epoch;
			polls(2U);
			assert(g_route == SP1_OUT_BT_TX && g_bt_last_pct == 0xFFU && careful());
			cli->set_vol_db(vol_for(45U));
		}
		headset_sends = 0U;
		const float before = ui->get_vol_db();

		radio_says(CHANNEL, 0U);
		if (how == NOTICED) radio_says(TURN, 40U);
		if (command) radio_says(COMMAND, pct);
		polls(1U);
		assert(g_route == SP1_OUT_BT_TX && g_bt_last_pct == pct && g_muted == !pct && !compensated(70U));
		// only a command is worth more than our own level, and that one is confirmed once the hand is off
		assert(command || ui->get_vol_db() == before);
		assert(headset_sends == !command && (!phone || !command || phone_pct == pct));
		if (command) {
			now_ms += SP1_DIAL_HOLD_MS - 6U;
			polls(1U);
			assert(!headset_sends);
			now_ms += 6U;
			polls(1U);
		}
		assert(headset_sends == 1U && headset_pct == pct && unanswered);
		radio_says(TOOK, pct);
		polls(1U);
		assert(pct ? compensated(pct) : g_panel.ctl.trim == 0.0f);
		now_ms += 5000U;
		polls(5U);
		assert(headset_sends == 1U && g_bt_last_pct == pct);
	}

	// the most the headset may get outlives the channel
	answers_later = false;
	cli->set_vol_db(-50.0f);
	ui->on_toggle_faders();
	ui->on_fader_change(1U, 1.0f);
	radio_says(COMMAND, 2U);
	polls(1U);
	now_ms += SP1_DIAL_HOLD_MS;
	polls(2U);
	highest = 0U;
	headset_sends = 0U;
	radio_says(CHANNEL, 0U);
	polls(2U);
	assert(headset_sends == 1U && highest == 2U && g_bt_last_pct == 2U);
}
static void new_channel_phone(void) { new_channel(true); }
static void new_channel_usb(void) { new_channel(false); }

// the headset reports our level after it took it, by then a command of its own is what counts
static void notice_after_verdict(bool phone)
{
	static const uint8_t levels[] = { 30U, 0U, 90U };

	headset_on(phone, 50U);
	for (unsigned i = 0U; i < 2U * sizeof(levels); ++i) {
		const uint8_t pct = levels[i / 2U];

		answers_later = false;
		now_ms += SP1_DIAL_HOLD_MS;
		cli->set_vol_db(vol_for(50U));
		polls(2U);
		answers_later = true;
		headset_sends = keys = 0U;
		rest();
		cli->set_vol_db(vol_for(90U));
		// before the wait of the driver is over, and after
		if (i & 1U) now_ms += 1200U;
		polls(1U);
		assert(unanswered == !(i & 1U) && in_flight);
		radio_says(COMMAND, pct);
		polls(1U);
		const float level = ui->get_vol_db();

		radio_says(TOOK, 90U);
		radio_says(TURN, 90U);
		polls(1U);
		assert(ui->get_vol_db() == level && g_muted == !pct && !keys && headset_sends == 1U);
		assert(!phone || phone_pct == pct);
		now_ms += SP1_DIAL_HOLD_MS;
		polls(2U);
		assert(headset_sends == (pct == 90U ? 1U : 2U) && headset_pct == pct && ui->get_vol_db() == level);
		radio_says(TOOK, pct);
		polls(1U);
		assert(g_bt_last_pct == pct && (pct ? compensated(pct) : g_panel.ctl.trim == 0.0f));
	}
}
static void notice_after_verdict_phone(void) { notice_after_verdict(true); }
static void notice_after_verdict_usb(void) { notice_after_verdict(false); }

static void reserve_is(float floor_db, bool tone)
{
	(void)sp1_audio_set_match_floor(floor_db, NULL);
	if (tone != ui->get_faders_enabled()) ui->on_toggle_faders();
	if (tone) ui->on_fader_change(1U, 1.0f);
	cli->on_gain_changed();
}

// at the end of our scale the phone shows what the headset stands at, whichever way the reserve moves it
static void phone_shows_headset(void)
{
	headset_on(true, 50U);
	reserve_is(4.0f, true);
	assert(fabsf(sp1_audio_reserve_db() - 13.0f) < 0.01f);
	radio_says(COMMAND, 10U);
	polls(1U);
	now_ms += SP1_DIAL_HOLD_MS;
	polls(2U);
	assert(ui->get_vol_db() == -62.0f && headset_pct != 7U && g_bt_last_pct == 10U && phone_pct == 10U);

	// tone off leaves four decibels, and that is seven percent
	const unsigned told = phone_told;

	ui->on_toggle_faders();
	polls(1U);
	assert(headset_pct == 7U && g_bt_last_pct == 7U && phone_pct == 7U && g_bt_pin == 10U);
	polls(5U);
	assert(phone_told == told + 1U);
	phone_pct = 255U;
	++phone_link;
	polls(1U);
	assert(phone_pct == 7U);
	// back on, and never past what the headset asked for
	rest();
	ui->on_toggle_faders();
	polls(1U);
	assert(headset_pct == 10U && phone_pct == 10U);
	phone_pct = 255U;
	++phone_link;
	polls(1U);
	assert(phone_pct == 10U);

	// a reserve that falls while the hand is on the dial is sent and shown after the hold
	radio_says(COMMAND, 10U);
	polls(1U);
	ui->on_toggle_faders();
	polls(1U);
	assert(g_bt_last_pct == 10U && phone_pct == 10U);
	now_ms += SP1_DIAL_HOLD_MS;
	polls(1U);
	assert(headset_pct == 7U && phone_pct == 7U);

	// every other reserve, by the matching and by loudness, up and down
	static const float floors[] = { 0.0f, 1.0f, 3.0f, 6.0f, 2.0f, 9.0f, 0.5f };
	unsigned below = 0U;

	for (unsigned i = 0U; i < 4U * 2U * sizeof(floors) / sizeof(floors[0]); ++i) {
		sp1_audio_set_loudness_mode((sp1_loudness_mode_t)(i % 4U));
		reserve_is(floors[i / 8U], i & 4U);
		rest();
		polls(1U);
		const uint8_t asked = sp1_bt_pct(g_bt_hw_db), pct = asked < 10U ? asked : 10U;

		assert(ui->get_vol_db() == -62.0f && g_bt_last_pct == pct && phone_pct == pct);
		phone_pct = 255U;
		++phone_link;
		polls(1U);
		assert(phone_pct == pct);
		below += pct < 10U;
	}
	assert(below > 4U);

	// a level of ours that the headset takes late does not show, the one that is confirmed after it does
	sp1_audio_set_loudness_mode(SP1_LOUDNESS_OFF);
	reserve_is(4.0f, true);
	answers_later = true;
	rest();
	cli->set_vol_db(-30.0f);
	radio_says(COMMAND, 10U);
	radio_says(TOOK, 60U);
	polls(1U);
	assert(phone_pct == 10U);
	ui->on_toggle_faders();
	now_ms += SP1_DIAL_HOLD_MS;
	polls(1U);
	assert(unanswered && headset_pct == 7U && phone_pct == 7U);
	radio_says(TOOK, 7U);
	polls(2U);
	assert(phone_pct == 7U && compensated(7U));
	// the volume of anybody else ends it
	cli->set_vol_db(-31.0f);
	assert(phone_pct == 50U);
}

// a level the driver has no tag for goes out as soon as it has one
static void level_retried(void)
{
	headset_on(true, 50U);
	full = 3U;
	cli->set_vol_db(vol_for(80U));
	assert(!headset_sends && g_bt_last_pct == 50U);
	polls(10U);
	assert(!full && headset_sends == 1U && headset_pct == 80U && g_bt_last_pct == 80U && compensated(80U));
}

// a headset that lets the first level pass unanswered gets it again, also while the volume stands at the top
static void level_unanswered(void)
{
	headset_on(false, 50U);
	for (unsigned how = 0U; how < 3U; ++how) {
		const bool silent_headset = how == 2U;

		answers_later = true;
		radio_says(CHANNEL, 0U);
		headset_sends = 0U;
		polls(1U);
		assert(headset_sends == 1U && headset_pct == 50U && unanswered);
		// no answer at all, or a refusal
		if (how == 1U) radio_says(FAILED, 0U);
		else now_ms += 1200U;
		polls(2U);
		assert(!unanswered && careful() && headset_sends == 1U);
		now_ms += SP1_BT_TRY_MS - 1300U;
		polls(2U);
		assert(headset_sends == 1U);
		now_ms += 1300U;
		polls(2U);
		assert(headset_sends == 2U && headset_pct == 50U && unanswered);
		if (!silent_headset) {
			radio_says(TOOK, 50U);
			polls(1U);
			assert(compensated(50U));
			for (unsigned i = 0U; i < 5U; ++i) {
				now_ms += SP1_BT_TRY_MS;
				polls(2U);
			}
			assert(headset_sends == 2U);
			continue;
		}
		// one that never answers is left alone until the volume moves
		for (unsigned i = 0U; i < 10U; ++i) {
			now_ms += SP1_BT_TRY_MS;
			polls(2U);
		}
		assert(headset_sends == 1U + SP1_BT_TRIES && g_bt_last_pct == 50U && careful());
	}

	// a bed at rest asks for full volume whatever the volume is, each move still gives the headset another chance
	(void)sp1_audio_set_match_floor(24.0f, NULL);
	cli->set_vol_db(-18.0f);
	answers_later = false;
	refused = false;
	assert(g_bt_last_pct == 100U);
	refused = true;
	now_ms += SP1_BT_TRY_MS;
	answers_later = true;
	headset_sends = 0U;
	cli->set_vol_db(-20.0f);
	polls(2U);
	assert(headset_sends == 1U && headset_pct == 100U && unanswered);
	radio_says(TOOK, 100U);
	polls(1U);
	assert(!unanswered && !refused && g_bt_last_pct == 100U);
}

// nobody has to pick the phone in auto, and one that was turned away stays away
static void auto_follows_phone(void)
{
	set_defaults();
	stored.usb_mode = layout;
	jack = true;
	boot();
	assert(cli->get_input() == SP1_IN_AUTO && !g_sink_on);
	radio.phone.streaming = phone_sounds = true;
	polls(2U);
	assert(cli->get_input() == (SP1_IN_AUTO | 0x80U) && g_sink_on && listen().l > 1000.0);

	// the computer wins while it streams, then the phone is heard again
	for (unsigned i = 0U; i < 2U; ++i) {
		computer_sounds = true;
		computer_at = blocks_out * SP1_BLOCK_FRAMES;
		sp1_audio_set_streaming(true);
		polls(2U);
		assert(cli->get_input() == SP1_IN_AUTO && listen().l > 1000.0);
		computer_sounds = false;
		sp1_audio_set_streaming(false);
		polls(2U);
		assert(cli->get_input() == (SP1_IN_AUTO | 0x80U));
	}

	// usb refuses a phone that plays on, and so does auto once the sink was turned off
	phone_drops = 0U;
	assert(cli->set_input(SP1_IN_USB) == 0 && phone_drops == 1U);
	polls(5U);
	assert(cli->get_input() == SP1_IN_USB && !g_sink_on);
	assert(cli->set_input(SP1_IN_AUTO) == 0 && cli->get_input() == (SP1_IN_AUTO | 0x80U));
	assert(cli->bt_role(true, SP1_BT_OFF) == 0 && phone_drops == 2U);
	polls(5U);
	assert(cli->get_input() == SP1_IN_AUTO && !g_sink_on);
	assert(cli->bt_role(true, SP1_BT_CONNECT) == 0);
	polls(2U);
	assert(cli->get_input() == (SP1_IN_AUTO | 0x80U));

	// leaving the headset keeps the radio up for the phone, and the stock image has no phone audio
	leave_bt();
	assert(g_sink_on && phone_drops == 2U);
	assert(cli->set_input(SP1_IN_USB) == 0);
	radio.v2 = false;
	assert(cli->set_input(SP1_IN_AUTO) == 0);
	polls(2U);
	assert(cli->get_input() == SP1_IN_AUTO && !g_sink_on);
}
static void auto_follows_phone_512(void) { layout = 2U; auto_follows_phone(); }

static void small_steps(bool phone)
{
	static const uint8_t steps[][2] = { { 2U, 0U }, { 40U, 42U }, { 40U, 41U }, { 42U, 40U }, { 3U, 1U }, { 98U, 100U }, { 65U, 65U } };

	headset_on(phone, 50U);
	for (unsigned i = 0; i < sizeof(steps) / sizeof(steps[0]); ++i) {
		const uint8_t was = steps[i][0], pct = steps[i][1];

		now_ms += SP1_DIAL_HOLD_MS;
		cli->set_vol_db(vol_for(was));
		assert(g_bt_last_pct == was && !g_muted);
		const float before = ui->get_vol_db();
		const unsigned told = phone_told;

		// a notice that small is the rounding of the headset
		headset_sends = keys = 0U;
		radio_says(TURN, pct);
		polls(1U);
		assert(g_bt_last_pct == was && ui->get_vol_db() == before && !g_muted && phone_told == told && !keys);
		// a command is what it says
		radio_says(COMMAND, pct);
		polls(1U);
		assert(g_bt_last_pct == pct && g_muted == !pct && sp1_bt_pct(ui->get_vol_db()) == pct && !keys);
		assert(pct ? compensated(pct) : g_panel.ctl.trim == 0.0f);
		assert(phone ? phone_told == told + 1U && phone_pct == pct : phone_told == told);
		// neither the end of the hold nor a new look at the volume sends anything back
		now_ms += SP1_DIAL_HOLD_MS;
		polls(2U);
		cli->on_gain_changed();
		assert(!headset_sends);
	}

	// away and back within the hold, and every level in a row
	cli->set_vol_db(vol_for(65U));
	headset_sends = 0U;
	radio_says(COMMAND, 40U);
	radio_says(COMMAND, 65U);
	polls(1U);
	assert(g_bt_last_pct == 65U && sp1_bt_pct(ui->get_vol_db()) == 65U);
	for (unsigned i = 0; i <= 300U; ++i) {
		const uint8_t pct = (uint8_t)(i <= 100U ? i : i <= 200U ? 200U - i : i - 200U);

		radio_says(COMMAND, pct);
		polls(1U);
		cli->on_gain_changed();
		assert(g_bt_last_pct == pct && sp1_bt_pct(ui->get_vol_db()) == pct && g_muted == !pct && !headset_sends);
		assert(!phone || phone_pct == pct);
	}

	// loudness asks for another level at every volume, the command still stands once it is looked at again
	for (int mode = SP1_LOUDNESS_APPLE; mode <= SP1_LOUDNESS_FULL; ++mode) {
		static const uint8_t row[] = { 40U, 42U, 41U, 97U, 95U, 100U, 60U, 40U };

		sp1_audio_set_loudness_mode((sp1_loudness_mode_t)mode);
		for (unsigned i = 0; i < sizeof(row); ++i) {
			radio_says(COMMAND, row[i]);
			polls(1U);
			now_ms += SP1_DIAL_HOLD_MS;
			cli->on_gain_changed();
			assert(g_bt_last_pct == row[i] && !headset_sends);
		}
	}
	sp1_audio_set_loudness_mode(SP1_LOUDNESS_OFF);
	cli->on_gain_changed();

	// muted by the computer the volume stands elsewhere, a command sets both
	usb_vol_q8_cb(-20 * 256);
	usb_mute_cb(true);
	now_ms += SP1_DIAL_HOLD_MS;
	polls(2U);
	assert(g_muted && g_bt_last_pct == 0U && ui->get_vol_db() == -20.0f);
	radio_says(COMMAND, 2U);
	polls(1U);
	assert(!g_muted && g_bt_last_pct == 2U && sp1_bt_pct(ui->get_vol_db()) == 2U);

	// a real turn still moves the computer by keys
	const float before = ui->get_vol_db();

	headset_sends = keys = 0U;
	radio_says(TURN, 20U);
	polls(1U);
	assert(g_bt_last_pct == 20U && keys == (phone ? 0U : 2U) && (ui->get_vol_db() == before) == !phone);
}
static void small_steps_phone(void) { small_steps(true); }
static void small_steps_usb(void) { small_steps(false); }

// loudness asks for its boost once, whatever the headset tells of its level, and gives it back when it goes
static void loudness_settles(void)
{
	headset_on(false, 50U);
	for (unsigned known = 0U; known < 2U; ++known) {
		for (int db = -40; db <= 0; db += 5) {
			float flat = 0.0f, eq = 0.0f;

			for (unsigned i = 0U; i < 4U; ++i) {
				const bool on = i & 1U;

				now_ms += SP1_DIAL_HOLD_MS;
				if (on != (sp1_audio_get_loudness_mode() != SP1_LOUDNESS_OFF)) ui->on_toggle_loudness();
				cli->set_vol_db((float)db);
				polls(1U);
				unanswered = !known;
				cli->on_gain_changed();
				const float hw = g_bt_hw_db, reserve = sp1_audio_reserve_db(), trim = trim_db();

				headset_sends = 0U;
				for (unsigned k = 0U; k < 3U; ++k) cli->on_gain_changed();
				polls(3U);
				assert(g_bt_hw_db == hw && sp1_audio_reserve_db() == reserve && trim_db() == trim && !headset_sends);
				if (!on) {
					assert(i == 0U || (hw == flat && reserve == eq));
					flat = hw;
					eq = reserve;
				} else {
					assert(hw >= flat - 0.001f && hw - flat <= reserve - eq + 0.001f);
				}
			}
			ui->on_toggle_loudness();
		}
	}
	unanswered = false;
}

// the answer of the headset must not be heard, neither while it is on its way nor when it comes
static void level_in_flight(void)
{
	headset_on(false, 50U);
	answers_later = true;
	for (unsigned i = 0U; i < 8U; ++i) {
		const uint8_t pct = (uint8_t)(i & 1U ? 60U + i : 76U - i);

		now_ms += SP1_DIAL_HOLD_MS;
		cli->set_vol_db(vol_for(pct));
		const float trim = trim_db();

		assert(unanswered && g_bt_last_pct == pct && compensated(pct) && !careful());
		for (unsigned k = 0U; k < 5U; ++k) {
			cli->on_gain_changed();
			polls(1U);
			assert(unanswered && trim_db() == trim);
		}
		radio_says(TOOK, pct);
		polls(2U);
		assert(!unanswered && trim_db() == trim);
	}
}

// a drag is sent now and then, its last level always, and the trim never waits for the headset to follow
static void levels_coalesce(void)
{
	headset_on(true, 50U);
	// room under the encoder ceiling, or that would hide a wrong trim
	reserve_is(6.0f, false);
	cli->set_vol_db(vol_for(50U));
	polls(30U);
	assert(compensated(50U) && !compensated(51U) && !compensated(49U));
	headset_sends = 0U;
	uint32_t last = 0U;
	unsigned seen = 0U;

	for (unsigned i = 0U; i < 40U; ++i) {
		const uint8_t pct = (uint8_t)(51U + i);

		cli->set_vol_db(vol_for(pct));
		// the first one leaves at once, and none counts on the level before it
		assert(compensated(pct) && !careful() && (i || headset_sends == 1U));
		cli->on_gain_changed();
		assert(compensated(pct));
		if (headset_sends != seen) {
			assert(headset_sends == seen + 1U && (!seen || now_ms - last >= SP1_BT_VOL_COALESCE_MS));
			seen = headset_sends;
			last = now_ms;
		}
		polls(1U);
		if (headset_sends != seen) {
			assert(headset_sends == seen + 1U && sent_at - last >= SP1_BT_VOL_COALESCE_MS);
			seen = headset_sends;
			last = sent_at;
		}
	}
	assert(seen >= 3U && seen <= 5U);
	polls(13U);
	assert(headset_pct == 90U && g_bt_last_pct == 90U && !g_bt_vol_tx_dirty && compensated(90U));
	seen = headset_sends;
	polls(50U);
	assert(headset_sends == seen);

	// back where it was before the wait is over, so there is nothing left to say
	cli->set_vol_db(vol_for(80U));
	cli->set_vol_db(vol_for(70U));
	assert(g_bt_vol_tx_dirty && headset_pct == 80U && headset_sends == seen + 1U);
	cli->set_vol_db(vol_for(80U));
	assert(!g_bt_vol_tx_dirty);
	polls(20U);
	assert(headset_sends == seen + 1U && compensated(80U));

	// a mute never waits and leaves nothing behind
	cli->set_vol_db(vol_for(60U));
	cli->set_vol_db(vol_for(40U));
	assert(g_bt_vol_tx_dirty && headset_pct == 60U);
	cli->set_vol_db(-62.0f);
	g_muted = true;
	apply_volume();
	assert(headset_pct == 0U && !g_bt_vol_tx_dirty && g_panel.ctl.trim == 0.0f);
	cli->set_vol_db(vol_for(60U));
	polls(14U);
	assert(headset_pct == 60U && compensated(60U));

	// nor does the first level of a new channel
	cli->set_vol_db(vol_for(61U));
	radio_says(CHANNEL, 0U);
	polls(1U);
	assert(headset_pct == 61U && g_bt_last_pct == 61U && !g_bt_vol_tx_dirty);

	// a hand on the dial beats a level that still waits, a command for good and a turn by its step
	for (unsigned command = 0U; command < 2U; ++command) {
		now_ms += SP1_DIAL_HOLD_MS;
		cli->set_vol_db(vol_for(50U));
		rest();
		polls(1U);
		rest();
		cli->set_vol_db(vol_for(60U));
		cli->set_vol_db(vol_for(70U));
		assert(g_bt_vol_tx_dirty && g_bt_last_pct == 60U);
		headset_sends = 0U;
		radio_says(command ? COMMAND : TURN, 40U);
		polls(1U);
		assert(!headset_sends && g_bt_last_pct == 40U);
		assert(!command || (compensated(40U) && !g_bt_vol_tx_dirty));
		polls(20U);
		assert(!headset_sends);
		now_ms += SP1_DIAL_HOLD_MS;
		polls(3U);
		assert(headset_sends == !command && headset_pct == (command ? 60U : 50U));
		assert(g_bt_last_pct == (command ? 40U : 50U) && compensated(g_bt_last_pct));
	}

	// gone with the headset
	now_ms += SP1_DIAL_HOLD_MS;
	cli->set_vol_db(vol_for(60U));
	cli->set_vol_db(vol_for(70U));
	assert(g_bt_vol_tx_dirty);
	radio.state = CYBT_STATE_IDLE;
	apply_volume();
	headset_sends = 0U;
	assert(!g_bt_vol_tx_dirty);
	polls(30U);
	assert(!headset_sends);
}

// a step of the trim over bt takes twelve blocks and lands exactly, a mute and its end take one
static void trim_glides(void)
{
	headset_on(false, 50U);
	(void)sp1_audio_set_match_floor(0.0f, NULL);
	refused = true;
	cli->set_vol_db(-10.0f);
	blocks(40U);
	for (unsigned way = 0U; way < 4U; ++way) {
		const float from = g_dsp.digital_trim_cur;

		cli->set_vol_db(way & 1U ? -10.0f : -30.0f);
		refused = true;
		cli->on_gain_changed();
		const float to = g_panel.ctl.trim, part = (to - from) / 12.0f;

		assert(fabsf(to - from) > 0.1f);
		for (unsigned b = 1U; b <= 12U; ++b) {
			assert(g_dsp.digital_trim_cur != to);
			blocks(1U);
			assert(fabsf(g_dsp.digital_trim_cur - (from + part * (float)b)) < 1e-5f);
		}
		assert(g_dsp.digital_trim_cur == to);
		polls(14U);
		refused = true;
	}
	// one that starts over on the way still arrives
	const float from = g_dsp.digital_trim_cur;

	sp1_audio_set_digital_trim(0.5f * from);
	blocks(5U);
	sp1_audio_set_digital_trim(0.25f * from);
	for (unsigned b = 0U; b < 12U; ++b) {
		const float was = g_dsp.digital_trim_cur;

		blocks(1U);
		assert(g_dsp.digital_trim_cur < was);
	}
	assert(g_dsp.digital_trim_cur == 0.25f * from);

	sp1_audio_set_digital_trim(0.0f);
	blocks(1U);
	assert(g_dsp.digital_trim_cur == 0.0f);
	sp1_audio_set_digital_trim(0.5f);
	blocks(1U);
	assert(g_dsp.digital_trim_cur == 0.5f);
	sp1_audio_set_route(SP1_OUT_HP);
	sp1_audio_set_digital_trim(0.25f);
	blocks(1U);
	assert(g_dsp.digital_trim_cur == 0.25f);
}

// a phone picked as the input moves the level of the headset before it plays, a computer that plays is left alone
static void phone_sets_level_first(void)
{
	headset_on(false, 50U);
	const float level = ui->get_vol_db();

	phone_vol_cb(50U, 60U);
	assert(ui->get_vol_db() == level && !headset_sends);
	g_input = SP1_IN_USB;
	phone_vol_cb(50U, 60U);
	assert(ui->get_vol_db() == level && !headset_sends);
	g_input = SP1_IN_BT;
	phone_vol_cb(50U, 60U);
	assert(fabsf(ui->get_vol_db() - level - 6.2f) < 0.01f && headset_sends == 1U);
	g_route = SP1_OUT_SPK;
	const float moved = ui->get_vol_db();

	phone_vol_cb(60U, 70U);
	assert(ui->get_vol_db() == moved);
}

// a zero before the first real level is no mute, one after it is
static void phone_opens_with_zero(void)
{
	headset_on(true, 50U);
	const float level = ui->get_vol_db();

	phone_vol_cb(255U, 0U);
	assert(!g_muted && ui->get_vol_db() == level);
	phone_vol_cb(50U, 0U);
	assert(g_muted);
	phone_vol_cb(0U, 50U);
	assert(!g_muted);
}

// what an output leaves idle is off: speaker clock off unless spk, hp powered down + adaptive class-h over bt
static void idle_codecs(void)
{
	set_defaults();
	stored.class_h_adaptive = 1U;
	bonded = true;
	power_on(2U);
	// nobody knows yet whether there is a plug
	assert(!pll_off && !spk_on && !hp_on && !hp_pdn);
	polls(20U);
	assert(g_route == SP1_OUT_SPK && spk_on && !pll_off && class_h && !hp_pdn);
	jack = true;
	polls(5U);
	assert(g_route == SP1_OUT_HP && hp_on && !spk_on && pll_off && class_h && !hp_pdn);
	jack = false;
	polls(5U);
	assert(g_route == SP1_OUT_SPK && spk_on && !pll_off && !hp_pdn);
	// a mute stays on the speaker, so its clock does too
	usb_mute_cb(true);
	polls(2U);
	assert(!spk_on && !pll_off);
	usb_mute_cb(false);
	polls(2U);
	assert(spk_on);
	for (unsigned plug = 0U; plug < 2U; ++plug) {
		jack = plug;
		polls(5U);
		radio.state = CYBT_STATE_STREAMING;
		cli->set_output(SP1_OUT_BT_TX);
		polls(2U);
		assert(g_route == SP1_OUT_BT_TX && !spk_on && !hp_on && pll_off && hp_pdn && class_h && g_prefs.class_h_adaptive);
		// class-ab choice waits for the wired output so bt never forces +-2.5v rails
		wp_work_mode_cb(NULL, 1U);
		polls(2U);
		assert(hp_pdn && class_h && !g_prefs.class_h_adaptive);
		cli->set_output(SP1_OUT_AUTO);
		radio.state = CYBT_STATE_IDLE;
		polls(2U);
		assert(!hp_pdn && !class_h && pll_off == plug && spk_on == !plug && hp_on == plug);
		radio.state = CYBT_STATE_STREAMING;
		cli->set_output(SP1_OUT_BT_TX);
		polls(2U);
		assert(hp_pdn && class_h && !g_prefs.class_h_adaptive);
		wp_work_mode_cb(NULL, 0U);
		polls(2U);
		assert(hp_pdn && class_h && g_prefs.class_h_adaptive);
		cli->set_output(SP1_OUT_AUTO);
		radio.state = CYBT_STATE_IDLE;
		polls(2U);
		assert(!hp_pdn && class_h && pll_off == plug && spk_on == !plug && hp_on == plug);
	}
	pref_change = true;
	wp_work_mode_cb(NULL, 1U);
	polls(2U);
	assert(!class_h && hp_on);
	// the codec did not take it, the next change of the volume tries again
	class_h_error = true;
	wp_work_mode_cb(NULL, 0U);
	polls(2U);
	class_h_error = false;
	assert(!class_h);
	ui->on_vol_step(-1.0f);
	assert(class_h);
	// a speaker whose clock does not come back stays quiet until it does
	pll_errors = 1U;
	jack = false;
	polls(5U);
	assert(!spk_on && pll_off);
	ui->on_vol_step(-1.0f);
	assert(spk_on && !pll_off);
}

// dark: the loop takes 20 ms a turn and measures no bands, the choice of the visualizer stays its own
static void light_saver(void)
{
	set_defaults();
	boot();
	to_computer(true);
	uint32_t from = now_ms;

	polls(10U);
	assert(!sp1_ui_get_saver() && now_ms - from == 50U);
	blocks(30U);
	assert(ui->take_visual());
	ui->on_saver();
	from = now_ms;
	polls(10U);
	assert(cli->get_saver() && now_ms - from == 200U);
	(void)ui->take_visual();
	const heard_t dim = listen();

	assert(dim.l > 0.0 && !ui->take_visual() && ui->get_visualizer());
	cli->set_visualizer(false);
	cli->set_visualizer(true);
	blocks(30U);
	assert(!ui->take_visual());
	cli->set_saver(false);
	blocks(30U);
	assert(!cli->get_saver() && ui->take_visual() && same(dim, listen()));
	cli->set_visualizer(false);
	cli->set_saver(true);
	cli->set_saver(false);
	(void)ui->take_visual();
	blocks(30U);
	assert(!ui->take_visual() && !g_prefs.bypass == !stored.bypass);
}

// loudest channel of one block
static double block_peak(void)
{
	double top = 0.0;

	blocks(1U);
	for (unsigned i = 0U; i < 2U * SP1_BLOCK_FRAMES; ++i) top = fmax(top, fabs((double)pcm[i]));
	return top;
}

// the reserve and the trim that hands it back cross without a bump or a hole, at a level the boost leaves alone
static void loudness_toggles(void)
{
	static const sp1_loudness_mode_t modes[] = {
		SP1_LOUDNESS_APPLE, SP1_LOUDNESS_OFF, SP1_LOUDNESS_APPLE, SP1_LOUDNESS_FULL, SP1_LOUDNESS_OFF
	};

	headset_on(false, 50U);
	// nothing known of the headset, the whole reserve comes back in the trim
	refused = true;
	answers_later = true;
	cli->set_vol_db(-20.0f);
	(void)listen();
	for (unsigned i = 0U; i < sizeof(modes) / sizeof(modes[0]); ++i) {
		double before = 0.0, after = 0.0, low = 1e12, high = 0.0;

		for (unsigned b = 0U; b < 30U; ++b) before = fmax(before, block_peak());
		sp1_audio_set_loudness_mode(modes[i]);
		cli->on_gain_changed();
		for (unsigned b = 0U; b < 300U; ++b) {
			const double x = fmax(block_peak(), block_peak());

			low = fmin(low, x);
			high = fmax(high, x);
		}
		for (unsigned b = 0U; b < 30U; ++b) after = fmax(after, block_peak());
		const double under = 20.0 * log10(fmin(before, after) / low), over = 20.0 * log10(high / fmax(before, after));

		printf("  %-5s %.2f db under, %.2f db over\n", sp1_loudness_mode_name(modes[i]), under, over);
		assert(under < 0.3 && over < 0.3);
	}
}

// what goes to the headset, what it says itself, and the lock that keeps it to one equalizer
static void dyson_controls(void)
{
	headset_on(false, 50U);
	assert(zone_says && zone[0].polls > 10U);
	cli->set_bypass(true);
	memset(zone, 0, sizeof(zone));
	polls(5U);
	assert(!zone[SP1_DYSON_ANC].sends && !zone[SP1_DYSON_EQ].sends && !zone[SP1_DYSON_FAN].sends);

	// a press may open the link
	ui->on_dyson_anc();
	assert(zone[SP1_DYSON_ANC].sends == 1U && zone[SP1_DYSON_ANC].open && zone[SP1_DYSON_ANC].value == cli->get_dyson_anc());
	cli->set_dyson_eq(DYSON_EQ_NEUTRAL);
	assert(zone[SP1_DYSON_EQ].sends == 1U && zone[SP1_DYSON_EQ].open && zone[SP1_DYSON_EQ].value == DYSON_EQ_NEUTRAL);
	cli->set_dyson_fan(DYSON_FAN_LIGHT);
	assert(!zone[SP1_DYSON_FAN].sends && cli->get_dyson_fan() == DYSON_FAN_OFF);
	cli->set_dyson_visor(true);
	cli->set_dyson_fan(DYSON_FAN_LIGHT);
	assert(zone[SP1_DYSON_FAN].sends == 1U && zone[SP1_DYSON_FAN].value == DYSON_FAN_LIGHT);

	// its reports become the state without going back out, and the next press goes on from there
	zone_says(SP1_DYSON_ANC, DYSON_ANC_OFF);
	zone_says(SP1_DYSON_EQ, DYSON_EQ_BASS_BOOST);
	zone_says(SP1_DYSON_FAN, DYSON_FAN_OFF);
	assert(cli->get_dyson_anc() == DYSON_ANC_OFF && cli->get_dyson_eq() == DYSON_EQ_BASS_BOOST && cli->get_dyson_fan() == DYSON_FAN_OFF);
	assert(zone[SP1_DYSON_ANC].sends == 1U && zone[SP1_DYSON_EQ].sends == 1U && zone[SP1_DYSON_FAN].sends == 1U);
	ui->on_dyson_anc();
	assert(zone[SP1_DYSON_ANC].value == DYSON_ANC_NOISE_CANCELLING);

	// without the lock our eq leaves the other one alone
	assert(!cli->get_dyson_eq_lock());
	eq_resets = eq_refusals = 0U;
	cli->set_bypass(false);
	polls(2U);
	assert(zone[SP1_DYSON_EQ].sends == 1U && cli->get_dyson_eq() == DYSON_EQ_BASS_BOOST && !eq_resets);
	zone_says(SP1_DYSON_EQ, DYSON_EQ_NEUTRAL);
	assert(zone[SP1_DYSON_EQ].sends == 1U && cli->get_dyson_eq() == DYSON_EQ_NEUTRAL);
	for (uint8_t mode = DYSON_EQ_ENHANCED; mode <= DYSON_EQ_NEUTRAL; ++mode) {
		ui->on_dyson_eq();
		assert(zone[SP1_DYSON_EQ].value == mode && zone[SP1_DYSON_EQ].open && cli->get_dyson_eq() == mode);
	}
	cli->set_dyson_eq(DYSON_EQ_BASS_BOOST);
	assert(cli->get_dyson_eq() == DYSON_EQ_BASS_BOOST && !eq_refusals);

	// the lock alone changes nothing while our eq is off
	cli->set_bypass(true);
	memset(zone, 0, sizeof(zone));
	eq_resets = 0U;
	cli->set_dyson_eq_lock(true);
	cli->set_dyson_eq(DYSON_EQ_NEUTRAL);
	assert(zone[SP1_DYSON_EQ].sends == 1U && cli->get_dyson_eq() == DYSON_EQ_NEUTRAL && !eq_resets && !eq_refusals);

	// with it our eq turns the other one back, on an open link only
	cli->set_bypass(false);
	assert(eq_resets == 1U);
	assert(zone[SP1_DYSON_EQ].sends == 2U && zone[SP1_DYSON_EQ].value == DYSON_EQ_ENHANCED && !zone[SP1_DYSON_EQ].open);
	assert(cli->get_dyson_eq() == DYSON_EQ_ENHANCED);
	cli->set_dyson_eq(DYSON_EQ_BASS_BOOST);
	assert(zone[SP1_DYSON_EQ].sends == 2U && cli->get_dyson_eq() == DYSON_EQ_ENHANCED);
	zone_says(SP1_DYSON_EQ, DYSON_EQ_BASS_BOOST);
	assert(zone[SP1_DYSON_EQ].sends == 3U && zone[SP1_DYSON_EQ].value == DYSON_EQ_ENHANCED && cli->get_dyson_eq() == DYSON_EQ_ENHANCED);
	zone_says(SP1_DYSON_EQ, DYSON_EQ_ENHANCED);
	assert(zone[SP1_DYSON_EQ].sends == 3U && eq_refusals == 1U);
	ui->on_dyson_eq();
	assert(zone[SP1_DYSON_EQ].sends == 3U && eq_refusals == 2U);

	// it lets go at once, and takes hold at once while our eq is on
	cli->set_dyson_eq_lock(false);
	cli->set_dyson_eq(DYSON_EQ_BASS_BOOST);
	assert(zone[SP1_DYSON_EQ].sends == 4U && cli->get_dyson_eq() == DYSON_EQ_BASS_BOOST);
	cli->set_dyson_eq_lock(true);
	assert(zone[SP1_DYSON_EQ].sends == 5U && !zone[SP1_DYSON_EQ].open && cli->get_dyson_eq() == DYSON_EQ_ENHANCED);
}

static void eq_lock_boot(bool locked)
{
	set_defaults();
	stored.bypass = false;
	memset(stored.route_bypass, 0, sizeof(stored.route_bypass));
	stored_eq_lock = locked;
	boot();
	assert(!cli->get_bypass() && cli->get_dyson_eq_lock() == locked);
	assert(!eq_resets == !locked && !zone[SP1_DYSON_EQ].sends == !locked);
	cli->set_dyson_eq(DYSON_EQ_BASS_BOOST);
	assert(cli->get_dyson_eq() == (locked ? DYSON_EQ_ENHANCED : DYSON_EQ_BASS_BOOST));

	// flash waits for the end of the music
	computer_sounds = true;
	cli->set_dyson_eq_lock(!locked);
	polls(3U);
	assert(stored_eq_lock == locked);
	computer_sounds = false;
	polls(3U);
	assert(stored_eq_lock == !locked);

}
static void eq_lock_off(void) { eq_lock_boot(false); }
static void eq_lock_on(void) { eq_lock_boot(true); }

static void pass(unsigned n)
{
	while (n--) {
		const unsigned fed = feeds, polled = ui_polls;

		polls(1U);
		blocks(4U);
		assert(feeds > fed && ui_polls > polled);
	}
}

// loudest sample that leaves the speaker, analog gain included
static double at_speaker(void)
{
	double top = 0.0;

	for (unsigned i = 0; i < 2U * SP1_BLOCK_FRAMES; ++i) top = fmax(top, fabs((double)pcm[i]));
	return spk_on ? top * pow(10.0, (double)spk_db / 20.0) : 0.0;
}

// a new descriptor without a restart: the radio is left alone and what the phone plays is never louder on the way
static void usb_swap(uint8_t from, uint8_t to, bool phone)
{
	set_defaults();
	stored.usb_mode = from;
	stored.surround = usb_slot(from) & 7U;
	stored.vol_q8 = -6 * 256;
	boot();
	radio.state = CYBT_STATE_STREAMING;
	if (phone) to_phone();
	else to_computer(true);
	pass(200U);
	double usual = 0.0, top = 0.0;
	for (unsigned i = 0; i < 64U; ++i) {
		blocks(1U);
		usual = fmax(usual, at_speaker());
	}
	assert(usual > 1000.0 && bus_mode == from && usb_starts == 1U && !usb_stops);
	const unsigned cuts = radio_cuts, drops = phone_drops;
	const uint32_t start = now_ms;
	uint32_t still = 0U;

	assert(cli->set_usb_mode(to) == 0 && cli->get_usb_mode() == to);
	while (usb_starts == 1U) {
		assert(now_ms - start < 1000U);
		polls(1U);
		double here = 0.0;
		for (unsigned i = 0; i < 4U; ++i) {
			blocks(1U);
			here = fmax(here, at_speaker());
		}
		if (here < 0.05 * usual) still += 5U;
		top = fmax(top, here);
	}
	assert(usb_stops == 1U && cli_resets == 1U && bus_mode == to);
	// flash waits for the end of the music as for every other setting
	assert(stored.usb_mode == (phone ? from : to));
	assert(radio_cuts == cuts && phone_drops == drops);
	assert(usb_stopped_ms - start >= SP1_USB_SETTLE_MS && usb_started_ms - usb_stopped_ms >= SP1_USB_OFF_MS);
	assert(now_ms - start < SP1_USB_SETTLE_MS + SP1_USB_OFF_MS + 100U);
	if (!phone) to_computer(true);
	pass(200U);
	double end = 0.0;
	for (unsigned i = 0; i < 64U; ++i) {
		blocks(1U);
		end = fmax(end, at_speaker());
	}
	top = fmax(top, end);
	if (phone) assert(top < 1.05 * usual && fabs(end - usual) < 0.02 * usual && still >= 40U && still <= 150U);
	else assert(end > 0.5 * usual && end < 2.0 * usual);
	assert(usb_starts == 2U);
}

// over a headset that plays 200 ms late and takes a level 50 ms after it was sent
static void usb_swap_headset(uint8_t from, uint8_t to, bool phone)
{
	static double sent[40];
	uint8_t level;

	set_bt(true, -20.0f);
	record_cap = 0.0f;
	stored.usb_mode = from;
	stored.surround = usb_slot(from) & 7U;
	boot();
	headset_streams();
	polls(3U);
	if (phone) to_phone();
	else to_computer(true);
	phone_link = phone;
	pass(300U);
	level = headset_pct;
	answers_later = true;
	const unsigned cuts = radio_cuts;
	double usual = 0.0, end = 0.0, loud = 0.0;

	for (unsigned t = 0U; t < 600U; ++t) {
		if (t == 100U) assert(cli->set_usb_mode(to) == 0);
		if (!phone && usb_starts == 2U && !computer_sounds) to_computer(true);
		polls(1U);
		if (in_flight && now_ms - sent_at >= 50U && !rings) {
			level = headset_pct;
			radio_says(TOOK, level);
		}
		double top = 0.0;
		for (unsigned b = 0U; b < 4U; ++b) {
			blocks(1U);
			for (unsigned i = 0U; i < 2U * SP1_BLOCK_FRAMES; ++i) top = fmax(top, fabs((double)pcm[i]));
		}
		const double here = sent[t % 40U] * pow(10.0, ((double)level - 100.0) * 0.62 / 20.0);

		sent[t % 40U] = top;
		if (t >= 40U && t < 100U) usual = fmax(usual, here);
		loud = fmax(loud, here);
		if (t >= 550U) end = fmax(end, here);
		assert(ui->bt_output() && radio.state == CYBT_STATE_STREAMING && radio_cuts == cuts);
	}
	assert(usual > 0.0 && usb_starts == 2U && bus_mode == to);
	// the encoder ceiling costs plain stereo up to a decibel that a surround mode has to spare
	assert(!phone || fabs(end - usual) < 0.12 * usual);
	assert(loud < 1.05 * fmax(usual, end));
	assert(phone || (end > 0.5 * usual && end < 2.0 * usual));
}

static void usb_swaps(bool phone, void (*swap)(uint8_t from, uint8_t to, bool phone))
{
	for (uint8_t from = 0U; from < 4U; ++from) {
		for (uint8_t to = 0U; to < 4U; ++to) {
			if (to == from) continue;
			int status = 1;
			const pid_t child = fork();

			assert(child >= 0);
			if (!child) {
				alarm(60U);
				swap(from, to, phone);
				_exit(0);
			}
			assert(waitpid(child, &status, 0) == child && !status);
		}
	}
}
static void usb_swaps_phone(void) { usb_swaps(true, usb_swap); }
static void usb_swaps_computer(void) { usb_swaps(false, usb_swap); }
static void usb_swaps_relay(void) { usb_swaps(true, usb_swap_headset); }
static void usb_swaps_headset(void) { usb_swaps(false, usb_swap_headset); }

static void settle(void) { pass((SP1_USB_SETTLE_MS + SP1_USB_OFF_MS + 100U) / 5U); }

// fn and t1 go between 2.0 and the last slot, t1 alone walks the four slots
static void surround_slots(void)
{
	set_defaults();
	stored.spatial_mode = SP1_SPATIAL_APPLE;
	jack = true;
	boot();
	assert(!dot());
	ui->on_toggle_surround();
	assert(dot() == 2U);
	settle();
	assert(bus_mode == 2 && sp1_audio_get_atmos_layout() == SP1_LAYOUT_5_1_2 && now_heard() == SP1_SPATIAL_APPLE);
	// a mode change stays over a power cycle
	assert(stored.usb_mode == 2U && stored.surround == 2U && stored.spatial_mode == SP1_SPATIAL_APPLE);

	static const struct { uint8_t slot; int bus; } ring_of[] = { { 3U, 3 }, { 4U, 2 }, { 1U, 1 }, { 2U, 2 } };
	for (unsigned i = 0; i < 4U; ++i) {
		const unsigned was = usb_starts;

		(void)tap(3000U);
		assert(dot() == ring_of[i].slot && cli->get_surround() == ring_of[i].slot);
		settle();
		assert(bus_mode == ring_of[i].bus && usb_starts == was + 1U && stored.surround == ring_of[i].slot);
	}
	// quick taps from 5.1.2 past 7.1 to the other 5.1.2 leave the bus alone
	const unsigned was = usb_starts, stops = usb_stops;
	(void)tap(3000U);
	pass(20U);
	(void)tap(0U);
	assert(dot() == 4U);
	settle();
	assert(usb_starts == was && usb_stops == stops && bus_mode == 2 && stored.surround == 4U);
	// back in 2.0 the slot waits, even the one that shares its bus mode
	ui->on_toggle_surround();
	assert(dot() == 1U);
	settle();
	assert(bus_mode == 0 && stored.usb_mode == 0U && stored.surround == 4U);
	assert(tap(3000U) == SP1_LED_ACTIVE_PCT && sp1_audio_get_spatial_mode() == SP1_SPATIAL_DOLBY && cli->get_surround() == 4U);
	ui->on_toggle_surround();
	assert(dot() == 2U);
	settle();
	assert(bus_mode == 2 && stored.surround == 4U && now_heard() == SP1_SPATIAL_DOLBY);
	// one that is only picked in 2.0 starts nothing
	assert(cli->set_usb_mode(0U) == 0 && dot() == 1U);
	settle();
	const unsigned quiet = usb_starts;
	cli->set_surround(3U);
	settle();
	assert(usb_starts == quiet && stored.usb_mode == 0U && stored.surround == 3U);
	// a change of mind while the bus is off ends in the last choice
	ui->on_toggle_surround();
	while (bus_mode >= 0) pass(1U);
	cli->set_surround(1U);
	settle();
	settle();
	assert(bus_mode == 1 && stored.usb_mode == 1U && stored.surround == 1U && usb_starts == quiet + 1U);
	assert(!radio_cuts);
}

// slot 4 has distances of its own, the fader keeps the others
static void surround_custom(void)
{
	set_defaults();
	stored.usb_mode = 2U;
	jack = true;
	boot();
	to_computer(true);
	const heard_t mid = listen();
	const unsigned was = usb_starts;

	cli->set_surround(4U);
	assert(dot() == 4U);
	const heard_t custom = listen();
	assert(!same(custom, mid));
	ui->on_fader_change(0U, 1.0f);
	assert(same(custom, listen()));
	cli->set_atmos_mode(SP1_ATMOS_NEAR);
	assert(same(custom, listen()));
	cli->set_surround(2U);
	const heard_t far = listen();
	assert(!same(far, mid) && !same(far, custom));
	ui->on_fader_change(0U, 0.5f);
	assert(same(mid, listen()));
	cli->set_custom_dist(SP1_ATMOS_PAIR_FRONT, SP1_ATMOS_FAR);
	assert(same(mid, listen()));
	cli->set_surround(4U);
	assert(!same(custom, listen()));
	cli->set_custom_dist(SP1_ATMOS_PAIR_FRONT, SP1_ATMOS_NEAR);
	assert(same(custom, listen()));
	to_computer(false);
	settle();
	assert(stored.custom_dist == SP1_CUSTOM_DEFAULT && stored.surround == 4U && usb_starts == was && !usb_stops);
}

// a start that fails is tried again and never keeps the phone quiet
static void usb_retried(void)
{
	set_defaults();
	jack = true;
	boot();
	to_phone();
	assert(listen().l > 1000.0);
	start_errors = 2U;
	assert(cli->set_usb_mode(1U) == 0);
	settle();
	assert(usb_starts == 2U && bus_mode < 0 && listen().l > 1000.0);
	pass(410U);
	assert(usb_starts == 4U && bus_mode == 1 && usb_stops == 1U);
}

// the tap sees the music in stereo and through a bed at much the same level, and nothing while it is off
static void visual_levels(void)
{
	uint32_t seen[2];

	set_defaults();
	boot();
	assert(ui->get_visualizer());
	for (unsigned i = 0; i < 2U; ++i) {
		if (i) {
			assert(cli->set_usb_mode(3U) == 0);
			settle();
		}
		to_computer(true);
		(void)listen();
		(void)ui->take_visual();
		blocks(30U);
		seen[i] = ui->take_visual() >> 16 & 255U;
		assert(seen[i] > 150U && !ui->take_visual());
	}
	assert(abs((int)seen[0] - (int)seen[1]) < 32);
	cli->set_visualizer(false);
	blocks(30U);
	assert(!ui->get_visualizer() && !ui->take_visual());
	to_computer(false);
	polls(3U);
	assert(stored.visualizer_off);
}

static void check_side(sp1_bt_led_t *led, bool sweeps)
{
	uint8_t side[4];
	unsigned lit = 0U, passes = 0U;

	// over a whole pass each led has its turn, while it waits only the first one is lit and never changes
	for (unsigned ms = 0U; ms < 600U; ms += 20U) {
		assert(sp1_led_side(led, ui->bt_state(), ui->pair_pending(), ui->phone_pairing(), now_ms + ms, side));
		for (unsigned i = 0U; i < 4U; ++i) lit |= side[i] >= 90U ? 1U << i : 0U;
		passes += side[0] == SP1_LED_HALF_PCT && !side[1] && !side[2] && !side[3];
	}
	assert(sweeps ? lit == 15U : !lit && passes == 30U);
}

// both chords count before the controller runs: the radio comes on, the request waits and the leds do not pretend
static void pairing_waits(bool phone, bool booting)
{
	sp1_bt_led_t led = {0};
	uint8_t side[4];
	sp1_btn_state_t keys_down;
	const uint32_t want = phone ? SP1_BTN_PAIR_PHONE : SP1_BTN_PAIR;

	set_defaults();
	boot();
	assert(!ui->bt_output() && radio.state == CYBT_STATE_OFF && !ui->pair_pending());
	assert(!sp1_led_side(&led, ui->bt_state(), false, false, now_ms, side));
	// the other role may already have started the controller
	if (booting) {
		assert(cli->bt_role(!phone, SP1_BT_PAIR) == 0);
		if (phone) sp1_cybt_stop_find();
		else sp1_cybt_phone_drop();
		assert(radio.state == CYBT_STATE_BOOTING && !ui->pair_pending());
	}
	sp1_btn_init(&keys_down);
	unsigned fired = 0U;

	// a key only counts once all of them were up
	for (uint32_t t = 0U; t < 200U; t += 10U) assert(!sp1_btn_step(&keys_down, 0, 0, t >= 100U, now_ms - 200U + t));
	for (uint32_t t = 0U; t < 2600U; t += 10U) {
		const uint32_t ev = sp1_btn_step(&keys_down, phone ? 0 : 2048, phone ? 1380 : 0, true, now_ms + t);

		assert(!(ev & (SP1_BTN_PAIR | SP1_BTN_PAIR_PHONE) & ~want));
		if (!(ev & want)) continue;
		assert(t >= SP1_PAIR_MS - 100U && t < SP1_PAIR_MS + 100U);
		++fired;
		if (phone) ui->on_pair_phone();
		else ui->on_pair();
	}
	assert(fired == 1U && radio.state == CYBT_STATE_BOOTING && (phone ? wants_phone : wants_headset && ui->bt_output()));
	check_side(&led, false);
	// the main loop leaves it alone while the image loads
	polls(20U);
	check_side(&led, false);
	controller_up = true;
	radio.state = phone ? CYBT_STATE_IDLE : CYBT_STATE_SCANNING;
	assert(!ui->pair_pending());
	check_side(&led, true);

	// taking it back before the controller is up leaves nothing behind
	if (phone) assert(cli->bt_role(true, SP1_BT_OFF) == 0);
	else ui->on_output();
	if (booting) assert(cli->bt_role(!phone, SP1_BT_OFF) == 0);
	assert(radio.state == CYBT_STATE_OFF && !wants_headset && !wants_phone);
	if (phone) ui->on_pair_phone();
	else ui->on_pair();
	assert(ui->pair_pending());
	if (phone) assert(cli->bt_role(true, SP1_BT_OFF) == 0);
	else ui->on_output();
	assert(radio.state == CYBT_STATE_OFF && !ui->pair_pending());
	assert(!sp1_led_side(&led, ui->bt_state(), ui->pair_pending(), ui->phone_pairing(), now_ms + 5000U, side));
	if (phone) return;
	// a controller that never came up ends the bt output as well
	ui->on_pair();
	wants_headset = false;
	event = SP1_CYBT_GONE;
	polls(3U);
	assert(!ui->bt_output() && radio.state == CYBT_STATE_OFF);
}
// a +-1..3% headset quantization notice while our level is in flight must not arm g_crossed or echo
static void quantized_echo_no_loop(void)
{
	headset_on(true, 60U);
	answers_later = true;
	now_ms += SP1_DIAL_HOLD_MS;
	headset_sends = 0U;
	phone_vol_cb(60U, 50U);
	polls(1U);
	assert(headset_sends == 1U && g_bt_last_pct == 50U && unanswered);
	// headset reports quantized 49% before verdict arrives
	radio_says(TURN, 49U);
	polls(1U);
	assert(!g_crossed && g_bt_last_pct == 50U && headset_sends == 1U);
	// verdict arrives, zero extra set_absolute_volume sends
	answers_later = false;
	unanswered = in_flight = refused = false;
	vol_dirty = true;
	polls(5U);
	now_ms += SP1_DIAL_HOLD_MS + 100U;
	polls(5U);
	assert(!g_crossed && !g_bt_vol_tx_dirty && headset_sends == 1U);
}

static void pair_headset_off(void) { pairing_waits(false, false); }
static void pair_headset_booting(void) { pairing_waits(false, true); }
static void pair_phone_off(void) { pairing_waits(true, false); }
static void pair_phone_booting(void) { pairing_waits(true, true); }

int main(void)
{
	static const struct { const char *name; void (*run)(void); } cases[] = {
		{ "phone spatial, 2.0", stereo },
		{ "bed distance on the first fader", fader_distance },
		{ "phone spatial, 5.1", surround_51 },
		{ "phone spatial, 5.1.2", surround_512 },
		{ "phone spatial, 7.1", surround_71 },
		{ "one spatial choice in every usb mode", spatial_survives_usb_modes },
		{ "spatial set from the computer, 2.0", set_from_computer_20 },
		{ "spatial set from the computer, 5.1.2", set_from_computer_512 },
		{ "level for a replaced phone", phone_swap },
		{ "bt before a power cycle, no bond", bond_missing },
		{ "bt before a power cycle, no bond, headphones", bond_missing_plugged },
		{ "bt before a power cycle", power_cycle },
		{ "quieter than the cap", quieter_stays },
		{ "no bt before", other_output_stays },
		{ "headset gone for good", headset_gone },
		{ "power lost early, no bond", bond_missing_cut },
		{ "power lost early, power cycle", power_cycle_cut },
		{ "store fails twice", save_retried },
		{ "no codec", codec_missing },
		{ "headset picked after a fallback", headset_picked_again },
		{ "headset turn crosses a level", turn_crosses_level },
		{ "headset turn cancels a level", turn_cancels_level },
		{ "headset turn after the wait", turn_after_wait },
		{ "low commands, phone plays", low_commands_phone },
		{ "low commands, computer plays", low_commands_usb },
		{ "low commands, phone plays, 5.1.2", low_commands_phone_512 },
		{ "low commands, computer plays, 5.1.2", low_commands_512 },
		{ "first level, phone plays", first_level_phone },
		{ "first level, computer plays", first_level_usb },
		{ "first level, phone plays, 5.1.2", first_level_phone_512 },
		{ "new headset channel, phone plays", new_channel_phone },
		{ "new headset channel, computer plays", new_channel_usb },
		{ "notice after a verdict, phone plays", notice_after_verdict_phone },
		{ "notice after a verdict, computer plays", notice_after_verdict_usb },
		{ "phone shows the headset", phone_shows_headset },
		{ "level sent again", level_retried },
		{ "level without an answer", level_unanswered },
		{ "auto follows the phone, 2.0", auto_follows_phone },
		{ "auto follows the phone, 5.1.2", auto_follows_phone_512 },
		{ "headset commands, phone plays", small_steps_phone },
		{ "headset commands, computer plays", small_steps_usb },
		{ "loudness over bt settles at once", loudness_settles },
		{ "level on its way to the headset", level_in_flight },
		{ "a drag of the volume", levels_coalesce },
		{ "trim glides over bt", trim_glides },
		{ "phone sets the level before it plays", phone_sets_level_first },
		{ "phone opens with a level of zero", phone_opens_with_zero },
		{ "idle codec power", idle_codecs },
		{ "light saver", light_saver },
		{ "loudness toggles without a bump", loudness_toggles },
		{ "dyson controls", dyson_controls },
		{ "dyson eq lock, off at boot", eq_lock_off },
		{ "dyson eq lock, on at boot", eq_lock_on },
		{ "usb swap, phone plays", usb_swaps_phone },
		{ "usb swap, computer plays", usb_swaps_computer },
		{ "usb swap, phone over a headset", usb_swaps_relay },
		{ "usb swap, computer over a headset", usb_swaps_headset },
		{ "surround slots", surround_slots },
		{ "surround slot of its own distances", surround_custom },
		{ "usb start tried again", usb_retried },
		{ "visualizer levels", visual_levels },
		{ "headset chord, bt off", pair_headset_off },
		{ "headset chord, bt starts", pair_headset_booting },
		{ "phone chord, bt off", pair_phone_off },
		{ "phone chord, bt starts", pair_phone_booting },
		{ "quantized echo does not arm crossed", quantized_echo_no_loop },
	};
	unsigned failed = 0U;

	setvbuf(stdout, NULL, _IONBF, 0);
	for (unsigned i = 0; i < sizeof(cases) / sizeof(cases[0]); ++i) {
		const pid_t child = fork();
		int status = 1;

		assert(child >= 0);
		if (!child) {
			alarm(120U);
			cases[i].run();
			_exit(0);
		}
		if (waitpid(child, &status, 0) != child || status) ++failed;
		printf("%-40s %s\n", cases[i].name, status ? "FAIL" : "ok");
	}
	printf("PHONE INPUT AND USB SWAP TESTS: %s\n", failed ? "FAIL" : "PASS");
	return failed ? 1 : 0;
}
