#include "audio.h"
#include "ahead.h"
#include "btdecode.h"
#include "controls.h"
#include "guard.h"
#include "nvs.h"
#include "peq.h"
#include "safety.h"
#include "visual.h"

#include <errno.h>
#include <string.h>
#include <zephyr/device.h>
#include <zephyr/drivers/i2s.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/atomic.h>
#include <cmsis_core.h>

#include "stream.h"
#include "headroom.h"

#include "rate.h"
#include "hot.h"
#include <nrfx.h>

bool g_icode_ok;
static unsigned g_channels;
static sp1_rate_t g_rate;
static uint32_t g_packet_tick;

static uint32_t timestamp(unsigned channel)
{
	NRF_TIMER2->TASKS_CAPTURE[channel] = 1;
	return NRF_TIMER2->CC[channel];
}

#define SP1_TARGET_FILL       256
#define SP1_I2S_BLOCKS        4U
#define SP1_I2S_PRIME_BLOCKS  2U
#define SP1_I2S_TIMEOUT_MS    20U
#define SP1_I2S_REINIT_THRESH 5U
#define SP1_BLOCK_BYTES       (SP1_BLOCK_FRAMES * 2U * sizeof(int32_t))
#define SP1_MAX_IN_PULL       (SP1_BLOCK_FRAMES + 4U)
#define SP1_AUDIO_STACK_SIZE  8192U
// 43 ms at the dither floor outlasts every filter tail and the 22 ms room of the dolby monitors
#define SP1_GATE_BLOCKS       32U
// blocks down and up again when the input changes, 5.3 ms each way
#define SP1_SWITCH_BLOCKS     4U
// 16 ms for a volume step over bt, about what the loudness filter and the reserve take
#define SP1_TRIM_BLOCKS       12U
// outranks the work queue (2) and main (4), usbd and udc_nrf at coop 8 still get in
// going cooperative would lock usb out for as long as a queue refill runs, up to 133 ms
// at full load a slab block is always free and the wait below never blocks, sp1_guard_step covers that
#define SP1_AUDIO_PRIO        K_PRIO_PREEMPT(0)

static const struct device *const g_i2s = DEVICE_DT_GET(DT_NODELABEL(i2s0));

static struct sp1_dsp_pipeline g_dsp;
static sp1_ahead_t g_ahead;
static sp1_program_t g_program;
static sp1_spatial_state_t g_spatial;
static sp1_loudness_state_t g_loudness;
static sp1_input_t g_input;
static float g_net;
static struct { float cur, step, goal, gain; unsigned left; } g_trim;
static atomic_t g_active_mask;
static sp1_bed_t g_bed;
static sp1_stream_t g_stream;
#define g_atmos g_bed.renderer
static sp1_perf_t g_perf;

static sp1_dsp_pipeline_t g_design;
static sp1_mailbox_t g_mailbox;
static sp1_controls_t g_ctl;
static float g_match_floor_db;
static float g_distance = 1.0f; // of the bed, 0 close to 2 far
static bool g_custom;           // pairs keep distances of their own, the bed stays at mid
static sp1_atmos_binaural_mode_t g_pair_dist[SP1_ATMOS_PAIR_COUNT];
static sp1_atmos_layout_t g_atmos_layout;
static atomic_t g_wr_idx;
static atomic_t g_rd_idx;
static atomic_t g_streaming;
static atomic_t g_want_bt;
static atomic_t g_silent;
static atomic_t g_visual_on;
static atomic_uint g_visual;
static atomic_t g_stream_gen;
static atomic_t g_underruns;
static atomic_t g_overruns;
static atomic_t g_i2s_restarts;
static atomic_t g_reinit_req;

K_MEM_SLAB_DEFINE_STATIC(g_i2s_tx_slab, SP1_BLOCK_BYTES, SP1_I2S_BLOCKS + 2U, 4);
K_THREAD_STACK_DEFINE(g_audio_stack, SP1_AUDIO_STACK_SIZE);
static K_MUTEX_DEFINE(g_codec_lock);
static bool g_restart_after_codec;
static struct k_thread g_audio_thread;
static bool g_started;
static uint32_t g_profile_id;
static uint32_t g_seed = 0x5EED1234U;

static inline uint32_t dwt_now(void)
{
#if defined(DWT_CTRL_CYCCNTENA_Msk)
	return DWT->CYCCNT;
#else
	return 0U;
#endif
}

static inline void perf_record(sp1_stage_cyc_t *st, uint32_t cyc)
{
	st->last = cyc;
	if (st->ema == 0U) st->ema = cyc;
	else st->ema += ((int32_t)cyc - (int32_t)st->ema) >> 4;
	if (cyc > st->peak) st->peak = cyc;
}

static uint32_t ring_fill_frames(void)
{
	return ((uint32_t)atomic_get(&g_wr_idx) - (uint32_t)atomic_get(&g_rd_idx)) & SP1_RING_MASK;
}

unsigned sp1_audio_channels(void) { return g_channels; }
uint32_t sp1_audio_activity(void) { return (uint32_t)atomic_get(&g_active_mask); }

static float g_vol_db; // of the listener, loudness may be set by another level

static float live_peak_db(void) { return g_ctl.bank.global_bypass ? 0.0f : g_ctl.bank.peak_db; }

static void publish_controls(void)
{
	float peak = live_peak_db();
	float base = sp1_input_reserve_with_floor(peak, g_match_floor_db, &g_ctl.loud);
	float reserve = base + sp1_tone_reserve(sp1_dsp_get_tone_target_peak_db(&g_design), base, g_vol_db);
	if (reserve != g_ctl.reserve_db || !g_ctl.input_gain) {
		g_ctl.reserve_db = reserve;
		g_ctl.input_gain = powf(10.0f, -reserve * 0.05f);
	}
	sp1_controls_publish(&g_mailbox, &g_ctl);
}

// the room is designed here, so the audio thread only copies it
static void set_distance(float distance)
{
	g_distance = distance;
	sp1_atmos_design_room(&g_ctl.room, g_ctl.target, g_custom ? 1.0f : g_distance, g_pair_dist);
	if (g_channels == 2) sp1_atmos_use_room(&g_atmos, &g_ctl.room);
}

static struct { float db, gain; } g_lfe[SP1_ATMOS_TARGET_COUNT];

static void prepare_bed(unsigned channels)
{
	for (unsigned i = 0; i < SP1_ATMOS_TARGET_COUNT; ++i) {
		sp1_atmos_set_target(&g_atmos, (sp1_atmos_target_t)i);
		g_lfe[i].db = g_atmos.lfe_gain_db;
		g_lfe[i].gain = g_atmos.lfe_gain_lin;
	}
	unsigned mask = channels == 6 ? SP1_MASK_51 :
		g_atmos_layout == SP1_LAYOUT_7_1 ? SP1_MASK_71 : SP1_MASK_512;
	sp1_bed_init(&g_bed, channels, mask, 48000, channels == 6 ? 24 : 16, g_ctl.mode);
}

static void clear_bed_history(void)
{
	sp1_zero((uint8_t *)&g_atmos + offsetof(sp1_atmos_state_t, bq_lfe),
		 sizeof(g_atmos) - offsetof(sp1_atmos_state_t, bq_lfe));
}

static void apply_bed(const sp1_controls_t *c, sp1_atmos_binaural_mode_t mode)
{
	if (g_atmos.mode != mode || g_atmos.target != c->target) {
		g_atmos.xfade_arm = true;
		g_atmos.xfade_pos = 0;
	}
	if (g_atmos.mode != mode) {
		if (mode == SP1_ATMOS_OFF) clear_bed_history();
		g_atmos.mode = mode;
	}
	if (g_atmos.target != c->target) {
		g_atmos.target = c->target;
		g_atmos.lfe_gain_db = g_lfe[c->target].db;
		g_atmos.lfe_gain_lin = g_lfe[c->target].gain;
		g_atmos.lfe_step = (g_atmos.lfe_gain_lin - g_atmos.lfe_current) / SP1_ATMOS_XFADE_FRAMES;
		g_atmos.lfe_remaining = SP1_ATMOS_XFADE_FRAMES;
	}
	sp1_atmos_use_room(&g_atmos, &c->room);
}

static void apply_input_gain(void)
{
	const sp1_controls_t *c = &g_mailbox.slots[g_mailbox.read];
	// a deferred profile still has the old bank playing, keep its headroom
	if (g_input.db < g_input.held_db &&
	    (g_profile_id != c->profile_id || sp1_input_fading(&g_dsp, &g_spatial, &g_loudness))) return;
	g_input.held_db = g_input.db;
	g_input.target = c->input_gain * g_program.gain;
}

// a zero xorshift state never moves, so the dithered kernel keeps its knee and adds exact zeros
static void set_dither(bool on)
{
	if (on == (g_dsp.rng_state != 0U)) return;
	g_dsp.rng_state = on ? g_seed : 0U;
	g_dsp.rng_prev = 0U;
}

// four bytes from the hardware rng, one per block, the fixed seed stays if none arrive
static void collect_seed(void)
{
	static unsigned got;
	if (got >= 4U || !NRF_RNG->EVENTS_VALRDY) return;
	NRF_RNG->EVENTS_VALRDY = 0;
	uint32_t seed = g_seed << 8 | (NRF_RNG->VALUE & 0xFFU);
	if (++got < 4U) {
		g_seed = seed;
		return;
	}
	NRF_RNG->TASKS_STOP = 1;
	if (!seed) return;
	g_seed = seed;
	if (g_dsp.rng_state) g_dsp.rng_state = seed;
}

static bool stereo_input(bool phone) { return phone || g_channels == 2; }

// the mono speaker folds binaural and upmix cues into comb notches, it gets the plain mix
static void apply_spatial(const sp1_controls_t *c)
{
	sp1_spatial_set_mode(&g_spatial, c->route == SP1_OUT_SPK ? SP1_SPATIAL_OFF : c->spatial);
	sp1_spatial_set_strength(&g_spatial, c->strength);
}

// next to a bed the stereo engine only works for the phone, and fades out once behind it
static void switch_spatial(bool phone)
{
	if (g_channels == 2) return;
	if (!phone) {
		sp1_spatial_set_mode(&g_spatial, SP1_SPATIAL_OFF);
		return;
	}
	g_spatial.last_l = g_spatial.last_r = 0.0f;
	apply_spatial(&g_mailbox.slots[g_mailbox.read]);
}

static void consume_controls(bool phone)
{
	const sp1_controls_t *c = sp1_controls_take(&g_mailbox);
	const sp1_controls_t *now = &g_mailbox.slots[g_mailbox.read];
	// a bed target fade runs the c renderer for a block, the peq crossfade waits for the next one
	const bool bed_fade = !stereo_input(phone) && (g_atmos.lfe_remaining || g_atmos.target != now->target);
	if (g_profile_id != now->profile_id) {
		if (!bed_fade) {
			g_profile_id = now->profile_id;
			sp1_dsp_apply_peq_profile(&g_dsp, &now->bank);
		}
	} else if (c && g_dsp.bypass_target != c->bank.global_bypass) {
		sp1_dsp_set_bypass(&g_dsp, c->bank.global_bypass);
	}
	if (!c) return;
	sp1_apply_tone(&g_dsp, c);
	sp1_apply_loudness(&g_loudness, &c->loud);
	if (g_channels > 2) apply_bed(c, c->route == SP1_OUT_SPK ? SP1_ATMOS_OFF : c->mode);
	if (stereo_input(phone)) apply_spatial(c);
	// bt requantizes to 16 bits, a 24-bit dither only adds noise there
	set_dither(c->route != SP1_OUT_BT_TX);
	g_ahead.ceiling = c->ceiling;
	if (c->adaptive != g_program.on) {
		sp1_program_init(&g_program);
		g_program.on = c->adaptive;
	}
	g_input.db = c->reserve_db;
	apply_input_gain();
}

// a step over bt meets the amp of the headset on its way, a mute, the first sound after one and the wired outputs do not wait
static float slew_trim(const sp1_controls_t *c)
{
	const bool jump = c->route != SP1_OUT_BT_TX || c->trim == 0.0f || g_dsp.digital_trim_cur == 0.0f || g_trim.gain == 0.0f;

	// a new reserve brings a trim that undoes it, only what is left of the two is a step
	if (!jump && c->input_gain != g_trim.gain) g_trim.cur *= g_trim.gain / c->input_gain;
	if (jump) {
		g_trim.cur = c->trim;
		g_trim.left = 0U;
	} else if (c->trim != g_trim.goal || c->input_gain != g_trim.gain) {
		g_trim.left = SP1_TRIM_BLOCKS;
		g_trim.step = (c->trim - g_trim.cur) / (float)SP1_TRIM_BLOCKS;
	}
	g_trim.goal = c->trim;
	g_trim.gain = c->input_gain;
	if (g_trim.left) g_trim.cur = --g_trim.left ? g_trim.cur + g_trim.step : g_trim.goal;
	return g_trim.cur;
}

static void follow_trim(void)
{
	const sp1_controls_t *c = &g_mailbox.slots[g_mailbox.read];
	const float trim = sp1_output_trim(&g_net, &g_input, c->input_gain * g_program.gain, slew_trim(c));

	if (trim == g_dsp.digital_trim_target) return;
	// The headset tops out at 100%; return the unused reserve before the limiter
	if (trim > 1.0f) {
		g_dsp.digital_trim_target = trim;
		g_dsp.digital_trim_rem = SP1_XFADE_FRAMES;
		g_dsp.digital_trim_step = (trim - g_dsp.digital_trim_cur) / SP1_XFADE_FRAMES;
	} else {
		sp1_dsp_set_digital_trim(&g_dsp, trim);
	}
}

static void reset_input(void)
{
	sp1_asrc_reset(&g_dsp);
	atomic_set(&g_active_mask, 0);
	g_rate = (sp1_rate_t){0};
	g_stream.ready = 0;
	sp1_program_restart(&g_program);
	sp1_zero(g_stream.hold, sizeof(g_stream.hold));
	if (g_channels > 2) {
		clear_bed_history();
		g_atmos.last_l = g_atmos.last_r = 0.0f;
		g_atmos.xfade_off_l = g_atmos.xfade_off_r = 0.0f;
		g_atmos.lfe_current = g_atmos.lfe_gain_lin;
		g_atmos.lfe_remaining = 0;
		g_atmos.xfade_arm = false;
		g_atmos.xfade_pos = SP1_ATMOS_XFADE_FRAMES;
	}
}

sp1_rx_result_t sp1_audio_usb_rx(const void *data, uint32_t bytes)
{
	if (!atomic_get(&g_streaming)) return SP1_RX_IDLE;
	if (!data || !sp1_valid_packet(g_channels, bytes)) return SP1_RX_REJECTED;
	const uint8_t *src = (const uint8_t *)data;
	const uint32_t frames = bytes / sp1_stride(g_channels);
	uint32_t wr = (uint32_t)atomic_get(&g_wr_idx);
	uint32_t rd = (uint32_t)atomic_get(&g_rd_idx);

	if (frames + SP1_ASRC_TAPS > ((rd - wr - 1U) & SP1_RING_MASK)) {
		atomic_inc(&g_overruns);
		return SP1_RX_REJECTED;
	}
	unsigned tick = timestamp(0);
	if (g_channels > 2) sp1_store_bed(&g_stream, wr, src, frames, sp1_stride(g_channels));
	else sp1_store_stereo(&g_stream, wr, src, frames);
	wr = (wr + frames) & SP1_RING_MASK;
	g_packet_tick = tick;
	__DMB();
	atomic_set(&g_wr_idx, (atomic_val_t)wr);
	return SP1_RX_ACCEPTED;
}

void sp1_audio_set_input(bool bt) { atomic_set(&g_want_bt, bt); }

bool sp1_audio_streaming(void) { return atomic_get(&g_streaming) != 0; }

void sp1_audio_set_streaming(bool on)
{
	if (!on) {
		atomic_inc(&g_stream_gen);
	}
	atomic_set(&g_streaming, on ? 1 : 0);
}

static int i2s_prime_and_start(void)
{
	// nrf52840 i2s_swidth_24bit in 32b dma words reads bits [23:0] lsb-aligned (zero shift)
	const struct i2s_config cfg = {
		.word_size = 24,
		.channels = 2,
		.format = I2S_FMT_DATA_FORMAT_I2S,
		.options = I2S_OPT_FRAME_CLK_TARGET | I2S_OPT_BIT_CLK_TARGET,
		.frame_clk_freq = SP1_SAMPLE_RATE_HZ,
		.mem_slab = &g_i2s_tx_slab,
		.block_size = SP1_BLOCK_BYTES,
		.timeout = SP1_I2S_TIMEOUT_MS,
	};
	int err = i2s_configure(g_i2s, I2S_DIR_TX, &cfg);
	if (err) return err;

	uint32_t primed = 0U;
	for (uint32_t i = 0U; i < SP1_I2S_PRIME_BLOCKS; i++) {
		void *blk = NULL;
		if (k_mem_slab_alloc(&g_i2s_tx_slab, &blk, K_MSEC(5)) != 0) break;
		memset(blk, 0, SP1_BLOCK_BYTES);
		if (i2s_write(g_i2s, blk, SP1_BLOCK_BYTES) != 0) {
			k_mem_slab_free(&g_i2s_tx_slab, blk);
			break;
		}
		primed++;
	}
	if (primed == 0U) {
		return -ENOMEM;
	}
	err = i2s_trigger(g_i2s, I2S_DIR_TX, I2S_TRIGGER_START);
	if (err != 0) {
		// drop so start failure frees primed blocks
		(void)i2s_trigger(g_i2s, I2S_DIR_TX, I2S_TRIGGER_DROP);
	}
	return err;
}

static int i2s_recover(bool *primed)
{
	(void)i2s_trigger(g_i2s, I2S_DIR_TX, I2S_TRIGGER_DROP);
	// wait for transfer_stopped isr to free last block
	k_msleep(2);
	for (uint32_t w = 2U; w < 20U && k_mem_slab_num_used_get(&g_i2s_tx_slab) != 0U; w += 2U) {
		k_msleep(2);
	}
	atomic_set(&g_rd_idx, atomic_get(&g_wr_idx));
	*primed = false;
	reset_input();
	atomic_inc(&g_i2s_restarts);
	return i2s_prime_and_start();
}

// phone audio is already at our rate, beds keep their eightfold scale
static size_t pull_phone(float *lr)
{
	const size_t got = sp1_btdecode_pull(lr, SP1_BLOCK_FRAMES);

	memset(lr + 2U * got, 0, (SP1_BLOCK_FRAMES - got) * 2U * sizeof(float));
	if (g_channels > 2) {
		for (size_t i = 0; i < 2U * got; ++i) lr[i] *= 0.125f;
	}
	return got;
}

static void ramp_block(float *lr, unsigned from, unsigned to)
{
	const float step = ((float)to - (float)from) / (float)(SP1_SWITCH_BLOCKS * SP1_BLOCK_FRAMES);
	float gain = (float)from / (float)SP1_SWITCH_BLOCKS;

	for (unsigned i = 0; i < SP1_BLOCK_FRAMES; ++i) {
		gain += step;
		lr[2 * i] *= gain;
		lr[2 * i + 1] *= gain;
	}
}

static bool dither_floor(const int32_t *x)
{
	uint32_t over = 0U;
	for (unsigned i = 0; i < 2U * SP1_BLOCK_FRAMES; ++i) over |= (uint32_t)(x[i] + 2) > 4U;
	return !over;
}

static void audio_thread_entry(void *a, void *b, void *c)
{
	ARG_UNUSED(a); ARG_UNUSED(b); ARG_UNUSED(c);
#if defined(__FPU_PRESENT) && (__FPU_PRESENT == 1) && defined(__FPU_USED) && (__FPU_USED == 1)
	__set_FPSCR(__get_FPSCR() | (1UL << 24));
#endif
	static float peq_in[SP1_BLOCK_FRAMES * 2U];
	atomic_val_t seen_gen = atomic_get(&g_stream_gen);
	bool was_streaming = false;
	bool primed = false, from_bt = false;
	unsigned channels = g_channels;
	sp1_visual_tap_t visual = {0};
	unsigned level = SP1_SWITCH_BLOCKS;
	uint32_t consec_timeout = 0U, ok_blocks = 0U, quiet = 0U;
	sp1_guard_t guard = {0};

	k_mutex_lock(&g_codec_lock, K_FOREVER);
	if (i2s_prime_and_start() != 0) {
		atomic_inc(&g_i2s_restarts);
		consec_timeout++;
		k_msleep(20);
	}
	k_mutex_unlock(&g_codec_lock);

	for (;;) {
		k_mutex_lock(&g_codec_lock, K_FOREVER);
		if (g_restart_after_codec) {
			g_restart_after_codec = false;
			consec_timeout = 0U;
			(void)i2s_recover(&primed);
		}
		void *blk = NULL;
		const uint32_t asked = timestamp(1);
		const int no_block = k_mem_slab_alloc(&g_i2s_tx_slab, &blk, K_MSEC(SP1_I2S_TIMEOUT_MS));
		const uint32_t woke = timestamp(1);

		if (no_block) {
			guard.busy = false;
			ok_blocks = 0;
			consec_timeout++;
			// only request codec reinit when clocks genuinely stop
			if (consec_timeout >= SP1_I2S_REINIT_THRESH) {
				consec_timeout = 0U;
				atomic_set(&g_reinit_req, 1);
			}
			if (i2s_recover(&primed) != 0) {
				k_msleep(20);
			}
			k_mutex_unlock(&g_codec_lock);
			continue;
		}
		if (++ok_blocks > SP1_I2S_BLOCKS + 2U) consec_timeout = 0;

		const bool want_bt = atomic_get(&g_want_bt) != 0;
		if (want_bt != from_bt && level == 0U) {
			if (from_bt) sp1_btdecode_leave();
			from_bt = want_bt;
			atomic_set(&g_rd_idx, atomic_get(&g_wr_idx));
			primed = false;
			reset_input();
			switch_spatial(from_bt);
		}
		if (channels != g_channels) {
			channels = g_channels;
			switch_spatial(from_bt);
		}
		bool streaming = !from_bt && atomic_get(&g_streaming) != 0;
		atomic_val_t cur_gen = atomic_get(&g_stream_gen);
		if (cur_gen != seen_gen || (was_streaming && !streaming)) {
			seen_gen = cur_gen;
			atomic_set(&g_rd_idx, atomic_get(&g_wr_idx));
			primed = false;
			reset_input();
		}
		was_streaming = streaming;

		uint32_t t_blk = dwt_now();
		uint32_t c_asrc = 0U;
		unsigned key = irq_lock();
		uint32_t wr = (uint32_t)atomic_get(&g_wr_idx);
		uint32_t age = timestamp(1) - g_packet_tick;
		irq_unlock(key);
		uint32_t rd = (uint32_t)atomic_get(&g_rd_idx);
		uint32_t fill = (wr - rd) & SP1_RING_MASK;

		if (streaming && !primed && (int32_t)fill >= SP1_TARGET_FILL) {
			memset(sp1_history(&g_stream, rd), 0, 8 * SP1_ASRC_TAPS);
			if (rd < SP1_ASRC_TAPS) memset(g_stream.ring, 0, 8 * rd);
			else if (rd < 2 * SP1_ASRC_TAPS + SP1_PULL)
				sp1_publish(&g_stream, rd - SP1_ASRC_TAPS, SP1_ASRC_TAPS);
			primed = true;
		}
		collect_seed();
		consume_controls(from_bt);
		// once the tails sit at the dither floor an idle link gets digital silence without running the chain
		const bool busy = sp1_input_fading(&g_dsp, &g_spatial, &g_loudness) || g_dsp.tone_fade ||
				  g_dsp.digital_trim_rem || g_dsp.queued || g_input.current != g_input.target ||
				  g_dsp.digital_trim_target != g_mailbox.slots[g_mailbox.read].trim;
		bool live = false;
		if (from_bt) {
			const uint32_t t0 = dwt_now();
			live = pull_phone(peq_in) != 0U;
			c_asrc = dwt_now() - t0;
			// the computer may keep sending, it must not find a full ring
			atomic_set(&g_rd_idx, atomic_get(&g_wr_idx));
			if (!live && !busy && quiet >= SP1_GATE_BLOCKS) sp1_zero(blk, SP1_BLOCK_BYTES);
		} else if (!streaming && !busy && quiet >= SP1_GATE_BLOCKS) {
			sp1_zero(blk, SP1_BLOCK_BYTES);
		} else if (!streaming || !primed || fill < SP1_BLOCK_FRAMES) {
			sp1_zero(peq_in, sizeof(peq_in));
			if (streaming && primed) {
				atomic_inc(&g_underruns);
				reset_input();
				primed = false;
			}
		} else {
			sp1_asrc_set_ratio_q32(&g_dsp, sp1_rate_step(&g_rate, fill, g_dsp.asrc_phase_q32, age));
			uint32_t avail = (fill > SP1_MAX_IN_PULL) ? SP1_MAX_IN_PULL : fill;
			size_t consumed = 0U;
			uint32_t t0 = dwt_now();
			if (g_channels > 2) {
				atomic_set(&g_active_mask, (atomic_val_t)sp1_stage_bed(&g_stream, &g_bed, rd, avail));
				perf_record(&g_perf.atmos, dwt_now() - t0);
				t0 = dwt_now();
			}
			size_t produced = SP1_ICODE(sp1_asrc_process_q31)(&g_dsp, sp1_history(&g_stream, rd), avail,
									  peq_in, SP1_BLOCK_FRAMES, &consumed);
			if (g_channels > 2) g_stream.ready -= consumed;
			c_asrc = dwt_now() - t0;

			live = true;
			__DMB();
			atomic_set(&g_rd_idx, (atomic_val_t)((rd + (uint32_t)consumed) & SP1_RING_MASK));
			if (produced < SP1_BLOCK_FRAMES) {
				memset(&peq_in[produced * 2U], 0,
				       (SP1_BLOCK_FRAMES - produced) * 2U * sizeof(float));
			}
		}

		uint32_t t1 = dwt_now(), t2 = t1;
		// silence needs no ramp down, a new input ramps up with its first sound
		const unsigned next = want_bt != from_bt || atomic_get(&g_silent) ? (live && level ? level - 1U : 0U) :
				      live && level < SP1_SWITCH_BLOCKS ? level + 1U : level;
		if (live && (level != SP1_SWITCH_BLOCKS || next != level)) ramp_block(peq_in, level, next);
		level = next;
		const bool active = streaming || (from_bt && live);
		// ahead of volume and eq
		if (live && atomic_get(&g_visual_on))
			sp1_visual_post(&g_visual, sp1_visual_measure(&visual, peq_in, SP1_BLOCK_FRAMES,
								      g_channels > 2 ? 64.0f : 1.0f));
		if (active || busy || quiet < SP1_GATE_BLOCKS) {
			if (g_program.on && active && live &&
			    sp1_program_update(&g_program, peq_in, g_channels > 2 ? 8.0f : 1.0f)) apply_input_gain();
			sp1_input_trim(&g_input, peq_in, SP1_BLOCK_FRAMES);
			follow_trim();
			if (stereo_input(from_bt) || g_spatial.xfade_pos < SP1_SPATIAL_XFADE_FRAMES)
				sp1_spatial_process_stereo_block(&g_spatial, peq_in, peq_in, SP1_BLOCK_FRAMES);
			t2 = dwt_now();
			sp1_dsp_process_unified(&g_dsp, &g_loudness, peq_in, (int32_t *)blk, SP1_BLOCK_FRAMES);
			quiet = active || busy || !dither_floor(blk) ? 0U : quiet + 1U;
		}
		if (g_input.held_db != g_input.db) apply_input_gain();
		uint32_t t4 = dwt_now();
		perf_record(&g_perf.asrc, c_asrc);
		perf_record(&g_perf.spatial, t2 - t1);
		perf_record(&g_perf.loudness, 0U);
		perf_record(&g_perf.peq, t4 - t2);
		perf_record(&g_perf.total, t4 - t_blk);
		g_perf.blocks++;

		if (i2s_write(g_i2s, blk, SP1_BLOCK_BYTES) != 0) {
			k_mem_slab_free(&g_i2s_tx_slab, blk);
			guard.busy = false;
			// never trigger codec reinit on tx underrun from dsp overload
			if (i2s_recover(&primed) != 0) {
				k_msleep(20);
			}
		}
		k_mutex_unlock(&g_codec_lock);
		// sleep, a yield would not reach the lower priorities that feed the watchdog
		if (sp1_guard_step(&guard, woke - asked, woke)) k_msleep(1);
	}
}

static unsigned mode_channels(unsigned mode) { return mode == 0 ? 2 : mode == 1 ? 6 : 8; }
static sp1_atmos_layout_t mode_layout(unsigned mode)
{
	return mode == 1 ? SP1_LAYOUT_5_1 : mode == 2 ? SP1_LAYOUT_5_1_2 : SP1_LAYOUT_7_1;
}

int sp1_audio_init(unsigned mode)
{
	if (g_started) return -EALREADY;
	g_icode_ok = memcmp((const void *)0x00800000u, (const void *)0x20000000u, 64) == 0;
	g_channels = mode_channels(mode);
	g_atmos_layout = mode_layout(mode);
	NRF_TIMER2->BITMODE = TIMER_BITMODE_BITMODE_32Bit;
	NRF_TIMER2->PRESCALER = 0;
	NRF_TIMER2->TASKS_START = 1;
	// latch usb sof and i2s txptrupd directly in hardware via ppi
	NRF_PPI->CH[0].EEP = (uint32_t)&NRF_USBD->EVENTS_SOF;
	NRF_PPI->CH[0].TEP = (uint32_t)&NRF_TIMER2->TASKS_CAPTURE[2];
	NRF_PPI->CH[1].EEP = (uint32_t)&NRF_I2S->EVENTS_TXPTRUPD;
	NRF_PPI->CH[1].TEP = (uint32_t)&NRF_TIMER2->TASKS_CAPTURE[3];
	NRF_PPI->CHENSET = (1UL << 0) | (1UL << 1);
	NRF_RNG->CONFIG = RNG_CONFIG_DERCEN_Msk;
	NRF_RNG->EVENTS_VALRDY = 0;
	NRF_RNG->TASKS_START = 1;
	sp1_dsp_init(&g_dsp);
	sp1_ahead_init(&g_ahead);
	g_dsp.ahead = &g_ahead;
	sp1_program_init(&g_program);
	sp1_spatial_init(&g_spatial);
	sp1_dsp_init(&g_design);
	g_mailbox.write = 1;
	g_mailbox.read = 2;
	atomic_store(&g_mailbox.middle, 0);
	g_ctl.trim = g_ctl.strength = 1.0f;
	g_ctl.ceiling = SP1_AHEAD_CEILING;
	g_ctl.mode = SP1_ATMOS_MID;
	for (unsigned i = 0; i < SP1_ATMOS_PAIR_COUNT; ++i) g_pair_dist[i] = SP1_ATMOS_MID;
	sp1_loudness_init(&g_ctl.loud, SP1_LOUDNESS_OFF, SP1_LOUDNESS_DEFAULT_REF_SPL_DB);
	g_loudness = g_ctl.loud;
	sp1_atmos_init(&g_atmos);
	set_distance(1.0f);
	publish_controls();
	g_input = (sp1_input_t){g_ctl.input_gain, g_ctl.input_gain, g_ctl.reserve_db, g_ctl.reserve_db};
	if (g_channels > 2) {
		prepare_bed(g_channels);
	} else {
		sp1_atmos_set_layout(&g_atmos, g_atmos_layout);
	}
	reset_input();
	memset(&g_perf, 0, sizeof(g_perf));
	if (!device_is_ready(g_i2s)) return -ENODEV;
	if (!g_started) {
		k_thread_create(&g_audio_thread, g_audio_stack,
				K_THREAD_STACK_SIZEOF(g_audio_stack),
				audio_thread_entry, NULL, NULL, NULL,
				SP1_AUDIO_PRIO, 0, K_NO_WAIT);
		k_thread_name_set(&g_audio_thread, "sp1audio");
		g_started = true;
	}
	return 0;
}

void sp1_audio_set_hold(bool on) { atomic_set(&g_silent, on); }

void sp1_audio_set_usb_mode(unsigned mode)
{
	const unsigned channels = mode_channels(mode);

	sp1_audio_set_streaming(false);
	// as stereo the audio thread leaves the bed alone, designing one takes longer than its queue lasts
	k_mutex_lock(&g_codec_lock, K_FOREVER);
	g_channels = 2;
	k_mutex_unlock(&g_codec_lock);
	g_atmos_layout = mode_layout(mode);
	if (channels > 2) prepare_bed(channels);
	else sp1_atmos_set_layout(&g_atmos, g_atmos_layout);
	k_mutex_lock(&g_codec_lock, K_FOREVER);
	g_channels = channels;
	atomic_inc(&g_stream_gen);
	publish_controls();
	k_mutex_unlock(&g_codec_lock);
}

void sp1_audio_set_visual(bool on) { atomic_set(&g_visual_on, on); }
uint32_t sp1_audio_take_visual(void) { return atomic_exchange_explicit(&g_visual, 0U, memory_order_relaxed); }

void sp1_audio_get_perf(sp1_perf_t *out)
{
	unsigned key = irq_lock();
	*out = g_perf;
	irq_unlock(key);
}

void sp1_audio_reset_perf(void)
{
	unsigned key = irq_lock();
	memset(&g_perf, 0, sizeof(g_perf));
	irq_unlock(key);
}

void sp1_audio_set_route(uint8_t route)
{
	if (route == g_ctl.route) return;
	g_ctl.route = route;
	publish_controls();
}

void sp1_audio_set_spatial_mode(sp1_spatial_mode_t mode)
{
	if (mode >= SP1_SPATIAL_MODE_COUNT) mode = SP1_SPATIAL_OFF;
	g_ctl.spatial = mode;
	publish_controls();
}

void sp1_audio_set_spatial_strength(float strength)
{
	if (!(strength >= 0.0f)) strength = 0.0f;
	else if (strength > 2.0f) strength = 2.0f;
	if (stereo_input(atomic_get(&g_want_bt) != 0)) {
		g_ctl.strength = strength;
	} else {
		// the fader takes over from a fixed near or far
		if (g_ctl.mode != SP1_ATMOS_OFF && !g_custom) g_ctl.mode = SP1_ATMOS_MID;
		set_distance(strength);
	}
	publish_controls();
}

float sp1_audio_reserve_db(void)
{
	return g_ctl.reserve_db + (g_channels > 2 ? SP1_BED_RESERVE_DB : 0.0f);
}

void sp1_audio_set_tone_db(uint8_t idx, float gain_db)
{
	if (idx >= 3) return;
	sp1_dsp_set_tone_db(&g_design, idx, gain_db);
	if (g_ctl.tone_db[idx] == g_design.target_tone_db[idx]) return;
	g_ctl.tone_db[idx] = g_design.target_tone_db[idx];
	g_ctl.tone[idx] = g_design.target_tone_bq[idx];
	g_ctl.mask[idx] = g_design.tone_active_mask[idx];
	publish_controls();
}

bool sp1_audio_set_match_floor(float floor_db, const sp1_peq_profile_t *active)
{
	floor_db = sp1_clamp_floor(floor_db);
	if (floor_db == g_match_floor_db) return false;
	g_match_floor_db = floor_db;
	if (active) {
		sp1_prepare_profile_with_floor(active, g_match_floor_db, &g_ctl.bank);
		++g_ctl.profile_id;
	}
	publish_controls();
	return true;
}

void sp1_audio_set_peq_profile(const sp1_peq_profile_t *prof)
{
	if (!prof) return;
	sp1_prepare_profile_with_floor(prof, g_match_floor_db, &g_ctl.bank);
	++g_ctl.profile_id;
	publish_controls();
}

void sp1_audio_set_bypass(bool bypass)
{
	g_ctl.bank.global_bypass = bypass;
	publish_controls();
}

void sp1_audio_set_digital_trim(float linear_gain)
{
	if (!isfinite(linear_gain) || linear_gain < 0.0f) linear_gain = 0.0f;
	if (linear_gain == g_ctl.trim) return;
	g_ctl.trim = linear_gain;
	publish_controls();
}

void sp1_audio_set_ceiling(float linear)
{
	if (linear == g_ctl.ceiling) return;
	g_ctl.ceiling = linear;
	publish_controls();
}

void sp1_audio_set_adaptive(bool on)
{
	if (on == g_ctl.adaptive) return;
	g_ctl.adaptive = on;
	publish_controls();
}

bool sp1_audio_get_adaptive(void) { return g_ctl.adaptive; }
float sp1_audio_program_gain_db(void) { return g_program.gain_db; }

sp1_spatial_mode_t sp1_audio_get_spatial_mode(void) { return g_ctl.spatial; }

const char *sp1_spatial_mode_name(sp1_spatial_mode_t mode)
{
	switch (mode) {
	case SP1_SPATIAL_OFF:       return "OFF";
	case SP1_SPATIAL_CROSSFEED: return "CROSSFEED";
	case SP1_SPATIAL_APPLE:     return "APPLE";
	case SP1_SPATIAL_DOLBY:     return "DOLBY";
	default:                    return "OFF";
	}
}

void sp1_audio_set_loudness_mode(sp1_loudness_mode_t mode)
{
	sp1_loudness_set_mode(&g_ctl.loud, mode);
	publish_controls();
}

sp1_loudness_mode_t sp1_audio_get_loudness_mode(void) { return (sp1_loudness_mode_t)g_ctl.loud.mode; }

void sp1_audio_set_loudness_ref_spl(float ref_spl_db)
{
	sp1_loudness_set_ref_spl(&g_ctl.loud, ref_spl_db);
	publish_controls();
}

float sp1_audio_get_loudness_ref_spl(void) { return g_ctl.loud.ref_spl_db; }

float sp1_audio_update_loudness_vol(float target_db, bool bt)
{
	const float level_db = sp1_loudness_level_db(target_db, sp1_base_reserve(live_peak_db(), g_match_floor_db), bt);

	if (fminf(0.0f, target_db) != g_vol_db || level_db != g_ctl.loud.volume_db) {
		g_vol_db = fminf(0.0f, target_db);
		sp1_loudness_update(&g_ctl.loud, level_db, NULL);
		publish_controls();
	}
	return g_ctl.loud.makeup_preamp_db;
}

void sp1_audio_stop(void)
{
	if (!g_started) return;
	k_mutex_lock(&g_codec_lock, K_FOREVER);
	k_thread_abort(&g_audio_thread);
	(void)i2s_trigger(g_i2s, I2S_DIR_TX, I2S_TRIGGER_DROP);
	g_started = false;
	k_mutex_unlock(&g_codec_lock);
}

bool sp1_audio_begin_reinit(void)
{
	if (!atomic_cas(&g_reinit_req, 1, 0)) return false;
	k_mutex_lock(&g_codec_lock, K_FOREVER);
	(void)i2s_trigger(g_i2s, I2S_DIR_TX, I2S_TRIGGER_DROP);
	return true;
}

void sp1_audio_end_reinit(void)
{
	g_restart_after_codec = true;
	k_mutex_unlock(&g_codec_lock);
}

const char *sp1_loudness_mode_name(sp1_loudness_mode_t mode)
{
	switch (mode) {
	case SP1_LOUDNESS_OFF:   return "OFF";
	case SP1_LOUDNESS_APPLE: return "APPLE";
	case SP1_LOUDNESS_FULL:  return "FULL";
	default:                 return "OFF";
	}
}

void sp1_audio_set_atmos_mode(sp1_atmos_binaural_mode_t mode)
{
	if ((unsigned)mode >= SP1_ATMOS_MODE_COUNT) mode = SP1_ATMOS_OFF;
	if (g_custom && mode != SP1_ATMOS_OFF) mode = SP1_ATMOS_MID;
	const bool fixed = g_ctl.mode == SP1_ATMOS_NEAR || g_ctl.mode == SP1_ATMOS_FAR;

	// mid leaves the distance to the fader, it only takes back a fixed near or far
	if (mode == SP1_ATMOS_NEAR || mode == SP1_ATMOS_FAR || (mode == SP1_ATMOS_MID && fixed))
		set_distance((float)mode - (float)SP1_ATMOS_NEAR);
	g_ctl.mode = mode;
	if (g_channels == 2) {
		sp1_atmos_set_mode(&g_atmos, mode);
		sp1_atmos_use_room(&g_atmos, &g_ctl.room);
	} else {
		publish_controls();
	}
}

sp1_atmos_binaural_mode_t sp1_audio_get_atmos_mode(void) { return g_ctl.mode; }

void sp1_audio_set_atmos_target(sp1_atmos_target_t target)
{
	if ((unsigned)target >= SP1_ATMOS_TARGET_COUNT) target = SP1_ATMOS_TARGET_DOLBY;
	g_ctl.target = target;
	if (g_channels == 2) sp1_atmos_set_target(&g_atmos, target);
	// each target has its own room
	set_distance(g_distance);
	if (g_channels > 2) publish_controls();
}

sp1_atmos_target_t sp1_audio_get_atmos_target(void) { return g_ctl.target; }

void sp1_audio_set_atmos_custom(const sp1_atmos_binaural_mode_t dist[SP1_ATMOS_PAIR_COUNT])
{
	g_custom = dist != NULL;
	for (unsigned i = 0; i < SP1_ATMOS_PAIR_COUNT; ++i) g_pair_dist[i] = dist ? dist[i] : SP1_ATMOS_MID;
	if (g_custom && (g_ctl.mode == SP1_ATMOS_NEAR || g_ctl.mode == SP1_ATMOS_FAR)) g_ctl.mode = SP1_ATMOS_MID;
	set_distance(g_distance);
	if (g_channels > 2) publish_controls();
}

const char *sp1_atmos_target_name(sp1_atmos_target_t target)
{
	return target == SP1_ATMOS_TARGET_APPLE ? "apple" : "dolby";
}

void sp1_audio_set_atmos_layout(sp1_atmos_layout_t layout)
{
	if (g_channels > 2 || layout >= SP1_LAYOUT_COUNT) return;
	g_atmos_layout = layout;
	sp1_atmos_set_layout(&g_atmos, layout);
}

sp1_atmos_layout_t sp1_audio_get_atmos_layout(void) { return g_atmos_layout; }

const char *sp1_atmos_mode_name(sp1_atmos_binaural_mode_t mode)
{
	switch (mode) {
	case SP1_ATMOS_OFF:  return "OFF";
	case SP1_ATMOS_NEAR: return "NEAR";
	case SP1_ATMOS_MID:  return "MID";
	case SP1_ATMOS_FAR:  return "FAR";
	default:             return "OFF";
	}
}

const char *sp1_atmos_layout_name(sp1_atmos_layout_t layout)
{
	switch (layout) {
	case SP1_LAYOUT_5_1:   return "5.1";
	case SP1_LAYOUT_7_1:   return "7.1";
	case SP1_LAYOUT_5_1_2: return "5.1.2";
	default:               return "7.1";
	}
}

uint32_t sp1_audio_atmos_selftest_cycles(void)
{
	static int16_t in_8ch[SP1_BLOCK_FRAMES * 8U];
	static float out_lr[SP1_BLOCK_FRAMES * 2U];
	if (g_channels > 2 || atomic_get(&g_streaming)) return 0;
	memset(in_8ch, 0, sizeof(in_8ch));
	in_8ch[0] = 8192;
	uint32_t t0 = dwt_now();
	sp1_atmos_process_i16_to_stereo(&g_atmos, in_8ch, out_lr, SP1_BLOCK_FRAMES);
	uint32_t cyc = dwt_now() - t0;
	perf_record(&g_perf.atmos, cyc);
	return cyc;
}

uint32_t sp1_audio_ring_fill(void) { return ring_fill_frames(); }
uint32_t sp1_audio_underruns(void) { return (uint32_t)atomic_get(&g_underruns); }
uint32_t sp1_audio_overruns(void) { return (uint32_t)atomic_get(&g_overruns); }
uint32_t sp1_audio_i2s_restarts(void) { return (uint32_t)atomic_get(&g_i2s_restarts); }
bool sp1_audio_icode_ok(void) { return g_icode_ok; }

size_t sp1_audio_stack_unused(void)
{
	size_t unused = 0U;

	if (!g_started || k_thread_stack_space_get(&g_audio_thread, &unused) != 0) {
		return 0U;
	}
	return unused;
}
