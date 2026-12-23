#include "audio.h"
#include "controls.h"
#include "guard.h"
#include "peq.h"
#include "safety.h"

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
// outranks the work queue (2) and main (4), usbd and udc_nrf at coop 8 still get in
// at full load a slab block is always free and the wait below never blocks, sp1_guard_step covers that
#define SP1_AUDIO_PRIO        K_PRIO_PREEMPT(0)

static const struct device *const g_i2s = DEVICE_DT_GET(DT_NODELABEL(i2s0));

static struct sp1_dsp_pipeline g_dsp;
static sp1_spatial_state_t g_spatial;
static sp1_loudness_state_t g_loudness;
static sp1_input_t g_input;
static atomic_t g_active_mask;
static sp1_bed_t g_bed;
static sp1_stream_t g_stream;
#define g_atmos g_bed.renderer
static sp1_perf_t g_perf;

static sp1_dsp_pipeline_t g_design;
static sp1_mailbox_t g_mailbox;
static sp1_controls_t g_ctl;
static sp1_atmos_layout_t g_atmos_layout;
static atomic_t g_wr_idx;
static atomic_t g_rd_idx;
static atomic_t g_streaming;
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

static float atmos_room_scale_for(float strength)
{
	if (strength <= 1.0f) return 0.16667f + strength * (1.0f - 0.16667f);
	return 1.0f + (strength - 1.0f) * (2.40f - 1.0f);
}

static void publish_controls(void)
{
	float peak = g_ctl.bank.global_bypass ? 0.0f : g_ctl.bank.peak_db;
	float reserve = sp1_input_reserve(peak, &g_ctl.loud);
	if (reserve != g_ctl.reserve_db || !g_ctl.input_gain) {
		g_ctl.reserve_db = reserve;
		g_ctl.input_gain = powf(10.0f, -reserve * 0.05f);
	}
	sp1_controls_publish(&g_mailbox, &g_ctl);
}

// Cache the finite set of room coefficients before starting I2S
static struct {
	float g0, g1, g2, g3, damp, wet, dry;
} g_room[SP1_ATMOS_MODE_COUNT];
static struct { float db, gain; } g_lfe[SP1_ATMOS_TARGET_COUNT];

static void prepare_bed(void)
{
	for (unsigned i = 0; i < SP1_ATMOS_MODE_COUNT; ++i) {
		sp1_atmos_set_mode(&g_atmos, (sp1_atmos_binaural_mode_t)i);
		g_room[i].g0 = g_atmos.fdn_g0;
		g_room[i].g1 = g_atmos.fdn_g1;
		g_room[i].g2 = g_atmos.fdn_g2;
		g_room[i].g3 = g_atmos.fdn_g3;
		g_room[i].damp = g_atmos.fdn_damp_c;
		g_room[i].wet = g_atmos.room_wet;
		g_room[i].dry = g_atmos.dry_trim;
	}
	for (unsigned i = 0; i < SP1_ATMOS_TARGET_COUNT; ++i) {
		sp1_atmos_set_target(&g_atmos, (sp1_atmos_target_t)i);
		g_lfe[i].db = g_atmos.lfe_gain_db;
		g_lfe[i].gain = g_atmos.lfe_gain_lin;
	}
	unsigned mask = g_channels == 6 ? SP1_MASK_51 :
		g_atmos_layout == SP1_LAYOUT_7_1 ? SP1_MASK_71 : SP1_MASK_512;
	sp1_bed_init(&g_bed, g_channels, mask, 48000, g_channels == 6 ? 24 : 16, g_ctl.mode);
}

static void clear_bed_history(void)
{
	memset((uint8_t *)&g_atmos + offsetof(sp1_atmos_state_t, bq_lfe), 0,
	       sizeof(g_atmos) - offsetof(sp1_atmos_state_t, bq_lfe));
}

static void apply_bed(const sp1_controls_t *c)
{
	unsigned i = c->mode;
	if (g_atmos.mode != i || g_atmos.target != c->target) {
		g_atmos.xfade_arm = true;
		g_atmos.xfade_pos = 0;
	}
	if (g_atmos.mode != i) {
		if (i == SP1_ATMOS_OFF) clear_bed_history();
		g_atmos.mode = c->mode;
		g_atmos.fdn_g0 = g_room[i].g0;
		g_atmos.fdn_g1 = g_room[i].g1;
		g_atmos.fdn_g2 = g_room[i].g2;
		g_atmos.fdn_g3 = g_room[i].g3;
		g_atmos.fdn_damp_c = g_room[i].damp;
		g_atmos.room_wet = g_room[i].wet;
		g_atmos.dry_trim = g_room[i].dry;
	}
	if (g_atmos.target != c->target) {
		g_atmos.target = c->target;
		g_atmos.lfe_gain_db = g_lfe[c->target].db;
		g_atmos.lfe_gain_lin = g_lfe[c->target].gain;
		g_atmos.lfe_step = (g_atmos.lfe_gain_lin - g_atmos.lfe_current) / SP1_ATMOS_XFADE_FRAMES;
		g_atmos.lfe_remaining = SP1_ATMOS_XFADE_FRAMES;
	}
	memcpy(g_atmos.pair_dist, c->dist, sizeof(c->dist));
	sp1_atmos_set_room_scale(&g_atmos, atmos_room_scale_for(c->strength));
}

static void apply_input_gain(void)
{
	if (g_input.db < g_input.held_db && sp1_input_fading(&g_dsp, &g_spatial, &g_loudness)) return;
	g_input.held_db = g_input.db;
	g_input.target = g_mailbox.slots[g_mailbox.read].input_gain;
}

static void consume_controls(void)
{
	static uint32_t profile_id;
	const sp1_controls_t *c = sp1_controls_take(&g_mailbox);
	if (!c) return;
	if (profile_id != c->profile_id) {
		profile_id = c->profile_id;
		sp1_dsp_apply_peq_profile(&g_dsp, &c->bank);
	} else if (g_dsp.bypass_target != c->bank.global_bypass) {
		sp1_dsp_set_bypass(&g_dsp, c->bank.global_bypass);
	}
	sp1_apply_tone(&g_dsp, c);
	sp1_apply_loudness(&g_loudness, &c->loud);
	if (g_channels > 2) {
		apply_bed(c);
	} else {
		sp1_spatial_set_mode(&g_spatial, c->spatial);
		sp1_spatial_set_strength(&g_spatial, c->strength);
	}
	g_input.db = c->reserve_db;
	apply_input_gain();
	if (c->trim != g_dsp.digital_trim_target) {
		// The headset tops out at 100%; return the unused reserve before the limiter
		if (c->trim > 1.0f) {
			g_dsp.digital_trim_target = c->trim;
			g_dsp.digital_trim_rem = SP1_XFADE_FRAMES;
			g_dsp.digital_trim_step = (c->trim - g_dsp.digital_trim_cur) / SP1_XFADE_FRAMES;
		} else {
			sp1_dsp_set_digital_trim(&g_dsp, c->trim);
		}
	}
}

static void reset_input(void)
{
	sp1_asrc_reset(&g_dsp);
	atomic_set(&g_active_mask, 0);
	g_rate = (sp1_rate_t){0};
	g_stream.ready = 0;
	memset(g_stream.hold, 0, sizeof(g_stream.hold));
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

static void audio_thread_entry(void *a, void *b, void *c)
{
	ARG_UNUSED(a); ARG_UNUSED(b); ARG_UNUSED(c);
#if defined(__FPU_PRESENT) && (__FPU_PRESENT == 1) && defined(__FPU_USED) && (__FPU_USED == 1)
	__set_FPSCR(__get_FPSCR() | (1UL << 24));
#endif
	static float peq_in[SP1_BLOCK_FRAMES * 2U];
	atomic_val_t seen_gen = atomic_get(&g_stream_gen);
	bool was_streaming = false;
	bool primed = false;
	uint32_t consec_timeout = 0U, ok_blocks = 0U;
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

		bool streaming = atomic_get(&g_streaming) != 0;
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
		consume_controls();
		if (!streaming || !primed || fill < SP1_BLOCK_FRAMES) {
			memset(peq_in, 0, sizeof(peq_in));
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

			__DMB();
			atomic_set(&g_rd_idx, (atomic_val_t)((rd + (uint32_t)consumed) & SP1_RING_MASK));
			if (produced < SP1_BLOCK_FRAMES) {
				memset(&peq_in[produced * 2U], 0,
				       (SP1_BLOCK_FRAMES - produced) * 2U * sizeof(float));
			}
		}

		uint32_t t1 = dwt_now();
		sp1_input_trim(&g_input, peq_in, SP1_BLOCK_FRAMES);
		if (g_channels == 2) sp1_spatial_process_stereo_block(&g_spatial, peq_in, peq_in, SP1_BLOCK_FRAMES);
		uint32_t t2 = dwt_now();
		sp1_dsp_process_unified(&g_dsp, &g_loudness, peq_in, (int32_t *)blk, SP1_BLOCK_FRAMES);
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

int sp1_audio_init(unsigned mode)
{
	if (g_started) return -EALREADY;
	g_icode_ok = memcmp((const void *)0x00800000u, (const void *)0x20000000u, 64) == 0;
	g_channels = mode == 0 ? 2 : mode == 1 ? 6 : 8;
	g_atmos_layout = mode == 1 ? SP1_LAYOUT_5_1 : mode == 2 ? SP1_LAYOUT_5_1_2 : SP1_LAYOUT_7_1;
	NRF_TIMER2->BITMODE = TIMER_BITMODE_BITMODE_32Bit;
	NRF_TIMER2->PRESCALER = 0;
	NRF_TIMER2->TASKS_START = 1;
	// latch usb sof and i2s txptrupd directly in hardware via ppi
	NRF_PPI->CH[0].EEP = (uint32_t)&NRF_USBD->EVENTS_SOF;
	NRF_PPI->CH[0].TEP = (uint32_t)&NRF_TIMER2->TASKS_CAPTURE[2];
	NRF_PPI->CH[1].EEP = (uint32_t)&NRF_I2S->EVENTS_TXPTRUPD;
	NRF_PPI->CH[1].TEP = (uint32_t)&NRF_TIMER2->TASKS_CAPTURE[3];
	NRF_PPI->CHENSET = (1UL << 0) | (1UL << 1);
	sp1_dsp_init(&g_dsp);
	sp1_spatial_init(&g_spatial);
	sp1_dsp_init(&g_design);
	g_mailbox.write = 1;
	g_mailbox.read = 2;
	atomic_store(&g_mailbox.middle, 0);
	g_ctl.trim = g_ctl.strength = 1.0f;
	g_ctl.mode = SP1_ATMOS_MID;
	for (unsigned i = 0; i < SP1_ATMOS_PAIR_COUNT; ++i) g_ctl.dist[i] = SP1_ATMOS_MID;
	sp1_loudness_init(&g_ctl.loud, SP1_LOUDNESS_OFF, SP1_LOUDNESS_DEFAULT_REF_SPL_DB);
	g_loudness = g_ctl.loud;
	publish_controls();
	g_input = (sp1_input_t){g_ctl.input_gain, g_ctl.input_gain, g_ctl.reserve_db, g_ctl.reserve_db};
	sp1_atmos_init(&g_atmos);
	if (g_channels > 2) {
		prepare_bed();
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

void sp1_audio_set_spatial_mode(sp1_spatial_mode_t mode)
{
	if (g_channels > 2 || mode >= SP1_SPATIAL_MODE_COUNT) mode = SP1_SPATIAL_OFF;
	g_ctl.spatial = mode;
	publish_controls();
}

void sp1_audio_set_spatial_strength(float strength)
{
	if (!(strength >= 0.0f)) strength = 0.0f;
	else if (strength > 2.0f) strength = 2.0f;
	g_ctl.strength = strength;
	if (g_channels == 2) sp1_atmos_set_room_scale(&g_atmos, atmos_room_scale_for(strength));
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

void sp1_audio_set_peq_profile(const sp1_peq_profile_t *prof)
{
	if (!prof) return;
	sp1_prepare_profile(prof, &g_ctl.bank);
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

float sp1_audio_update_loudness_vol(float target_db)
{
	if (target_db != g_ctl.loud.volume_db) {
		sp1_loudness_update(&g_ctl.loud, target_db, NULL);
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
	g_ctl.mode = mode;
	if (g_channels == 2) sp1_atmos_set_mode(&g_atmos, mode);
	else publish_controls();
}

sp1_atmos_binaural_mode_t sp1_audio_get_atmos_mode(void) { return g_ctl.mode; }

void sp1_audio_set_atmos_target(sp1_atmos_target_t target)
{
	if ((unsigned)target >= SP1_ATMOS_TARGET_COUNT) target = SP1_ATMOS_TARGET_DOLBY;
	g_ctl.target = target;
	if (g_channels == 2) sp1_atmos_set_target(&g_atmos, target);
	else publish_controls();
}

sp1_atmos_target_t sp1_audio_get_atmos_target(void) { return g_ctl.target; }

void sp1_audio_set_atmos_pair_dist(sp1_atmos_pair_id_t pair, sp1_atmos_binaural_mode_t dist)
{
	if ((unsigned)pair >= SP1_ATMOS_PAIR_COUNT || (unsigned)dist >= SP1_ATMOS_MODE_COUNT) return;
	g_ctl.dist[pair] = dist;
	if (g_channels == 2) sp1_atmos_set_pair_dist(&g_atmos, pair, dist);
	else publish_controls();
}

sp1_atmos_binaural_mode_t sp1_audio_get_atmos_pair_dist(sp1_atmos_pair_id_t pair)
{
	if ((unsigned)pair >= SP1_ATMOS_PAIR_COUNT) return SP1_ATMOS_MID;
	return g_ctl.dist[pair];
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
