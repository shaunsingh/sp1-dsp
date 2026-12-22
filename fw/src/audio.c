#include "audio.h"
#include "peq.h"
#include "safety.h"

#include <errno.h>
#include <string.h>
#include <zephyr/device.h>
#include <zephyr/drivers/i2s.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/atomic.h>
#include <cmsis_core.h>

#define SP1_RING_FRAMES       1024U
#define SP1_RING_MASK         (SP1_RING_FRAMES - 1U)
#define SP1_TARGET_FILL       256.0f
#define SP1_I2S_BLOCKS        4U
#define SP1_I2S_TIMEOUT_MS    20U
#define SP1_BLOCK_BYTES       (SP1_BLOCK_FRAMES * 2U * sizeof(int32_t))
#define SP1_MAX_IN_PULL       (SP1_BLOCK_FRAMES + 4U)
#define SP1_USB_FRAME_BYTES   6U
#define SP1_AUDIO_STACK_SIZE  3072U
#define SP1_AUDIO_PRIO        K_PRIO_PREEMPT(1)

static const struct device *const g_i2s = DEVICE_DT_GET(DT_NODELABEL(i2s0));

static struct sp1_dsp_pipeline g_dsp;
static sp1_spatial_state_t g_spatial;
static sp1_loudness_state_t g_loudness;
static sp1_atmos_state_t g_atmos;
static sp1_perf_t g_perf;

static sp1_spatial_mode_t g_spatial_mode = SP1_SPATIAL_OFF;
static sp1_loudness_mode_t g_loudness_mode = SP1_LOUDNESS_OFF;
static float g_loudness_ref_spl = SP1_LOUDNESS_DEFAULT_REF_SPL_DB;
static sp1_atmos_binaural_mode_t g_atmos_mode = SP1_ATMOS_MID;
static sp1_atmos_layout_t g_atmos_layout = SP1_LAYOUT_7_1;

static float g_ring[SP1_RING_FRAMES * 2U] __aligned(4);
static atomic_t g_wr_idx;
static atomic_t g_rd_idx;
static atomic_t g_streaming;
static atomic_t g_underruns;
static atomic_t g_overruns;
static atomic_t g_i2s_restarts;
static double g_pi_integrator;

K_MEM_SLAB_DEFINE_STATIC(g_i2s_tx_slab, SP1_BLOCK_BYTES, SP1_I2S_BLOCKS + 1U, 4);
K_THREAD_STACK_DEFINE(g_audio_stack, SP1_AUDIO_STACK_SIZE);
static K_MUTEX_DEFINE(g_dsp_lock);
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

static inline float s24le_to_f32(const uint8_t *p)
{
	int32_t v = (int32_t)((uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16));
	if (v & 0x00800000) v |= (int32_t)0xFF000000U;
	return (float)v * (1.0f / 8388608.0f);
}

static uint32_t ring_fill_frames(void)
{
	return ((uint32_t)atomic_get(&g_wr_idx) - (uint32_t)atomic_get(&g_rd_idx)) & SP1_RING_MASK;
}

void sp1_audio_usb_rx(const void *data, uint32_t bytes)
{
	if (!data || bytes < SP1_USB_FRAME_BYTES || !atomic_get(&g_streaming)) return;
	const uint8_t *src = (const uint8_t *)data;
	const uint32_t frames = bytes / SP1_USB_FRAME_BYTES;
	uint32_t wr = (uint32_t)atomic_get(&g_wr_idx);
	uint32_t rd = (uint32_t)atomic_get(&g_rd_idx);

	for (uint32_t i = 0U; i < frames; i++) {
		uint32_t next_wr = (wr + 1U) & SP1_RING_MASK;
		if (next_wr == rd) {
			atomic_inc(&g_overruns);
			break;
		}
		g_ring[wr * 2U] = s24le_to_f32(&src[i * SP1_USB_FRAME_BYTES]);
		g_ring[wr * 2U + 1U] = s24le_to_f32(&src[i * SP1_USB_FRAME_BYTES + 3U]);
		wr = next_wr;
	}
	__DMB();
	atomic_set(&g_wr_idx, (atomic_val_t)wr);
}

void sp1_audio_set_streaming(bool on)
{
	atomic_set(&g_streaming, on ? 1 : 0);
}

static int i2s_prime_and_start(void)
{
	// nrf52840 i2s_swidth_24bit in 32b dma words reads bits [23:0] lsb-aligned (zero shift)
	const struct i2s_config cfg = {
		.word_size = 24,
		.channels = 2,
		.format = I2S_FMT_DATA_FORMAT_I2S,
		.options = I2S_OPT_FRAME_CLK_SLAVE | I2S_OPT_BIT_CLK_SLAVE,
		.frame_clk_freq = SP1_SAMPLE_RATE_HZ,
		.mem_slab = &g_i2s_tx_slab,
		.block_size = SP1_BLOCK_BYTES,
		.timeout = SP1_I2S_TIMEOUT_MS,
	};
	int err = i2s_configure(g_i2s, I2S_DIR_TX, &cfg);
	if (err) return err;

	uint32_t primed = 0U;
	for (uint32_t i = 0U; i < SP1_I2S_BLOCKS; i++) {
		void *blk = NULL;
		if (k_mem_slab_alloc(&g_i2s_tx_slab, &blk, K_MSEC(5)) != 0) break;
		memset(blk, 0, SP1_BLOCK_BYTES);
		if (i2s_write(g_i2s, blk, SP1_BLOCK_BYTES) != 0) {
			k_mem_slab_free(&g_i2s_tx_slab, blk);
			break;
		}
		primed++;
	}
	return (primed > 0U) ? i2s_trigger(g_i2s, I2S_DIR_TX, I2S_TRIGGER_START) : -ENOMEM;
}

static void audio_thread_entry(void *a, void *b, void *c)
{
	ARG_UNUSED(a); ARG_UNUSED(b); ARG_UNUSED(c);
	static float asrc_in[SP1_MAX_IN_PULL * 2U];
	static float peq_in[SP1_BLOCK_FRAMES * 2U];
	bool was_streaming = false;
	bool primed = false;

	if (i2s_prime_and_start() != 0) {
		atomic_inc(&g_i2s_restarts);
		k_msleep(20);
	}

	for (;;) {
		void *blk = NULL;
		if (k_mem_slab_alloc(&g_i2s_tx_slab, &blk, K_MSEC(SP1_I2S_TIMEOUT_MS)) != 0) {
			(void)i2s_trigger(g_i2s, I2S_DIR_TX, I2S_TRIGGER_DROP);
			atomic_inc(&g_i2s_restarts);
			if (i2s_prime_and_start() != 0) {
				k_msleep(20);
			}
			continue;
		}

		bool streaming = atomic_get(&g_streaming) != 0;
		if (was_streaming && !streaming) {
			atomic_set(&g_rd_idx, atomic_get(&g_wr_idx));
			g_pi_integrator = 0.0;
			primed = false;
			k_mutex_lock(&g_dsp_lock, K_FOREVER);
			sp1_asrc_reset(&g_dsp);
			k_mutex_unlock(&g_dsp_lock);
		}
		was_streaming = streaming;

		uint32_t t_blk = dwt_now();
		uint32_t c_asrc = 0U;
		uint32_t wr = (uint32_t)atomic_get(&g_wr_idx);
		__DMB();
		uint32_t rd = (uint32_t)atomic_get(&g_rd_idx);
		uint32_t fill = (wr - rd) & SP1_RING_MASK;

		if (streaming && !primed && fill >= SP1_TARGET_FILL) {
			primed = true;
		}
		k_mutex_lock(&g_dsp_lock, K_FOREVER);
		if (!streaming || !primed || fill < SP1_BLOCK_FRAMES) {
			memset(peq_in, 0, sizeof(peq_in));
			if (streaming && primed) {
				atomic_inc(&g_underruns);
				primed = false;
			}
		} else {
			double err = (double)fill - (double)SP1_TARGET_FILL;
			g_pi_integrator += err * 1e-8;
			if (g_pi_integrator > 5e-4) g_pi_integrator = 5e-4;
			else if (g_pi_integrator < -5e-4) g_pi_integrator = -5e-4;
			sp1_asrc_set_ratio(&g_dsp, 1.0 + err * 1.5e-6 + g_pi_integrator);

			uint32_t avail = (fill > SP1_MAX_IN_PULL) ? SP1_MAX_IN_PULL : fill;
			for (uint32_t i = 0U; i < avail; i++) {
				uint32_t idx = (rd + i) & SP1_RING_MASK;
				asrc_in[i * 2U] = g_ring[idx * 2U];
				asrc_in[i * 2U + 1U] = g_ring[idx * 2U + 1U];
			}

			size_t consumed = 0U;
			uint32_t t0 = dwt_now();
			size_t produced = sp1_asrc_process_stereo(
				&g_dsp, asrc_in, avail, peq_in, SP1_BLOCK_FRAMES, &consumed);
			c_asrc = dwt_now() - t0;

			__DMB();
			atomic_set(&g_rd_idx, (atomic_val_t)((rd + (uint32_t)consumed) & SP1_RING_MASK));
			if (produced < SP1_BLOCK_FRAMES) {
				memset(&peq_in[produced * 2U], 0,
				       (SP1_BLOCK_FRAMES - produced) * 2U * sizeof(float));
			}
		}

		uint32_t t1 = dwt_now();
		sp1_spatial_process_stereo_block(&g_spatial, peq_in, peq_in, SP1_BLOCK_FRAMES);
		uint32_t t2 = dwt_now();
		sp1_loudness_process_f32(&g_loudness, peq_in, peq_in, SP1_BLOCK_FRAMES);
		uint32_t t3 = dwt_now();
		sp1_dsp_process_stereo_block(&g_dsp, peq_in, (int32_t *)blk, SP1_BLOCK_FRAMES);
		uint32_t t4 = dwt_now();
		k_mutex_unlock(&g_dsp_lock);

		perf_record(&g_perf.asrc, c_asrc);
		perf_record(&g_perf.spatial, t2 - t1);
		perf_record(&g_perf.loudness, t3 - t2);
		perf_record(&g_perf.peq, t4 - t3);
		perf_record(&g_perf.total, t4 - t_blk);
		g_perf.blocks++;

		if (i2s_write(g_i2s, blk, SP1_BLOCK_BYTES) != 0) {
			k_mem_slab_free(&g_i2s_tx_slab, blk);
			(void)i2s_trigger(g_i2s, I2S_DIR_TX, I2S_TRIGGER_DROP);
			atomic_inc(&g_i2s_restarts);
			k_msleep(20);
			(void)i2s_prime_and_start();
		}
	}
}

int sp1_audio_init(void)
{
	sp1_dsp_init(&g_dsp);
	sp1_spatial_init(&g_spatial);
	sp1_spatial_set_mode(&g_spatial, g_spatial_mode);
	sp1_loudness_init(&g_loudness, g_loudness_mode, g_loudness_ref_spl);
	sp1_atmos_init(&g_atmos);
	sp1_atmos_set_layout(&g_atmos, g_atmos_layout);
	sp1_atmos_set_mode(&g_atmos, g_atmos_mode);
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

void sp1_audio_get_perf(sp1_perf_t *out) { *out = g_perf; }
void sp1_audio_reset_perf(void) { memset(&g_perf, 0, sizeof(g_perf)); }

void sp1_audio_set_spatial_mode(sp1_spatial_mode_t mode)
{
	if (mode >= SP1_SPATIAL_MODE_COUNT) mode = SP1_SPATIAL_OFF;
	g_spatial_mode = mode;
	k_mutex_lock(&g_dsp_lock, K_FOREVER);
	sp1_spatial_set_mode(&g_spatial, mode);
	k_mutex_unlock(&g_dsp_lock);
}

void sp1_audio_set_peq_profile(const sp1_peq_profile_t *prof)
{
	k_mutex_lock(&g_dsp_lock, K_FOREVER);
	sp1_dsp_set_peq_profile(&g_dsp, prof);
	k_mutex_unlock(&g_dsp_lock);
}

void sp1_audio_set_bypass(bool bypass)
{
	k_mutex_lock(&g_dsp_lock, K_FOREVER);
	sp1_dsp_set_bypass(&g_dsp, bypass);
	k_mutex_unlock(&g_dsp_lock);
}

void sp1_audio_set_digital_trim(float linear_gain)
{
	k_mutex_lock(&g_dsp_lock, K_FOREVER);
	sp1_dsp_set_digital_trim(&g_dsp, linear_gain);
	k_mutex_unlock(&g_dsp_lock);
}

sp1_spatial_mode_t sp1_audio_get_spatial_mode(void) { return g_spatial_mode; }

const char *sp1_spatial_mode_name(sp1_spatial_mode_t mode)
{
	switch (mode) {
	case SP1_SPATIAL_OFF:       return "OFF";
	case SP1_SPATIAL_CROSSFEED: return "CROSSFEED";
	case SP1_SPATIAL_STUDIO:    return "STUDIO";
	case SP1_SPATIAL_SPATIAL:   return "SPATIAL";
	default:                    return "OFF";
	}
}

void sp1_audio_set_loudness_mode(sp1_loudness_mode_t mode)
{
	if (mode > SP1_LOUDNESS_FULL) mode = SP1_LOUDNESS_OFF;
	g_loudness_mode = mode;
	k_mutex_lock(&g_dsp_lock, K_FOREVER);
	sp1_loudness_set_mode(&g_loudness, mode);
	k_mutex_unlock(&g_dsp_lock);
}

sp1_loudness_mode_t sp1_audio_get_loudness_mode(void) { return g_loudness_mode; }

void sp1_audio_set_loudness_ref_spl(float ref_spl_db)
{
	g_loudness_ref_spl = ref_spl_db;
	k_mutex_lock(&g_dsp_lock, K_FOREVER);
	sp1_loudness_set_ref_spl(&g_loudness, ref_spl_db);
	k_mutex_unlock(&g_dsp_lock);
}

float sp1_audio_get_loudness_ref_spl(void) { return g_loudness_ref_spl; }

float sp1_audio_update_loudness_vol(float target_db)
{
	float makeup = 0.0f;

	k_mutex_lock(&g_dsp_lock, K_FOREVER);
	sp1_loudness_update(&g_loudness, target_db, &makeup);
	k_mutex_unlock(&g_dsp_lock);
	return makeup;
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
	if (mode >= SP1_ATMOS_MODE_COUNT) mode = SP1_ATMOS_OFF;
	g_atmos_mode = mode;
	sp1_atmos_set_mode(&g_atmos, mode);
}

sp1_atmos_binaural_mode_t sp1_audio_get_atmos_mode(void) { return g_atmos_mode; }

void sp1_audio_set_atmos_layout(sp1_atmos_layout_t layout)
{
	if (layout >= SP1_LAYOUT_COUNT) layout = SP1_LAYOUT_7_1;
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
	memset(in_8ch, 0, sizeof(in_8ch));
	in_8ch[0] = 8192;
	uint32_t t0 = dwt_now();
	sp1_atmos_process_i16_to_stereo(&g_atmos, in_8ch, out_lr, SP1_BLOCK_FRAMES);
	uint32_t cyc = dwt_now() - t0;
	perf_record(&g_perf.atmos, cyc);
	return cyc;
}

sp1_dsp_pipeline_t *sp1_audio_dsp(void) { return &g_dsp; }
uint32_t sp1_audio_ring_fill(void) { return ring_fill_frames(); }
uint32_t sp1_audio_underruns(void) { return (uint32_t)atomic_get(&g_underruns); }
uint32_t sp1_audio_overruns(void) { return (uint32_t)atomic_get(&g_overruns); }
uint32_t sp1_audio_i2s_restarts(void) { return (uint32_t)atomic_get(&g_i2s_restarts); }

size_t sp1_audio_stack_unused(void)
{
	size_t unused = 0U;

	if (!g_started || k_thread_stack_space_get(&g_audio_thread, &unused) != 0) {
		return 0U;
	}
	return unused;
}
