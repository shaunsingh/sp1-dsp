#if defined(__ZEPHYR__)
#include <zephyr/kernel.h>
#define SP1_BT_LOCK() irq_lock()
#define SP1_BT_UNLOCK(key) irq_unlock(key)
#endif
#include "btdecode.h"
#include "btstream.h"

#include "a2dpsbc.h"
#include "btv2.h"
#include "sbc.h"
#if defined(CONFIG_SP1_BT_AAC)
#include "aacdec.h"
#include "latm.h"
#endif

#define SP1_BT_SAMPLE_MS 5U
#define SP1_BT_TICK_MS   250U
#define SP1_BT_LATE_MS   100U
// a fifth of the time the audio thread leaves is a tenth of the processor, main needs that much
#define SP1_BT_REST_MS   1000U
#define SP1_BT_REST_PCT  20U
#define SP1_AAC_ARENA    20896U
#define SP1_AAC_FRAMES   1024U

static sp1_btstream_t g_bt;
// helix reads a few bytes past the last coded bit
static uint8_t g_packet[BTV2_MAX_PAYLOAD + 8U];
static int16_t g_pcm[2U * SP1_AAC_FRAMES];
static union {
	sbc_t sbc;
#if defined(CONFIG_SP1_BT_AAC)
	uint8_t aac[SP1_AAC_ARENA];
#endif
} __attribute__((aligned(8))) g_arena;
static a2dpsbc_state_t g_unpack;
static uint8_t g_codec;              // what the arena holds
static uint16_t g_sbc_frames;        // of the fragmented frame in flight
static volatile bool g_on, g_reset;
// codecs that need the time of the 2.0 room, one bit each
static volatile uint8_t g_heavy;
static uint32_t g_sample_ms, g_tick_ms, g_low_ms;
static uint32_t g_rest_us, g_rest_ms;
static uint8_t g_rest_pct;
static bool g_settled;
static sp1_btdiag_t g_diag;

static void note_bad(sp1_btbad_t *bad, int err, const uint8_t *p, size_t n, size_t len)
{
	if (!bad->err) {
		bad->err = (int16_t)err;
		bad->len = (uint16_t)len;
		memcpy(bad->head, p, n < sizeof(bad->head) ? n : sizeof(bad->head));
	}
}

#if defined(CONFIG_SP1_BT_AAC)
static latm_state_t g_latm;
static HAACDecoder g_aac;
static uint8_t g_units[BTV2_MAX_PAYLOAD + 8U];

// what packets without their own config inherit
typedef struct { uint8_t units, rate; } aac_cfg_t;
static aac_cfg_t g_aac_cfg = { .units = 1U };

// fills in length and rate, the caller keeps the result once the packet is queued
static aac_cfg_t aac_header(sp1_btrec_t *rec, const uint8_t *p)
{
	aac_cfg_t next = g_aac_cfg;
	latm_cfg_t cfg;

	if (latm_peek(p, rec->len, &cfg) == LATM_OK && cfg.num_subframes * SP1_AAC_FRAMES <= SP1_BT_LONGEST) {
		next.units = cfg.num_subframes;
		next.rate = cfg.sample_rate_hz == 44100U ? BTV2_RATE_44100 : BTV2_RATE_48000;
	}
	if (next.rate) rec->rate = next.rate;
	rec->frames = (uint16_t)(SP1_AAC_FRAMES * next.units);
	return next;
}

static void aac_decode(sp1_btstream_t *s, const sp1_btrec_t *rec, const uint8_t *payload)
{
	latm_out_t out;

	if (g_codec != BTV2_CODEC_AAC_LATM) {
		g_aac = AACInitDecoderPre(g_arena.aac, (int)sizeof(g_arena.aac));
		latm_init(&g_latm);
		g_codec = BTV2_CODEC_AAC_LATM;
	}
	const latm_err_t bad = latm_parse_mux(&g_latm, payload, rec->len, g_units, BTV2_MAX_PAYLOAD, &out);

	if (bad) {
		note_bad(&g_diag.latm, bad, payload, rec->len, rec->len);
		return;
	}
	for (unsigned i = 0; i < out.subframe_count; ++i) {
		AACFrameInfo info = { .nChans = out.cfg.channels, .sampRateCore = (int)out.cfg.sample_rate_hz,
				      .profile = AAC_PROFILE_LC };
		unsigned char *in = g_units + out.subframes[i].off;
		int left = out.subframes[i].len;

		int err = AACSetRawBlockParams(g_aac, 0, &info);

		if (!err) err = AACDecode(g_aac, &in, &left, g_pcm);
		if (err) {
			g_diag.aac_err = (int16_t)err;
			(void)AACFlushCodec(g_aac);
			return;
		}
		AACGetLastFrameInfo(g_aac, &info);
		if (info.outputSamps != info.nChans * (int)SP1_AAC_FRAMES) {
			g_diag.aac_err = 1;
			return;
		}
		sp1_bt_pcm(s, g_pcm, SP1_AAC_FRAMES, (unsigned)info.nChans);
	}
}
#endif

static uint16_t sbc_frames(const uint8_t *frame)
{
	return (uint16_t)((((frame[1] >> 4) & 3U) + 1U) * 4U * (frame[1] & 1U ? 8U : 4U));
}

static void sbc_header(sp1_btrec_t *rec, const uint8_t *p)
{
	rec->frames = 0U;
	if (!rec->len) return;
	if ((p[0] & 0xA0U) == 0xA0U && !(p[0] & 0x40U)) {
		rec->frames = g_sbc_frames;
		return;
	}
	if (rec->len < 4U) return;
	if (!(p[0] & 0x80U)) {
		rec->frames = (uint16_t)((p[0] & 0x0FU) * sbc_frames(p + 1));
	} else if (p[0] & 0x40U) {
		g_sbc_frames = sbc_frames(p + 1);
	}
}

static void sbc_run(sp1_btstream_t *s, const sp1_btrec_t *rec, const uint8_t *payload)
{
	a2dpsbc_out_t out;

	if (g_codec != BTV2_CODEC_SBC) {
		sbc_reset(&g_arena.sbc);
		a2dpsbc_init(&g_unpack);
		g_codec = BTV2_CODEC_SBC;
	}
	if (a2dpsbc_unpack(&g_unpack, rec->seq, payload, rec->len, &out) != A2DPSBC_OK) return;
	for (unsigned i = 0; i < out.count; ++i) {
		struct sbc_frame frame;

		if (sbc_decode(&g_arena.sbc, out.frames[i].data, out.frames[i].len, &frame, g_pcm, 2, g_pcm + 1, 2)) return;
		if (frame.mode == SBC_MODE_MONO) {
			for (int k = 0; k < frame.nblocks * frame.nsubbands; ++k) g_pcm[2 * k + 1] = g_pcm[2 * k];
		}
		sp1_bt_pcm(s, g_pcm, (size_t)(frame.nblocks * frame.nsubbands), 2U);
	}
}

static void decode(sp1_btstream_t *s, const sp1_btrec_t *rec, const uint8_t *payload)
{
#if defined(CONFIG_SP1_BT_AAC)
	if (rec->codec == BTV2_CODEC_AAC_LATM) {
		aac_decode(s, rec, payload);
		return;
	}
#endif
	if (rec->codec == BTV2_CODEC_SBC) sbc_run(s, rec, payload);
}

static void restart(void)
{
	sp1_bt_flush(&g_bt);
	g_codec = 0U;
	g_sbc_frames = 0U;
#if defined(CONFIG_SP1_BT_AAC)
	g_aac_cfg = (aac_cfg_t){ .units = 1U };
#endif
}

void sp1_btdecode_packet(const uint8_t *frame, size_t n)
{
	btv2_hdr_t h;

	if (!g_on || g_reset) return;
	const int err = btv2_decode_hdr(frame, n, &h);

	if (err) {
		++g_diag.hdr_err[-err - 1];
		note_bad(&g_diag.frame, err, frame, n, n < BTV2_HDR_LEN ? n : btv2_rd_le16(frame + BTV2_OFF_LEN));
		return;
	}
	sp1_btrec_t rec = { .ts = h.ts32, .len = h.len, .seq = h.seq16, .codec = h.codec, .rate = h.rate_id,
			    .flags = h.flags };

#if !defined(CONFIG_SP1_BT_AAC)
	if (h.codec != BTV2_CODEC_SBC) {
		++g_diag.codec_err;
		return;
	}
#endif
	if (h.flags & BTV2_FLAG_START) restart();
	const uint8_t *payload = frame + BTV2_HDR_LEN;
#if defined(CONFIG_SP1_BT_AAC)
	aac_cfg_t next = g_aac_cfg;

	if (h.codec == BTV2_CODEC_AAC_LATM) next = aac_header(&rec, payload);
#endif
	if (h.codec == BTV2_CODEC_SBC) sbc_header(&rec, payload);
	// a dropped packet shows up as a gap later and gets concealed
	if (rec.frames > SP1_BT_LONGEST || !sp1_jitter_put(&g_bt.jitter, &rec, payload)) {
		++g_bt.count.overflows;
		return;
	}
#if defined(CONFIG_SP1_BT_AAC)
	g_aac_cfg = next;
#endif
}

static void mark_heavy(void) { g_heavy |= (uint8_t)(1U << (g_bt.rec.codec & 7U)); }

// the first second still fills the queue
static void measure_rest(uint32_t now_ms)
{
	const uint32_t span = now_ms - g_rest_ms;

	if (!span) return;
	if (g_bt.play && span < SP1_BT_REST_MS) return;
	if (!g_bt.play) {
		g_settled = false;
	} else {
		g_rest_pct = (uint8_t)(g_rest_us / (span * 10U));
		if (g_settled && g_rest_pct < SP1_BT_REST_PCT) mark_heavy();
		g_settled = true;
	}
	g_rest_ms = now_ms;
	g_rest_us = 0U;
}

void sp1_btdecode_rested(uint32_t us) { g_rest_us += us; }

bool sp1_btdecode_work(uint32_t now_ms)
{
	if (g_reset) {
		restart();
		g_reset = false;
	}
	if (now_ms - g_sample_ms >= SP1_BT_SAMPLE_MS) {
		g_sample_ms = now_ms;
		sp1_bt_sample(&g_bt);
	}
	// a late burst from the radio also finds the queue low, but only until it is decoded
	if (!sp1_bt_late(&g_bt)) g_low_ms = now_ms;
	else if (now_ms - g_low_ms >= SP1_BT_LATE_MS) mark_heavy();
	measure_rest(now_ms);
	if (now_ms - g_tick_ms >= SP1_BT_TICK_MS) {
		g_tick_ms = now_ms;
		if (g_bt.hz) sp1_bt_tick(&g_bt);
	}
	return sp1_bt_step(&g_bt, g_packet, decode);
}

void sp1_btdecode_reset(void)
{
	if (!g_bt.fifo.capacity) sp1_btstream_init(&g_bt);
	restart();
	g_heavy = 0U;
}

void sp1_btdecode_select(bool on)
{
	if (on == g_on) return;
	g_reset = true;
	g_on = on;
}

bool sp1_btdecode_heavy(void)
{
	return g_heavy >> (g_bt.rec.codec & 7U) & 1U;
}

void sp1_btdecode_retry(void) { g_heavy = 0U; }

bool sp1_btdecode_full(bool was) { return g_bt.jitter.used >= (was ? SP1_BT_XON : SP1_BT_XOFF); }

void sp1_btdecode_leave(void)
{
	if (!g_bt.play) return;
	g_bt.ending = true;
	g_bt.play = false;
}

size_t sp1_btdecode_pull(float *dst, size_t n) { return sp1_bt_pull(&g_bt, dst, n); }

void sp1_btdecode_info(sp1_btinfo_t *out)
{
	const uint32_t hz = g_bt.hz ? g_bt.hz : 48000U;
	uint32_t crc = g_diag.codec_err;

	for (unsigned i = 0; i < 6U; ++i) crc += g_diag.hdr_err[i];
	*out = (sp1_btinfo_t){
		.codec = g_on ? g_codec : 0U,
		.hz = g_bt.hz,
		.buffer_ms = sp1_bt_buffered(&g_bt) * 1000U / hz,
		.ppm = (int32_t)g_bt.rate.ppm,
		.losses = g_bt.count.losses,
		.crc = crc,
		.rebuffers = g_bt.count.rebuffers,
		.underruns = g_bt.count.underruns,
		.rest_pct = g_rest_pct,
	};
}

void sp1_btdecode_diag(sp1_btdiag_t *out)
{
	const unsigned key = SP1_BT_LOCK();

	*out = g_diag;
	out->overflows = g_bt.count.overflows;
	out->gaps = g_bt.count.gaps;
	out->undecoded = g_bt.count.losses >= g_bt.count.gaps ? g_bt.count.losses - g_bt.count.gaps : 0U;
	SP1_BT_UNLOCK(key);
}
