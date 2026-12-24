#include "../fw/src/btdecode.h"
#include "btv2.h"
#include "sbc.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

// controller frames in, 48 khz stereo out, through the module the firmware runs
static uint8_t wire[BTV2_MAX_FRAME_LEN];
static uint16_t seq;
static uint32_t ts, now = 100000;

static size_t frame(uint8_t codec, uint8_t rate, uint8_t flags, const uint8_t *p, size_t n)
{
	const btv2_hdr_t h = {.codec = codec, .rate_id = rate, .flags = flags, .seq16 = seq++, .ts32 = ts, .len = (uint16_t)n};

	memcpy(wire + BTV2_HDR_LEN, p, n);
	btv2_encode_hdr(wire, &h, wire + BTV2_HDR_LEN);
	return BTV2_HDR_LEN + n;
}

// one packet holds five 128 sample frames
static size_t sbc_packet(sbc_t *enc, enum sbc_freq hz, enum sbc_mode mode, float freq, uint8_t *body)
{
	static int16_t pcm[256];
	const struct sbc_frame f = {.freq = hz, .mode = mode, .bam = SBC_BAM_LOUDNESS, .nblocks = 16, .nsubbands = 8, .bitpool = 51};
	size_t n = 1;

	body[0] = 5;
	for (unsigned k = 0; k < 5; ++k) {
		for (unsigned i = 0; i < 128; ++i) {
			const double t = (ts + k * 128 + i) / (hz == SBC_FREQ_48K ? 48000.0 : 44100.0);

			pcm[2 * i] = (int16_t)lrint(16000 * sin(6.283185307 * freq * t));
			pcm[2 * i + 1] = (int16_t)lrint(8000 * sin(6.283185307 * 2 * freq * t));
		}
		assert(!sbc_encode(enc, pcm, 2, pcm + 1, 2, &f, body + n, 1500));
		n += sbc_get_frame_size(&f);
	}
	return n;
}

// amplitude at one frequency, over a window short enough that the rate loop does not smear it
static double level(const float *x, unsigned n, double freq)
{
	double c = 0, s = 0;

	for (unsigned i = 0; i < n; ++i) {
		c += x[2 * i] * cos(6.283185307 * freq * i / 48000);
		s += x[2 * i] * sin(6.283185307 * freq * i / 48000);
	}
	return 2 * hypot(c, s) / n;
}

static double power(const float *x, unsigned n)
{
	double p = 0;

	for (unsigned i = 0; i < n; ++i) p += x[2 * i] * x[2 * i];
	return p / n;
}

static float out[2 * 48000 * 4];
static uint32_t rest_us = 600;  // of every 1333 us block

static unsigned run(unsigned packets, uint8_t codec, uint8_t rate, unsigned frames, size_t (*make)(uint8_t *), int hurt)
{
	uint8_t body[1536];
	unsigned got = 0;
	double due = 0, played = 0;
	const uint32_t from = now;
	const double hz = rate == BTV2_RATE_48000 ? 48000 : 44100;

	for (unsigned i = 0; i < packets; ++i) {
		const size_t n = make(body);
		const size_t len = frame(codec, rate, i ? 0 : BTV2_FLAG_START, body, n);

		if (hurt && i % 40 == 39) wire[(unsigned)rand() % len] ^= 0x20;
		sp1_btdecode_packet(wire, len);
		ts += frames;
		due += frames / hz;
		for (; played < due; played += 64 / 48000.0) {
			now = from + (uint32_t)(played * 1000);
			while (sp1_btdecode_work(now)) {}
			sp1_btdecode_rested(rest_us);
			float block[128];
			const size_t k = sp1_btdecode_pull(block, 64);


			if (got + k > sizeof(out) / sizeof(*out) / 2) got = 0;
			memcpy(out + 2 * got, block, k * 8);
			got += (unsigned)k;
		}
	}
	return got;
}

static sbc_t g_enc;
static enum sbc_freq g_hz;
static enum sbc_mode g_mode;
static size_t make_sbc(uint8_t *body) { return sbc_packet(&g_enc, g_hz, g_mode, 1000, body); }

#if defined(CONFIG_SP1_BT_AAC)
static const uint8_t *g_adts;
static size_t g_left;
static uint8_t g_rate;

static size_t make_aac(uint8_t *body)
{
	// stereo silence when no file is given
	static const uint8_t quiet[] = {0x21, 0x10, 0x04, 0x60, 0x8c, 0x1c};
	const uint8_t *au = quiet;
	size_t n = sizeof(quiet), pos = 0;

	if (g_left > 7) {
		const size_t size = (size_t)(g_adts[3] & 3) << 11 | (size_t)g_adts[4] << 3 | g_adts[5] >> 5;

		assert(g_adts[0] == 0xff && size <= g_left);
		au = g_adts + (g_adts[1] & 1 ? 7 : 9);
		n = size - (g_adts[1] & 1 ? 7 : 9);
		g_adts += size;
		g_left -= size;
	}
	memset(body, 0, 1536);
#define PUT(v, bits) for (int b = (bits) - 1; b >= 0; --b, ++pos) body[pos / 8] |= (uint8_t)((((v) >> b) & 1) << (7 - pos % 8))
	PUT(0, 1); PUT(0, 1); PUT(1, 1); PUT(0, 6); PUT(0, 4); PUT(0, 3);
	PUT(2, 5); PUT(g_rate == BTV2_RATE_48000 ? 3 : 4, 4); PUT(2, 4); PUT(0, 3);
	PUT(0, 3); PUT(0xff, 8); PUT(0, 1); PUT(0, 1);
	size_t left = n;
	for (; left >= 255; left -= 255) PUT(255, 8);
	PUT((unsigned)left, 8);
	for (size_t i = 0; i < n; ++i) PUT(au[i], 8);
	return (pos + 7) / 8;
}
#endif

int main(int argc, char **argv)
{
	sp1_btinfo_t info;

	(void)argc, (void)argv;
	sp1_btdecode_reset();
	// nothing is stored while the phone is not the input
	sp1_btdecode_packet(wire, 100);
	sp1_btdecode_info(&info);
	assert(!info.crc && !info.codec);
	sp1_btdecode_select(true);
	assert(!sp1_btdecode_work(1));

	const enum sbc_mode modes[] = {SBC_MODE_JOINT_STEREO, SBC_MODE_STEREO, SBC_MODE_DUAL_CHANNEL};
	for (unsigned k = 0; k < 4; ++k) {
		g_hz = k == 3 ? SBC_FREQ_44K1 : SBC_FREQ_48K;
		g_mode = modes[k % 3];
		sbc_reset(&g_enc);
		const unsigned n = run(300, BTV2_CODEC_SBC, g_hz == SBC_FREQ_48K ? BTV2_RATE_48000 : BTV2_RATE_44100, 640, make_sbc, 0);
		const float *x = out + 2 * (n - 1200);
		const double a = level(x, 1200, 1000), rest = power(x, 1200) - a * a / 2;

		sp1_btdecode_info(&info);
		printf("  sbc %s mode %u: %u frames, 1 khz at %.4f, noise %.1f db, queued %u ms\n", g_hz == SBC_FREQ_48K ? "48k" : "44.1k",
		       g_mode, n, a, 10 * log10(rest / (a * a / 2)), info.buffer_ms);
		assert(info.codec == 1 && fabs(a - 16000 / 32768.0) < 0.01 && rest / (a * a / 2) < 3e-3);
		assert(!info.losses && !info.crc && !info.underruns);
	}
	(void)run(400, BTV2_CODEC_SBC, BTV2_RATE_44100, 640, make_sbc, 1);
	sp1_btdecode_info(&info);
	assert(info.crc >= 9 && info.losses >= 9 && !info.underruns);
	printf("  damaged packets: %u rejected, %u gaps concealed\n", info.crc, info.losses);

	// a thread with a tenth of its time to spare is too busy, one with 45 percent is not
	g_hz = SBC_FREQ_48K;
	rest_us = 133;
	(void)run(300, BTV2_CODEC_SBC, BTV2_RATE_48000, 640, make_sbc, 0);
	sp1_btdecode_info(&info);
	assert(sp1_btdecode_heavy() && info.rest_pct >= 9 && info.rest_pct <= 11);
	sp1_btdecode_retry();
	rest_us = 600;
	(void)run(300, BTV2_CODEC_SBC, BTV2_RATE_48000, 640, make_sbc, 0);
	sp1_btdecode_info(&info);
	assert(!sp1_btdecode_heavy() && info.rest_pct >= 43 && info.rest_pct <= 46);
	// a healthy decoder is never called slow, one that runs at nine tenths of real time is caught before the sound stops
	(void)run(100, BTV2_CODEC_SBC, BTV2_RATE_48000, 640, make_sbc, 0);
	assert(!sp1_btdecode_heavy());
	unsigned blocks = 0;
	sp1_btdecode_info(&info);
	const uint32_t dry = info.underruns + info.rebuffers;
	while (!sp1_btdecode_heavy()) {
		if (++blocks % 10 == 0) {
			uint8_t body[1536];

			sp1_btdecode_packet(wire, frame(BTV2_CODEC_SBC, BTV2_RATE_48000, 0, body, make_sbc(body)));
			ts += 640;
		}
		now += blocks % 3 ? 1 : 2;
		if (blocks % 11 == 0) (void)sp1_btdecode_work(now);
		sp1_btdecode_rested(rest_us);
		float block[128];
		(void)sp1_btdecode_pull(block, 64);
		assert(blocks < 2000);
	}
	sp1_btdecode_info(&info);
	assert(info.underruns + info.rebuffers == dry);
	printf("  slow decoder noticed after %u ms\n", blocks * 4 / 3);
	// the verdict outlives an input change, a retry clears it
	sp1_btdecode_select(false);
	sp1_btdecode_select(true);
	assert(sp1_btdecode_heavy());
	sp1_btdecode_retry();
	(void)run(100, BTV2_CODEC_SBC, BTV2_RATE_48000, 640, make_sbc, 0);
	assert(!sp1_btdecode_heavy());

#if defined(CONFIG_SP1_BT_AAC)
	uint8_t *file = NULL;
	g_rate = BTV2_RATE_44100;
	if (argc > 1) {
		FILE *f = fopen(argv[1], "rb");

		assert(f && !fseek(f, 0, SEEK_END));
		g_left = (size_t)ftell(f);
		rewind(f);
		file = malloc(g_left);
		assert(file && fread(file, 1, g_left, f) == g_left);
		fclose(f);
		g_adts = file;
		g_rate = (file[2] >> 2 & 15) == 3 ? BTV2_RATE_48000 : BTV2_RATE_44100;
	}
	const uint32_t before = info.losses;
	const unsigned n = run(150, BTV2_CODEC_AAC_LATM, g_rate, 1024, make_aac, 0);

	sp1_btdecode_info(&info);
	assert(info.codec == 2 && !sp1_btdecode_heavy() && info.losses == before && !info.underruns && n > 48000);
	printf("  aac %u hz: %u frames, power %.1f db\n", info.hz, n, 10 * log10(power(out + 2 * (n - 48000), 48000) + 1e-12));
	free(file);
#endif
	sp1_btdecode_leave();
	float block[128];
	assert(!sp1_btdecode_pull(block, 64));
	puts("bt decode: PASS");
	return 0;
}
