#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "random.h"
#include "wiced.h"

static cybt_parser_t parser;

static void feed_cb(void *ctx, const cybt_frame_t *frame)
{
	cybt_core_handle_frame(ctx, frame);
}

// any split of the stream has to give the same frames
static uint8_t stream[8192];
static size_t stream_at;
static unsigned stream_frames;

static void split_cb(void *ctx, const cybt_frame_t *frame)
{
	const uint8_t *want = stream + stream_at;

	(void)ctx;
	assert(frame->opcode == cybt_rd16(want + 1) && frame->len == cybt_rd16(want + 3));
	assert(frame->stored == frame->len && !frame->truncated);
	assert(!memcmp(frame->payload, want + CYBT_HDR_LEN, frame->len));
	stream_at += (size_t)CYBT_HDR_LEN + frame->len;
	++stream_frames;
}

static void test_split(void)
{
	static const uint16_t sizes[] = { 0U, 1U, 15U, 16U, 17U, 331U, CYBT_MAX_PAYLOAD, 0U, 1034U, 2U };
	static uint8_t payload[CYBT_MAX_PAYLOAD];
	size_t n = 0U;

	for (size_t i = 0U; i < sizeof(payload); ++i) payload[i] = (uint8_t)rnd();
	for (size_t i = 0U; i < sizeof(sizes) / sizeof(*sizes); ++i) {
		n += cybt_encode_frame((uint16_t)rnd(), payload, sizes[i], stream + n, sizeof(stream) - n);
	}
	for (unsigned round = 0U; round < 2000U; ++round) {
		cybt_parser_init(&parser);
		stream_at = stream_frames = 0U;
		for (size_t at = 0U; at < n;) {
			size_t part = round ? 1U + rnd() % (round % 600U + 1U) : 1U;

			if (part > n - at) part = n - at;
			cybt_parser_feed(&parser, stream + at, part, split_cb, NULL);
			at += part;
		}
		assert(stream_at == n && stream_frames == sizeof(sizes) / sizeof(*sizes) && !parser.junk_bytes);
	}
	cybt_parser_init(&parser);
}

static void event(cybt_ctx_t *ctx, uint16_t opcode, const uint8_t *payload, uint16_t len)
{
	uint8_t frame[256];
	size_t n = cybt_encode_frame(opcode, payload, len, frame, sizeof(frame));
	assert(n == CYBT_HDR_LEN + len);
	cybt_parser_feed(&parser, frame, n, feed_cb, ctx);
}

static void name_result(cybt_ctx_t *ctx, uint8_t id, int8_t rssi, bool sink, const char *name, bool service)
{
	uint8_t p[64] = { id, 2, 3, 4, 5, 6, sink ? 0x04 : 0x0C, sink ? 0x04 : 0x02, sink ? 0x24 : 0x5A, (uint8_t)rssi };
	uint16_t n = 10;

	if (name) {
		const size_t len = strlen(name);
		p[n] = (uint8_t)(len + 1U);
		p[n + 1] = 0x09;
		memcpy(p + n + 2, name, len);
		n = (uint16_t)(n + len + 2U);
	}
	if (service) {
		const uint8_t uuid[] = { 17, 7, 0xA4, 0xD0, 0x87, 0xA7, 0xB4, 0xD1, 0x79, 0x89, 0x2D, 0x45, 0x37, 0x1C, 0x01, 0, 0xD1, 0x2D };
		memcpy(p + n, uuid, sizeof(uuid));
		n = (uint16_t)(n + sizeof(uuid));
	}
	event(ctx, CYBT_EVT_INQUIRY_RESULT, p, n);
}

static void test_rank(void)
{
	static cybt_ctx_t ctx;

	cybt_core_init(&ctx);
	cybt_core_power_on(&ctx);
	ctx.v2 = true;
	assert(cybt_best_sink(&ctx) == -1);
	name_result(&ctx, 1, -20, false, "phone", false);
	assert(cybt_best_sink(&ctx) == -1);
	name_result(&ctx, 2, -60, true, "speaker", false);
	name_result(&ctx, 3, -40, true, "earbuds", false);
	assert(cybt_best_sink(&ctx) == 2);
	// a weak zone still beats a strong stranger, by name in any case or by its service alone
	name_result(&ctx, 4, -90, true, "DYSON Zone", false);
	assert(cybt_best_sink(&ctx) == 3);
	name_result(&ctx, 5, -80, false, NULL, true);
	assert(cybt_best_sink(&ctx) == 4);
	name_result(&ctx, 6, -10, false, "Dyson dryer", false);
	name_result(&ctx, 7, -10, true, "dyso", false);
	assert(!ctx.scan_results[5].zone && !ctx.scan_results[6].zone && cybt_best_sink(&ctx) == 4);
	name_result(&ctx, 8, -95, true, "wp01-x", false);
	assert(ctx.scan_results[7].zone && ctx.scan_count == CYBT_MAX_SCAN_RESULTS);
	// the bonded headset wins over everything and gets a place in a full list
	uint8_t rec[CYBT_PEER_LEN] = { 0, 9, 2, 3, 4, 5, 6 };
	assert(cybt_headset(&ctx) == NULL && !cybt_peer_load(&ctx, 1, rec) && cybt_peer_load(&ctx, 0, rec));
	assert(!memcmp(cybt_headset(&ctx), rec + 1, 6));
	name_result(&ctx, 9, -99, false, NULL, false);
	const int best = cybt_best_sink(&ctx);
	assert(best >= 0 && ctx.scan_results[best].bda[0] == 9 && ctx.scan_count == CYBT_MAX_SCAN_RESULTS);
	// the stock bond is a different record in the other byte order
	ctx.v2 = false;
	assert(cybt_headset(&ctx) == NULL);
}

static cybt_device_t parsed(const uint8_t *p, uint16_t n)
{
	cybt_frame_t frame = { .opcode = CYBT_EVT_INQUIRY_RESULT, .len = n, .stored = n };
	cybt_device_t dev;

	memcpy(frame.payload, p, n);
	assert(cybt_core_parse_inquiry_result(&frame, &dev));
	return dev;
}

static void test_class(void)
{
	static const uint8_t uuid[] = { 3, 3, 0x0B, 0x11 };
	uint8_t p[32] = { 1, 2, 3, 4, 5, 6, 0, 0, 0, (uint8_t)-50, 11, 9, 'D', 'y', 's', 'o', 'n', ' ', 'Z', 'o', 'n', 'e' };

	// an advert has no class, its name proves nothing
	cybt_device_t dev = parsed(p, 22);
	assert(!strcmp(dev.name, "Dyson Zone") && !dev.cod && !dev.zone && !dev.is_audio_sink && !cybt_sink_rank(&dev, NULL));
	// the same name with the class of headphones, low byte first
	p[6] = 0x18; p[7] = 0x04; p[8] = 0x24;
	dev = parsed(p, 22);
	assert(dev.cod == 0x240418U && dev.zone && dev.is_audio_sink && cybt_sink_rank(&dev, NULL) == 2U);
	// a tv renders sound too, not even the service makes it a headset
	p[6] = 0x38; p[7] = 0x24; p[8] = 0x04;
	memcpy(p + 22, uuid, sizeof(uuid));
	dev = parsed(p, 26);
	assert(dev.cod == 0x042438U && !dev.zone && !dev.is_audio_sink && !cybt_sink_rank(&dev, NULL));

	for (uint32_t minor = 0U; minor < 64U; ++minor) {
		const bool sink = (minor >= 1U && minor <= 10U) && minor != 3U && minor != 4U && minor != 9U;
		const bool listed = minor < 11U && minor != 4U && minor != 9U;

		dev = (cybt_device_t){ .cod = 0x240400U | minor << 2 };
		assert(cybt_device_is_audio_sink(&dev) == sink);
		dev.is_audio_sink = true;
		assert(cybt_device_is_audio_sink(&dev) == listed);
	}
}

static void test_next(void)
{
	static cybt_ctx_t ctx;
	static const uint8_t uuid[] = { 8, 2, 3, 4, 5, 6, 0, 0, 0, (uint8_t)-10, 3, 3, 0x0B, 0x11 };
	static const uint8_t tv[] = { 8, 2, 3, 4, 5, 6, 0x38, 0x24, 0x04, (uint8_t)-10 };
	uint8_t bad[2 * 6] = { 3, 2, 3, 4, 5, 6, 2, 2, 3, 4, 5, 6 };

	cybt_core_init(&ctx);
	cybt_core_power_on(&ctx);
	ctx.v2 = true;
	// a service alone is listed as a sink but never picked without a class
	event(&ctx, CYBT_EVT_INQUIRY_RESULT, uuid, sizeof(uuid));
	assert(ctx.scan_results[0].is_audio_sink && cybt_next_sink(&ctx, NULL, 0) == -1);
	event(&ctx, CYBT_EVT_INQUIRY_RESULT, tv, sizeof(tv));
	assert(ctx.scan_count == 1U && !ctx.scan_results[0].is_audio_sink);
	name_result(&ctx, 1, -20, false, NULL, true);
	assert(cybt_next_sink(&ctx, NULL, 0) == -1);
	name_result(&ctx, 2, -30, true, "speaker", false);
	name_result(&ctx, 3, -90, true, "Dyson Zone", false);
	assert(cybt_next_sink(&ctx, bad, 0) == 3 && cybt_next_sink(&ctx, bad, 1) == 2 && cybt_next_sink(&ctx, bad, 2) == -1);
}

static void test_phone(void)
{
	static cybt_ctx_t ctx;
	const uint8_t phone[] = { 1, 1, 1, 1, 1, 1, 2, 0, 0, 2 }, zone[] = { 7, 7, 7, 7, 7, 7, 0x41, 0, 0, 1 };
	const uint8_t again[] = { 7, 7, 7, 7, 7, 7, 0x42, 0, 0, 1 };
	const uint8_t snk[] = { 2, 0, 0 }, other[] = { 1, 0, 0 }, src[] = { 0x41, 0, 0 }, src2[] = { 0x42, 0, 0 };

	cybt_core_init(&ctx);
	cybt_core_power_on(&ctx);
	ctx.v2 = true;
	event(&ctx, CYBT_EVT_DEVICE_STARTED, snk, 1);
	assert(ctx.state == CYBT_STATE_IDLE);
	// the phone comes and goes without touching the headset state
	event(&ctx, CYBT_EVT_AUDIO_CONNECTED, phone, sizeof(phone));
	assert(ctx.state == CYBT_STATE_IDLE && ctx.phone.linked && ctx.phone.codec == 2 && !ctx.phone.streaming);
	event(&ctx, CYBT_EVT_AUDIO_STARTED, other, 3);
	assert(!ctx.phone.streaming);
	event(&ctx, CYBT_EVT_AUDIO_STARTED, snk, 3);
	assert(ctx.phone.streaming && ctx.state == CYBT_STATE_IDLE);
	ctx.state = CYBT_STATE_CONNECTING;
	memcpy(ctx.peer_bda, zone, 6);
	event(&ctx, CYBT_EVT_AUDIO_CONNECTED, zone, sizeof(zone));
	event(&ctx, CYBT_EVT_AUDIO_STARTED, src, 3);
	assert(ctx.state == CYBT_STATE_STREAMING && ctx.audio_handle == 0x41 && ctx.phone.streaming);
	event(&ctx, CYBT_EVT_AUDIO_STOPPED, snk, 3);
	assert(!ctx.phone.streaming && ctx.phone.linked && ctx.state == CYBT_STATE_STREAMING);
	// the headset reopens in the other mode, a stranger cannot take its place
	event(&ctx, CYBT_EVT_AUDIO_CONNECTED, again, sizeof(again));
	assert(ctx.state == CYBT_STATE_CONNECTED && ctx.audio_handle == 0x42);
	event(&ctx, CYBT_EVT_AUDIO_DISCONN, snk, 3);
	assert(!ctx.phone.linked && !ctx.disconnected && ctx.state == CYBT_STATE_CONNECTED);
	event(&ctx, CYBT_EVT_AUDIO_DISCONN, src2, 3);
	assert(ctx.disconnected && ctx.state == CYBT_STATE_IDLE);

	uint8_t rec[CYBT_PEER_LEN] = { 1, 1, 2, 3, 4, 5, 6 };
	event(&ctx, CYBT_EVT_NVRAM_DATA, rec, sizeof(rec));
	rec[0] = 2;
	event(&ctx, CYBT_EVT_NVRAM_DATA, rec, sizeof(rec));
	event(&ctx, CYBT_EVT_NVRAM_DATA, rec, 23);
	assert(ctx.peer_ok == 2 && ctx.peer_dirty == 2 && !ctx.bond.valid && ctx.peer[1][1] == 1);
}

int main(void)
{
	test_split();
	cybt_ctx_t ctx;
	uint8_t buf[256];

	test_rank();
	test_class();
	test_next();
	test_phone();
	cybt_core_init(&ctx);
	assert(ctx.state == CYBT_STATE_OFF);

	// ignore startup while powered down
	size_t n = cybt_encode_frame(CYBT_EVT_DEVICE_STARTED, NULL, 0, buf, sizeof(buf));
	assert(n == 5U && buf[0] == 0x19U && buf[1] == 0x05U && buf[2] == 0x00U);
	cybt_parser_feed(&parser, buf, n, feed_cb, &ctx);
	assert(ctx.state == CYBT_STATE_OFF);

	cybt_core_power_on(&ctx);
	assert(ctx.state == CYBT_STATE_BOOTING);
	cybt_parser_feed(&parser, buf, n, feed_cb, &ctx);
	assert(ctx.state == CYBT_STATE_IDLE);

	n = cybt_encode_inquiry(true, buf, sizeof(buf));
	assert(n == 6U && buf[1] == 0x07U && buf[5] == 0x01U);

	const char name[] = "Dyson Zone";
	uint8_t inq[12 + sizeof(name) - 1] = {
		0x11, 0x22, 0x33, 0x44, 0x55, 0x66,
		0x04, 0x04, 0x24, (uint8_t)-48, sizeof(name), 0x09
	};
	memcpy(inq + 12, name, sizeof(name) - 1);
	ctx.state = CYBT_STATE_SCANNING;
	event(&ctx, CYBT_EVT_INQUIRY_RESULT, inq, sizeof(inq));
	assert(ctx.scan_count == 1U);
	assert(strcmp(ctx.scan_results[0].name, name) == 0);
	assert(ctx.scan_results[0].rssi == -48);
	assert(ctx.scan_results[0].is_audio_sink);
	assert(cybt_device_is_audio_sink(&ctx.scan_results[0]));
	assert(ctx.scan_results[0].bda[0] == 0x11U && ctx.scan_results[0].bda[5] == 0x66U);

	n = cybt_encode_inquiry(false, buf, sizeof(buf));
	assert(n == 6U && buf[0] == 0x19U && buf[1] == 0x07U && buf[2] == 0x00U && buf[5] == 0x00U);

	// duplicates retain the strongest signal and non-empty name
	const int8_t rssi[] = {-80, -35};
	for (size_t i = 0; i < sizeof(rssi); ++i) {
		inq[9] = (uint8_t)rssi[i];
		event(&ctx, CYBT_EVT_INQUIRY_RESULT, inq, 10);
		assert(ctx.scan_count == 1U);
		assert(ctx.scan_results[0].rssi == (i ? -35 : -48));
		assert(strcmp(ctx.scan_results[0].name, name) == 0);
	}

	// speaker and headphones without rendering bit, microphone, phone
	const uint32_t cod[] = {(4U << 8) | (5U << 2), (4U << 8) | (6U << 2),
	                        (4U << 8) | (4U << 2), 0x5A020CU};
	for (size_t i = 0; i < sizeof(cod) / sizeof(*cod); ++i) {
		cybt_device_t dev = {.cod = cod[i]};
		assert(cybt_device_is_audio_sink(&dev) == (i < 2));
	}

	// unknown class with sink uuid in incomplete list
	uint8_t eir_sink[] = {
		0x21, 0x22, 0x23, 0x24, 0x25, 0x26,
		0, 0, 0, (uint8_t)-70,
		0x05, 0x02, 0x0A, 0x11, 0x0B, 0x11,
	};
	event(&ctx, CYBT_EVT_INQUIRY_RESULT, eir_sink, sizeof(eir_sink));
	assert(ctx.scan_count == 2U);
	assert(ctx.scan_results[1].is_audio_sink);
	assert(ctx.scan_results[1].name[0] == '\0');

	// same address, stronger signal and name
	uint8_t eir_sink_named[] = {
		0x21, 0x22, 0x23, 0x24, 0x25, 0x26,
		0x04, 0x04, 0x24, (uint8_t)-55,
		0x04, 0x09, 'F', 'o', 'o',
	};
	event(&ctx, CYBT_EVT_INQUIRY_RESULT, eir_sink_named, sizeof(eir_sink_named));
	assert(ctx.scan_count == 2U);
	assert(ctx.scan_results[1].rssi == -55);
	assert(strcmp(ctx.scan_results[1].name, "Foo") == 0);
	assert(ctx.scan_results[1].cod == 0x240404U);
	assert(ctx.scan_results[1].is_audio_sink);

	uint8_t phone_inq[] = {
		0x31, 0x32, 0x33, 0x34, 0x35, 0x36,
		0x0C, 0x02, 0x5A, (uint8_t)-40,
		0x06, 0x09, 'P', 'h', 'o', 'n', 'e',
	};
	event(&ctx, CYBT_EVT_INQUIRY_RESULT, phone_inq, sizeof(phone_inq));
	assert(ctx.scan_count == 3U);
	assert(!ctx.scan_results[2].is_audio_sink);

	// at capacity, drop new addresses but update existing entries
	for (uint8_t i = 3U; i < CYBT_MAX_SCAN_RESULTS; i++) {
		uint8_t extra[10] = { i, 0x40, 0x41, 0x42, 0x43, 0x44, 0x0C, 0x02, 0x5A, (uint8_t)(int8_t)-65 };
		event(&ctx, CYBT_EVT_INQUIRY_RESULT, extra, sizeof(extra));
	}
	assert(ctx.scan_count == CYBT_MAX_SCAN_RESULTS);
	uint8_t overflow_inq[10] = { 0x99, 0x40, 0x41, 0x42, 0x43, 0x44, 0x04, 0x04, 0x24, (uint8_t)(int8_t)-20 };
	event(&ctx, CYBT_EVT_INQUIRY_RESULT, overflow_inq, sizeof(overflow_inq));
	assert(ctx.scan_count == CYBT_MAX_SCAN_RESULTS);
	inq[9] = (uint8_t)-25;
	event(&ctx, CYBT_EVT_INQUIRY_RESULT, inq, 10);
	assert(ctx.scan_count == CYBT_MAX_SCAN_RESULTS);
	assert(ctx.scan_results[0].rssi == -25);

	n = cybt_encode_connect_i2s(ctx.scan_results[0].bda, buf, sizeof(buf));
	assert(n == 12U && buf[1] == 0x01U && buf[2] == 0x05U && buf[11] == 0x00U);
	assert(memcmp(buf + 5, inq, 6) == 0);

	// unlike stream events, the handle follows the peer address
	uint8_t conn_evt[] = { 0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x42, 0x01 };
	ctx.state = CYBT_STATE_CONNECTING;
	memcpy(ctx.peer_bda, inq, 6);
	for (uint16_t len = 0; len < 8; ++len) {
		event(&ctx, CYBT_EVT_AUDIO_CONNECTED, conn_evt, len);
		assert(ctx.state == CYBT_STATE_CONNECTING);
	}
	n = cybt_encode_frame(CYBT_EVT_AUDIO_CONNECTED, conn_evt, sizeof(conn_evt), buf, sizeof(buf));
	buf[5] ^= 1;
	cybt_parser_feed(&parser, buf, n, feed_cb, &ctx);
	assert(ctx.state == CYBT_STATE_CONNECTING);
	buf[5] ^= 1;
	cybt_parser_feed(&parser, buf, n, feed_cb, &ctx);
	assert(ctx.state == CYBT_STATE_CONNECTED && ctx.audio_handle == 0x0142U);
	n = cybt_encode_start_stereo(ctx.audio_handle, buf, sizeof(buf));
	const uint8_t start[] = {0x19, 3, 5, 4, 0, 0x42, 1, 3, 1};
	assert(n == sizeof(start) && memcmp(buf, start, n) == 0);
	const uint8_t *handle = conn_evt + 6;
	event(&ctx, CYBT_EVT_AUDIO_STARTED, handle, 2);
	assert(ctx.state == CYBT_STATE_STREAMING);
	event(&ctx, CYBT_EVT_AUDIO_DISCONN, conn_evt, 2);
	assert(ctx.state == CYBT_STATE_STREAMING);
	event(&ctx, CYBT_EVT_AUDIO_STOPPED, handle, 2);
	assert(ctx.state == CYBT_STATE_CONNECTED);
	event(&ctx, CYBT_EVT_AUDIO_DISCONN, handle, 2);
	assert(ctx.state == CYBT_STATE_IDLE && ctx.audio_handle == 0U);

	uint8_t nv_evt[142] = {0x34, 0x12};
	for (int i = 0; i < 140; i++) {
		nv_evt[2 + i] = (uint8_t)(0xA0U + i);
	}
	event(&ctx, CYBT_EVT_NVRAM_DATA, nv_evt, sizeof(nv_evt));
	assert(ctx.bond_dirty && ctx.bond.valid);
	assert(ctx.bond.nvram_id == 0x1234U && ctx.bond.link_key_len == 140U);
	assert(ctx.bond.bda[0] == 0xA5U && ctx.bond.bda[5] == 0xA0U);

	uint8_t push_buf[200];
	n = cybt_encode_push_bond(&ctx.bond, push_buf, sizeof(push_buf));
	assert(n == 147U && push_buf[1] == 0x05U && push_buf[2] == 0x00U);
	assert(push_buf[5] == 0x34U && push_buf[6] == 0x12U && push_buf[7] == 0xA0U);

	ctx.state = CYBT_STATE_CONNECTING;
	uint8_t st_fail = 0x05U;
	event(&ctx, CYBT_EVT_AUDIO_STATUS, &st_fail, 1);
	assert(ctx.state == CYBT_STATE_IDLE);

	// extended connection event appends a status byte
	uint8_t conn9[] = {0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x55, 0x02, 0};
	const uint8_t status[] = {1, 5, 0};
	for (size_t i = 0; i < sizeof(status); ++i) {
		ctx.state = CYBT_STATE_CONNECTING;
		memcpy(ctx.peer_bda, inq, 6);
		conn9[8] = status[i];
		event(&ctx, CYBT_EVT_AUDIO_CONNECTED, conn9, sizeof(conn9));
		assert(ctx.state == (status[i] ? CYBT_STATE_IDLE : CYBT_STATE_CONNECTED));
	}
	assert(ctx.audio_handle == 0x0255U);
	cybt_core_power_off(&ctx);
	assert(ctx.state == CYBT_STATE_OFF && ctx.scan_count == 0U && !ctx.streaming_req);

	cybt_core_power_on(&ctx);
	uint8_t junk[4000];
	uint32_t rng = 0xDEADBEEFU;
	for (size_t i = 0; i < sizeof(junk); i++) {
		rng = rng * 1664525U + 1013904223U;
		junk[i] = (uint8_t)(rng >> 24);
	}
	cybt_parser_feed(&parser, junk, sizeof(junk), feed_cb, &ctx);

	printf("CYBT WICED HCI UNIT & FUZZ TESTS: PASS (frames=%u junk=%u)\n",
	       parser.frames_rx, parser.junk_bytes);
	return 0;
}
