/*
 *
 * Host unit & fuzz test for portable WICED HCI-Control encoder/parser/state machine
 * (proto/cybt_hci_core.c). Built with -fsanitize=address,undefined -Wall -Wextra -Werror.
 */
#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "cybt.h"

static void feed_cb(void *ctx, const cybt_frame_t *frame)
{
	cybt_core_handle_frame((cybt_ctx_t *)ctx, frame);
}

int main(void)
{
	cybt_ctx_t ctx;
	uint8_t buf[256];

	cybt_core_init(&ctx);
	assert(ctx.state == CYBT_STATE_OFF);

	/* 1. Reset/power-down invariant: frames ignored while OFF */
	size_t n = cybt_encode_frame(CYBT_EVT_DEVICE_STARTED, NULL, 0, buf, sizeof(buf));
	assert(n == 5U && buf[0] == 0x19U && buf[1] == 0x05U && buf[2] == 0x00U);
	cybt_parser_feed(&ctx.parser, buf, n, feed_cb, &ctx);
	assert(ctx.state == CYBT_STATE_OFF);

	/* 2. Power on -> BOOTING -> DEVICE_STARTED -> IDLE */
	cybt_core_power_on(&ctx);
	assert(ctx.state == CYBT_STATE_BOOTING);
	cybt_parser_feed(&ctx.parser, buf, n, feed_cb, &ctx);
	assert(ctx.state == CYBT_STATE_IDLE);

	/* 3. Inquiry command & EIR name parsing (Dyson Zone) */
	n = cybt_encode_inquiry(true, buf, sizeof(buf));
	assert(n == 6U && buf[1] == 0x07U && buf[5] == 0x01U);

	const char *name = "Dyson Zone";
	uint8_t inq[32];
	size_t name_len = strlen(name);
	inq[0] = 0x11; inq[1] = 0x22; inq[2] = 0x33; inq[3] = 0x44; inq[4] = 0x55; inq[5] = 0x66;
	inq[6] = 0x04; inq[7] = 0x04; inq[8] = 0x24; /* Audio/Video major class */
	inq[9] = (uint8_t)(int8_t)-48;
	inq[10] = (uint8_t)(name_len + 1U);
	inq[11] = 0x09U; /* Complete Local Name */
	memcpy(&inq[12], name, name_len);
	uint16_t inq_len = (uint16_t)(12U + name_len);

	n = cybt_encode_frame(CYBT_EVT_INQUIRY_RESULT, inq, inq_len, buf, sizeof(buf));
	ctx.state = CYBT_STATE_SCANNING;
	cybt_parser_feed(&ctx.parser, buf, n, feed_cb, &ctx);
	assert(ctx.scan_count == 1U);
	assert(strcmp(ctx.scan_results[0].name, "Dyson Zone") == 0);
	assert(ctx.scan_results[0].rssi == -48);
	assert(ctx.scan_results[0].bda[0] == 0x11U && ctx.scan_results[0].bda[5] == 0x66U);

	/* 4. CONNECT_I2S (0x0501, route=0) & START_STEREO (0x0503) encoding */
	n = cybt_encode_connect_i2s(ctx.scan_results[0].bda, buf, sizeof(buf));
	assert(n == 12U && buf[1] == 0x01U && buf[2] == 0x05U && buf[11] == 0x00U);
	n = cybt_encode_start_stereo(0x0042U, buf, sizeof(buf));
	assert(n == 10U && buf[1] == 0x03U && buf[2] == 0x05U && buf[5] == 0x42U && buf[6] == 0x00U && buf[7] == 0x00U && buf[8] == 0x03U && buf[9] == 0x01U);

	/* 5. Connected -> Streaming -> Stopped -> Disconnected transitions */
	uint8_t conn_evt[2] = { 0x42U, 0x00U };
	n = cybt_encode_frame(CYBT_EVT_AUDIO_CONNECTED, conn_evt, sizeof(conn_evt), buf, sizeof(buf));
	cybt_parser_feed(&ctx.parser, buf, n, feed_cb, &ctx);
	assert(ctx.state == CYBT_STATE_CONNECTED && ctx.audio_handle == 0x0042U);
	n = cybt_encode_frame(CYBT_EVT_AUDIO_STARTED, NULL, 0, buf, sizeof(buf));
	cybt_parser_feed(&ctx.parser, buf, n, feed_cb, &ctx);
	assert(ctx.state == CYBT_STATE_STREAMING);
	n = cybt_encode_frame(CYBT_EVT_AUDIO_STOPPED, NULL, 0, buf, sizeof(buf));
	cybt_parser_feed(&ctx.parser, buf, n, feed_cb, &ctx);
	assert(ctx.state == CYBT_STATE_CONNECTED);
	n = cybt_encode_frame(CYBT_EVT_AUDIO_DISCONN, NULL, 0, buf, sizeof(buf));
	cybt_parser_feed(&ctx.parser, buf, n, feed_cb, &ctx);
	assert(ctx.state == CYBT_STATE_IDLE && ctx.audio_handle == 0U);

	/* 6. Bond serialization & round-trip */
	uint8_t nv_evt[18];
	nv_evt[0] = 0x34U; nv_evt[1] = 0x12U; /* nvram_id = 0x1234 */
	for (int i = 0; i < 16; i++) {
		nv_evt[2 + i] = (uint8_t)(0xA0U + i);
	}
	n = cybt_encode_frame(CYBT_EVT_NVRAM_DATA, nv_evt, sizeof(nv_evt), buf, sizeof(buf));
	cybt_parser_feed(&ctx.parser, buf, n, feed_cb, &ctx);
	assert(ctx.bond_dirty && ctx.bond.valid);
	assert(ctx.bond.nvram_id == 0x1234U && ctx.bond.link_key_len == 16U);

	uint8_t push_buf[128];
	n = cybt_encode_push_bond(&ctx.bond, push_buf, sizeof(push_buf));
	assert(n == 23U && push_buf[1] == 0x05U && push_buf[2] == 0x00U);
	assert(push_buf[5] == 0x34U && push_buf[6] == 0x12U && push_buf[7] == 0xA0U);

	/* 7. Power off clears state */
	cybt_core_power_off(&ctx);
	assert(ctx.state == CYBT_STATE_OFF && ctx.scan_count == 0U && !ctx.streaming_req);

	/* 8. Malformed / junk UART byte fuzzing (4,000 bytes) */
	cybt_core_power_on(&ctx);
	uint8_t junk[4000];
	uint32_t rng = 0xDEADBEEFU;
	for (size_t i = 0; i < sizeof(junk); i++) {
		rng = rng * 1664525U + 1013904223U;
		junk[i] = (uint8_t)(rng >> 24);
	}
	cybt_parser_feed(&ctx.parser, junk, sizeof(junk), feed_cb, &ctx);

	printf("CYBT WICED HCI UNIT & FUZZ TESTS: PASS (frames=%u junk=%u)\n",
	       ctx.parser.frames_rx, ctx.parser.junk_bytes);
	return 0;
}
