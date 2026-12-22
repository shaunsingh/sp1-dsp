// portable wiced hci-control encoder, streaming parser, and state machine
// for the sp-1's factory stock cybt-353027-02 (cyw20706) radio
// zero rtos/zephyr dependencies so it compiles & fuzzes directly on host
#include "cybt.h"

#include <string.h>

enum {
	PARSE_SYNC = 0,
	PARSE_HDR,
	PARSE_PAYLOAD,
};

static uint16_t rd_le16(const uint8_t *p)
{
	return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static void wr_le16(uint8_t *p, uint16_t v)
{
	p[0] = (uint8_t)(v & 0xFFU);
	p[1] = (uint8_t)((v >> 8) & 0xFFU);
}

void cybt_parser_init(cybt_parser_t *p)
{
	if (!p) {
		return;
	}
	memset(p, 0, sizeof(*p));
	p->parse_state = PARSE_SYNC;
}

static void emit_frame(cybt_parser_t *p, cybt_frame_cb_t cb, void *ctx)
{
	p->frames_rx++;
	if (cb) {
		cb(ctx, &p->frame);
	}
	p->parse_state = PARSE_SYNC;
	p->hdr_pos = 0U;
	p->rx_pos = 0U;
}

void cybt_parser_feed(cybt_parser_t *p, const uint8_t *data, size_t len,
		      cybt_frame_cb_t cb, void *ctx)
{
	if (!p || !data) {
		return;
	}
	for (size_t i = 0U; i < len; i++) {
		uint8_t b = data[i];

		switch (p->parse_state) {
		case PARSE_SYNC:
			if (b == CYBT_PKT_WICED_HCI) {
				p->hdr[0] = b;
				p->hdr_pos = 1U;
				p->parse_state = PARSE_HDR;
			} else {
				p->junk_bytes++;
			}
			break;

		case PARSE_HDR:
			p->hdr[p->hdr_pos++] = b;
			if (p->hdr_pos == CYBT_HDR_LEN) {
				p->frame.opcode = rd_le16(&p->hdr[1]);
				p->frame.len = rd_le16(&p->hdr[3]);
				p->frame.stored = 0U;
				p->frame.truncated = false;
				p->rx_pos = 0U;
				if (p->frame.len == 0U) {
					emit_frame(p, cb, ctx);
				} else {
					p->parse_state = PARSE_PAYLOAD;
				}
			}
			break;

		case PARSE_PAYLOAD:
			if (p->rx_pos < CYBT_MAX_PAYLOAD) {
				p->frame.payload[p->rx_pos] = b;
				p->frame.stored++;
			} else {
				p->frame.truncated = true;
			}
			p->rx_pos++;
			if (p->rx_pos == p->frame.len) {
				emit_frame(p, cb, ctx);
			}
			break;

		default:
			p->parse_state = PARSE_SYNC;
			break;
		}
	}
}

void cybt_core_init(cybt_ctx_t *ctx)
{
	if (!ctx) {
		return;
	}
	memset(ctx, 0, sizeof(*ctx));
	ctx->state = CYBT_STATE_OFF;
	cybt_parser_init(&ctx->parser);
}

void cybt_core_power_off(cybt_ctx_t *ctx)
{
	if (!ctx) {
		return;
	}
	ctx->state = CYBT_STATE_OFF;
	ctx->streaming_req = false;
	ctx->audio_handle = 0U;
	ctx->scan_count = 0U;
	cybt_parser_init(&ctx->parser);
}

void cybt_core_power_on(cybt_ctx_t *ctx)
{
	if (!ctx) {
		return;
	}
	if (ctx->state == CYBT_STATE_OFF) {
		ctx->state = CYBT_STATE_BOOTING;
		ctx->scan_count = 0U;
		cybt_parser_init(&ctx->parser);
	}
}

size_t cybt_encode_frame(uint16_t opcode, const uint8_t *payload, uint16_t len,
			 uint8_t *out, size_t out_cap)
{
	size_t total = (size_t)CYBT_HDR_LEN + (size_t)len;

	if (!out || total > out_cap || (len > 0U && !payload)) {
		return 0U;
	}
	out[0] = CYBT_PKT_WICED_HCI;
	wr_le16(&out[1], opcode);
	wr_le16(&out[3], len);
	if (len > 0U) {
		memcpy(&out[CYBT_HDR_LEN], payload, len);
	}
	return total;
}

size_t cybt_encode_push_bond(const cybt_bond_t *bond, uint8_t *out, size_t out_cap)
{
	if (!bond || !bond->valid || bond->link_key_len > CYBT_MAX_BOND_LEN) {
		return 0U;
	}
	uint8_t payload[2U + CYBT_MAX_BOND_LEN];

	wr_le16(&payload[0], bond->nvram_id);
	memcpy(&payload[2], bond->link_key, bond->link_key_len);
	return cybt_encode_frame(CYBT_CMD_PUSH_BOND, payload,
				 (uint16_t)(2U + bond->link_key_len), out, out_cap);
}

size_t cybt_encode_inquiry(bool start, uint8_t *out, size_t out_cap)
{
	uint8_t flag = start ? 1U : 0U;

	return cybt_encode_frame(CYBT_CMD_INQUIRY, &flag, 1U, out, out_cap);
}

size_t cybt_encode_connect_i2s(const uint8_t bda[6], uint8_t *out, size_t out_cap)
{
	if (!bda) {
		return 0U;
	}
	uint8_t payload[7];

	memcpy(&payload[0], bda, 6U);
	payload[6] = CYBT_AUDIO_ROUTE_I2S; // tap shared 48 khz i2s tx bus
	return cybt_encode_frame(CYBT_CMD_CONNECT_I2S, payload, sizeof(payload), out, out_cap);
}

size_t cybt_encode_start_stereo(uint16_t handle, uint8_t *out, size_t out_cap)
{
	// audio handle (le16) + audio route=i2s + sampling_freq=48khz + channels=stereo
	uint8_t payload[5];

	wr_le16(&payload[0], handle);
	payload[2] = CYBT_AUDIO_ROUTE_I2S;
	payload[3] = CYBT_AUDIO_SF_48K;
	payload[4] = CYBT_AUDIO_CH_STEREO;
	return cybt_encode_frame(CYBT_CMD_START_STEREO, payload, sizeof(payload), out, out_cap);
}

size_t cybt_encode_stop_stereo(uint16_t handle, uint8_t *out, size_t out_cap)
{
	uint8_t payload[2];

	wr_le16(payload, handle);
	return cybt_encode_frame(CYBT_CMD_STOP_STEREO, payload, sizeof(payload), out, out_cap);
}

size_t cybt_encode_disconnect(uint16_t handle, uint8_t *out, size_t out_cap)
{
	uint8_t payload[2];

	wr_le16(payload, handle);
	return cybt_encode_frame(CYBT_CMD_DISCONNECT, payload, sizeof(payload), out, out_cap);
}

static void extract_eir_name(const uint8_t *eir, size_t eir_len,
			     char out[CYBT_MAX_NAME_LEN])
{
	out[0] = '\0';
	size_t i = 0U;

	while (i + 1U < eir_len) {
		uint8_t field_len = eir[i];

		if (field_len == 0U || i + 1U + field_len > eir_len) {
			break;
		}
		uint8_t ad_type = eir[i + 1U];

		if (ad_type == 0x09U || ad_type == 0x08U) { // complete/short local name
			size_t n = field_len - 1U;

			if (n >= CYBT_MAX_NAME_LEN) {
				n = CYBT_MAX_NAME_LEN - 1U;
			}
			for (size_t k = 0U; k < n; k++) {
				uint8_t c = eir[i + 2U + k];

				out[k] = (c >= 0x20U && c <= 0x7EU) ? (char)c : '?';
			}
			out[n] = '\0';
			return;
		}
		i += (size_t)field_len + 1U;
	}
}

bool cybt_core_parse_inquiry_result(const cybt_frame_t *frame, cybt_device_t *out)
{
	if (!frame || !out || frame->opcode != CYBT_EVT_INQUIRY_RESULT || frame->stored < 10U) {
		return false;
	}
	memset(out, 0, sizeof(*out));
	memcpy(out->bda, &frame->payload[0], 6U);
	out->cod = (uint32_t)frame->payload[6] |
		   ((uint32_t)frame->payload[7] << 8) |
		   ((uint32_t)frame->payload[8] << 16);
	out->rssi = (int8_t)frame->payload[9];
	if (frame->stored > 10U) {
		extract_eir_name(&frame->payload[10], frame->stored - 10U, out->name);
	}
	return true;
}

void cybt_core_handle_frame(cybt_ctx_t *ctx, const cybt_frame_t *frame)
{
	if (!ctx || !frame || ctx->state == CYBT_STATE_OFF) {
		return;
	}

	switch (frame->opcode) {
	case CYBT_EVT_DEVICE_STARTED:
		ctx->state = CYBT_STATE_IDLE;
		break;

	case CYBT_EVT_INQUIRY_RESULT: {
		cybt_device_t dev;

		if (ctx->scan_count < CYBT_MAX_SCAN_RESULTS &&
		    cybt_core_parse_inquiry_result(frame, &dev)) {
			ctx->scan_results[ctx->scan_count++] = dev;
		}
		break;
	}

	case CYBT_EVT_INQUIRY_COMPLETE:
		if (ctx->state == CYBT_STATE_SCANNING) {
			ctx->state = CYBT_STATE_IDLE;
		}
		break;

	case CYBT_EVT_NVRAM_DATA:
		if (frame->stored >= 2U) {
			uint16_t id = rd_le16(&frame->payload[0]);
			uint16_t klen = (uint16_t)(frame->stored - 2U);

			if (klen <= CYBT_MAX_BOND_LEN) {
				ctx->bond.nvram_id = id;
				ctx->bond.link_key_len = (uint8_t)klen;
				memcpy(ctx->bond.link_key, &frame->payload[2], klen);
				memcpy(ctx->bond.bda, ctx->peer_bda, 6U);
				ctx->bond.valid = true;
				ctx->bond_dirty = true;
			}
		}
		break;

	case CYBT_EVT_AUDIO_CONNECTED:
		if (frame->stored >= 2U) {
			ctx->audio_handle = rd_le16(&frame->payload[0]);
		}
		ctx->state = CYBT_STATE_CONNECTED;
		break;

	case CYBT_EVT_AUDIO_NO_SERVICE:
	case CYBT_EVT_AUDIO_FAILED:
	case CYBT_EVT_AUDIO_DISCONN:
		ctx->audio_handle = 0U;
		ctx->streaming_req = false;
		if (ctx->state != CYBT_STATE_OFF) {
			ctx->state = CYBT_STATE_IDLE;
		}
		break;

	case CYBT_EVT_AUDIO_STARTED:
		ctx->state = CYBT_STATE_STREAMING;
		break;

	case CYBT_EVT_AUDIO_STOPPED:
		if (ctx->state == CYBT_STATE_STREAMING) {
			ctx->state = CYBT_STATE_CONNECTED;
		}
		break;

	default:
		break;
	}
}

const char *cybt_state_name(cybt_state_t st)
{
	switch (st) {
	case CYBT_STATE_OFF:        return "OFF";
	case CYBT_STATE_BOOTING:    return "BOOTING";
	case CYBT_STATE_IDLE:       return "IDLE";
	case CYBT_STATE_SCANNING:   return "SCANNING";
	case CYBT_STATE_CONNECTING: return "CONNECTING";
	case CYBT_STATE_CONNECTED:  return "CONNECTED";
	case CYBT_STATE_STREAMING:  return "STREAMING";
	default:                    return "UNKNOWN";
	}
}
