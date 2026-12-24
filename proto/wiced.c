#include "wiced.h"
#include "bytes.h"

#include <string.h>

enum {
	PARSE_SYNC = 0,
	PARSE_HDR,
	PARSE_PAYLOAD,
};

void cybt_parser_init(cybt_parser_t *p)
{
	if (p) memset(p, 0, sizeof(*p));
}

void cybt_parser_feed(cybt_parser_t *p, const uint8_t *data, size_t len,
		      cybt_frame_cb_t cb, void *ctx)
{
	if (!p || !data) return;
	cybt_frame_t *f = &p->frame;
	for (size_t i = 0; i < len; i++) {
		uint8_t b = data[i];
		switch (p->parse_state) {
		case PARSE_SYNC:
			if (b != CYBT_PKT_WICED_HCI) {
				p->junk_bytes++;
				continue;
			}
			p->hdr[0] = b;
			p->hdr_pos = 1;
			p->parse_state = PARSE_HDR;
			continue;
		case PARSE_HDR:
			p->hdr[p->hdr_pos++] = b;
			if (p->hdr_pos != CYBT_HDR_LEN) continue;
			f->opcode = cybt_rd16(p->hdr + 1);
			f->len = cybt_rd16(p->hdr + 3);
			f->stored = p->rx_pos = 0;
			f->truncated = false;
			if (f->len > CYBT_MAX_WIRE_LEN) {
				p->junk_bytes += CYBT_HDR_LEN;
				p->parse_state = PARSE_SYNC;
				p->hdr_pos = 0;
				continue;
			}
			if (f->len) {
				p->parse_state = PARSE_PAYLOAD;
				continue;
			}
			break;
		case PARSE_PAYLOAD: {
			const size_t left = (size_t)(f->len - p->rx_pos);
			const size_t n = len - i < left ? len - i : left;
			const size_t room = (size_t)(CYBT_MAX_PAYLOAD - f->stored);
			const size_t keep = n < room ? n : room;

			sp1_bytes(f->payload + f->stored, data + i, keep);
			f->stored = (uint16_t)(f->stored + keep);
			if (keep < n) f->truncated = true;
			p->rx_pos = (uint16_t)(p->rx_pos + n);
			i += n - 1U;
			if (p->rx_pos != f->len) continue;
			break;
		}
		default:
			p->parse_state = PARSE_SYNC;
			continue;
		}
		p->frames_rx++;
		if (cb) cb(ctx, f);
		p->parse_state = PARSE_SYNC;
		p->hdr_pos = 0;
		p->rx_pos = 0;
	}
}

void cybt_core_init(cybt_ctx_t *ctx)
{
	if (ctx) memset(ctx, 0, sizeof(*ctx));
}

void cybt_core_power_off(cybt_ctx_t *ctx)
{
	if (!ctx) return;
	ctx->state = CYBT_STATE_OFF;
	ctx->disconnected = false;
	ctx->streaming_req = false;
	ctx->audio_handle = 0U;
	ctx->scan_count = 0U;
	memset(&ctx->phone, 0, sizeof(ctx->phone));
}

void cybt_core_power_on(cybt_ctx_t *ctx)
{
	if (ctx && ctx->state == CYBT_STATE_OFF) {
		ctx->state = CYBT_STATE_BOOTING;
		ctx->scan_count = 0U;
	}
}

size_t cybt_encode_frame(uint16_t opcode, const uint8_t *payload, uint16_t len,
			 uint8_t *out, size_t out_cap)
{
	size_t total = CYBT_HDR_LEN + (size_t)len;
	if (!out || total > out_cap || (len && !payload)) return 0;
	out[0] = CYBT_PKT_WICED_HCI;
	cybt_wr16(out + 1, opcode);
	cybt_wr16(out + 3, len);
	if (len) memcpy(out + CYBT_HDR_LEN, payload, len);
	return total;
}

size_t cybt_encode_push_bond(const cybt_bond_t *bond, uint8_t *out, size_t out_cap)
{
	if (!bond || !bond->valid || bond->link_key_len > CYBT_MAX_BOND_LEN) return 0;
	uint8_t payload[2U + CYBT_MAX_BOND_LEN];
	cybt_wr16(payload, bond->nvram_id);
	memcpy(payload + 2, bond->link_key, bond->link_key_len);
	return cybt_encode_frame(CYBT_CMD_PUSH_BOND, payload,
				 (uint16_t)(2U + bond->link_key_len), out, out_cap);
}

size_t cybt_encode_inquiry(bool start, uint8_t *out, size_t out_cap)
{
	uint8_t flag = start;
	return cybt_encode_frame(CYBT_CMD_INQUIRY, &flag, 1U, out, out_cap);
}

size_t cybt_encode_connect_i2s(const uint8_t bda[6], uint8_t *out, size_t out_cap)
{
	if (!bda) return 0;
	uint8_t payload[7] = { [6] = CYBT_AUDIO_ROUTE_I2S };
	memcpy(payload, bda, 6U);
	return cybt_encode_frame(CYBT_CMD_CONNECT_I2S, payload, sizeof(payload), out, out_cap);
}

size_t cybt_encode_start_stereo(uint16_t handle, uint8_t *out, size_t out_cap)
{
	uint8_t payload[4] = { [2] = CYBT_AUDIO_SF_48K, CYBT_AUDIO_CH_STEREO };
	cybt_wr16(payload, handle);
	return cybt_encode_frame(CYBT_CMD_START_STEREO, payload, sizeof(payload), out, out_cap);
}

static size_t encode_handle(uint16_t opcode, uint16_t handle, uint8_t *out, size_t out_cap)
{
	uint8_t payload[2];
	cybt_wr16(payload, handle);
	return cybt_encode_frame(opcode, payload, sizeof(payload), out, out_cap);
}

size_t cybt_encode_stop_stereo(uint16_t handle, uint8_t *out, size_t out_cap)
{
	return encode_handle(CYBT_CMD_STOP_STEREO, handle, out, out_cap);
}

size_t cybt_encode_disconnect(uint16_t handle, uint8_t *out, size_t out_cap)
{
	return encode_handle(CYBT_CMD_DISCONNECT, handle, out, out_cap);
}

static bool zone_name(const char *name)
{
	static const char *const known[] = { "dyson", "zone", "wp01" };

	for (size_t k = 0; k < sizeof(known) / sizeof(*known); ++k) {
		size_t i = 0;

		while (known[k][i] && ((uint8_t)name[i] | 0x20U) == (uint8_t)known[k][i]) ++i;
		// digits already carry the bit that folds the case
		if (!known[k][i]) return true;
	}
	return false;
}

static void parse_eir(cybt_device_t *dev, const uint8_t *eir, size_t len)
{
	static const uint8_t service[] = {
		0xA4U, 0xD0U, 0x87U, 0xA7U, 0xB4U, 0xD1U, 0x79U, 0x89U, 0x2DU, 0x45U, 0x37U, 0x1CU,
	};
	bool named = false;
	while (len >= 2U) {
		size_t field = eir[0];
		if (!field || field >= len) break;
		uint8_t type = eir[1];
		if (!named && (type == 0x08U || type == 0x09U)) {
			// first local name wins, even if empty
			named = true;
			for (size_t i = 0; i + 1 < field && i + 1 < sizeof(dev->name); i++) {
				uint8_t c = eir[i + 2];
				dev->name[i] = c >= 0x20U && c <= 0x7EU ? (char)c : '?';
			}
		} else if (type == 0x02U || type == 0x03U) {
			for (size_t i = 2; i < field; i += 2) {
				if (cybt_rd16(eir + i) == 0x110BU) dev->is_audio_sink = true;
			}
		} else if ((type == 0x06U || type == 0x07U) && field >= 17U) {
			dev->zone |= !memcmp(eir + 2, service, sizeof(service)) && eir[16] == 0xD1U && eir[17] == 0x2DU;
		}
		eir += field + 1;
		len -= field + 1;
	}
}

static bool av_class(const cybt_device_t *dev) { return ((dev->cod >> 8) & 0x1FU) == 4U; }

bool cybt_device_is_audio_sink(const cybt_device_t *dev)
{
	// headset, hands-free, loudspeaker, headphones, portable, car, hifi
	static const uint32_t listens = 1U << 1 | 1U << 2 | 1U << 5 | 1U << 6 | 1U << 7 | 1U << 8 | 1U << 10;

	if (!dev) return false;
	const uint32_t minor = (dev->cod >> 2) & 0x3FU;

	if (!av_class(dev)) return dev->is_audio_sink;
	if (minor < 32U && (listens >> minor & 1U)) return true;
	// microphones, set-top boxes and everything with a picture stay out even when they list the service
	return dev->is_audio_sink && minor != 4U && minor != 9U && minor < 11U;
}

unsigned cybt_sink_rank(const cybt_device_t *dev, const uint8_t *bonded)
{
	if (bonded && !memcmp(dev->bda, bonded, 6U)) return 3U;
	if (dev->zone) return 2U;
	return cybt_device_is_audio_sink(dev) ? 1U : 0U;
}

const uint8_t *cybt_headset(const cybt_ctx_t *ctx)
{
	if (ctx->v2) return ctx->peer_ok & (1U << CYBT_PEER_HEADSET) ? ctx->peer[CYBT_PEER_HEADSET] + 1 : NULL;
	return ctx->bond.valid ? ctx->bond.bda : NULL;
}

static bool listed(const uint8_t *bda, const uint8_t *list, uint8_t n)
{
	for (; n; --n, list += 6) {
		if (!memcmp(bda, list, 6U)) return true;
	}
	return false;
}

static int pick(const cybt_ctx_t *ctx, bool strict, const uint8_t *skip, uint8_t n)
{
	int best = -1;
	unsigned top = 0U;

	for (uint8_t i = 0U; i < ctx->scan_count; i++) {
		const cybt_device_t *d = &ctx->scan_results[i];
		const unsigned rank = cybt_sink_rank(d, cybt_headset(ctx));

		if (strict && (!av_class(d) || !cybt_device_is_audio_sink(d) || listed(d->bda, skip, n))) continue;
		if (!rank || rank < top || (rank == top && d->rssi <= ctx->scan_results[best].rssi)) continue;
		top = rank;
		best = i;
	}
	return best;
}

int cybt_best_sink(const cybt_ctx_t *ctx) { return pick(ctx, false, NULL, 0U); }
int cybt_next_sink(const cybt_ctx_t *ctx, const uint8_t *skip, uint8_t n) { return pick(ctx, true, skip, n); }

bool cybt_peer_load(cybt_ctx_t *ctx, uint8_t slot, const uint8_t rec[CYBT_PEER_LEN])
{
	if (slot > CYBT_PEER_PHONE || rec[0] != slot) return false;
	memcpy(ctx->peer[slot], rec, CYBT_PEER_LEN);
	ctx->peer_ok |= (uint8_t)(1U << slot);
	return true;
}

bool cybt_core_parse_inquiry_result(const cybt_frame_t *frame, cybt_device_t *out)
{
	if (!frame || !out || frame->opcode != CYBT_EVT_INQUIRY_RESULT || frame->stored < 10U) {
		return false;
	}
	memset(out, 0, sizeof(*out));
	memcpy(out->bda, frame->payload, 6U);
	out->cod = cybt_rd16(frame->payload + 6) | ((uint32_t)frame->payload[8] << 16);
	out->rssi = (int8_t)frame->payload[9];
	parse_eir(out, frame->payload + 10, frame->stored - 10U);
	out->is_audio_sink = cybt_device_is_audio_sink(out);
	// the brand makes other things too
	out->zone |= zone_name(out->name) && out->is_audio_sink;
	return true;
}

static void connect_failed(cybt_ctx_t *ctx)
{
	if (ctx->state != CYBT_STATE_CONNECTING) return;
	ctx->streaming_req = false;
	ctx->state = CYBT_STATE_IDLE;
}

// v2 numbers its phone endpoints from one, the headset link reports an l2cap channel from 0x40 up
static bool phone_frame(cybt_ctx_t *ctx, const cybt_frame_t *frame)
{
	const bool link = frame->opcode == CYBT_EVT_AUDIO_CONNECTED;

	if (!ctx->v2 || (!link && frame->opcode != CYBT_EVT_AUDIO_DISCONN && frame->opcode != CYBT_EVT_AUDIO_STARTED &&
			 frame->opcode != CYBT_EVT_AUDIO_STOPPED)) return false;
	if (frame->stored < (link ? 10U : 2U)) return false;
	const uint16_t handle = cybt_rd16(frame->payload + (link ? 6 : 0));

	if (handle >= 0x40U) return false;
	if (link) {
		if (frame->payload[8]) return true;
		ctx->phone.linked = true;
		ctx->phone.streaming = false;
		ctx->phone.handle = handle;
		ctx->phone.codec = frame->payload[9];
		memcpy(ctx->phone.bda, frame->payload, 6U);
	} else if (ctx->phone.linked && handle == ctx->phone.handle) {
		ctx->phone.streaming = frame->opcode == CYBT_EVT_AUDIO_STARTED;
		ctx->phone.linked = frame->opcode != CYBT_EVT_AUDIO_DISCONN;
	}
	return true;
}

void cybt_core_handle_frame(cybt_ctx_t *ctx, const cybt_frame_t *frame)
{
	if (!ctx || !frame || frame->truncated || ctx->state == CYBT_STATE_OFF) {
		return;
	}
	if (phone_frame(ctx, frame)) return;

	switch (frame->opcode) {
	case CYBT_EVT_DEVICE_STARTED:
		ctx->audio_handle = 0U;
		ctx->streaming_req = false;
		ctx->scan_count = 0U;
		memset(ctx->peer_bda, 0, sizeof(ctx->peer_bda));
		memset(&ctx->phone, 0, sizeof(ctx->phone));
		ctx->state = CYBT_STATE_IDLE;
		break;

	case CYBT_EVT_INQUIRY_RESULT: {
		cybt_device_t dev;
		if (!cybt_core_parse_inquiry_result(frame, &dev)) break;
		for (uint8_t i = 0; i < ctx->scan_count; i++) {
			cybt_device_t *dst = &ctx->scan_results[i];
			if (memcmp(dst->bda, dev.bda, 6U)) continue;
			if (dev.rssi > dst->rssi) dst->rssi = dev.rssi;
			if (!dst->name[0] && dev.name[0]) memcpy(dst->name, dev.name, sizeof(dst->name));
			if (!dst->cod) dst->cod = dev.cod;
			dst->is_audio_sink |= dev.is_audio_sink;
			dst->is_audio_sink = cybt_device_is_audio_sink(dst);
			dst->zone |= dev.zone;
			return;
		}
		if (ctx->scan_count < CYBT_MAX_SCAN_RESULTS) {
			ctx->scan_results[ctx->scan_count++] = dev;
			break;
		}
		// a full list still makes room for a better match
		for (uint8_t i = CYBT_MAX_SCAN_RESULTS; i-- > 0U;) {
			if (cybt_sink_rank(&ctx->scan_results[i], cybt_headset(ctx)) >= cybt_sink_rank(&dev, cybt_headset(ctx))) continue;
			ctx->scan_results[i] = dev;
			break;
		}
		break;
	}

	case CYBT_EVT_INQUIRY_COMPLETE:
		if (ctx->state == CYBT_STATE_SCANNING) {
			ctx->state = CYBT_STATE_IDLE;
		}
		break;

	case CYBT_EVT_NVRAM_DATA: {
		if (ctx->v2) {
			if (frame->stored == CYBT_PEER_LEN && cybt_peer_load(ctx, frame->payload[0], frame->payload)) {
				ctx->peer_dirty |= (uint8_t)(1U << frame->payload[0]);
			}
			break;
		}
		if (frame->stored < 2U || frame->stored > 2U + CYBT_MAX_BOND_LEN) break;
		cybt_bond_t *bond = &ctx->bond;
		bond->nvram_id = cybt_rd16(frame->payload);
		bond->link_key_len = (uint8_t)(frame->stored - 2U);
		memcpy(bond->link_key, frame->payload + 2, bond->link_key_len);
		if (bond->link_key_len >= 6U) {
			// wiced sec_keys starts with the reversed peer address
			cybt_reverse_bda(bond->bda, bond->link_key);
		} else {
			memcpy(bond->bda, ctx->peer_bda, 6U);
		}
		bond->valid = true;
		ctx->bond_dirty = true;
		break;
	}

	case CYBT_EVT_AUDIO_CONNECTED:
		// bd_addr (same wire order as inquiry), le16 avdt handle, optional status byte (0=ok)
		if (frame->stored < 8U) return;
		if (cybt_audio_up(ctx->state)) {
			// v2 opens the same headset again in the other sbc mode when the first one fails to start
			if (!ctx->v2 || memcmp(ctx->peer_bda, frame->payload, 6U)) return;
			// a repeat for the running stream, a real reopen stops or closes it first
			if (ctx->state == CYBT_STATE_STREAMING && cybt_rd16(frame->payload + 6) == ctx->audio_handle) return;
			ctx->state = CYBT_STATE_CONNECTED;
		}
		if (ctx->state == CYBT_STATE_CONNECTING && memcmp(ctx->peer_bda, frame->payload, 6U)) return;
		if (frame->stored >= 9U && frame->payload[8]) {
			connect_failed(ctx);
			break;
		}
		memcpy(ctx->peer_bda, frame->payload, 6U);
		ctx->audio_handle = cybt_rd16(frame->payload + 6);
		ctx->streaming_req = false;
		ctx->state = CYBT_STATE_CONNECTED;
		break;

	case CYBT_EVT_AUDIO_STATUS:
		if (frame->stored && frame->payload[0] > 1U) connect_failed(ctx);
		break;
	case CYBT_EVT_AUDIO_NO_SERVICE:
	case CYBT_EVT_AUDIO_FAILED:
		connect_failed(ctx);
		break;

	case CYBT_EVT_AUDIO_DISCONN:
	case CYBT_EVT_AUDIO_STARTED:
	case CYBT_EVT_AUDIO_STOPPED:
		if (!cybt_audio_up(ctx->state) ||
		    frame->stored < 2U || cybt_rd16(frame->payload) != ctx->audio_handle) break;
		if (frame->opcode == CYBT_EVT_AUDIO_DISCONN) {
			ctx->disconnected = true;
			ctx->audio_handle = 0U;
			ctx->streaming_req = false;
			ctx->state = CYBT_STATE_IDLE;
		} else if (frame->opcode == CYBT_EVT_AUDIO_STARTED) {
			ctx->state = CYBT_STATE_STREAMING;
		} else {
			ctx->state = CYBT_STATE_CONNECTED;
			ctx->streaming_req = false;
		}
		break;

	default:
		break;
	}
}

const char *cybt_state_name(cybt_state_t st)
{
	static const char *const names[] = {
		"OFF", "BOOTING", "IDLE", "SCANNING", "CONNECTING", "CONNECTED", "STREAMING"
	};
	return (unsigned)st < sizeof(names) / sizeof(*names) ? names[st] : "UNKNOWN";
}
