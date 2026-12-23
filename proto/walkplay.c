// on-chip 48k df2t biquads, ignores incoming 96k q2.30 bytes
#include "walkplay.h"
#include "../dsp/data/presets.h"

#include <math.h>
#include <string.h>

static uint16_t rd_le16(const uint8_t *p)
{
	return (uint16_t)(p[0] | (p[1] << 8));
}

static void wr_le16(uint8_t *p, uint16_t v)
{
	p[0] = (uint8_t)v;
	p[1] = (uint8_t)(v >> 8);
}

static void wr_q30(uint8_t *p, float x)
{
	double scaled = (double)x * 1073741824.0;
	int32_t v = scaled > INT32_MAX ? INT32_MAX :
		    scaled < INT32_MIN ? INT32_MIN : (int32_t)llround(scaled);
	wr_le16(p, (uint16_t)v);
	wr_le16(p + 2, (uint16_t)((uint32_t)v >> 16));
}

static const sp1_peq_type_t filters[] = {
	[WP_FILTER_LSQ] = SP1_PEQ_LOW_SHELF,
	[WP_FILTER_PK] = SP1_PEQ_PEAKING,
	[WP_FILTER_HSQ] = SP1_PEQ_HIGH_SHELF,
	[WP_FILTER_LP] = SP1_PEQ_LOW_PASS,
	[WP_FILTER_HP] = SP1_PEQ_HIGH_PASS,
};

wp_filter_type_t wp_peq_type_to_wire(sp1_peq_type_t t)
{
	for (unsigned i = WP_FILTER_LSQ; i <= WP_FILTER_HP; i++) {
		if (filters[i] == t) return (wp_filter_type_t)i;
	}
	return WP_FILTER_PK;
}

sp1_peq_type_t wp_wire_to_peq_type(uint8_t b)
{
	return b >= WP_FILTER_LSQ && b <= WP_FILTER_HP ? filters[b] : SP1_PEQ_PEAKING;
}

static float clamp_f32(float x, float lo, float hi)
{
	return x < lo ? lo : x > hi ? hi : x;
}

void wp_proto_init(wp_proto_state_t *st, const wp_proto_ops_t *ops, void *ctx)
{
	if (!st) return;
	memset(st, 0, sizeof(*st));
	st->live = g_sp1_default_presets[0];
	st->staged = st->live;
	st->active_slot_id = WP_DEFAULT_SLOT_ID;
	st->dac_filter = 1; // fast-ll
	st->ops = ops;
	st->ctx = ctx;
}

static void encode_band(const sp1_peq_band_cfg_t *b, uint8_t *out)
{
	out[33] = (uint8_t)wp_peq_type_to_wire(b->type);
	if (b->enabled && b->freq_hz >= 10.0f && b->freq_hz <= 24000.0f && b->q > 0.0f) {
		sp1_biquad_f32_t bq = { .b0 = 1.0f };
		(void)sp1_peq_design_biquad(b, (float)SP1_SAMPLE_RATE_HZ, &bq);
		wr_q30(out + 7, bq.b0);
		wr_q30(out + 11, bq.b1);
		wr_q30(out + 15, bq.b2);
		wr_q30(out + 19, bq.a1_neg);
		wr_q30(out + 23, bq.a2_neg);
		wr_le16(out + 27, (uint16_t)llround(b->freq_hz));
		wr_le16(out + 29, (uint16_t)llround(clamp_f32(b->q * 256.0f, 0.0f, 65535.0f)));
		wr_le16(out + 31, (uint16_t)llround(clamp_f32(b->gain_db * 256.0f, -32768.0f, 32767.0f)));
	}
}

static sp1_peq_band_cfg_t decode_band(const uint8_t *data)
{
	sp1_peq_band_cfg_t band = { .type = wp_wire_to_peq_type(data[33]) };
	uint16_t freq = rd_le16(data + 27), q = rd_le16(data + 29);
	if (freq && freq != UINT16_MAX && q) {
		band.enabled = true;
		band.freq_hz = clamp_f32(freq, 10.0f, 22000.0f);
		band.q = clamp_f32(q / 256.0f, 0.1f, 20.0f);
		band.gain_db = clamp_f32((int16_t)rd_le16(data + 31) / 256.0f, -24.0f, 24.0f);
	}
	return band;
}

static bool read_reply(const wp_proto_state_t *st, uint8_t cmd, const uint8_t *data,
		       size_t len, uint8_t *out)
{
	uint8_t count = 1;
	switch (cmd) {
	case WP_CMD_VERSION:
		count = 3;
		memcpy(out + 3, "1.0", count);
		break;
	case WP_CMD_PEQ_VALUES: {
		// short slot queries return band zero, stop filter discovery at band ten
		uint8_t index = len >= 5 ? data[4] : 0;
		if (index >= SP1_PEQ_MAX_BANDS) return false;
		count = 0x18;
		out[4] = index;
		encode_band(&st->live.bands[index], out);
		out[35] = st->active_slot_id;
		break;
	}
	case WP_CMD_GLOBAL_GAIN:
		count = 2;
		out[4] = (uint8_t)llround(clamp_f32(st->live.preamp_db, -24.0f, 12.0f));
		break;
	case WP_CMD_MIC_GAIN:
		count = 2; // no mic trace
		break;
	case WP_CMD_DAC_BALANCE:
		if (len < 4) return false;
		count = 2;
		out[3] = data[3];
		out[5] = data[3] ? st->bal_ch1_atten : st->bal_ch0_atten;
		break;
	case WP_CMD_DAC_FILTER:    out[3] = st->dac_filter; break;
	case WP_CMD_GAIN_MODE:     out[3] = st->high_gain; break;
	case WP_CMD_DAC_WORK_MODE: out[3] = st->dac_work_mode; break;
	case WP_CMD_DENOISE:       break;
	default: return false;
	}
	out[0] = WP_OP_READ;
	out[1] = cmd;
	out[2] = count;
	return true;
}

static void flash_eq(wp_proto_state_t *st, const uint8_t *data, size_t len)
{
	if (len < 3 || data[2] > 1) return;
	bool bypass = data[2] == 0;
	if (!bypass) {
		uint8_t slot = len >= 4 ? data[3] : 0;
		if (!slot) {
			// commit preserves bypass, selecting a slot enables eq
			st->dirty = false;
			if (st->ops && st->ops->on_commit_nvs)
				st->ops->on_commit_nvs(st->ctx, st->active_slot_idx, &st->live);
			return;
		}
		if (len < 5) return;
		st->active_slot_id = slot;
		if (slot == WP_DEFAULT_SLOT_ID || slot <= WP_MAX_SLOTS) {
			st->active_slot_idx = slot == WP_DEFAULT_SLOT_ID ? 0 : (uint8_t)(slot - 1);
			if (st->ops && st->ops->on_select_slot)
				st->ops->on_select_slot(st->ctx, st->active_slot_idx);
		}
	}
	st->live.global_bypass = st->staged.global_bypass = bypass;
	if (st->ops && st->ops->on_set_bypass) st->ops->on_set_bypass(st->ctx, bypass);
}

bool wp_proto_handle_payload(wp_proto_state_t *st, const uint8_t *data, size_t len,
			     uint8_t out[WP_HID_PAYLOAD_LEN])
{
	if (!st || !data || len < 2 || !out) return false;
	uint8_t op = data[0], cmd = data[1];
	memset(out, 0, WP_HID_PAYLOAD_LEN);
	if (op == WP_OP_READ) return read_reply(st, cmd, data, len, out);
	if (op != WP_OP_WRITE) return false;

	const wp_proto_ops_t *ops = st->ops;
	switch (cmd) {
	case WP_CMD_PEQ_VALUES:
		if (len < 34 || data[4] >= SP1_PEQ_MAX_BANDS) return false;
		st->staged.bands[data[4]] = decode_band(data);
		st->dirty = true;
		break;
	case WP_CMD_GLOBAL_GAIN:
		if (len < 5) return false;
		st->staged.preamp_db = clamp_f32((int8_t)data[4], -24.0f, 12.0f);
		st->live.preamp_db = st->staged.preamp_db;
		st->dirty = true;
		if (ops && ops->on_apply_profile) ops->on_apply_profile(st->ctx, &st->live);
		break;
	case WP_CMD_TEMP_WRITE: {
		bool bypass = st->live.global_bypass;
		st->live = st->staged;
		st->live.global_bypass = bypass;
		if (ops && ops->on_apply_profile) ops->on_apply_profile(st->ctx, &st->live);
		break;
	}
	case WP_CMD_FLASH_EQ:
		flash_eq(st, data, len);
		break;
	case WP_CMD_DAC_FILTER:
		if (len < 4 || data[3] < 1 || data[3] > 5) return false;
		st->dac_filter = data[3];
		if (ops && ops->on_set_dac_filter) ops->on_set_dac_filter(st->ctx, st->dac_filter);
		break;
	case WP_CMD_DAC_BALANCE:
		if (len < 6) return false;
		if (data[3] == 0) st->bal_ch0_atten = data[5];
		if (data[3] == 1) st->bal_ch1_atten = data[5];
		if (ops && ops->on_set_balance) ops->on_set_balance(st->ctx, st->bal_ch1_atten, st->bal_ch0_atten);
		break;
	case WP_CMD_GAIN_MODE:
		if (len < 4) return false;
		st->high_gain = data[3] != 0;
		if (ops && ops->on_set_gain_mode) ops->on_set_gain_mode(st->ctx, st->high_gain);
		break;
	case WP_CMD_DAC_WORK_MODE:
		if (len < 4) return false;
		st->dac_work_mode = data[3] != 0;
		if (ops && ops->on_set_work_mode) ops->on_set_work_mode(st->ctx, st->dac_work_mode);
		break;
	}
	return false;
}

bool wp_proto_handle_wire(wp_proto_state_t *st,
			  const uint8_t *wire, size_t wire_len,
			  uint8_t out_wire[WP_HID_WIRE_LEN])
{
	if (!wire || wire_len < 3U || !out_wire || wire[0] != WP_HID_REPORT_ID) {
		return false;
	}
	uint8_t reply[WP_HID_PAYLOAD_LEN];

	if (!wp_proto_handle_payload(st, &wire[1], wire_len - 1U, reply)) {
		return false;
	}
	out_wire[0] = WP_HID_REPORT_ID;
	memcpy(&out_wire[1], reply, WP_HID_PAYLOAD_LEN);
	return true;
}
