/*
 * SPDX-License-Identifier: MIT
 *
 * Portable WalkPlay HID (SchemeNo16, CrinEar Protocol Max) wire protocol core.
 * Computes exact 48 kHz DF2T biquads on-chip via sp1_peq_design_biquad(),
 * ignoring the incoming 96 kHz Q2.30 bytes from walkplayHidHandler.js.
 */
#include "walkplay_proto.h"
#include "dyson_zone_presets.h"

#include <math.h>
#include <string.h>

static uint16_t rd_le16(const uint8_t *p)
{
	return (uint16_t)p[0] | ((uint16_t)p[1] << 8);
}

static void wr_le16(uint8_t *p, uint16_t v)
{
	p[0] = (uint8_t)(v & 0xFFU);
	p[1] = (uint8_t)((v >> 8) & 0xFFU);
}

static void wr_le32(uint8_t *p, int32_t v)
{
	uint32_t u = (uint32_t)v;

	p[0] = (uint8_t)(u & 0xFFU);
	p[1] = (uint8_t)((u >> 8) & 0xFFU);
	p[2] = (uint8_t)((u >> 16) & 0xFFU);
	p[3] = (uint8_t)((u >> 24) & 0xFFU);
}

static int32_t f32_to_q30(float x)
{
	double scaled = (double)x * 1073741824.0; /* 2^30 */

	if (scaled > 2147483647.0) {
		return INT32_MAX;
	}
	if (scaled < -2147483648.0) {
		return INT32_MIN;
	}
	return (int32_t)llround(scaled);
}

wp_filter_type_t wp_peq_type_to_wire(sp1_peq_type_t t)
{
	switch (t) {
	case SP1_PEQ_LOW_SHELF:  return WP_FILTER_LSQ;
	case SP1_PEQ_PEAKING:    return WP_FILTER_PK;
	case SP1_PEQ_HIGH_SHELF: return WP_FILTER_HSQ;
	case SP1_PEQ_LOW_PASS:   return WP_FILTER_LP;
	case SP1_PEQ_HIGH_PASS:  return WP_FILTER_HP;
	default:                 return WP_FILTER_PK;
	}
}

sp1_peq_type_t wp_wire_to_peq_type(uint8_t b)
{
	switch (b) {
	case WP_FILTER_LSQ: return SP1_PEQ_LOW_SHELF;
	case WP_FILTER_PK:  return SP1_PEQ_PEAKING;
	case WP_FILTER_HSQ: return SP1_PEQ_HIGH_SHELF;
	case WP_FILTER_LP:  return SP1_PEQ_LOW_PASS;
	case WP_FILTER_HP:  return SP1_PEQ_HIGH_PASS;
	default:            return SP1_PEQ_PEAKING;
	}
}

static float clamp_f32(float x, float lo, float hi)
{
	if (x < lo) {
		return lo;
	}
	if (x > hi) {
		return hi;
	}
	return x;
}

void wp_proto_init(wp_proto_state_t *st, const wp_proto_ops_t *ops, void *ctx)
{
	if (!st) {
		return;
	}
	memset(st, 0, sizeof(*st));
	st->live = g_sp1_default_presets[0]; /* Default Slot 0: Dyson Zone - Crinacle DF Tilt + Bass */
	st->staged = st->live;
	st->active_slot_id = WP_DEFAULT_SLOT_ID;
	st->active_slot_idx = 0;
	st->dac_filter = 1; /* FAST-LL */
	st->dac_work_mode = 0; /* Class H */
	st->high_gain = false;
	st->ops = ops;
	st->ctx = ctx;
}

static void encode_band_reply(const wp_proto_state_t *st, uint8_t band_idx,
			      uint8_t out[WP_HID_PAYLOAD_LEN])
{
	const sp1_peq_band_cfg_t *b = &st->live.bands[band_idx];
	sp1_biquad_f32_t bq = { 1.0f, 0.0f, 0.0f, 0.0f, 0.0f };
	uint16_t freq_u16 = 0;
	uint16_t q_u16 = 0;
	int16_t gain_i16 = 0;

	memset(out, 0, WP_HID_PAYLOAD_LEN);
	out[0] = WP_OP_READ;
	out[1] = WP_CMD_PEQ_VALUES;
	out[2] = 0x18U;
	out[4] = band_idx;

	if (b->enabled && b->freq_hz >= 10.0f && b->freq_hz <= 24000.0f && b->q > 0.0f) {
		(void)sp1_peq_design_biquad(b, (float)SP1_SAMPLE_RATE_HZ, &bq);
		wr_le32(&out[7],  f32_to_q30(bq.b0));
		wr_le32(&out[11], f32_to_q30(bq.b1));
		wr_le32(&out[15], f32_to_q30(bq.b2));
		wr_le32(&out[19], f32_to_q30(bq.a1_neg));
		wr_le32(&out[23], f32_to_q30(bq.a2_neg));

		freq_u16 = (uint16_t)llround(clamp_f32(b->freq_hz, 0.0f, 24000.0f));
		q_u16 = (uint16_t)llround(clamp_f32(b->q * 256.0f, 0.0f, 65535.0f));
		gain_i16 = (int16_t)llround(clamp_f32(b->gain_db * 256.0f, -32768.0f, 32767.0f));
	}

	wr_le16(&out[27], freq_u16);
	wr_le16(&out[29], q_u16);
	wr_le16(&out[31], (uint16_t)gain_i16);
	out[33] = (uint8_t)wp_peq_type_to_wire(b->type);
	out[34] = 0x00U;
	out[35] = st->active_slot_id;
	out[36] = 0x00U;
}

static bool map_slot_id_to_idx(uint8_t slot_id, uint8_t *out_idx)
{
	if (slot_id == WP_DEFAULT_SLOT_ID) {
		*out_idx = 0;
		return true;
	}
	if (slot_id >= 1U && slot_id <= WP_MAX_SLOTS) {
		*out_idx = (uint8_t)(slot_id - 1U);
		return true;
	}
	if (slot_id < WP_MAX_SLOTS) {
		*out_idx = slot_id;
		return true;
	}
	return false;
}

bool wp_proto_handle_payload(wp_proto_state_t *st,
			     const uint8_t *data, size_t len,
			     uint8_t out_payload[WP_HID_PAYLOAD_LEN])
{
	if (!st || !data || len < 2U || !out_payload) {
		return false;
	}

	const uint8_t op = data[0];
	const uint8_t cmd = data[1];

	memset(out_payload, 0, WP_HID_PAYLOAD_LEN);

	switch (cmd) {
	case WP_CMD_VERSION:
		if (op == WP_OP_READ) {
			out_payload[0] = WP_OP_READ;
			out_payload[1] = WP_CMD_VERSION;
			out_payload[2] = 0x03U;
			out_payload[3] = '1';
			out_payload[4] = '.';
			out_payload[5] = '0';
			return true;
		}
		return false;

	case WP_CMD_PEQ_VALUES:
		if (op == WP_OP_READ) {
			if (len < 5U) {
				/* Get active slot: [0x80, 0x09, 0x00] -> slot at out[35] */
				encode_band_reply(st, 0, out_payload);
				out_payload[35] = st->active_slot_id;
				return true;
			}
			const uint8_t band_idx = data[4];

			if (band_idx >= SP1_PEQ_MAX_BANDS) {
				/* Do not echo junk past band 9 so detectFilterCount() stops at 10 */
				return false;
			}
			encode_band_reply(st, band_idx, out_payload);
			return true;
		}
		if (op == WP_OP_WRITE) {
			if (len < 34U) {
				return false;
			}
			const uint8_t band_idx = data[4];

			if (band_idx >= SP1_PEQ_MAX_BANDS) {
				return false;
			}
			const uint16_t freq_raw = rd_le16(&data[27]);
			const uint16_t q_raw = rd_le16(&data[29]);
			const int16_t gain_raw = (int16_t)rd_le16(&data[31]);
			const uint8_t ftype = data[33];

			sp1_peq_band_cfg_t *dst = &st->staged.bands[band_idx];

			if (freq_raw == 0U || freq_raw == 0xFFFFU || q_raw == 0U) {
				dst->enabled = false;
				dst->freq_hz = 0.0f;
				dst->q = 0.0f;
				dst->gain_db = 0.0f;
				dst->type = wp_wire_to_peq_type(ftype);
			} else {
				dst->enabled = true;
				dst->freq_hz = clamp_f32((float)freq_raw, 10.0f, 22000.0f);
				dst->q = clamp_f32((float)q_raw / 256.0f, 0.1f, 20.0f);
				dst->gain_db = clamp_f32((float)gain_raw / 256.0f, -24.0f, 24.0f);
				dst->type = wp_wire_to_peq_type(ftype);
			}
			st->dirty = true;
			return false;
		}
		return false;

	case WP_CMD_GLOBAL_GAIN:
		if (op == WP_OP_READ) {
			int8_t db = (int8_t)llround(clamp_f32(st->live.preamp_db, -24.0f, 12.0f));

			out_payload[0] = WP_OP_READ;
			out_payload[1] = WP_CMD_GLOBAL_GAIN;
			out_payload[2] = 0x02U;
			out_payload[3] = 0x00U;
			out_payload[4] = (uint8_t)db;
			return true;
		}
		if (op == WP_OP_WRITE && len >= 5U) {
			int8_t db = (int8_t)data[4];

			st->staged.preamp_db = clamp_f32((float)db, -24.0f, 12.0f);
			st->live.preamp_db = st->staged.preamp_db;
			st->dirty = true;
			if (st->ops && st->ops->on_apply_profile) {
				st->ops->on_apply_profile(st->ctx, &st->live);
			}
		}
		return false;

	case WP_CMD_TEMP_WRITE:
		if (op == WP_OP_WRITE) {
			bool keep_bypass = st->live.global_bypass;

			st->live = st->staged;
			st->live.global_bypass = keep_bypass;
			if (st->ops && st->ops->on_apply_profile) {
				st->ops->on_apply_profile(st->ctx, &st->live);
			}
		}
		return false;

	case WP_CMD_FLASH_EQ:
		/*
		 * Protocol Max bypass fix:
		 *   Case B: [0x01, 0x01, 0x00, ...]        -> disable PEQ (bypass = true)
		 *   Case C: [0x01, 0x01, 0x01, slot!=0, .] -> enable slot (bypass = false)
		 *   Case A: [0x01, 0x01, 0x01, 0x00]       -> persist to NVS, preserve bypass!
		 */
		if (op == WP_OP_WRITE && len >= 3U) {
			const uint8_t flag = data[2];
			const uint8_t slot = (len >= 4U) ? data[3] : 0U;

			if (flag == 0x00U) {
				st->live.global_bypass = true;
				st->staged.global_bypass = true;
				if (st->ops && st->ops->on_set_bypass) {
					st->ops->on_set_bypass(st->ctx, true);
				}
			} else if (flag == 0x01U && len >= 5U && slot != 0x00U) {
				uint8_t idx = st->active_slot_idx;

				st->active_slot_id = slot;
				if (map_slot_id_to_idx(slot, &idx)) {
					st->active_slot_idx = idx;
					if (st->ops && st->ops->on_select_slot) {
						st->ops->on_select_slot(st->ctx, idx);
					}
				}
				st->live.global_bypass = false;
				st->staged.global_bypass = false;
				if (st->ops && st->ops->on_set_bypass) {
					st->ops->on_set_bypass(st->ctx, false);
				}
			} else if (flag == 0x01U && slot == 0x00U) {
				st->dirty = false;
				if (st->ops && st->ops->on_commit_nvs) {
					st->ops->on_commit_nvs(st->ctx, st->active_slot_idx, &st->live);
				}
			}
		}
		return false;

	case WP_CMD_MIC_GAIN:
		if (op == WP_OP_READ) {
			/* SP-1 PCB has no mic trace routed; return 0 dB */
			out_payload[0] = WP_OP_READ;
			out_payload[1] = WP_CMD_MIC_GAIN;
			out_payload[2] = 0x02U;
			out_payload[3] = 0x00U;
			out_payload[4] = 0x00U;
			return true;
		}
		return false;

	case WP_CMD_DAC_FILTER:
		if (op == WP_OP_READ) {
			out_payload[0] = WP_OP_READ;
			out_payload[1] = WP_CMD_DAC_FILTER;
			out_payload[2] = 0x01U;
			out_payload[3] = st->dac_filter;
			return true;
		}
		if (op == WP_OP_WRITE && len >= 4U) {
			uint8_t mode = data[3];

			if (mode >= 1U && mode <= 5U) {
				st->dac_filter = mode;
				if (st->ops && st->ops->on_set_dac_filter) {
					st->ops->on_set_dac_filter(st->ctx, mode);
				}
			}
		}
		return false;

	case WP_CMD_DAC_BALANCE:
		if (op == WP_OP_READ && len >= 4U) {
			uint8_t ch = data[3];

			out_payload[0] = WP_OP_READ;
			out_payload[1] = WP_CMD_DAC_BALANCE;
			out_payload[2] = 0x02U;
			out_payload[3] = ch;
			out_payload[4] = 0x00U;
			out_payload[5] = (ch == 0U) ? st->bal_ch0_atten : st->bal_ch1_atten;
			return true;
		}
		if (op == WP_OP_WRITE && len >= 6U) {
			uint8_t ch = data[3];
			uint8_t atten = data[5];

			if (ch == 0U) {
				st->bal_ch0_atten = atten;
			} else if (ch == 1U) {
				st->bal_ch1_atten = atten;
			}
			if (st->ops && st->ops->on_set_balance) {
				st->ops->on_set_balance(st->ctx, st->bal_ch1_atten, st->bal_ch0_atten);
			}
		}
		return false;

	case WP_CMD_GAIN_MODE:
		if (op == WP_OP_READ) {
			out_payload[0] = WP_OP_READ;
			out_payload[1] = WP_CMD_GAIN_MODE;
			out_payload[2] = 0x01U;
			out_payload[3] = st->high_gain ? 1U : 0U;
			return true;
		}
		if (op == WP_OP_WRITE && len >= 4U) {
			st->high_gain = (data[3] != 0U);
			if (st->ops && st->ops->on_set_gain_mode) {
				st->ops->on_set_gain_mode(st->ctx, st->high_gain);
			}
		}
		return false;

	case WP_CMD_DAC_WORK_MODE:
		if (op == WP_OP_READ) {
			out_payload[0] = WP_OP_READ;
			out_payload[1] = WP_CMD_DAC_WORK_MODE;
			out_payload[2] = 0x01U;
			out_payload[3] = st->dac_work_mode;
			return true;
		}
		if (op == WP_OP_WRITE && len >= 4U) {
			st->dac_work_mode = (data[3] != 0U) ? 1U : 0U;
			if (st->ops && st->ops->on_set_work_mode) {
				st->ops->on_set_work_mode(st->ctx, st->dac_work_mode);
			}
		}
		return false;

	case WP_CMD_DENOISE:
		if (op == WP_OP_READ) {
			out_payload[0] = WP_OP_READ;
			out_payload[1] = WP_CMD_DENOISE;
			out_payload[2] = 0x01U;
			out_payload[3] = 0x00U;
			return true;
		}
		return false;

	default:
		return false;
	}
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
