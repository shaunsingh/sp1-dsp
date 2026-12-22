/*
 * SPDX-License-Identifier: MIT
 *
 * Host CLI harness wrapping proto/walkplay_proto.c + firmware/src/dsp_shim.c
 * for differential testing against real jeromeof/devicePEQ walkplayHidHandler.js.
 * Reads hex lines on stdin: one 64-byte wire packet per line.
 * Emits hex reply line (or "NONE") + compact state JSON on stdout.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "walkplay_proto.h"
#include "dyson_zone_presets.h"

static wp_proto_state_t *g_st_ptr;
static int g_commit_count;
static uint8_t g_last_commit_slot;
static bool g_last_bypass;
static bool g_last_high_gain;
static uint8_t g_last_work_mode;
static uint8_t g_last_dac_filter;
static uint8_t g_last_bal_l, g_last_bal_r;
static int g_apply_count;

static void on_apply(void *ctx, const sp1_peq_profile_t *prof) { (void)ctx; (void)prof; g_apply_count++; }
static void on_bypass(void *ctx, bool bypass) { (void)ctx; g_last_bypass = bypass; }
static void on_commit(void *ctx, uint8_t slot, const sp1_peq_profile_t *prof)
{
	(void)ctx; (void)prof;
	g_commit_count++;
	g_last_commit_slot = slot;
}
static void on_slot(void *ctx, uint8_t slot)
{
	(void)ctx;
	if (g_st_ptr && slot < SP1_NUM_DEFAULT_PRESETS) {
		g_st_ptr->live = g_sp1_default_presets[slot];
		g_st_ptr->staged = g_st_ptr->live;
		g_st_ptr->active_slot_idx = slot;
	}
}
static void on_gain(void *ctx, bool high) { (void)ctx; g_last_high_gain = high; }
static void on_work(void *ctx, uint8_t mode) { (void)ctx; g_last_work_mode = mode; }
static void on_filt(void *ctx, uint8_t filt) { (void)ctx; g_last_dac_filter = filt; }
static void on_bal(void *ctx, uint8_t l, uint8_t r) { (void)ctx; g_last_bal_l = l; g_last_bal_r = r; }

static const wp_proto_ops_t g_ops = {
	.on_apply_profile = on_apply,
	.on_set_bypass = on_bypass,
	.on_commit_nvs = on_commit,
	.on_select_slot = on_slot,
	.on_set_gain_mode = on_gain,
	.on_set_work_mode = on_work,
	.on_set_dac_filter = on_filt,
	.on_set_balance = on_bal,
};

static int hex_nibble(char c)
{
	if (c >= '0' && c <= '9') return c - '0';
	if (c >= 'a' && c <= 'f') return c - 'a' + 10;
	if (c >= 'A' && c <= 'F') return c - 'A' + 10;
	return -1;
}

int main(void)
{
	wp_proto_state_t st;
	char line[1024];

	wp_proto_init(&st, &g_ops, NULL);
	g_st_ptr = &st;
	setvbuf(stdout, NULL, _IOLBF, 0);

	while (fgets(line, sizeof(line), stdin) != NULL) {
		if (strncmp(line, "STATE", 5) == 0) {
			printf("{\"bypass\":%s,\"commits\":%d,\"commit_slot\":%u,\"applies\":%d,"
			       "\"high_gain\":%s,\"work_mode\":%u,\"dac_filter\":%u,"
			       "\"bal_l\":%u,\"bal_r\":%u,\"preamp\":%.2f,\"slot_id\":%u}\n",
			       st.live.global_bypass ? "true" : "false",
			       g_commit_count, g_last_commit_slot, g_apply_count,
			       st.high_gain ? "true" : "false",
			       st.dac_work_mode, st.dac_filter,
			       st.bal_ch1_atten, st.bal_ch0_atten,
			       (double)st.live.preamp_db, st.active_slot_id);
			continue;
		}
		uint8_t wire[WP_HID_WIRE_LEN];
		size_t n = 0;

		memset(wire, 0, sizeof(wire));
		for (size_t i = 0; line[i] && line[i] != '\n' && line[i] != '\r' && n < sizeof(wire); ) {
			int hi = hex_nibble(line[i]);
			int lo = line[i + 1] ? hex_nibble(line[i + 1]) : -1;
			if (hi < 0 || lo < 0) break;
			wire[n++] = (uint8_t)((hi << 4) | lo);
			i += 2;
		}

		uint8_t out_wire[WP_HID_WIRE_LEN];

		if (wp_proto_handle_wire(&st, wire, n, out_wire)) {
			for (size_t i = 0; i < WP_HID_WIRE_LEN; i++) {
				printf("%02x", out_wire[i]);
			}
			printf("\n");
		} else {
			printf("NONE\n");
		}
	}
	return 0;
}
