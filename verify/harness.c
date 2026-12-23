#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "walkplay.h"
#include "../dsp/data/presets.h"

static int g_commit_count;
static uint8_t g_last_commit_slot;
static int g_apply_count;

static void on_apply(void *ctx, const sp1_peq_profile_t *prof) { (void)ctx; (void)prof; g_apply_count++; }
static void on_commit(void *ctx, uint8_t slot, const sp1_peq_profile_t *prof)
{
	(void)ctx; (void)prof;
	g_commit_count++;
	g_last_commit_slot = slot;
}
static void on_slot(void *ctx, uint8_t slot)
{
	wp_proto_state_t *st = ctx;
	if (slot < SP1_NUM_DEFAULT_PRESETS) {
		st->live = g_sp1_default_presets[slot];
		st->staged = st->live;
		st->active_slot_idx = slot;
	}
}

static void on_bypass(void *ctx, bool v) { assert(((wp_proto_state_t *)ctx)->live.global_bypass == v); }
static void on_gain(void *ctx, bool v) { assert(((wp_proto_state_t *)ctx)->high_gain == v); }
static void on_work(void *ctx, uint8_t v) { assert(((wp_proto_state_t *)ctx)->dac_work_mode == v); }
static void on_filt(void *ctx, uint8_t v) { assert(((wp_proto_state_t *)ctx)->dac_filter == v); }
static void on_bal(void *ctx, uint8_t l, uint8_t r)
{
	wp_proto_state_t *st = ctx;
	assert(st->bal_ch1_atten == l && st->bal_ch0_atten == r);
}
static const wp_proto_ops_t g_ops = {
	.on_apply_profile = on_apply,
	.on_set_bypass = on_bypass,
	.on_set_gain_mode = on_gain,
	.on_set_work_mode = on_work,
	.on_set_dac_filter = on_filt,
	.on_set_balance = on_bal,
	.on_commit_nvs = on_commit,
	.on_select_slot = on_slot,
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

	wp_proto_init(&st, &g_ops, &st);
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
		uint8_t wire[WP_HID_WIRE_LEN] = {0}, out_wire[WP_HID_WIRE_LEN];
		size_t n = 0;
		while (n < sizeof(wire) && line[2 * n]) {
			int hi = hex_nibble(line[2 * n]);
			int lo = hex_nibble(line[2 * n + 1]);
			if (hi < 0 || lo < 0) break;
			wire[n++] = (uint8_t)((hi << 4) | lo);
		}

		if (wp_proto_handle_wire(&st, wire, n, out_wire)) {
			for (size_t i = 0; i < WP_HID_WIRE_LEN; i++) {
				printf("%02x", out_wire[i]);
			}
			putchar('\n');
		} else {
			puts("NONE");
		}
	}
	return 0;
}
