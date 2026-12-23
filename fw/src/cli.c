#include "cli.h"
#include "audio.h"
#include "avrcp.h"
#include "cs42l42.h"
#include "cybt.h"
#include "line.h"
#include "safety.h"
#include "tas2505.h"
#include "ui.h"
#include "usb.h"

#include <math.h>
#include <nrfx.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <zephyr/device.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/ring_buffer.h>

RING_BUF_DECLARE(g_rx_rb, 128);
RING_BUF_DECLARE(g_tx_rb, 1024);
static struct k_spinlock g_rx_lock;
static struct k_spinlock g_tx_lock;

static const struct device *g_uart;
static const sp1_cli_ops_t *g_ops;
static sp1_line_t g_line;
static bool g_rx_lost;
static uint32_t g_rx_dropped;
static uint32_t g_tx_dropped;

static void cdc_uart_isr(const struct device *dev, void *user_data)
{
	ARG_UNUSED(user_data);

	while (uart_irq_update(dev), uart_irq_is_pending(dev)) {
		if (uart_irq_rx_ready(dev)) {
			uint8_t buf[64];
			int n = uart_fifo_read(dev, buf, sizeof(buf));

			if (n > 0) {
				k_spinlock_key_t key = k_spin_lock(&g_rx_lock);

				// after a loss drop everything until the poll reaches the gap
				uint32_t put = g_rx_lost ? 0U : ring_buf_put(&g_rx_rb, buf, (uint32_t)n);

				if (put < (uint32_t)n) {
					g_rx_lost = true;
					g_rx_dropped += (uint32_t)n - put;
				}
				k_spin_unlock(&g_rx_lock, key);
			}
		}
		if (uart_irq_tx_ready(dev)) {
			uint8_t *ptr = NULL;
			k_spinlock_key_t key = k_spin_lock(&g_tx_lock);
			uint32_t avail = ring_buf_get_ptr(&g_tx_rb, &ptr, 0U);

			if (avail > 64U) {
				avail = 64U;
			}
			if (avail == 0U) {
				uart_irq_tx_disable(dev);
				k_spin_unlock(&g_tx_lock, key);
			} else {
				int sent = uart_fifo_fill(dev, ptr, (int)avail);

				if (sent > 0) {
					ring_buf_consume(&g_tx_rb, (size_t)sent);
				}
				k_spin_unlock(&g_tx_lock, key);
				if (sent <= 0) {
					break;
				}
			}
		}
	}
}

static void cli_puts(const char *s)
{
	if (!g_uart || !s) return;
	uint32_t len = (uint32_t)strlen(s);

	if (len == 0U) return;
	k_spinlock_key_t key = k_spin_lock(&g_tx_lock);

	if (ring_buf_space_get(&g_tx_rb) >= len) {
		(void)ring_buf_put(&g_tx_rb, (const uint8_t *)s, len);
	} else {
		g_tx_dropped += len;
	}
	k_spin_unlock(&g_tx_lock, key);
	uart_irq_tx_enable(g_uart);
}

void sp1_cdc_cli_emit(const char *line)
{
	cli_puts(line);
}

static bool parse_db(const char *s, float *out)
{
	bool neg = *s == '-';
	if (neg || *s == '+') ++s;
	uint32_t value = 0, scale = 1;
	bool dot = false, digits = false;
	for (; *s; ++s) {
		if (!dot && *s == '.') {
			dot = true;
			continue;
		}
		if (*s < '0' || *s > '9' || value > 99999999U) return false;
		digits = true;
		if (scale == 1000000U) continue;
		value = value * 10U + (unsigned)(*s - '0');
		if (dot) scale *= 10U;
	}
	*out = (neg ? -(float)value : (float)value) / (float)scale;
	return digits;
}

static const char *fixed(char buf[16], float value, unsigned places)
{
	unsigned scale = places == 3 ? 1000U : places == 2 ? 100U : 10U;
	float scaled = fabsf(value) * (float)scale;
	if (!(scaled < 1e9f)) return "?";
	unsigned n = (unsigned)roundf(scaled);
	snprintf(buf, 16, "%s%u.%0*u", (value < 0 && n != 0U) ? "-" : "", n / scale, (int)places, n % scale);
	return buf;
}

#define SP1_BLOCK_BUDGET_CYC ((SP1_BLOCK_FRAMES * 64000000U) / SP1_SAMPLE_RATE_HZ)

static int fmt_stage(char *dst, size_t cap, const char *name, const sp1_stage_cyc_t *st)
{
	uint32_t pct_x10 = (st->ema * 1000U) / SP1_BLOCK_BUDGET_CYC;
	return snprintf(dst, cap, "  %-8s last=%6u ema=%6u peak=%6u (%u.%u%%)\r\n",
			name, st->last, st->ema, st->peak, pct_x10 / 10U, pct_x10 % 10U);
}

static bool parse_uint_strict(const char *s, int lo, int hi, int *out)
{
	if (!s || *s == '\0') return false;
	char *end = NULL;
	long v = strtol(s, &end, 10);

	if (end == s || *end != '\0' || v < lo || v > hi) return false;
	*out = (int)v;
	return true;
}

static void stream_status(void)
{
	char text[200];
	unsigned ch = sp1_audio_channels();
	bool bed = ch > 2U;
	bool active = sp1_usb_is_streaming();
	sp1_spatial_mode_t mode = sp1_audio_get_spatial_mode();
	const char *path = mode == SP1_SPATIAL_OFF ? "stereo" :
		(mode == SP1_SPATIAL_CROSSFEED ? "stereo-crossfeed" : "stereo-upmix");
	if (bed) path = sp1_audio_get_atmos_mode() == SP1_ATMOS_OFF ? "bed-downmix" : "bed-binaural";
	unsigned msk = ch == 2U ? 3U : (ch == 6U ? 0x060fU :
		(sp1_audio_get_atmos_layout() == SP1_LAYOUT_7_1 ? 0x063fU : 0x560fU));
	unsigned bits = ch == 8U ? 16U : 24U;
	snprintf(text, sizeof(text), "usb_ch=%u mask=0x%04x pcm=48000/%u active=%u render_mode=%s rejected=%u objects=no\r\n",
		 ch, msk, bits, active, active ? path : "idle", sp1_usb_rx_rejected());
	cli_puts(text);
	uint32_t mask = active ? sp1_audio_activity() : 0;
	snprintf(text, sizeof(text), "%s_layout=%s mode=%s target=%s active_ch_mask=0x%02x%s\r\n",
		 bed ? "bed" : "synthetic", sp1_atmos_layout_name(sp1_audio_get_atmos_layout()),
		 sp1_atmos_mode_name(sp1_audio_get_atmos_mode()),
		 sp1_atmos_target_name(sp1_audio_get_atmos_target()), mask,
		 !bed ? " (not measured)" : (mask && !(mask & ~3U) ? " front-only" : ""));
	cli_puts(text);
}

static void handle_cmd(char *cmd)
{
	char out[256];
	char a[16], bq[16];

	if (strcmp(cmd, "status") == 0) {
		const cybt_ctx_t *bt = sp1_cybt_ctx();
		sp1_perf_t pf;
		sp1_audio_get_perf(&pf);
		uint32_t pct_x10 = (pf.total.ema * 1000U) / SP1_BLOCK_BUDGET_CYC;

		snprintf(out, sizeof(out),
			 "sp1-dac fw=1.0 resetreas=0x%08x cs42=%u tas=%u usb_stream=%u pkts=%u "
			 "fill=%u urun=%u orun=%u slot=%u bypass=%u out=%u spatial=%s "
			 "loudness=%s vol=%sdB bt=%s cpu=%u.%u%%\r\n",
			 sp1_safety_reset_reason(),
			 sp1_cs42l42_is_online(),
			 sp1_tas2505_is_online(),
			 sp1_usb_is_streaming(),
			 sp1_usb_rx_packets(),
			 sp1_audio_ring_fill(),
			 sp1_audio_underruns(),
			 sp1_audio_overruns(),
			 g_ops ? g_ops->get_slot() : 0U,
			 g_ops ? g_ops->get_bypass() : 0U,
			 g_ops ? g_ops->get_output() : 0U,
			 sp1_spatial_mode_name(sp1_audio_get_spatial_mode()),
			 sp1_loudness_mode_name(sp1_audio_get_loudness_mode()),
			 fixed(a, g_ops ? g_ops->get_vol_db() : 0.0f, 2),
			 cybt_state_name(bt->state),
			 pct_x10 / 10U, pct_x10 % 10U);
		cli_puts(out);
	} else if (strcmp(cmd, "perf") == 0) {
		static char pbuf[640];
		sp1_perf_t pf;
		sp1_audio_get_perf(&pf);
		int off = snprintf(pbuf, sizeof(pbuf),
				   "PERF blocks=%u budget=%ucyc@64MHz ihit=%u imiss=%u sof_cc=%u i2s_cc=%u\r\n",
				   pf.blocks, SP1_BLOCK_BUDGET_CYC,
				   (unsigned)NRF_NVMC->IHIT, (unsigned)NRF_NVMC->IMISS,
				   (unsigned)NRF_TIMER2->CC[2], (unsigned)NRF_TIMER2->CC[3]);
		const struct { const char *name; const sp1_stage_cyc_t *st; } stages[6] = {
			{ "asrc", &pf.asrc }, { "atmos", &pf.atmos }, { "spatial", &pf.spatial },
			{ "loudness", &pf.loudness }, { "peq", &pf.peq }, { "total", &pf.total },
		};
		for (size_t i = 0U; i < 6U && off > 0 && (size_t)off < sizeof(pbuf); i++) {
			off += fmt_stage(pbuf + off, sizeof(pbuf) - (size_t)off, stages[i].name, stages[i].st);
		}
		cli_puts(pbuf);
	} else if (strcmp(cmd, "perf reset") == 0) {
		sp1_audio_reset_perf();
		cli_puts("PERF RESET\r\n");
	} else if (strcmp(cmd, "stacks") == 0) {
		size_t main_unused = 0U;

		(void)k_thread_stack_space_get(k_current_get(), &main_unused);
		k_spinlock_key_t key = k_spin_lock(&g_rx_lock);
		const uint32_t rx_dropped = g_rx_dropped;

		k_spin_unlock(&g_rx_lock, key);
		key = k_spin_lock(&g_tx_lock);
		const uint32_t tx_dropped = g_tx_dropped;

		k_spin_unlock(&g_tx_lock, key);
		snprintf(out, sizeof(out), "STACKS main_unused=%u audio_unused=%u rx_drop=%u tx_drop=%u\r\n",
			 (unsigned)main_unused, (unsigned)sp1_audio_stack_unused(),
			 rx_dropped, tx_dropped);
		cli_puts(out);
	} else if (strcmp(cmd, "selftest") == 0) {
		snprintf(out, sizeof(out),
			 "SELFTEST cs42=%s tas=%s osc=0x%02x step=%u hp=%u det1=0x%02x i2s_rst=%u icode=%u vbus=%u chg=%u pgood=%u fn=%u iset=%d\r\n",
			 sp1_cs42l42_is_online() ? "OK" : "OFFLINE",
			 sp1_tas2505_is_online() ? "OK" : "OFFLINE",
			 sp1_cs42l42_osc_stat(), sp1_cs42l42_init_step(),
			 sp1_cs42l42_plug_inserted(), sp1_cs42l42_det_status(),
			 sp1_audio_i2s_restarts(),
			 sp1_audio_icode_ok(),
			 sp1_board_usb_vbus(), sp1_board_charging(),
			 sp1_board_pgood(), sp1_board_fn_pressed(),
			 sp1_board_chg_iset_raw());
		cli_puts(out);
	} else if (strcmp(cmd, "pincheck") == 0) {
		cli_puts("PINCHECK walking LEDs 0..7...\r\n");
		for (uint8_t i = 0; i < 8U; i++) {
			sp1_leds_clear();
			sp1_led_set(i, 60U);
			sp1_safety_wdt_feed_all();
			k_msleep(200);
		}
		sp1_leds_clear();
		int16_t adc[7] = { 0 };
		if (g_ops && g_ops->get_raw_adc) g_ops->get_raw_adc(adc);
		snprintf(out, sizeof(out),
			 "ADC L1=%d L2=%d F1=%d F2=%d F3=%d F4=%d VBATT=%d P0.27=%u P1.00=%d\r\n",
			 adc[0], adc[1], adc[2], adc[3], adc[4], adc[5], adc[6],
			 sp1_board_fn_pressed(), sp1_board_chg_iset_raw());
		cli_puts(out);
	} else if (strcmp(cmd, "peq") == 0) {
		const wp_proto_state_t *wp = sp1_walkplay_hid_state();
		snprintf(out, sizeof(out), "PEQ slot=%u wire_id=%u bypass=%u preamp=%sdB\r\n",
			 wp->active_slot_idx, wp->active_slot_id,
			 wp->live.global_bypass, fixed(a, wp->live.preamp_db, 1));
		cli_puts(out);
		for (uint32_t i = 0; i < SP1_PEQ_MAX_BANDS; i++) {
			const sp1_peq_band_cfg_t *b = &wp->live.bands[i];
			snprintf(out, sizeof(out), "  B%u en=%u t=%u f=%ld Q=%s g=%s\r\n",
				 i, b->enabled, (unsigned)b->type, lroundf(b->freq_hz),
				 fixed(a, b->q, 3), fixed(bq, b->gain_db, 2));
			cli_puts(out);
		}
	} else if (strncmp(cmd, "vol ", 4) == 0 && g_ops) {
		float db;
		if (!parse_db(cmd + 4, &db)) {
			cli_puts("ERR vol <dB>\r\n");
			return;
		}
		g_ops->set_vol_db(db);
		snprintf(out, sizeof(out), "VOL %sdB\r\n", fixed(a, db, 2));
		cli_puts(out);
	} else if (strcmp(cmd, "bypass on") == 0 && g_ops) {
		g_ops->set_bypass(true);
		cli_puts("BYPASS ON\r\n");
	} else if (strcmp(cmd, "bypass off") == 0 && g_ops) {
		g_ops->set_bypass(false);
		cli_puts("BYPASS OFF\r\n");
	} else if (strncmp(cmd, "slot ", 5) == 0 && g_ops) {
		int s = 0;
		if (parse_uint_strict(cmd + 5, 0, 3, &s)) {
			g_ops->select_slot((uint8_t)s);
			snprintf(out, sizeof(out), "SLOT %d\r\n", s);
			cli_puts(out);
		} else {
			cli_puts("ERR slot must be 0..3\r\n");
		}
	} else if (strncmp(cmd, "out ", 4) == 0 && g_ops) {
		if (strcmp(cmd + 4, "auto") == 0) { g_ops->set_output(0); cli_puts("OUT AUTO\r\n"); }
		else if (strcmp(cmd + 4, "hp") == 0) { g_ops->set_output(1); cli_puts("OUT HP\r\n"); }
		else if (strcmp(cmd + 4, "spk") == 0) { g_ops->set_output(2); cli_puts("OUT SPK\r\n"); }
		else if (strcmp(cmd + 4, "bt") == 0) { g_ops->set_output(3); cli_puts("OUT BT-TX\r\n"); }
		else cli_puts("ERR out auto|hp|spk|bt\r\n");
	} else if (strncmp(cmd, "bt ", 3) == 0) {
		const char *sub = cmd + 3;
		const cybt_ctx_t *bt = sp1_cybt_ctx();
		if (strcmp(sub, "status") == 0) {
			uint32_t rx_bytes = 0U;

			sp1_cybt_diag(&rx_bytes, NULL);
			snprintf(out, sizeof(out), "BT state=%s scans=%u bond=%u rx=%u frames=%u\r\n",
				 cybt_state_name(bt->state), bt->scan_count, bt->bond.valid,
				 rx_bytes, bt->parser.frames_rx);
			cli_puts(out);
		} else if (strcmp(sub, "on") == 0) {
			sp1_cybt_set_enabled(true);
			cli_puts("BT ON\r\n");
		} else if (strcmp(sub, "probe") == 0) {
			if (bt->state == CYBT_STATE_OFF) {
				sp1_cybt_set_enabled(true);
				for (uint32_t waited = 0U; waited < 600U; waited += 25U) {
					if (sp1_cybt_ctx()->state == CYBT_STATE_IDLE) {
						break;
					}
					k_msleep(25);
				}
				if (sp1_cybt_ctx()->state == CYBT_STATE_IDLE) {
					k_msleep(50);
				}
			}
			int r = sp1_cybt_probe_caps();

			if (r == 0) {
				cli_puts("BT PROBE sent\r\n");
			} else {
				snprintf(out, sizeof(out), "ERR bt probe %d\r\n", r);
				cli_puts(out);
			}
		} else if (strcmp(sub, "caps") == 0) {
			const struct cybt_caps *caps = sp1_cybt_caps();
			uint32_t rx_bytes = 0U;
			uint16_t last_op = 0U;

			sp1_cybt_diag(&rx_bytes, &last_op);
			snprintf(out, sizeof(out),
				 "BT CAPS valid=%u rx=%u frames=%u junk=%u last=0x%04x le=%u gatt=%u audio=%u spp=%u hf=%u ct=%u tg=%u ver=%02x%02x%02x%02x%02x%02x%02x%02x%02x groups=",
				 caps->valid, rx_bytes, bt->parser.frames_rx, bt->parser.junk_bytes, last_op,
				 cybt_caps_has_group(caps, CYBT_GROUP_LE),
				 cybt_caps_has_group(caps, CYBT_GROUP_GATT),
				 cybt_caps_has_group(caps, CYBT_GROUP_AUDIO),
				 cybt_caps_has_group(caps, CYBT_GROUP_SPP),
				 cybt_caps_has_group(caps, CYBT_GROUP_HF),
				 cybt_caps_has_group(caps, CYBT_GROUP_AVRC_CONTROLLER),
				 cybt_caps_has_group(caps, CYBT_GROUP_AVRC_TARGET),
				 caps->version[0], caps->version[1], caps->version[2],
				 caps->version[3], caps->version[4], caps->version[5],
				 caps->version[6], caps->version[7], caps->version[8]);
			cli_puts(out);
			bool any = false;

			for (uint32_t g = 0U; g < 256U; g++) {
				if (cybt_caps_has_group(caps, (uint8_t)g)) {
					char gbuf[4];

					snprintf(gbuf, sizeof(gbuf), any ? " %02x" : "%02x", (unsigned)g);
					cli_puts(gbuf);
					any = true;
				}
			}
			cli_puts(any ? "\r\n" : "none\r\n");
		} else if (strcmp(sub, "scan") == 0) {
			(void)sp1_cybt_scan();
			cli_puts("BT SCAN started\r\n");
		} else if (strcmp(sub, "list") == 0) {
			snprintf(out, sizeof(out), "BT LIST count=%u\r\n", bt->scan_count);
			cli_puts(out);
			for (uint8_t i = 0U; i < bt->scan_count; i++) {
				const uint8_t *a = bt->scan_results[i].bda;

				snprintf(out, sizeof(out),
					 "  [%u] %02x:%02x:%02x:%02x:%02x:%02x rssi=%d %s\r\n",
					 i, a[5], a[4], a[3], a[2], a[1], a[0],
					 bt->scan_results[i].rssi, bt->scan_results[i].name);
				cli_puts(out);
			}
		} else if (strcmp(sub, "stream start") == 0) {
			int r = sp1_cybt_start_stream();

			snprintf(out, sizeof(out), r == 0 ? "BT STREAM STARTED\r\n" : "BT STREAM ERR %d\r\n", r);
			cli_puts(out);
		} else if (strcmp(sub, "stream stop") == 0) {
			(void)sp1_cybt_stop_stream();
			cli_puts("BT STREAM STOPPED\r\n");
		} else if (strcmp(sub, "pair") == 0) {
			cli_puts(sp1_cybt_pair_first() == 0 ? "BT PAIR connecting first result\r\n" : "BT PAIR no scan results\r\n");
		} else if (strcmp(sub, "connect") == 0) {
			if (bt->bond.valid) {
				(void)sp1_cybt_set_enabled(true);
				(void)sp1_cybt_connect(bt->bond.bda);
				cli_puts("BT CONNECT bonded peer\r\n");
			} else cli_puts("BT CONNECT no bond stored\r\n");
		} else if (strcmp(sub, "disconnect") == 0) {
			(void)sp1_cybt_stop_stream();
			(void)sp1_cybt_disconnect();
			cli_puts("BT DISCONNECTED\r\n");
		} else if (strcmp(sub, "off") == 0) {
			sp1_cybt_set_enabled(false);
			cli_puts("BT OFF\r\n");
		} else if (strcmp(sub, "avrcp caps") == 0) {
			snprintf(out, sizeof(out), "AVRCP caps_valid=%u ct=%u tg=%u\r\n",
				 sp1_cybt_avrcp_caps_valid(), sp1_cybt_avrcp_has_ct(), sp1_cybt_avrcp_has_tg());
			cli_puts(out);
		} else if (strcmp(sub, "avrcp play") == 0) {
			cli_puts(sp1_cybt_avrcp_play() == 0 ? "AVRCP PLAY\r\n" : "AVRCP UNSUPPORTED/OFFLINE\r\n");
		} else if (strcmp(sub, "avrcp pause") == 0) {
			cli_puts(sp1_cybt_avrcp_pause() == 0 ? "AVRCP PAUSE\r\n" : "AVRCP UNSUPPORTED/OFFLINE\r\n");
		} else if (strcmp(sub, "avrcp next") == 0) {
			cli_puts(sp1_cybt_avrcp_next() == 0 ? "AVRCP NEXT\r\n" : "AVRCP UNSUPPORTED/OFFLINE\r\n");
		} else if (strcmp(sub, "avrcp prev") == 0) {
			cli_puts(sp1_cybt_avrcp_prev() == 0 ? "AVRCP PREV\r\n" : "AVRCP UNSUPPORTED/OFFLINE\r\n");
		} else if (strncmp(sub, "avrcp vol ", 10) == 0) {
			int pct = 0;
			int r = parse_uint_strict(sub + 10, 0, 100, &pct) ?
				sp1_cybt_avrcp_set_vol_pct((uint8_t)pct) : -EINVAL;
			snprintf(out, sizeof(out), r == 0 ? "AVRCP VOL %d%%\r\n" : "AVRCP VOL ERR %d\r\n",
				 r == 0 ? pct : r);
			cli_puts(out);
		} else cli_puts("ERR bt status|on|probe|caps|scan|list|pair|connect|stream start|stop|off|avrcp ...\r\n");
	} else if (strncmp(cmd, "dyson ", 6) == 0 && g_ops) {
		const char *sub = cmd + 6;
		if (strcmp(sub, "status") == 0) {
			bool ref = g_ops->get_dyson_anc && g_ops->get_dyson_eq && g_ops->get_dyson_fan &&
				   g_ops->get_dyson_anc() == 0 && g_ops->get_dyson_eq() == 0 &&
				   g_ops->get_dyson_fan() == 0;
			snprintf(out, sizeof(out), "DYSON anc=%u eq=%u fan=%u visor=%u eq_locked=%u ref=%u\r\n",
				 g_ops->get_dyson_anc ? g_ops->get_dyson_anc() : 0U,
				 g_ops->get_dyson_eq ? g_ops->get_dyson_eq() : 0U,
				 g_ops->get_dyson_fan ? g_ops->get_dyson_fan() : 0U,
				 g_ops->get_dyson_visor ? g_ops->get_dyson_visor() : 0U,
				 g_ops->get_bypass ? !g_ops->get_bypass() : 0U,
				 ref);
			cli_puts(out);
		} else if (strncmp(sub, "anc ", 4) == 0 && g_ops->set_dyson_anc) {
			if (strcmp(sub + 4, "nc") == 0) g_ops->set_dyson_anc(0U);
			else if (strcmp(sub + 4, "trans") == 0) g_ops->set_dyson_anc(2U);
			else if (strcmp(sub + 4, "off") == 0) g_ops->set_dyson_anc(3U);
			else { cli_puts("ERR dyson anc nc|trans|off\r\n"); return; }
		} else if (strncmp(sub, "eq ", 3) == 0 && g_ops->set_dyson_eq) {
			if (strcmp(sub + 3, "enh") == 0) g_ops->set_dyson_eq(0U);
			else if (strcmp(sub + 3, "bass") == 0) g_ops->set_dyson_eq(1U);
			else if (strcmp(sub + 3, "neut") == 0) g_ops->set_dyson_eq(2U);
			else { cli_puts("ERR dyson eq enh|bass|neut\r\n"); return; }
		} else if (strncmp(sub, "fan ", 4) == 0 && g_ops->set_dyson_fan) {
			if (strcmp(sub + 4, "off") == 0) g_ops->set_dyson_fan(0U);
			else if (strcmp(sub + 4, "rest") == 0) g_ops->set_dyson_fan(1U);
			else if (strcmp(sub + 4, "light") == 0) g_ops->set_dyson_fan(2U);
			else if (strcmp(sub + 4, "mod") == 0) g_ops->set_dyson_fan(3U);
			else { cli_puts("ERR dyson fan off|rest|light|mod\r\n"); return; }
		} else if (strcmp(sub, "visor 0") == 0 && g_ops->set_dyson_visor) {
			g_ops->set_dyson_visor(false);
			cli_puts("DYSON VISOR 0\r\n");
		} else if (strcmp(sub, "visor 1") == 0 && g_ops->set_dyson_visor) {
			g_ops->set_dyson_visor(true);
			cli_puts("DYSON VISOR 1\r\n");
		} else {
			cli_puts("ERR dyson status|anc nc|trans|off|eq enh|bass|neut|fan off|rest|light|mod|visor 0|1\r\n");
		}
	} else if (strncmp(cmd, "loudness ", 9) == 0) {
		const char *sub = cmd + 9;
		if (strcmp(sub, "off") == 0) { sp1_audio_set_loudness_mode(SP1_LOUDNESS_OFF); cli_puts("LOUDNESS OFF\r\n"); }
		else if (strcmp(sub, "apple") == 0) { sp1_audio_set_loudness_mode(SP1_LOUDNESS_APPLE); cli_puts("LOUDNESS APPLE\r\n"); }
		else if (strcmp(sub, "full") == 0) { sp1_audio_set_loudness_mode(SP1_LOUDNESS_FULL); cli_puts("LOUDNESS FULL\r\n"); }
		else if (strncmp(sub, "ref ", 4) == 0) {
			float spl;
			if (!parse_db(sub + 4, &spl)) { cli_puts("ERR loudness ref <spl>\r\n"); return; }
			sp1_audio_set_loudness_ref_spl(spl);
			snprintf(out, sizeof(out), "LOUDNESS REF %sdB SPL\r\n", fixed(a, spl, 1));
			cli_puts(out);
		} else if (strcmp(sub, "status") == 0) {
			snprintf(out, sizeof(out), "LOUDNESS mode=%s ref=%sdB\r\n",
				 sp1_loudness_mode_name(sp1_audio_get_loudness_mode()),
				 fixed(a, sp1_audio_get_loudness_ref_spl(), 1));
			cli_puts(out);
		} else { cli_puts("ERR loudness off|apple|full|ref <spl>|status\r\n"); return; }
		if (strcmp(sub, "status") != 0 && g_ops) {
			if (g_ops->on_gain_changed) g_ops->on_gain_changed();
			else if (g_ops->get_vol_db && g_ops->set_vol_db) g_ops->set_vol_db(g_ops->get_vol_db());
		}
	} else if (strncmp(cmd, "atmos ", 6) == 0) {
		const char *sub = cmd + 6;
		if (sp1_audio_channels() > 2U && strncmp(sub, "layout ", 7) == 0) {
			cli_puts("ERR fixed USB bed layout\r\n"); return;
		}
		if (strcmp(sub, "off") == 0) { sp1_audio_set_atmos_mode(SP1_ATMOS_OFF); cli_puts("BED DOWNMIX\r\n"); }
		else if (strcmp(sub, "near") == 0) { sp1_audio_set_atmos_mode(SP1_ATMOS_NEAR); cli_puts("BED NEAR\r\n"); }
		else if (strcmp(sub, "mid") == 0) { sp1_audio_set_atmos_mode(SP1_ATMOS_MID); cli_puts("BED MID\r\n"); }
		else if (strcmp(sub, "far") == 0) { sp1_audio_set_atmos_mode(SP1_ATMOS_FAR); cli_puts("BED FAR\r\n"); }
		else if (strcmp(sub, "layout 51") == 0) { sp1_audio_set_atmos_layout(SP1_LAYOUT_5_1); cli_puts("BED TEST LAYOUT 5.1\r\n"); }
		else if (strcmp(sub, "layout 71") == 0) { sp1_audio_set_atmos_layout(SP1_LAYOUT_7_1); cli_puts("BED TEST LAYOUT 7.1\r\n"); }
		else if (strcmp(sub, "layout 512") == 0) { sp1_audio_set_atmos_layout(SP1_LAYOUT_5_1_2); cli_puts("BED TEST LAYOUT 5.1.2\r\n"); }
		else if (strcmp(sub, "target dolby") == 0) {
			sp1_audio_set_atmos_target(SP1_ATMOS_TARGET_DOLBY);
			if (g_ops && g_ops->on_atmos_target) g_ops->on_atmos_target(SP1_ATMOS_TARGET_DOLBY);
			cli_puts("BED TARGET dolby\r\n");
		} else if (strcmp(sub, "target apple") == 0) {
			sp1_audio_set_atmos_target(SP1_ATMOS_TARGET_APPLE);
			if (g_ops && g_ops->on_atmos_target) g_ops->on_atmos_target(SP1_ATMOS_TARGET_APPLE);
			cli_puts("BED TARGET apple\r\n");
		} else if (strncmp(sub, "dist ", 5) == 0) {
			char *pair_s = cmd + 11;
			char *dist_s = strchr(pair_s, ' ');
			if (!dist_s) {
				cli_puts("ERR atmos dist front|side|aux|fc off|near|mid|far\r\n"); return;
			}
			*dist_s++ = '\0';
			while (*dist_s == ' ') ++dist_s;
			int pid = strcmp(pair_s, "front") == 0 ? SP1_ATMOS_PAIR_FRONT :
				  strcmp(pair_s, "side") == 0 ? SP1_ATMOS_PAIR_SIDE :
				  strcmp(pair_s, "aux") == 0 ? SP1_ATMOS_PAIR_AUX :
				  strcmp(pair_s, "fc") == 0 ? SP1_ATMOS_PAIR_FC : -1;
			int did = strcmp(dist_s, "off") == 0 ? SP1_ATMOS_OFF :
				  strcmp(dist_s, "near") == 0 ? SP1_ATMOS_NEAR :
				  strcmp(dist_s, "mid") == 0 ? SP1_ATMOS_MID :
				  strcmp(dist_s, "far") == 0 ? SP1_ATMOS_FAR : -1;
			if (pid < 0 || did < 0) {
				cli_puts("ERR atmos dist front|side|aux|fc off|near|mid|far\r\n"); return;
			}
			sp1_audio_set_atmos_pair_dist((sp1_atmos_pair_id_t)pid, (sp1_atmos_binaural_mode_t)did);
			snprintf(out, sizeof(out), "BED DIST %s=%s\r\n", pair_s, dist_s);
			cli_puts(out);
		} else if (strcmp(sub, "selftest") == 0) {
			uint32_t cyc = sp1_audio_atmos_selftest_cycles();
			if (!cyc) { cli_puts("ERR needs idle stereo build and cycle counter\r\n"); return; }
			snprintf(out, sizeof(out), "BED SELFTEST input=synthetic-s16 mode=%s target=%s layout=%s cycles=%u\r\n",
				 sp1_atmos_mode_name(sp1_audio_get_atmos_mode()),
				 sp1_atmos_target_name(sp1_audio_get_atmos_target()),
				 sp1_atmos_layout_name(sp1_audio_get_atmos_layout()), cyc);
			cli_puts(out);
		} else if (strcmp(sub, "status") == 0) {
			stream_status();
		} else cli_puts("ERR atmos off|near|mid|far|target dolby|apple|dist <pair> <dist>|layout 51|71|512|selftest|status\r\n");
	} else if (strncmp(cmd, "spatial ", 8) == 0) {
		if (sp1_audio_channels() > 2U) { cli_puts("ERR stereo spatial disabled for bed\r\n"); return; }
		const char *sub = cmd + 8;
		if (strcmp(sub, "off") == 0) { sp1_audio_set_spatial_mode(SP1_SPATIAL_OFF); cli_puts("SPATIAL OFF\r\n"); }
		else if (strcmp(sub, "crossfeed") == 0) { sp1_audio_set_spatial_mode(SP1_SPATIAL_CROSSFEED); cli_puts("SPATIAL CROSSFEED\r\n"); }
		else if (strcmp(sub, "apple") == 0) { sp1_audio_set_spatial_mode(SP1_SPATIAL_APPLE); cli_puts("SPATIAL APPLE\r\n"); }
		else if (strcmp(sub, "dolby") == 0) { sp1_audio_set_spatial_mode(SP1_SPATIAL_DOLBY); cli_puts("SPATIAL DOLBY\r\n"); }
		else if (strcmp(sub, "status") == 0) {
			snprintf(out, sizeof(out), "SPATIAL mode=%s\r\n",
				 sp1_spatial_mode_name(sp1_audio_get_spatial_mode()));
			cli_puts(out);
		} else { cli_puts("ERR spatial off|crossfeed|apple|dolby|status\r\n"); return; }
		if (strcmp(sub, "status") != 0 && g_ops && g_ops->on_gain_changed) {
			g_ops->on_gain_changed();
		}
	} else if (strcmp(cmd, "usb mode") == 0 && g_ops && g_ops->get_usb_mode) {
		static const char *const names[4] = { "2.0", "5.1", "5.1.2", "7.1" };
		uint8_t m = g_ops->get_usb_mode();

		snprintf(out, sizeof(out), "USB MODE %s\r\n", names[m < 4U ? m : 0U]);
		cli_puts(out);
	} else if (strncmp(cmd, "usb mode ", 9) == 0 && g_ops && g_ops->get_usb_mode && g_ops->set_usb_mode) {
		static const char *const names[4] = { "2.0", "5.1", "5.1.2", "7.1" };
		const char *arg = cmd + 9;
		int target = -1;

		for (int i = 0; i < 4; i++) {
			if (strcmp(arg, names[i]) == 0) {
				target = i;
				break;
			}
		}
		if (target < 0) {
			cli_puts("ERR usb mode 2.0|5.1|5.1.2|7.1\r\n");
		} else {
			int err = g_ops->set_usb_mode((uint8_t)target);

			if (err) snprintf(out, sizeof(out), "ERR usb mode not saved %d\r\n", err);
			else snprintf(out, sizeof(out), "USB MODE %s\r\n", names[target]);
			cli_puts(out);
		}
	} else if (strcmp(cmd, "dfu") == 0) {
		cli_puts("Entering DFU bootloader...\r\n");
		k_msleep(20);
		if (g_ops && g_ops->on_dfu) g_ops->on_dfu();
		else sp1_safety_enter_dfu();
	} else if (cmd[0] != '\0') {
		cli_puts("cmds: status perf [reset] stacks selftest pincheck peq vol <dB> bypass on|off slot <0..3> out auto|hp|spk|bt usb mode [2.0|5.1|5.1.2|7.1] bt <cmd> dyson <cmd> spatial <mode> loudness <mode> atmos <cmd> dfu\r\n");
	}
}

int sp1_cdc_cli_init(const sp1_cli_ops_t *ops)
{
	g_ops = ops;
	g_uart = DEVICE_DT_GET(DT_NODELABEL(cdc_acm_uart0));
	if (!device_is_ready(g_uart)) {
		return -ENODEV;
	}
	uart_irq_callback_set(g_uart, cdc_uart_isr);
	uart_irq_rx_enable(g_uart);
	return 0;
}

void sp1_cdc_cli_poll(void)
{
	if (!g_uart) return;
	uint8_t buf[32];

	for (;;) {
		k_spinlock_key_t key = k_spin_lock(&g_rx_lock);
		uint32_t n = ring_buf_get(&g_rx_rb, buf, sizeof(buf));
		bool lost = n == 0U && g_rx_lost;

		if (lost) g_rx_lost = false;
		k_spin_unlock(&g_rx_lock, key);
		if (lost) {
			sp1_line_lost(&g_line);
			continue;
		}
		if (n == 0U) break;
		for (uint32_t i = 0U; i < n; i++) {
			sp1_line_event_t event = sp1_line_feed(&g_line, (char)buf[i]);

			if (event == SP1_LINE_READY) handle_cmd(g_line.text);
			else if (event == SP1_LINE_BAD) cli_puts("ERR line too long or input lost\r\n");
		}
	}
}
