#include "cli.h"
#include "audio.h"
#include "cs42l42.h"
#include "cybt.h"
#include "safety.h"
#include "tas2505.h"
#include "ui.h"
#include "usb.h"

#include <math.h>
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
static char g_line[96];
static size_t g_pos;
static bool g_last_cr;

static void cdc_uart_isr(const struct device *dev, void *user_data)
{
	ARG_UNUSED(user_data);

	while (uart_irq_update(dev) && uart_irq_is_pending(dev)) {
		if (uart_irq_rx_ready(dev)) {
			uint8_t buf[64];
			int n = uart_fifo_read(dev, buf, sizeof(buf));

			if (n > 0) {
				k_spinlock_key_t key = k_spin_lock(&g_rx_lock);

				(void)ring_buf_put(&g_rx_rb, buf, (uint32_t)n);
				k_spin_unlock(&g_rx_lock, key);
			}
		}
		if (uart_irq_tx_ready(dev)) {
			uint8_t *ptr = NULL;
			k_spinlock_key_t key = k_spin_lock(&g_tx_lock);
			uint32_t avail = ring_buf_get_claim(&g_tx_rb, &ptr, 64U);

			if (avail == 0U) {
				uart_irq_tx_disable(dev);
				k_spin_unlock(&g_tx_lock, key);
			} else {
				int sent = uart_fifo_fill(dev, ptr, (int)avail);

				(void)ring_buf_get_finish(&g_tx_rb, sent > 0 ? (uint32_t)sent : 0U);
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

	(void)ring_buf_put(&g_tx_rb, (const uint8_t *)s, len);
	k_spin_unlock(&g_tx_lock, key);
	uart_irq_tx_enable(g_uart);
}

static void print_stage(const char *name, const sp1_stage_cyc_t *st)
{
	char out[96];
	uint32_t pct_x10 = (st->ema * 1000U) / 85333U;
	snprintf(out, sizeof(out), "  %-8s last=%6u ema=%6u peak=%6u (%u.%u%%)\r\n",
		 name, st->last, st->ema, st->peak, pct_x10 / 10U, pct_x10 % 10U);
	cli_puts(out);
}

static void handle_cmd(char *cmd)
{
	char out[224];

	if (strcmp(cmd, "status") == 0) {
		const cybt_ctx_t *bt = sp1_cybt_ctx();
		sp1_perf_t pf;
		sp1_audio_get_perf(&pf);
		uint32_t pct_x10 = (pf.total.ema * 1000U) / 85333U;

		snprintf(out, sizeof(out),
			 "sp1-dac fw=1.0 resetreas=0x%08x cs42=%u tas=%u usb_stream=%u pkts=%u "
			 "fill=%u urun=%u orun=%u slot=%u bypass=%u out=%u spatial=%s "
			 "loudness=%s vol=%.2fdB bt=%s cpu=%u.%u%%\r\n",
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
			 (double)(g_ops ? g_ops->get_vol_db() : 0.0f),
			 cybt_state_name(bt->state),
			 pct_x10 / 10U, pct_x10 % 10U);
		cli_puts(out);
	} else if (strcmp(cmd, "perf") == 0) {
		sp1_perf_t pf;
		sp1_audio_get_perf(&pf);
		snprintf(out, sizeof(out), "PERF blocks=%u budget=85333cyc@64MHz\r\n", pf.blocks);
		cli_puts(out);
		print_stage("asrc", &pf.asrc);
		print_stage("atmos", &pf.atmos);
		print_stage("spatial", &pf.spatial);
		print_stage("loudness", &pf.loudness);
		print_stage("peq", &pf.peq);
		print_stage("total", &pf.total);
	} else if (strcmp(cmd, "perf reset") == 0) {
		sp1_audio_reset_perf();
		cli_puts("PERF RESET\r\n");
	} else if (strcmp(cmd, "stacks") == 0) {
		size_t main_unused = 0U;

		(void)k_thread_stack_space_get(k_current_get(), &main_unused);
		snprintf(out, sizeof(out), "STACKS main_unused=%u audio_unused=%u\r\n",
			 (unsigned)main_unused, (unsigned)sp1_audio_stack_unused());
		cli_puts(out);
	} else if (strcmp(cmd, "selftest") == 0) {
		snprintf(out, sizeof(out),
			 "SELFTEST cs42=%s tas=%s osc=0x%02x step=%u hp=%u det1=0x%02x i2s_rst=%u vbus=%u chg=%u pgood=%u fn=%u iset=%d\r\n",
			 sp1_cs42l42_is_online() ? "OK" : "OFFLINE",
			 sp1_tas2505_is_online() ? "OK" : "OFFLINE",
			 sp1_cs42l42_osc_stat(), sp1_cs42l42_init_step(),
			 sp1_cs42l42_poll_plug_inserted(NULL), sp1_cs42l42_det_status(),
			 sp1_audio_i2s_restarts(),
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
		snprintf(out, sizeof(out), "PEQ slot=%u wire_id=%u bypass=%u preamp=%.1fdB\r\n",
			 wp->active_slot_idx, wp->active_slot_id,
			 wp->live.global_bypass, (double)wp->live.preamp_db);
		cli_puts(out);
		for (uint32_t i = 0; i < SP1_PEQ_MAX_BANDS; i++) {
			const sp1_peq_band_cfg_t *b = &wp->live.bands[i];
			snprintf(out, sizeof(out), "  B%u en=%u t=%u f=%.0f Q=%.3f g=%.2f\r\n",
				 i, b->enabled, (unsigned)b->type,
				 (double)b->freq_hz, (double)b->q, (double)b->gain_db);
			cli_puts(out);
		}
	} else if (strncmp(cmd, "vol ", 4) == 0 && g_ops) {
		char *end = NULL;
		float db = strtof(cmd + 4, &end);

		if (end == cmd + 4 || *end != '\0' || !isfinite(db)) {
			cli_puts("ERR vol <dB>\r\n");
			return;
		}
		g_ops->set_vol_db(db);
		snprintf(out, sizeof(out), "VOL %.2fdB\r\n", (double)db);
		cli_puts(out);
	} else if (strcmp(cmd, "bypass on") == 0 && g_ops) {
		g_ops->set_bypass(true);
		cli_puts("BYPASS ON\r\n");
	} else if (strcmp(cmd, "bypass off") == 0 && g_ops) {
		g_ops->set_bypass(false);
		cli_puts("BYPASS OFF\r\n");
	} else if (strncmp(cmd, "slot ", 5) == 0 && g_ops) {
		int s = atoi(cmd + 5);
		if (s >= 0 && s < 4) {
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
			snprintf(out, sizeof(out), "BT state=%s scans=%u bond=%u\r\n",
				 cybt_state_name(bt->state), bt->scan_count, bt->bond.valid);
			cli_puts(out);
		} else if (strcmp(sub, "scan") == 0) {
			(void)sp1_cybt_scan();
			cli_puts("BT SCAN started\r\n");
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
			int pct = atoi(sub + 10);
			int r = (pct >= 0 && pct <= 100) ? sp1_cybt_avrcp_set_vol_pct((uint8_t)pct) : -EINVAL;
			snprintf(out, sizeof(out), r == 0 ? "AVRCP VOL %d%%\r\n" : "AVRCP VOL ERR %d\r\n", pct);
			cli_puts(out);
		} else cli_puts("ERR bt status|scan|pair|connect|disconnect|off|avrcp ...\r\n");
	} else if (strncmp(cmd, "loudness ", 9) == 0) {
		const char *sub = cmd + 9;
		if (strcmp(sub, "off") == 0) { sp1_audio_set_loudness_mode(SP1_LOUDNESS_OFF); cli_puts("LOUDNESS OFF\r\n"); }
		else if (strcmp(sub, "apple") == 0) { sp1_audio_set_loudness_mode(SP1_LOUDNESS_APPLE); cli_puts("LOUDNESS APPLE\r\n"); }
		else if (strcmp(sub, "full") == 0) { sp1_audio_set_loudness_mode(SP1_LOUDNESS_FULL); cli_puts("LOUDNESS FULL\r\n"); }
		else if (strncmp(sub, "ref ", 4) == 0) {
			float spl = strtof(sub + 4, NULL);
			sp1_audio_set_loudness_ref_spl(spl);
			snprintf(out, sizeof(out), "LOUDNESS REF %.1fdB SPL\r\n", (double)spl);
			cli_puts(out);
		} else if (strcmp(sub, "status") == 0) {
			snprintf(out, sizeof(out), "LOUDNESS mode=%s ref=%.1fdB\r\n",
				 sp1_loudness_mode_name(sp1_audio_get_loudness_mode()),
				 (double)sp1_audio_get_loudness_ref_spl());
			cli_puts(out);
		} else cli_puts("ERR loudness off|apple|full|ref <spl>|status\r\n");
		if (g_ops && g_ops->get_vol_db && g_ops->set_vol_db && strcmp(sub, "status") != 0) {
			g_ops->set_vol_db(g_ops->get_vol_db());
		}
	} else if (strncmp(cmd, "atmos ", 6) == 0) {
		const char *sub = cmd + 6;
		if (strcmp(sub, "off") == 0) { sp1_audio_set_atmos_mode(SP1_ATMOS_OFF); cli_puts("ATMOS OFF\r\n"); }
		else if (strcmp(sub, "near") == 0) { sp1_audio_set_atmos_mode(SP1_ATMOS_NEAR); cli_puts("ATMOS NEAR\r\n"); }
		else if (strcmp(sub, "mid") == 0) { sp1_audio_set_atmos_mode(SP1_ATMOS_MID); cli_puts("ATMOS MID\r\n"); }
		else if (strcmp(sub, "far") == 0) { sp1_audio_set_atmos_mode(SP1_ATMOS_FAR); cli_puts("ATMOS FAR\r\n"); }
		else if (strcmp(sub, "layout 51") == 0) { sp1_audio_set_atmos_layout(SP1_LAYOUT_5_1); cli_puts("ATMOS LAYOUT 5.1\r\n"); }
		else if (strcmp(sub, "layout 71") == 0) { sp1_audio_set_atmos_layout(SP1_LAYOUT_7_1); cli_puts("ATMOS LAYOUT 7.1\r\n"); }
		else if (strcmp(sub, "layout 512") == 0) { sp1_audio_set_atmos_layout(SP1_LAYOUT_5_1_2); cli_puts("ATMOS LAYOUT 5.1.2\r\n"); }
		else if (strcmp(sub, "selftest") == 0) {
			uint32_t cyc = sp1_audio_atmos_selftest_cycles();
			snprintf(out, sizeof(out), "ATMOS SELFTEST mode=%s layout=%s cycles=%u\r\n",
				 sp1_atmos_mode_name(sp1_audio_get_atmos_mode()),
				 sp1_atmos_layout_name(sp1_audio_get_atmos_layout()), cyc);
			cli_puts(out);
		} else if (strcmp(sub, "status") == 0) {
			snprintf(out, sizeof(out), "ATMOS mode=%s layout=%s\r\n",
				 sp1_atmos_mode_name(sp1_audio_get_atmos_mode()),
				 sp1_atmos_layout_name(sp1_audio_get_atmos_layout()));
			cli_puts(out);
		} else cli_puts("ERR atmos off|near|mid|far|layout 51|71|512|selftest|status\r\n");
	} else if (strncmp(cmd, "spatial ", 8) == 0) {
		const char *sub = cmd + 8;
		if (strcmp(sub, "off") == 0) { sp1_audio_set_spatial_mode(SP1_SPATIAL_OFF); cli_puts("SPATIAL OFF\r\n"); }
		else if (strcmp(sub, "crossfeed") == 0) { sp1_audio_set_spatial_mode(SP1_SPATIAL_CROSSFEED); cli_puts("SPATIAL CROSSFEED\r\n"); }
		else if (strcmp(sub, "studio") == 0) { sp1_audio_set_spatial_mode(SP1_SPATIAL_STUDIO); cli_puts("SPATIAL STUDIO\r\n"); }
		else if (strcmp(sub, "spatial") == 0) { sp1_audio_set_spatial_mode(SP1_SPATIAL_SPATIAL); cli_puts("SPATIAL SPATIAL\r\n"); }
		else if (strcmp(sub, "status") == 0) {
			snprintf(out, sizeof(out), "SPATIAL mode=%s\r\n",
				 sp1_spatial_mode_name(sp1_audio_get_spatial_mode()));
			cli_puts(out);
		} else cli_puts("ERR spatial off|crossfeed|studio|spatial|status\r\n");
	} else if (strcmp(cmd, "dfu") == 0) {
		cli_puts("Entering DFU bootloader...\r\n");
		k_msleep(20);
		sp1_safety_enter_dfu();
	} else if (cmd[0] != '\0') {
		cli_puts("cmds: status perf [reset] stacks selftest pincheck peq vol <dB> bypass on|off slot <0..3> out auto|hp|spk|bt bt <cmd> spatial <mode> loudness <mode> atmos <cmd> dfu\r\n");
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

		k_spin_unlock(&g_rx_lock, key);
		if (n == 0U) break;
		for (uint32_t i = 0U; i < n; i++) {
			unsigned char c = buf[i];

			if (c == '\r') {
				g_line[g_pos] = '\0';
				handle_cmd(g_line);
				g_pos = 0U;
				g_last_cr = true;
			} else if (c == '\n') {
				if (g_last_cr) {
					g_last_cr = false;
					continue;
				}
				g_line[g_pos] = '\0';
				handle_cmd(g_line);
				g_pos = 0U;
			} else {
				g_last_cr = false;
				if (g_pos + 1U < sizeof(g_line)) {
					g_line[g_pos++] = (char)c;
				}
			}
		}
	}
}
