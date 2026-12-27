#include "cli.h"
#include "audio.h"
#include "avrcp.h"
#include "btdecode.h"
#include "cs42l42.h"
#include "cybt.h"
#include "dyson.h"
#include "dysongatt.h"
#include "hcd.h"
#include "hciuart.h"
#include "line.h"
#include "route.h"
#include "safety.h"
#include "tas2505.h"
#include "ui.h"
#include "usb.h"

#include <math.h>
#include <nrfx.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <zephyr/device.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/ring_buffer.h>

RING_BUF_DECLARE(g_rx_rb, 512);
RING_BUF_DECLARE(g_tx_rb, 1024);
static struct k_spinlock g_rx_lock;
static struct k_spinlock g_tx_lock;

static const struct device *g_uart;
static const sp1_cli_ops_t *g_ops;
static sp1_line_t g_line;
static uint32_t g_cli_act_seq;
static bool g_rx_full;
static uint32_t g_tx_dropped;

static const char *const image_names[] = { "none", "ready", "runs", "failed" };
static const char *const codec_names[] = { "none", "sbc", "aac" };
static const char *const codec_modes[] = { "auto", "js51", "xq" };
static const char *const input_modes[SP1_IN_COUNT] = { "auto", "usb", "bt" };
static const char *const usb_modes[] = { "2.0", "5.1", "5.1.2", "7.1" };

static void cdc_uart_isr(const struct device *dev, void *user_data)
{
	ARG_UNUSED(user_data);

	while (uart_irq_update(dev), uart_irq_is_pending(dev)) {
		if (uart_irq_rx_ready(dev)) {
			uint8_t buf[64];
			k_spinlock_key_t key = k_spin_lock(&g_rx_lock);
			const uint32_t space = ring_buf_space_get(&g_rx_rb);

			// unread packets stay with the class and the host waits
			if (!space) {
				g_rx_full = true;
				uart_irq_rx_disable(dev);
			}
			k_spin_unlock(&g_rx_lock, key);
			const int n = space ? uart_fifo_read(dev, buf, (int)MIN(space, sizeof(buf))) : 0;

			if (n > 0) {
				key = k_spin_lock(&g_rx_lock);
				(void)ring_buf_put(&g_rx_rb, buf, (uint32_t)n);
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

static void __printf_like(1, 2) cli_printf(const char *fmt, ...)
{
	char text[560];
	va_list args;

	va_start(args, fmt);
	(void)vsnprintf(text, sizeof(text), fmt, args);
	va_end(args);
	cli_puts(text);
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
		if (*s < '0' || *s > '9') return false;
		digits = true;
		if (scale == 1000000U) continue;
		if (value > 99999999U) return false;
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
	long v = 0;

	// strtol would take signs and leading spaces
	for (const char *p = s; *p; ++p) {
		if (*p < '0' || *p > '9' || v > hi) return false;
		v = v * 10 + (*p - '0');
	}
	if (v < lo || v > hi) return false;
	*out = (int)v;
	return true;
}

// the phone is stereo whatever layout the computer uses
static bool stereo_input(void)
{
	return sp1_audio_channels() <= 2U || (g_ops && g_ops->get_input && (g_ops->get_input() & 0x80U));
}

static void stream_status(void)
{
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
	cli_printf("usb_ch=%u mask=0x%04x pcm=48000/%u active=%u render_mode=%s rejected=%u objects=no\r\n",
		   ch, msk, bits, active, active ? path : "idle", sp1_usb_rx_rejected());
	uint32_t mask = active ? sp1_audio_activity() : 0;
	cli_printf("%s_layout=%s mode=%s target=%s slot=%u active_ch_mask=0x%02x%s\r\n",
		   bed ? "bed" : "synthetic", sp1_atmos_layout_name(sp1_audio_get_atmos_layout()),
		   sp1_atmos_mode_name(sp1_audio_get_atmos_mode()),
		   sp1_atmos_target_name(sp1_audio_get_atmos_target()), g_ops->get_surround(), mask,
		   !bed ? " (not measured)" : (mask && !(mask & ~3U) ? " front-only" : ""));
}

static bool parse_hex(const char *s, uint8_t *dst, size_t n)
{
	for (size_t i = 0; i < 2U * n; ++i) {
		const char c = s[i];
		const int v = c >= '0' && c <= '9' ? c - '0' : (c | 32) >= 'a' && (c | 32) <= 'f' ? (c | 32) - 'a' + 10 : -1;

		if (v < 0) return false;
		dst[i / 2U] = (uint8_t)(i & 1U ? dst[i / 2U] | v : v << 4);
	}
	return true;
}

static int find_word(const char *word, const char *const *list, size_t n)
{
	for (size_t i = 0U; i < n; ++i) {
		if (strcmp(word, list[i]) == 0) return (int)i;
	}
	return -1;
}

// next word of the line, ended in place
static char *next_word(char **line)
{
	char *word = *line, *end = strchr(word, ' ');

	*line = end ? end + 1 : word + strlen(word);
	if (end) *end = '\0';
	return word;
}

static sp1_hcd_err_t hcd_cmd(char *arg)
{
	const char *verb = next_word(&arg);
	int n = 0;

	if (strcmp(verb, "begin") == 0) {
		uint8_t crc[4], sha[32];
		const char *len = next_word(&arg), *crc_s = next_word(&arg), *sha_s = next_word(&arg);
		int version;

		if (!parse_uint_strict(len, 1, (int)SP1_HCD_MAX, &n) || strlen(crc_s) != 8U || strlen(sha_s) != 64U ||
		    !parse_hex(crc_s, crc, 4) || !parse_hex(sha_s, sha, 32) ||
		    !parse_uint_strict(arg, 0, 255, &version)) return SP1_HCD_ARG;
		return sp1_hcd_begin((uint32_t)n, (uint32_t)crc[0] << 24 | (uint32_t)crc[1] << 16 | (uint32_t)crc[2] << 8 | crc[3],
				     sha, (uint32_t)version);
	}
	if (strcmp(verb, "chunk") == 0) {
		static uint8_t data[SP1_HCD_CHUNK];
		const char *off = next_word(&arg);
		const size_t len = strlen(arg);

		if (!parse_uint_strict(off, 0, (int)SP1_HCD_MAX, &n) || !len || (len & 1U) || len > 2U * sizeof(data) ||
		    !parse_hex(arg, data, len / 2U)) return SP1_HCD_ARG;
		return sp1_hcd_chunk((uint32_t)n, data, len / 2U);
	}
	if (*arg) return SP1_HCD_ARG;
	if (strcmp(verb, "abort") == 0) {
		sp1_hcd_abort();
		return SP1_HCD_OK;
	}
	const bool commit = strcmp(verb, "commit") == 0;

	if (!commit && strcmp(verb, "erase") != 0) return SP1_HCD_ARG;
	const sp1_hcd_err_t err = commit ? sp1_hcd_commit() : sp1_hcd_erase();

	if (!err) sp1_cybt_image_changed();
	return err;
}

// a field that does not fit is left out whole
static size_t __printf_like(4, 5) add(char *out, size_t cap, size_t at, const char *fmt, ...)
{
	va_list args;

	va_start(args, fmt);
	const int n = vsnprintf(out + at, cap - at, fmt, args);

	va_end(args);
	if (n >= 0 && (size_t)n < cap - at) return at + (size_t)n;
	out[at] = '\0';
	return at;
}

static size_t boot_status(char *out, size_t cap, size_t at)
{
	static const char *const err[] = { "ok", "store", "silent", "rate", "mini", "record", "launch", "banner" };
	static const char *const step[] = { "store", "reset", "baud", "mini", "write", "launch", "banner", "done" };
	cybt_boot_diag boot[2];

	sp1_cybt_boot_diag(boot);
	const cybt_boot_diag *d = &boot[0], *first = &boot[1];

	if (d->err) {
		at = add(out, cap, at, " boot=%s boot_step=%s boot_baud=%u boot_rec=%u boot_op=0x%04x boot_status=%d boot_rx=%s",
			 err[d->err], step[d->step], d->baud, d->rec, d->op, d->status, d->rx_len ? "" : "-");
		for (size_t i = 0U; i < d->rx_len; ++i) at = add(out, cap, at, "%02x", d->rx[i]);
	} else if (d->step == CYBT_STEP_DONE) {
		at = add(out, cap, at, " boot=ok boot_dl=%u", d->load_baud);
	} else {
		at = add(out, cap, at, " boot=none");
	}
	if (first->err) at = add(out, cap, at, " boot_first=%s:%s:%u:%u:0x%04x:%d", err[first->err], step[first->step],
				 first->baud, first->rec, first->op, first->status);
	return at;
}

static const char *role_error(int err)
{
	return err == -ENOTSUP ? " needs the controller image, see bt load-hcd" :
	       err == -ENOENT ? " nothing paired yet" : err ? " failed" : "";
}

static const char *active_sbc_name(const cybt_ctx_t *bt)
{
	static char js[8];
	sp1_cybt_stats_t st;

	if (!cybt_audio_up(bt->state)) return "none";
	if (!bt->v2) return "stock";
	if (!sp1_cybt_codec_known()) return "pending";
	if (!sp1_cybt_js51()) return "xq";
	// joint stereo gives way to a phone or to what the headset takes
	sp1_cybt_stats(&st);
	(void)snprintf(js, sizeof(js), "js%u", st.bp);
	return js;
}

static void bt_status(const cybt_ctx_t *bt)
{
	char out[560];
	sp1_cybt_diag_t diag;
	sp1_btinfo_t info;

	sp1_cybt_diag(&diag);
	sp1_btdecode_info(&info);
	// one write with room kept for the line end, so a full buffer never splits it
	const size_t cap = sizeof(out) - 2U;
	size_t at = add(out, cap, 0U,
		 "BT state=%s scans=%u bond=%u rx=%u frames=%u hcd=%s sbc=%s phone=%s phone_bond=%u codec=%s rate=%u buffer=%u ppm=%d losses=%u crc=%u rebuffers=%u underruns=%u dropped=%u rest=%u%% abs_vol=%u pct=%u last_st=%d",
		 cybt_state_name(bt->state), bt->scan_count, cybt_headset(bt) != NULL,
		 diag.rx_bytes, diag.frames, image_names[sp1_cybt_image()],
		 active_sbc_name(bt),
		 bt->phone.streaming ? "playing" : bt->phone.linked ? "linked" :
		 sp1_cybt_phone_pairing() ? "pairing" : "none", (bt->peer_ok >> CYBT_PEER_PHONE) & 1U,
		 codec_names[info.codec % 3U], info.hz, info.buffer_ms, info.ppm, info.losses, info.crc,
		 info.rebuffers, info.underruns, diag.dropped, info.rest_pct, sp1_cybt_abs_vol_confirmed(), sp1_cybt_headset_pct(), diag.last_status);
	at = boot_status(out, cap, at);
	memcpy(out + at, "\r\n", 3U);
	cli_puts(out);
}

static void bt_diag(const cybt_ctx_t *bt)
{
	sp1_cybt_diag_t diag;
	// headset then phone, central or peripheral and how the last switch ended
	static const char roles[] = "-cp";
	sp1_cybt_stats_t mid;
	sp1_btdiag_t bd;

	sp1_cybt_stats(&mid);
	if (bt->v2 && bt->state != CYBT_STATE_OFF) {
		const uint32_t prev = mid.seq;

		if (sp1_cybt_request_stats() == 0) {
			for (unsigned w = 0U; w < 8U; ++w) {
				k_msleep(10);
				sp1_cybt_poll();
				sp1_cybt_stats(&mid);
				if (mid.seq != prev) break;
			}
		}
	}
	sp1_cybt_diag(&diag);
	sp1_btdecode_diag(&bd);
	cli_printf("BT DIAG hdr=%u,%u,%u,%u,%u,%u ce=%u ovf=%u gap=%u con=%u dec=%u latm=%d aac=%d uerr=%u stg=%u last_st=%d err_op=0x%04x "
		   "f=%d/%u[%02x%02x%02x%02x%02x%02x%02x%02x] "
		   "l=%d/%u[%02x%02x%02x%02x%02x%02x%02x%02x] "
		   "mid=%u/%u/%u/%u/0x%02x role=%c%02x,%c%02x "
		   "vtx=%u vrx=%u vst=%d ct=%u stall=%u loop=%u late=%u trim=%u sgap=%u\r\n",
		   bd.hdr_err[0], bd.hdr_err[1], bd.hdr_err[2],
		   bd.hdr_err[3], bd.hdr_err[4], bd.hdr_err[5],
		   bd.codec_err, bd.overflows, bd.gaps, bd.concealed, bd.undecoded,
		   bd.latm.err, bd.aac_err, sp1_hciuart_errors(),
		   diag.last_stage, diag.last_status, diag.last_err_op,
		   bd.frame.err, bd.frame.len,
		   bd.frame.head[0], bd.frame.head[1], bd.frame.head[2], bd.frame.head[3],
		   bd.frame.head[4], bd.frame.head[5], bd.frame.head[6], bd.frame.head[7],
		   bd.latm.err, bd.latm.len,
		   bd.latm.head[0], bd.latm.head[1], bd.latm.head[2], bd.latm.head[3],
		   bd.latm.head[4], bd.latm.head[5], bd.latm.head[6], bd.latm.head[7],
		   mid.rx_pkts, mid.tx_sent, mid.tx_drops, mid.xoff_hits, mid.flags,
		   roles[mid.role[0] % 3U], mid.switched[0], roles[mid.role[1] % 3U], mid.switched[1],
		   diag.vol_tx, diag.vol_rx, diag.vol_status, diag.ct,
		   bd.stall_ms, bd.loop_ms, bd.late, bd.trim, mid.snk_gap_ms);
}

static void bt_caps(void)
{
	const struct cybt_caps *caps = sp1_cybt_caps();
	sp1_cybt_diag_t diag;

	sp1_cybt_diag(&diag);
	cli_printf("BT CAPS valid=%u rx=%u frames=%u junk=%u last=0x%04x le=%u gatt=%u audio=%u spp=%u hf=%u ct=%u tg=%u ver=%02x%02x%02x%02x%02x%02x%02x%02x%02x groups=",
		   caps->valid, diag.rx_bytes, diag.frames, diag.junk, diag.last_op,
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
	bool any = false;

	for (uint32_t g = 0U; g < 256U; g++) {
		if (cybt_caps_has_group(caps, (uint8_t)g)) {
			cli_printf(any ? " %02x" : "%02x", (unsigned)g);
			any = true;
		}
	}
	cli_puts(any ? "\r\n" : "none\r\n");
}

static void bt_list(const cybt_ctx_t *bt)
{
	cli_printf("BT LIST count=%u\r\n", bt->scan_count);
	for (uint8_t i = 0U; i < bt->scan_count; i++) {
		const cybt_device_t *dev = &bt->scan_results[i];
		uint8_t a[6];

		if (bt->v2) memcpy(a, dev->bda, sizeof(a));
		else cybt_reverse_bda(a, dev->bda);
		cli_printf("  [%u] %02x:%02x:%02x:%02x:%02x:%02x rssi=%d %s cod=0x%06x sink=%u zone=%u\r\n",
			   i, a[0], a[1], a[2], a[3], a[4], a[5],
			   dev->rssi, dev->name, dev->cod, cybt_device_is_audio_sink(dev), dev->zone);
	}
}

static void bt_cmd(char *sub)
{
	const cybt_ctx_t *bt = sp1_cybt_ctx();

	if (strcmp(sub, "status") == 0) {
		bt_status(bt);
	} else if (strcmp(sub, "diag") == 0) {
		bt_diag(bt);
	} else if (strcmp(sub, "on") == 0) {
		sp1_cybt_set_enabled(true);
		sp1_ui_wake(k_uptime_get_32());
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
			cli_printf("ERR bt probe %d\r\n", r);
		}
	} else if (strcmp(sub, "caps") == 0) {
		bt_caps();
	} else if (strcmp(sub, "scan") == 0) {
		(void)sp1_cybt_scan();
		sp1_ui_wake(k_uptime_get_32());
		cli_puts("BT SCAN started\r\n");
	} else if (strcmp(sub, "list") == 0) {
		bt_list(bt);
	} else if (strcmp(sub, "stream start") == 0) {
		int r = sp1_cybt_start_stream();

		if (r == 0) sp1_ui_wake(k_uptime_get_32());
		cli_printf(r == 0 ? "BT STREAM STARTED\r\n" : "BT STREAM ERR %d\r\n", r);
	} else if (strcmp(sub, "stream stop") == 0) {
		(void)sp1_cybt_stop_stream();
		sp1_ui_wake(k_uptime_get_32());
		cli_puts("BT STREAM STOPPED\r\n");
	} else if (strcmp(sub, "pair") == 0) {
		const int r = sp1_cybt_pair_first();

		if (r == 0) sp1_ui_wake(k_uptime_get_32());
		cli_puts(r == 0 ? "BT PAIR connecting best result\r\n" : "BT PAIR no scan results\r\n");
	} else if (strcmp(sub, "connect") == 0) {
		if (cybt_headset(bt)) {
			sp1_cybt_set_enabled(true);
			(void)sp1_cybt_connect_headset();
			sp1_ui_wake(k_uptime_get_32());
			cli_puts("BT CONNECT bonded peer\r\n");
		} else cli_puts("BT CONNECT no bond stored\r\n");
	} else if (strcmp(sub, "disconnect") == 0) {
		(void)sp1_cybt_stop_stream();
		(void)sp1_cybt_disconnect();
		sp1_ui_wake(k_uptime_get_32());
		cli_puts("BT DISCONNECTED\r\n");
	} else if (strcmp(sub, "off") == 0) {
		sp1_cybt_set_enabled(false);
		sp1_ui_wake(k_uptime_get_32());
		cli_puts("BT OFF\r\n");
	} else if ((strncmp(sub, "source ", 7) == 0 || strncmp(sub, "sink ", 5) == 0) && g_ops && g_ops->bt_role) {
		const bool sink = sub[1] == 'i';
		const char *verb = sub + (sink ? 5 : 7);
		const int act = strcmp(verb, "pair") == 0 ? SP1_BT_PAIR : strcmp(verb, "connect") == 0 ? SP1_BT_CONNECT :
				strcmp(verb, "off") == 0 ? SP1_BT_OFF : -1;

		if (act < 0) {
			cli_puts("ERR bt source|sink pair|connect|off\r\n");
			return;
		}
		const int err = g_ops->bt_role(sink, (sp1_bt_action_t)act);

		if (!err) sp1_ui_wake(k_uptime_get_32());
		cli_printf("%s bt %s%s\r\n", err ? "ERR" : "OK", sub, role_error(err));
	} else if (strcmp(sub, "codec") == 0) {
		const uint8_t m = sp1_cybt_src_codec();

		cli_printf("BT CODEC %s active=%s\r\n", codec_modes[m < ARRAY_SIZE(codec_modes) ? m : 0U],
			   active_sbc_name(bt));
	} else if (strncmp(sub, "codec ", 6) == 0) {
		const char *arg = sub + 6;
		const int mode = find_word(arg, codec_modes, ARRAY_SIZE(codec_modes));

		if (mode < 0) {
			cli_puts("ERR bt codec auto|xq|js51\r\n");
			return;
		}
		const int err = sp1_cybt_set_src_codec((uint8_t)mode);

		if (!err) sp1_ui_wake(k_uptime_get_32());
		cli_printf("%s bt codec %s%s\r\n", err ? "ERR" : "OK", arg,
			   err == -ENODEV ? " controller not ready" : err ? " failed" : "");
	} else if (strncmp(sub, "input ", 6) == 0 && g_ops && g_ops->set_input) {
		const char *arg = sub + 6;
		const int mode = find_word(arg, input_modes, ARRAY_SIZE(input_modes));

		if (mode < 0) {
			cli_puts("ERR bt input auto|usb|bt\r\n");
			return;
		}
		const int err = g_ops->set_input((uint8_t)mode);

		if (!err) sp1_ui_wake(k_uptime_get_32());
		cli_printf("%s bt input %s%s\r\n", err ? "ERR" : "OK", arg, role_error(err));
	} else if (strncmp(sub, "load-hcd ", 9) == 0) {
		const sp1_hcd_err_t err = hcd_cmd(sub + 9);

		cli_printf("%s hcd %s\r\n", err ? "ERR" : "OK", sp1_hcd_error(err));
	} else if (strcmp(sub, "avrcp caps") == 0) {
		cli_printf("AVRCP caps_valid=%u ct=%u tg=%u\r\n",
			   sp1_cybt_avrcp_caps_valid(), sp1_cybt_avrcp_has_ct(), sp1_cybt_avrcp_has_tg());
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
		cli_printf(r == 0 ? "AVRCP VOL %d%%\r\n" : "AVRCP VOL ERR %d\r\n",
			   r == 0 ? pct : r);
	} else cli_puts("ERR bt status|on|probe|caps|scan|list|pair|connect|stream start|stop|off|codec|source|sink pair|connect|off|load-hcd ...|avrcp ...\r\n");
}

// a key or an account id as 32 hex digits, dashes as in a guid are skipped
static bool parse_secret(const char *s, uint8_t out[SP1_DYSON_SECRET_LEN])
{
	char hex[2U * SP1_DYSON_SECRET_LEN + 1U];
	size_t n = 0U;

	for (; *s && n < sizeof(hex); ++s) {
		if (*s != '-') hex[n++] = *s;
	}
	const bool ok = n == sizeof(hex) - 1U && !*s && parse_hex(hex, out, SP1_DYSON_SECRET_LEN);

	dyson_wipe(hex, sizeof(hex));
	return ok;
}

// neither the reply nor the line buffer keeps the secret
static void dyson_secret(char *arg, const char *name, int (*load)(uint8_t *), int (*save)(const uint8_t *), int (*clear)(void))
{
	uint8_t secret[SP1_DYSON_SECRET_LEN];
	int err;

	if (strcmp(arg, "status") == 0) {
		cli_printf("DYSON %s present=%u\r\n", name, load(secret) == 0);
		dyson_wipe(secret, sizeof(secret));
		return;
	}
	const bool clears = strcmp(arg, "clear") == 0, good = clears || parse_secret(arg, secret);

	dyson_wipe(arg, strlen(arg));
	// flash work would stall the loader
	if (!good) err = -EINVAL;
	else if (sp1_cybt_loading()) err = -EBUSY;
	else err = clears ? clear() : save(secret);
	dyson_wipe(secret, sizeof(secret));
	// a session with the old secret ends either way
	if (!err) sp1_dyson_disconnect();
	if (err) cli_printf("ERR dyson %s %s\r\n", name, err == -EINVAL ? "<32 hex>|clear|status" : err == -EBUSY ? "bluetooth is starting" : "not saved");
	else cli_printf("OK dyson %s %s\r\n", name, clears ? "cleared" : "saved");
}

static void dyson_connect(void)
{
	const int err = sp1_dyson_connect();

	cli_printf(err ? "ERR dyson connect: %s\r\n" : "OK dyson %s\r\n",
		   !err ? sp1_dyson_state() : err == -ENOENT ? "no key, see dyson ltk" :
		   err == -ENODEV ? "needs bt on with the sp1 controller image" : "no random numbers");
}

static void dyson_cmd(char *sub)
{
	if (strcmp(sub, "status") == 0) {
		bool ref = g_ops->get_dyson_anc && g_ops->get_dyson_eq && g_ops->get_dyson_fan &&
			   g_ops->get_dyson_anc() == 0 && g_ops->get_dyson_eq() == 0 &&
			   g_ops->get_dyson_fan() == 0;
		const bool eq_lock = g_ops->get_dyson_eq_lock && g_ops->get_dyson_eq_lock();
		uint8_t secret[SP1_DYSON_SECRET_LEN];
		const bool ltk = sp1_nvs_load_dyson_ltk(secret) == 0, account = sp1_nvs_load_dyson_account(secret) == 0;

		dyson_wipe(secret, sizeof(secret));
		cli_printf("DYSON anc=%u eq=%u fan=%u visor=%u eq_lock=%u eq_locked=%u ref=%u ble=%s ltk=%u account=%u last=%s disc=0x%02x\r\n",
			   g_ops->get_dyson_anc ? g_ops->get_dyson_anc() : 0U,
			   g_ops->get_dyson_eq ? g_ops->get_dyson_eq() : 0U,
			   g_ops->get_dyson_fan ? g_ops->get_dyson_fan() : 0U,
			   g_ops->get_dyson_visor ? g_ops->get_dyson_visor() : 0U,
			   eq_lock, eq_lock && g_ops->get_bypass && !g_ops->get_bypass(),
			   ref, sp1_dyson_state(), ltk, account, sp1_dyson_result(), sp1_dyson_disc());
	} else if (strncmp(sub, "ltk ", 4) == 0) {
		dyson_secret(sub + 4, "ltk", sp1_nvs_load_dyson_ltk, sp1_nvs_save_dyson_ltk, sp1_nvs_clear_dyson_ltk);
	} else if (strncmp(sub, "account ", 8) == 0) {
		dyson_secret(sub + 8, "account", sp1_nvs_load_dyson_account, sp1_nvs_save_dyson_account, sp1_nvs_clear_dyson_account);
	} else if (strcmp(sub, "connect") == 0) {
		dyson_connect();
	} else if (strcmp(sub, "disconnect") == 0) {
		sp1_dyson_disconnect();
		cli_puts("OK dyson off\r\n");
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
	} else if (strncmp(sub, "eq-lock ", 8) == 0 && g_ops->set_dyson_eq_lock) {
		const bool on = strcmp(sub + 8, "on") == 0 || strcmp(sub + 8, "1") == 0;

		if (!on && strcmp(sub + 8, "off") != 0 && strcmp(sub + 8, "0") != 0) { cli_puts("ERR dyson eq-lock on|off\r\n"); return; }
		g_ops->set_dyson_eq_lock(on);
		sp1_ui_wake(k_uptime_get_32());
		cli_puts(on ? "DYSON EQ-LOCK ON\r\n" : "DYSON EQ-LOCK OFF\r\n");
	} else if (strncmp(sub, "fan ", 4) == 0 && g_ops->set_dyson_fan) {
		if (strcmp(sub + 4, "off") == 0) g_ops->set_dyson_fan(0U);
		else if (strcmp(sub + 4, "rest") == 0) g_ops->set_dyson_fan(1U);
		else if (strcmp(sub + 4, "light") == 0) g_ops->set_dyson_fan(2U);
		else if (strcmp(sub + 4, "mod") == 0) g_ops->set_dyson_fan(3U);
		else { cli_puts("ERR dyson fan off|rest|light|mod\r\n"); return; }
	} else if (strcmp(sub, "visor 0") == 0 && g_ops->set_dyson_visor) {
		g_ops->set_dyson_visor(false);
		sp1_ui_wake(k_uptime_get_32());
		cli_puts("DYSON VISOR 0\r\n");
	} else if (strcmp(sub, "visor 1") == 0 && g_ops->set_dyson_visor) {
		g_ops->set_dyson_visor(true);
		sp1_ui_wake(k_uptime_get_32());
		cli_puts("DYSON VISOR 1\r\n");
	} else {
		cli_puts("ERR dyson status|connect|disconnect|ltk <32 hex>|clear|status|account <32 hex>|clear|status|anc nc|trans|off|eq enh|bass|neut|eq-lock on|off|fan off|rest|light|mod|visor 0|1\r\n");
	}
}

static void loudness_cmd(const char *sub)
{
	char a[16], bq[16];

	if (strcmp(sub, "off") == 0) { sp1_audio_set_loudness_mode(SP1_LOUDNESS_OFF); cli_puts("LOUDNESS OFF\r\n"); }
	else if (strcmp(sub, "apple") == 0) { sp1_audio_set_loudness_mode(SP1_LOUDNESS_APPLE); cli_puts("LOUDNESS APPLE\r\n"); }
	else if (strcmp(sub, "full") == 0) { sp1_audio_set_loudness_mode(SP1_LOUDNESS_FULL); cli_puts("LOUDNESS FULL\r\n"); }
	else if ((strcmp(sub, "adaptive on") == 0 || strcmp(sub, "adaptive off") == 0) && g_ops && g_ops->set_loudness_adaptive) {
		const bool on = strcmp(sub, "adaptive on") == 0;
		g_ops->set_loudness_adaptive(on);
		sp1_ui_wake(k_uptime_get_32());
		cli_puts(on ? "LOUDNESS ADAPTIVE ON\r\n" : "LOUDNESS ADAPTIVE OFF\r\n");
		return;
	} else if (strncmp(sub, "ref ", 4) == 0) {
		float spl;
		if (!parse_db(sub + 4, &spl)) { cli_puts("ERR loudness ref <spl>\r\n"); return; }
		if (g_ops && g_ops->set_loudness_ref) g_ops->set_loudness_ref(spl);
		else sp1_audio_set_loudness_ref_spl(spl);
		cli_printf("LOUDNESS REF %sdB SPL\r\n", fixed(a, sp1_audio_get_loudness_ref_spl(), 1));
	} else if (strcmp(sub, "status") == 0) {
		cli_printf("LOUDNESS mode=%s ref=%sdB adaptive=%s gain=%sdB\r\n",
			   sp1_loudness_mode_name(sp1_audio_get_loudness_mode()),
			   fixed(a, sp1_audio_get_loudness_ref_spl(), 1),
			   sp1_audio_get_adaptive() ? "on" : "off",
			   fixed(bq, sp1_audio_program_gain_db(), 1));
	} else { cli_puts("ERR loudness off|apple|full|adaptive on|off|ref <spl>|status\r\n"); return; }
	if (strcmp(sub, "status") != 0) {
		sp1_ui_wake(k_uptime_get_32());
		if (g_ops) {
			if (g_ops->on_gain_changed) g_ops->on_gain_changed();
			else if (g_ops->get_vol_db && g_ops->set_vol_db) g_ops->set_vol_db(g_ops->get_vol_db());
		}
	}
}

static void atmos_cmd(char *sub)
{
	static const char *const pair_names[SP1_ATMOS_PAIR_COUNT] = {
		[SP1_ATMOS_PAIR_FRONT] = "front", [SP1_ATMOS_PAIR_SIDE] = "side",
		[SP1_ATMOS_PAIR_AUX] = "aux", [SP1_ATMOS_PAIR_FC] = "fc",
	};
	static const char *const dist_names[] = {
		[SP1_ATMOS_OFF] = "off", [SP1_ATMOS_NEAR] = "near", [SP1_ATMOS_MID] = "mid", [SP1_ATMOS_FAR] = "far",
	};

	if (sp1_audio_channels() > 2U && strncmp(sub, "layout ", 7) == 0) {
		static const char *const layouts[] = {
			[SP1_LAYOUT_5_1] = "51", [SP1_LAYOUT_7_1] = "71", [SP1_LAYOUT_5_1_2] = "512",
		};
		const int want = find_word(sub + 7, layouts, ARRAY_SIZE(layouts));
		const sp1_atmos_layout_t now = sp1_audio_get_atmos_layout();

		// the usb mode decides, a config that names another layout still applies as a whole
		if (want < 0) cli_puts("ERR atmos layout 51|71|512\r\n");
		else cli_printf("BED LAYOUT %s%s\r\n", sp1_atmos_layout_name(now),
				want == (int)now ? "" : " set by usb mode");
		return;
	}
	if (strcmp(sub, "off") == 0) { g_ops->set_atmos_mode(SP1_ATMOS_OFF); sp1_ui_wake(k_uptime_get_32()); cli_puts("BED DOWNMIX\r\n"); }
	else if (strcmp(sub, "near") == 0) { g_ops->set_atmos_mode(SP1_ATMOS_NEAR); sp1_ui_wake(k_uptime_get_32()); cli_puts("BED NEAR\r\n"); }
	else if (strcmp(sub, "mid") == 0) { g_ops->set_atmos_mode(SP1_ATMOS_MID); sp1_ui_wake(k_uptime_get_32()); cli_puts("BED MID\r\n"); }
	else if (strcmp(sub, "far") == 0) { g_ops->set_atmos_mode(SP1_ATMOS_FAR); sp1_ui_wake(k_uptime_get_32()); cli_puts("BED FAR\r\n"); }
	else if (strcmp(sub, "layout 51") == 0) { sp1_audio_set_atmos_layout(SP1_LAYOUT_5_1); sp1_ui_wake(k_uptime_get_32()); cli_puts("BED TEST LAYOUT 5.1\r\n"); }
	else if (strcmp(sub, "layout 71") == 0) { sp1_audio_set_atmos_layout(SP1_LAYOUT_7_1); sp1_ui_wake(k_uptime_get_32()); cli_puts("BED TEST LAYOUT 7.1\r\n"); }
	else if (strcmp(sub, "layout 512") == 0) { sp1_audio_set_atmos_layout(SP1_LAYOUT_5_1_2); sp1_ui_wake(k_uptime_get_32()); cli_puts("BED TEST LAYOUT 5.1.2\r\n"); }
	else if (strcmp(sub, "target dolby") == 0) {
		g_ops->set_atmos_target(SP1_ATMOS_TARGET_DOLBY);
		sp1_ui_wake(k_uptime_get_32());
		cli_puts("BED TARGET dolby\r\n");
	} else if (strcmp(sub, "target apple") == 0) {
		g_ops->set_atmos_target(SP1_ATMOS_TARGET_APPLE);
		sp1_ui_wake(k_uptime_get_32());
		cli_puts("BED TARGET apple\r\n");
	} else if (strncmp(sub, "dist ", 5) == 0) {
		char *pair_s = sub + 5;
		char *dist_s = strchr(pair_s, ' ');
		if (!dist_s) {
			cli_puts("ERR atmos dist front|side|aux|fc off|near|mid|far\r\n"); return;
		}
		*dist_s++ = '\0';
		while (*dist_s == ' ') ++dist_s;
		const int pid = find_word(pair_s, pair_names, ARRAY_SIZE(pair_names));
		const int did = find_word(dist_s, dist_names, ARRAY_SIZE(dist_names));

		if (pid < 0 || did < 0) {
			cli_puts("ERR atmos dist front|side|aux|fc off|near|mid|far\r\n"); return;
		}
		g_ops->set_custom_dist((uint8_t)pid, (uint8_t)did);
		sp1_ui_wake(k_uptime_get_32());
		cli_printf("BED DIST %s=%s\r\n", pair_s, dist_s);
	} else if (strncmp(sub, "slot ", 5) == 0) {
		int slot;

		if (!parse_uint_strict(sub + 5, 1, (int)SP1_SURROUND_SLOTS, &slot)) {
			cli_puts("ERR atmos slot 1|2|3|4\r\n"); return;
		}
		g_ops->set_surround((uint8_t)slot);
		sp1_ui_wake(k_uptime_get_32());
		cli_printf("BED SLOT %d %s\r\n", slot, usb_modes[sp1_surround_usb((uint8_t)slot)]);
	} else if (strcmp(sub, "selftest") == 0) {
		uint32_t cyc = sp1_audio_atmos_selftest_cycles();
		if (!cyc) { cli_puts("ERR needs idle stereo build and cycle counter\r\n"); return; }
		cli_printf("BED SELFTEST input=synthetic-s16 mode=%s target=%s layout=%s cycles=%u\r\n",
			   sp1_atmos_mode_name(sp1_audio_get_atmos_mode()),
			   sp1_atmos_target_name(sp1_audio_get_atmos_target()),
			   sp1_atmos_layout_name(sp1_audio_get_atmos_layout()), cyc);
	} else if (strcmp(sub, "status") == 0) {
		stream_status();
	} else cli_puts("ERR atmos off|near|mid|far|target dolby|apple|slot <1..4>|dist <pair> <dist>|layout 51|71|512|selftest|status\r\n");
}

static void spatial_cmd(const char *sub)
{
	if (strcmp(sub, "off") == 0) { g_ops->set_spatial(SP1_SPATIAL_OFF); sp1_ui_wake(k_uptime_get_32()); cli_puts("SPATIAL OFF\r\n"); }
	else if (strcmp(sub, "crossfeed") == 0) { g_ops->set_spatial(SP1_SPATIAL_CROSSFEED); sp1_ui_wake(k_uptime_get_32()); cli_puts("SPATIAL CROSSFEED\r\n"); }
	else if (strcmp(sub, "apple") == 0) { g_ops->set_spatial(SP1_SPATIAL_APPLE); sp1_ui_wake(k_uptime_get_32()); cli_puts("SPATIAL APPLE\r\n"); }
	else if (strcmp(sub, "dolby") == 0) { g_ops->set_spatial(SP1_SPATIAL_DOLBY); sp1_ui_wake(k_uptime_get_32()); cli_puts("SPATIAL DOLBY\r\n"); }
	else if (strcmp(sub, "status") == 0) {
		cli_printf("SPATIAL mode=%s\r\n",
			   sp1_spatial_mode_name(sp1_audio_get_spatial_mode()));
	} else { cli_puts("ERR spatial off|crossfeed|apple|dolby|status\r\n"); }
}

static void handle_cmd(char *cmd)
{
	char a[16], bq[16];

	if (strcmp(cmd, "status") == 0) {
		const cybt_ctx_t *bt = sp1_cybt_ctx();
		sp1_perf_t pf;
		sp1_audio_get_perf(&pf);
		uint32_t pct_x10 = (pf.total.ema * 1000U) / SP1_BLOCK_BUDGET_CYC;
		const uint8_t in = g_ops && g_ops->get_input ? g_ops->get_input() : 0U;
		sp1_btinfo_t info;

		sp1_btdecode_info(&info);
		cli_printf("sp1-dac fw=1.0 resetreas=0x%08x cs42=%u tas=%u usb_stream=%u pkts=%u "
			   "fill=%u urun=%u orun=%u slot=%u bypass=%u out=%u route=%u spatial=%s "
			   "loudness=%s vol=%sdB bt=%s cpu=%u.%u%% input=%s:%s codec=%s rate=%u buffer=%u ppm=%d losses=%u crc=%u irst=%u hcd=%s\r\n",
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
			   (g_ops && g_ops->get_route) ? g_ops->get_route() : 0U,
			   sp1_spatial_mode_name(stereo_input() ? sp1_audio_get_spatial_mode() : SP1_SPATIAL_OFF),
			   sp1_loudness_mode_name(sp1_audio_get_loudness_mode()),
			   fixed(a, g_ops ? g_ops->get_vol_db() : 0.0f, 2),
			   cybt_state_name(bt->state),
			   pct_x10 / 10U, pct_x10 % 10U,
			   input_modes[(in & 0x7FU) % SP1_IN_COUNT], in & 0x80U ? "bt" : "usb", codec_names[info.codec % 3U], info.hz,
			   info.buffer_ms, info.ppm, info.losses, info.crc, sp1_audio_i2s_restarts(), image_names[sp1_cybt_image()]);
	} else if (strcmp(cmd, "perf") == 0) {
		static char pbuf[640];
		sp1_perf_t pf;
		sp1_audio_get_perf(&pf);
		int off = snprintf(pbuf, sizeof(pbuf),
				   "PERF blocks=%u budget=%ucyc@64MHz ihit=%u imiss=%u sof_cc=%u i2s_cc=%u irst=%u\r\n",
				   pf.blocks, SP1_BLOCK_BUDGET_CYC,
				   (unsigned)NRF_NVMC->IHIT, (unsigned)NRF_NVMC->IMISS,
				   (unsigned)NRF_TIMER2->CC[2], (unsigned)NRF_TIMER2->CC[3],
				   sp1_audio_i2s_restarts());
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
		k_spinlock_key_t key = k_spin_lock(&g_tx_lock);
		const uint32_t tx_dropped = g_tx_dropped;

		k_spin_unlock(&g_tx_lock, key);
		cli_printf("STACKS main_unused=%u audio_unused=%u bt_unused=%u tx_drop=%u\r\n",
			   (unsigned)main_unused, (unsigned)sp1_audio_stack_unused(),
			   (unsigned)sp1_cybt_stack_unused(), tx_dropped);
	} else if (strcmp(cmd, "selftest") == 0) {
		cli_printf("SELFTEST cs42=%s tas=%s osc=0x%02x step=%u hp=%u det1=0x%02x i2s_rst=%u icode=%u vbus=%u chg=%u pgood=%u fn=%u iset=%d\r\n",
			   sp1_cs42l42_is_online() ? "OK" : "OFFLINE",
			   sp1_tas2505_is_online() ? "OK" : "OFFLINE",
			   sp1_cs42l42_osc_stat(), sp1_cs42l42_init_step(),
			   sp1_cs42l42_plug_inserted(), sp1_cs42l42_det_status(),
			   sp1_audio_i2s_restarts(),
			   sp1_audio_icode_ok(),
			   sp1_board_usb_vbus(), sp1_board_charging(),
			   sp1_board_pgood(), sp1_board_fn_pressed(),
			   sp1_board_chg_iset_raw());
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
		cli_printf("ADC L1=%d L2=%d F1=%d F2=%d F3=%d F4=%d VBATT=%d P0.27=%u P1.00=%d\r\n",
			   adc[0], adc[1], adc[2], adc[3], adc[4], adc[5], adc[6],
			   sp1_board_fn_pressed(), sp1_board_chg_iset_raw());
	} else if (strcmp(cmd, "peq") == 0) {
		const wp_proto_state_t *wp = sp1_walkplay_hid_state();
		cli_printf("PEQ slot=%u wire_id=%u bypass=%u preamp=%sdB\r\n",
			   wp->active_slot_idx, wp->active_slot_id,
			   wp->live.global_bypass, fixed(a, wp->live.preamp_db, 1));
		for (uint32_t i = 0; i < SP1_PEQ_MAX_BANDS; i++) {
			const sp1_peq_band_cfg_t *b = &wp->live.bands[i];
			cli_printf("  B%u en=%u t=%u f=%ld Q=%s g=%s\r\n",
				   i, b->enabled, (unsigned)b->type, lroundf(b->freq_hz),
				   fixed(a, b->q, 3), fixed(bq, b->gain_db, 2));
		}
	} else if (strncmp(cmd, "vol ", 4) == 0 && g_ops) {
		float db;
		if (!parse_db(cmd + 4, &db)) {
			cli_puts("ERR vol <dB>\r\n");
			return;
		}
		g_ops->set_vol_db(db);
		sp1_ui_notify_volume(k_uptime_get_32());
		cli_printf("VOL %sdB\r\n", fixed(a, db, 2));
	} else if (strcmp(cmd, "bypass on") == 0 && g_ops) {
		g_ops->set_bypass(true);
		sp1_ui_wake(k_uptime_get_32());
		cli_puts("BYPASS ON\r\n");
	} else if (strcmp(cmd, "bypass off") == 0 && g_ops) {
		g_ops->set_bypass(false);
		sp1_ui_wake(k_uptime_get_32());
		cli_puts("BYPASS OFF\r\n");
	} else if (strncmp(cmd, "slot ", 5) == 0 && g_ops) {
		int s = 0;
		if (parse_uint_strict(cmd + 5, 0, 3, &s)) {
			g_ops->select_slot((uint8_t)s);
			sp1_ui_wake(k_uptime_get_32());
			cli_printf("SLOT %d\r\n", s);
		} else {
			cli_puts("ERR slot must be 0..3\r\n");
		}
	} else if (strncmp(cmd, "out ", 4) == 0 && g_ops) {
		if (strcmp(cmd + 4, "auto") == 0) { g_ops->set_output(0); sp1_ui_wake(k_uptime_get_32()); cli_puts("OUT AUTO\r\n"); }
		else if (strcmp(cmd + 4, "hp") == 0) { g_ops->set_output(1); sp1_ui_wake(k_uptime_get_32()); cli_puts("OUT HP\r\n"); }
		else if (strcmp(cmd + 4, "spk") == 0) { g_ops->set_output(2); sp1_ui_wake(k_uptime_get_32()); cli_puts("OUT SPK\r\n"); }
		else if (strcmp(cmd + 4, "bt") == 0) { g_ops->set_output(3); sp1_ui_wake(k_uptime_get_32()); cli_puts("OUT BT-TX\r\n"); }
		else cli_puts("ERR out auto|hp|spk|bt\r\n");
	} else if (strncmp(cmd, "route ", 6) == 0 && g_ops && g_ops->set_route_pref) {
		char *arg = cmd + 6;
		const char *name = next_word(&arg);
		const char *slot_s = next_word(&arg);
		const char *byp_s = next_word(&arg);
		uint8_t r = strcmp(name, "hp") == 0 ? 1U : strcmp(name, "spk") == 0 ? 2U :
			    strcmp(name, "bt") == 0 ? 3U : 0U;
		int slot = 0;
		float spl = 80.0f;
		const bool byp_on = strcmp(byp_s, "on") == 0;
		const bool byp_ok = byp_on || strcmp(byp_s, "off") == 0;

		if (!r || !parse_uint_strict(slot_s, 0, 3, &slot) || !byp_ok ||
		    !parse_db(arg, &spl) || spl < 65.0f || spl > 120.0f) {
			cli_puts("ERR route hp|spk|bt <0..3> on|off <65..120>\r\n");
		} else {
			g_ops->set_route_pref(r, (uint8_t)slot, byp_on, spl);
			sp1_ui_wake(k_uptime_get_32());
			cli_printf("ROUTE %s slot=%d bypass=%s ref=%s\r\n",
				   name, slot, byp_on ? "on" : "off", fixed(a, spl, 1));
		}
	} else if (strncmp(cmd, "bt ", 3) == 0) {
		bt_cmd(cmd + 3);
	} else if (strncmp(cmd, "dyson ", 6) == 0 && g_ops) {
		dyson_cmd(cmd + 6);
	} else if (strncmp(cmd, "loudness ", 9) == 0) {
		loudness_cmd(cmd + 9);
	} else if (strncmp(cmd, "atmos ", 6) == 0) {
		atmos_cmd(cmd + 6);
	} else if (strncmp(cmd, "spatial ", 8) == 0) {
		spatial_cmd(cmd + 8);
	} else if (strcmp(cmd, "usb mode") == 0 && g_ops && g_ops->get_usb_mode) {
		uint8_t m = g_ops->get_usb_mode();

		cli_printf("USB MODE %s\r\n", usb_modes[m < ARRAY_SIZE(usb_modes) ? m : 0U]);
	} else if (strncmp(cmd, "usb mode ", 9) == 0 && g_ops && g_ops->get_usb_mode && g_ops->set_usb_mode) {
		const char *arg = cmd + 9;
		const int target = find_word(arg, usb_modes, ARRAY_SIZE(usb_modes));

		if (target < 0) {
			cli_puts("ERR usb mode 2.0|5.1|5.1.2|7.1\r\n");
		} else {
			int err = g_ops->set_usb_mode((uint8_t)target);

			if (err) cli_printf("ERR usb mode %d\r\n", err);
			else {
				sp1_ui_wake(k_uptime_get_32());
				cli_printf("USB MODE %s\r\n", usb_modes[target]);
			}
		}
	} else if (strncmp(cmd, "visualizer ", 11) == 0 && g_ops) {
		const char *arg = cmd + 11;
		const bool on = strcmp(arg, "on") == 0;

		if (on || strcmp(arg, "off") == 0) {
			g_ops->set_visualizer(on);
			sp1_ui_wake(k_uptime_get_32());
		} else if (strcmp(arg, "status") != 0) { cli_puts("ERR visualizer on|off|status\r\n"); return; }
		cli_printf("VISUALIZER %s\r\n", g_ops->get_visualizer() ? "on" : "off");
	} else if (strncmp(cmd, "saver", 5) == 0 && (!cmd[5] || cmd[5] == ' ') && g_ops) {
		const char *arg = cmd + 5;
		const bool on = strcmp(arg, " on") == 0;

		if (on || strcmp(arg, " off") == 0) g_ops->set_saver(on);
		else if (*arg) { cli_puts("ERR saver on|off\r\n"); return; }
		cli_printf("SAVER %s\r\n", g_ops->get_saver() ? "on" : "off");
	} else if (strcmp(cmd, "dfu") == 0) {
		cli_puts("Entering DFU bootloader...\r\n");
		k_msleep(20);
		if (g_ops && g_ops->on_dfu) g_ops->on_dfu();
		else sp1_safety_enter_dfu();
	} else if (cmd[0] != '\0') {
		cli_puts("cmds: status perf [reset] stacks selftest pincheck peq vol <dB> bypass on|off slot <0..3> out auto|hp|spk|bt route hp|spk|bt <0..3> on|off <spl> usb mode [2.0|5.1|5.1.2|7.1] bt <cmd> dyson <cmd> spatial <mode> loudness <mode> atmos <cmd> visualizer on|off|status saver [on|off] dfu\r\n");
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
		const bool resume = g_rx_full && n != 0U;

		if (resume) g_rx_full = false;
		k_spin_unlock(&g_rx_lock, key);
		if (resume) uart_irq_rx_enable(g_uart);
		if (n == 0U) break;
		++g_cli_act_seq;
		for (uint32_t i = 0U; i < n; i++) {
			sp1_line_event_t event = sp1_line_feed(&g_line, (char)buf[i]);

			if (event == SP1_LINE_READY) handle_cmd(g_line.text);
			else if (event == SP1_LINE_BAD) cli_puts("ERR line too long\r\n");
		}
	}
}

// a host that left mid-line must not have its rest run into the first command of the next one
void sp1_cdc_cli_reset(void)
{
	if (!g_uart) return;
	k_spinlock_key_t key = k_spin_lock(&g_rx_lock);
	const bool resume = g_rx_full;

	g_rx_full = false;
	ring_buf_reset(&g_rx_rb);
	k_spin_unlock(&g_rx_lock, key);
	key = k_spin_lock(&g_tx_lock);
	ring_buf_reset(&g_tx_rb);
	k_spin_unlock(&g_tx_lock, key);
	g_line.pos = 0U;
	g_line.last_cr = g_line.discard = false;
	if (resume) uart_irq_rx_enable(g_uart);
}

uint32_t sp1_cli_activity(void) { return g_cli_act_seq; }
