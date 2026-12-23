// cy_nrst p0.10 held low when unused
#include "cybt.h"
#include "avrcp.h"
#include "ui.h"

#include <errno.h>
#include <string.h>
#include <hal/nrf_gpio.h>
#include <zephyr/device.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/ring_buffer.h>

#define CYBT_CTS_PIN           NRF_GPIO_PIN_MAP(1, 3)
#define CYBT_CTS_TIMEOUT_MS    25U
#define CYBT_CMD_TIMEOUT_MS    100U
#define CYBT_RX_LOW_WATER      32U
#define CYBT_CONNECT_TIMEOUT_MS 15000U
#define CYBT_START_PREROLL_MS  200U

RING_BUF_DECLARE(g_cybt_rx_rb, 2048);
static struct k_spinlock g_cybt_rx_lock;
static uint32_t g_rx_bytes;
static uint16_t g_last_opcode;
static bool g_rx_throttled;

static K_SEM_DEFINE(g_tx_done, 0, 1);
static uint8_t g_tx_byte;
static int g_tx_status;
static const struct device *g_uart0;
static cybt_ctx_t g_cybt;
static struct cybt_caps g_caps;
static struct cybt_ct_session g_ct;
static bool g_ct_requested;

static bool g_tg_connected;
static uint16_t g_tg_handle;
static bool g_vol_cmd_pending;
static uint32_t g_vol_sent_ms;
static bool g_abs_vol_acked;
static bool g_vol_sync_dirty;
static void (*g_on_tg_media)(uint16_t opcode);
static void (*g_on_tg_vol_pct)(uint8_t pct);

static bool g_auto_stream;
static bool g_start_armed;
static uint32_t g_start_due_ms;
static bool g_bond_pushed;
static bool g_pending_scan;
static bool g_pending_connect;
static bool g_auto_pair;
static uint8_t g_pending_bda[6];
static uint32_t g_connect_start_ms;

static int send_avrcp_handle_cmd(uint16_t opcode);
static int send_inquiry_now(void);
static int send_connect_now(const uint8_t bda[6]);

static void reset_avrcp(void)
{
	if (g_abs_vol_acked) {
		g_vol_sync_dirty = true;
	}
	g_ct = (struct cybt_ct_session){0};
	g_ct_requested = false;
	g_tg_connected = false;
	g_tg_handle = 0U;
	g_vol_cmd_pending = false;
	g_abs_vol_acked = false;
}

static int first_sink_index(const cybt_ctx_t *ctx)
{
	for (uint8_t i = 0U; i < ctx->scan_count; i++) {
		if (cybt_device_is_audio_sink(&ctx->scan_results[i])) {
			return (int)i;
		}
	}
	return -1;
}

static bool audio_connected(void)
{
	return cybt_audio_up(g_cybt.state);
}

static void cybt_uart_isr(const struct device *dev, void *user_data)
{
	ARG_UNUSED(user_data);

	while (uart_irq_update(dev), uart_irq_is_pending(dev)) {
		if (uart_irq_tx_ready(dev)) {
			if (g_tx_status == -EAGAIN) {
				g_tx_status = uart_fifo_fill(dev, &g_tx_byte, 1) == 1 ? 0 : -EIO;
				if (!g_tx_status) continue;
			}
			uart_irq_tx_disable(dev);
			k_sem_give(&g_tx_done);
		}
		if (uart_irq_rx_ready(dev)) {
			k_spinlock_key_t key = k_spin_lock(&g_cybt_rx_lock);
			uint32_t space = ring_buf_space_get(&g_cybt_rx_rb);

			if (space < CYBT_RX_LOW_WATER) {
				g_rx_throttled = true;
				uart_irq_rx_disable(dev);
				k_spin_unlock(&g_cybt_rx_lock, key);
				break;
			}
			k_spin_unlock(&g_cybt_rx_lock, key);

			uint8_t buf[32];
			int want = (space < sizeof(buf)) ? (int)space : (int)sizeof(buf);
			int n = uart_fifo_read(dev, buf, want);

			if (n > 0) {
				key = k_spin_lock(&g_cybt_rx_lock);
				(void)ring_buf_put(&g_cybt_rx_rb, buf, (uint32_t)n);
				g_rx_bytes += (uint32_t)n;
				if (ring_buf_space_get(&g_cybt_rx_rb) < CYBT_RX_LOW_WATER) {
					g_rx_throttled = true;
					uart_irq_rx_disable(dev);
				}
				k_spin_unlock(&g_cybt_rx_lock, key);
			}
		}
	}
}

static int uart_send_bytes(const uint8_t *buf, size_t len)
{
	if (!g_uart0 || !buf || g_cybt.state == CYBT_STATE_OFF) {
		return -ENODEV;
	}
	int64_t deadline = k_uptime_get() + CYBT_CMD_TIMEOUT_MS;
	for (size_t i = 0U; i < len; ++i) {
		int64_t end = k_uptime_get() + CYBT_CTS_TIMEOUT_MS;
		if (end > deadline) end = deadline;
		while (nrf_gpio_pin_read(CYBT_CTS_PIN)) {
			if (k_uptime_get() >= end) return -ETIMEDOUT;
			k_busy_wait(20);
		}
		int64_t left = end - k_uptime_get();
		if (left <= 0) return -ETIMEDOUT;
		// CTS can rise again after the pin check
		k_sem_reset(&g_tx_done);
		unsigned key = irq_lock();
		g_tx_byte = buf[i];
		g_tx_status = -EAGAIN;
		uart_irq_tx_enable(g_uart0);
		irq_unlock(key);
		if (k_sem_take(&g_tx_done, K_MSEC(left))) {
			unsigned key = irq_lock();
			g_tx_status = -ETIMEDOUT;
			uart_irq_tx_disable(g_uart0);
			irq_unlock(key);
			return -ETIMEDOUT;
		}
		if (g_tx_status) return g_tx_status;
	}
	return 0;
}

// dual-role builds keep the target role up; never send 0x1101 on tg builds
static void request_controller(bool explicit_request)
{
	if (!audio_connected() || g_ct.connected || g_ct_requested ||
	    cybt_caps_has_group(&g_caps, CYBT_GROUP_AVRC_TARGET) || !explicit_request) {
		return;
	}
	uint8_t tx[CYBT_HDR_LEN + 6], addr[6];
	for (size_t i = 0; i < 6; ++i) addr[i] = g_cybt.peer_bda[5 - i];
	int n = cybt_avrc_ct_connect(&g_caps, addr, tx, sizeof(tx));
	if (n > 0) {
		g_ct_requested = true;
		(void)uart_send_bytes(tx, (size_t)n);
	}
}

static void volume_reply(bool acked)
{
	if (g_vol_cmd_pending || acked != g_abs_vol_acked) g_vol_sync_dirty = true;
	g_vol_cmd_pending = false;
	g_abs_vol_acked = acked;
}

static void on_rx_frame(void *ctx, const cybt_frame_t *frame)
{
	cybt_ctx_t *c = (cybt_ctx_t *)ctx;

	if (frame->truncated || c->state == CYBT_STATE_OFF) return;
	g_last_opcode = frame->opcode;
	if (frame->opcode == CYBT_EVT_MISC_VERSION) {
		(void)cybt_caps_parse_version(&g_caps, frame->payload, frame->stored);
		if (audio_connected()) g_vol_sync_dirty = true;
		if (!cybt_caps_has_group(&g_caps, CYBT_GROUP_AVRC_CONTROLLER)) {
			g_ct = (struct cybt_ct_session){0};
			g_ct_requested = false;
		} else if (g_ct.connected) {
			(void)send_avrcp_handle_cmd(CYBT_CMD_AVRC_CT_GET_PLAY_STATUS);
		}
		return;
	}

	if ((frame->opcode >> 8) == CYBT_GROUP_AVRC_TARGET) {
		struct cybt_avrc_evt evt;

		if (cybt_avrc_decode_event(frame->opcode, frame->payload, frame->stored, &evt) != CYBT_OK) {
			return;
		}
		switch (evt.kind) {
		case CYBT_AVRC_EVT_TG_CONNECTED:
			g_tg_connected = true;
			g_tg_handle = evt.handle;
			if (audio_connected()) g_vol_sync_dirty = true;
			break;
		case CYBT_AVRC_EVT_TG_DISCONNECTED:
			g_tg_connected = false;
			g_tg_handle = 0U;
			volume_reply(false);
			break;
		case CYBT_AVRC_EVT_TG_VOLUME_LEVEL: {
			uint8_t pct = (evt.volume > 100U) ? 100U : evt.volume;

			volume_reply(true);
			if (g_on_tg_vol_pct) g_on_tg_vol_pct(pct);
			break;
		}
		case CYBT_AVRC_EVT_TG_PLAY:
		case CYBT_AVRC_EVT_TG_STOP:
		case CYBT_AVRC_EVT_TG_PAUSE:
		case CYBT_AVRC_EVT_TG_NEXT_TRACK:
		case CYBT_AVRC_EVT_TG_PREVIOUS_TRACK:
			if (g_on_tg_media) g_on_tg_media(evt.opcode);
			break;
		case CYBT_AVRC_EVT_TG_STATUS:
			if (g_vol_cmd_pending && evt.status != CYBT_STATUS_IN_PROGRESS)
				volume_reply(evt.status == CYBT_STATUS_SUCCESS && g_tg_connected);
			break;
		default:
			break;
		}
		return;
	}

	if ((frame->opcode >> 8) == CYBT_GROUP_AVRC_CONTROLLER) {
		struct cybt_avrc_evt evt;
		if (cybt_avrc_decode_event(frame->opcode, frame->payload, frame->stored, &evt) != CYBT_OK)
			return;
		if (evt.kind == CYBT_AVRC_EVT_CT_CONNECTED || evt.kind == CYBT_AVRC_EVT_CT_DISCONNECTED ||
		    (evt.kind == CYBT_AVRC_EVT_CT_STATUS && evt.status > CYBT_STATUS_IN_PROGRESS))
			g_ct_requested = false;
		if ((audio_connected() || c->state == CYBT_STATE_CONNECTING) &&
		    cybt_ct_apply(&g_ct, c->peer_bda, &evt) && audio_connected()) {
			g_vol_sync_dirty = true;
			(void)send_avrcp_handle_cmd(CYBT_CMD_AVRC_CT_GET_PLAY_STATUS);
		}
		if (evt.kind == CYBT_AVRC_EVT_CT_DISCONNECTED && !g_ct.connected && !g_tg_connected) {
			volume_reply(false);
		}
		if (evt.kind == CYBT_AVRC_EVT_CT_STATUS && g_vol_cmd_pending) {
			if (evt.status != CYBT_STATUS_IN_PROGRESS)
				volume_reply(evt.status == CYBT_STATUS_SUCCESS && (g_ct.connected || g_tg_connected));
		}
		return;
	}

	cybt_state_t prev_state = c->state;

	cybt_core_handle_frame(c, frame);

	if (c->state == CYBT_STATE_IDLE) {
		if (prev_state == CYBT_STATE_CONNECTED || prev_state == CYBT_STATE_STREAMING) {
			g_start_armed = false;
			reset_avrcp();
			g_vol_sync_dirty = true;
		}
		if (g_auto_pair && frame->opcode == CYBT_EVT_INQUIRY_COMPLETE) {
			int idx = first_sink_index(c);

			g_auto_pair = false;
			if (idx >= 0) {
				(void)send_connect_now(c->scan_results[idx].bda);
			}
		}
	}
	if (g_auto_pair && frame->opcode == CYBT_EVT_INQUIRY_RESULT) {
		int idx = first_sink_index(c);

		if (idx >= 0) {
			g_auto_pair = false;
			(void)send_connect_now(c->scan_results[idx].bda);
		}
	}
	if (frame->opcode == CYBT_EVT_AUDIO_CONNECTED && c->state == CYBT_STATE_CONNECTED &&
	    prev_state != CYBT_STATE_CONNECTED) {
		g_vol_sync_dirty = true;
		if (g_auto_stream) {
			g_start_armed = true;
			g_start_due_ms = k_uptime_get_32() + CYBT_START_PREROLL_MS;
		}
		if (g_ct.connected) (void)send_avrcp_handle_cmd(CYBT_CMD_AVRC_CT_GET_PLAY_STATUS);
	}

	// on radio ready, probe caps (0xff02), push stored bond, then flush deferred requests
	if (frame->opcode == CYBT_EVT_DEVICE_STARTED) {
		cybt_caps_reset(&g_caps);
		g_start_armed = false;
		reset_avrcp();
		uint8_t tx[CYBT_HDR_LEN + 2U + CYBT_MAX_BOND_LEN];
		int vn = cybt_avrc_encode_frame(CYBT_CMD_MISC_GET_VERSION, NULL, 0U, tx, sizeof(tx));

		if (vn > 0) {
			(void)uart_send_bytes(tx, (size_t)vn);
		}
		if (c->bond.valid) {
			size_t n = cybt_encode_push_bond(&c->bond, tx, sizeof(tx));

			if (n > 0U) {
				(void)uart_send_bytes(tx, n);
			}
		}
		g_bond_pushed = true;
		if (g_pending_connect) {
			g_pending_connect = false;
			(void)send_connect_now(g_pending_bda);
		} else if (g_pending_scan) {
			g_pending_scan = false;
			(void)send_inquiry_now();
		}
	}
}

int sp1_cybt_init(void)
{
	cybt_core_init(&g_cybt);
	cybt_caps_reset(&g_caps);
	reset_avrcp();
	g_auto_stream = false;
	g_start_armed = false;
	g_vol_sync_dirty = false;
	g_bond_pushed = false;
	g_pending_scan = false;
	g_pending_connect = false;
	g_auto_pair = false;
	g_rx_throttled = false;
	g_rx_bytes = 0U;
	g_last_opcode = 0U;
	sp1_board_bt_reset(true);
	g_uart0 = DEVICE_DT_GET_OR_NULL(DT_NODELABEL(uart0));
	if (g_uart0 && device_is_ready(g_uart0)) {
		(void)uart_irq_callback_set(g_uart0, cybt_uart_isr);
		return 0;
	}
	return -ENODEV;
}

void sp1_cybt_set_enabled(bool enable)
{
	if (!enable) {
		if (audio_connected()) g_vol_sync_dirty = true;
		if (g_uart0 && device_is_ready(g_uart0)) {
			uart_irq_rx_disable(g_uart0);
		}
		sp1_board_bt_reset(true);
		cybt_core_power_off(&g_cybt);
		cybt_caps_reset(&g_caps);
		reset_avrcp();
		g_start_armed = false;
		g_bond_pushed = false;
		g_pending_scan = false;
		g_pending_connect = false;
		g_auto_pair = false;
		g_rx_throttled = false;
		return;
	}
	if (g_cybt.state == CYBT_STATE_OFF) {
		k_spinlock_key_t key = k_spin_lock(&g_cybt_rx_lock);

		ring_buf_reset(&g_cybt_rx_rb);
		g_rx_bytes = 0U;
		g_last_opcode = 0U;
		g_rx_throttled = false;
		k_spin_unlock(&g_cybt_rx_lock, key);
		g_bond_pushed = false;
		if (g_uart0 && device_is_ready(g_uart0)) {
			uart_irq_rx_enable(g_uart0);
		}
		cybt_core_power_on(&g_cybt);
		sp1_board_bt_reset(false);
	}
}

void sp1_cybt_poll(void)
{
	if (!g_uart0 || g_cybt.state == CYBT_STATE_OFF) {
		return;
	}
	if (g_cybt.state == CYBT_STATE_CONNECTING &&
	    (k_uptime_get_32() - g_connect_start_ms) >= CYBT_CONNECT_TIMEOUT_MS) {
		g_cybt.streaming_req = false;
		g_cybt.state = CYBT_STATE_IDLE;
	}
	for (;;) {
		uint8_t rx_buf[32];
		k_spinlock_key_t key = k_spin_lock(&g_cybt_rx_lock);
		uint32_t n = ring_buf_get(&g_cybt_rx_rb, rx_buf, sizeof(rx_buf));

		if (n == 0U) {
			if (g_rx_throttled && ring_buf_space_get(&g_cybt_rx_rb) >= CYBT_RX_LOW_WATER) {
				g_rx_throttled = false;
				uart_irq_rx_enable(g_uart0);
			}
			k_spin_unlock(&g_cybt_rx_lock, key);
			break;
		}
		k_spin_unlock(&g_cybt_rx_lock, key);
		cybt_parser_feed(&g_cybt.parser, rx_buf, n, on_rx_frame, &g_cybt);
	}
	if (g_vol_cmd_pending && k_uptime_get_32() - g_vol_sent_ms >= 1000U) {
		volume_reply(false);
	}
	if (g_start_armed) {
		if (g_cybt.state != CYBT_STATE_CONNECTED || g_cybt.streaming_req || !g_auto_stream) {
			g_start_armed = false;
		} else if ((int32_t)(k_uptime_get_32() - g_start_due_ms) >= 0) {
			g_start_armed = false;
			(void)sp1_cybt_start_stream();
		}
	}
}

static int send_inquiry_now(void)
{
	uint8_t tx[16];
	size_t n = cybt_encode_inquiry(true, tx, sizeof(tx));

	if (n == 0U) {
		return -EINVAL;
	}
	g_cybt.scan_count = 0U;
	g_cybt.state = CYBT_STATE_SCANNING;
	return uart_send_bytes(tx, n);
}

static int send_connect_now(const uint8_t bda[6])
{
	if (g_cybt.state == CYBT_STATE_SCANNING) {
		uint8_t stop_tx[8];
		size_t sn = cybt_encode_inquiry(false, stop_tx, sizeof(stop_tx));

		if (sn > 0U) {
			(void)uart_send_bytes(stop_tx, sn);
		}
	}
	uint8_t tx[16];
	size_t n = cybt_encode_connect_i2s(bda, tx, sizeof(tx));

	if (n == 0U) {
		return -EINVAL;
	}
	g_start_armed = false;
	reset_avrcp();
	memcpy(g_cybt.peer_bda, bda, 6U);
	g_cybt.state = CYBT_STATE_CONNECTING;
	g_connect_start_ms = k_uptime_get_32();
	return uart_send_bytes(tx, n);
}

int sp1_cybt_scan(void)
{
	if (g_cybt.state == CYBT_STATE_OFF) {
		sp1_cybt_set_enabled(true);
	}
	if (audio_connected() || g_cybt.state == CYBT_STATE_CONNECTING) return -EBUSY;
	if (!g_bond_pushed || g_cybt.state == CYBT_STATE_BOOTING) {
		g_pending_scan = true;
		return 0;
	}
	return send_inquiry_now();
}

int sp1_cybt_connect(const uint8_t bda[6])
{
	if (!bda || g_cybt.state == CYBT_STATE_OFF) {
		return -ENODEV;
	}
	if (audio_connected() || g_cybt.state == CYBT_STATE_CONNECTING) return -EBUSY;
	if (!g_bond_pushed || g_cybt.state == CYBT_STATE_BOOTING) {
		memcpy(g_pending_bda, bda, 6U);
		g_pending_connect = true;
		return 0;
	}
	return send_connect_now(bda);
}

int sp1_cybt_pair_first(void)
{
	int idx = first_sink_index(&g_cybt);

	if (idx < 0) {
		return -ENOENT;
	}
	return sp1_cybt_connect(g_cybt.scan_results[idx].bda);
}

int sp1_cybt_auto_pair(void)
{
	if (g_cybt.state == CYBT_STATE_OFF) {
		sp1_cybt_set_enabled(true);
	}
	if (g_cybt.state == CYBT_STATE_IDLE) {
		int idx = first_sink_index(&g_cybt);

		if (idx >= 0) {
			return sp1_cybt_connect(g_cybt.scan_results[idx].bda);
		}
	}
	g_auto_pair = true;
	return sp1_cybt_scan();
}

int sp1_cybt_disconnect(void)
{
	if (!audio_connected()) return -ENOTCONN;
	if (g_ct.seeking) {
		(void)send_avrcp_handle_cmd(cybt_scrub_opcode(g_ct.forward, false));
	}
	if (g_ct.connected) (void)send_avrcp_handle_cmd(CYBT_CMD_AVRC_CT_DISCONNECT);
	uint8_t tx[8];
	size_t n = cybt_encode_disconnect(g_cybt.audio_handle, tx, sizeof(tx));

	(void)uart_send_bytes(tx, n);
	g_cybt.disconnected = true;
	g_cybt.audio_handle = 0U;
	g_cybt.streaming_req = false;
	g_start_armed = false;
	reset_avrcp();
	g_vol_sync_dirty = true;
	if (g_cybt.state != CYBT_STATE_OFF) {
		g_cybt.state = CYBT_STATE_IDLE;
	}
	return 0;
}

int sp1_cybt_start_stream(void)
{
	if (g_cybt.state != CYBT_STATE_CONNECTED) {
		return -ENOTCONN;
	}
	uint8_t tx[16];
	size_t n = cybt_encode_start_stereo(g_cybt.audio_handle, tx, sizeof(tx));

	g_start_armed = false;
	g_cybt.streaming_req = true;
	return uart_send_bytes(tx, n);
}

int sp1_cybt_stop_stream(void)
{
	if (!audio_connected()) return -ENOTCONN;
	uint8_t tx[8];
	size_t n = cybt_encode_stop_stereo(g_cybt.audio_handle, tx, sizeof(tx));

	g_start_armed = false;
	g_cybt.streaming_req = false;
	return uart_send_bytes(tx, n);
}

static int send_avrcp_handle_cmd(uint16_t opcode)
{
	if (g_cybt.state == CYBT_STATE_OFF) {
		return -ENODEV;
	}
	if (!audio_connected() || !g_ct.connected) {
		request_controller(true);
		return -ENOTCONN;
	}
	uint8_t tx[16];
	int n = cybt_avrc_ct_handle_cmd(&g_caps, opcode, g_ct.handle, tx, sizeof(tx));

	if (n <= 0) {
		return (n == CYBT_ERR_UNSUPPORTED) ? -ENOTSUP : -EINVAL;
	}
	return uart_send_bytes(tx, (size_t)n);
}

int sp1_cybt_scrub(bool forward, bool begin)
{
	if (!begin && (!g_ct.seeking || forward != g_ct.forward)) return 0;
	if (begin && g_ct.seeking) return forward == g_ct.forward ? 0 : -EBUSY;
	int err = send_avrcp_handle_cmd(cybt_scrub_opcode(forward, begin));
	if (!err) {
		g_ct.seeking = begin;
		g_ct.forward = forward;
	}
	return err;
}

int sp1_cybt_avrcp_toggle(void)
{
	int err = send_avrcp_handle_cmd(g_ct.playing ? CYBT_CMD_AVRC_CT_PAUSE : CYBT_CMD_AVRC_CT_PLAY);
	if (!err) {
		g_ct.playing = !g_ct.playing;
		(void)send_avrcp_handle_cmd(CYBT_CMD_AVRC_CT_GET_PLAY_STATUS);
	}
	return err;
}

int sp1_cybt_avrcp_play(void)  { return send_avrcp_handle_cmd(CYBT_CMD_AVRC_CT_PLAY); }
int sp1_cybt_avrcp_pause(void) { return send_avrcp_handle_cmd(CYBT_CMD_AVRC_CT_PAUSE); }
int sp1_cybt_avrcp_next(void)  { return send_avrcp_handle_cmd(CYBT_CMD_AVRC_CT_NEXT_TRACK); }
int sp1_cybt_avrcp_prev(void)  { return send_avrcp_handle_cmd(CYBT_CMD_AVRC_CT_PREVIOUS_TRACK); }

int sp1_cybt_avrcp_set_vol_pct(uint8_t pct)
{
	if (g_cybt.state == CYBT_STATE_OFF) {
		return -ENODEV;
	}
	if (!audio_connected() || (!g_tg_connected && !g_ct.connected)) return -ENOTCONN;
	uint16_t handle = g_tg_connected ? g_tg_handle : g_ct.handle;
	uint8_t tx[16];
	int n = cybt_avrc_ct_set_volume_pct(&g_caps, handle, pct, tx, sizeof(tx));

	if (n <= 0) {
		return (n == CYBT_ERR_UNSUPPORTED) ? -ENOTSUP : -EINVAL;
	}
	int err = uart_send_bytes(tx, (size_t)n);

	if (err == 0) {
		g_vol_sent_ms = k_uptime_get_32();
		g_vol_cmd_pending = true;
	}
	return err;
}

bool sp1_cybt_abs_vol_confirmed(void)
{
	return audio_connected() && g_abs_vol_acked;
}

bool sp1_cybt_vol_pending(void)
{
	return g_vol_cmd_pending;
}

bool sp1_cybt_take_disconn_event(void)
{
	bool disconnected = g_cybt.disconnected;
	g_cybt.disconnected = false;
	return disconnected;
}

bool sp1_cybt_take_vol_sync_dirty(void)
{
	bool dirty = g_vol_sync_dirty;

	g_vol_sync_dirty = false;
	return dirty;
}

void sp1_cybt_set_tg_cbs(void (*on_media)(uint16_t opcode),
			 void (*on_vol_pct)(uint8_t pct))
{
	g_on_tg_media = on_media;
	g_on_tg_vol_pct = on_vol_pct;
}

int sp1_cybt_probe_caps(void)
{
	if (!g_uart0 || g_cybt.state == CYBT_STATE_OFF) {
		return -ENODEV;
	}
	uint8_t tx[8];
	int vn = cybt_avrc_encode_frame(CYBT_CMD_MISC_GET_VERSION, NULL, 0U, tx, sizeof(tx));

	if (vn <= 0) {
		return -EINVAL;
	}
	return uart_send_bytes(tx, (size_t)vn);
}

const struct cybt_caps *sp1_cybt_caps(void)
{
	return &g_caps;
}

void sp1_cybt_diag(uint32_t *rx_bytes, uint16_t *last_op)
{
	k_spinlock_key_t key = k_spin_lock(&g_cybt_rx_lock);

	if (rx_bytes) {
		*rx_bytes = g_rx_bytes;
	}
	if (last_op) {
		*last_op = g_last_opcode;
	}
	k_spin_unlock(&g_cybt_rx_lock, key);
}

bool sp1_cybt_avrcp_has_ct(void) { return cybt_caps_has_group(&g_caps, CYBT_GROUP_AVRC_CONTROLLER); }
bool sp1_cybt_avrcp_has_tg(void) { return cybt_caps_has_group(&g_caps, CYBT_GROUP_AVRC_TARGET); }
bool sp1_cybt_avrcp_caps_valid(void) { return g_caps.valid; }

void sp1_cybt_set_auto_stream(bool on)
{
	bool rising = on && !g_auto_stream;

	g_auto_stream = on;
	if (!on) {
		g_start_armed = false;
	} else if (rising && g_cybt.state == CYBT_STATE_CONNECTED && !g_cybt.streaming_req) {
		g_start_armed = true;
		g_start_due_ms = k_uptime_get_32() + CYBT_START_PREROLL_MS;
	}
}

void sp1_cybt_load_bond(const cybt_bond_t *bond)
{
	if (bond) {
		g_cybt.bond = *bond;
		g_cybt.bond_dirty = false;
	}
}

bool sp1_cybt_take_dirty_bond(cybt_bond_t *out)
{
	if (!g_cybt.bond_dirty || !out) {
		return false;
	}
	*out = g_cybt.bond;
	g_cybt.bond_dirty = false;
	return true;
}

const cybt_ctx_t *sp1_cybt_ctx(void)
{
	return &g_cybt;
}
