// thin zephyr uart0 driver for stock-radio cybt-353027-02 wiced hci a2dp tx
// with runtime version (0xff02) capability-gated classic avrcp control
// zero power and zero uart interrupts when unused: cy_nrst (p0.10) is held low
// on boot and whenever output mode is auto/hp/speaker
#include "../proto/cybt.h"
#include "avrcp.h"
#include "ui.h"

#include <errno.h>
#include <string.h>
#include <zephyr/device.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/kernel.h>

static const struct device *g_uart0;
static cybt_ctx_t g_cybt;
static struct cybt_caps g_caps;
static uint16_t g_avrc_ct_handle;

static void uart_send_bytes(const uint8_t *buf, size_t len)
{
	if (!g_uart0 || !buf || g_cybt.state == CYBT_STATE_OFF) {
		return;
	}
	for (size_t i = 0U; i < len; i++) {
		uart_poll_out(g_uart0, buf[i]);
	}
}

static void on_rx_frame(void *ctx, const cybt_frame_t *frame)
{
	cybt_ctx_t *c = (cybt_ctx_t *)ctx;

	if (frame->opcode == CYBT_EVT_MISC_VERSION) {
		(void)cybt_caps_parse_version(&g_caps, frame->payload, frame->stored);
		return;
	}

	if (frame->opcode == CYBT_EVT_AVRC_CT_CONNECTED ||
	    frame->opcode == CYBT_EVT_AVRC_CT_DISCONNECTED) {
		struct cybt_avrc_evt evt;

		if (cybt_avrc_decode_event(frame->opcode, frame->payload, frame->stored, &evt) == CYBT_OK) {
			g_avrc_ct_handle = (evt.kind == CYBT_AVRC_EVT_CT_CONNECTED) ? evt.handle : 0U;
		}
		return;
	}

	cybt_core_handle_frame(c, frame);

	// on radio ready, probe runtime capabilities (0xff02) and push stored bond
	if (frame->opcode == CYBT_EVT_DEVICE_STARTED) {
		uint8_t tx[CYBT_HDR_LEN + 2U + CYBT_MAX_BOND_LEN];
		int vn = cybt_avrc_encode_frame(CYBT_CMD_MISC_GET_VERSION, NULL, 0U, tx, sizeof(tx));

		if (vn > 0) {
			uart_send_bytes(tx, (size_t)vn);
		}
		if (c->bond.valid) {
			size_t n = cybt_encode_push_bond(&c->bond, tx, sizeof(tx));

			if (n > 0U) {
				uart_send_bytes(tx, n);
			}
		}
	}
}

int sp1_cybt_init(void)
{
	cybt_core_init(&g_cybt);
	cybt_caps_reset(&g_caps);
	g_avrc_ct_handle = 0U;
	sp1_board_bt_reset(true);
	g_uart0 = DEVICE_DT_GET_OR_NULL(DT_NODELABEL(uart0));
	return (g_uart0 && device_is_ready(g_uart0)) ? 0 : -ENODEV;
}

void sp1_cybt_set_enabled(bool enable)
{
	if (!enable) {
		if (g_cybt.state != CYBT_STATE_OFF) {
			(void)sp1_cybt_stop_stream();
			(void)sp1_cybt_disconnect();
		}
		sp1_board_bt_reset(true);
		cybt_core_power_off(&g_cybt);
		cybt_caps_reset(&g_caps);
		g_avrc_ct_handle = 0U;
		return;
	}
	if (g_cybt.state == CYBT_STATE_OFF) {
		cybt_core_power_on(&g_cybt);
		sp1_board_bt_reset(false);
	}
}

void sp1_cybt_poll(void)
{
	if (!g_uart0 || g_cybt.state == CYBT_STATE_OFF) {
		return;
	}
	uint8_t rx_buf[32];
	size_t n = 0U;

	while (n < sizeof(rx_buf) && uart_poll_in(g_uart0, &rx_buf[n]) == 0) {
		n++;
	}
	if (n > 0U) {
		cybt_parser_feed(&g_cybt.parser, rx_buf, n, on_rx_frame, &g_cybt);
	}
}

int sp1_cybt_scan(void)
{
	if (g_cybt.state == CYBT_STATE_OFF) {
		sp1_cybt_set_enabled(true);
		k_msleep(80);
	}
	uint8_t tx[16];
	size_t n = cybt_encode_inquiry(true, tx, sizeof(tx));

	if (n == 0U) {
		return -EINVAL;
	}
	g_cybt.scan_count = 0U;
	g_cybt.state = CYBT_STATE_SCANNING;
	uart_send_bytes(tx, n);
	return 0;
}

int sp1_cybt_connect(const uint8_t bda[6])
{
	if (!bda || g_cybt.state == CYBT_STATE_OFF) {
		return -ENODEV;
	}
	uint8_t tx[16];
	size_t n = cybt_encode_connect_i2s(bda, tx, sizeof(tx));

	if (n == 0U) {
		return -EINVAL;
	}
	memcpy(g_cybt.peer_bda, bda, 6U);
	g_cybt.state = CYBT_STATE_CONNECTING;
	uart_send_bytes(tx, n);
	return 0;
}

int sp1_cybt_pair_first(void)
{
	if (g_cybt.scan_count == 0U) {
		return -ENOENT;
	}
	return sp1_cybt_connect(g_cybt.scan_results[0].bda);
}

int sp1_cybt_disconnect(void)
{
	uint8_t tx[8];
	size_t n = cybt_encode_disconnect(g_cybt.audio_handle, tx, sizeof(tx));

	uart_send_bytes(tx, n);
	g_cybt.audio_handle = 0U;
	g_avrc_ct_handle = 0U;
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

	uart_send_bytes(tx, n);
	g_cybt.streaming_req = true;
	return 0;
}

int sp1_cybt_stop_stream(void)
{
	uint8_t tx[8];
	size_t n = cybt_encode_stop_stereo(g_cybt.audio_handle, tx, sizeof(tx));

	uart_send_bytes(tx, n);
	g_cybt.streaming_req = false;
	return 0;
}

static int send_avrcp_handle_cmd(uint16_t opcode)
{
	if (g_cybt.state == CYBT_STATE_OFF) {
		return -ENODEV;
	}
	uint8_t tx[16];
	int n = cybt_avrc_ct_handle_cmd(&g_caps, opcode, g_avrc_ct_handle, tx, sizeof(tx));

	if (n <= 0) {
		return (n == CYBT_ERR_UNSUPPORTED) ? -ENOTSUP : -EINVAL;
	}
	uart_send_bytes(tx, (size_t)n);
	return 0;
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
	if (g_cybt.state != CYBT_STATE_CONNECTED && g_cybt.state != CYBT_STATE_STREAMING) {
		return -ENOTCONN;
	}
	uint8_t tx[16];
	int n = cybt_avrc_ct_set_volume_pct(&g_caps, g_avrc_ct_handle, pct, tx, sizeof(tx));

	if (n <= 0) {
		return (n == CYBT_ERR_UNSUPPORTED) ? -ENOTSUP : -EINVAL;
	}
	uart_send_bytes(tx, (size_t)n);
	return 0;
}

bool sp1_cybt_avrcp_has_ct(void) { return cybt_caps_has_group(&g_caps, CYBT_GROUP_AVRC_CONTROLLER); }
bool sp1_cybt_avrcp_has_tg(void) { return cybt_caps_has_group(&g_caps, CYBT_GROUP_AVRC_TARGET); }
bool sp1_cybt_avrcp_caps_valid(void) { return g_caps.valid; }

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
