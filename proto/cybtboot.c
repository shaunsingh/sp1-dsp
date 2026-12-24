#include "cybtboot.h"
#include "btv2.h"
#include "cybtload.h"
#include "sha256.h"

#include <string.h>

#define HCI_RESET      0x0c03u
#define HCI_BAUD       0xfc18u
#define HCI_MINI       0xfc2eu
#define RESET_TRIES    6
#define REPLY_MS       150u
#define MINI_MS        100u
#define SETTLE_MS      50u
#define RECORD_MS      500u
#define BANNER_MS      2500u
#define BANNER_STRAY   1024u

enum { NO_REPLY = -1, BAD_REPLY = -2, PORT_FAILED = -3 };

// single bytes, so a cut off answer still shows in the diag
static int take(const cybt_link *link, cybt_boot_diag *diag, uint8_t *dst, size_t n, uint32_t end)
{
	for (; n; --n, ++dst) {
		const int32_t left = (int32_t)(end - link->now_ms());

		if (left <= 0 || link->recv(dst, 1, (uint32_t)left) < 0 || (int32_t)(end - link->now_ms()) <= 0) return -1;
		if (diag->rx_len < CYBT_BOOT_RX_CAP) diag->rx[diag->rx_len++] = *dst;
	}
	return 0;
}

// status of the matching command complete, or negative
// with mini_pending the late answer to the download request may come first
static int complete(const cybt_link *link, cybt_boot_diag *diag, uint32_t timeout_ms, bool mini_pending)
{
	const uint32_t end = link->now_ms() + timeout_ms;

	for (;; mini_pending = false) {
		uint8_t head[2], body[255], b = 0;

		// garbage from the baud detector ends well before this many bytes
		for (int skip = 0; b != 0x04; ++skip) {
			if (skip > 64) return BAD_REPLY;
			if (take(link, diag, &b, 1, end) < 0) return diag->rx_len ? BAD_REPLY : NO_REPLY;
		}
		if (take(link, diag, head, 2, end) < 0 || take(link, diag, body, head[1], end) < 0 ||
		    head[0] != 0x0e || head[1] < 4) return BAD_REPLY;
		const uint16_t op = btv2_rd_le16(body + 1);

		if (op == diag->op) return body[3];
		if (!mini_pending || op != HCI_MINI) return BAD_REPLY;
		if (body[3]) {
			diag->step = CYBT_STEP_MINI;
			diag->op = HCI_MINI;
			return body[3];
		}
	}
}

static int transact(const cybt_link *link, cybt_boot_diag *diag, const uint8_t *tx, size_t n, uint32_t timeout_ms,
                    bool mini_pending)
{
	diag->op = btv2_rd_le16(tx + 1);
	diag->rx_len = 0;
	diag->status = (int16_t)(link->send(tx, n) < 0 ? PORT_FAILED : complete(link, diag, timeout_ms, mini_pending));
	return diag->status;
}

static bool set_baud(const cybt_link *link, cybt_boot_diag *diag, uint32_t baud)
{
	diag->baud = baud;
	if (link->baud(baud) >= 0) return true;
	diag->status = PORT_FAILED;
	return false;
}

// what every build of the image reports, a frame that lost bytes pulls the next one into its tail and fails here
static bool version_ok(const uint8_t *body)
{
	// feature bit 2 and group 02 come together, everything not listed is zero
	const uint8_t want[BTV2_EVT_VERSION_LEN] = {
		BTV2_VERSION, 2, 0, BTV2_MAX_PATCHES, BTV2_TOTAL_PATCHES, (uint8_t)BTV2_MAX_PAYLOAD, BTV2_MAX_PAYLOAD >> 8,
		body[7], [11] = body[7] == 0x07 ? 0xa5 : 0xa1, [13] = 0x12, [42] = 0x80,
	};

	return (body[7] == 0x03 || body[7] == 0x07) && !memcmp(body, want, sizeof(want));
}

static bool banner(const cybt_link *link, cybt_boot_diag *diag)
{
	static const uint8_t want[BTV2_WICED_HDR_LEN] = { BTV2_WICED_PKT_TYPE, (uint8_t)SP1_EVT_MISC_VERSION,
	                                                  SP1_EVT_MISC_VERSION >> 8, BTV2_EVT_VERSION_LEN, 0 };
	const uint32_t end = link->now_ms() + BANNER_MS;
	uint8_t frame[BTV2_WICED_HDR_LEN + BTV2_EVT_VERSION_LEN];
	size_t at = 0;

	diag->op = SP1_EVT_MISC_VERSION;
	diag->rx_len = 0;
	for (unsigned stray = 0; stray <= BANNER_STRAY && take(link, diag, frame + at, 1, end) == 0;) {
		++at;
		// a false start may hide the real one, so drop a single byte and look again
		while (at && (memcmp(frame, want, at < sizeof(want) ? at : sizeof(want)) ||
		              (at == sizeof(frame) && !version_ok(frame + sizeof(want))))) {
			memmove(frame, frame + 1, --at);
			++stray;
		}
		if (at == sizeof(frame)) return true;
	}
	diag->status = diag->rx_len ? BAD_REPLY : NO_REPLY;
	return false;
}

static cybt_boot_err boot(const cybt_link *link, const uint8_t *store, size_t n, bool fast, cybt_boot_diag *diag)
{
	static const uint8_t reset[] = { 0x01, (uint8_t)HCI_RESET, HCI_RESET >> 8, 0 };
	static const uint8_t mini[] = { 0x01, (uint8_t)HCI_MINI, HCI_MINI >> 8, 0 };
	cybt_loader load;
	const uint8_t *rec;
	size_t len;

	if (!cybt_begin(&load, store, n, BTV2_VERSION, sp1_sha256)) return CYBT_BOOT_STORE;
	diag->step = CYBT_STEP_RESET;
	if (!set_baud(link, diag, CYBT_BOOT_BAUD)) return CYBT_BOOT_SILENT;
	if (link->reset() < 0) {
		diag->status = PORT_FAILED;
		return CYBT_BOOT_SILENT;
	}
	for (int tries = 0; transact(link, diag, reset, sizeof(reset), REPLY_MS, false);) {
		if (++tries == RESET_TRIES) return CYBT_BOOT_SILENT;
	}
	if (fast) {
		uint8_t tx[4 + 6] = { 0x01, (uint8_t)HCI_BAUD, HCI_BAUD >> 8, 6 };

		diag->step = CYBT_STEP_BAUD;
		btv2_wr_le32(tx + 6, CYBT_FAST_BAUD);
		// the answer still comes at the old rate
		if (transact(link, diag, tx, sizeof(tx), REPLY_MS, false) || !set_baud(link, diag, CYBT_FAST_BAUD)) return CYBT_BOOT_RATE;
	}
	diag->step = CYBT_STEP_MINI;
	// the rom stays silent here while it detects the rate
	const int ready = transact(link, diag, mini, sizeof(mini), MINI_MS, false);
	bool mini_pending = ready == NO_REPLY;

	if (ready && !mini_pending) return CYBT_BOOT_MINI;
	if (link->delay(SETTLE_MS) < 0) {
		diag->status = PORT_FAILED;
		return CYBT_BOOT_MINI;
	}
	for (; (len = cybt_next(&load, &rec)) != 0; ++diag->rec) {
		uint8_t tx[1 + 3 + 255];
		const uint16_t op = btv2_rd_le16(rec);

		diag->step = op == CYBT_LAUNCH ? CYBT_STEP_LAUNCH : CYBT_STEP_WRITE;
		tx[0] = 0x01;
		memcpy(tx + 1, rec, len);
		const int status = transact(link, diag, tx, len + 1, RECORD_MS, mini_pending);

		mini_pending = false;
		switch (cybt_complete(&load, op, status)) {
		case CYBT_DONE:
			// the image talks at 1 mbaud however it was loaded
			if (!fast) {
				diag->step = CYBT_STEP_BAUD;
				if (!set_baud(link, diag, CYBT_FAST_BAUD)) return CYBT_BOOT_RATE;
			}
			diag->step = CYBT_STEP_BANNER;
			if (!banner(link, diag)) return CYBT_BOOT_BANNER;
			diag->step = CYBT_STEP_DONE;
			return CYBT_BOOT_OK;
		case CYBT_READY: break;
		default:
			if (diag->step == CYBT_STEP_MINI) return CYBT_BOOT_MINI;
			return op == CYBT_LAUNCH ? CYBT_BOOT_LAUNCH : CYBT_BOOT_RECORD;
		}
	}
	return CYBT_BOOT_RECORD;
}

cybt_boot_err cybt_boot(const cybt_link *link, const uint8_t *store, size_t n, bool fast, cybt_boot_diag *diag)
{
	cybt_boot_diag unused;

	if (!diag) diag = &unused;
	*diag = (cybt_boot_diag){0};
	const cybt_boot_err err = boot(link, store, n, fast, diag);

	diag->err = (uint8_t)err;
	return err;
}
