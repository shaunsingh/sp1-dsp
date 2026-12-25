#ifndef CYBTBOOT_H
#define CYBTBOOT_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

// loads a checked image into controller ram, the serial flash is never addressed
#define CYBT_BOOT_BAUD 115200u
// the rom finds the rate by itself up to 750 kbaud and our port has an exact setting for this one
#define CYBT_BOOT_FAST_BAUD 460800u
// what the image opens its own port at
#define CYBT_RUN_BAUD 1000000u
#define CYBT_BOOT_RX_CAP 24u

typedef struct {
	// hold reset with rts low, release, then let the rom start, the port keeps the rate it was given
	int (*reset)(void);
	// reopen the port, bytes received earlier are gone
	int (*baud)(uint32_t baud);
	int (*send)(const uint8_t *data, size_t n);
	// all n bytes within the timeout or negative
	int (*recv)(uint8_t *dst, size_t n, uint32_t timeout_ms);
	// 0 or negative if cancelled
	int (*delay)(uint32_t ms);
	// monotonic milliseconds, may wrap
	uint32_t (*now_ms)(void);
} cybt_link;

typedef enum {
	CYBT_BOOT_OK = 0,
	CYBT_BOOT_STORE,   // image missing or damaged, the controller was not touched
	CYBT_BOOT_SILENT,  // no answer to reset
	CYBT_BOOT_RATE,
	CYBT_BOOT_MINI,    // the download request was refused
	CYBT_BOOT_RECORD,
	CYBT_BOOT_LAUNCH,
	CYBT_BOOT_BANNER,
} cybt_boot_err;

enum cybt_boot_step {
	CYBT_STEP_STORE = 0,
	CYBT_STEP_RESET,
	CYBT_STEP_BAUD,
	CYBT_STEP_MINI,
	CYBT_STEP_WRITE,
	CYBT_STEP_LAUNCH,
	CYBT_STEP_BANNER,
	CYBT_STEP_DONE,
};

typedef struct {
	uint8_t err, step, rx_len;
	int16_t status;    // of the last command, -1 no answer, -2 bad answer, -3 our port failed
	uint16_t op, rec;
	uint32_t baud;
	uint32_t load_baud; // of the download, zero before it starts
	uint8_t rx[CYBT_BOOT_RX_CAP]; // first bytes since the last command or the start of the banner wait
} cybt_boot_diag;

// fast talks at the higher rate from the first command on and gives up early, the port always changes over once the image runs
// returns right after the version frame, everything later belongs to the caller, diag may be null
cybt_boot_err cybt_boot(const cybt_link *link, const uint8_t *store, size_t n, bool fast, cybt_boot_diag *diag);

#endif
