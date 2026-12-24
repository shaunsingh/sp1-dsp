#ifndef SP1_HCD_H
#define SP1_HCD_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

// bluetooth controller image, uploaded over cdc and kept in the unused tail below the bootloader page
// page 0 opens with the 52 byte header, written last, so a broken upload never looks valid
#define SP1_HCD_LO      0xDF000U
#define SP1_HCD_HI      0xFF000U
#define SP1_HCD_PAGE    4096U
#define SP1_HCD_MAX     126976U
#define SP1_HCD_CHUNK   256U
#define SP1_HCD_VERSION 2U

typedef enum {
	SP1_HCD_OK = 0,
	SP1_HCD_BUSY,      // audio is running or the controller is reading the store
	SP1_HCD_ARG,
	SP1_HCD_ORDER,     // chunk or commit without its turn
	SP1_HCD_FLASH,
	SP1_HCD_DIGEST,
	SP1_HCD_IMAGE,     // digests match but a record is not allowed
} sp1_hcd_err_t;

// addr is absolute, both must refuse anything outside lo..hi on their own
typedef struct {
	int (*erase)(uint32_t addr);
	int (*write)(uint32_t addr, const void *src, size_t n);
	const uint8_t *base;   // where lo is readable
	void (*feed)(void);
} sp1_hcd_io_t;

int sp1_hcd_init(const sp1_hcd_io_t *io);
void sp1_hcd_lock(bool busy);
void sp1_hcd_set_busy(bool (*busy)(void));
sp1_hcd_err_t sp1_hcd_begin(uint32_t len, uint32_t crc, const uint8_t sha[32], uint32_t version);
sp1_hcd_err_t sp1_hcd_chunk(uint32_t off, const uint8_t *data, size_t n);
sp1_hcd_err_t sp1_hcd_commit(void);
void sp1_hcd_abort(void);
sp1_hcd_err_t sp1_hcd_erase(void);
const char *sp1_hcd_error(sp1_hcd_err_t err);

// header plus image when the header itself is sane, the loader still checks every digest
const uint8_t *sp1_hcd_store(size_t *n);
static inline bool sp1_hcd_range(uint32_t addr, size_t n)
{
	return addr >= SP1_HCD_LO && addr < SP1_HCD_HI && n <= SP1_HCD_HI - addr;
}

#endif
