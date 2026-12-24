#ifndef CYBTLOAD_H
#define CYBTLOAD_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* little endian: magic, format, length, crc32, image version, sha256 */
#define CYBT_HEADER 52u
#define CYBT_MAGIC 0x54425943u
#define CYBT_FORMAT 1u
#define CYBT_WRITE 0xfc4cu
#define CYBT_LAUNCH 0xfc4eu

typedef bool (*cybt_sha256)(const uint8_t *, size_t, uint8_t digest[32]);
typedef enum { CYBT_FAILED, CYBT_READY, CYBT_WAIT, CYBT_DONE } cybt_state;
typedef struct {
    const uint8_t *next;
    size_t left;
    uint16_t pending;
    cybt_state state;
} cybt_loader;

uint32_t cybt_crc32(const uint8_t *data, size_t n);
bool cybt_read_ok(uint32_t addr, size_t n);
bool cybt_preflight(const uint8_t *data, size_t n, size_t *writes);
/* caller keeps the store immutable through the last completion */
bool cybt_begin(cybt_loader *loader, const uint8_t *store, size_t n,
                uint32_t expected_version, cybt_sha256 hash);
size_t cybt_next(cybt_loader *loader, const uint8_t **record);
/* report timeout or transport failure as a nonzero status */
cybt_state cybt_complete(cybt_loader *loader, uint16_t opcode, int status);
#endif
