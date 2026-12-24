#include "cybtload.h"
#include "btv2.h"
#include <string.h>

uint32_t cybt_crc32(const uint8_t *data, size_t n)
{
    uint32_t crc = UINT32_MAX;
    while (n--) {
        crc ^= *data++;
        for (int k = 0; k < 8; ++k)
            crc = (crc >> 1) ^ ((crc & 1) ? 0xedb88320u : 0);
    }
    return ~crc;
}

static bool ram(uint32_t a, size_t n)
{
    if (!n || n > UINT32_MAX - a) return false;
    uint32_t end = a + (uint32_t)n - 1;
    return (a >= BTV2_PATCH_RAM_LO && end <= BTV2_PATCH_RAM_HI) ||
           (a >= BTV2_SRAM_LO && end <= BTV2_SRAM_HI);
}

bool cybt_read_ok(uint32_t addr, size_t n)
{
    return n <= 251 && ram(addr, n);
}

static size_t record_size(const uint8_t *p, size_t n)
{
    if (n < 7 || p[2] < 4 || p[2] > n - 3) return 0;
    uint32_t addr = btv2_rd_le32(p + 3);
    switch (btv2_rd_le16(p)) {
    case CYBT_WRITE:
        return p[2] <= 253 && ram(addr, p[2] - 4) ? p[2] + 3 : 0;
    case CYBT_LAUNCH:
        return n == 7 && (addr == BTV2_LAUNCH_DEFAULT ||
                          addr == BTV2_DIRECT_LOAD_ADDR) ? 7 : 0;
    default:
        return 0;
    }
}

bool cybt_preflight(const uint8_t *p, size_t n, size_t *writes)
{
    size_t count = 0;
    if (!p) return false;
    while (n) {
        size_t len = record_size(p, n);
        if (!len) return false;
        if (btv2_rd_le16(p) == CYBT_LAUNCH) {
            if (writes) *writes = count;
            return count != 0;
        }
        p += len;
        n -= len;
        ++count;
    }
    return false;
}

bool cybt_begin(cybt_loader *l, const uint8_t *s, size_t n,
                uint32_t version, cybt_sha256 hash)
{
    uint8_t digest[32] = {0};
    if (!l) return false;
    *l = (cybt_loader){0};
    if (!s || !hash || !version || n < CYBT_HEADER ||
        btv2_rd_le32(s) != CYBT_MAGIC || btv2_rd_le32(s + 4) != CYBT_FORMAT ||
        btv2_rd_le32(s + 8) != n - CYBT_HEADER ||
        btv2_rd_le32(s + 16) != version) return false;
    const uint8_t *p = s + CYBT_HEADER;
    n -= CYBT_HEADER;
    if (cybt_crc32(p, n) != btv2_rd_le32(s + 12) ||
        !hash(p, n, digest) || memcmp(s + 20, digest, sizeof digest) ||
        !cybt_preflight(p, n, NULL)) return false;
    *l = (cybt_loader){p, n, 0, CYBT_READY};
    return true;
}

size_t cybt_next(cybt_loader *l, const uint8_t **record)
{
    if (!record) return 0;
    *record = NULL;
    if (!l || l->state != CYBT_READY) return 0;
    size_t len = record_size(l->next, l->left);
    if (!len) {
        l->state = CYBT_FAILED;
        return 0;
    }
    *record = l->next;
    l->pending = btv2_rd_le16(l->next);
    l->next += len;
    l->left -= len;
    l->state = CYBT_WAIT;
    return len;
}

cybt_state cybt_complete(cybt_loader *l, uint16_t opcode, int status)
{
    if (!l) return CYBT_FAILED;
    if (l->state != CYBT_WAIT || status || opcode != l->pending)
        return l->state = CYBT_FAILED;
    if (l->left) return l->state = CYBT_READY;
    return l->state = opcode == CYBT_LAUNCH ? CYBT_DONE : CYBT_FAILED;
}
