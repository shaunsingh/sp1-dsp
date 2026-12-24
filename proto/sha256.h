#ifndef SP1_SHA256_H
#define SP1_SHA256_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

// shape matches the loader hook, false only on a null buffer
bool sp1_sha256(const uint8_t *data, size_t n, uint8_t digest[32]);

#endif
