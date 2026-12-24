#ifndef SP1_BYTES_H
#define SP1_BYTES_H

#include <stddef.h>
#include <stdint.h>
#include <string.h>

// any alignment, no overlap, the libc memcpy here is a byte loop at about 7 cycles per byte
static inline void sp1_bytes(void *dst, const void *src, size_t n)
{
	uint8_t *d = dst;
	const uint8_t *s = src;

	for (; n >= 16U; n -= 16U, d += 16, s += 16) {
		uint32_t a, b, c, e;

		memcpy(&a, s, 4U);
		memcpy(&b, s + 4, 4U);
		memcpy(&c, s + 8, 4U);
		memcpy(&e, s + 12, 4U);
		memcpy(d, &a, 4U);
		memcpy(d + 4, &b, 4U);
		memcpy(d + 8, &c, 4U);
		memcpy(d + 12, &e, 4U);
	}
	while (n--) *d++ = *s++;
}

#endif
