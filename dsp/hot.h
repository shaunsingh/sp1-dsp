#ifndef SP1_HOT_H
#define SP1_HOT_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#if defined(__ZEPHYR__)
#include <zephyr/toolchain.h>
extern bool g_icode_ok;
#define SP1_RAMFUNC __ramfunc
// no long_call: calls inside the region stay on the i-code alias they came in on
#define SP1_RAMTEXT __attribute__((section(".ramfunc.text"), noinline))
#define SP1_ICODE(fn) \
    (((uintptr_t)(fn) >= 0x20000000u && (uintptr_t)(fn) < 0x20040000u && g_icode_ok) \
     ? (__typeof__(&(fn)))((uintptr_t)(fn) - 0x1f800000u) : (fn))
#else
#define SP1_RAMFUNC
#define SP1_RAMTEXT
#define SP1_ICODE(fn) (fn)
#endif

#if defined(__ZEPHYR__)
#include <zephyr/sys/__assert.h>
#define SP1_ASSERT(cond) __ASSERT_NO_MSG(cond)
#else
#include <assert.h>
#define SP1_ASSERT(cond) assert(cond)
#endif

#if defined(__ARM_ARCH_7EM__) && defined(__ARM_FP)
void sp1_copy_block(void *dst, const void *src, size_t bytes);
#else
#define sp1_copy_block memcpy
#endif

// both pointers at least 2 byte aligned, even byte count, no overlap: the kernel has no fallback
static inline __attribute__((always_inline)) void sp1_copy(void *dst, const void *src, size_t bytes)
{
    SP1_ASSERT((((uintptr_t)dst | (uintptr_t)src | bytes) & 1U) == 0U);
    SP1_ASSERT((uintptr_t)dst + bytes <= (uintptr_t)src || (uintptr_t)src + bytes <= (uintptr_t)dst);
    SP1_ICODE(sp1_copy_block)(dst, src, bytes);
}
#define SP1_COPY(dst, src, bytes) sp1_copy(dst, src, bytes)

// word stores, the size-optimized libc memset runs a byte loop at ~9 cycles per byte
static inline __attribute__((always_inline)) void sp1_zero(void *dst, size_t bytes)
{
    typedef uint32_t __attribute__((may_alias)) word_t;
    SP1_ASSERT((((uintptr_t)dst | bytes) & 3U) == 0U);
    word_t *w = dst;
    for (size_t i = 0; i < bytes / 4U; ++i) w[i] = 0U;
}

#endif
