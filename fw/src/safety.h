#ifndef SP1_SAFETY_H
#define SP1_SAFETY_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <zephyr/toolchain.h>

void sp1_safety_boot(void);
void sp1_safety_wdt_feed_all(void);
uint32_t sp1_safety_reset_reason(void);
// noise of the chip itself, about 0.1 ms a byte, false when it stays silent
bool sp1_random(uint8_t *dst, size_t n);

FUNC_NORETURN void sp1_safety_enter_dfu(void);
FUNC_NORETURN void sp1_safety_system_off(void);

#endif
