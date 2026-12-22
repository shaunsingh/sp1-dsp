/* SPDX-License-Identifier: MIT */
#ifndef SP1_SAFETY_H
#define SP1_SAFETY_H

#include <stdint.h>
#include <zephyr/toolchain.h>

void sp1_safety_boot(void);
void sp1_safety_wdt_feed_all(void);
uint32_t sp1_safety_reset_reason(void);

FUNC_NORETURN void sp1_safety_enter_dfu(void);
FUNC_NORETURN void sp1_safety_system_off(void);

#endif /* SP1_SAFETY_H */
