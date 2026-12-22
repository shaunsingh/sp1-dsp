/*
 * SPDX-License-Identifier: MIT
 *
 * Anti-brick safety module:
 *  - Early PRE_KERNEL_1 WDT feed across all 8 channels (< 5 s bootloader timeout)
 *  - Clear NRF_POWER->RESETREAS at boot and immediately before SYSTEM_OFF
 *  - Fatal error handler triggers clean sys_reboot(SYS_REBOOT_COLD)
 *  - Software DFU re-entry (GPREGRET = 0x57, feldd/sp-mix convention)
 */
#include "safety.h"
#include "board_io.h"

#include <zephyr/fatal.h>
#include <zephyr/init.h>
#include <zephyr/irq.h>
#include <zephyr/sys/reboot.h>
#include <cmsis_core.h>
#include <nrf.h>

#define SP1_GPREGRET_DFU  0x57U
#define SP1_WDT_TIMEOUT_S 8U

static uint32_t g_reset_reason;

void sp1_safety_wdt_feed_all(void)
{
	/* Feed all 8 nRF52840 WDT reload request channels unconditionally when enabled */
	const uint32_t rren = NRF_WDT->RREN;

	for (uint32_t i = 0; i < 8U; i++) {
		if ((rren & (1UL << i)) != 0U) {
			NRF_WDT->RR[i] = WDT_RR_RR_Reload;
		}
	}
}

static int sp1_safety_early_init(void)
{
	sp1_safety_wdt_feed_all();
#if defined(__FPU_PRESENT) && (__FPU_PRESENT == 1) && defined(__FPU_USED) && (__FPU_USED == 1)
	/* Enable Cortex-M4F FPSCR.FZ (bit 24: flush-to-zero) against subnormal stalls */
	__set_FPSCR(__get_FPSCR() | (1UL << 24));
#endif
	return 0;
}

/* Earliest possible feed before POST_KERNEL drivers start */
SYS_INIT(sp1_safety_early_init, PRE_KERNEL_1, 1);

void sp1_safety_boot(void)
{
	g_reset_reason = NRF_POWER->RESETREAS;
	NRF_POWER->RESETREAS = 0xFFFFFFFFU;
	NRF_POWER->GPREGRET = 0U;

	if ((NRF_WDT->RUNSTATUS & WDT_RUNSTATUS_RUNSTATUS_Msk) == 0U) {
		NRF_WDT->CONFIG = (WDT_CONFIG_SLEEP_Run << WDT_CONFIG_SLEEP_Pos) |
				  (WDT_CONFIG_HALT_Pause << WDT_CONFIG_HALT_Pos);
		NRF_WDT->CRV = SP1_WDT_TIMEOUT_S * 32768U - 1U;
		NRF_WDT->RREN = WDT_RREN_RR0_Msk;
		NRF_WDT->TASKS_START = 1;
	}

	sp1_safety_wdt_feed_all();
}

uint32_t sp1_safety_reset_reason(void)
{
	return g_reset_reason;
}

FUNC_NORETURN void sp1_safety_enter_dfu(void)
{
	(void)irq_lock();
	sp1_board_codecs_kill();
	NRF_POWER->RESETREAS = 0xFFFFFFFFU;
	NRF_POWER->GPREGRET = SP1_GPREGRET_DFU;
	__DSB();
	NVIC_SystemReset();
	CODE_UNREACHABLE;
}

FUNC_NORETURN void sp1_safety_system_off(void)
{
	(void)irq_lock();
	sp1_board_prepare_system_off();
	NRF_POWER->RESETREAS = 0xFFFFFFFFU;
	__DSB();
	NRF_POWER->SYSTEMOFF = 1;
	__DSB();
	for (;;) {
	}
}

void k_sys_fatal_error_handler(unsigned int reason, const struct arch_esf *esf)
{
	ARG_UNUSED(reason);
	ARG_UNUSED(esf);

	sp1_board_codecs_kill();
	sys_reboot(SYS_REBOOT_COLD);
	CODE_UNREACHABLE;
}
