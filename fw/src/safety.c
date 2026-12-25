#include "safety.h"
#include "audio.h"
#include "ui.h"

#include <zephyr/fatal.h>
#include <zephyr/init.h>
#include <zephyr/irq.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/reboot.h>
#include <cmsis_core.h>
#include <nrfx.h>

#define SP1_GPREGRET_DFU  0x57U
#define SP1_WDT_TIMEOUT_S 8U

static uint32_t g_reset_reason;

void sp1_safety_wdt_feed_all(void)
{
	// feed all 8 nrf52840 wdt reload channels (8s timeout)
	const uint32_t rren = NRF_WDT->RREN;
	for (uint32_t i = 0; i < 8U; i++) {
		if ((rren & (1UL << i)) != 0U) NRF_WDT->RR[i] = WDT_RR_RR_Reload;
	}
}

static int sp1_safety_early_init(void)
{
	sp1_safety_wdt_feed_all();
#if defined(__FPU_PRESENT) && (__FPU_PRESENT == 1) && defined(__FPU_USED) && (__FPU_USED == 1)
	// flush subnormals in hw for all threads
	FPU->FPDSCR |= (1UL << 24);
	__set_FPSCR(__get_FPSCR() | (1UL << 24));
#endif
#if defined(CoreDebug_DEMCR_TRCENA_Msk) && defined(DWT_CTRL_CYCCNTENA_Msk)
	// enable dwt cycle counter once at boot for stage profiling
	CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
	DWT->CYCCNT = 0U;
	DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
#endif
	NRF_NVMC->ICACHECNF |= NVMC_ICACHECNF_CACHEPROFEN_Msk;
	return 0;
}

SYS_INIT(sp1_safety_early_init, PRE_KERNEL_1, 1);

void sp1_safety_boot(void)
{
#if defined(__FPU_PRESENT) && (__FPU_PRESENT == 1) && defined(__FPU_USED) && (__FPU_USED == 1)
	FPU->FPDSCR |= (1UL << 24);
#endif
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

uint32_t sp1_safety_reset_reason(void) { return g_reset_reason; }

bool sp1_random(uint8_t *dst, size_t n)
{
	NRF_RNG->CONFIG = RNG_CONFIG_DERCEN_Msk;
	NRF_RNG->EVENTS_VALRDY = 0;
	NRF_RNG->TASKS_START = 1;
	const uint32_t from = k_uptime_get_32();

	size_t i = 0U;

	while (i < n) {
		if (NRF_RNG->EVENTS_VALRDY) {
			NRF_RNG->EVENTS_VALRDY = 0;
			dst[i++] = (uint8_t)NRF_RNG->VALUE;
		} else if (k_uptime_get_32() - from > 50U) {
			break;
		}
	}
	NRF_RNG->TASKS_STOP = 1;
	return i == n;
}

FUNC_NORETURN void sp1_safety_enter_dfu(void)
{
	sp1_audio_stop();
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
	sp1_audio_stop();
	sp1_board_codecs_kill();
	sp1_leds_clear();
	// p0.27 is active-low and lpcomp ain0 triggers on t4; wait for release (bounded)
	for (uint32_t waited = 0U; waited < 3000U; waited += 20U) {
		if (!sp1_board_fn_pressed() && !sp1_board_l1_high()) {
			break;
		}
		sp1_safety_wdt_feed_all();
		k_msleep(20);
	}
	k_msleep(50);
	(void)irq_lock();
	sp1_board_prepare_system_off();
	NRF_P0->LATCH = 0xFFFFFFFFU;
	NRF_P1->LATCH = 0xFFFFFFFFU;
	NRF_POWER->RESETREAS = 0xFFFFFFFFU;
	__DSB();
	NRF_POWER->SYSTEMOFF = 1;
	__DSB();
	for (;;) {}
}

void k_sys_fatal_error_handler(unsigned int reason, const struct arch_esf *esf)
{
	ARG_UNUSED(reason);
	ARG_UNUSED(esf);
	sp1_board_codecs_kill();
	sys_reboot(SYS_REBOOT_COLD);
	CODE_UNREACHABLE;
}
