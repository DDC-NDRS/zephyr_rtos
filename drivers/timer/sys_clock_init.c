/*
 * Copyright (c) 2015 Wind River Systems, Inc.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Initialize system clock driver
 *
 * Initializing the timer driver is done in this module to reduce code
 * duplication.
 */

#include <zephyr/kernel.h>
#include <zephyr/init.h>
#include <zephyr/drivers/timer/system_timer.h>

/*
 * #CUSTOM@NDRS AUDIT-OK(msvc-tdd): MSVC has no weak symbols (__weak is empty), and
 * cortex_m_systick.c defines both functions strongly (sys_clock_set_timeout() via
 * system_timer_generic.h), so the defaults would be duplicate definitions in the TDD
 * link. On GCC/Clang the strong definitions win anyway, so target builds are unchanged.
 */
/* Weak-linked noop defaults for optional driver interfaces*/
#if !defined(CONFIG_CORTEX_M_SYSTICK) /* #CUSTOM@NDRS */
void __weak sys_clock_set_timeout(sys_clock_ticks_t ticks, bool idle) {
	ARG_UNUSED(ticks);
	ARG_UNUSED(idle);
}

void __weak sys_clock_idle_exit(void) {
	/* pass */
}
#endif /* !CONFIG_CORTEX_M_SYSTICK */

void __weak sys_clock_no_timeout(void) {
    /* Ask for the longest wait the interface can express. UINT32_MAX is
     * numerically what K_TICKS_FOREVER was here, so a driver that has not
     * migrated and still keys on that value stops its clock as it always
     * did. It carries no special meaning otherwise.
     */
    sys_clock_set_timeout(UINT32_MAX, false);
}
