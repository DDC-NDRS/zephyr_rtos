/* ARM AArch32 inline assembler functions and macros for public functions */

/*
 * Copyright (c) 2015, Wind River Systems, Inc.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef ZEPHYR_INCLUDE_ARCH_ARM_ASM_INLINE_H_
#define ZEPHYR_INCLUDE_ARCH_ARM_ASM_INLINE_H_

/*
 * The file must not be included directly
 * Include kernel.h instead
 */

#if (defined(__GNUC__) || defined(__ICCARM__)) && (__GTEST == 0) /* #CUSTOM@NDRS host test below */
#include <zephyr/arch/arm/asm_inline_gcc.h>
#elif defined(_MSC_VER) || (__GTEST == 1)  /* #CUSTOM@NDRS host test (MSVC, GCC) */
/* @note Emulated PRIMASK for __GTEST: one flag shared by every TU (selectany),
 *       so z_spin_is_locked() / sys_clock_is_locked() see the real lock state.
 */
#ifdef __cplusplus
extern "C" {
#endif
#if defined(_MSC_VER)
__declspec(selectany) unsigned int z_msvc_irq_locked = 0U;
#else
__attribute__((weak)) unsigned int z_msvc_irq_locked = 0U;
#endif
#ifdef __cplusplus
}
#endif

static ALWAYS_INLINE void arch_irq_unlock(unsigned int key) {
    if (key == 0U) {
        z_msvc_irq_locked = 0U;
    }
}

static ALWAYS_INLINE unsigned int arch_irq_lock(void) {
    unsigned int key = z_msvc_irq_locked;

    z_msvc_irq_locked = 1U;

    return (key);
}

#else
#error Unknown toolchain in asm_inline.h
#endif

#endif /* ZEPHYR_INCLUDE_ARCH_ARM_ASM_INLINE_H_ */
