/*
 * Copyright The Zephyr Project Contributors
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef ZEPHYR_LIB_LIBC_NATIVE_INCLUDE_STRING_H_
#define ZEPHYR_LIB_LIBC_NATIVE_INCLUDE_STRING_H_

#include_next <string.h>

#ifdef __cplusplus
extern "C" {
#endif

/* glibc 2.38 and later declares strlcpy() only if __USE_MISC is set. */
#if !defined(__USE_MISC)
size_t (strlcpy)(char *dst, const char *src, size_t size);
#endif

#ifdef __cplusplus
}
#endif

#endif /* ZEPHYR_LIB_LIBC_NATIVE_INCLUDE_STRING_H_ */
