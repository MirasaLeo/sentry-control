#pragma once

#include "utility/interrupt_lock.hpp"
#include "zephyr/sys/printk.h"
#include <cassert>
#include <cstdio>
#include <cstring>
#include <zephyr/kernel.h>

extern "C" {
void safe_mode();
}

inline static void assert_handler(const char* file, int line, const char* func, const char* expr)
{
    const char* filename = std::strrchr(file, '/');

    filename = (filename) ? filename + 1 : file;

#if CONFIG_PRINTK
    printk("\n>>> ASSERTION FAILED <<<\n");
    printk("Expr: %s\n", expr);
    printk("Func: %s\n", func);
    printk("Loc : %s:%d\n", filename, line);
#endif

    k_busy_wait(100000);

    safe_mode();

    utility::InterruptLock lock;
    while (1) {
        __asm__ volatile("nop");
    }
}

#define assert_always(expr) ((expr) ? (void)0 : assert_handler(__FILE__, __LINE__, __ASSERT_FUNC, #expr))

#ifndef __ASSERT_FUNC
/* Use g++'s demangled names in C++.  */
#if defined __cplusplus && defined __GNUC__
#define __ASSERT_FUNC __PRETTY_FUNCTION__

/* C99 requires the use of __func__.  */
#elif __STDC_VERSION__ >= 199901L
#define __ASSERT_FUNC __func__

/* Older versions of gcc don't have __func__ but can use __FUNCTION__.  */
#elif __GNUC__ >= 2
#define __ASSERT_FUNC __FUNCTION__

/* failed to detect __func__ support.  */
#else
#define __ASSERT_FUNC ((char*)0)
#endif
#endif /* !__ASSERT_FUNC */
