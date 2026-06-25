#pragma once

#include <stdint.h>

#define INIT_PRIO_FIRST 10
#define INIT_PRIO_SECOND 20
#define INIT_PRIO_THIRD 30
#define INIT_PRIO_FOURTH 40
#define INIT_PRIO_FIFTH 50
#define INIT_PRIO_LAST 90

#ifdef __cplusplus
namespace utility::portable_init::detail {
template <int AppPriority>
struct PriorityTraits {
    static_assert(AppPriority >= 0 && AppPriority <= 99,
        "portable init priority must be within [0, 99]");

    static constexpr int app_priority = AppPriority;
    static constexpr int constructor_priority = 101 + AppPriority;
};

template <typename Callable, int AppPriority>
struct Registrar {
    static int zephyr_entry()
    {
        [[maybe_unused]] constexpr int prio = PriorityTraits<AppPriority>::app_priority;
        Callable::run();
        return 0;
    }

    static void constructor_entry()
    {
        [[maybe_unused]] constexpr int prio = PriorityTraits<AppPriority>::constructor_priority;
        Callable::run();
    }
};
} // namespace utility::portable_init::detail
#endif

#if defined(__ZEPHYR__)
#include <zephyr/init.h>
#include <zephyr/kernel.h>

#ifdef __cplusplus
#define REGISTER_INIT(unique_id, init_func, app_priority)                                             \
    struct _portable_init_callable_##unique_id {                                                      \
        static void run()                                                                             \
        {                                                                                             \
            init_func();                                                                              \
        }                                                                                             \
    };                                                                                                \
    extern "C" {                                                                                      \
    static int _portable_init_wrapper_##unique_id(void)                                               \
    {                                                                                                 \
        return ::utility::portable_init::detail::Registrar<                                           \
            _portable_init_callable_##unique_id,                                                      \
            (app_priority)>::zephyr_entry();                                                          \
    }                                                                                                 \
    }                                                                                                 \
    SYS_INIT(_portable_init_wrapper_##unique_id, APPLICATION, app_priority)
#else
#define REGISTER_INIT(unique_id, init_func, app_priority) \
    extern "C" {                                          \
    static int _portable_init_wrapper_##unique_id(void)   \
    {                                                     \
        init_func();                                      \
        return 0;                                         \
    }                                                     \
    }                                                     \
    SYS_INIT(_portable_init_wrapper_##unique_id, APPLICATION, app_priority)
#endif

#elif defined(__GNUC__) || defined(__clang__)
/* GCC/Clang (FreeRTOS/裸机) 实现:
 * 将 0-99 的应用级优先级安全映射到 GCC 的 101-200，避开 C 库保留区段 */
#ifdef __cplusplus
#define REGISTER_INIT(unique_id, init_func, app_priority)                                                              \
    struct _portable_init_callable_##unique_id {                                                                       \
        static void run()                                                                                              \
        {                                                                                                              \
            init_func();                                                                                               \
        }                                                                                                              \
    };                                                                                                                 \
    __attribute__((constructor(::utility::portable_init::detail::PriorityTraits<(app_priority)>::constructor_priority))) \
    static void _portable_init_wrapper_##unique_id(void)                                                               \
    {                                                                                                                  \
        ::utility::portable_init::detail::Registrar<                                                                   \
            _portable_init_callable_##unique_id,                                                                       \
            (app_priority)>::constructor_entry();                                                                      \
    }
#else
#define REGISTER_INIT(unique_id, init_func, app_priority)                                                   \
    __attribute__((constructor(101 + (app_priority)))) static void _portable_init_wrapper_##unique_id(void) \
    {                                                                                                       \
        init_func();                                                                                        \
    }
#endif
#else
#error "Unsupported platform for auto-registration!"
#endif
