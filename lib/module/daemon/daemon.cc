#include "daemon.hpp"
#include <atomic>
#include <cstring>
#include <zephyr/kernel.h>

namespace module::daemon {
Daemon Daemon::instance_;

void Service::feed()
{
    last_feed_cycle_.store(k_cycle_get_32(), std::memory_order_release);
}

void Service::sign_skip(bool skip_flag)
{
    is_skipped_.store(skip_flag, std::memory_order_release);
}

Daemon::Daemon()
{
    k_mutex_init(&register_lock_);
    service_num_.store(0, std::memory_order_relaxed);
    wdt_ = nullptr;
}

Daemon* Daemon::handler(bsp::watchdog::Watchdog* wdt)
{
    if (instance_.wdt_ == nullptr) {
        if (wdt == nullptr)
            return nullptr;

        instance_.wdt_ = wdt;
    }

    return &instance_;
}

Service* Daemon::register_service(const char* name, std::size_t name_len, uint32_t timeout_ms)
{
    if (wdt_ == nullptr)
        return nullptr;

    if (name_len >= MAX_SERVICE_NAME_LEN)
        return nullptr;

    k_mutex_lock(&register_lock_, K_FOREVER);

    std::size_t current_idx = service_num_.load(std::memory_order_relaxed);

    if (current_idx >= MAX_SERVICE_NUM) {
        k_mutex_unlock(&register_lock_);
        return nullptr;
    }

    Service& svc = this->services_[current_idx];
    std::memcpy(svc.name_.data(), name, name_len);
    svc.name_[name_len] = '\0';
    svc.timeout_ms_.store(timeout_ms, std::memory_order_relaxed);
    svc.last_feed_cycle_.store(k_cycle_get_32(), std::memory_order_release);

    this->service_num_.store(current_idx + 1, std::memory_order_release);

    k_mutex_unlock(&this->register_lock_);

    return &svc;
}

bool Daemon::run()
{
    if (wdt_ == nullptr)
        return false;

    std::size_t count = this->service_num_.load(std::memory_order_acquire);

    if (count == 0) {
        wdt_->feed();
        return true;
    }

    const uint32_t current_cycle = k_cycle_get_32();

    for (std::size_t i = 0; i < count; i++) {
        bool is_skipped = services_[i].is_skipped_.load(std::memory_order_relaxed);

        if (is_skipped)
            continue;

        const uint32_t timeout_ms = services_[i].timeout_ms_.load(std::memory_order_relaxed);
        if (timeout_ms == 0U) {
            continue;
        }

        const uint32_t last_feed_cycle = services_[i].last_feed_cycle_.load(std::memory_order_acquire);
        const uint64_t elapsed_ns = k_cyc_to_ns_floor64(static_cast<uint32_t>(current_cycle - last_feed_cycle));
        if (elapsed_ns > static_cast<uint64_t>(timeout_ms) * 1000000ULL) {
            printk("reset: %s\n", services_[i].name_.data());
            return false;
        }
    }

    wdt_->feed();
    return true;
}

uint32_t Daemon::run_period_ms() const
{
    if (!wdt_) {
        return 1U;
    }

    const uint32_t max_timeout = wdt_->max_timeout_ms();
    if (max_timeout <= 1U) {
        return 1U;
    }

    const uint32_t half_period = max_timeout / 2U;
    return half_period == 0U ? 1U : half_period;
}
}
