#pragma once

#include "bsp/watchdog/watchdog.hpp"
#include "utility/immovable.hpp"
#include <array>
#include <atomic>
#include <cstdint>

namespace module::daemon {
constexpr size_t MAX_SERVICE_NUM = 16;
constexpr size_t MAX_SERVICE_NAME_LEN = 16;

class Service {
public:
    Service() = default;

    void feed();
    void sign_skip(bool skip_flag);

private:
    friend class Daemon;
    std::array<char, MAX_SERVICE_NAME_LEN> name_ = {};
    std::atomic<bool> is_skipped_ = false;
    std::atomic<uint32_t> timeout_ms_ { 100 };
    std::atomic<uint32_t> last_feed_cycle_ { 0 };
};

class Daemon : public utility::Immovable {
public:
    static Daemon* handler(bsp::watchdog::Watchdog* wdt=nullptr);

    Service* register_service(const char* name, std::size_t name_len, uint32_t timeout_ms = 100);
    bool run();
    [[nodiscard]] uint32_t run_period_ms() const;

private:
    Daemon();

    ~Daemon() = default;
    bsp::watchdog::Watchdog* wdt_ = nullptr;
    static Daemon instance_;
    std::array<Service, MAX_SERVICE_NUM> services_ = {};
    std::atomic<std::size_t> service_num_ = 0;

    struct k_mutex register_lock_;
};
}
