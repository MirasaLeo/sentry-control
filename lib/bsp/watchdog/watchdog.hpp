#pragma once

#include "utility/immovable.hpp"
#include "utility/lazy.hpp"
#include "zephyr/drivers/watchdog.h"

namespace bsp::watchdog {
class Watchdog : public utility::Immovable {
public:
    using Lazy = utility::Lazy<Watchdog, const struct device*, uint32_t, uint32_t>;
    Watchdog(const struct device* dev, uint32_t max_timeout_ms, uint32_t min_timeout_ms);

    void feed();

    void start();

    [[nodiscard]] uint32_t max_timeout_ms() const { return max_timeout_ms_; }
    [[nodiscard]] uint32_t min_timeout_ms() const { return min_timeout_ms_; }

private:
    const struct device* dev_;
    int wdt_channel_id_ = -1;
    uint32_t max_timeout_ms_ = 0;
    uint32_t min_timeout_ms_ = 0;
};
}
