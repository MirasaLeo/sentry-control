#include "watchdog.hpp"

namespace bsp::watchdog {
Watchdog::Watchdog(const struct device* dev, uint32_t max_timeout_ms, uint32_t min_timeout_ms)
    : dev_(dev)
    , max_timeout_ms_(max_timeout_ms)
    , min_timeout_ms_(min_timeout_ms)
{
    assert_always(device_is_ready(dev_));

    struct wdt_timeout_cfg wdt_config_ = {
        .window = {
            .min = min_timeout_ms,
            .max = max_timeout_ms,
        },
        .callback = nullptr,
        .flags = WDT_FLAG_RESET_SOC
    };

    wdt_channel_id_ = wdt_install_timeout(dev_, &wdt_config_);
    assert_always(wdt_channel_id_ >= 0);
}

void Watchdog::feed()
{
    if (wdt_channel_id_ >= 0) {
        wdt_feed(dev_, wdt_channel_id_);
    }
}

void Watchdog::start()
{
    assert_always(wdt_setup(dev_, WDT_OPT_PAUSE_HALTED_BY_DBG) == 0);
    feed();
}
}
