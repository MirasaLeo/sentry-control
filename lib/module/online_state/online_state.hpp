#pragma once

#include <atomic>
#include <cstdint>
namespace module::online_state {
constexpr int32_t ONLINE_DETECT_TIMES = 250;
class OnlineState {
public:
    OnlineState() = default;

    void set_online();

    bool is_online();

    [[nodiscard("Determine whether the device is offline")]] bool detect_offline();

protected:
    std::atomic<bool> online = false;
    std::atomic<int32_t> detect_times = 0;
};
}