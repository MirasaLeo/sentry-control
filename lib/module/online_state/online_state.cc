#include "online_state.hpp"

namespace module::online_state {
void OnlineState::set_online()
{
    online.store(true);
    detect_times.store(0);
}

bool OnlineState::is_online()
{
    return online.load();
}

[[nodiscard("Determine whether the device is offline")]] bool OnlineState::detect_offline()
{
    if (online.load()) {
        detect_times.fetch_add(1);
        if (detect_times.load() >= ONLINE_DETECT_TIMES) {
            online.store(false);
            detect_times.store(0);
            return true;
        }
    } else {
        return true;
    }

    return false;
}
}