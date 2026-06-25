#pragma once

#include "../online_state/online_state.hpp"
#include "utility/ring_buffer.hpp"
#include <cctype>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <cstring>

namespace module::remote {
template <typename ProcessedT>
class IRemote : public online_state::OnlineState {
public:
    using processed_type = ProcessedT;
    virtual ~IRemote() = default;
    virtual void sbus_to_rc(const std::byte* buf, uint8_t len) = 0;
    virtual const ProcessedT& get_processed_data() const = 0;

protected:
    utility::RingBuffer<std::byte, 256> sbus_buffer_;
};
}