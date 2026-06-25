#include "bsp/uart/uart.hpp"
#include "vofa_plus.hpp"
#include <cstring>

namespace debug::vofa_plus {
VofaPlus VofaPlus::vofa_plus_instance_;
VofaPlus::JustFloatFrame VofaPlus::frame {};
std::atomic<bool> VofaPlus::receive_in_use_ { false };
std::atomic<bool> VofaPlus::send_in_use_ { false };
std::atomic<bool> VofaPlus::is_init_ { false };

VofaPlus* VofaPlus::handler()
{
    if (is_init_.load() == false) {
        return nullptr;
    }

    return &vofa_plus_instance_;
}

VofaPlus* VofaPlus::handler(int (*print_func)(const uint8_t* data, size_t len), std::size_t (*pop_func)(uint8_t* data, size_t len), std::size_t (*peek_func)(uint8_t* data, size_t len))
{
    if (is_init_.load()) {
        return &vofa_plus_instance_;
    }

    vofa_plus_instance_.print_func_ = print_func;
    vofa_plus_instance_.pop_func_ = pop_func;
    vofa_plus_instance_.peek_func_ = peek_func;

    receive_in_use_.store(false);
    send_in_use_.store(false);

    is_init_.store(true);

    return &vofa_plus_instance_;
}

void VofaPlus::print(const float* data, std::size_t len)
{
    if (print_func_ == nullptr) {
        return;
    }

    if (send_in_use_.exchange(true)) {
        return;
    }

    const std::size_t payload_bytes = len * sizeof(float);
    const std::size_t total_bytes = payload_bytes + sizeof(frame.tail);

    if (total_bytes > max_data_length) {
        send_in_use_.store(false);
        return;
    }

    std::memcpy(frame.send_data, data, payload_bytes);
    std::memcpy(frame.send_data + payload_bytes, frame.tail, sizeof(frame.tail));

    print_func_(frame.send_data, total_bytes);

    send_in_use_.store(false);
}

void VofaPlus::input(float* data, std::size_t len)
{
    if (pop_func_ == nullptr || peek_func_ == nullptr) {
        return;
    }

    if (receive_in_use_.exchange(true)) {
        return;
    }

    const std::size_t payload_bytes = len * sizeof(float);
    const std::size_t total_bytes = payload_bytes + sizeof(frame.tail);
    if (total_bytes > max_data_length) {
        receive_in_use_.store(false);
        return;
    }

    std::size_t received_len = peek_func_(frame.receive_data, total_bytes);
    if (received_len != total_bytes) {
        receive_in_use_.store(false);
        return;
    }

    bool tail_match = true;
    for (size_t i = 0; i < 4; i++) {
        if (frame.receive_data[payload_bytes + i] != frame.tail[i]) {
            tail_match = false;
            break;
        }
    }

    if (tail_match) {
        pop_func_(frame.receive_data, total_bytes);
        std::memcpy(data, frame.receive_data, payload_bytes);
    } else {
        uint8_t dummy;
        pop_func_(&dummy, 1);
    }

    receive_in_use_.store(false);
}
}