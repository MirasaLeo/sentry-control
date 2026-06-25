#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>

namespace debug::vofa_plus {
class VofaPlus {
public:
    static constexpr std::size_t max_data_length = 256;
    struct JustFloatFrame {
        uint8_t send_data[max_data_length];
        uint8_t receive_data[max_data_length];
        uint8_t tail[4] = { 0x00, 0x00, 0x80, 0x7f };
    };

    static VofaPlus* handler();

    static VofaPlus* handler(int (*print_func)(const uint8_t* data, size_t len), std::size_t (*pop_func)(uint8_t* data, size_t len), std::size_t (*peek_func)(uint8_t* data, size_t len));
    
    void print(const float* data, std::size_t len);
    void input(float* data, std::size_t len);

private:
    static JustFloatFrame frame;
    static VofaPlus vofa_plus_instance_;

    int (*print_func_)(const uint8_t* data, size_t len) = nullptr;
    std::size_t (*pop_func_)(uint8_t* data, size_t len) = nullptr;
    std::size_t (*peek_func_)(uint8_t* data, size_t len) = nullptr;

    static std::atomic<bool> is_init_;
    static std::atomic<bool> receive_in_use_;
    static std::atomic<bool> send_in_use_;

    VofaPlus() = default;
    ~VofaPlus() = default;
};
}
