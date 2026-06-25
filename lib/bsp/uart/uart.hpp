#pragma once

#include <atomic>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <cstring>

#include "utility/lazy.hpp"
#include "utility/ring_buffer.hpp"
#include "zephyr/device.h"
#include "zephyr/drivers/uart.h"
#include "zephyr/kernel.h"

namespace bsp::uart {
constexpr std::size_t RING_BUF_SIZE = 256;

class UART {
public:
    using RxTap = void (*)(const uint8_t* data, size_t len, void* user_data);

    utility::RingBuffer<std::uint8_t, RING_BUF_SIZE> rx_ring_buf;
    utility::RingBuffer<std::uint8_t, RING_BUF_SIZE> tx_ring_buf;
    std::size_t tx_buf_size_ = 0;
    std::size_t rx_buf_size_ = 0;

    struct uart_cfg {
        bool use_config = false;
        uart_config config = {};
        std::size_t tx_buf_size = 64;
        std::size_t rx_buf_size = 64;
        std::uint32_t rx_timeout_us = 0;
        bool auto_cal_rx_timeout = true;
    };

    /**
     * @brief 计算超时时间
     * @param char_cnt 空闲字符数
     */
    static uint32_t calculate_rx_timeout(uint32_t baudrate, uint8_t char_cnt)
    {
        if (baudrate == 0)
            return 10000; // 默认 10ms
        if (char_cnt == 0)
            char_cnt = 4; // 默认 4 个字符宽度

        // 10 bits per char (8N1)
        uint64_t total_us = (uint64_t)1000000 * 10 * char_cnt / baudrate;

        // 最小给 100us
        return (total_us < 100) ? 100 : (uint32_t)total_us;
    }

    inline std::size_t ring_buf_readable_size() const { return rx_ring_buf.readable(); }

    using Lazy = utility::Lazy<UART, const device*, uart_cfg>;

    UART(const device* uart_dev, uart_cfg config);

    int uart_send(const uint8_t* data, size_t len);
    void print(const char* format, ...);
    std::size_t pop_data(uint8_t* data, size_t len);
    std::size_t peek_data(uint8_t* data, size_t len);
    void set_rx_callback(RxTap callback, void* user_data = nullptr);

private:
    const device* uart_dev_ = nullptr;

    std::uint8_t* tx_buf_ = nullptr;
    std::uint8_t* rx_buf_[2] = { nullptr, nullptr };

    std::uint32_t rx_timeout_us_ = 0;

    std::atomic<bool> which_rx_buf_ = false;
    std::atomic<bool> tx_busy_ = false;

    struct k_mutex tx_mutex_;

    struct k_work rx_recovery_work;
    std::atomic<bool> is_recovering_ = false;

    std::atomic<RxTap> rx_callback_ {};
    std::atomic<void*> rx_callback_user_data_ {};

    static void uart_async_callback(const struct device* dev, struct uart_event* evt, void* user_data);
    static void rx_callback_work_handler(struct k_work* work);
    static void rx_recovery_handler(struct k_work* work);

    void process_tx();
};
}
