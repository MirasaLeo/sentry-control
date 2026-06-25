#include "uart.hpp"
#include "bsp/dma/dma.hpp"
#include "utility/user_assert.hpp"
#include <cstdarg>
#include <cstdio>

#ifndef CONFIG_BSP_UART_RX_CB_WORKQ_STACK_SIZE
#define CONFIG_BSP_UART_RX_CB_WORKQ_STACK_SIZE 2048
#endif

namespace bsp::uart {
UART::UART(const device* uart_dev, uart_cfg config)
    : tx_buf_size_(config.tx_buf_size)
    , rx_buf_size_(config.rx_buf_size)
    , uart_dev_(uart_dev)
    , rx_timeout_us_(config.rx_timeout_us)
{
    k_work_init(&rx_recovery_work, rx_recovery_handler);
    k_mutex_init(&tx_mutex_);

    auto& dma_mgr = bsp::dma::DMAManager::getInstance();
    tx_buf_ = dma_mgr.allocate_array<std::uint8_t>(tx_buf_size_);
    rx_buf_[0] = dma_mgr.allocate_array<std::uint8_t>(rx_buf_size_);
    rx_buf_[1] = dma_mgr.allocate_array<std::uint8_t>(rx_buf_size_);

    if (!tx_buf_ || !rx_buf_[0] || !rx_buf_[1]) {
        assert_always(false && "UART DMA buffer allocation failed");
    }

    assert_always(device_is_ready(uart_dev_));

    uint32_t current_baud = 115200;

    if (config.use_config) {
        assert_always(uart_configure(uart_dev_, &config.config) == 0);
        current_baud = config.config.baudrate;
    } else {
        struct uart_config hw_cfg;
        if (uart_config_get(uart_dev_, &hw_cfg) == 0) {
            current_baud = hw_cfg.baudrate;
        }
    }

    if (config.auto_cal_rx_timeout) {
        rx_timeout_us_ = calculate_rx_timeout(current_baud, 4);
    }

    assert_always(uart_callback_set(uart_dev_, uart_async_callback, this) == 0);
    assert_always(uart_rx_enable(uart_dev_, rx_buf_[0], rx_buf_size_, rx_timeout_us_) == 0);
}

void UART::process_tx()
{
    size_t idx = 0;
    size_t len = tx_ring_buf.pop_front_multi([&](uint8_t byte) {
        tx_buf_[idx++] = byte;
    },
        tx_buf_size_);

    if (len > 0) {
        int ret = uart_tx(uart_dev_, tx_buf_, len, SYS_FOREVER_US);
        if (ret != 0) {
            tx_busy_.store(false, std::memory_order_release);
        }
    } else {
        tx_busy_.store(false, std::memory_order_release);
        if (tx_ring_buf.readable() > 0) {
            bool expected = false;
            if (tx_busy_.compare_exchange_strong(expected, true)) {
                process_tx();
            }
        }
    }
}

int UART::uart_send(const uint8_t* data, size_t len)
{
    if (len == 0)
        return 0;

    if (k_mutex_lock(&tx_mutex_, K_MSEC(5)) != 0) {
        return -EBUSY;
    }

    tx_ring_buf.emplace_back_array((uint8_t*)data, len);

    k_mutex_unlock(&tx_mutex_);

    bool expected = false;
    if (tx_busy_.compare_exchange_strong(expected, true)) {
        process_tx();
    }

    return 0;
}

void UART::print(const char* format, ...)
{
    char temp_buf[256] = { };

    va_list args;
    va_start(args, format);
    int len = vsnprintf(temp_buf, sizeof(temp_buf), format, args);
    va_end(args);

    if (len <= 0)
        return;

    if ((size_t)len > sizeof(temp_buf))
        len = sizeof(temp_buf);

    uart_send((uint8_t*)temp_buf, len);
}

std::size_t UART::pop_data(uint8_t* data, size_t len)
{
    size_t idx = 0;
    return rx_ring_buf.pop_front_multi([&](uint8_t byte) {
        data[idx] = byte;
        ++idx;
    },
        len);
}

std::size_t UART::peek_data(uint8_t* data, size_t len)
{
    size_t idx = 0;
    return rx_ring_buf.peek_front_multi([&](uint8_t byte) {
        data[idx] = byte;
        ++idx;
    },
        len);
}

void UART::set_rx_callback(RxTap callback, void* user_data)
{
    rx_callback_.store(nullptr, std::memory_order_release);
    rx_callback_user_data_.store(user_data, std::memory_order_relaxed);
    rx_callback_.store(callback, std::memory_order_release);
}

void UART::rx_recovery_handler(struct k_work* work)
{
    UART* uart = CONTAINER_OF(work, UART, rx_recovery_work);

    k_msleep(10);

    int ret = uart_rx_enable(uart->uart_dev_,
        uart->rx_buf_[uart->which_rx_buf_],
        uart->rx_buf_size_,
        uart->rx_timeout_us_);

    if (ret == 0) {
        uart->is_recovering_.store(false);
    } else {
        k_work_submit(&uart->rx_recovery_work);
    }
}

void UART::uart_async_callback(const struct device* dev, struct uart_event* evt, void* user_data)
{
    if (!user_data)
        return;
    UART* uart = reinterpret_cast<UART*>(user_data);
    if (dev != uart->uart_dev_)
        return;

    switch (evt->type) {
    case UART_TX_DONE: {
        uart->process_tx();
    } break;

    case UART_TX_ABORTED: {
        uart->tx_busy_.store(false, std::memory_order_release);
    } break;

    case UART_RX_RDY: {
        if (evt->data.rx.len > 0) {
            if (!uart->is_recovering_.load()) {
                auto callback = uart->rx_callback_.load(std::memory_order_acquire);
                if (callback) {
                    callback(evt->data.rx.buf + evt->data.rx.offset,
                        evt->data.rx.len,
                        uart->rx_callback_user_data_.load(std::memory_order_relaxed));
                } else {
                    uart->rx_ring_buf.emplace_back_array(
                        evt->data.rx.buf + evt->data.rx.offset,
                        evt->data.rx.len);
                }
            }
        }
    } break;

    case UART_RX_BUF_REQUEST: {
        uart->which_rx_buf_ = !uart->which_rx_buf_;
        uart_rx_buf_rsp(dev, uart->rx_buf_[uart->which_rx_buf_], uart->rx_buf_size_);
    } break;

    case UART_RX_BUF_RELEASED:
        break;

    case UART_RX_DISABLED: {
        uart_rx_enable(dev, uart->rx_buf_[uart->which_rx_buf_],
            uart->rx_buf_size_, uart->rx_timeout_us_);
    } break;

    case UART_RX_STOPPED: {
        uart->is_recovering_.store(true);
        k_work_submit(&uart->rx_recovery_work);
    } break;

    default:
        break;
    }
}

}
