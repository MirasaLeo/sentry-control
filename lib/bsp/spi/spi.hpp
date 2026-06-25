#pragma once

#include "utility/immovable.hpp"
#include "utility/lazy.hpp"
#include "utility/user_assert.hpp"
#include <array>
#include <assert.h>
#include <cstddef>
#include <cstring>
#include <optional>
#include <zephyr/device.h>
#include <zephyr/drivers/spi.h>

namespace bsp::spi {
class SpiDevice {
protected:
    virtual void transmit_receive_callback(std::byte* rx_buffer, size_t size) = 0;
    struct spi_config cfg_;

public:
    SpiDevice(struct spi_config config);
    friend class Spi;
};

class Spi : private utility::Immovable {
public:
    using Lazy = utility::Lazy<Spi, const struct device*>;
    explicit Spi(const struct device* dev);

private:
    const struct device* dev_;
    SpiDevice* current_device_;
    struct k_poll_signal sig;

    constexpr static size_t max_transfer_size_ = 16;

    std::atomic<bool> task_created_ = false;
    alignas(4) std::byte* tx_buffer_;
    alignas(4) std::byte* rx_buffer_;
    std::array<uint8_t, max_transfer_size_> tx_size_sort_;
    std::array<uint8_t, max_transfer_size_> rx_size_sort_;
    uint8_t bufs_array_size_ = 0;
    struct spi_buf tx_bufs_[max_transfer_size_] = {};
    struct spi_buf rx_bufs_[max_transfer_size_] = {};

private:
    inline bool transmit_ok()
    {
        unsigned int signaled = 0;
        int result = 0;

        k_poll_signal_check(&sig, &signaled, &result);

        if (signaled != 0) {
            k_poll_signal_reset(&sig);
            return result == 0;
        }

        return false;
    }
    static void transmit_receive_callback(const struct device* dev, int result, void* data);

public:
    class cTransmitReceiveTask {
    public:
        std::byte* tx_buffer;

    private:
        Spi* spi_;

        explicit cTransmitReceiveTask(Spi* spi);

    public:
        cTransmitReceiveTask(const cTransmitReceiveTask&) = delete;
        cTransmitReceiveTask& operator=(const cTransmitReceiveTask&) = delete;
        cTransmitReceiveTask& operator=(cTransmitReceiveTask&& task) = delete;

        cTransmitReceiveTask(cTransmitReceiveTask&& task);

        ~cTransmitReceiveTask();

        friend class Spi;
    };

    template <std::size_t N>
    std::optional<cTransmitReceiveTask>
    create_transmit_receive_task(SpiDevice* spi_device, std::array<std::size_t, N> tx_sizes, std::array<std::size_t, N> rx_sizes)
    {
        static_assert(N > 0 && N <= max_transfer_size_, "Invalid number of transfer sizes");
        std::size_t size = 0;
        for (const auto& buf_size : tx_sizes) {
            size += buf_size;
        }
        assert_always(max_transfer_size_ >= size);
        size = 0;
        for (const auto& buf_size : rx_sizes) {
            size += buf_size;
        }
        assert_always(max_transfer_size_ >= size);

        bool expected = false;
        if (task_created_.compare_exchange_weak(expected, true)) {
            if (transmit_ok()) {
                current_device_ = spi_device;
                std::memcpy(tx_size_sort_.data(), tx_sizes.data(), N * sizeof(std::size_t));
                std::memcpy(rx_size_sort_.data(), rx_sizes.data(), N * sizeof(std::size_t));
                bufs_array_size_ = N;
                return cTransmitReceiveTask(this);
            } else {
                task_created_.store(false);
            }
        }
        return std::nullopt;
    }
};
}