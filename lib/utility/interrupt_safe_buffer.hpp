#pragma once

#include "immovable.hpp"
#include "user_assert.hpp"
#include <algorithm>
#include <atomic>
#include <bit>
#include <cstddef>

namespace utility {
class InterruptSafeBuffer final : Immovable {
private:
    static constexpr size_t batch_size = 64;
    static constexpr size_t batch_count = 8;
    static_assert(std::has_single_bit(batch_count), "Batch count must be a power of 2");
    static constexpr size_t mask = batch_count - 1;
    static constexpr uint8_t temp_max_count = 3;

    struct Batch {
        std::byte* allocate(size_t size)
        {
            if (size > batch_size)
                return nullptr;

            auto written_size_local = written_size.load(std::memory_order::relaxed);

            if (batch_size - written_size_local >= size && written_size.compare_exchange_strong(written_size_local, written_size_local + size, std::memory_order_acq_rel, std::memory_order_relaxed)) {
                return data + written_size_local;
            }

            return nullptr;
        }

        std::atomic<size_t> written_size = 0;
        alignas(size_t) std::byte data[batch_size] {};
    };

    std::atomic<size_t> in_ { 1 }, out_ { 0 };
    Batch batches_[batch_count];

private:
    /**
     * @brief pop队列
     *
     * @return Batch* pop出来的批次
     */
    Batch* pop_batch()
    {
        auto in = in_.load(std::memory_order::relaxed);
        auto out = out_.load(std::memory_order::relaxed);

        auto readable = in - out;
        if (!readable)
            return nullptr;
        auto& batch = batches_[out & mask];
        if (batch.written_size.load(std::memory_order::relaxed) <= 1)
            return nullptr;

        std::atomic_signal_fence(std::memory_order_release);
        out_.store(out + 1, std::memory_order::relaxed);

        return &batch;
    }

    void clear()
    {
        auto in = in_.load(std::memory_order::relaxed);
        auto out = out_.load(std::memory_order::relaxed);

        auto readable = in - out;
        if (!readable)
            return;

        auto offset = out & mask;
        auto slice = std::min(readable, batch_count - offset);

        for (size_t i = 0; i < slice; i++)
            batches_[offset + i].written_size.store(1, std::memory_order::relaxed);
        for (size_t i = 0; i < readable - slice; i++)
            batches_[i].written_size.store(1, std::memory_order::relaxed);

        std::atomic_signal_fence(std::memory_order_release);
        out_.store(in, std::memory_order::relaxed);
    }

public:
    constexpr InterruptSafeBuffer()
    {
        for (auto& batch : batches_) {
            std::byte* start_of_packet = batch.allocate(1);
            assert_always(start_of_packet);
            *start_of_packet = std::byte { 0xAE };
        }
    };

    std::byte* allocate(size_t size)
    {
        if (size >= batch_size)
            return nullptr;

        auto out = out_.load(std::memory_order::relaxed);

        for (uint8_t temp_count = 0; temp_count < temp_max_count; temp_count++) {
            auto in = in_.load(std::memory_order::relaxed);

            auto readable = in - out;
            if (readable) {
                if (auto result = batches_[(in - 1) & mask].allocate(size))
                    return result;
            }

            auto writeable = batch_count - readable - 1;
            if (!writeable) {
                return nullptr;
            }

            in_.compare_exchange_weak(in, in + 1,
                std::memory_order_acq_rel,
                std::memory_order_acquire);
        }
        return nullptr;
    }
    friend class Cdc;
};
}