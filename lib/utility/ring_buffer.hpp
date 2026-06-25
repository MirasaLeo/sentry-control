#pragma once

#include <cstddef>

#include <algorithm>
#include <atomic>
#include <bit>
#include <cstring>
#include <new>
#include <type_traits>
#include <utility>

namespace utility {
static_assert(std::atomic<size_t>::is_always_lock_free,
    "This platform does not support hardware lock-free atomics");

template <typename T, size_t max_size>
    requires(std::has_single_bit(max_size) && std::is_trivially_copyable_v<T>)
class RingBuffer {
public:
    constexpr RingBuffer() = default;

    ~RingBuffer() { clear(); }

    /*!
     * \brief Check how many elements can be read from the buffer
     * \return Number of elements that can be read
     */
    size_t readable() const
    {
        return in_.load(std::memory_order_acquire) - out_.load(std::memory_order_acquire);
    }

    /*!
     * \brief Check how many elements can be written into the buffer
     * \return Number of free slots that can be be written
     */
    size_t writable() const { return max_size - readable(); }

    template <typename F>
        requires requires(F f, std::byte* storage) { f(storage); }
    size_t emplace_back_multi(F construct_functor, size_t count = max_size)
    {
        auto out = out_.load(std::memory_order_acquire);

        auto in = in_.load(std::memory_order::relaxed);

        auto avail = max_size - (in - out);

        if (count > avail)
            count = avail;
        if (!count)
            return 0;

        auto offset = in & mask;
        auto slice = std::min(count, max_size - offset);

        for (size_t i = 0; i < slice; i++)
            construct_functor(storage_ + (offset + i) * sizeof(T));
        for (size_t i = 0; i < count - slice; i++)
            construct_functor(storage_ + i * sizeof(T));

        in_.store(in + count, std::memory_order_release);

        return count;
    }

    template <typename... Args>
    bool emplace_back(Args&&... args)
    {
        return emplace_back_multi(
            [&](std::byte* storage) { new (storage) T { std::forward<Args>(args)... }; }, 1);
    }

    std::size_t emplace_back_array(T* data, std::size_t count)
    {
        auto out = out_.load(std::memory_order_acquire);

        auto in = in_.load(std::memory_order::relaxed);

        auto avail = max_size - (in - out);

        if (count > avail)
            count = avail;
        if (!count)
            return 0;

        auto offset = in & mask;
        auto slice = std::min(count, max_size - offset);

        std::memcpy(storage_ + offset * sizeof(T), data, slice * sizeof(T));
        if (count > slice)
            std::memcpy(storage_, data + slice, (count - slice) * sizeof(T));

        in_.store(in + count, std::memory_order_release);

        return count;
    }

    template <typename F>
        requires requires(F f, T t) { f(std::move(t)); }
    size_t pop_front_multi(F callback_functor, size_t count = max_size)
    {
        auto in = in_.load(std::memory_order_acquire);

        auto out = out_.load(std::memory_order::relaxed);

        auto readable = in - out;
        if (count > readable)
            count = readable;
        if (!count)
            return 0;

        auto offset = out & mask;
        auto slice = std::min(count, max_size - offset);

        auto process = [&callback_functor](std::byte* storage) {
            auto& element = *std::launder(reinterpret_cast<T*>(storage));
            callback_functor(std::move(element));
            std::destroy_at(&element);
        };
        for (size_t i = 0; i < slice; i++)
            process(storage_ + (offset + i) * sizeof(T));
        for (size_t i = 0; i < count - slice; i++)
            process(storage_ + i * sizeof(T));

        out_.store(out + count, std::memory_order_release);

        return count;
    }

    template <typename F>
        requires requires(F f, T t) { f(std::move(t)); }
    bool pop_front(F&& callback_functor)
    {
        return pop_front_multi(std::forward<F>(callback_functor), 1);
    }

    template <typename F>
        requires requires(F f, T t) { f(t); }
    std::size_t peek_front_multi(F callback_functor, size_t count = max_size)
    {
        auto in = in_.load(std::memory_order_acquire);
        auto out = out_.load(std::memory_order::relaxed);

        auto readable = in - out;
        if (count > readable)
            count = readable;
        if (!count)
            return 0;

        auto offset = out & mask;
        auto slice = std::min(count, max_size - offset);

        auto process = [&callback_functor](std::byte* storage) {
            auto& element = *std::launder(reinterpret_cast<T*>(storage));
            callback_functor(element);
        };
        for (size_t i = 0; i < slice; i++)
            process(storage_ + (offset + i) * sizeof(T));
        for (size_t i = 0; i < count - slice; i++)
            process(storage_ + i * sizeof(T));

        return count;
    }

    template <typename F>
        requires requires(F f, T t) { f(t); }
    void peek_front(F&& callback_functor)
    {
        peek_front_multi(std::forward<F>(callback_functor), 1);
    }

    /*!
     * \brief Clear buffer
     * \return Number of elements that be erased
     */
    size_t clear()
    {
        return pop_front_multi([](T&&) { });
    }

private:
    static constexpr size_t mask = max_size - 1;

    alignas(64) std::atomic<size_t> in_ { 0 };
    alignas(64) std::atomic<size_t> out_ { 0 };
    alignas(T) std::byte storage_[max_size * sizeof(T)] { };
};

/**
 * @brief 特例化版本，适用于容量为1的情况，始终可写，使其保持最新的元素可读
 *
 * @tparam T 元素类型，必须是平凡可拷贝类型
 */
template <typename T>
    requires(std::is_trivially_copyable_v<T>)
class RingBuffer<T, 1> {
public:
    constexpr RingBuffer() = default;

    ~RingBuffer() { clear(); }

    size_t readable() const
    {
        if (front_valid_.load(std::memory_order_relaxed)) {
            return 1;
        }

        return state_dirty(middle_state_.load(std::memory_order_acquire)) ? 1 : 0;
    }

    size_t writable() const { return 1; }

    template <typename F>
        requires requires(F f, std::byte* storage) { f(storage); }
    size_t emplace_back_multi(F construct_functor, size_t count = 1)
    {
        if (!count)
            return 0;

        alignas(T) std::byte dummy[sizeof(T)];
        for (size_t i = 0; i < count - 1; i++) {
            construct_functor(dummy);
        }
        construct_functor(storage_ + back_index_ * sizeof(T));

        auto middle = middle_state_.exchange(pack_state(back_index_, true), std::memory_order_acq_rel);
        back_index_ = state_index(middle);
        return count;
    }

    template <typename... Args>
    bool emplace_back(Args&&... args)
    {
        new (storage_ + back_index_ * sizeof(T)) T { std::forward<Args>(args)... };

        auto middle = middle_state_.exchange(pack_state(back_index_, true), std::memory_order_acq_rel);
        back_index_ = state_index(middle);
        return true;
    }

    std::size_t emplace_back_array(T* data, std::size_t count)
    {
        if (!count)
            return 0;

        std::memcpy(storage_ + back_index_ * sizeof(T), data + count - 1, sizeof(T));

        auto middle = middle_state_.exchange(pack_state(back_index_, true), std::memory_order_acq_rel);
        back_index_ = state_index(middle);
        return count;
    }

    template <typename F>
        requires requires(F f, T t) { f(std::move(t)); }
    size_t pop_front_multi(F callback_functor, size_t count = 1)
    {
        if (!count || !promote_latest_to_front())
            return 0;

        auto& element = *std::launder(reinterpret_cast<T*>(storage_ + front_index_ * sizeof(T)));
        callback_functor(std::move(element));

        front_valid_.store(false, std::memory_order_relaxed);
        return 1;
    }

    template <typename F>
        requires requires(F f, T t) { f(std::move(t)); }
    bool pop_front(F&& callback_functor)
    {
        return pop_front_multi(std::forward<F>(callback_functor), 1);
    }

    template <typename F>
        requires requires(F f, T t) { f(t); }
    std::size_t peek_front_multi(F callback_functor, size_t count = 1)
    {
        if (!count || !promote_latest_to_front())
            return 0;

        auto& element = *std::launder(reinterpret_cast<T*>(storage_ + front_index_ * sizeof(T)));

        callback_functor(element);

        return 1;
    }

    template <typename F>
        requires requires(F f, T t) { f(t); }
    void peek_front(F&& callback_functor)
    {
        peek_front_multi(std::forward<F>(callback_functor), 1);
    }

    size_t clear()
    {
        auto had_data = readable();
        front_valid_.store(false, std::memory_order_relaxed);

        auto middle = middle_state_.load(std::memory_order_relaxed);
        if (state_dirty(middle)) {
            middle_state_.compare_exchange_strong(middle, pack_state(state_index(middle), false), std::memory_order_relaxed);
        }
        return had_data ? 1 : 0;
    }

private:
    static constexpr size_t kDirtyBit = size_t { 1 } << (sizeof(size_t) * 8 - 1);

    static constexpr size_t pack_state(size_t index, bool dirty)
    {
        return index | (dirty ? kDirtyBit : 0);
    }

    static constexpr size_t state_index(size_t state)
    {
        return state & ~kDirtyBit;
    }

    static constexpr bool state_dirty(size_t state)
    {
        return (state & kDirtyBit) != 0;
    }

    bool promote_latest_to_front()
    {
        auto middle = middle_state_.load(std::memory_order_acquire);
        if (state_dirty(middle)) {
            middle = middle_state_.exchange(pack_state(front_index_, false), std::memory_order_acq_rel);
            if (state_dirty(middle)) {
                front_index_ = state_index(middle);
                front_valid_.store(true, std::memory_order_relaxed);
            }
        }
        return front_valid_.load(std::memory_order_relaxed);
    }

    alignas(64) std::atomic<size_t> middle_state_ { pack_state(1, false) };

    alignas(64) size_t back_index_ = 2;

    alignas(64) std::atomic<bool> front_valid_ { false };
    size_t front_index_ = 0;
    alignas(T) std::byte storage_[3 * sizeof(T)] { };
};
}
