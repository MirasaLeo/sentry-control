#pragma once

#include "utility/immovable.hpp"
#include <atomic>
#include <cstddef>
#include <type_traits>
#include <utility>
#include <zephyr/linker/linker-defs.h>

namespace bsp::dma {

/**
 * @brief dma数据管理器 只可以分配不能释放 需要预留一块连续的内存区域用于DMA操作
 * 或者使用reset函数重置分配状态
 * 单例模式实现
 */
class DMAManager : private utility::Immovable {
#ifdef CONFIG_DMA_MALLOC
#define DMA_BUFFER Z_GENERIC_SECTION(.dma_data)
#else
#define DMA_BUFFER
#endif
private:
    inline constexpr static std::size_t DMA_DEFAULT_SIZE = CONFIG_DMA_POOL_SIZE;

#ifdef CONFIG_DMA_MALLOC
    alignas(32) static std::byte dma_pool_[DMA_DEFAULT_SIZE] DMA_BUFFER;
#endif
    std::byte* dma_pool_ptr_ = nullptr;
#ifndef CONFIG_DMA_MALLOC
    std::byte* dma_pool_raw_ptr_ = nullptr;
#endif
    std::atomic<bool> initialized_ { false };
    std::atomic<std::size_t> pool_size_ { 0 };

    std::atomic<std::size_t> m_pool_offset = 0;

    DMAManager() = default;

public:
    static DMAManager& getInstance();

    bool init(std::size_t pool_size = DMA_DEFAULT_SIZE);

    std::byte* allocate(std::size_t size, std::size_t alignment = 4);

    [[maybe_unused]] void reset();

    [[nodiscard]] std::size_t used_size() const
    {
        return m_pool_offset.load(std::memory_order_relaxed);
    }

    [[nodiscard]] std::size_t pool_size() const
    {
        return pool_size_.load(std::memory_order_relaxed);
    }

    template <typename T>
        requires(std::is_trivial_v<T>)
    [[maybe_unused]] T* allocate_array(std::size_t count)
    {
        if (count == 0) {
            return nullptr;
        }

        constexpr std::size_t align_req = alignof(T) > 32 ? alignof(T) : 32;
        void* ptr = allocate(sizeof(T) * count, align_req);
        if (!ptr) {
            return nullptr;
        }
        return reinterpret_cast<T*>(ptr);
    }

    template <typename T, typename... Args>
        requires(std::is_trivial_v<T>)
    [[maybe_unused]] T* construct(Args&&... args)
    {
        constexpr std::size_t align_req = alignof(T) > 32 ? alignof(T) : 32;
        void* ptr = allocate(sizeof(T), align_req);

        if (!ptr)
            return nullptr;

        return new (ptr) T(std::forward<Args>(args)...);
    }
};
}
