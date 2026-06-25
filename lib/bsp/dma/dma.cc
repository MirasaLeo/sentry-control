#include "dma.hpp"
#include <cstdint>
#include <zephyr/kernel.h>

namespace bsp::dma {
#ifdef CONFIG_DMA_MALLOC
alignas(32) std::byte DMAManager::dma_pool_[DMA_DEFAULT_SIZE];
#endif

DMAManager& DMAManager::getInstance()
{
    static DMAManager instance;

    return instance;
}

bool DMAManager::init(std::size_t pool_size)
{
    if (initialized_.load(std::memory_order_acquire)) {
        return pool_size == pool_size_.load(std::memory_order_relaxed);
    }

    if (pool_size == 0) {
        return false;
    }

#ifdef CONFIG_DMA_MALLOC
    if (pool_size > DMA_DEFAULT_SIZE) {
        return false;
    }

    dma_pool_ptr_ = dma_pool_;
#else
    constexpr std::size_t required_alignment = 32;
    if (pool_size > (SIZE_MAX - (required_alignment - 1))) {
        return false;
    }

    auto* raw_ptr = static_cast<std::byte*>(k_malloc(pool_size + (required_alignment - 1)));
    if (!raw_ptr) {
        return false;
    }

    const auto raw_addr = reinterpret_cast<std::uintptr_t>(raw_ptr);
    const auto aligned_addr = (raw_addr + required_alignment - 1) & ~(required_alignment - 1);
    dma_pool_raw_ptr_ = raw_ptr;
    dma_pool_ptr_ = reinterpret_cast<std::byte*>(aligned_addr);
#endif

    pool_size_.store(pool_size, std::memory_order_relaxed);
    m_pool_offset.store(0, std::memory_order_release);
    initialized_.store(true, std::memory_order_release);
    return true;
}

std::byte* DMAManager::allocate(std::size_t size, std::size_t alignment)
{
    if (!initialized_.load(std::memory_order_acquire)) {
        if (!init(DMA_DEFAULT_SIZE)) {
            return nullptr;
        }
    }

    if (alignment == 0 || (alignment & (alignment - 1)) != 0) {
        return nullptr;
    }

    const std::size_t pool_size = pool_size_.load(std::memory_order_relaxed);
    if (!dma_pool_ptr_ || pool_size == 0) {
        return nullptr;
    }

    std::size_t current_offset = m_pool_offset.load(std::memory_order_relaxed);
    std::size_t padding = 0;
    std::size_t new_offset = 0;
    std::uintptr_t base_addr = reinterpret_cast<std::uintptr_t>(dma_pool_ptr_);
    std::uintptr_t current_ptr_val = 0;

    do {
        current_ptr_val = base_addr + current_offset;

        std::uintptr_t aligned_ptr_val = (current_ptr_val + alignment - 1) & ~(alignment - 1);
        padding = aligned_ptr_val - current_ptr_val;

        if (current_offset > pool_size || padding > (pool_size - current_offset)) {
            return nullptr;
        }
        if (size > (pool_size - current_offset - padding)) {
            return nullptr;
        }
        new_offset = current_offset + padding + size;
    } while (!m_pool_offset.compare_exchange_weak(
        current_offset,
        new_offset,
        std::memory_order_release,
        std::memory_order_relaxed));

    return dma_pool_ptr_ + current_offset + padding;
}

[[maybe_unused]] void DMAManager::reset()
{
    m_pool_offset.store(0, std::memory_order_release);
}
}
