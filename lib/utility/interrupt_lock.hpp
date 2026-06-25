#pragma once

#include "uncopyable.hpp"
#include <zephyr/kernel.h>

namespace utility {
class InterruptLock : Uncopyable {
public:
    InterruptLock() noexcept
        : key_(irq_lock())
        , locked_(true)
    {
    }

    ~InterruptLock() noexcept
    {
        if (locked_) {
            irq_unlock(key_);
        }
    }

    void unlock() noexcept
    {
        if (locked_) {
            irq_unlock(key_);
            locked_ = false;
        }
    }

    void lock() noexcept
    {
        if (!locked_) {
            key_ = irq_lock();
            locked_ = true;
        }
    }

private:
    unsigned int key_;
    bool locked_ = true;
};

} // namespace utility
