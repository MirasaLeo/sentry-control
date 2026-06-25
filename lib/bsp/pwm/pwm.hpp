#pragma once

#include "utility/immovable.hpp"
#include "utility/lazy.hpp"
#include <cstdint>
#include <zephyr/device.h>
#include <zephyr/drivers/pwm.h>
#include <zephyr/kernel.h>

namespace bsp::pwm {

class PWM : private utility::Immovable {
public:
    using Lazy = utility::Lazy<PWM, pwm_dt_spec, uint32_t, uint32_t>;
    explicit PWM(const pwm_dt_spec dev, uint32_t default_period_ns = 20000000, uint32_t initial_pulse_ns = 0);

    int set_period_ns(uint32_t period_ns);
    int set_pulse_ns(uint32_t pulse_ns);
    int set_duty_cycle_percent(float percent);

    inline uint32_t period_ns() const { return period_ns_; }
    inline bool is_ready() const { return pwm_is_ready_dt(&dev_); }

private:
    const pwm_dt_spec dev_;
    uint32_t period_ns_;
    uint32_t current_pulse_ns_;
};
}