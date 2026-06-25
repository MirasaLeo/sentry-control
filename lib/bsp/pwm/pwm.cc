#include "pwm.hpp"
#include "utility/user_assert.hpp"
#include "zephyr/drivers/pwm.h"

namespace bsp::pwm {

PWM::PWM(const pwm_dt_spec dev, uint32_t default_period_ns, uint32_t initial_pulse_ns)
    : dev_(dev)
    , period_ns_(default_period_ns)
    , current_pulse_ns_(initial_pulse_ns)
{
    assert_always(pwm_is_ready_dt(&dev_));
    assert_always(set_pulse_ns(initial_pulse_ns) == 0);
}

int PWM::set_period_ns(uint32_t period_ns)
{
    period_ns_ = period_ns;

    if (current_pulse_ns_ > period_ns_) {
        current_pulse_ns_ = period_ns_;
    }

    return pwm_set_dt(&this->dev_, period_ns_, current_pulse_ns_);
}

int PWM::set_pulse_ns(uint32_t pulse_ns)
{
    if (pulse_ns > period_ns_) {
        pulse_ns = period_ns_;
    }

    current_pulse_ns_ = pulse_ns;

    return pwm_set_dt(&this->dev_, period_ns_, pulse_ns);
}

int PWM::set_duty_cycle_percent(float percent)
{
    if (percent <= 0.0f) {
        return set_pulse_ns(0);
    }
    if (percent >= 100.0f) {
        return set_pulse_ns(period_ns_);
    }

    uint32_t pulse = static_cast<uint32_t>((percent / 100.0f) * static_cast<float>(period_ns_));
    return set_pulse_ns(pulse);
}

}
