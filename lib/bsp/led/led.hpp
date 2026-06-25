#pragma once

#include "utility/immovable.hpp"
#include "utility/lazy.hpp"
#include <zephyr/device.h>
#include <zephyr/drivers/gpio.h>

namespace bsp::led {
class Led : public utility::Immovable {
public:
    using Lazy = utility::Lazy<Led, struct gpio_dt_spec>;
    explicit Led(const struct gpio_dt_spec dev);

    void on();
    void off();
    void toggle();

private:
    struct gpio_dt_spec dev_;
};
}