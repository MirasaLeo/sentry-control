#include "led.hpp"
#include "zephyr/drivers/gpio.h"

namespace bsp::led {
Led::Led(const struct gpio_dt_spec dev)
    : dev_(dev)
{
    assert_always(gpio_is_ready_dt(&dev_));

    assert_always(gpio_pin_configure_dt(&dev_, GPIO_OUTPUT_INACTIVE) >= 0);
}

void Led::on()
{
    gpio_pin_set_dt(&dev_, GPIO_OUTPUT_ACTIVE);
}

void Led::off()
{
    gpio_pin_set_dt(&dev_, GPIO_OUTPUT_INACTIVE);
}

void Led::toggle()
{
    gpio_pin_toggle_dt(&dev_);
}
}