#pragma once

#include "bsp/can/can.hpp"
#include "bsp/led/led.hpp"
#include "bsp/pwm/pwm.hpp"
#include "bsp/uart/uart.hpp"
#include "bsp/usb/cdc.hpp"
#include "bsp/watchdog/watchdog.hpp"

namespace bsp::can {
#define BSP_CAN_DT_INIT(alias)                                                                          \
    {                                                                                                   \
        DEVICE_DT_GET(DT_ALIAS(alias)),                                                                 \
            DT_PROP(DT_ALIAS(alias), bitrate),                                                          \
            DT_PROP_OR(DT_ALIAS(alias), sample_point, 0),                                               \
            DT_PROP_OR(DT_ALIAS(alias), bitrate_data, 0),                                               \
            DT_PROP_OR(DT_ALIAS(alias), sample_point_data, 0)                                           \
    }

inline constinit CAN::LazyTiming can1 BSP_CAN_DT_INIT(user_can1);
inline constinit CAN::LazyTiming can2 BSP_CAN_DT_INIT(user_can2);

#if DT_NODE_HAS_STATUS(DT_ALIAS(user_can3), okay)
inline constinit CAN::LazyTiming can3 BSP_CAN_DT_INIT(user_can3);
#endif
#undef BSP_CAN_DT_INIT
}

namespace bsp::led {
inline gpio_dt_spec led0 = GPIO_DT_SPEC_GET(DT_ALIAS(led0), gpios);
inline Led::Lazy led_on_board(led0);
}

namespace bsp::pwm {
inline static const pwm_dt_spec pwm_heat_spec = PWM_DT_SPEC_GET(DT_ALIAS(imu_heat));
inline PWM::Lazy pwm_heater(pwm_heat_spec, 2000000, 0);

inline const pwm_dt_spec pwm_led_spec = PWM_DT_SPEC_GET(DT_ALIAS(buzzer));
inline PWM::Lazy pwm_buzzer(pwm_led_spec, 2000000, 0);
}

namespace bsp::uart {
inline constinit UART::Lazy uart1 { DEVICE_DT_GET(DT_NODELABEL(usart1)), UART::uart_cfg { .use_config = false, .tx_buf_size = 64, .rx_buf_size = 64, .rx_timeout_us = 0, .auto_cal_rx_timeout = false } };

inline constinit UART::Lazy uart_sbus { DEVICE_DT_GET(DT_NODELABEL(uart5)), UART::uart_cfg { .use_config = false, .tx_buf_size = 25, .rx_buf_size = 25, .rx_timeout_us = 0, .auto_cal_rx_timeout = false } };

#if !CONFIG_SHELL
inline constinit UART::Lazy uart9 { DEVICE_DT_GET(DT_NODELABEL(uart9)), UART::uart_cfg { .use_config = false, .tx_buf_size = 64, .rx_buf_size = 64, .rx_timeout_us = 0, .auto_cal_rx_timeout = false } };
#endif
}

namespace bsp::usb {
#if DT_NUM_INST_STATUS_OKAY(zephyr_cdc_acm_uart) > 0
inline constinit Cdc::Lazy cdc0 { DEVICE_DT_GET(DT_INST(0, zephyr_cdc_acm_uart)), Cdc::cdc_cfg() };
#endif

#if DT_NUM_INST_STATUS_OKAY(zephyr_cdc_acm_uart) > 1
inline constinit Cdc::Lazy cdc1 { DEVICE_DT_GET(DT_INST(1, zephyr_cdc_acm_uart)), Cdc::cdc_cfg() };
#endif
}

namespace bsp::watchdog {
inline constinit Watchdog::Lazy wdt(DEVICE_DT_GET(DT_ALIAS(watchdog)), 1000, 0);
}
