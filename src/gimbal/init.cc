#include "bsp/dma/dma.hpp"
#include "debug/shell/shell.hpp"
#include "main.hpp"
#include "module/can_manager/can_manager.hpp"
#include "module/daemon/daemon.hpp"
#include "app/imu/imu.hpp"
#include "utility/portable_init.hpp"

#if !CONFIG_SHELL
#include "debug/vofa_plus/vofa_plus.hpp"
#endif

namespace bsp::dma {
static void dma_init()
{
    bsp::dma::DMAManager::getInstance().init(CONFIG_DMA_POOL_SIZE);
}
REGISTER_INIT(dma_init, dma_init, INIT_PRIO_FIRST);
}

namespace bsp::can {
REGISTER_INIT(can1_init, can1.init, INIT_PRIO_FIFTH);
REGISTER_INIT(can2_init, can2.init, INIT_PRIO_FIFTH);

#if DT_NODE_HAS_STATUS(DT_ALIAS(user_can3), okay)
REGISTER_INIT(can3_init, can3.init, INIT_PRIO_FIFTH);
#endif
}

namespace bsp::led {
REGISTER_INIT(led_on_board_init, led_on_board.init, INIT_PRIO_FIFTH);
}

namespace bsp::pwm {
REGISTER_INIT(pwm_heater_init, pwm_heater.init, INIT_PRIO_FIFTH);
REGISTER_INIT(pwm_buzzer_init, pwm_buzzer.init, INIT_PRIO_FIFTH);
}

namespace bsp::uart {
REGISTER_INIT(uart1_init, uart1.init, INIT_PRIO_FIFTH);
REGISTER_INIT(uart_sbus_init, uart_sbus.init, INIT_PRIO_FIFTH);

#if !CONFIG_SHELL
REGISTER_INIT(uart9_init, uart9.init, INIT_PRIO_FIFTH);
#endif
}

namespace bsp::usb {
#if DT_NUM_INST_STATUS_OKAY(zephyr_cdc_acm_uart) > 0
REGISTER_INIT(cdc0_init, cdc0.init, INIT_PRIO_FIFTH);
#endif

#if DT_NUM_INST_STATUS_OKAY(zephyr_cdc_acm_uart) > 1
REGISTER_INIT(cdc1_init, cdc1.init, INIT_PRIO_FIFTH);
#endif
}

namespace bsp::watchdog {
REGISTER_INIT(wdt_init, wdt.init, INIT_PRIO_FIFTH);
}

namespace {
static void can_manager_init()
{
#if DT_NODE_HAS_STATUS(DT_ALIAS(user_can3), okay)
    module::can_manager::CanManager::handle(bsp::can::can1.get(),
        bsp::can::can2.get(), bsp::can::can3.get());
#else
    module::can_manager::CanManager::handle(bsp::can::can1.get(),
        bsp::can::can2.get());
#endif
}

static void imu_init()
{
    thread::imu::INS::handler(DEVICE_DT_GET(DT_NODELABEL(bmi088_accel)), DEVICE_DT_GET(DT_NODELABEL(bmi088_gyro)), bsp::pwm::pwm_heater.get());
}

static void daemon_init()
{
    module::daemon::Daemon::handler(bsp::watchdog::wdt.get());
}

#if !CONFIG_SHELL
static void vofa_init()
{
    debug::vofa_plus::VofaPlus::handler([](const uint8_t* data, size_t len) -> int { return bsp::uart::uart9->uart_send(data, len); },
        [](uint8_t* data, size_t len) -> size_t {
            return bsp::uart::uart9->pop_data(data, len);
        },
        [](uint8_t* data, size_t len) -> size_t {
            return bsp::uart::uart9->peek_data(data, len);
        });
}
#endif

REGISTER_INIT(can_manager_init, can_manager_init, INIT_PRIO_LAST);
REGISTER_INIT(imu_init, imu_init, INIT_PRIO_LAST);
REGISTER_INIT(daemon_init, daemon_init, INIT_PRIO_LAST);

#if CONFIG_SHELL
REGISTER_INIT(shell_init, debug::shell::shell_init, INIT_PRIO_LAST);
#else
REGISTER_INIT(vofa_init, vofa_init, INIT_PRIO_LAST);
#endif
}
