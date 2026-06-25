#include "main.hpp"
#include "bsp/led/led.hpp"
#include "bsp/pwm/pwm.hpp"
#include "task_generated.hpp"
#include "app/imu/imu.hpp"
#include <zephyr/kernel.h>

namespace {
bool buzzer_flag = false;
bool log_initialized = false;
}

void generated::task::TaskHooks<generated::task::log_task_tag>::loop(
    const generated::task::LoopContext& context)
{
    if (!log_initialized) {
        bsp::led::led_on_board->on();
        log_initialized = true;
    }

    if (context.daemon_service != nullptr) {
        context.daemon_service->feed();
    }

    if (k_sem_take(&imu_sem_, K_NO_WAIT) == 0) {
        buzzer_flag = true;
    }

    if (buzzer_flag) {
        bsp::pwm::pwm_buzzer->set_duty_cycle_percent(50);
        buzzer_flag = false;
    } else {
        bsp::pwm::pwm_buzzer->set_duty_cycle_percent(0);
    }

    bsp::led::led_on_board->toggle();
}
