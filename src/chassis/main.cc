#include "main.hpp"
#include "bsp/pwm/pwm.hpp"
#include "bsp/watchdog/watchdog.hpp"
#include "can_generated.hpp"
#include "module/daemon/daemon.hpp"
#include "task_generated.hpp"
#include "utility/user_assert.hpp"
#include "zephyr/sys/printk.h"

void iwdg_start();

int main()
{
    init_generated_motor_publishers();
    iwdg_start();
    all_tasks_start();
    return 0;
}

static struct k_timer iwdg_timer_;
static void iwdg_timer_expiry_fn(struct k_timer* timer_id)
{
    static bool first_run = true;
    if (first_run) {
        first_run = false;
        bsp::watchdog::wdt->start();
    }
    auto* daemon = module::daemon::Daemon::handler();
    assert_always(daemon != nullptr);
    daemon->run();
}

void iwdg_start()
{
    auto* daemon = module::daemon::Daemon::handler();
    assert_always(daemon != nullptr);

    const uint32_t run_period_ms = daemon->run_period_ms();
    assert_always(run_period_ms > 0U);

    k_timer_init(&iwdg_timer_, iwdg_timer_expiry_fn, NULL);
    k_timer_start(&iwdg_timer_, K_MSEC(run_period_ms), K_MSEC(run_period_ms));

    printk("iwdg start done\n");
}

void safe_mode()
{
    printk("enter safe mode\n");
    if (bsp::pwm::pwm_heater) {
        bsp::pwm::pwm_heater->set_duty_cycle_percent(0);
    }
    if (bsp::pwm::pwm_buzzer) {
        bsp::pwm::pwm_buzzer->set_duty_cycle_percent(50);
        k_busy_wait(1000000);
        bsp::pwm::pwm_buzzer->set_duty_cycle_percent(0);
    }
}
