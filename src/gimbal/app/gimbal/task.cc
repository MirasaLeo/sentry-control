#include "app/gimbal/gimbal.hpp"
#include "debug/shell/shell.hpp"
#include "task_generated.hpp"
#include "zephyr/kernel.h"

static app::gimbal::Gimbal gimbal_;

void generated::task::TaskHooks<generated::task::gimbal_task_tag>::loop(
    const generated::task::LoopContext& context)
{
    if (context.daemon_service != nullptr) {
        context.daemon_service->feed();
    }

#if CONFIG_SHELL_PARAM_DEBUG_MODE
    if (k_sem_take(&debug::shell::gimbal_shell_param_change_sem, K_NO_WAIT) == 0) {
        gimbal_.param_update();
    }
#endif

    gimbal_.gimbal_controller(context.dt_s);
}
