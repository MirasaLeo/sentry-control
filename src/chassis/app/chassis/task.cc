#include "app/chassis/chassis.hpp"
#include "debug/shell/shell.hpp"
#include "task_generated.hpp"

namespace {
static app::chassis::Chassis chassis_app;
}

void generated::task::TaskHooks<generated::task::chassis_task_tag>::loop(
    const generated::task::LoopContext& context)
{
    if (context.daemon_service != nullptr) {
        context.daemon_service->feed();
    }

#if CONFIG_SHELL_PARAM_DEBUG_MODE
    if (k_sem_take(&debug::shell::chassis_shell_param_change_sem, K_NO_WAIT) == 0) {
        chassis_app.param_update();
    }
#endif

    chassis_app.chassis_controller(context.dt_s);
}
