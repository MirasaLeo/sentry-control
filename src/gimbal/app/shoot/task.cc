#include "app/shoot/shoot.hpp"
#include "debug/shell/shell.hpp"
#include "task_generated.hpp"

namespace {
static app::shoot::Shoot shoot_app;
}

void generated::task::TaskHooks<generated::task::shoot_task_tag>::loop(
    const generated::task::LoopContext& context)
{
    if (context.daemon_service != nullptr) {
        context.daemon_service->feed();
    }

#if CONFIG_SHELL_PARAM_DEBUG_MODE
    if (k_sem_take(&debug::shell::shoot_shell_param_change_sem, K_NO_WAIT) == 0) {
        shoot_app.param_update();
    }
#endif

    shoot_app.shoot_controller(context.dt_s);
}
