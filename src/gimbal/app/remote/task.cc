#include "main.hpp"
#include "app/remote/remote.hpp"
#include "task_generated.hpp"

static app::remote::Remote remote(bsp::uart::uart_sbus);

void generated::task::TaskHooks<generated::task::remote_task_tag>::loop(
    const generated::task::LoopContext& context)
{
    if (context.daemon_service != nullptr) {
        context.daemon_service->feed();
    }

    remote.run();
}
