#include "main.hpp"
#include "app/host/host.hpp"
#include "task_generated.hpp"

static app::host::Host host_app(bsp::usb::cdc0, bsp::usb::cdc1);

void generated::task::TaskHooks<generated::task::host_task_tag>::loop(
    const generated::task::LoopContext& context)
{
    if (context.daemon_service != nullptr) {
        context.daemon_service->feed();
    }

    host_app.run();
}
