#include "main.hpp"
#include "app/referee/referee.hpp"
#include "task_generated.hpp"

#include <zephyr/kernel.h>

namespace {
uint8_t referee_count = 0;
static app::referee::Referee referee_app(bsp::uart::uart1);
}

void generated::task::TaskHooks<generated::task::referee_task_tag>::loop(
    const generated::task::LoopContext& context)
{
    if (context.daemon_service != nullptr) {
        context.daemon_service->feed();
    }

    referee_app.run();

    if (referee_count++ >= 20) {
        referee_count = 0;
        referee_app.send_referee_cmd();
    }
}
