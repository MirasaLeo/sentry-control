#include "app/board/board.hpp"
#include "task_generated.hpp"

namespace {
static app::board::Board board_app;
}

void generated::task::TaskHooks<generated::task::board_task_tag>::loop(
    const generated::task::LoopContext& context)
{
    if (context.daemon_service != nullptr) {
        context.daemon_service->feed();
    }

    board_app.run();
}
