#include "app/hardware/hardware.hpp"
#include "task_generated.hpp"
#include "utility/user_assert.hpp"

void generated::task::TaskHooks<generated::task::hardware_task_tag>::loop(
    const generated::task::LoopContext& context)
{
    auto can_manager = module::can_manager::CanManager::handle();
    assert_always(can_manager);
    auto& hardware_control = app::hardware::HardwareControl::instance(can_manager);

    if (context.daemon_service != nullptr) {
        context.daemon_service->feed();
    }

    hardware_control.run();
}
