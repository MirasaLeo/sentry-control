#include "./hardware.hpp"

namespace app::hardware {

HardwareControl& HardwareControl::instance(module::can_manager::CanManager* can_manager)
{
    static HardwareControl* inst = new HardwareControl(can_manager);
    return *inst;
}

void HardwareControl::init(module::can_manager::CanManager* can_manager)
{
    if (can_manager != nullptr && can_manager_ == nullptr) {
        can_manager_ = can_manager;
        is_init_ = true;
    }
}

void HardwareControl::run()
{    
    if (!is_init_ || can_manager_ == nullptr) {
        return;
    }

    can_manager_->process_send_packets();
}
}