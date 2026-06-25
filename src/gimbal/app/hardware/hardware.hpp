#pragma once

#include "module/can_manager/can_manager.hpp"
namespace app::hardware {
class HardwareControl {
public:
    static HardwareControl& instance(module::can_manager::CanManager* can_manager = nullptr);

    void init(module::can_manager::CanManager* can_manager);

    void run();

private:
    HardwareControl() = delete;
    HardwareControl(module::can_manager::CanManager* can_manager)
        : can_manager_(can_manager)
    {
        is_init_ = (can_manager != nullptr);
    }

    ~HardwareControl() = default;
    module::can_manager::CanManager* can_manager_ = nullptr;
    bool is_init_ = false;
};
}