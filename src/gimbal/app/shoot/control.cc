#include "./control.hpp"
#include <array>

namespace app::shoot {
PluckAlgorithm::PluckAlgorithm(const algorithm::control::pid::PID::Param& vel_param, const algorithm::control::pid::PID::Param& pos_param)
{
    param_.vel_param_ = vel_param;
    param_.pos_param_ = pos_param;
    mode_change(ControlMode::VEL);
}

void PluckAlgorithm::set_param(
    const algorithm::control::pid::PID::Param& vel_param, const algorithm::control::pid::PID::Param& pos_param)
{
    param_.vel_param_ = vel_param;
    param_.pos_param_ = pos_param;
    mode_change(current_mode_);
}

void PluckAlgorithm::mode_change(ControlMode mode)
{
    current_mode_ = mode;
    switch (mode) {
    case ControlMode::VEL:
        algorithm_.vel_pid_.set_param(param_.vel_param_);
        algorithm_.pos_pid_control_.reset();
        break;
    case ControlMode::POS:
        algorithm_.vel_pid_.set_param(param_.vel_param_);
        algorithm_.pos_pid_control_.set_param(param_.pos_param_);
        break;
    default:
        break;
    }
}

/**
 * @brief 控制算法迭代计算
 *
 * @param ref 目标值
 * @param feedbacks 反馈值列表 依次传入位置和速度两个反馈
 */
void PluckAlgorithm::algorithm_compute(float ref, std::array<float, 2> feedbacks, float dt)
{
    if (current_mode_ == ControlMode::VEL) {
        algorithm_.vel_pid_.compute(ref, feedbacks[1]);
    } else if (current_mode_ == ControlMode::POS) {
        float pos_out = algorithm_.pos_pid_control_.compute(ref, feedbacks[0]);
        algorithm_.vel_pid_.compute(static_cast<float>(pos_out), feedbacks[1]);
    }
}

float PluckAlgorithm::out() const
{
    return algorithm_.vel_pid_.out();
}

void PluckAlgorithm::reset()
{
    algorithm_.pos_pid_control_.reset();
    algorithm_.vel_pid_.reset();
}
}
