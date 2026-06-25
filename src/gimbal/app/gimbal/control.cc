#include "./control.hpp"

#include <algorithm>

namespace app::gimbal {
GimbalAlgorithm::GimbalAlgorithm(algorithm::control::pid::PID pid_position, algorithm::control::pid::PID pid_velocity,
    algorithm::control::forward_feedback::ForwardFeedback ff_position)
    : control_ {
        { pid_position, pid_velocity },
        { ff_position }
    }
{
}

void GimbalAlgorithm::set_pid_params(float pos_p, float pos_i, float pos_d, float pos_max_integrator, float pos_max_output, float pos_error_deadband,
    float vel_p, float vel_i, float vel_d, float vel_max_integrator, float vel_max_output, float vel_error_deadband)
{
    control_.pid_[0].set_param(pos_p, pos_i, pos_d, pos_error_deadband, pos_max_integrator, pos_max_output);
    control_.pid_[1].set_param(vel_p, vel_i, vel_d, vel_error_deadband, vel_max_integrator, vel_max_output);
}

void GimbalAlgorithm::set_ff_params(float pos_kff)
{
    control_.ff_.set_gain(pos_kff);
}

void GimbalAlgorithm::algorithm_compute(float pos_target, float pos_feedback, float vel_feedback, float vel_ff, float acc_ff)
{
    control_.pid_[0].compute(pos_target, pos_feedback);
    control_.ff_.compute(pos_target);

    float vel_target = control_.pid_[0].out() + vel_ff + control_.ff_.out();
    control_.pid_[1].compute(vel_target, vel_feedback);

    control_.output_ = control_.pid_[1].out() + acc_ff;
    control_.output_ = std::clamp(control_.output_, -static_cast<float>(control_.pid_[1].get_param().output_limit_), static_cast<float>(control_.pid_[1].get_param().output_limit_));
}

float GimbalAlgorithm::out() const
{
    return control_.output_;
}

void GimbalAlgorithm::reset()
{
    for (auto& pid : control_.pid_) {
        pid.reset();
    }
    control_.ff_.reset();
}
}
