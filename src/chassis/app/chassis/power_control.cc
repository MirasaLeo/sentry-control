#include "./power_control.hpp"

#include <Eigen/src/Core/Matrix.h>
#include <algorithm>
#include <array>
#include <cassert>
#include <cmath>

#if POWER_MANAGER_DEBUG
#include <zephyr/sys/printk.h>
#endif

namespace app::chassis::power_control {

SteeringFrictionObserver::SteeringFrictionObserver()
    : rls_(1e2f, 0.99f)
{
}

void SteeringFrictionObserver::set_min_k1(float min_k1)
{
    min_current_k1_ = min_k1;
}

void SteeringFrictionObserver::update(float omega_feedback, float torque_feedback)
{
    if (std::abs(omega_feedback) < 0.5f)
        return;

    Eigen::Matrix<float, 2, 1> H;
    H(0) = (omega_feedback > 0) ? 1.0f : -1.0f;
    H(1) = omega_feedback;

    auto params = rls_.update(H, torque_feedback);

    current_k1_ = std::max(params(0), min_current_k1_);
}

Manager::Manager(RLSEnabled rls_enabled_)
    : Manager(rls_enabled_, PowerModelParam { })
{
}

Manager::Manager(
    RLSEnabled rls_enabled_, const PowerModelParam& powerModelParam)
    : rls_enabled_(rls_enabled_)
    , power_buff_(60.0f)
    , full_buff_set_(0.0f)
    , base_buff_set_(0.0f)
    , full_max_power_(0.0f)
    , base_max_power_(0.0f)
    , power_upper_limit_(CAP_OFFLINE_ENERGY_RUNOUT_POWER_THRESHOLD + MAX_CAP_POWER_OUT)
    , referee_max_power_(35.0f)
    , user_configured_max_power_(0.0f)
    , callback_func_(nullptr)
    , k1_omni_(powerModelParam.k1_omni)
    , k2_omni_(powerModelParam.k2_omni)
    , k3_omni_(powerModelParam.k3_omni)
    , k1_steering_(powerModelParam.k1_steering)
    , k2_steering_(powerModelParam.k2_steering)
    , k3_steering_(powerModelParam.k3_steering)
    , rls_(1e2f, 0.999f)
{
    assert(k1_omni_ > 0.0f);
    assert(k2_omni_ > 0.0f);
    assert(k3_omni_ > 0.0f);
    assert(k1_steering_ > 0.0f);
    assert(k2_steering_ > 0.0f);
    assert(k3_steering_ > 0.0f);

    float initParams[4] = { k1_omni_, k2_omni_, k1_steering_, k2_steering_ };
    rls_.setParamVector(Eigen::Matrix<float, 4, 1>(initParams));
    power_pid_.base_power_pid_.set_param(powerPDParam);
    power_pid_.full_power_pid_.set_param(powerPDParam);
}

Manager::Manager(RLSEnabled rls_enabled_, float k1, float k2, float k3)
    : Manager(rls_enabled_, PowerModelParam::uniform(k1, k2, k3))
{
}

void Manager::set_max_power_configured(float max_power)
{
    const float lower_limit = std::min(min_maxpower_configured_, power_upper_limit_);
    const float upper_limit = std::max(min_maxpower_configured_, power_upper_limit_);
    user_configured_max_power_ = std::clamp(max_power, lower_limit, upper_limit);
}

void Manager::set_mode(uint8_t mode) { set_max_power_configured(mode == 1 ? power_upper_limit_ : referee_max_power_); }

void Manager::register_power_callback_func(std::function<float()> callback) { this->callback_func_ = callback; }

void Manager::set_rls_enabled(uint8_t is_update) { rls_enabled_ = static_cast<Manager::RLSEnabled>(is_update); }
const Manager::PowerStatus& Manager::get_power_status() { return power_status_; }

float Manager::get_latest_feedback_judge_power_limit() { return referee_max_power_; }

void Manager::update_state(const ChassisStatus& chassis_status)
{
    this->chassis_status_ = chassis_status;
}

bool Manager::is_omni_wheel(std::size_t index) const
{
    return drive_wheel_types_[index] == DriveWheelType::Omni;
}

float Manager::wheel_k1(std::size_t index) const
{
    return is_omni_wheel(index) ? k1_omni_ : k1_steering_;
}

float Manager::wheel_k2(std::size_t index) const
{
    return is_omni_wheel(index) ? k2_omni_ : k2_steering_;
}

float Manager::wheel_k3(std::size_t index) const
{
    return is_omni_wheel(index) ? k3_omni_ * 0.5f : k3_steering_ * 0.5f;
}

float Manager::estimate_motor_power(std::size_t index, float torque) const
{
    const float velocity = chassis_status_.motor_velocity_rads_[index];
    return torque * velocity + std::abs(velocity) * wheel_k1(index) + torque * torque * wheel_k2(index) + wheel_k3(index);
}

std::array<float, 4> Manager::get_controlled_output()
{
    std::array<float, 4> new_torque;

    float sum_cmd_power = 0.0f;
    std::array<float, 4> cmd_power;

    float sum_error = 0.0f;
    std::array<float, 4> error;

    float lower = std::min(base_max_power_, full_max_power_);
    float upper = std::max(base_max_power_, full_max_power_);
    float max_power = std::clamp(user_configured_max_power_, lower, upper) - chassis_status_.rubber_motor_total_power_;

    max_power = std::max(max_power, 0.0f); // Ensure max_power is not negative

    float allocatable_power = max_power;
    float sum_power_required = 0.0f;

#if POWER_MANAGER_DEBUG
    static float new_cmd_power;
#endif

    for (int i = 0; i < 4; i++) {
        cmd_power[i] = estimate_motor_power(i, this->chassis_status_.motor_torque_cmd_[i]);
        sum_cmd_power += cmd_power[i];
        error[i] = std::abs(this->chassis_status_.motor_target_velocity_rads_[i] - this->chassis_status_.motor_velocity_rads_[i]);
        if (std::abs(cmd_power[i]) < 1e-6f || cmd_power[i] < 0.0f) {
            allocatable_power += -cmd_power[i];
        } else {
            sum_error += error[i];
            sum_power_required += cmd_power[i];
        }
    }

    // update power status
    power_status_.max_power_limited_ = max_power;
    power_status_.sum_power_cmd_before_clamp_ = sum_cmd_power;

    if (sum_cmd_power > max_power) {
        float error_confidence;
        if (sum_error > error_powerDistribution_set) {
            error_confidence = 1.0f;
        } else if (sum_error > prop_powerDistribution_set) {
            error_confidence = std::clamp((sum_error - prop_powerDistribution_set) / (error_powerDistribution_set - prop_powerDistribution_set), 0.0f, 1.0f);
        } else {
            error_confidence = 0.0f;
        }
        for (int i = 0; i < 4; i++) {
            if (std::abs(cmd_power[i]) < 1e-6f || cmd_power[i] < 0.0f) {
                new_torque[i] = this->chassis_status_.motor_torque_cmd_[i];
                continue;
            }

            float power_weight_error = std::abs(sum_error) > 1e-6f ? std::abs(this->chassis_status_.motor_target_velocity_rads_[i] - this->chassis_status_.motor_velocity_rads_[i]) / sum_error : 0.0f;
            float powerWeight_Prop = cmd_power[i] / sum_power_required;
            float powerWeight = error_confidence * power_weight_error + (1.0f - error_confidence) * powerWeight_Prop;
            const float k1 = wheel_k1(i);
            const float k2 = wheel_k2(i);
            const float k3 = wheel_k3(i);
            // 求解允许的最大转矩电流 (tau)
            // 模型: P = k2*tau^2 + w*tau + (k1*|w| + k3 - P_allocated) = 0
            // 这是一个一元二次方程: A*x^2 + B*x + C = 0
            // A = k2
            // B = w (角速度)
            // C = (静态/摩擦损耗) - 分配给该电机的功率
            float delta = this->chassis_status_.motor_velocity_rads_[i] * this->chassis_status_.motor_velocity_rads_[i] - 4.0f * k2 * (k1 * std::abs(this->chassis_status_.motor_velocity_rads_[i]) + k3 - powerWeight * allocatable_power);

            if (k2 < 1e-3f) {
                if (std::abs(this->chassis_status_.motor_velocity_rads_[i]) > 5.0f) {
                    new_torque[i] = (powerWeight * allocatable_power - k1 * std::abs(this->chassis_status_.motor_velocity_rads_[i]) - k3) / this->chassis_status_.motor_velocity_rads_[i];
                } else {
                    new_torque[i] = this->chassis_status_.motor_torque_cmd_[i];
                }
            } else {
                if (delta < 1e-6f) // 重根
                {
                    new_torque[i] = -this->chassis_status_.motor_velocity_rads_[i] / (2.0f * k2);
                } else // 两个不同的实根
                {
                    // 我们需要选择那个能保持原始 PID 输出符号的解 (保持运动方向)
                    // 如果 PID > 0, 我们选较大的根 (或者符合正向逻辑的根)
                    new_torque[i] = this->chassis_status_.motor_torque_cmd_[i] > 0.0f ? (-this->chassis_status_.motor_velocity_rads_[i] + std::sqrt(delta)) / (2.0f * k2)
                                                                                      : (-this->chassis_status_.motor_velocity_rads_[i] - std::sqrt(delta)) / (2.0f * k2);
                }
                new_torque[i] = std::clamp(new_torque[i], -this->chassis_status_.motor_max_torque_[i], this->chassis_status_.motor_max_torque_[i]);
            }
        }
    } else {
        for (int i = 0; i < 4; i++) {
            new_torque[i] = this->chassis_status_.motor_torque_cmd_[i];
        }
    }

    new_cmd_power = 0.0f;
    for (int i = 0; i < 4; i++) {
        new_cmd_power += estimate_motor_power(i, new_torque[i]);
    }
#if POWER_MANAGER_DEBUG
    new_cmd_power = 0.0f;
    for (int i = 0; i < 4; i++) {
        new_cmd_power += estimate_motor_power(i, new_torque[i]);
    }
    RCLCPP_INFO(rclcpp::get_logger("chassis_controller"), "Max Power: %.2f, Sum Cmd Power Before Clamp: %.2f, Sum Cmd Power After Clamp: %.2f, %.2f, %.2f", max_power, sum_cmd_power, new_cmd_power, chassis_status_.cap_measured_power_, chassis_status_.cap_energy_);
#endif

    for (auto& torque : new_torque) {
        if (std::isnan(torque) || std::isinf(torque)) {
            torque = 0.0f;
        }
    }

    return new_torque;
}

std::array<float, 4> Manager::control_loop(const ChassisStatus& chassis_status)
{
    update_state(chassis_status);

    if (this->chassis_status_.cap_alive_) {
        // 超电在线，则通过反馈的电容能量 确认
        estimated_cap_energy_ = this->chassis_status_.cap_energy_ / cap_max_power_buff * cap_max_energy;

        estimated_cap_energy_ = std::clamp(estimated_cap_energy_, 0.0f, cap_max_energy);
    } else {
        // 超电离线
        if (this->chassis_status_.referee_alive_) {
            // 当裁判系统在线时，通过裁判系统的缓冲能量确认
            if (this->chassis_status_.referee_buffer_energy_ < MAX_POWER_REFEREE_BUFF) {
                // 如果消耗来缓冲能量，则电容没电
                estimated_cap_energy_ = 0.0f;
            } else {
                estimated_cap_energy_ = cap_max_energy;
            }
        } else {
            // 裁判系统也离线，则粗暴估计为没电
            estimated_cap_energy_ = 0.0f;
        }
    }

    if (this->chassis_status_.cap_alive_) {
        power_buff_ = this->chassis_status_.cap_energy_;

        full_buff_set_ = cap_full_buff_set;
        base_buff_set_ = cap_base_buff_set;
    } else if (this->chassis_status_.referee_alive_) {
        power_buff_ = this->chassis_status_.referee_buffer_energy_;

        full_buff_set_ = referee_full_buff_set;
        base_buff_set_ = referee_base_buff_set;
    }

    if (this->chassis_status_.referee_alive_) {
        referee_max_power_ = std::fmax(this->chassis_status_.referee_power_limit_, CAP_OFFLINE_ENERGY_RUNOUT_POWER_THRESHOLD);
    } else {
        referee_max_power_ = CAP_OFFLINE_ENERGY_RUNOUT_POWER_THRESHOLD;
    }

    if (this->chassis_status_.cap_alive_) {
        power_upper_limit_ = referee_max_power_ + MAX_CAP_POWER_OUT;
    } else {
        power_upper_limit_ = referee_max_power_;
    }

    min_maxpower_configured_ = referee_max_power_ * 0.85f;

    if (!this->chassis_status_.referee_alive_ && this->chassis_status_.cap_alive_) {
        base_max_power_ = full_max_power_ = referee_max_power_ * 0.8f;
        power_pid_.base_power_pid_.reset();
        power_pid_.full_power_pid_.reset();
    } else {
        power_buff_ = std::max(power_buff_, 0.0f);
        base_max_power_ = std::fmax(referee_max_power_ - power_pid_.base_power_pid_.compute(sqrtf(base_buff_set_), sqrtf(power_buff_)), min_maxpower_configured_);

        full_max_power_ = std::fmax(referee_max_power_ - power_pid_.full_power_pid_.compute(sqrtf(full_buff_set_), sqrtf(power_buff_)), min_maxpower_configured_);
    }

    if (callback_func_ != nullptr)
        set_max_power_configured(callback_func_());

    effective_power = 0.0f;
    samples.setZero();
    for (int i = 0; i < 4; i++) {
        const float velocity = this->chassis_status_.motor_velocity_rads_[i];
        const float torque = this->chassis_status_.motor_torque_feedback_[i];
        effective_power += torque * velocity;

        if (is_omni_wheel(i)) {
            samples(0, 0) += std::abs(velocity);
            samples(1, 0) += torque * torque;
        } else {
            samples(2, 0) += std::abs(velocity);
            samples(3, 0) += torque * torque;
        }
    }

    estimated_power_ = effective_power
        + k1_omni_ * samples(0, 0)
        + k2_omni_ * samples(1, 0)
        + k3_omni_
        + k1_steering_ * samples(2, 0)
        + k2_steering_ * samples(3, 0)
        + k3_steering_;

    if (this->chassis_status_.cap_alive_) {
        measured_power_ = this->chassis_status_.cap_measured_power_ - chassis_status.rubber_motor_total_power_;
    } else {
        measured_power_ = estimated_power_;
    }

    // update power status
    power_status_.user_configured_max_power_ = user_configured_max_power_;
    power_status_.effective_power_ = effective_power;
    power_status_.power_loss_ = measured_power_ - effective_power;

    if (measured_power_ > 1e-6f) {
        power_status_.efficiency_ = std::clamp(effective_power / measured_power_, 0.0f, 1.0f);
    } else {
        power_status_.efficiency_ = 0.0f;
    }
    power_status_.estimated_cap_energy_ = static_cast<uint8_t>(estimated_cap_energy_ / cap_max_energy * cap_max_power_buff);

    // Update the RLS parameters
    // Add dead zone
    // The Referee System could not detect negative power, leading to failure of real measurement.
    // So use estimated power to evaluate this situtation
    if (rls_enabled_ == Manager::Enable && std::abs(this->measured_power_) > 5.0f && (estimated_power_ >= 0 || this->chassis_status_.cap_alive_)) {
        float target_loss = measured_power_ - effective_power - k3_omni_ - k3_steering_;
        if (target_loss > 0.0f) {
            params = rls_.update(samples, target_loss);
            k1_omni_ = std::max(params(0, 0), min_rls_param); // In case the k1 diverge to negative number
            k2_omni_ = std::max(params(1, 0), min_rls_param); // In case the k2 diverge to negative number
            k1_steering_ = std::max(params(2, 0), min_rls_param); // In case the k1 diverge to negative number
            k2_steering_ = std::max(params(3, 0), min_rls_param); // In case the k2 diverge to negative number
        }
    }

    return get_controlled_output();
}
}
