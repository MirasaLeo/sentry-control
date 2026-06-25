#pragma once

#include "algorithm/control/PID/pid.hpp"
#include "algorithm/fitting/RLS/rls.hpp"
#include <array>
#include <cmath>
#include <cstdint>
#include <functional>

namespace app::chassis::power_control {
constexpr static float error_powerDistribution_set = 20.0f;
constexpr static float prop_powerDistribution_set = 15.0f;
constexpr static float cap_full_buff_set = 230.0f;
constexpr static float cap_base_buff_set = 30.0f;
constexpr static float CAP_OFFLINE_ENERGY_RUNOUT_POWER_THRESHOLD = 35.0f;
constexpr static float MAX_CAP_POWER_OUT = 300.0f;
constexpr static float MAX_POWER_REFEREE_BUFF = 60.0f;
constexpr static float cap_max_energy = 2100.0f;
constexpr static float cap_max_power_buff = 250.0f;
constexpr static float referee_full_buff_set = 60.0f;
constexpr static float referee_base_buff_set = 50.0f;

class SteeringFrictionObserver {
public:
    SteeringFrictionObserver();

    void set_min_k1(float min_k1);

    void update(float omega_feedback, float torque_feedback);
    float get_adaptive_k1() const { return current_k1_; }

private:
    algorithm::fitting::rls::RLS<2> rls_;
    float current_k1_ = 0;
    float min_current_k1_ = 0;
};

template <std::size_t N>
    requires(N > 0)
class OfflineSteeringPowerManager {
public:
    static constexpr float power_max_gain = 0.8f;

    struct Param {
        float k1[N];
        float k2[N];
        float k3;
    };

    struct Status {
        std::array<float, N> motor_velocity_rads_;
        std::array<float, N> motor_angle_;
        std::array<float, N> motor_torque_cmd_;
        std::array<float, N> motor_max_torque_;
        std::array<float, N> motor_torque_feedback_;
        float max_power_limit;
        bool referee_alive_; // 裁判系统通讯是否正常
    };

    void update_state(const Status& status)
    {
        this->status_ = status;
    }

    void set_param(const Param& param)
    {
        this->param_ = param;
        for (std::size_t i = 0; i < N; i++) {
            this->steering_friction_observer_.at(i).set_min_k1(param.k1[i]);
        }
    }

    std::array<float, N> update()
    {
        for (std::size_t i = 0; i < N; i++) {
            steering_friction_observer_[i].update(this->status_.motor_velocity_rads_[i], this->status_.motor_torque_feedback_[i]);
            param_.k1[i] = steering_friction_observer_[i].get_adaptive_k1();
        }

        std::array<float, N> new_torque;
        std::array<float, N> cmd_power;

        float power_sum = 0.0f;

        float max_power = 0.f;

        if (status_.referee_alive_)
            max_power = this->status_.max_power_limit;
        else
            max_power = CAP_OFFLINE_ENERGY_RUNOUT_POWER_THRESHOLD;

        max_power *= power_max_gain;

        for (std::size_t i = 0; i < N; i++) {
            cmd_power[i] = this->status_.motor_torque_cmd_[i] * this->status_.motor_velocity_rads_[i] + std::abs(this->status_.motor_velocity_rads_[i]) * param_.k1[i] + this->status_.motor_torque_cmd_[i] * this->status_.motor_torque_cmd_[i] * param_.k2[i] + param_.k3 * inv_N;

            power_sum += cmd_power[i];
        }

        if (power_sum > max_power) {
            float power_scale = max_power / power_sum;
            float torque_scale = power_scale;

            for (std::size_t i = 0; i < N; i++) {
                new_torque[i] = this->status_.motor_torque_cmd_[i] * torque_scale;
            }

            predicted_power_ = max_power;
        } else {
            for (std::size_t i = 0; i < N; i++) {
                new_torque[i] = this->status_.motor_torque_cmd_[i];
            }

            predicted_power_ = power_sum;
        }
        return new_torque;
    }

    float get_predicted_power() const
    {
        return predicted_power_;
    }

    void set_k1(float k1[N])
    {
        std::memcpy(param_.k1, k1, N * sizeof(float));
    }

private:
    static constexpr float inv_N = 1.f / N;
    Param param_;
    Status status_;
    float predicted_power_;

    std::array<SteeringFrictionObserver, N> steering_friction_observer_;
};

class Manager {
public:
    enum RLSEnabled : bool {
        Disable = 0,
        Enable = 1
    } rls_enabled_;

    struct ChassisStatus {
        std::array<float, 4> motor_velocity_rads_; // 电机实际角速度 (rad/s)
        std::array<float, 4> motor_torque_cmd_; // 电机实际扭矩命令 (Nm)
        std::array<float, 4> motor_torque_feedback_; // 电机当前扭矩 (Nm)
        std::array<float, 4> motor_max_torque_; // 电机最大扭矩 (Nm)
        std::array<float, 4> motor_target_velocity_rads_; // 电机目标角速度 (rad/s)
        float cap_measured_power_; // 工控板实测总功率 (W)
        float cap_energy_; // 电容当前能量 (J) 映射0-250
        float referee_power_limit_; // 裁判系统的功率限制 (W)
        float referee_buffer_energy_; // 裁判系统的缓冲能量 (J)
        bool cap_alive_; // 电容通讯是否正常
        bool referee_alive_; // 裁判系统通讯是否正常

        float rubber_motor_total_power_ = 0.0f; // 舵向电机的总功率 (W)  应该在总的可用功率里扣除
    };

    struct PowerStatus {
        float user_configured_max_power_;
        float max_power_limited_;
        float sum_power_cmd_before_clamp_;
        float effective_power_;
        float power_loss_;
        float efficiency_;
        uint8_t estimated_cap_energy_;
    };

    struct {
        algorithm::control::pid::PID base_power_pid_;
        algorithm::control::pid::PID full_power_pid_;
    } power_pid_;

    struct PowerModelParam {
        float k1_omni = 0.22f;
        float k2_omni = 1.2f;
        float k3_omni = 1.39f;
        float k1_steering = 0.15f;
        float k2_steering = 1.2f;
        float k3_steering = 1.39f;

        static constexpr PowerModelParam uniform(float k1, float k2, float k3)
        {
            return PowerModelParam {
                .k1_omni = k1,
                .k2_omni = k2,
                .k3_omni = k3 * 0.5f,
                .k1_steering = k1,
                .k2_steering = k2,
                .k3_steering = k3 * 0.5f,
            };
        }

        static constexpr PowerModelParam uniform(float k1[2], float k2[2], float k3[2])
        {
            return PowerModelParam {
                .k1_omni = k1[0],
                .k2_omni = k2[0],
                .k3_omni = k3[0],
                .k1_steering = k1[1],
                .k2_steering = k2[1],
                .k3_steering = k3[1],
            };
        }
    };

    Manager() = delete;
    Manager(RLSEnabled rlsEnabled_ = Enable);
    Manager(RLSEnabled rlsEnabled_, const PowerModelParam& powerModelParam);
    Manager(RLSEnabled rlsEnabled_, float k1, float k2, float k3);

    std::array<float, 4> get_controlled_output();

    const PowerStatus& get_power_status();

    void set_max_power_configured(float max_power);

    void set_mode(uint8_t mode);

    void register_power_callback_func(std::function<float()> callback);

    void set_rls_enabled(uint8_t is_update);

    void update_state(const ChassisStatus& chassis_status);

    float get_latest_feedback_judge_power_limit();

    std::array<float, 4> control_loop(const ChassisStatus& chassis_status);

    inline float get_new_cmd_power() const
    {
        return new_cmd_power;
    }

private:
    enum class DriveWheelType : uint8_t {
        Omni,
        Steering
    };

    // Solver 中 0/3 为全向轮，1/2 为舵轮模块的轮向驱动电机。
    static constexpr std::array<DriveWheelType, 4> drive_wheel_types_ {
        DriveWheelType::Omni,
        DriveWheelType::Steering,
        DriveWheelType::Steering,
        DriveWheelType::Omni,
    };

    /* 能量环缓冲 */
    float power_buff_; // 当前能量缓冲 (焦耳)
    float full_buff_set_; // "全功率"模式下的缓冲目标值
    float base_buff_set_; // "基础功率"模式下的缓冲目标值

    /* 功率限制 */
    float full_max_power_; // 能量充足时计算出的最大功率限制
    float base_max_power_; // 能量低时计算出的最大功率限制 (生存模式)

    float power_upper_limit_; // 裁判系统+电容允许的绝对最大功率
    float referee_max_power_; // 裁判系统广播的功率限制

    float user_configured_max_power_; // 用户配置的功率限制覆盖值

    std::function<float()> callback_func_; // 用于动态配置的回调函数

    /* 实时测量数据 */
    float measured_power_; // 传感器/裁判系统测得的底盘总功率
    float estimated_power_; // 模型预测功率: P = tau*w + k1_group*|w| + k2_group*tau^2 + k3_group
    float estimated_cap_energy_; // 在通讯丢失时估计的电容能量

    /* RLS 估计参数 */
    float k1_omni_; // 全向轮组摩擦/铁损系数
    float k2_omni_; // 全向轮组铜损系数 (I^2*R)
    float k3_omni_; // 全向轮组离线标定静态损耗
    float k1_steering_; // 舵轮轮向驱动组摩擦/铁损系数
    float k2_steering_; // 舵轮轮向驱动组铜损系数 (I^2*R)
    float k3_steering_; // 舵轮轮向驱动组离线标定静态损耗

    float min_maxpower_configured_ = 30.0f;

    PowerStatus power_status_;

    algorithm::fitting::rls::RLS<4> rls_; // 用于估计两类轮组 k1, k2 的递归最小二乘法估算器
    ChassisStatus chassis_status_;

    Eigen::Matrix<float, 4, 1> samples;
    Eigen::Matrix<float, 4, 1> params;
    float effective_power = 0;

    constexpr static algorithm::control::pid::PID::Param powerPDParam { 50.0f, 0.0f, 0.2f, 0.0f, 0.0f, MAX_CAP_POWER_OUT };
    constexpr static float min_rls_param = 1e-5f;

    bool is_omni_wheel(std::size_t index) const;
    float wheel_k1(std::size_t index) const;
    float wheel_k2(std::size_t index) const;
    float wheel_k3(std::size_t index) const;
    float estimate_motor_power(std::size_t index, float torque) const;

    float new_cmd_power = 0.0f;
};
}
