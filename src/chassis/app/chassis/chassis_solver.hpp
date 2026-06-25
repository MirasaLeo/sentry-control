#pragma once

#include "Eigen/Core"
#include "filter/KF/kf.hpp"
#include "fix_imu.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <numbers>

namespace app::chassis {
class Chassis;

class Solver : private algorithm::filter::kf::KF<3, 3, 6, true> {
public:
    using ABSVelVec = Eigen::Vector4f;
    using TorqueVec = Eigen::Vector3f;
    using AssignmentMatrix = Eigen::Matrix<float, 3, 4>;
    using WeightMatrix = Eigen::Matrix<float, 4, 4>;

    enum Axis {
        X = 0,
        Y = 1,
        Z = 2,
        A = 3
    };

    struct Config {
        float car_L_divide_2;
        float car_r;
        float omni_wheel_s;
        float steering_wheel_s;
        float imu_x_offset;
        float imu_y_offset;
        float imu_horizontal_shift;
        float imu_wo[3] = { };
        float dt = 0.002f;
    };

    struct Status {
        float wheel_motor_vel[4];
        float wheel_motor_torque[4];
        float rubber_motor_angle[2];

        float imu_acc[3];
        float imu_gyro[3];
        bool imu_alive = true;
        bool motor_alive = true;

        float cos_radz;
        float sin_radz;
    };

    struct Param {
        float wheel_slip_speed_deadband = 0.05f;
        float wheel_slip_speed_threshold = 25.0f;
        float wheel_slip_torque_deadband = 0.1f;
        float wheel_slip_torque_threshold = 4.0f;

        float swerve_confidence_min = 0.2f;
        float omni_confidence_min = 0.05f;

        float base_R_swerve = 0.05f;
        float base_R_omni = 0.15f;

        float omni_slip_sensitivity = 1.5f;

        float wheel_residual_reference_speed = 5.0f; // 残差归一化的最小参考轮速
        float wheel_residual_deadband = 0.05f; // 超出群体基线后的相对残差死区
        float wheel_residual_threshold = 0.25f; // 超出群体基线后的相对残差阈值

        float lock_speed_threshold = 0.01f; // 实际速度小于此值认为静止
        float lock_target_threshold = 0.01f; // 目标指令小于此值认为无输入
        float lock_delay_seconds = 1.0f; // 停稳后 1.0 秒进入锁死模式

        float omni_weight = 1.0f; // Omni轮的惩罚权重
        float swerve_weight = 0.5f; // 舵轮的惩罚权重

        float imu_prediction_min_confidence = 0.2f; // 高自旋时 IMU 预测的最低可信度
        float imu_prediction_omega_sensitivity = 0.03f; // 角速度平方项敏感度
        float imu_prediction_omega_acc_sensitivity = 0.002f; // 角加速度项敏感度
    };

    struct Cmd {
        float motor_vel[4];
        float rubber_motor_angle[2];
        float torque_ff[4];
    };

    struct WheelObservation {
        std::array<float, 4> confidence = { 1.0f, 1.0f, 1.0f, 1.0f };
        float mean_confidence = 1.0f;
    };

    Solver() = default;

    Solver(Config config);

    void set_config(Config config);
    void set_param(Param param);

    void update_status(Status status, float dt = 0.002f);
    ABSVelVec& update();

    Cmd& compute_command(const Eigen::Vector3f& target_vel, const Eigen::Vector3f& target_torque);

    void injection_body_gravity_torque(float gravity_torque[2]);
    void injection_gravity_weight(const float gravity_weight[4]);

    const WheelObservation& get_wheel_observation() const
    {
        return observation;
    }

private:
    void compute_kinematics_command(const Eigen::Vector3f& target);

    void compute_dynamics_command(const Eigen::Vector3f& target);

    void update_dt(float dt = 0.002f);

    void init_matrix();
    void update_prediction_noise(float smooth_omega, float smooth_omega_acc);
    void refresh_weight_inv();

    inline float fit_cos3_attenuation(float delta_angle)
    {
        constexpr float INV_PI_SQ_X4 = 4.0f / (std::numbers::pi_v<float> * std::numbers::pi_v<float>);

        float angle_2 = delta_angle * delta_angle;

        float bound_part = 1.0f - angle_2 * INV_PI_SQ_X4;

        float poly_part = 1.0f - angle_2 * (1.029012f - angle_2 * 0.282351f);

        float result = bound_part * poly_part;

        return std::clamp(result, 0.0f, 1.0f);
    }

    void optimize_swerve(float* target_angle, float* target_speed, float current_angle);

    void desaturate_wheel_speeds();
    void observe_wheel_confidence(const MeasVec& predicted_measurement);

    Config cfg_;
    Status status_;
    Param param_;

    struct {
        float rubber_motor_angle[2] = { 0.0f, 0.0f };
    } rubber_temp_;

    ImuCorrector imu_corrector_ { };
    ControlVec u = ControlVec::Zero();
    MeasVec y = MeasVec::Zero();

    WheelObservation observation = { };

    MeasVec target_temp = MeasVec::Zero();
    StateVec target_vel = StateVec::Zero();

    ABSVelVec abs_vel = ABSVelVec::Zero();
    TorqueVec target_torque = TorqueVec::Zero();
    TorqueVec body_gravity_torque = TorqueVec::Zero();

    Cmd motor_target = { };

    float lock_timer_ = 0.0f;

    AssignmentMatrix A_ = AssignmentMatrix::Zero();
    WeightMatrix weight_inv_ = WeightMatrix::Zero();
    std::array<float, 4> gravity_weight_scale_ = { 1.0f, 1.0f, 1.0f, 1.0f };

    float cos_steering1;
    float sin_steering1;
    float cos_steering2;
    float sin_steering2;

    bool is_locked_mode = false;

    float target_norm = 0.f;
    friend class Chassis;
};
}
