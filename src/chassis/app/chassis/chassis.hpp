#pragma once

#include <Eigen/Eigen>
#include <array>
#include <cmath>
#include <cstdint>

#include "algorithm/control/PID/pid.hpp"
#include "algorithm/ramp_input/ramp_input.hpp"
#include "app/chassis/chassis_solver.hpp"
#include "control/LADRC/ladrc.hpp"
#include "math/wave/sine/sine.hpp"
#include "module/board/can/can_host.hpp"
#include "module/topic/topic.hpp"
#include "power_control.hpp"
#include "random_speed.hpp"
#include "topic_package/package.hpp"

namespace app::chassis {
enum DIRECTIONType {
    X = 0,
    Y = 1,
    Z = 2,
    A = 3
};

enum class WheelType {
    MECANUM = 0,
    OMNI = 1
};

enum class ChassisType {
    HERO = 1,
    MECANUM_INFANTRY = 2,
    SENTRY = 3,
    OMNI_INFANTRY = 4
};

class Chassis {
public:
    struct ChassisMotor {
        module::topic::Subscriber<app::MotorInfo, 1> feedback_sub_;
        app::MotorInfo feedback_;
        app::MotorInfo feedback_origin;

        algorithm::control::pid::PID pid_;
        float sub_timestamp_ = 0.0f;
        float output_limit_ = 0.0f;
        float output_ = 0.0f;
        bool alive_ = false;
    };

    struct ChassisRubberMotor {
        module::topic::Subscriber<app::MotorInfo, 1> feedback_sub_;
        app::MotorInfo feedback_;
        app::MotorInfo feedback_origin;

        algorithm::control::ladrc::LADRC<2> ladrc_;

        float sub_timestamp_ = 0.0f;
        float output_limit_ = 0.0f;
        float output_ = 0.0f;
        bool alive_ = false;
    };

private:
    inline constexpr static float sqrt_2 = 1.41421356237f;
    inline constexpr static float rsqrt_2 = 0.70710678118f;

    ////**********************遥控数据及其处理***************************////
    float rc_v0[4] = { 0 }; // 上次记录的遥控器值
    float rc_v[4] = { 0 }; // 遥控器接收到的速度（未通过原始数据转换）
    float rc_v1[4] = { 0 }; // 遥控器接收到的速度（已通过原始数据转换）
    float rc_a[4] = { 0 }; // 遥控加速度
    ////*********************车体与四轮速度解算**************************////
    float max_v[4] = { 1.0f, 1.0f, 1.0f, 1.0f }; // 最大速度

    float coordinate_system_deviation = 0;
    float big_yaw_angle_offset = 0;
    float yaw_angle_offset = 0;

    ////**************************模式判据******************************////
    bool is_brake = false;

    float onmi_wheel_r = 0.075f; // 车轮半径
    float steering_wheel_r = 0.075f; // 车轮半径
    float car_length = 0.640f; // 车体长度
    float car_wide = 0.640f; // 车体宽度
    float car_length_by2 = 0.320f; // 车体长度的一半
    float car_wide_by2 = 0.320f; // 车体宽度的一半
    float car_r = 0.0f;

    float width_bias_ = 0.0f; // 车体宽度偏移量
    float length_bias_ = 0.0f; // 车体长度偏移量

    std::array<ChassisMotor, 4> chassis_joints;
    std::array<ChassisRubberMotor, 2> chassis_rubber_joints;

    algorithm::control::pid::PID chassis_follow_pid_;

    int chassis_power = 80; // 底盘功率设定值
    int chassis_buffer = 60; // 底盘缓冲能量设定值

    bool is_scap_full = true;

    app::chassis::Solver chassis_solver_;
    app::chassis::Solver::Status chassis_solver_status_;
    app::chassis::Solver::Cmd motor_target_;
    app::chassis::Solver::ABSVelVec abs_vel;

    power_control::OfflineSteeringPowerManager<2>::Status rubber_motor_power_status_;
    power_control::OfflineSteeringPowerManager<2> rubber_motor_power_manager_;

    power_control::Manager::ChassisStatus cap_chassis_status_;
    power_control::Manager power_manager_;

public:
    struct {
        algorithm::ramp::RampInput ramp_;
        algorithm::control::pid::PID pid_;
        float target_trq_ = 0.0f;
    } chassis_pid_[4];
    app::ChassisMode chassis_mode_ = app::ChassisMode::FOLLOW;
    app::AppState control_type = app::AppState::PROTECT;
    bool is_sprint = false;
    float brake[2] = { 0.5f, 0.7f };

    cRandomSpeed randomSpeed;

public:
    inline void set_power(int power, int buffer)
    {
        chassis_power = power;
        chassis_buffer = buffer;
    }

    Chassis();

    // 底盘总控函数
    void chassis_controller(float dt); /// 底盘总控制函数

    void param_update();

private:
    void sub_update();

    void motor_soft_start();

    void update_observer_status(float dt);

    // 遥控及数据处理函数
    void rc_data_control(); /// 遥控或云台信息处理函数
    void quick_brake(); /// 急刹算法

    void rc_update_agl(float yaw_agl, float big_yaw_angle);
    void ref_update(float vx, float vy, float vz, app::ChassisMode chassis_mode, app::AppState control_type);

    void motor_control(float dt);
    void set_car_acc(const float acc[]); // 改变加速度
    void set_car_vel(float vel[]); // 改变电机速度目标值
    void set_max_vel(void); // 设置当前功率下的最大速度值'

    void update_power_status();

    void send_ctrl();

    void ref_update();

    void chassis_slope_check();

private:
    constexpr static float device_max_no_message_time = 0.1f; // 0.1s
    constexpr static float referee_max_no_message_time = 2.0f; // 2.0s

    struct {
        module::topic::Subscriber<module::board::HostToSlave, 1> sub_;
        module::board::HostToSlave ref_;
        float sub_timestamp_ = 0.0f;
        bool alive_ = false;
    } ref_sub_;

    struct {
        module::topic::Subscriber<app::CapInfo, 1> cap_sub_;
        app::CapInfo cap_data_;
        float sub_timestamp_ = 0.0f;
        bool alive_ = false;
    } cap_sub_;

    struct {
        module::topic::Subscriber<app::IMUInfo, 1> chassis_imu_sub_;
        app::IMUInfo chassis_imu_;
        float sub_timestamp_ = 0.0f;
        bool alive_ = false;
    } chassis_imu_sub_;

    uint16_t hp_last = 0;
    uint16_t auto_spin_flag = false;
    float start_spin_time = 0.0f;

    float cos_radz, sin_radz;

    Eigen::Vector3<float> acc_corrected_ = Eigen::Vector3<float>::Zero();

    float slope_angle_ = 0.0f;
    float turn_over_angle_cos_ = 0.0f;
    float turn_over_angle_tan_ = 0.0f;
    float turn_over_angle_sin_ = 0.0f;
    float q[4] = { 1.0 };
    float car_height_ = 0.0f;
    float slope_gravity_projection_offset_ = 0.0f;
    float R_pow = 0.0f;
    float f_gravity_on_slope_ = 0.0f;
    float gravity_torque[2] = { 0.0f };
    float car_weight_ = 0.0f;

    float slope_cos_threshold;
    float turn_over_cos_threshold;
    float turn_over_free_angle_cos_threshold;

    float L[4] = { 0.0f };
    float gravity_weight[4] = { 0.0f };
    float uphill_torque[4] = { 0.0f };

    bool turn_over_flag_ = false;

    constexpr static float GRAVITY = 9.81f;
    float current_time;

    algorithm::math::wave::SineWaveGenerator chassis_spin_sine[3];

    struct {
        bool motors_recover_flag = false;
        float time;
        bool keep_protect_flag = true;
    } motor_protect;

    std::array<float, 4> chassis_motor_polarity = { -1.0f, 1.0f, -1.0f, -1.0f };
    std::array<float, 2> chassis_rubber_polarity = { -1.0f, -1.0f };

    float stop_spin_angle_cos = 0.0f;
    bool stop_spin_flag_ = false;

    bool target_speed_v_flag = true;
    ;
};
}
