#pragma once

#include <array>
#include <cmath>
#include <functional>
#include <numbers>
#include <unordered_map>

#include "./control.hpp"
#include "algorithm/math/wave/sine/sine.hpp"
#include "filter/LPF/lpf.hpp"
#include "module/board/can/can_host.hpp"
#include "module/referee/referee_struct.hpp"
#include "module/topic/topic.hpp"
#include "observer/LESO/leso.hpp"
#include "ramp_input/ramp_input.hpp"
#include "topic_package/package.hpp"

namespace app::gimbal {
enum class GimbalJointType {
    YAW = 0,
    BIG_YAW = 1,
    PITCH = 2,
};

enum class QAxis {
    W = 0,
    X,
    Y,
    Z
};

enum class AngleAxis {
    ROLL = 0,
    PITCH,
    YAW
};

enum class GyroAxis {
    ROLL = 0,
    PITCH,
    YAW
};

class Gimbal {
public:
    struct GimbalJoint {
        module::topic::Subscriber<app::MotorInfo, 1> feedback_sub_;
        app::MotorInfo feedback_;
        float sub_timestamp_ = 0.0f;
        bool alive_ = false;
        float output_;
        GimbalAlgorithm joint_control_;
    };

    struct {
        module::topic::Subscriber<app::IMUInfo, 1> imu_sub_;
        app::IMUInfo imu_info_;
        app::IMUInfo fixed_imu_info_;
        float sub_timestamp_ = 0.0f;
    } imu_state_;

    struct GimbalState {
        float angle_ = 0.0f;
        float speed_ = 0.0f;
        float ref_temp_ = 0.0f;
        float real_ref_ = 0.0f;
        float output_ = 0.0f;
    };

    struct VisionForward {
        float vel_ff_ = 0.0f;
        float acc_ff_ = 0.0f;
    };

    Gimbal();

    inline bool is_yaw_over() const
    {
        return yaw_over_flag;
    }

    void gimbal_controller(float controller_period);
    void param_update();

private:
    void ref_update();
    void feedback_update();
    void referee_update();
    void ref_update(float yaw_ref, float big_yaw_ref, float pitch_ref, app::AppState mode);
    void vision_set_ff(float yaw_vel_ff, float yaw_acc_ff, float pitch_vel_ff, float pitch_acc_ff);
    void ctrl_compute();
    void fix_imu();

    void send_ctrl();

    void set_different_param(uint8_t mode);

private:
    struct PitchLimit {
        float lo;
        float hi;
        algorithm::filter::lpf::LPF pitch_limit_lpf_;
    } pitch_limit;

    void adaptive_pitch_limit(float encoder_angle, float imu_angle)
    {
        constexpr float scale = std::numbers::pi_v<float> / 180.f;

        constexpr float pitch_up_limit = 29.5f * scale;
        constexpr float pitch_down_limit = -35.5f * scale;

        // 此工程中需要将encoder_angle反向才和imu_angle同向
        float difference_temp = (-encoder_angle - imu_angle);
        float difference = pitch_limit.pitch_limit_lpf_.update(difference_temp);

        pitch_limit.lo = (pitch_down_limit - difference);
        pitch_limit.hi = (pitch_up_limit - difference);
    }

    bool yaw_over_flag = false;
    void motor_soft_start();
    void protect_mode();
    void hand_mode();
    void auto_yaw_mode();
    void game_mode();

    void vision_pub();

    std::array<GimbalJoint, 3> joints_;
    std::array<GimbalState, 3> status_;
    std::array<VisionForward, 3> vision_ff_;
    app::AppState mode_ = app::AppState::PROTECT;

    bool first_in_sine_wave = true;
    algorithm::math::wave::SineWaveGenerator yaw_sine_wave_ { 2.0, std::numbers::pi_v<float> / 2 };
    algorithm::math::wave::SineWaveGenerator pitch_sine_wave_ { 2.0, std::numbers::pi_v<float> / 6 };
    algorithm::math::wave::SineWaveGenerator upper_pitch_sine_wave_ { 2.0, std::numbers::pi_v<float> / 6 };
    float big_yaw_add_angle_ = 0.0f;
    float controller_period_ = 0.0;
    bool mode_change_flag = false;

    float gimbal_imu_shift_ = 0.0f; // 云台imu水平旋转的角度 degree
    float gimbal_imu_shift_cos_ = 0.0f;
    float gimbal_imu_shift_sin_ = 0.0f;

    std::unordered_map<app::AppState, std::function<void(void)>> mode_map_ {};
    float pitch_gravity_w_[3] = {};

    float pitch_u_last_without_gravity_ = 0.0f;
    float gravity_compensation;

    static constexpr float protect_timeout_s_ = 0.1f;
    static constexpr float host_protect_timeout_s_ = 1.f;

    struct {
        module::topic::Subscriber<app::GimbalRef, 1> gimbal_ref_sub_;
        app::GimbalRef gimbal_ref_;
        float sub_timestamp_ = 0.0f;
        bool alive_ = false;
    } ref_sub_;

    AppState last_state = AppState::PROTECT;

    struct {
        module::topic::Subscriber<app::HostGimbalCmdData, 1> vision_sub_;
        app::HostGimbalCmdData vision_cmd_;
        float sub_timestamp_ = 0.0f;
    } vision_sub_;

    struct {
        module::topic::Publisher<app::HostGimbalStateData> vision_state_pub_;
        app::HostGimbalStateData vision_state_;
    } vision_pub_;

    struct {
        module::topic::Subscriber<projectile_allowance_t, 1> projectile_allowance_sub_;
        projectile_allowance_t projectile_allowance_;
        float sub_timestamp_ = 0.0f;
    } projectile_allowance_sub_;

    struct {
        module::topic::Subscriber<shoot_data_t, 1> shoot_data_sub_;
        shoot_data_t shoot_data_;
        float sub_timestamp_ = 0.0f;
    } shoot_data_sub_;

    struct {
        module::topic::Subscriber<robot_status_t, 1> robot_status_sub_;
        robot_status_t robot_status_;
        float sub_timestamp_ = 0.0f;
    } robot_status_sub_;

    struct {
        module::topic::Subscriber<app::HostChassisCmdData, 1> host_chassis_cmd_sub_;
        app::HostChassisCmdData host_chassis_cmd_;
        float sub_timestamp_ = 0.0f;
        bool alive_ = false;
    } host_cmd_sub_;

    struct {
        module::topic::Subscriber<module::board::SlaveToHost, 1> sub_;
        module::board::SlaveToHost info_;
        float sub_timestamp_ = 0.0f;
        bool alive_ = false;
    } slave_info_sub_;

    struct {
        module::topic::Subscriber<uint64_t, 1> sub_;
        uint64_t info_;
        float sub_timestamp_ = 0.0f;
        bool alive_ = false;
    } nav_mode_sub_;;

    struct {
        float yaw_target = .0f;
        float big_yaw_target = .0f;
        float pitch_target = .0f;
    } remote_ref_;

    float forward_compensation_[2] = { 0.0f };

    float pitch_cos = 0.0f;

    float current_time;

    algorithm::ramp::RampInput yaw_step_ramp;
    bool yaw_ramp_flag = false;
    float yaw_step_base = 0.0f;

    struct {
        bool motors_recover_flag = false;
        float time;
        bool keep_protect_flag = true;
    } motor_protect;

#if defined(LQR_CTRL)
    struct {
        algorithm::control::td::TrackingDifferentiator yaw_td_;
        algorithm::control::td::TrackingDifferentiator pitch_td_;
        bool initialized_ = false;
    } hand_lqr_ref_;

    GimbalLQR lqr_;
    GimbalLQR::Status lqr_status_;
    GimbalLQR::Cmd lqr_cmd_;
#elif defined(ENABLE_GIMBAL_LESO)
    enum class ACTIVE_JOINT_AXIS {
        YAW = 0,
        PITCH = 1,
    };

    algorithm::observer::leso::LESO<1> leso_[2];
    algorithm::observer::leso::LESO<2> big_yaw_leso_;

    float pitch_cmd_without_gravity_ = 0.0f;
    float yaw_cmd_without_big_yaw_ff_ = 0.0f;
    float big_yaw_cmd_without_ff_ = 0.0f;

    MpcExtrapolator mpc_extrapolator_[2];
#endif

    enum class VisionGimbalStatus {
        PATROL,
        NORMAL,
        BIGQUCIK
    }vision_gimbal_status_ = VisionGimbalStatus::NORMAL;


    bool pitch_patrol_standard_flag_ = false; // 0是低头巡逻 1是抬头巡逻
};
}
