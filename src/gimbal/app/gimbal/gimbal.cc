#include "./gimbal.hpp"
#include "app/gimbal/control.hpp"
#include "can_generated.hpp"
#include "module/topic/topic.hpp"
#include "param_generated.hpp"
#include "time/time.hpp"
#include "topic_package/package.hpp"
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <numbers>

#ifdef GIMBAL_DEBUG
#include "algorithm/math/wave/triangle/triangle.hpp"
#include "debug/vofa_plus/vofa_plus.hpp"
#endif

namespace app::gimbal {
Gimbal::Gimbal()
{
    this->mode_map_ = {
        { app::AppState::PROTECT, std::bind(&Gimbal::protect_mode, this) },
        { app::AppState::OFFLINE, std::bind(&Gimbal::protect_mode, this) },
        { app::AppState::HAND, std::bind(&Gimbal::hand_mode, this) },
        { app::AppState::GAME, std::bind(&Gimbal::game_mode, this) },
    };

    auto& message_center = module::topic::MessageCenter::instance();
    message_center.subscribe(joints_[static_cast<size_t>(GimbalJointType::YAW)].feedback_sub_, "/fb/motor/yaw");
    message_center.subscribe(joints_[static_cast<size_t>(GimbalJointType::BIG_YAW)].feedback_sub_, "/fb/motor/big_yaw");
    message_center.subscribe(joints_[static_cast<size_t>(GimbalJointType::PITCH)].feedback_sub_, "/fb/motor/pitch");
    message_center.subscribe(imu_state_.imu_sub_, "/fb/gimbal/imu");
    message_center.subscribe(slave_info_sub_.sub_, "/fb/board/host");
    message_center.subscribe(nav_mode_sub_.sub_, "/vision_nav_mode");

    message_center.subscribe(ref_sub_.gimbal_ref_sub_, "/gimbal_ref");
    message_center.subscribe(vision_sub_.vision_sub_, "/vision_cmd");
    message_center.subscribe(host_cmd_sub_.host_chassis_cmd_sub_, "/vision_chassis_cmd");

    message_center.subscribe(robot_status_sub_.robot_status_sub_, "/referee/robot_status");
    message_center.subscribe(shoot_data_sub_.shoot_data_sub_, "/referee/robot_shoot");
    message_center.subscribe(projectile_allowance_sub_.projectile_allowance_sub_, "/referee/bullet_remaining");

    message_center.register_topic(vision_pub_.vision_state_pub_, "/vision_state");

    param_update();
}

void Gimbal::param_update()
{
    joints_[static_cast<size_t>(GimbalJointType::YAW)].joint_control_.set_pid_params(param::gimbal::dual_pid::yaw.P_kp, param::gimbal::dual_pid::yaw.P_ki, param::gimbal::dual_pid::yaw.P_kd, param::gimbal::dual_pid::yaw.P_integral_limit, param::gimbal::dual_pid::yaw.P_max_output, param::gimbal::dual_pid::yaw.P_error_threshold,
        param::gimbal::dual_pid::yaw.V_kp, param::gimbal::dual_pid::yaw.V_ki, param::gimbal::dual_pid::yaw.V_kd, param::gimbal::dual_pid::yaw.V_integral_limit, param::gimbal::dual_pid::yaw.V_max_output, param::gimbal::dual_pid::yaw.V_error_threshold);

    joints_[static_cast<size_t>(GimbalJointType::BIG_YAW)].joint_control_.set_pid_params(param::gimbal::dual_pid::big_yaw.P_kp, param::gimbal::dual_pid::big_yaw.P_ki, param::gimbal::dual_pid::big_yaw.P_kd, param::gimbal::dual_pid::big_yaw.P_integral_limit, param::gimbal::dual_pid::big_yaw.P_max_output, param::gimbal::dual_pid::big_yaw.P_error_threshold,
        param::gimbal::dual_pid::big_yaw.V_kp, param::gimbal::dual_pid::big_yaw.V_ki, param::gimbal::dual_pid::big_yaw.V_kd, param::gimbal::dual_pid::big_yaw.V_integral_limit, param::gimbal::dual_pid::big_yaw.V_max_output, param::gimbal::dual_pid::big_yaw.V_error_threshold);

    joints_[static_cast<size_t>(GimbalJointType::PITCH)].joint_control_.set_pid_params(param::gimbal::dual_pid::pitch.P_kp, param::gimbal::dual_pid::pitch.P_ki, param::gimbal::dual_pid::pitch.P_kd, param::gimbal::dual_pid::pitch.P_integral_limit, param::gimbal::dual_pid::pitch.P_max_output, param::gimbal::dual_pid::pitch.P_error_threshold,
        param::gimbal::dual_pid::pitch.V_kp, param::gimbal::dual_pid::pitch.V_ki, param::gimbal::dual_pid::pitch.V_kd, param::gimbal::dual_pid::pitch.V_integral_limit, param::gimbal::dual_pid::pitch.V_max_output, param::gimbal::dual_pid::pitch.V_error_threshold);

    gimbal_imu_shift_ = param::gimbal::imu.horizontal_shift;
    gimbal_imu_shift_cos_ = std::cos(gimbal_imu_shift_ * std::numbers::pi_v<float> / 180.0f);
    gimbal_imu_shift_sin_ = std::sin(gimbal_imu_shift_ * std::numbers::pi_v<float> / 180.0f);

    pitch_gravity_w_[0] = param::gimbal::param.gravity_w1;
    pitch_gravity_w_[1] = param::gimbal::param.gravity_w2;
    pitch_gravity_w_[2] = param::gimbal::param.gravity_w3;
    big_yaw_add_angle_ = param::gimbal::patrol::big_yaw.add_angle;

    forward_compensation_[0] = param::gimbal::param.forward_compensation_yaw;
    forward_compensation_[1] = param::gimbal::param.forward_compensation_big_yaw;

    yaw_sine_wave_.set_amplitude(param::gimbal::patrol::yaw.amplitude * std::numbers::pi_v<float> / 180.0f);
    yaw_sine_wave_.set_frequency(1.f / param::gimbal::patrol::yaw.period);
    yaw_sine_wave_.set_offset(param::gimbal::patrol::yaw.offset * std::numbers::pi_v<float> / 180.0f);

    pitch_sine_wave_.set_amplitude(param::gimbal::patrol::pitch.amplitude * std::numbers::pi_v<float> / 180.0f);
    pitch_sine_wave_.set_frequency(1.f / param::gimbal::patrol::pitch.period);
    pitch_sine_wave_.set_offset(param::gimbal::patrol::pitch.offset * std::numbers::pi_v<float> / 180.0f);

    upper_pitch_sine_wave_.set_amplitude(param::gimbal::patrol::upper_pitch.amplitude * std::numbers::pi_v<float> / 180.0f);
    upper_pitch_sine_wave_.set_frequency(1.f / param::gimbal::patrol::upper_pitch.period);
    upper_pitch_sine_wave_.set_offset(param::gimbal::patrol::upper_pitch.offset * std::numbers::pi_v<float> / 180.0f);

    yaw_step_ramp.set_ramp(param::gimbal::param.yaw_ramp_rate);

    pitch_limit.pitch_limit_lpf_.set_param(param::gimbal::param.pitch_limit_lpf_alpha);

    MpcExtrapolator::Config config;
    config.enable_acc_ = false;
    config.enable_position_limit_ = false;
    mpc_extrapolator_[0].set_param(config);
    mpc_extrapolator_[1].set_param(config);

#if defined(LQR_CTRL)
    lqr_.set_J(param::gimbal::param.yaw_avg_J, param::gimbal::param.big_yaw_avg_J, param::gimbal::param.pitch_J);

    lqr_.get_motor_leso().set_param(param::gimbal::leso::big_yaw.b0, param::gimbal::leso::big_yaw.omega);

    lqr_.get_gyro_leso(GimbalLQR::AbsAxis::Yaw).set_param(param::gimbal::leso::yaw.b0, param::gimbal::leso::yaw.omega);
    lqr_.get_gyro_leso(GimbalLQR::AbsAxis::Pitch).set_param(param::gimbal::leso::pitch.b0, param::gimbal::leso::pitch.omega);

    MpcExtrapolator::Config yaw_config;
    MpcExtrapolator::Config pitch_config;

    yaw_config.max_velocity_ = param::gimbal::param.yaw_max_vel;
    yaw_config.enable_position_limit_ = false;
    pitch_config.max_velocity_ = param::gimbal::param.pitch_max_vel;
    pitch_config.enable_position_limit_ = false;

    lqr_.get_extrapolator(GimbalLQR::AbsAxis::Yaw).set_param(yaw_config);
    lqr_.get_extrapolator(GimbalLQR::AbsAxis::Pitch).set_param(pitch_config);

    lqr_.set_limit(param::gimbal::dual_pid::yaw.V_max_output, param::gimbal::dual_pid::big_yaw.V_max_output, param::gimbal::dual_pid::pitch.V_max_output);

    hand_lqr_ref_.initialized_ = false;
    hand_lqr_ref_.yaw_td_.reset();
    hand_lqr_ref_.pitch_td_.reset();
#elif defined(ENABLE_GIMBAL_LESO)
    leso_[0].reset();
    leso_[1].reset();
    leso_[0].set_param(param::gimbal::leso::yaw.b0, param::gimbal::leso::yaw.omega);
    leso_[1].set_param(param::gimbal::leso::pitch.b0, param::gimbal::leso::pitch.omega);

    big_yaw_leso_.reset();
    big_yaw_leso_.set_param(param::gimbal::leso::big_yaw.b0, param::gimbal::leso::big_yaw.omega);
#endif
}

void Gimbal::fix_imu()
{
    imu_state_.fixed_imu_info_.euler[0] = imu_state_.imu_info_.euler[0] * gimbal_imu_shift_cos_ - imu_state_.imu_info_.euler[1] * gimbal_imu_shift_sin_;
    imu_state_.fixed_imu_info_.euler[1] = imu_state_.imu_info_.euler[0] * gimbal_imu_shift_sin_ + imu_state_.imu_info_.euler[1] * gimbal_imu_shift_cos_;
    imu_state_.fixed_imu_info_.euler[2] = imu_state_.imu_info_.euler[2];

    imu_state_.fixed_imu_info_.accel[0] = imu_state_.imu_info_.accel[0] * gimbal_imu_shift_cos_ - imu_state_.imu_info_.accel[1] * gimbal_imu_shift_sin_;
    imu_state_.fixed_imu_info_.accel[1] = imu_state_.imu_info_.accel[0] * gimbal_imu_shift_sin_ + imu_state_.imu_info_.accel[1] * gimbal_imu_shift_cos_;
    imu_state_.fixed_imu_info_.accel[2] = imu_state_.imu_info_.accel[2];

    imu_state_.fixed_imu_info_.gyro[0] = imu_state_.imu_info_.gyro[0] * gimbal_imu_shift_cos_ - imu_state_.imu_info_.gyro[1] * gimbal_imu_shift_sin_;
    imu_state_.fixed_imu_info_.gyro[1] = imu_state_.imu_info_.gyro[0] * gimbal_imu_shift_sin_ + imu_state_.imu_info_.gyro[1] * gimbal_imu_shift_cos_;
    imu_state_.fixed_imu_info_.gyro[2] = imu_state_.imu_info_.gyro[2];
}

void Gimbal::feedback_update()
{
    motor_protect.motors_recover_flag = true;
    for (auto& joint : joints_) {
        if (joint.feedback_sub_.pop(joint.feedback_)) {
            joint.sub_timestamp_ = current_time;
            joint.alive_ = true;
        } else {
            if (current_time - joint.sub_timestamp_ > protect_timeout_s_) {
                joint.alive_ = false;
            }
        }
        motor_protect.motors_recover_flag = motor_protect.motors_recover_flag && joint.alive_;
    }

    if (!motor_protect.motors_recover_flag) {
        mode_ = app::AppState::OFFLINE;
        motor_protect.time = current_time;
    }

    if (imu_state_.imu_sub_.pop(imu_state_.imu_info_)) {
        imu_state_.sub_timestamp_ = current_time;
        fix_imu();
    } else {
        if (static_cast<float>(current_time) - imu_state_.sub_timestamp_ > protect_timeout_s_) {
            mode_ = app::AppState::OFFLINE;
        }
    }

    if (slave_info_sub_.sub_.pop(slave_info_sub_.info_)) {
        slave_info_sub_.sub_timestamp_ = current_time;
        slave_info_sub_.alive_ = true;
    } else {
        if (static_cast<float>(current_time) - slave_info_sub_.sub_timestamp_ > protect_timeout_s_) {
            slave_info_sub_.alive_ = false;
        }
    }

    status_[static_cast<size_t>(GimbalJointType::YAW)].angle_ = imu_state_.fixed_imu_info_.euler[static_cast<int>(AngleAxis::YAW)];
    status_[static_cast<size_t>(GimbalJointType::YAW)].speed_ = imu_state_.fixed_imu_info_.gyro[static_cast<int>(GyroAxis::YAW)] * std::cos(imu_state_.fixed_imu_info_.euler[static_cast<int>(AngleAxis::PITCH)]) - imu_state_.fixed_imu_info_.gyro[static_cast<int>(GyroAxis::ROLL)] * std::sin(imu_state_.fixed_imu_info_.euler[static_cast<int>(AngleAxis::PITCH)]);

    status_[static_cast<size_t>(GimbalJointType::BIG_YAW)].angle_ = status_[static_cast<size_t>(GimbalJointType::YAW)].angle_ - joints_[static_cast<size_t>(GimbalJointType::YAW)].feedback_.angle;

    status_[static_cast<size_t>(GimbalJointType::BIG_YAW)].speed_ = status_[static_cast<size_t>(GimbalJointType::YAW)].speed_ - joints_[static_cast<size_t>(GimbalJointType::YAW)].feedback_.speed;

    status_[static_cast<size_t>(GimbalJointType::PITCH)].angle_ = imu_state_.fixed_imu_info_.euler[static_cast<int>(AngleAxis::PITCH)];
    status_[static_cast<size_t>(GimbalJointType::PITCH)].speed_ = imu_state_.fixed_imu_info_.gyro[static_cast<int>(GyroAxis::PITCH)];

#if defined(LQR_CTRL)
    lqr_status_.angle[0] = status_[0].angle_;
    lqr_status_.angle[1] = joints_[0].feedback_.angle;
    lqr_status_.angle[2] = status_[2].angle_;
    lqr_status_.speed[0] = status_[0].speed_;
    lqr_status_.speed[1] = joints_[0].feedback_.speed;
    lqr_status_.speed[2] = status_[2].speed_;

    lqr_.update_status(lqr_status_, controller_period_);
#endif
}

void Gimbal::set_different_param(uint8_t mode)
{
    if (mode == 1) {
        joints_[static_cast<size_t>(GimbalJointType::PITCH)].joint_control_.set_pid_params(param::gimbal::dual_pid::pitch.P_kp, param::gimbal::dual_pid::pitch.P_ki, param::gimbal::dual_pid::pitch.P_kd, param::gimbal::dual_pid::pitch.P_integral_limit, param::gimbal::dual_pid::pitch.P_max_output, param::gimbal::dual_pid::pitch.P_error_threshold,
            param::gimbal::dual_pid::pitch.V_kp, param::gimbal::dual_pid::pitch.V_ki, param::gimbal::dual_pid::pitch.V_kd, param::gimbal::dual_pid::pitch.V_integral_limit, param::gimbal::dual_pid::pitch.V_max_output, param::gimbal::dual_pid::pitch.V_error_threshold);
    } else {
        joints_[static_cast<size_t>(GimbalJointType::PITCH)].joint_control_.set_pid_params(param::gimbal::dual_pid::pitch.P_kp, param::gimbal::dual_pid::pitch.P_ki, param::gimbal::dual_pid::pitch.P_kd, param::gimbal::dual_pid::pitch.P_integral_limit, param::gimbal::dual_pid::pitch.P_max_output, param::gimbal::dual_pid::pitch.P_error_threshold,
            param::gimbal::dual_pid::pitch.V_kp, 0.0, param::gimbal::dual_pid::pitch.V_kd, 0.0, param::gimbal::dual_pid::pitch.V_max_output, param::gimbal::dual_pid::pitch.V_error_threshold);
    }
}

void Gimbal::ref_update()
{
    if (nav_mode_sub_.sub_.pop(nav_mode_sub_.info_)) {
        nav_mode_sub_.sub_timestamp_ = current_time;
        nav_mode_sub_.alive_ = true;
    } else {
        if (current_time - nav_mode_sub_.sub_timestamp_ > host_protect_timeout_s_) {
            nav_mode_sub_.alive_ = false;
        }
    }

    if (nav_mode_sub_.alive_) {
        pitch_patrol_standard_flag_ = ((nav_mode_sub_.info_ & 0x01) == 1);
    }

    if (ref_sub_.gimbal_ref_sub_.pop(ref_sub_.gimbal_ref_)) {
        ref_sub_.sub_timestamp_ = current_time;
        ref_sub_.alive_ = true;

    } else if (current_time - ref_sub_.sub_timestamp_ > protect_timeout_s_) {
        ref_sub_.alive_ = false;
    }

    if (last_state != ref_sub_.gimbal_ref_.state) {
        mode_change_flag = true;
        last_state = ref_sub_.gimbal_ref_.state;
        remote_ref_.pitch_target = 0;
    }

    if (host_cmd_sub_.host_chassis_cmd_sub_.pop(host_cmd_sub_.host_chassis_cmd_)) {
        host_cmd_sub_.sub_timestamp_ = current_time;
        host_cmd_sub_.alive_ = true;
    } else {
        if (static_cast<float>(current_time) - host_cmd_sub_.sub_timestamp_ > protect_timeout_s_) {
            host_cmd_sub_.alive_ = false;
        }
    }

    if (ref_sub_.alive_) {
        switch (ref_sub_.gimbal_ref_.state) {
        case AppState::HAND: {
            set_different_param(0);

            first_in_sine_wave = true;

            if (!is_yaw_over()) {
                remote_ref_.yaw_target += ref_sub_.gimbal_ref_.yaw_offset;
            }
            remote_ref_.big_yaw_target = remote_ref_.yaw_target;
            remote_ref_.pitch_target += ref_sub_.gimbal_ref_.pitch_abs;
        } break;
        case AppState::GAME: {
            if (vision_sub_.vision_sub_.pop(vision_sub_.vision_cmd_)) {
                auto vision_time_uint = algorithm::time::get_current_time_ms_uint();

                set_different_param(vision_sub_.vision_cmd_.mode);

                vision_sub_.sub_timestamp_ = current_time;

                if (vision_sub_.vision_cmd_.mode == 1) {
                    mpc_extrapolator_[static_cast<std::size_t>(ACTIVE_JOINT_AXIS::YAW)].update_mpc_reference(vision_sub_.vision_cmd_.yaw, vision_sub_.vision_cmd_.yaw_vel, vision_sub_.vision_cmd_.yaw_acc, vision_time_uint);

                    mpc_extrapolator_[static_cast<std::size_t>(ACTIVE_JOINT_AXIS::PITCH)].update_mpc_reference(vision_sub_.vision_cmd_.pitch, vision_sub_.vision_cmd_.pitch_vel, vision_sub_.vision_cmd_.pitch_acc, vision_time_uint);

                    first_in_sine_wave = true;
                    // vision_set_ff(vision_sub_.vision_cmd_.yaw_vel, vision_sub_.vision_cmd_.yaw_acc, vision_sub_.vision_cmd_.pitch_vel, vision_sub_.vision_cmd_.pitch_acc);
                    if (!is_yaw_over()) {
                        float yaw_target = vision_sub_.vision_cmd_.yaw;
                        float yaw_offset = vision_sub_.vision_cmd_.yaw - status_[0].angle_;
                        float yaw_offset_abs = std::abs(yaw_offset);
                        constexpr float pi_point_5 = std::numbers::pi_v<float> * 0.5f;
                        constexpr float low_limit = std::numbers::pi_v<float> / 6.f;

                        if (yaw_offset_abs > pi_point_5) {
                            yaw_ramp_flag = true;
                            yaw_step_base = status_[0].angle_;
                            yaw_step_ramp.set_target(yaw_offset);
                        } else if (yaw_offset_abs < low_limit) {
                            yaw_ramp_flag = false;
                            yaw_step_ramp.clear_ramp();
                        }

                        if (yaw_ramp_flag) {
                            yaw_step_ramp.update_target();
                            yaw_target = yaw_step_base + yaw_step_ramp.get_ramp_target();
                            vision_gimbal_status_ = VisionGimbalStatus::BIGQUCIK;
                        } else {
                            vision_gimbal_status_ = VisionGimbalStatus::NORMAL;
                        }

                        remote_ref_.yaw_target = yaw_target;
                    }
                    remote_ref_.pitch_target = vision_sub_.vision_cmd_.pitch;

                    remote_ref_.big_yaw_target = remote_ref_.yaw_target;

                } else if (vision_sub_.vision_cmd_.mode == 2) {
                    vision_gimbal_status_ = VisionGimbalStatus::PATROL;

                    vision_set_ff(0.0, 0.0, 0.0, 0.0);

                    if (first_in_sine_wave) {
                        first_in_sine_wave = false;
                        yaw_sine_wave_.clear();
                        pitch_sine_wave_.clear();
                        upper_pitch_sine_wave_.clear();
                    }

                    yaw_sine_wave_.set_offset(status_[static_cast<std::size_t>(GimbalJointType::BIG_YAW)].angle_);

                    remote_ref_.yaw_target = yaw_sine_wave_.update(current_time);

                    if (pitch_patrol_standard_flag_) {
                        remote_ref_.pitch_target = upper_pitch_sine_wave_.update(current_time);
                    } else {
                        remote_ref_.pitch_target = pitch_sine_wave_.update(current_time);
                    }

                    remote_ref_.big_yaw_target += big_yaw_add_angle_;
                } else {
                    vision_set_ff(0.0, 0.0, 0.0, 0.0);
                    first_in_sine_wave = true;

                    remote_ref_.big_yaw_target = status_[static_cast<std::size_t>(GimbalJointType::YAW)].real_ref_;
                }
            } else if (static_cast<float>(current_time) - vision_sub_.sub_timestamp_ > host_protect_timeout_s_) {
                vision_set_ff(0.0, 0.0, 0.0, 0.0);
                first_in_sine_wave = true;
            }
        } break;
        default: {
            first_in_sine_wave = true;

            remote_ref_.yaw_target = status_[static_cast<size_t>(GimbalJointType::YAW)].angle_;
            remote_ref_.big_yaw_target = remote_ref_.yaw_target;
            remote_ref_.pitch_target = status_[static_cast<size_t>(GimbalJointType::PITCH)].angle_;
        } break;
        }

        if (mode_ != AppState::OFFLINE) {
            adaptive_pitch_limit(joints_[static_cast<std::size_t>(GimbalJointType::PITCH)].feedback_.angle, imu_state_.fixed_imu_info_.euler[static_cast<std::size_t>(AngleAxis::PITCH)]);
        } else {
            adaptive_pitch_limit(0.0f, 0.0f);
        }

        remote_ref_.pitch_target = std::clamp(remote_ref_.pitch_target, pitch_limit.lo, pitch_limit.hi);

        ref_update(remote_ref_.yaw_target, remote_ref_.big_yaw_target, remote_ref_.pitch_target, ref_sub_.gimbal_ref_.state);
    } else {
        first_in_sine_wave = true;

        mode_ = app::AppState::OFFLINE;
    }
}

void Gimbal::ref_update(float yaw_ref, float big_yaw_ref, float pitch_ref, app::AppState mode)
{
    status_[static_cast<std::size_t>(GimbalJointType::YAW)].ref_temp_ = yaw_ref;
    status_[static_cast<std::size_t>(GimbalJointType::BIG_YAW)].ref_temp_ = big_yaw_ref;
    status_[static_cast<std::size_t>(GimbalJointType::PITCH)].ref_temp_ = pitch_ref;

    mode_ = mode;
}

void Gimbal::referee_update()
{
    if (robot_status_sub_.robot_status_sub_.pop(robot_status_sub_.robot_status_)) {
        robot_status_sub_.sub_timestamp_ = current_time;
    }

    if (projectile_allowance_sub_.projectile_allowance_sub_.pop(projectile_allowance_sub_.projectile_allowance_)) {
        projectile_allowance_sub_.sub_timestamp_ = current_time;
    }

    if (shoot_data_sub_.shoot_data_sub_.pop(shoot_data_sub_.shoot_data_)) {
        shoot_data_sub_.sub_timestamp_ = current_time;
    }
}

void Gimbal::vision_set_ff(float yaw_vel_ff, float yaw_acc_ff, float pitch_vel_ff, float pitch_acc_ff)
{
    vision_ff_[static_cast<std::size_t>(GimbalJointType::YAW)].vel_ff_ = yaw_vel_ff;
    vision_ff_[static_cast<std::size_t>(GimbalJointType::YAW)].acc_ff_ = yaw_acc_ff;
    vision_ff_[static_cast<std::size_t>(GimbalJointType::BIG_YAW)].vel_ff_ = 0.0f;
    vision_ff_[static_cast<std::size_t>(GimbalJointType::BIG_YAW)].acc_ff_ = 0.0f;
    vision_ff_[static_cast<std::size_t>(GimbalJointType::PITCH)].vel_ff_ = pitch_vel_ff;
    vision_ff_[static_cast<std::size_t>(GimbalJointType::PITCH)].acc_ff_ = pitch_acc_ff;
}

void Gimbal::ctrl_compute()
{
    if (mode_ == app::AppState::PROTECT || mode_ == app::AppState::OFFLINE) {
        for (std::size_t i = 0; i < joints_.size(); ++i) {
            joints_[i].joint_control_.reset();
        }

#if defined(LQR_CTRL)
        hand_lqr_ref_.initialized_ = false;
        hand_lqr_ref_.yaw_td_.reset();
        hand_lqr_ref_.pitch_td_.reset();
        lqr_.reset();
#elif defined(ENABLE_GIMBAL_LESO)
        for (std::size_t i = 0; i < 2; ++i) {
            mpc_extrapolator_[i].reset();
        }
        for (auto& leso : leso_) {
            leso.reset();
        }
        big_yaw_leso_.reset();
#endif

        return;
    }

#if defined(PITCH_FRE_SWEEP)
    static algorithm::math::wave::chirp::Chirp pitch_chirp_(3, 50, 3, 0.4, 0.0);
    for (std::size_t i = 0; i < joints_.size(); ++i) {
        if (i == static_cast<std::size_t>(GimbalJointType::PITCH)) {
            constexpr float max_limit = 20.0f * std::numbers::pi_v<float> / 180.0f;
            if (std::abs(status_[i].angle_) > max_limit) {
                status_[i].output_ = 0.0f;
            } else {
                pitch_chirp_.compute(controller_period_);
                status_[i].output_ = pitch_chirp_.get_output();
            }
        } else {
            joints_[i].joint_control_.algorithm_compute(
                status_[i].real_ref_,
                status_[i].angle_,
                status_[i].speed_, vision_ff_[i].vel_ff_, vision_ff_[i].acc_ff_);
            status_[i].output_ = joints_[i].joint_control_.out();
        }
    }
    float data[2] = { status_[2].output_, status_[2].speed_ };
    debug::vofa_plus::VofaPlus::handler()->print(data, 2);
    status_[static_cast<std::size_t>(GimbalJointType::PITCH)].output_ += gravity_compensation;
    float limit = joints_[static_cast<std::size_t>(GimbalJointType::PITCH)].joint_control_.control_.pid_[1].get_param().output_limit_;
    status_[static_cast<std::size_t>(GimbalJointType::PITCH)].output_ = std::clamp(status_[static_cast<std::size_t>(GimbalJointType::PITCH)].output_, -limit, limit);

#elif defined(YAW_FRE_SWEEP)
    static algorithm::math::wave::chirp::Chirp yaw_chirp_(3, 100, 20, 0.4, 0.0);
    static uint8_t count = 0;
    constexpr float pitch_add = -5.0f * std::numbers::pi_v<float> / 180.f;
    static float pitch_offset = 0.0f;
    static int pori = 1;
    static float wait_timer = 0.0f;
    constexpr float SETTLING_TIME = 1.5f; // 给 Pitch 留出 1.5 秒的稳定时间

    if (yaw_chirp_.is_finished()) {
        yaw_chirp_.reset();
        wait_timer = current_time;
        count += pori;
        if (count >= 6) {
            pori = -1;
        } else if (count <= 0) {
            pori = 1;
        }
    }
    pitch_offset = pitch_add * count;

    if (current_time - wait_timer >= SETTLING_TIME) {
        yaw_chirp_.compute(controller_period_);
        status_[0].output_ = yaw_chirp_.get_output();

        float speed = imu_state_.fixed_imu_info_.euler[2] * std::cos(status_[2].angle_) - imu_state_.fixed_imu_info_.euler[0] * std::sin(status_[2].angle_);
        float data[3] = { status_[2].angle_, status_[0].output_, speed };
        debug::vofa_plus::VofaPlus::handler()->print(data, 3);
    }

    joints_[1].joint_control_.algorithm_compute(
        0.0f,
        status_[1].angle_,
        status_[1].speed_, vision_ff_[1].vel_ff_, vision_ff_[1].acc_ff_);
    status_[1].output_ = joints_[1].joint_control_.out();

    joints_[2].joint_control_.algorithm_compute(
        pitch_offset,
        status_[2].angle_,
        status_[2].speed_, vision_ff_[2].vel_ff_, vision_ff_[2].acc_ff_);
    status_[2].output_ = joints_[2].joint_control_.out() + gravity_compensation;

    float limit = joints_[static_cast<std::size_t>(GimbalJointType::PITCH)].joint_control_.control_.pid_[1].get_param().output_limit_;
    status_[static_cast<std::size_t>(GimbalJointType::PITCH)].output_ = std::clamp(status_[static_cast<std::size_t>(GimbalJointType::PITCH)].output_, -limit, limit);
#elif defined(BIG_YAW_FRE_SWEEP)
    static algorithm::math::wave::chirp::Chirp big_yaw_chirp_(1, 10, 2, 1.0, 0.0);
    static uint8_t count = 0;
    constexpr float pitch_add = -5.0f * std::numbers::pi_v<float> / 180.f;
    static float pitch_offset = 0.0f;
    static int pori = 1;
    static float wait_timer = 0.0f;
    constexpr float SETTLING_TIME = 1.5f; // 给 Pitch 留出 1.5 秒的稳定时间

    if (big_yaw_chirp_.is_finished()) {
        big_yaw_chirp_.reset();
        wait_timer = current_time;
        count += pori;
        if (count >= 6) {
            pori = -1;
        } else if (count <= 0) {
            pori = 1;
        }
    }
    pitch_offset = pitch_add * count;

    float current_time = current_time;
    if (current_time - wait_timer >= SETTLING_TIME) {
        big_yaw_chirp_.compute(controller_period_);
        status_[1].output_ = big_yaw_chirp_.get_output();
        float data[3] = { status_[2].angle_, status_[1].output_, joints_[1].feedback_.speed };
        debug::vofa_plus::VofaPlus::handler()->print(data, 3);
    }

    // joints_[0].joint_control_.algorithm_compute(
    //     0.0f,
    //     status_[0].angle_,
    //     status_[0].speed_, vision_ff_[0].vel_ff_, vision_ff_[0].acc_ff_);
    // status_[0].output_ = joints_[0].joint_control_.out();

    joints_[2].joint_control_.algorithm_compute(
        pitch_offset,
        status_[2].angle_,
        status_[2].speed_, vision_ff_[2].vel_ff_, vision_ff_[2].acc_ff_);
    status_[2].output_ = -joints_[2].joint_control_.out() + gravity_compensation;

    status_[static_cast<std::size_t>(GimbalJointType::PITCH)].output_ -= leso_[static_cast<std::size_t>(GimbalJointType::PITCH)].get_disturbance_torque();
    float limit = joints_[static_cast<std::size_t>(GimbalJointType::PITCH)].joint_control_.control_.pid_[1].get_param().output_limit_;
    status_[static_cast<std::size_t>(GimbalJointType::PITCH)].output_ = std::clamp(status_[static_cast<std::size_t>(GimbalJointType::PITCH)].output_, -limit, limit);
#elif defined(PITCH_GRAVITY_SWEEP)
    // static algorithm::math::wave::triangle::Triangle triangle(50.0f, 30.0f * std::numbers::pi_v<float> / 180.f, 0);
    // triangle.compute(controller_period_);
    static algorithm::math::wave::chirp::Chirp chirp(1, 50, 20, 0.4, 0);
    if (chirp.is_finished()) {
        chirp.reset();
    }

    chirp.compute(controller_period_);
    for (std::size_t i = 0; i < joints_.size(); ++i) {
        if (i == static_cast<std::size_t>(GimbalJointType::PITCH)) {
            // joints_[i].joint_control_.algorithm_compute(
            //     triangle.get_output(),
            //     status_[i].angle_,
            //     status_[i].speed_, vision_ff_[i].vel_ff_, vision_ff_[i].acc_ff_);
            status_[i].output_ = gravity_compensation + chirp.get_output();
        } else {
            joints_[i].joint_control_.algorithm_compute(
                status_[i].real_ref_,
                status_[i].angle_,
                status_[i].speed_, vision_ff_[i].vel_ff_, vision_ff_[i].acc_ff_);
            status_[i].output_ = joints_[i].joint_control_.out();
        }
    }

    float data[4] = { chirp.get_output(), status_[2].speed_, status_[2].angle_, gravity_compensation };
    debug::vofa_plus::VofaPlus::handler()->print(data, 4);
#elif defined(LQR_CTRL)
    lqr_.injection_feedforward(0.f, slave_info_sub_.alive_ && slave_info_sub_.info_.imu_alive ? param::gimbal::param.big_yaw_chassis_compensation * slave_info_sub_.info_.imu_gyro[2] : 0.0f, gravity_compensation);
    lqr_cmd_ = lqr_.run_control_loop(current_time * 1000.f);

    for (std::size_t i = 0; i < 3; i++) {
        status_[i].output_ = lqr_cmd_.cmd[i];
    }

    status_[1].output_ = -status_[1].output_;
#elif defined(ENABLE_GIMBAL_LESO)
    leso_[static_cast<std::size_t>(ACTIVE_JOINT_AXIS::YAW)].update(status_[static_cast<std::size_t>(GimbalJointType::YAW)].speed_, status_[0].output_, controller_period_);
    leso_[static_cast<std::size_t>(ACTIVE_JOINT_AXIS::PITCH)].update(status_[static_cast<std::size_t>(GimbalJointType::PITCH)].speed_, pitch_cmd_without_gravity_, controller_period_);
    big_yaw_leso_.update(status_[static_cast<std::size_t>(GimbalJointType::BIG_YAW)].angle_, big_yaw_cmd_without_ff_, controller_period_);

    for (std::size_t i = 0; i < 3; ++i) {
        joints_[i].joint_control_.algorithm_compute(
            status_[i].real_ref_,
            status_[i].angle_,
            status_[i].speed_, vision_ff_[i].vel_ff_, vision_ff_[i].acc_ff_);

        status_[i].output_ = joints_[i].joint_control_.out();
    }

    float limit = joints_[0].joint_control_.control_.pid_[1].get_param().output_limit_;
    ;
    status_[0].output_ -= leso_[static_cast<std::size_t>(ACTIVE_JOINT_AXIS::YAW)].get_disturbance_torque();
    yaw_cmd_without_big_yaw_ff_ = status_[0].output_;
    status_[0].output_ = std::clamp(status_[0].output_, -limit, limit);

    limit = joints_[1].joint_control_.control_.pid_[1].get_param().output_limit_;
    big_yaw_cmd_without_ff_ = status_[1].output_;
    status_[1].output_ += slave_info_sub_.alive_ && slave_info_sub_.info_.imu_alive ? param::gimbal::param.big_yaw_chassis_compensation * slave_info_sub_.info_.imu_gyro[2] : 0.0f;
    status_[1].output_ = std::clamp(status_[1].output_, -limit, limit);

    limit = joints_[2].joint_control_.control_.pid_[1].get_param().output_limit_;

    // status_[2].output_ -= leso_[static_cast<std::size_t>(ACTIVE_JOINT_AXIS::PITCH)].get_disturbance_torque();
    pitch_cmd_without_gravity_ = status_[2].output_;
    status_[2].output_ += (gravity_compensation);

    status_[2].output_ = std::clamp(status_[2].output_, -limit, limit);
#else
    for (std::size_t i = 0; i < 3; ++i) {
        joints_[i].joint_control_.algorithm_compute(
            status_[i].real_ref_,
            status_[i].angle_,
            status_[i].speed_, vision_ff_[i].vel_ff_, vision_ff_[i].acc_ff_);

        status_[i].output_ = joints_[i].joint_control_.out();
    }

    status_[1].output_ += slave_info_sub_.alive_ && slave_info_sub_.info_.imu_alive ? param::gimbal::param.big_yaw_chassis_compensation * slave_info_sub_.info_.imu_gyro[2] : 0.0f;

    float limit = joints_[2].joint_control_.control_.pid_[1].get_param().output_limit_;

    status_[2].output_ += (gravity_compensation);

    status_[2].output_ = std::clamp(status_[2].output_, -limit, limit);
#endif
}

void Gimbal::motor_soft_start()
{
    if (motor_protect.motors_recover_flag) {
        if (current_time - motor_protect.time < 0.5f) {
            mode_ = AppState::OFFLINE;
            motor_protect.keep_protect_flag = true;
        } else {
            motor_protect.keep_protect_flag = false;
        }
    } else {
        mode_ = AppState::OFFLINE;
        motor_protect.keep_protect_flag = true;
    }
}

void Gimbal::gimbal_controller(float controller_period)
{
    controller_period_ = controller_period > 1e-6f ? controller_period : 1e-6f;
    current_time = algorithm::time::get_current_time_ns() * 1e-9f;

    referee_update();
    ref_update();

    feedback_update();

    motor_soft_start();

    if (mode_ != AppState::OFFLINE) {
        pitch_cos = std::cos(status_[static_cast<std::size_t>(GimbalJointType::PITCH)].angle_);

        gravity_compensation = pitch_gravity_w_[0] * std::sin(status_[static_cast<std::size_t>(GimbalJointType::PITCH)].angle_) + pitch_gravity_w_[1] * pitch_cos + pitch_gravity_w_[2];
    } else {
        gravity_compensation = 0.0f;
    }

    mode_map_[mode_]();
    ctrl_compute();

    for (size_t i = 0; i < joints_.size(); ++i) {
        joints_[i].output_ = status_[i].output_;
    }

    send_ctrl();

    vision_pub();
}

void Gimbal::send_ctrl()
{
    if (motor_protect.keep_protect_flag) {
        return;
    }

    auto visit_func = [](const CanConfig& cfg, const float cmd) {
        module::can_manager::Type type;
        switch (cfg.which_can) {
        case 1:
            type = module::can_manager::Type::CANBus1;
            break;
        case 2:
            type = module::can_manager::Type::CANBus2;
            break;
        default:
            type = module::can_manager::Type::CANBus3;
            break;
        }

        std::visit([cmd, type](auto& active_info) {
            using InfoType = std::decay_t<decltype(active_info)>;

            if constexpr (std::is_same_v<InfoType, module::can_motor::MotorBase*>) {
                if (active_info == nullptr)
                    return;

                active_info->write_can_cmd(cmd);
                module::can_manager::CanManager::handle()->update_packet_data(type, active_info->can_data_format);
            } else if constexpr (std::is_same_v<InfoType, module::cap::Cap*>) {
                if (active_info == nullptr)
                    return;

                active_info->update_chassis_power(cmd);
                module::can_manager::CanManager::handle()->update_packet_data(type, active_info->format_);
            }
        },
            cfg.ptr);
    };

    visit_func(g_can_configs[static_cast<std::size_t>(CanName::yaw)], joints_[static_cast<std::size_t>(GimbalJointType::YAW)].output_);
    visit_func(g_can_configs[static_cast<std::size_t>(CanName::big_yaw)], joints_[static_cast<std::size_t>(GimbalJointType::BIG_YAW)].output_);
    visit_func(g_can_configs[static_cast<std::size_t>(CanName::pitch)], joints_[static_cast<std::size_t>(GimbalJointType::PITCH)].output_);
}

void Gimbal::vision_pub()
{
    constexpr float TWO_PI = 2.0f * std::numbers::pi_v<float>;

    vision_pub_.vision_state_.yaw = status_[static_cast<std::size_t>(GimbalJointType::YAW)].angle_;
    vision_pub_.vision_state_.pitch = status_[static_cast<std::size_t>(GimbalJointType::PITCH)].angle_;
    vision_pub_.vision_state_.yaw_vel = status_[static_cast<std::size_t>(GimbalJointType::YAW)].speed_;
    vision_pub_.vision_state_.pitch_vel = status_[static_cast<std::size_t>(GimbalJointType::PITCH)].speed_;
    vision_pub_.vision_state_.enemy_color = robot_status_sub_.robot_status_.robot_id > 99 ? 'R' : 'B';
    vision_pub_.vision_state_.big_yaw_relative_to_yaw_angle = joints_[static_cast<std::size_t>(GimbalJointType::YAW)].feedback_.angle;
    vision_pub_.vision_state_.bullet_speed = shoot_data_sub_.shoot_data_.initial_speed;
    vision_pub_.vision_state_.bullet_count = projectile_allowance_sub_.projectile_allowance_.projectile_allowance_17mm;

    float roll = imu_state_.fixed_imu_info_.euler[static_cast<int>(AngleAxis::ROLL)];
    float pitch = imu_state_.fixed_imu_info_.euler[static_cast<int>(AngleAxis::PITCH)];
    float yaw = std::remainder(imu_state_.fixed_imu_info_.euler[static_cast<int>(AngleAxis::YAW)], TWO_PI);

    float cy = std::cos(yaw * 0.5f);
    float sy = std::sin(yaw * 0.5f);
    float cp = std::cos(pitch * 0.5f);
    float sp = std::sin(pitch * 0.5f);
    float cr = std::cos(roll * 0.5f);
    float sr = std::sin(roll * 0.5f);

    vision_pub_.vision_state_.q[0] = cr * cp * cy + sr * sp * sy;
    vision_pub_.vision_state_.q[1] = sr * cp * cy - cr * sp * sy;
    vision_pub_.vision_state_.q[2] = cr * sp * cy + sr * cp * sy;
    vision_pub_.vision_state_.q[3] = cr * cp * sy - sr * sp * cy;

    vision_pub_.vision_state_pub_.publish(vision_pub_.vision_state_);
}

void Gimbal::protect_mode()
{
    for (size_t i = 0; i < joints_.size(); ++i) {
        joints_[i].joint_control_.reset();
    }

    for (size_t i = 0; i < status_.size(); ++i) {
        if (i == static_cast<std::size_t>(GimbalJointType::PITCH)) {
            status_[i].output_ = gravity_compensation;
        } else {
            status_[i].output_ = 0.0f;
        }
    }
    for (size_t i = 0; i < joints_.size(); ++i) {
        status_[i].real_ref_ = status_[i].ref_temp_ = status_[i].angle_;
    }
    remote_ref_.yaw_target = status_[0].real_ref_;
    remote_ref_.big_yaw_target = status_[1].real_ref_;
    remote_ref_.pitch_target = status_[2].real_ref_;
}

void Gimbal::hand_mode()
{
    if (mode_change_flag) {
        vision_set_ff(0.0f, 0.0f, 0.0f, 0.0f);
        yaw_sine_wave_.clear();
        pitch_sine_wave_.clear();
        upper_pitch_sine_wave_.clear();
        mode_change_flag = false;

#if defined(ENABLE_GIMBAL_LESO)
        for (auto& extrapolator : mpc_extrapolator_) {
            extrapolator.reset();
        }
#endif
    }

#if defined(LQR_CTRL)
    const bool need_td_reinit = !hand_lqr_ref_.initialized_;
    constexpr float td_h0_scale = 3.0f;
    constexpr float td_velocity_rise_time_s = 0.1f;
    const float td_h = std::max(controller_period_, 1e-4f);
    const float td_h0 = td_h * td_h0_scale;
    const float yaw_td_r = std::max(param::gimbal::param.yaw_max_vel / td_velocity_rise_time_s, 1.0f);
    const float pitch_td_r = std::max(param::gimbal::param.pitch_max_vel / td_velocity_rise_time_s, 1.0f);

    hand_lqr_ref_.yaw_td_.set_param(yaw_td_r, td_h, td_h0);
    hand_lqr_ref_.pitch_td_.set_param(pitch_td_r, td_h, td_h0);

    if (need_td_reinit) {
        hand_lqr_ref_.yaw_td_.reset(status_[static_cast<std::size_t>(GimbalJointType::YAW)].angle_);
        hand_lqr_ref_.pitch_td_.reset(status_[static_cast<std::size_t>(GimbalJointType::PITCH)].angle_);
        hand_lqr_ref_.initialized_ = true;
    }

    hand_lqr_ref_.yaw_td_.update(status_[static_cast<std::size_t>(GimbalJointType::YAW)].ref_temp_);
    hand_lqr_ref_.pitch_td_.update(status_[static_cast<std::size_t>(GimbalJointType::PITCH)].ref_temp_);

    for (std::size_t i = 0; i < 3; i++) {
        status_[i].real_ref_ = status_[i].ref_temp_;
    }
    status_[static_cast<std::size_t>(GimbalJointType::YAW)].real_ref_ = hand_lqr_ref_.yaw_td_.get_position();
    status_[static_cast<std::size_t>(GimbalJointType::PITCH)].real_ref_ = hand_lqr_ref_.pitch_td_.get_position();

    MpcExtrapolator::OutputTarget yaw_target;
    yaw_target.p = hand_lqr_ref_.yaw_td_.get_position();
    yaw_target.v = hand_lqr_ref_.yaw_td_.get_velocity();
    yaw_target.a = hand_lqr_ref_.yaw_td_.get_acceleration();

    MpcExtrapolator::OutputTarget pitch_target;
    pitch_target.p = hand_lqr_ref_.pitch_td_.get_position();
    pitch_target.v = hand_lqr_ref_.pitch_td_.get_velocity();
    pitch_target.a = hand_lqr_ref_.pitch_td_.get_acceleration();

    lqr_.set_direct_targets(yaw_target, pitch_target);
#elif defined(ENABLE_GIMBAL_LESO)
    static bool first_enter = true;
    static float yaw_temp = 0.0f;

    if (std::abs(status_[0].angle_ - status_[1].angle_) > 45.0f / 180.0f * std::numbers::pi_v<float>) {
        yaw_over_flag = true;
    }

    if (std::abs(status_[0].angle_ - status_[1].angle_) < 5.0f / 180.0f * std::numbers::pi_v<float>) {
        yaw_over_flag = false;
    }

    if (yaw_over_flag) {
        if (first_enter) {
            yaw_temp = status_[static_cast<int>(GimbalJointType::YAW)].angle_;
            first_enter = false;
        }
        status_[0].real_ref_ = yaw_temp;
        status_[0].ref_temp_ = yaw_temp;

        for (size_t i = 1; i < joints_.size(); ++i) {
            status_[i].real_ref_ = status_[i].ref_temp_;
        }
    } else {
        first_enter = true;
        for (size_t i = 0; i < joints_.size(); ++i) {
            status_[i].real_ref_ = status_[i].ref_temp_;
        }
    }
#else
    static bool first_enter = true;
    static float yaw_temp = 0.0f;

    if (std::abs(status_[0].angle_ - status_[1].angle_) > 90.0f / 180.0f * std::numbers::pi_v<float>) {
        yaw_over_flag = true;
    }

    if (std::abs(status_[0].angle_ - status_[1].angle_) < 5.0f / 180.0f * std::numbers::pi_v<float>) {
        yaw_over_flag = false;
    }

    if (yaw_over_flag) {
        if (first_enter) {
            yaw_temp = status_[static_cast<int>(GimbalJointType::YAW)].angle_;
            first_enter = false;
        }
        status_[0].real_ref_ = yaw_temp;
        status_[0].ref_temp_ = yaw_temp;

        for (size_t i = 1; i < joints_.size(); ++i) {
            status_[i].real_ref_ = status_[i].ref_temp_;
        }
    } else {
        first_enter = true;
        for (size_t i = 0; i < joints_.size(); ++i) {
            status_[i].real_ref_ = status_[i].ref_temp_;
        }
    }
#endif
}

void Gimbal::game_mode()
{
    if (mode_change_flag) {
        vision_set_ff(0.0f, 0.0f, 0.0f, 0.0f);
        yaw_sine_wave_.clear();
        pitch_sine_wave_.clear();
        upper_pitch_sine_wave_.clear();
        mode_change_flag = false;
    }

#if defined(LQR_CTRL)
    for (std::size_t i = 0; i < 3; i++) {
        status_[i].real_ref_ = status_[i].ref_temp_;
    }

    float p[2] = { status_[0].real_ref_, status_[2].real_ref_ };

    float v[2] = { vision_ff_[static_cast<std::size_t>(GimbalJointType::YAW)].vel_ff_, vision_ff_[static_cast<std::size_t>(GimbalJointType::PITCH)].vel_ff_ };
    float a[2] = { vision_ff_[static_cast<std::size_t>(GimbalJointType::YAW)].acc_ff_, vision_ff_[static_cast<std::size_t>(GimbalJointType::PITCH)].acc_ff_ };

    float timestamp = vision_sub_.sub_timestamp_;
    lqr_.on_mpc_packet_received(p, v, a, timestamp * 1000.f);
#elif defined(ENABLE_GIMBAL_LESO)
    static bool first_enter = true;
    static float yaw_temp = 0.0f;

    if (std::abs(status_[0].angle_ - status_[1].angle_) > 45.0f / 180.0f * std::numbers::pi_v<float>) {
        yaw_over_flag = true;
    }

    if (std::abs(status_[0].angle_ - status_[1].angle_) < 10.0f / 180.0f * std::numbers::pi_v<float>) {
        yaw_over_flag = false;
    }

    if (vision_gimbal_status_ != VisionGimbalStatus::NORMAL) {
        for (std::size_t i = 0; i < 3; i++) {
            status_[i].real_ref_ = status_[i].ref_temp_;
        }
        for (auto& extrapolator : mpc_extrapolator_) {
            extrapolator.reset();
        }

        return;
    }

    float time_uint = algorithm::time::get_current_time_ms_uint();

    if (yaw_over_flag) {
        if (first_enter) {
            yaw_temp = status_[static_cast<int>(GimbalJointType::YAW)].angle_;
            first_enter = false;
        }
        status_[0].real_ref_ = yaw_temp;
        status_[0].ref_temp_ = yaw_temp;

        mpc_extrapolator_[static_cast<std::size_t>(ACTIVE_JOINT_AXIS::YAW)].compute(time_uint, status_[static_cast<std::size_t>(GimbalJointType::YAW)].angle_);

        auto pitch_target = mpc_extrapolator_[static_cast<std::size_t>(ACTIVE_JOINT_AXIS::PITCH)].compute(time_uint, status_[static_cast<std::size_t>(GimbalJointType::PITCH)].angle_);

        status_[static_cast<std::size_t>(GimbalJointType::BIG_YAW)].real_ref_ = yaw_temp;
        status_[static_cast<std::size_t>(GimbalJointType::PITCH)].real_ref_ = pitch_target.p;

        vision_set_ff(0.0f, 0.0f, pitch_target.v, pitch_target.a);
    } else {
        first_enter = true;

        auto yaw_target = mpc_extrapolator_[static_cast<std::size_t>(ACTIVE_JOINT_AXIS::YAW)].compute(time_uint, status_[static_cast<std::size_t>(GimbalJointType::YAW)].angle_);
        auto pitch_target = mpc_extrapolator_[static_cast<std::size_t>(ACTIVE_JOINT_AXIS::PITCH)].compute(time_uint, status_[static_cast<std::size_t>(GimbalJointType::PITCH)].angle_);

        status_[static_cast<std::size_t>(GimbalJointType::YAW)].real_ref_ = yaw_target.p;
        // status_[static_cast<std::size_t>(GimbalJointType::BIG_YAW)].real_ref_ = yaw_target.p;
        status_[static_cast<std::size_t>(GimbalJointType::PITCH)].real_ref_ = pitch_target.p;

        vision_set_ff(yaw_target.v, yaw_target.a, pitch_target.v, pitch_target.a);
    }
#else
    static bool first_enter = true;
    static float yaw_temp = 0.0f;

    if (std::abs(status_[0].angle_ - status_[1].angle_) > 90.0f / 180.0f * std::numbers::pi_v<float>) {
        yaw_over_flag = true;
    }

    if (std::abs(status_[0].angle_ - status_[1].angle_) < 5.0f / 180.0f * std::numbers::pi_v<float>) {
        yaw_over_flag = false;
    }

    if (yaw_over_flag) {
        if (first_enter) {
            yaw_temp = status_[static_cast<int>(GimbalJointType::YAW)].angle_;
            first_enter = false;
        }
        status_[0].real_ref_ = yaw_temp;
        status_[0].ref_temp_ = yaw_temp;

        for (size_t i = 1; i < joints_.size(); ++i) {
            status_[i].real_ref_ = status_[i].ref_temp_;
        }
    } else {
        first_enter = true;
        for (size_t i = 0; i < joints_.size(); ++i) {
            if (i == 1)
                continue;

            status_[i].real_ref_ = status_[i].ref_temp_;
        }
    }
#endif
}
}
