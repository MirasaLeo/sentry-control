#include <Eigen/Core>
#include <algorithm>
#include <cmath>
#include <cstring>
#include <numbers>
#include <variant>

#include "./chassis.hpp"
#include "./power_control.hpp"
#include "./random_speed.hpp"
#include "can_generated.hpp"
#include "control/PID/pid.hpp"
#include "module/can_manager/can_manager.hpp"
#include "module/topic/topic.hpp"
#include "param_generated.hpp"
#include "time/time.hpp"
#include "topic_package/package.hpp"

namespace app::chassis {
Chassis::Chassis()
    : power_manager_(power_control::Manager::RLSEnabled::Enable)
{
    auto& message_center = module::topic::MessageCenter::instance();
    message_center.subscribe(ref_sub_.sub_, "/fb/board/slave");

    message_center.subscribe(chassis_joints[0].feedback_sub_, "/fb/motor/chassis_motor1");
    message_center.subscribe(chassis_joints[1].feedback_sub_, "/fb/motor/chassis_motor2");
    message_center.subscribe(chassis_joints[2].feedback_sub_, "/fb/motor/chassis_motor3");
    message_center.subscribe(chassis_joints[3].feedback_sub_, "/fb/motor/chassis_motor4");
    message_center.subscribe(chassis_rubber_joints[0].feedback_sub_, "/fb/motor/steering_motor1");
    message_center.subscribe(chassis_rubber_joints[1].feedback_sub_, "/fb/motor/steering_motor2");

    message_center.subscribe(cap_sub_.cap_sub_, "/fb/cap/cap");

    message_center.subscribe(chassis_imu_sub_.chassis_imu_sub_, "/fb/chassis/imu");

    Eigen::Vector3<float> lever_arm(param::chassis::imu.offset_x, param::chassis::imu.offset_y, 0.0f);

    power_manager_.register_power_callback_func([this]() -> float {
        if (!ref_sub_.alive_) {
            return 0.f;
        }

        if (this->turn_over_angle_cos_ < this->slope_cos_threshold) {
            return ref_sub_.ref_.chassis_power_limit * 1.5f;
        }

        return ref_sub_.ref_.chassis_power_limit;
    });

    param_update();
}

void Chassis::param_update()
{
    chassis_joints[0].pid_.set_param(param::chassis::pid::motor1.kp, param::chassis::pid::motor1.ki, param::chassis::pid::motor1.kd, param::chassis::pid::motor1.error_threshold, param::chassis::pid::motor1.integral_limit, param::chassis::pid::motor1.max_output);
    chassis_joints[0].output_limit_ = param::chassis::pid::motor1.max_output;

    chassis_joints[1].pid_.set_param(param::chassis::pid::motor2.kp, param::chassis::pid::motor2.ki, param::chassis::pid::motor2.kd, param::chassis::pid::motor2.error_threshold, param::chassis::pid::motor2.integral_limit, param::chassis::pid::motor2.max_output);
    chassis_joints[1].output_limit_ = param::chassis::pid::motor2.max_output;

    chassis_joints[2].pid_.set_param(param::chassis::pid::motor3.kp, param::chassis::pid::motor3.ki, param::chassis::pid::motor3.kd, param::chassis::pid::motor3.error_threshold, param::chassis::pid::motor3.integral_limit, param::chassis::pid::motor3.max_output);
    chassis_joints[2].output_limit_ = param::chassis::pid::motor3.max_output;

    chassis_joints[3].pid_.set_param(param::chassis::pid::motor4.kp, param::chassis::pid::motor4.ki, param::chassis::pid::motor4.kd, param::chassis::pid::motor4.error_threshold, param::chassis::pid::motor4.integral_limit, param::chassis::pid::motor4.max_output);
    chassis_joints[3].output_limit_ = param::chassis::pid::motor4.max_output;

    chassis_follow_pid_.set_param(param::chassis::pid::follow.kp, param::chassis::pid::follow.ki, param::chassis::pid::follow.kd, param::chassis::pid::follow.error_threshold, param::chassis::pid::follow.integral_limit, param::chassis::pid::follow.max_output);

    chassis_pid_[0].pid_.set_param(param::chassis::pid::x.kp, param::chassis::pid::x.ki, param::chassis::pid::x.kd, param::chassis::pid::x.error_threshold, param::chassis::pid::x.integral_limit, param::chassis::pid::x.max_output);
    chassis_pid_[1].pid_.set_param(param::chassis::pid::y.kp, param::chassis::pid::y.ki, param::chassis::pid::y.kd, param::chassis::pid::y.error_threshold, param::chassis::pid::y.integral_limit, param::chassis::pid::y.max_output);
    chassis_pid_[2].pid_.set_param(param::chassis::pid::z.kp, param::chassis::pid::z.ki, param::chassis::pid::z.kd, param::chassis::pid::z.error_threshold, param::chassis::pid::z.integral_limit, param::chassis::pid::z.max_output);
    chassis_pid_[3].pid_.set_param(param::chassis::pid::a.kp, param::chassis::pid::a.ki, param::chassis::pid::a.kd, param::chassis::pid::a.error_threshold, param::chassis::pid::a.integral_limit, param::chassis::pid::a.max_output);

    chassis_rubber_joints[0].ladrc_.set_param(param::chassis::ladrc::rubber1.b0, param::chassis::ladrc::rubber1.wc, param::chassis::ladrc::rubber1.w0, param::chassis::ladrc::rubber1.max_output, param::chassis::ladrc::rubber1.r);
    chassis_rubber_joints[0].output_limit_ = param::chassis::ladrc::rubber1.max_output;

    chassis_rubber_joints[1].ladrc_.set_param(param::chassis::ladrc::rubber2.b0, param::chassis::ladrc::rubber2.wc, param::chassis::ladrc::rubber2.w0, param::chassis::ladrc::rubber2.max_output, param::chassis::ladrc::rubber2.r);
    chassis_rubber_joints[1].output_limit_ = param::chassis::ladrc::rubber2.max_output;

    onmi_wheel_r = param::chassis::param.omni_wheel_r;
    steering_wheel_r = param::chassis::param.steering_wheel_r;
    car_r = param::chassis::param.car_r;
    car_length = param::chassis::param.car_length;
    car_wide = param::chassis::param.car_wide;
    car_length_by2 = param::chassis::param.car_length * 0.5f;
    car_wide_by2 = param::chassis::param.car_wide * 0.5f;

    brake[X] = param::chassis::param.brake_x;
    brake[Y] = param::chassis::param.brake_y;
    width_bias_ = param::chassis::param.width_bias;
    length_bias_ = param::chassis::param.length_bias;

    car_weight_ = param::chassis::param.car_weight;
    car_height_ = param::chassis::param.car_height;

    turn_over_cos_threshold = std::cos(param::chassis::param.turn_over_angle * std::numbers::pi_v<float> / 180.0f);
    slope_cos_threshold = std::cos(param::chassis::param.slope_angle * std::numbers::pi_v<float> / 180.0f);
    turn_over_free_angle_cos_threshold = std::cos(param::chassis::param.turn_over_free_angle * std::numbers::pi_v<float> / 180.0f);

    R_pow = car_r * car_r;

    chassis_spin_sine[0].set_amplitude(0.7f);
    chassis_spin_sine[1].set_amplitude(0.3f);
    chassis_spin_sine[2].set_amplitude(0.6f);
    chassis_spin_sine[0].set_frequency(1.f / param::chassis::param.chassis_sin_period1);
    chassis_spin_sine[1].set_frequency(1.f / param::chassis::param.chassis_sin_period2);
    chassis_spin_sine[2].set_frequency(1.f / param::chassis::param.chassis_sin_period3);

    app::chassis::Solver::Param param;
    app::chassis::Solver::Config cfg;
    cfg.car_r = car_r;
    cfg.car_L_divide_2 = car_length_by2;
    cfg.omni_wheel_s = onmi_wheel_r;
    cfg.steering_wheel_s = steering_wheel_r;
    cfg.imu_x_offset = param::chassis::imu.offset_x;
    cfg.imu_y_offset = param::chassis::imu.offset_y;
    cfg.imu_horizontal_shift = param::chassis::imu.horizontal_shift;
    cfg.imu_wo[0] = param::chassis::imu.w01;
    cfg.imu_wo[1] = param::chassis::imu.w02;
    cfg.imu_wo[2] = param::chassis::imu.w03;

    chassis_solver_.set_config(cfg);
    chassis_solver_.set_param(param);

    app::chassis::power_control ::OfflineSteeringPowerManager<2>::Param param_;
    for (std::size_t i = 0; i < 2; ++i) {
        param_.k1[i] = param::chassis::param.steering_k1;
        param_.k2[i] = param::chassis::param.steering_k2;
    }

    param_.k3 = param::chassis::param.steering_k3;
    rubber_motor_power_manager_.set_param(param_);

    stop_spin_angle_cos = std::cos(param::chassis::param.stop_spin_angle * std::numbers::pi_v<float> / 180.f);
}

void Chassis::sub_update()
{
    motor_protect.motors_recover_flag = true;
    for (std::size_t i = 0; i < 4; i++) {
        if (chassis_joints[i].feedback_sub_.pop(chassis_joints[i].feedback_origin)) {
            chassis_joints[i].sub_timestamp_ = current_time;
            chassis_joints[i].alive_ = true;

            chassis_joints[i].feedback_.angle = chassis_joints[i].feedback_origin.angle * chassis_motor_polarity[i];
            chassis_joints[i].feedback_.speed = chassis_joints[i].feedback_origin.speed * chassis_motor_polarity[i];
            chassis_joints[i].feedback_.torque = chassis_joints[i].feedback_origin.torque * chassis_motor_polarity[i];
        } else {
            if (current_time - chassis_joints[i].sub_timestamp_ > device_max_no_message_time) {
                chassis_joints[i].alive_ = false;
            }
        }
        motor_protect.motors_recover_flag = motor_protect.motors_recover_flag && chassis_joints[i].alive_;
    }

    for (std::size_t i = 0; i < 2; i++) {
        if (chassis_rubber_joints[i].feedback_sub_.pop(chassis_rubber_joints[i].feedback_origin)) {
            chassis_rubber_joints[i].sub_timestamp_ = current_time;
            chassis_rubber_joints[i].alive_ = true;

            chassis_rubber_joints[i].feedback_.angle = chassis_rubber_joints[i].feedback_origin.angle * chassis_rubber_polarity[i];
            chassis_rubber_joints[i].feedback_.speed = chassis_rubber_joints[i].feedback_origin.speed * chassis_rubber_polarity[i];
            chassis_rubber_joints[i].feedback_.torque = chassis_rubber_joints[i].feedback_origin.torque * chassis_rubber_polarity[i];
        } else {
            if (current_time - chassis_rubber_joints[i].sub_timestamp_ > device_max_no_message_time) {
                chassis_rubber_joints[i].alive_ = false;
            }
        }
        motor_protect.motors_recover_flag = motor_protect.motors_recover_flag && chassis_rubber_joints[i].alive_;
    }

    if (!motor_protect.motors_recover_flag) {
        control_type = app::AppState::OFFLINE;
        motor_protect.time = current_time;
    }

    if (chassis_imu_sub_.chassis_imu_sub_.pop(chassis_imu_sub_.chassis_imu_)) {
        chassis_imu_sub_.sub_timestamp_ = current_time;
        chassis_imu_sub_.alive_ = true;
    } else {
        if (current_time - chassis_imu_sub_.sub_timestamp_ > device_max_no_message_time) {
            control_type = app::AppState::OFFLINE;
            chassis_imu_sub_.alive_ = false;
        }
    }

    if (ref_sub_.sub_.pop(ref_sub_.ref_)) {
        ref_sub_.sub_timestamp_ = current_time;
        ref_sub_.alive_ = true;
    } else {
        if (current_time - ref_sub_.sub_timestamp_ > device_max_no_message_time) {
            ref_sub_.alive_ = false;
            control_type = app::AppState::OFFLINE;
        }
    }

    if (cap_sub_.cap_sub_.pop(cap_sub_.cap_data_)) {
        cap_sub_.sub_timestamp_ = current_time;
        cap_sub_.alive_ = true;
    } else {
        if (current_time - cap_sub_.sub_timestamp_ > device_max_no_message_time) {
            cap_sub_.alive_ = false;
        }
    }

    if (ref_sub_.ref_.referee_alive)
        set_power(ref_sub_.ref_.chassis_power_limit, ref_sub_.ref_.buffer_energy);

    if (ref_sub_.ref_.big_yaw_alive && ref_sub_.ref_.yaw_alive)
        rc_update_agl(ref_sub_.ref_.yaw_angle, -ref_sub_.ref_.big_yaw_angle);
}

void Chassis::chassis_slope_check()
{
    if (!chassis_imu_sub_.alive_)
        return;

    float roll = chassis_imu_sub_.chassis_imu_.euler[0];
    float pitch = chassis_imu_sub_.chassis_imu_.euler[1];

    float cos_val = std::cos(roll) * std::cos(pitch);
    turn_over_angle_cos_ = std::clamp(cos_val, 0.001f, 1.0f);

    turn_over_angle_sin_ = std::sqrt(1.0f - turn_over_angle_cos_ * turn_over_angle_cos_);
    turn_over_angle_tan_ = turn_over_angle_sin_ / turn_over_angle_cos_;
    slope_gravity_projection_offset_ = car_height_ * turn_over_angle_tan_;

    if (turn_over_angle_cos_ < turn_over_cos_threshold) {
        turn_over_flag_ = true;
    } else if (turn_over_angle_cos_ > turn_over_free_angle_cos_threshold) {
        turn_over_flag_ = false;
    }

    if (turn_over_angle_cos_ > stop_spin_angle_cos) {
        stop_spin_flag_ = false;
    } else {
        stop_spin_flag_ = true;
    }

    if (turn_over_angle_cos_ > slope_cos_threshold) {
        gravity_torque[X] = 0.f;
        gravity_torque[Y] = 0.f;
        return;
    }

    float u_x = -std::sin(pitch);
    float u_y = std::sin(roll) * std::cos(pitch);

    float projection_sq = u_x * u_x + u_y * u_y;
    float cos_alpha = 1.0f;
    float sin_alpha = 0.0f;

    if (projection_sq < 0.0001f) {
        slope_angle_ = 0.0f;
    } else {
        slope_angle_ = std::atan2(u_y, u_x);
        float projection_norm = std::sqrt(projection_sq);
        cos_alpha = u_x / projection_norm;
        sin_alpha = u_y / projection_norm;
    }

    float L_pow = slope_gravity_projection_offset_ * slope_gravity_projection_offset_;
    float base_sq = L_pow + R_pow;
    float K = 2.f * car_length_by2 * slope_gravity_projection_offset_;

    float term_A = cos_alpha + sin_alpha;
    float term_B = cos_alpha - sin_alpha;

    L[0] = std::sqrt(base_sq + K * term_A);
    L[1] = std::sqrt(base_sq - K * term_B);
    L[2] = std::sqrt(base_sq - K * term_A);
    L[3] = std::sqrt(base_sq + K * term_B);

    float w_sum = 0.0f;
    for (int i = 0; i < 4; i++) {
        gravity_weight[i] = 1.0f / (L[i] + 0.001f);
        w_sum += gravity_weight[i];
    }
    for (int i = 0; i < 4; i++) {
        gravity_weight[i] /= w_sum;
    }

    f_gravity_on_slope_ = GRAVITY * turn_over_angle_sin_ * car_weight_;
    gravity_torque[X] = f_gravity_on_slope_ * cos_alpha;
    gravity_torque[Y] = f_gravity_on_slope_ * sin_alpha;
}

void Chassis::ref_update()
{
    if (ref_sub_.alive_) {
        uint16_t current_hp = 0;

        if (ref_sub_.ref_.referee_alive) {
            current_hp = ref_sub_.ref_.current_hp;
        }

        if (current_hp < hp_last) {
            auto_spin_flag = true;
            start_spin_time = current_time;
        }
        hp_last = current_hp;

        if (current_time - start_spin_time > 3.0f) {
            auto_spin_flag = false;
        }

        switch (ref_sub_.ref_.state) {
        case AppState::GAME: {
            ChassisMode chassis_mode = ref_sub_.ref_.mode;

            if (ref_sub_.ref_.mode == ChassisMode::SPIN) {
                if ((ref_sub_.ref_.stage_remain_time < 295 && ref_sub_.ref_.game_progress == 4) || ref_sub_.ref_.game_progress == 0) {
                    chassis_mode = ChassisMode::SPIN;
                } else {
                    chassis_mode = ChassisMode::FOLLOW;
                }

                if (auto_spin_flag && !target_speed_v_flag) {
                    randomSpeed.set_mode(RandomSpeedType::HIGH_SPEED);
                } else {
                    randomSpeed.set_mode(RandomSpeedType::LOW_SPEED);
                }
            }

            auto game_status = ref_sub_.ref_.game_progress;
            if (game_status == 0 || game_status == 4 || game_status == 5) {
                ref_update(-ref_sub_.ref_.target_vel[0], ref_sub_.ref_.target_vel[1], 0.0f, chassis_mode, ref_sub_.ref_.state);
            }

        } break;
        case AppState::HAND:
            ref_update(ref_sub_.ref_.target_vel[0], ref_sub_.ref_.target_vel[1], ref_sub_.ref_.target_vel[2], ref_sub_.ref_.mode, ref_sub_.ref_.state);
            break;
        default:
            ref_update(0.0f, 0.0f, 0.0f, app::ChassisMode::FREE, app::AppState::OFFLINE);
        }

    } else {
        ref_update(0.0f, 0.0f, 0.0f, app::ChassisMode::FREE, app::AppState::OFFLINE);
    }
}

void Chassis::motor_soft_start()
{
    if (motor_protect.motors_recover_flag) {
        if (current_time - motor_protect.time < 2.f) {
            control_type = AppState::OFFLINE;
            motor_protect.keep_protect_flag = true;
        } else {
            motor_protect.keep_protect_flag = false;
        }
    } else {
        control_type = AppState::OFFLINE;
        motor_protect.keep_protect_flag = true;
    }
}

void Chassis::update_observer_status(float dt)
{
    cos_radz = std::cos(coordinate_system_deviation);
    sin_radz = std::sin(coordinate_system_deviation);

    chassis_solver_status_.cos_radz = cos_radz;
    chassis_solver_status_.sin_radz = sin_radz,
    std::memcpy(chassis_solver_status_.imu_acc, chassis_imu_sub_.chassis_imu_.accel, sizeof(chassis_solver_status_.imu_acc));
    std::memcpy(chassis_solver_status_.imu_gyro, chassis_imu_sub_.chassis_imu_.gyro, sizeof(chassis_solver_status_.imu_gyro));
    chassis_solver_status_.imu_alive = chassis_imu_sub_.alive_;
    chassis_solver_status_.motor_alive = !motor_protect.keep_protect_flag;

    for (int i = 0; i < 4; i++) {
        chassis_solver_status_.wheel_motor_vel[i] = chassis_joints[i].feedback_.speed;
        chassis_solver_status_.wheel_motor_torque[i] = chassis_joints[i].feedback_.torque;
    }

    for (int i = 0; i < 2; i++) {
        chassis_solver_status_.rubber_motor_angle[i] = chassis_rubber_joints[i].feedback_.angle;
    }

    chassis_solver_.update_status(chassis_solver_status_, dt);
}

void Chassis::chassis_controller(float dt)
{
    current_time = algorithm::time::get_current_time_ns() * 1e-9f;

    randomSpeed.update(dt);

    rc_data_control();

    sub_update();
    ref_update();

    chassis_slope_check();

    if (turn_over_flag_) {
        control_type = AppState::PROTECT;
    }

    motor_soft_start();

    for (auto& pid : chassis_pid_) {
        pid.ramp_.update_target();
    }

    update_observer_status(dt);

    abs_vel = chassis_solver_.update();

    for (std::size_t i = 0; i < 4; i++) {
        chassis_pid_[i].pid_.compute(chassis_pid_[i].ramp_.get_ramp_target(), abs_vel[i]);
    }
    target_speed_v_flag = (std::abs(chassis_pid_[0].ramp_.get_ramp_target()) < 1e-6f && std::abs(chassis_pid_[1].ramp_.get_ramp_target()) < 1e-6f) ? false : true;

    Eigen::Vector3f target_vel = { chassis_pid_[0].ramp_.get_ramp_target(), chassis_pid_[1].ramp_.get_ramp_target(), chassis_pid_[2].ramp_.get_ramp_target() };

    Eigen::Vector3f target_torque = { chassis_pid_[0].pid_.out(), chassis_pid_[1].pid_.out(), chassis_pid_[2].pid_.out() };

    chassis_solver_.injection_body_gravity_torque(gravity_torque);
    chassis_solver_.injection_gravity_weight(gravity_weight);

    motor_target_ = chassis_solver_.compute_command(target_vel, target_torque);

    motor_control(dt);

    update_power_status();

    rubber_motor_power_manager_.update_state(rubber_motor_power_status_);
    auto after_power_manager_rubber_cmd = rubber_motor_power_manager_.update();

    cap_chassis_status_.rubber_motor_total_power_ = rubber_motor_power_manager_.get_predicted_power();

    auto after_power_manager_cmd = this->power_manager_.control_loop(cap_chassis_status_);

    if (control_type == app::AppState::PROTECT || control_type == app::AppState::OFFLINE) {
        for (auto& joint : chassis_rubber_joints) {
            joint.output_ = 0.f;
            joint.ladrc_.reset();
        }

        for (auto& joint : chassis_joints) {
            joint.output_ = 0.0f;
            joint.pid_.reset();
        }
    } else {
        for (std::size_t i = 0; i < 2; i++) {
            chassis_rubber_joints[i].output_ = after_power_manager_rubber_cmd[i];
        }

        for (std::size_t i = 0; i < 4; i++) {
            chassis_joints[i].output_ = after_power_manager_cmd[i];
        }
    }
    // printk("C: %.2f, %.2f, %.2f, %.2f\n", target_vel(0), target_vel(1), abs_vel(0), abs_vel(1));

    // printk("C: %.2f, %.2f, %.2f, %.2f, %.2f\n", abs_vel(0), abs_vel(1), abs_vel(2), chassis_rubber_joints[0].feedback_.angle - motor_target_.rubber_motor_angle[0], chassis_rubber_joints[1].feedback_.angle - motor_target_.rubber_motor_angle[1]);
    // printk("C: %.2f, %.2f, %.2f, %d\n", rubber_motor_power_manager_.get_predicted_power(), this->power_manager_.get_new_cmd_power(), cap_sub_.cap_data_.chassis_power, chassis_power);
    send_ctrl();
}

void Chassis::send_ctrl()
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

    visit_func(g_can_configs[static_cast<std::size_t>(CanName::steering_motor1)], chassis_rubber_joints[0].output_);
    visit_func(g_can_configs[static_cast<std::size_t>(CanName::steering_motor2)], chassis_rubber_joints[1].output_);

    visit_func(g_can_configs[static_cast<std::size_t>(CanName::chassis_motor1)], chassis_joints[0].output_);
    visit_func(g_can_configs[static_cast<std::size_t>(CanName::chassis_motor2)], chassis_joints[1].output_);
    visit_func(g_can_configs[static_cast<std::size_t>(CanName::chassis_motor3)], chassis_joints[2].output_);
    visit_func(g_can_configs[static_cast<std::size_t>(CanName::chassis_motor4)], chassis_joints[3].output_);

    visit_func(g_can_configs[static_cast<std::size_t>(CanName::cap)], chassis_power);
}

void Chassis::rc_data_control()
{
    float delta_v[4];

    if (is_sprint)
        rc_a[A] = 6;
    else
        rc_a[A] = 3;
    rc_a[Z] = 200;
    set_max_vel();

    quick_brake();

    delta_v[X] = rc_v1[X] - abs_vel(X);
    delta_v[Y] = rc_v1[Y] - abs_vel(Y);
    rc_v1[A] = sqrtf(delta_v[X] * delta_v[X] + delta_v[Y] * delta_v[Y]);

    if (rc_v1[A] != 0) {
        rc_a[X] = std::abs(rc_a[A] * delta_v[X] / rc_v1[A]);
        rc_a[Y] = std::abs(rc_a[A] * delta_v[Y] / rc_v1[A]);
    }
    set_car_acc(rc_a);
    set_car_vel(rc_v1);
}

void Chassis::quick_brake()
{
    if ((rc_v0[X] < 0 && rc_v[X] > rc_v0[X] + 0.1f) || (rc_v0[X] > 0 && rc_v[X] < rc_v0[X] - 0.1f)
        || (rc_v0[Y] < 0 && rc_v[Y] > rc_v0[Y] + 0.1f) || (rc_v0[Y] > 0 && rc_v[Y] < rc_v0[Y] - 0.1f)) {
        const float planar_max_v = std::max(max_v[X], max_v[Y]);
        rc_a[A] = planar_max_v * 50.0f;
        if (std::abs(abs_vel(X)) > brake[X] * max_v[X] or std::abs(abs_vel(Y)) > brake[Y] * max_v[Y])
            is_brake = true;
    }
    if (is_brake) {
        if (std::abs(abs_vel(X)) < 0.1f * max_v[X] and std::abs(abs_vel(Y)) < 0.1f * max_v[Y])
            is_brake = false;
        rc_a[A] = 30;
        rc_v1[X] = 0;
        rc_v1[Y] = 0;
    }

    rc_v0[X] = rc_v[X];
    rc_v0[Y] = rc_v[Y];
}

void Chassis::set_max_vel()
{
    // 开启冲刺模式
    if (std::abs(rc_v[X]) > 1.5f or std::abs(rc_v[Y]) > 1.5f)
        is_sprint = true;
    else
        is_sprint = false;

    max_v[X] = 0.6f + (float)chassis_power * 0.01f;
    max_v[Y] = 0.6f + (float)chassis_power * 0.01f;
    max_v[Z] = 0.2f + (float)chassis_power * 0.01f;

    if (max_v[Z] >= 10.0f)
        max_v[Z] = 10.0f;

    rc_v1[X] = rc_v[X] * max_v[X];
    rc_v1[Y] = rc_v[Y] * max_v[Y];
    if (chassis_mode_ == ChassisMode::SPIN)
        rc_v1[Z] = rc_v[Z] * max_v[Z];
    else
        rc_v1[Z] = rc_v[Z];
}

void Chassis::set_car_acc(const float acc[])
{
    for (int i = 0; i < 3; i++) {
        auto acc_temp = acc[i] * 0.0035f;
        chassis_pid_[i].ramp_.set_ramp(acc_temp); // 设置斜坡速率
    }
}
void Chassis::set_car_vel(float vel[])
{
    for (int i = 0; i < 3; i++) {
        chassis_pid_[i].ramp_.set_target(vel[i]); // 利用斜坡函数设置目标值
    }
}
void Chassis::motor_control(float dt)
{
#if defined(FIT_RUBBER_K1)
    static algorithm::control::pid::PID pid_[2];
    pid_[0].set_param(0.3, 0.0, 0.0, 0.0, 0.0, 2.223);
    pid_[1].set_param(0.3, 0.0, 0.0, 0.0, 0.0, 2.223);

    for (int i = 0; i < 2; i++) {
        pid_[i].compute(2.0, chassis_rubber_joints[i].feedback_.speed);

        chassis_rubber_joints[i].output_ = pid_[i].out() * chassis_rubber_polarity[i];
    }
#elif defined(FIT_RUBBER_K2)
    for (int i = 0; i < 2; i++) {
        chassis_rubber_joints[i].output_ = 0.5f;
    }
#else
    for (int i = 0; i < 2; i++) {
        chassis_rubber_joints[i].ladrc_.compute(motor_target_.rubber_motor_angle[i], chassis_rubber_joints[i].feedback_.angle, dt);

        chassis_rubber_joints[i].output_ = chassis_rubber_joints[i].ladrc_.out() * chassis_rubber_polarity[i];
    }
#endif

    for (int i = 0; i <= 3; i++) {
        chassis_joints[i].pid_.compute(motor_target_.motor_vel[i], chassis_joints[i].feedback_.speed);

        chassis_joints[i].output_ = chassis_motor_polarity[i] * (chassis_joints[i].pid_.out() + motor_target_.torque_ff[i]);
        chassis_joints[i].output_ = std::clamp(chassis_joints[i].output_, -chassis_joints[i].output_limit_, chassis_joints[i].output_limit_);
    }
}

void Chassis::update_power_status()
{
    for (std::size_t i = 0; i < 2; i++) {
        rubber_motor_power_status_.motor_velocity_rads_[i] = chassis_rubber_joints[i].feedback_origin.speed;
        rubber_motor_power_status_.motor_angle_[i] = chassis_rubber_joints[i].feedback_origin.angle;
        rubber_motor_power_status_.motor_torque_feedback_[i] = chassis_rubber_joints[i].feedback_origin.torque;

        rubber_motor_power_status_.motor_max_torque_[i] = chassis_rubber_joints[i].output_limit_;
        rubber_motor_power_status_.motor_torque_cmd_[i] = chassis_rubber_joints[i].output_;
    }

    for (std::size_t i = 0; i < 4; i++) {
        cap_chassis_status_.motor_velocity_rads_[i] = chassis_joints[i].feedback_origin.speed;
        cap_chassis_status_.motor_torque_feedback_[i] = chassis_joints[i].feedback_origin.torque;
        cap_chassis_status_.motor_target_velocity_rads_[i] = motor_target_.motor_vel[i] * chassis_motor_polarity[i];
        cap_chassis_status_.motor_torque_cmd_[i] = chassis_joints[i].output_;
        cap_chassis_status_.motor_max_torque_[i] = chassis_joints[i].output_limit_;
    }

    if (!cap_sub_.alive_) {
        cap_chassis_status_.cap_alive_ = false;
    } else {
        cap_chassis_status_.cap_measured_power_ = cap_sub_.cap_data_.chassis_power;
        cap_chassis_status_.cap_energy_ = cap_sub_.cap_data_.cap_energy;
        cap_chassis_status_.cap_alive_ = true;
    }

    if (ref_sub_.ref_.referee_alive) {
        cap_chassis_status_.referee_alive_ = true;
        rubber_motor_power_status_.referee_alive_ = true;
        cap_chassis_status_.referee_power_limit_ = chassis_power;
        rubber_motor_power_status_.max_power_limit = chassis_power;

        cap_chassis_status_.referee_buffer_energy_ = chassis_buffer;
    } else {
        cap_chassis_status_.referee_alive_ = false;
        rubber_motor_power_status_.referee_alive_ = false;
    }
}

void Chassis::rc_update_agl(float yaw_agl, float big_yaw_angle)
{
    yaw_angle_offset = yaw_agl;
    big_yaw_angle_offset = big_yaw_angle;
    if (control_type == app::AppState::GAME) {
        coordinate_system_deviation = big_yaw_angle_offset;
    } else {
        coordinate_system_deviation = big_yaw_angle_offset + yaw_angle_offset;
    }
}

void Chassis::ref_update(float vx, float vy, float vz, app::ChassisMode chassis_mode, app::AppState control_type)
{
    rc_v[X] = vx;
    rc_v[Y] = vy;

    if (chassis_mode == ChassisMode::SPIN && !stop_spin_flag_) {
        rc_v[Z] = (randomSpeed.getRandom()->random_speed) + chassis_spin_sine[0].update(current_time) + chassis_spin_sine[1].update(current_time) + chassis_spin_sine[2].update(current_time);
    } else if (chassis_mode == ChassisMode::FOLLOW) {
        constexpr float TWO_PI_F = 2.0f * std::numbers::pi_v<float>;

        float temp = std::remainderf(big_yaw_angle_offset, TWO_PI_F);

        rc_v[Z] = chassis_follow_pid_.compute(temp, 0.0f);

        for (auto& sine : chassis_spin_sine) {
            sine.clear();
        }
    } else {
        rc_v[Z] = vz;

        for (auto& sine : chassis_spin_sine) {
            sine.clear();
        }
    }

    chassis_mode_ = chassis_mode;
    this->control_type = control_type;
}
}
