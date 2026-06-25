#include "./shoot.hpp"
#include "./control.hpp"
#include "can_generated.hpp"
#include "module/referee/referee_struct.hpp"
#include "param_generated.hpp"
#include "time/time.hpp"
#include <cmath>
#include <functional>
#include <numbers>

namespace app::shoot {
Shoot::Shoot()
{
    this->shoot_mode_map_ = {
        { app::AppState::PROTECT, std::bind(&Shoot::shoot_protect, this) },
        { app::AppState::OFFLINE, std::bind(&Shoot::shoot_protect, this) },
        { app::AppState::GAME, std::bind(&Shoot::shoot_game, this) },
        { app::AppState::HAND, std::bind(&Shoot::shoot_hand, this) },
    };

    auto& message_center = module::topic::MessageCenter::instance();
    message_center.subscribe(ref_sub_.shoot_ref_sub_, "/shoot_ref");
    message_center.subscribe(host_cmd_sub_.host_cmd_sub_, "/vision_cmd");
    message_center.subscribe(host_buff_sub_.host_buff_sub_, "/buff_cmd");
    message_center.subscribe(robot_status_sub_.robot_status_sub_, "/referee/robot_status");
    message_center.subscribe(heat_data_sub_.sub_, "/referee/power_heat");
    message_center.subscribe(shoot_joints_.fri_joint_[0].feedback_sub_, "/fb/motor/fri_left");
    message_center.subscribe(shoot_joints_.fri_joint_[1].feedback_sub_, "/fb/motor/fri_right");
    message_center.subscribe(shoot_joints_.pluck_joint_.feedback_sub_, "/fb/motor/pluck");
    message_center.subscribe(game_status_sub_.sub_, "/referee/game_state");

    message_center.register_topic(buff_state_pub_, "/big_buff_state");

    param_update();
}

void Shoot::param_update()
{
    fri_ramp_.set_ramp(param::shoot::basic_param.fri_ramp_rate);

    fri_basic_speed = param::shoot::basic_param.fri_basic_speed;
    pluck_basic_speed = param::shoot::basic_param.pluck_basic_speed;
    pluck_reverse_speed = param::shoot::basic_param.pluck_reverse_speed;
    pluck_overload_effort = param::shoot::basic_param.pluck_overload_effort;
    pluck_overload_check_time = param::shoot::basic_param.pluck_overload_check_time;
    pluck_reverse_time = param::shoot::basic_param.pluck_reverse_time;
    fri_count_decline_vel = param::shoot::basic_param.fri_count_decline_vel;
    fri_count_rise_vel = param::shoot::basic_param.fri_count_rise_vel;
    shoot_heat_per = param::shoot::basic_param.shoot_heat_per;
    amount_pellet_per_round = param::shoot::basic_param.amount_pellet_per_round;
    pluck_reverse_rads = param::shoot::basic_param.pluck_reverse_angle / 180.0f * std::numbers::pi_v<float>;

    shoot_joints_.fri_joint_[0].control_.set_param(param::shoot::pid::fri_left.kp, param::shoot::pid::fri_left.ki, param::shoot::pid::fri_left.kd, param::shoot::pid::fri_left.error_threshold, param::shoot::pid::fri_left.integral_limit, param::shoot::pid::fri_left.max_output);

    shoot_joints_.fri_joint_[1].control_.set_param(param::shoot::pid::fri_right.kp, param::shoot::pid::fri_right.ki, param::shoot::pid::fri_right.kd, param::shoot::pid::fri_right.error_threshold, param::shoot::pid::fri_right.integral_limit, param::shoot::pid::fri_right.max_output);

    algorithm::control::pid::PID::Param P_param = { param::shoot::dual_pid::pluck.P_kp, param::shoot::dual_pid::pluck.P_ki, param::shoot::dual_pid::pluck.P_kd, param::shoot::dual_pid::pluck.P_error_threshold, param::shoot::dual_pid::pluck.P_integral_limit, param::shoot::dual_pid::pluck.P_max_output };
    algorithm::control::pid::PID::Param V_param = { param::shoot::dual_pid::pluck.V_kp, param::shoot::dual_pid::pluck.V_ki, param::shoot::dual_pid::pluck.V_kd, param::shoot::dual_pid::pluck.V_error_threshold, param::shoot::dual_pid::pluck.V_integral_limit, param::shoot::dual_pid::pluck.V_max_output };
    shoot_joints_.pluck_joint_.control_.set_param(V_param, P_param);

    leso_.set_param(param::shoot::leso::pluck.b0, param::shoot::leso::pluck.omega);

    // ShootSMC::Param left_smc_param = { param::shoot::shoot_smc::fri_left.J_, param::shoot::shoot_smc::fri_left.c_, param::shoot::shoot_smc::fri_left.k1_, param::shoot::shoot_smc::fri_left.k2_, param::shoot::shoot_smc::fri_left.output_limit_, param::shoot::shoot_smc::fri_left.r_, param::shoot::shoot_smc::fri_left.use_ref_ff, param::shoot::shoot_smc::fri_left.use_leso_ff };
    // shoot_smc_[static_cast<std::size_t>(FriType::LEFT)].set_param(left_smc_param, param::shoot::shoot_smc::fri_left.w0);

    // ShootSMC::Param right_smc_param = { param::shoot::shoot_smc::fri_right.J_, param::shoot::shoot_smc::fri_right.c_, param::shoot::shoot_smc::fri_right.k1_, param::shoot::shoot_smc::fri_right.k2_, param::shoot::shoot_smc::fri_right.output_limit_, param::shoot::shoot_smc::fri_right.r_, param::shoot::shoot_smc::fri_right.use_ref_ff, param::shoot::shoot_smc::fri_right.use_leso_ff };
    // shoot_smc_[static_cast<std::size_t>(FriType::RIGHT)].set_param(right_smc_param, param::shoot::shoot_smc::fri_right.w0);
}

void Shoot::update_ref()
{
    static float big_buff_time_last = 0.0f;
    PluckType type_temp = PluckType::VELOCITY_CONTROL;
    if (ref_sub_.alive_) {
        float fri_ref = 0.0f;
        float pluck_ref = 0.0f;
        mode_ = ref_sub_.shoot_ref_.state;
        switch (ref_sub_.shoot_ref_.state) {
        case AppState::GAME: {
            if (ref_sub_.shoot_ref_.fri_on) {
                if (host_cmd_sub_.alive_) {
                    fri_ref = fri_basic_speed;
                    if (host_cmd_sub_.host_cmd_.fire == 1) {
                        big_buff_time_last = current_time;
                        first_in_buff_flag = true;
                        type_temp = PluckType::VELOCITY_CONTROL;
                        pluck_ref = pluck_basic_speed;
                        last_big_buff_count = host_buff_sub_.host_buff_.shoot_count;
                        big_buff_shoot_count = last_big_buff_count;
                    } else if (host_cmd_sub_.host_cmd_.fire == 2) {
                        if (host_buff_sub_.alive_) {
                            if (last_big_buff_count != host_buff_sub_.host_buff_.shoot_count) {
                                big_buff_shoot_amount = static_cast<uint8_t>((static_cast<uint16_t>(host_buff_sub_.host_buff_.shoot_count) - last_big_buff_count) & 0xFF);

                                last_big_buff_count = host_buff_sub_.host_buff_.shoot_count;
                                big_buff_shoot_flag = true;
                                big_buff_time_last = current_time;
                            }

                            if (big_buff_shoot_flag) {
                                if (first_in_buff_flag) {
                                    first_in_buff_flag = false;
                                    buff_target_rad_temp = states_.pluck_position_ + 2.0f * std::numbers::pi_v<float> / amount_pellet_per_round * big_buff_shoot_amount;
                                }

                                type_temp = app::shoot::PluckType::POSITION_CONTROL;
                            } else {
                                big_buff_shoot_count = last_big_buff_count;
                                first_in_buff_flag = true;
                                big_buff_time_last = current_time;
                                type_temp = app::shoot::PluckType::VELOCITY_CONTROL;
                                pluck_ref = 0.0;
                            }

                            if (big_buff_shoot_flag && (current_time - big_buff_time_last >= 0.25f)) {
                                buff_target_rad_temp = states_.pluck_position_ + 2.0f * std::numbers::pi_v<float> / amount_pellet_per_round * big_buff_shoot_amount;
                                big_buff_time_last = current_time;
                            }

                            if (type_temp == app::shoot::PluckType::POSITION_CONTROL) {
                                pluck_ref = buff_target_rad_temp;
                            }

                        } else {
                            mode_ = app::AppState::OFFLINE;
                        }
                    } else {
                        big_buff_time_last = current_time;
                        first_in_buff_flag = true;
                        type_temp = PluckType::VELOCITY_CONTROL;
                    }
                } else {
                    mode_ = app::AppState::OFFLINE;
                }
            } else {
                type_temp = PluckType::VELOCITY_CONTROL;
                fri_ref = 0.0f;
                pluck_ref = 0.0f;
            }

        } break;
        case AppState::HAND: {
            type_temp = PluckType::VELOCITY_CONTROL;
            if (ref_sub_.shoot_ref_.fri_on) {
                fri_ref = fri_basic_speed;
            } else {
                fri_ref = 0.0f;
            }
            if (ref_sub_.shoot_ref_.pluck_on) {
                pluck_ref = pluck_basic_speed;
            } else {
                pluck_ref = 0.0f;
            }
        } break;
        default: {
            mode_ = app::AppState::PROTECT;
            type_temp = PluckType::VELOCITY_CONTROL;
            fri_ref = 0.0f;
            pluck_ref = 0.0f;
        } break;
        }
        update_ref(fri_ref, pluck_ref);
    } else {
        mode_ = app::AppState::OFFLINE;
    }
    set_pluck_mode(type_temp);
}

void Shoot::sub_update()
{
    motor_protect.motors_recover_flag = true;

    for (auto& joint : shoot_joints_.fri_joint_) {
        if (joint.feedback_sub_.pop(joint.feedback_)) {
            joint.fb_timestamp_ = current_time;
            joint.alive_ = true;
        } else {
            if (current_time - joint.fb_timestamp_ > device_max_no_message_time) {
                joint.alive_ = false;
            }
        }
        motor_protect.motors_recover_flag = motor_protect.motors_recover_flag && joint.alive_;
    }

    if (shoot_joints_.pluck_joint_.feedback_sub_.pop(shoot_joints_.pluck_joint_.feedback_)) {
        shoot_joints_.pluck_joint_.fb_timestamp_ = current_time;
        shoot_joints_.pluck_joint_.alive_ = true;
    } else {
        if (current_time - shoot_joints_.pluck_joint_.fb_timestamp_ > device_max_no_message_time) {
            shoot_joints_.pluck_joint_.alive_ = false;
        }
    }

    motor_protect.motors_recover_flag = motor_protect.motors_recover_flag && shoot_joints_.pluck_joint_.alive_;

    if (!motor_protect.motors_recover_flag) {
        mode_ = app::AppState::OFFLINE;
        motor_protect.time = current_time;
    }

    if (host_cmd_sub_.host_cmd_sub_.pop(host_cmd_sub_.host_cmd_)) {
        host_cmd_sub_.sub_timestamp_ = current_time;
        host_cmd_sub_.alive_ = true;
    } else {
        if (current_time - host_cmd_sub_.sub_timestamp_ > host_cmd_max_no_message_time) {
            host_cmd_sub_.alive_ = false;
            mode_ = app::AppState::OFFLINE;
        }
    }

    if (host_buff_sub_.host_buff_sub_.pop(host_buff_sub_.host_buff_)) {
        host_buff_sub_.sub_timestamp_ = current_time;
        host_buff_sub_.alive_ = true;
    } else {
        if (current_time - host_buff_sub_.sub_timestamp_ > host_cmd_max_no_message_time) {
            host_buff_sub_.alive_ = false;
        }
    }

    if (ref_sub_.shoot_ref_sub_.pop(ref_sub_.shoot_ref_)) {
        ref_sub_.sub_timestamp_ = current_time;
        ref_sub_.alive_ = true;
    } else {
        if (current_time - ref_sub_.sub_timestamp_ > device_max_no_message_time) {
            ref_sub_.alive_ = false;
        }
    }
}

void Shoot::referee_update()
{
    if (robot_status_sub_.robot_status_sub_.pop(robot_status_sub_.robot_status_)) {
        robot_status_sub_.sub_timestamp_ = current_time;
        robot_status_sub_.alive_ = true;
        shoot_cool = robot_status_sub_.robot_status_.shooter_barrel_cooling_value;
        shoot_limit = robot_status_sub_.robot_status_.shooter_barrel_heat_limit;

    } else {
        if (current_time - robot_status_sub_.sub_timestamp_ > referee_max_no_message_time) {
            robot_status_sub_.alive_ = false;
        }
    }

    if (heat_data_sub_.sub_.pop(heat_data_sub_.shoot_data_)) {
        heat_data_sub_.sub_timestamp_ = current_time;
        heat_data_sub_.alive_ = true;
        referee_heat = heat_data_sub_.shoot_data_.shooter_17mm_barrel_heat;
    } else {
        if (current_time - heat_data_sub_.sub_timestamp_ > referee_max_no_message_time) {
            heat_data_sub_.alive_ = false;
        }
    }

    if (game_status_sub_.sub_.pop(game_status_sub_.game_status_)) {
        game_status_sub_.sub_timestamp_ = current_time;
        game_status_sub_.alive_ = true;
    } else {
        if (current_time - game_status_sub_.sub_timestamp_ > referee_max_no_message_time) {
            game_status_sub_.alive_ = false;
        }
    }
}

void Shoot::control_check()
{
    float pluck_target = ref_.pluck_ref_temp_;
    if (is_reverse_) {
        if (pluck_mode_ == app::shoot::PluckType::VELOCITY_CONTROL) {
            pluck_target = pluck_reverse_speed;
            if ((current_time - reverse_start_time_) >= pluck_reverse_time) {
                is_reverse_ = false;
                is_detecting_ = false;
            }
        } else {
            pluck_target = pluck_pos_reverse_rad;
            if (std::abs(states_.pluck_position_ - pluck_pos_reverse_rad) < 0.05f) {
                is_reverse_ = false;
                is_detecting_ = false;
            }
        }
    } else {
        bool current_overloaded = (shoot_joints_.pluck_joint_.feedback_.torque > pluck_overload_effort);

        constexpr float position_stuck_speed_limit = 0.001f;

        bool position_stuck = shoot_joints_.pluck_joint_.control_.current_mode_ == ControlMode::POS && big_buff_shoot_flag && std::abs(states_.pluck_speed_) < position_stuck_speed_limit;
        if (current_overloaded || position_stuck) {
            if (!is_detecting_) {
                detect_start_time_ = current_time;
                is_detecting_ = true;
            } else {
                if ((current_time - detect_start_time_) >= pluck_overload_check_time) {
                    is_reverse_ = true;
                    reverse_start_time_ = current_time;

                    if (pluck_mode_ == app::shoot::PluckType::VELOCITY_CONTROL) {
                        pluck_target = pluck_reverse_speed;
                    } else {
                        pluck_pos_reverse_rad = states_.pluck_position_ - pluck_reverse_rads;
                        pluck_target = pluck_pos_reverse_rad;
                    }
                }
            }
        } else {
            is_detecting_ = false;
        }
    }

    float avg_fri_spd = 0.0f;
    float abs_fri[2] = { std::abs(states_.fri_speed_[0]), std::abs(states_.fri_speed_[1]) };
    for (std::size_t i = 0; i < static_cast<int>(app::shoot::FriType::AMOUNT); ++i) {
        avg_fri_spd += abs_fri[i];
    }
    avg_fri_spd /= static_cast<float>(static_cast<int>(app::shoot::FriType::AMOUNT));

    if (avg_fri_spd < 5.0f) {
        is_shooting_drop = false;
        is_fri_ready = false;
    } else if (avg_fri_spd >= fri_count_rise_vel) {
        is_fri_ready = true;
    }

    if (is_fri_ready) {
        float limit = 2.0f * std::numbers::pi_v<float> / amount_pellet_per_round;

        while ((states_.pluck_position_ - pluck_check_position_) >= limit * 0.99f) {
            shoot_count_heat += static_cast<float>(shoot_heat_per);
            pluck_check_position_ += limit;
            shoot_count++;
        }

        if (pluck_check_position_ > states_.pluck_position_) {
            pluck_check_position_ = states_.pluck_position_;
        }

        if (avg_fri_spd < fri_count_decline_vel) {
            is_shooting_drop = true;
        } else if (is_shooting_drop && avg_fri_spd >= fri_count_rise_vel) {
            is_shooting_drop = false;
            if (big_buff_shoot_flag) {
                big_buff_shoot_count++;
                if (big_buff_shoot_count >= last_big_buff_count) {
                    big_buff_shoot_flag = false;
                }
            }
        }
    } else {
        pluck_check_position_ = states_.pluck_position_;
    }

    if (heat_data_sub_.alive_ && shoot_count_heat < shoot_limit * 0.5f && shoot_count_heat < referee_heat) {
        shoot_count_heat = referee_heat;
    }

    if (shoot_count_heat > 0.0f) {
        if (current_time - cool_zero_time > 0.5f) {
            start_cool_flag = true;
        }
    } else {
        cool_zero_time = current_time;
        start_cool_flag = false;
    }

    if (start_cool_flag) {
        auto duration_since = current_time - control_check_time_last;
        if (duration_since > 0.1f) {
            shoot_count_heat -= static_cast<float>(shoot_cool * 0.1f);
            control_check_time_last = current_time;
            shoot_count_heat = shoot_count_heat < 0.0f ? 0.0f : shoot_count_heat;
        }
    }

    if (shoot_count_heat >= static_cast<float>(shoot_limit - 2.f * shoot_heat_per)) {
        shoot_stop_flag = true;
    }

    if (shoot_count_heat <= static_cast<float>(shoot_limit) * 0.5f) {
        shoot_stop_flag = false;
    }

    if (game_status_sub_.game_status_.game_progress != 0) {
        if (shoot_stop_flag) {
            pluck_target = 0.0f;
        }
    }

    update_ref(ref_.shoot_ref_temp_, pluck_target);
}

void Shoot::pub_state()
{
    buff_data_.already_shoot_count = big_buff_shoot_count;
    buff_state_pub_.publish(buff_data_);
}

void Shoot::update_ref(float shoot_ref, float pluck_ref)
{
    ref_.shoot_ref_temp_ = shoot_ref;
    ref_.pluck_ref_temp_ = pluck_ref;
}

void Shoot::update_states()
{
    for (size_t i = 0; i < static_cast<size_t>(FriType::AMOUNT); ++i) {
        if (shoot_joints_.fri_joint_[i].alive_) {
            states_.fri_speed_[i] = shoot_joints_.fri_joint_[i].feedback_.speed;
            states_.fri_position_[i] = shoot_joints_.fri_joint_[i].feedback_.angle;
        }
    }

    if (shoot_joints_.pluck_joint_.alive_) {
        states_.pluck_position_ = shoot_joints_.pluck_joint_.feedback_.angle;
        states_.pluck_speed_ = shoot_joints_.pluck_joint_.feedback_.speed;
        leso_.update(states_.pluck_position_, shoot_joints_.pluck_joint_.output_, period_);
    }
}

void Shoot::change_mode(app::AppState shoot_mode)
{
    mode_ = shoot_mode;
    if (mode_ != app::AppState::GAME) {
        set_pluck_mode(PluckType::VELOCITY_CONTROL);
    }
}

void Shoot::set_pluck_mode(PluckType pluck_mode)
{
    if (pluck_mode != pluck_mode_) {
        pluck_mode_ = pluck_mode;
        switch (pluck_mode_) {
        case PluckType::POSITION_CONTROL:
            shoot_joints_.pluck_joint_.control_.mode_change(ControlMode::POS);
            ref_.pluck_ref_ = ref_.pluck_ref_temp_;
            shoot_joints_.pluck_joint_.control_.set_v_ki(param::shoot::dual_pid::pluck.V_ki_buff);
            break;
        case PluckType::VELOCITY_CONTROL:
            shoot_joints_.pluck_joint_.control_.mode_change(ControlMode::VEL);
            shoot_joints_.pluck_joint_.control_.set_v_ki(param::shoot::dual_pid::pluck.V_ki);
            break;
        default:
            break;
        }
    }
}

void Shoot::fri_check()
{
    static bool first_enter = true;
    static float pluck_pos_temp = 0.0f;

    shoot_mode_map_[mode_]();

    for (std::size_t i = 0; i < static_cast<size_t>(FriType::AMOUNT); ++i) {
        if (std::abs(fri_ramp_.get_actual_target() - std::abs(states_.fri_speed_[i])) > 100 || std::abs(ref_.fri_ref_[i]) < 100.0f) {
            if (first_enter) {
                first_enter = false;
                pluck_pos_temp = states_.pluck_position_;
            }

            if (pluck_mode_ == PluckType::POSITION_CONTROL) {
                ref_.pluck_ref_ = pluck_pos_temp;
            } else {
                ref_.pluck_ref_ = 0.0f;
            }
            break;
        } else {
            first_enter = true;
        }
    }
}

void Shoot::ctrl_compute()
{
    if (motor_protect.keep_protect_flag) {
        for (size_t i = 0; i < static_cast<size_t>(FriType::AMOUNT); ++i) {
            shoot_joints_.fri_joint_[i].control_.reset();
            shoot_joints_.fri_joint_[i].output_ = 0.0f;
        }

        shoot_joints_.pluck_joint_.control_.reset();
        shoot_joints_.pluck_joint_.output_ = 0.f;
        leso_.reset();
        return;
    }

    if (std::abs(fri_ramp_.get_actual_target()) < 1e-6f) {
        for (size_t i = 0; i < static_cast<size_t>(FriType::AMOUNT); ++i) {
            shoot_joints_.fri_joint_[i].control_.reset();
            shoot_joints_.fri_joint_[i].output_ = 0.0f;
        }

    } else {
        for (size_t i = 0; i < static_cast<size_t>(FriType::AMOUNT); ++i) {
            shoot_joints_.fri_joint_[i].control_.compute(ref_.fri_ref_[i], states_.fri_speed_[i]);
            shoot_joints_.fri_joint_[i].output_ = shoot_joints_.fri_joint_[i].control_.out();
        }
    }


    float states[3] = {};
    leso_.get_state(states);
    float disturbance_torque = leso_.get_disturbance_torque();

    shoot_joints_.pluck_joint_.control_.algorithm_compute(
        ref_.pluck_ref_,
        { states[0], states[1] }, period_);

    shoot_joints_.pluck_joint_.output_ = shoot_joints_.pluck_joint_.control_.out();

    if (!is_reverse_) {
        shoot_joints_.pluck_joint_.output_ -= disturbance_torque;
    }
}

void Shoot::enable_ctrl()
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

    visit_func(g_can_configs[static_cast<std::size_t>(CanName::fri_left)], shoot_joints_.fri_joint_[static_cast<size_t>(FriType::LEFT)].output_);
    visit_func(g_can_configs[static_cast<std::size_t>(CanName::fri_right)], shoot_joints_.fri_joint_[static_cast<size_t>(FriType::RIGHT)].output_);
    visit_func(g_can_configs[static_cast<std::size_t>(CanName::pluck)], shoot_joints_.pluck_joint_.output_);
}

void Shoot::motor_soft_start()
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

void Shoot::shoot_controller(float period)
{
    current_time = algorithm::time::get_current_time_ns() * 1e-9f;
    this->period_ = period > 1e-6f ? period : 1e-6f;
    sub_update();
    referee_update();

    update_ref();
    update_states();

    motor_soft_start();

    control_check();
    fri_check();
    ctrl_compute();

    enable_ctrl();

    pub_state();
}

void Shoot::shoot_protect()
{
    for (auto& fri_joint : shoot_joints_.fri_joint_) {
        fri_joint.control_.reset();
    }

    shoot_joints_.pluck_joint_.control_.reset();

    ref_.fri_ref_.fill(0.0);

    if (first_enter_protect_) {
        pluck_pos_temp = states_.pluck_position_;
        first_enter_protect_ = false;
    }
    if (pluck_mode_ == PluckType::POSITION_CONTROL) {
        ref_.pluck_ref_ = ref_.pluck_ref_temp_ = pluck_pos_temp;
    } else {
        ref_.pluck_ref_ = ref_.pluck_ref_temp_ = 0.0;
    }
}

void Shoot::shoot_hand()
{
    first_enter_protect_ = true;

    fri_ramp_.set_target(ref_.shoot_ref_temp_);
    fri_ramp_.update_target();
    auto ramp_target = fri_ramp_.get_ramp_target();

    ref_.fri_ref_[0] = -ramp_target;
    ref_.fri_ref_[1] = ramp_target;
    ref_.pluck_ref_ = ref_.pluck_ref_temp_;
}

void Shoot::shoot_game()
{
    first_enter_protect_ = true;

    fri_ramp_.set_target(ref_.shoot_ref_temp_);
    fri_ramp_.update_target();
    auto ramp_target = fri_ramp_.get_ramp_target();

    ref_.fri_ref_[0] = -ramp_target;
    ref_.fri_ref_[1] = ramp_target;

    ref_.pluck_ref_ = ref_.pluck_ref_temp_;
}
}
