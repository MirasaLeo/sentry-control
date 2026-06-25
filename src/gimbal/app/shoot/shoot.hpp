#pragma once

#include <array>
#include <functional>
#include <unordered_map>

#include "algorithm/control/PID/pid.hpp"
#include "algorithm/ramp_input/ramp_input.hpp"
#include "control.hpp"
#include "module/referee/referee_struct.hpp"
#include "module/topic/topic.hpp"
#include "observer/LESO/leso.hpp"
#include "topic_package/package.hpp"

namespace app::shoot {
enum class PluckType {
    VELOCITY_CONTROL,
    POSITION_CONTROL
};

enum class FriType {
    LEFT = 0,
    RIGHT = 1,
    AMOUNT // Number of fri wheels
};

class Shoot {
public:
    struct FriJoint {
        float output_ = 0.0f;
        module::topic::Subscriber<app::MotorInfo, 1> feedback_sub_;
        app::MotorInfo feedback_;
        float fb_timestamp_ = 0.0f;
        bool alive_ = false;
        algorithm::control::pid::PID control_;
    };

    struct PluckJoint {
        float output_ = 0.0f;
        module::topic::Subscriber<app::MotorInfo, 1> feedback_sub_;
        app::MotorInfo feedback_;
        float fb_timestamp_ = 0.0f;
        bool alive_ = false;
        PluckAlgorithm control_;
    };

    Shoot();

    void shoot_controller(float period);
    void param_update();

private:
    void update_ref();
    void update_ref(float shoot_ref, float pluck_ref);
    void update_states();
    void change_mode(app::AppState shoot_mode);
    void set_pluck_mode(PluckType pluck_mode);
    void fri_check();
    void ctrl_compute();
    void enable_ctrl();

    void sub_update();
    void referee_update();

    void control_check();

    void pub_state();

private:
    void motor_soft_start();
    void shoot_protect();
    void shoot_offline();
    void shoot_hand();
    void shoot_game();

    struct {
        std::array<FriJoint, static_cast<size_t>(FriType::AMOUNT)> fri_joint_;
        PluckJoint pluck_joint_;
    } shoot_joints_;

    app::AppState mode_ = app::AppState::PROTECT;
    PluckType pluck_mode_ = PluckType::VELOCITY_CONTROL;
    struct {
        std::array<float, static_cast<size_t>(FriType::AMOUNT)> fri_speed_ = { 0.0 };
        std::array<float, static_cast<size_t>(FriType::AMOUNT)> fri_position_ = { 0.0 };
        float pluck_position_ = 0.0;
        float pluck_speed_ = 0.0;
    } states_;

    struct {
        std::array<float, static_cast<size_t>(FriType::AMOUNT)> fri_ref_ = { 0.0 };
        float shoot_ref_temp_ = 0.0;
        float pluck_ref_ = 0.0;
        float pluck_ref_temp_ = 0.0;
    } ref_;

    algorithm::ramp::RampInput fri_ramp_;
    bool first_enter_protect_ = true;

    std::unordered_map<app::AppState, std::function<void()>> shoot_mode_map_;

    float period_ = 0.1f;

    float fri_basic_speed;
    float pluck_basic_speed;
    float pluck_reverse_speed;
    float pluck_pos_reverse_rad;
    float pluck_overload_effort;
    float pluck_overload_check_time;
    float pluck_reverse_time;
    float fri_count_decline_vel;
    float fri_count_rise_vel;
    float shoot_heat_per;
    float amount_pellet_per_round;
    float pluck_reverse_rads;

    struct {
        module::topic::Subscriber<app::ShootRef, 1> shoot_ref_sub_;
        app::ShootRef shoot_ref_;
        float sub_timestamp_ = 0.0f;
        bool alive_ = false;
    } ref_sub_;

    struct {
        module::topic::Subscriber<app::HostGimbalCmdData, 1> host_cmd_sub_;
        app::HostGimbalCmdData host_cmd_;
        float sub_timestamp_ = 0.0f;
        bool alive_ = false;
    } host_cmd_sub_;

    struct {
        module::topic::Subscriber<app::HostBigBuffCmdData, 1> host_buff_sub_;
        app::HostBigBuffCmdData host_buff_;
        float sub_timestamp_ = 0.0f;
        bool alive_ = false;
    } host_buff_sub_;

    struct {
        module::topic::Subscriber<robot_status_t, 1> robot_status_sub_;
        robot_status_t robot_status_;
        float sub_timestamp_ = 0.0f;
        bool alive_ = false;
    } robot_status_sub_;

    struct {
        module::topic::Subscriber<power_heat_data_t, 1> sub_;
        power_heat_data_t shoot_data_;
        float sub_timestamp_ = 0.0f;
        bool alive_ = false;
    } heat_data_sub_;

    struct {
        module::topic::Subscriber<game_state_t, 1> sub_;
        game_state_t game_status_;
        float sub_timestamp_ = 0.0f;
        bool alive_ = false;
    } game_status_sub_;

    module::topic::Publisher<app::HostBigBuffStateData> buff_state_pub_;
    app::HostBigBuffStateData buff_data_;

    uint8_t big_buff_shoot_count = 0;
    uint8_t big_buff_shoot_amount = 0;
    uint8_t last_big_buff_count = 0;
    bool big_buff_shoot_flag = false;
    bool first_in_buff_flag = true;
    float buff_target_rad_temp;

    float detect_start_time_; // 检测计时器
    float reverse_start_time_; // 暂停计时器
    bool is_detecting_ = false; // 是否正在检测过载
    bool is_reverse_ = false; // 是否处于暂停状态

    bool is_shooting_drop = false;
    bool is_fri_ready = false;
    float control_check_time_last;
    float cool_zero_time;
    bool start_cool_flag = false;

    bool shoot_stop_flag = false;

    int shoot_cool = 0;

    int shoot_count = 0;
    uint16_t referee_heat = 0;
    float shoot_count_heat = 0;

    int shoot_limit = 0;

    float pluck_pos_temp = 0.0f;

    static constexpr float device_max_no_message_time = 0.1f; // 0.1 s
    static constexpr float host_cmd_max_no_message_time = 2.0f; // 2.0 s
    static constexpr float referee_max_no_message_time = 2.0f; // 2.0 s

    float pluck_check_position_ = 0.0f;
    enum FireStatus {
        NOT_FIRED = 0,
        POSSIBLE_FIRE = 1,
        VERIFIED = 2
    } fire_status_;
    float current_time;

    algorithm::observer::leso::LESO<2> leso_;

    struct {
        bool motors_recover_flag = false;
        float time;
        bool keep_protect_flag = true;
    } motor_protect;

    // ShootSMC shoot_smc_[static_cast<std::size_t>(FriType::AMOUNT)];
};
}
