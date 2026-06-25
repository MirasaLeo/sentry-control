#include "remote.hpp"
#include "module/remote/dt7/dt7.hpp"
#include "module/remote/et08a/et08a.hpp"
#include "module/remote/vtm/vtm.hpp"
#include "module/topic/topic.hpp"
#include "param_generated.hpp"
#include "time/time.hpp"
#include "topic_package/package.hpp"
#include "utility/user_assert.hpp"
#include <cmath>
#include <numbers>

namespace app::remote {
Remote::Remote(bsp::uart::UART::Lazy& uart)
    : uart(uart.init())
{
    if (std::strcmp(param::remote::param.kind, "dt7") == 0) {
        setup_remote<app::DT7RemoteInfo, module::remote::dt7::Remote>();
    } else if (std::strcmp(param::remote::param.kind, "et08a") == 0) {
        setup_remote<app::ET08ARemoteInfo, module::remote::et08::Remote>();
    } else if (std::strcmp(param::remote::param.kind, "vtm") == 0) {
        setup_remote<app::VTMRemoteInfo, module::remote::vtm::Remote>();
    } else {
        assert_always(false && "Unsupported remote type");
    }

    module::topic::MessageCenter::instance().register_topic(gimbal_ref_publisher, "/gimbal_ref");
    module::topic::MessageCenter::instance().register_topic(chassis_ref_publisher, "/chassis_ref");
    module::topic::MessageCenter::instance().register_topic(shoot_ref_publisher, "/shoot_ref");

    module::topic::MessageCenter::instance().subscribe(gimbal_imu_sub_.sub_, "/fb/gimbal/imu");

    module::topic::MessageCenter::instance().subscribe(chassis_imu_sub_.sub_, "/fb/board/host");

    module::topic::MessageCenter::instance().subscribe(game_status_sub_.sub_, "/referee/game_state");

    turn_over_up_limit_cos = std::cos(param::remote::param.turn_over_angle);
    turn_over_up_free_cos = std::cos(param::remote::param.turn_over_free_angle);
}

Remote::~Remote()
{
    std::visit([](auto& sub) {
        module::topic::MessageCenter::instance().unsubscribe(sub, topic_name);
    },
        subscriber);

    std::visit([](auto& pub) {
        module::topic::MessageCenter::instance().unregister_publisher(&pub);
    },
        package_.publisher);

    module::topic::MessageCenter::instance().unregister_publisher(&gimbal_ref_publisher);
    module::topic::MessageCenter::instance().unregister_publisher(&chassis_ref_publisher);
    module::topic::MessageCenter::instance().unregister_publisher(&shoot_ref_publisher);

    module::topic::MessageCenter::instance().unsubscribe(gimbal_imu_sub_.sub_, "/fb/gimbal/imu");

    module::topic::MessageCenter::instance().unsubscribe(chassis_imu_sub_.sub_, "/fb/board/host");

    module::topic::MessageCenter::instance().unsubscribe(game_status_sub_.sub_, "/referee/game_state");
}

void Remote::run()
{
    uint8_t callback_buf[64] = {};
    size_t callback_len = 0;

    update_sub();

    auto res = uart.rx_ring_buf.pop_front_multi([&](uint8_t byte) {
        callback_buf[callback_len++] = byte;
    },
        sizeof(callback_buf));

    if (res != 0) {
        if (rx_run_callback_) {
            rx_run_callback_(callback_buf, res);
        }
    }

    std::visit([this](auto& active_sub) {
        using SubType = std::decay_t<decltype(active_sub)>;

        if constexpr (std::is_same_v<SubType, module::topic::Subscriber<app::DT7RemoteInfo, 1>>) {
            app::DT7RemoteInfo info;
            while (active_sub.pop(info)) {
                dt7_process(info);
            }
        } else if constexpr (std::is_same_v<SubType, module::topic::Subscriber<app::ET08ARemoteInfo, 1>>) {
            app::ET08ARemoteInfo info;
            while (active_sub.pop(info)) {
                et08a_process(info);
            }
        } else if constexpr (std::is_same_v<SubType, module::topic::Subscriber<app::VTMRemoteInfo, 1>>) {
            app::VTMRemoteInfo info;
            while (active_sub.pop(info)) {
                vtm_process(info);
            }
        }
    },
        subscriber);

    alive_detect();
}

void Remote::set_alive(float current_time)
{
    this->remote_alive_time = current_time;
}

void Remote::alive_detect()
{
    if (static_cast<float>(algorithm::time::get_current_time_s()) - this->remote_alive_time > remote_max_alive_interval) {
        for (auto& press : vtm_press) {
            press.reset();
        }

        pub(app::AppState::OFFLINE, app::ChassisMode::FREE, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, false, false);

        if (remote_offline_count == 0) {
            remote_offline_count = 1;
        }
    } else {
        remote_offline_count = 0;
    }

    if (remote_offline_count == 1) {
        printk("Remote connection lost!\n");
        remote_offline_count = 2;
    }
}

void Remote::pub(app::AppState state, app::ChassisMode chassis_mode, float yaw_offset, float pitch_abs, float chassis_vx, float chassis_vy, float chassis_vz, bool fri_on, bool pluck_on)
{
    if (turn_on_autoaim_separately) {
        gimbal_data.state = AppState::GAME;
    } else {
        gimbal_data.state = state;
    }
    chassis_data.state = state;
    shoot_data.state = state;

    gimbal_data.yaw_offset = yaw_offset;
    gimbal_data.pitch_abs = pitch_abs;

    chassis_data.chassis_vx = chassis_vx;
    chassis_data.chassis_vy = chassis_vy;
    chassis_data.chassis_vz = chassis_vz;

    chassis_data.mode = chassis_mode;

    shoot_data.fri_on = fri_on;
    shoot_data.pluck_on = pluck_on;

    if (state == AppState::GAME && game_status_sub_.alive_ && game_status_sub_.info_.game_progress == 4) {
        shoot_data.fri_on = true;
        shoot_data.pluck_on = true;
        chassis_data.mode = ChassisMode::SPIN;
    }

    gimbal_ref_publisher.publish(gimbal_data);
    chassis_ref_publisher.publish(chassis_data);
    shoot_ref_publisher.publish(shoot_data);
}

void Remote::update_sub()
{
    float current_time = algorithm::time::get_current_time_s();

    if (gimbal_imu_sub_.sub_.pop(gimbal_imu_sub_.info_)) {
        gimbal_imu_sub_.alive_ = true;
        gimbal_imu_sub_.timestamp_ = current_time;
    } else {
        if (current_time - gimbal_imu_sub_.timestamp_ > 0.1f) {
            gimbal_imu_sub_.alive_ = false;
        }
    }

    if (chassis_imu_sub_.sub_.pop(chassis_imu_sub_.info_)) {
        chassis_imu_sub_.alive_ = true;
        chassis_imu_sub_.timestamp_ = current_time;
    } else {
        if (current_time - chassis_imu_sub_.timestamp_ > 0.1f) {
            chassis_imu_sub_.alive_ = false;
        }
    }

    if (gimbal_imu_sub_.alive_) {
        gimbal_imu_protect = false;
    } else {
        gimbal_imu_protect = true;
    }

    if (chassis_imu_sub_.alive_ && chassis_imu_sub_.info_.imu_alive) {
        slope_angle_cos = std::cos(chassis_imu_sub_.info_.imu_euler[0]) * std::cos(chassis_imu_sub_.info_.imu_euler[1]);

        if (slope_angle_cos < turn_over_up_limit_cos) {
            chassis_imu_protect = true;
        } else if (slope_angle_cos > turn_over_up_free_cos) {
            chassis_imu_protect = false;
        }
    }

    if (gimbal_imu_protect || chassis_imu_protect) {
        mandatory_protection = true;
    } else {
        mandatory_protection = false;
    }

    if (game_status_sub_.sub_.pop(game_status_sub_.info_)) {
        game_status_sub_.alive_ = true;
        game_status_sub_.timestamp_ = current_time;
    } else if (current_time - game_status_sub_.timestamp_ > 2.0f) {
        game_status_sub_.alive_ = false;
    }
}

void Remote::dt7_process(const app::DT7RemoteInfo& info)
{
    float current_time = algorithm::time::get_current_time_s();
    set_alive(current_time);
    constexpr float deg2rad = std::numbers::pi_v<float> / 180.0f;
    constexpr float joystick_limit_inv = 1.0f / 660.0f;

    float yaw_offset = -info.ch[0] * 0.6f * deg2rad * joystick_limit_inv;
    float pitch_abs = -info.ch[1] * 1.0f * deg2rad * joystick_limit_inv;

    float chassis_vx = info.ch[3] * 3.0f * joystick_limit_inv;
    float chassis_vy = -info.ch[2] * 3.0f * joystick_limit_inv;

    bool pluck_on = false;
    // dt7_fire_flag = false;
    app::ChassisMode chassis_mode = app::ChassisMode::FREE; // 默认模式
    switch (info.s[0]) {
    case module::remote::dt7::SW_STATE::UP:
        chassis_mode = ChassisMode::SPIN;
        // {
        //     dt7_fire_flag = true;
        //     pluck_on = true;
        // }
        break;
    case module::remote::dt7::SW_STATE::MID:
        chassis_mode = ChassisMode::FOLLOW;
        break;
    case module::remote::dt7::SW_STATE::DOWN:
        chassis_mode = ChassisMode::FREE;
        break;
    default:
        chassis_mode = ChassisMode::FOLLOW;
        break;
    }

    app::AppState current_state = app::AppState::PROTECT; // 默认状态
    switch (info.s[1]) {
    case module::remote::dt7::SW_STATE::UP:
        current_state = app::AppState::GAME;
        break;
    case module::remote::dt7::SW_STATE::MID:
        current_state = app::AppState::HAND;
        break;
    case module::remote::dt7::SW_STATE::DOWN:
        current_state = app::AppState::PROTECT;
        break;
    default:
        current_state = app::AppState::OFFLINE;
    }

    if (info.ch[4] < -580) {
        if (!dt7_begin_count_fire) {
            dt7_begin_count_fire = true;
            dt7_fire_first_time = current_time;
            dt7_action_triggered = false;
        }

        dt7_hold_time = current_time - dt7_fire_first_time;

        if (dt7_hold_time >= dt7_allow_fire_time && !dt7_action_triggered) {
            dt7_fire_flag = !dt7_fire_flag;
            dt7_action_triggered = true;
        }

        pluck_on = false;
    } else if (info.ch[4] > 0) {
        if (dt7_fire_flag) {
            pluck_on = true;
        } else {
            pluck_on = false;
        }

        dt7_begin_count_fire = false;

    } else {
        pluck_on = false;
        dt7_begin_count_fire = false;
    }

    if (mandatory_protection) {
        current_state = app::AppState::PROTECT;
    }

    if (current_state == app::AppState::PROTECT || current_state == app::AppState::OFFLINE) {
        pluck_on = false;
        dt7_fire_flag = false;
    }

    pub(current_state, chassis_mode, yaw_offset, pitch_abs, chassis_vx, chassis_vy, 0.0f, dt7_fire_flag, pluck_on);
}

void Remote::et08a_process(const app::ET08ARemoteInfo& info)
{

    set_alive(algorithm::time::get_current_time_s());
    constexpr float deg2rad = std::numbers::pi_v<float> / 180.0f;
    constexpr float joystick_limit_inv = 1.0f / 671.0f;

    float yaw_offset = info.ch[0] * 0.8f * deg2rad * joystick_limit_inv;
    float pitch_abs = -info.ch[1] * 1.0f * deg2rad * joystick_limit_inv;

    float chassis_vx = info.ch[2] * 3.0f * joystick_limit_inv;
    float chassis_vy = -info.ch[3] * 3.0f * joystick_limit_inv;

    bool fri_on = false;
    bool pluck_on = false;

    switch (info.s[0]) {
    case module::remote::et08::SW_STATE::UP:
        fri_on = true;
        break;
    default:
        fri_on = false;
        break;
    }

    app::AppState current_state = app::AppState::PROTECT;
    switch (info.s[1]) {
    case module::remote::et08::SW_STATE::UP:
        current_state = app::AppState::GAME;
        break;
    case module::remote::et08::SW_STATE::MID:
        current_state = app::AppState::HAND;
        break;
    case module::remote::et08::SW_STATE::DOWN:
        current_state = app::AppState::PROTECT;
        break;
    default:
        current_state = app::AppState::OFFLINE;
        break;
    }

    app::ChassisMode chassis_mode = app::ChassisMode::FREE;
    switch (info.s[3]) {
    case module::remote::et08::SW_STATE::UP:
        chassis_mode = ChassisMode::SPIN;
        break;
    default:
        chassis_mode = ChassisMode::FOLLOW;
        break;
    }

    // switch (info.s[3]) {
    // case module::remote::et08::SW_STATE::UP:
    pluck_on = true;
    //     break;
    // default:
    //     pluck_on = false;
    //     break;
    // }

    if (mandatory_protection) {
        current_state = app::AppState::PROTECT;
    }

    pub(current_state, chassis_mode, yaw_offset, pitch_abs, chassis_vx, chassis_vy, 0.0f, fri_on, pluck_on);
}

void Remote::vtm_pc_process(const app::AppState& current_state, const PCRemote& pc_remote)
{
    constexpr float deg2rad = std::numbers::pi_v<float> / 180.0f;
    constexpr float joystick_limit_inv = 1.0f / 32768.0f;

    app::ChassisMode chassis_mode = app::ChassisMode::FREE;

    float v_x = 0.0f;
    float v_y = 0.0f;

    bool fri_on = false;
    bool pluck_on = false;

    // 处理鼠标移动
    float yaw_offset = -pc_remote.mouse[0] * 80.0f * deg2rad * joystick_limit_inv;
    float pitch_abs = -pc_remote.mouse[1] * 60.0f * deg2rad * joystick_limit_inv;

    // 处理鼠标按键
    if (pc_remote.mouse_press[0]) { // 左键
        pluck_on = true;
    } else {
        pluck_on = false;
    }

    if (pc_remote.mouse_press[1]) { // 右键
        turn_on_autoaim_separately = true;
    } else {
        turn_on_autoaim_separately = false;
    }

    if (mouse_mid.get_press_data(pc_remote.mouse_press[2])) { // 中键
        fri_on = true;
    } else {
        fri_on = false;
    }

    if (pc_remote.keyboard & PCKey::S)
        v_y -= 1.5f;
    if (pc_remote.keyboard & PCKey::W)
        v_y += 1.5f;
    if (pc_remote.keyboard & PCKey::D)
        v_x += 1.5f;
    if (pc_remote.keyboard & PCKey::A)
        v_x -= 1.5f;
    if (pc_remote.keyboard & PCKey::SHIFT) {
        v_x *= 2.0f;
        v_y *= 2.0f;
    }
    if (pc_remote.keyboard & PCKey::CTRL) {
        v_x *= 0.5f;
        v_y *= 0.5f;
    }
    if (key_spin.get_press_data(pc_remote.keyboard & PCKey::R)) {
        chassis_mode = app::ChassisMode::SPIN;
    } else {
        chassis_mode = app::ChassisMode::FOLLOW;
    }

    pub(current_state, chassis_mode, yaw_offset, pitch_abs, v_x, v_y, 0.0f, fri_on, pluck_on);
}

void Remote::vtm_normal_process(const app::AppState& current_state, const app::VTMRemoteInfo& info)
{
    constexpr float deg2rad = std::numbers::pi_v<float> / 180.0f;
    constexpr float joystick_limit_inv = 1.0f / 660.0f;

    app::ChassisMode chassis_mode = app::ChassisMode::FREE;

    float yaw_offset = 0.0f;
    float pitch_abs = 0.0f;

    float chassis_vx = 0.0f;
    float chassis_vy = 0.0f;
    float chassis_vz = 0.0f;

    bool fri_on = vtm_press[1].flag;
    bool pluck_on = vtm_press[2].flag;

    yaw_offset = -info.ch[0] * 0.7f * deg2rad * joystick_limit_inv;
    pitch_abs = -info.ch[1] * 1.0f * deg2rad * joystick_limit_inv;
    chassis_vy = -info.ch[2] * 3.0f * joystick_limit_inv;
    chassis_vx = info.ch[3] * 3.0f * joystick_limit_inv;
    chassis_vz = info.ch[4] * 6.0f * joystick_limit_inv;

    chassis_mode = chassis_vz == 0.0f ? app::ChassisMode::FOLLOW : app::ChassisMode::FREE;

    pub(current_state, chassis_mode, yaw_offset, pitch_abs, chassis_vx, chassis_vy, chassis_vz, fri_on, pluck_on);
}

void Remote::vtm_process(const app::VTMRemoteInfo& info)
{
    set_alive(algorithm::time::get_current_time_s());

    for (std::size_t i = 0; i < 4; i++) {
        vtm_press[i].get_press_data(info.press_sw[i] == module::remote::vtm::PRESS_SW_STATE::PRESS ? true : false);
    }

    if (!vtm_press[0].flag || mandatory_protection) {
        pub(app::AppState::PROTECT, app::ChassisMode::FREE, 0.0, 0.0, 0.0, 0.0, 0.0, false, false);
        return;
    }

    app::AppState current_state = app::AppState::PROTECT;

    switch (info.mode_sw) {
    case module::remote::vtm::SW_STATE::C:
        current_state = app::AppState::HAND;
        vtm_pc_mode = true;
        break;
    case module::remote::vtm::SW_STATE::N:
        current_state = app::AppState::HAND;
        vtm_pc_mode = false;
        break;
    case module::remote::vtm::SW_STATE::S:
        current_state = app::AppState::GAME;
        break;
    default:
        break;
    }

    if (vtm_pc_mode) {
        PCRemote vtm_pc_remote_;
        vtm_pc_remote_.mouse[0] = info.mouse[0];
        vtm_pc_remote_.mouse[1] = info.mouse[1];
        vtm_pc_remote_.mouse[2] = info.mouse[2];
        vtm_pc_remote_.mouse_press[0] = info.mouse_press[0];
        vtm_pc_remote_.mouse_press[1] = info.mouse_press[1];
        vtm_pc_remote_.mouse_press[2] = info.mouse_press[2];
        vtm_pc_remote_.keyboard = info.key_v;
        vtm_pc_process(current_state, vtm_pc_remote_);
    } else {
        vtm_normal_process(current_state, info);
    }
}
}
