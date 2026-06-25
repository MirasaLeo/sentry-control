#pragma once

#include "module/referee/referee_struct.hpp"
#include "module/remote/dt7/dt7.hpp"
#include "module/remote/et08a/et08a.hpp"
#include "module/remote/vtm/vtm.hpp"
namespace app {
enum class AppState {
    OFFLINE = 0,
    PROTECT,
    HAND,
    GAME
};

enum class ChassisMode {
    FREE,
    FOLLOW,
    SPIN
};

struct MotorInfo {
    float angle;
    float delta_angle;
    float speed;
    float torque;
    uint8_t temp;
};

struct CapInfo {
    uint8_t status;
    float chassis_power;
    float referee_power;
    float chassis_power_limit;
    uint8_t cap_energy;
};

struct IMUInfo {
    float euler[3];
    float accel[3];
    float gyro[3];
};

struct ET08ARemoteInfo {
    int16_t ch[4];
    module::remote::et08::SW_STATE s[4];
};

struct DT7RemoteInfo {
    int16_t ch[5];
    module::remote::dt7::SW_STATE s[2];
};

struct VTMRemoteInfo {
    int16_t ch[5];
    module::remote::vtm::SW_STATE mode_sw;
    module::remote::vtm::PRESS_SW_STATE press_sw[4];
    int16_t mouse[3];
    int16_t mouse_press[3];
    uint16_t key_v;
};

struct GimbalRef {
    float yaw_offset = 0.0f;
    float pitch_abs = 0.0f;
    AppState state = AppState::PROTECT;
};

struct ChassisRef {
    float chassis_vx = 0.0f;
    float chassis_vy = 0.0f;
    float chassis_vz = 0.0f;
    AppState state = AppState::PROTECT;
    ChassisMode mode = ChassisMode::FOLLOW;
};

struct ShootRef {
    bool fri_on = false;
    bool pluck_on = false;
    AppState state = AppState::PROTECT;
};

struct GimbalCMD {
    float yaw_motor_torque = 0.0f;
    float pitch_motor_torque = 0.0f;
    float big_yaw_motor_torque = 0.0f;
};

struct ChassisCMD {
    float chassis_motor[4] = { 0.0f };
};

struct ShootCMD {
    float fri_motor_torque[2] = { 0.0f };
    float pluck_motor_torque = 0.0f;
};

struct HostChassisCmdData {
    float linear_x;
    float linear_y;
    float angular_z;
};

struct HostBigBuffCmdData {
    uint8_t shoot_count;
};

struct HostGimbalCmdData {
    uint8_t mode; // 0 不控制 1 控制 控制云台 2 巡逻
    uint8_t fire; // 普通自瞄 0 不开火 1 普通自瞄开火 2 控制打符
    float yaw;
    float yaw_vel;
    float yaw_acc;
    float pitch;
    float pitch_vel;
    float pitch_acc;
};

struct HostChassisTwistData {
    float linear_x;
    float linear_y;
    float angular_z;
};

struct HostBigBuffStateData {
    uint32_t already_shoot_count;
};

struct HostGimbalStateData {
    uint8_t enemy_color; // 'R' for red, 'B' for blue
    float q[4]; // w x y z
    float yaw;
    float yaw_vel;
    float pitch;
    float pitch_vel;
    float big_yaw_relative_to_yaw_angle;
    float bullet_speed;
    uint16_t bullet_count;
};

struct HostRefereeOriginData {
    std::size_t data_len;
    uint8_t data[::PROTOCAL_FRAME_MAX_SIZE];
};

}
