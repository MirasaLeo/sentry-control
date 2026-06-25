#pragma once

#include "../../online_state/online_state.hpp"
#include "module/can_manager/can_manager.hpp"
#include <cmath>
#include <cstdint>
#include <sys/types.h>

namespace module::can_motor {

constexpr float motor_max_temperature = 70.0f; // ℃
constexpr float motor_recovery_temperature = 40.0f; // ℃

class MotorBase : public module::online_state::OnlineState {
protected:
    virtual void config_cmd_array() = 0;

    bool over_temperature_ = false;

public:
    module::can_manager::CANDataFormat can_data_format;

    uint32_t std_id_;

    float motor_angle_ = 0.0f; // rad
    float motor_vel_ = 0.0f; // rad/s
    float motor_torque_ = 0.0f; // Nm
    float motor_ratio_ = 0.0f;
    uint8_t temperature_ = 0; // ℃
    float delta_angle_ = 0.0f; // rad

    float init_position_ = 0.0f; // rad

public:
    MotorBase() = default;

    MotorBase(uint32_t std_id, float motor_ratio, float init_position = 0.0f)
        : std_id_(std_id)
        , motor_ratio_(motor_ratio)
        , init_position_(init_position * std::numbers::pi_v<float> / 180.0f)
    {
    }

    virtual void can_data_solve(const can_frame& frame) = 0;
    virtual void update_info() = 0;
    virtual void write_can_cmd(float cmd) = 0;
};
}
