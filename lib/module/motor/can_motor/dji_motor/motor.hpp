#pragma once

#include "../motor.hpp"
#include "can_generated.hpp"
#include "utility/immovable.hpp"

#include <numbers>

namespace module::can_motor::dji {
constexpr float ENCODER_MAX_VALUE = 8192.0f;
constexpr float HALF_ENCODER_MAX_VALUE = ENCODER_MAX_VALUE * 0.5f;

constexpr int16_t M2006_ID_BASE = 0x201;
constexpr int16_t M3508_ID_BASE = 0x201;
constexpr int16_t GM6020_ID_BASE = 0x205;

constexpr int16_t M2006_CAN_SEND1 = 0x200;
constexpr int16_t M2006_CAN_SEND2 = 0x1FF;
constexpr int16_t M3508_CAN_SEND1 = 0x200;
constexpr int16_t M3508_CAN_SEND2 = 0x1FF;
constexpr int16_t GM6020_CAN_SEND1 = 0x1FE;
constexpr int16_t GM6020_CAN_SEND2 = 0x2FE;

enum class MotorType {
    M2006,
    M3508,
    GM6020
};

enum class MotorMaxOutput : int16_t {
    M2006 = 10000,
    M3508 = 16384,
    GM6020 = 16384
};

enum class MotorTorqueConstant : uint16_t {
    // mNm/A
    M2006 = 180,
    M3508 = 300,
    GM6020 = 741
};

class Motor : public MotorBase, public utility::Immovable {
protected:
    void config_cmd_array() override;

public:
    Motor() = delete;
    Motor(CanType type, uint32_t std_id, float motor_ratio, float init_position = 0.0f);

    void can_data_solve(const can_frame& frame) override;

    void update_info() override;

    void write_can_cmd(float cmd) override;

private:
    inline void rpm_to_angular_velocity()
    {
        motor_vel_ = (float)ecd_rpm / motor_ratio_ * 2.0f * std::numbers::pi_v<float> / 60.0f;
    }

    CanType motor_type;

    uint16_t ecd_agl = 0;
    int16_t ecd_rpm = 0;
    int16_t ecd_cur = 0; // mA
    int8_t ecd_tmp = 0;

    int32_t delta_ecd_agl = 0;

    int32_t ecd_round = 0;

    uint16_t ecd_agl_last = 0;

    float motor_agl_origin_ = 0.0f;

    float motor_torque_constant_ = 0.0f; // mNm/mA
    float effort_ratio_ = 1.0f;
    int16_t motor_max_cmd = 0;
    float ecd_cur_to_motor_cur = 0.0f;

    uint8_t data[2] = { 0 };
};
}
