#pragma once

#include "../motor.hpp"
#include "can_generated.hpp"

#include <cstdint>
#include <numbers>

namespace module::can_motor::dm {
constexpr float ENCODER_MAX_VALUE = 8191.0f;
constexpr float HALF_ENCODER_MAX_VALUE = ENCODER_MAX_VALUE / 2.0f;
constexpr float CMD_MAX = 16384.0f;
constexpr float MAX_CURRENT = 10.25; // A

constexpr int16_t DM_ID_BASE = 0x301;

constexpr int16_t DM_CAN_SEND1 = 0x3FE;
constexpr int16_t DM_CAN_SEND2 = 0x4FE;

enum class MotorType {
    J4310,
};

class Motor : public MotorBase, public utility::Immovable {
protected:
    void config_cmd_array() override;

public:
    Motor() = delete;
    Motor(CanType type, uint32_t std_id, float motor_ratio, float phi_f, float init_position = 0.0f);

    void can_data_solve(const can_frame& frame) override;

    void update_info() override;
    void write_can_cmd(float cmd) override;

private:
    inline void rpm_to_angular_velocity()
    {
        constexpr float scale = 1.0f / 100.0f;

        motor_vel_ = (float)ecd_rpm * scale * 2.0f * std::numbers::pi_v<float> / 60.0f * effort_ratio_inv_;
    }

    MotorType motor_type;

    uint16_t ecd_agl = 0;
    int16_t ecd_rpm = 0;
    int16_t ecd_cur = 0; // mA
    int8_t ecd_tmp = 0;
    uint8_t ecd_status = 0;
    int32_t delta_ecd_agl = 0;
    
    int32_t ecd_round = 0;

    uint16_t ecd_agl_last = 0;

    float motor_agl_origin_ = 0.0f;

    float motor_torque_constant_ = 0.0f; // mNm/mA
    float effort_ratio_ = 1.0f;
    float effort_ratio_inv_ = 1.0f;
    int16_t motor_max_cmd = 0;
    bool is_first_frame_ = true;
    float phi_f_ = 1.0f;

    uint8_t data[2] = { 0 };
};
}