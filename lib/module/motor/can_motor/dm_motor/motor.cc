#include "./motor.hpp"
#include "utility/user_assert.hpp"

namespace module::can_motor::dm {
void Motor::config_cmd_array()
{
    int data_location = 0;
    this->can_data_format.data = this->data;
    this->can_data_format.byte_length = 2;
    switch (motor_type) {
    case MotorType::J4310: {
        data_location = this->std_id_ - DM_ID_BASE;
        if (data_location / 4 == 0) {
            this->can_data_format.cmd_id = DM_CAN_SEND1;
            this->can_data_format.byte_start = 2 * data_location;
        } else {
            this->can_data_format.cmd_id = DM_CAN_SEND2;
            this->can_data_format.byte_start = 2 * (data_location % 4);
        }

    } break;
    default:
        break;
    }
}

Motor::Motor(CanType type, uint32_t std_id, float motor_ratio, float phi_f, float init_position)
    : MotorBase(std_id, motor_ratio, init_position)
{
    if (type == CanType::DM_MOTOR_4310) {
        this->motor_type = MotorType::J4310;

        this->phi_f_ = phi_f;

        // 4310 电机原装减速比10:1
        if (std::abs(this->motor_ratio_ - 10.0f) > 1e-6f) {
            // 非原装减速比
            effort_ratio_ = this->motor_ratio_ / 10.0f;
            effort_ratio_inv_ = 1.0f / effort_ratio_;
        }
        // 4310的极对数为14
        motor_torque_constant_ = 1.5f * 14.0f * phi_f * motor_ratio; // mNm/mA
    } else {
        assert_always(false && "DM Motor Type Error!");
    }

    config_cmd_array();
}

void Motor::can_data_solve(const can_frame& frame)
{
    this->set_online();

    ecd_agl = (uint16_t)(frame.data[0] << 8 | frame.data[1]);
    ecd_rpm = (int16_t)(frame.data[2] << 8 | frame.data[3]);
    ecd_cur = (int16_t)(frame.data[4] << 8 | frame.data[5]);
    ecd_tmp = frame.data[6];
    ecd_status = frame.data[7];

    if (is_first_frame_) {
        ecd_agl_last = ecd_agl;
        ecd_round = 0;
        is_first_frame_ = false;
        return;
    }

    int32_t diff = (int32_t)ecd_agl - (int32_t)ecd_agl_last;
    if (ecd_agl - ecd_agl_last > HALF_ENCODER_MAX_VALUE) {
        diff -= ENCODER_MAX_VALUE;
        ecd_round--;
    } else if (ecd_agl - ecd_agl_last < -HALF_ENCODER_MAX_VALUE) {
        diff += ENCODER_MAX_VALUE;
        ecd_round++;
    }

    delta_ecd_agl = diff;
    ecd_agl_last = ecd_agl;

    if (ecd_tmp >= motor_max_temperature) {
        over_temperature_ = true;
    } else if (ecd_tmp <= motor_recovery_temperature) {
        over_temperature_ = false;
    }
}

void Motor::update_info()
{
    // 反馈的rpm单位是0.01rpm 同时反馈的是过了减速箱的转速
    rpm_to_angular_velocity();

    delta_angle_ = (float)delta_ecd_agl / ENCODER_MAX_VALUE * 2.0f * std::numbers::pi_v<float>;

    // 反馈的是输出轴的角度，不用除减速比
    motor_agl_origin_ = static_cast<float>(ecd_agl) / ENCODER_MAX_VALUE * 2.0f * std::numbers::pi_v<float> + static_cast<float>(ecd_round) * 2.0f * std::numbers::pi_v<float>;

    motor_angle_ = motor_agl_origin_ * effort_ratio_inv_ - init_position_;

    float motor_cur_ = (float)ecd_cur; // mA

    motor_torque_ = motor_cur_ * motor_torque_constant_ * effort_ratio_ * 0.001f; // Nm
    temperature_ = ecd_tmp;
}

void Motor::write_can_cmd(float cmd)
{
    int cmd_int = 0;
    if (!over_temperature_) {
        float cmd_cur = cmd / motor_torque_constant_ / effort_ratio_; // A

        cmd_cur = std::clamp(cmd_cur, -MAX_CURRENT, MAX_CURRENT);
        cmd_int = static_cast<int>(cmd_cur / MAX_CURRENT * CMD_MAX);
    }

    // 先低后高
    for (int i = 0; i < this->can_data_format.byte_length; i++)
        this->can_data_format.data[i] = static_cast<uint8_t>((cmd_int >> (8 * i)) & 0xFF);
}
}
