#include "./motor.hpp"
#include "utility/user_assert.hpp"

namespace module::can_motor::dji {
void Motor::config_cmd_array()
{
    int data_location = 0;
    this->can_data_format.data = this->data;
    this->can_data_format.byte_length = 2;
    switch (motor_type) {
    case CanType::DJI_MOTOR_2006:
        data_location = std_id_ - M2006_ID_BASE;
        if (data_location / 4 == 0) {
            this->can_data_format.cmd_id = M2006_CAN_SEND1;
            this->can_data_format.byte_start = 2 * data_location;
        } else {
            this->can_data_format.cmd_id = M2006_CAN_SEND2;
            this->can_data_format.byte_start = 2 * (data_location % 4);
        }

        break;
    case CanType::DJI_MOTOR_3508:
        data_location = std_id_ - M3508_ID_BASE;
        if (data_location / 4 == 0) {
            this->can_data_format.cmd_id = M3508_CAN_SEND1;
            this->can_data_format.byte_start = 2 * data_location;
        } else {
            this->can_data_format.cmd_id = M3508_CAN_SEND2;
            this->can_data_format.byte_start = 2 * (data_location % 4);
        }

        break;
    case CanType::DJI_MOTOR_6020:
        data_location = std_id_ - GM6020_ID_BASE;
        if (data_location / 4 == 0) {
            this->can_data_format.cmd_id = GM6020_CAN_SEND1;
            this->can_data_format.byte_start = 2 * data_location;
        } else {
            this->can_data_format.cmd_id = GM6020_CAN_SEND2;
            this->can_data_format.byte_start = 2 * (data_location % 4);
        }
        break;
    default:
        break;
    }
}

Motor::Motor(CanType type, uint32_t std_id, float motor_ratio, float init_position)
    : MotorBase(std_id, motor_ratio, init_position)
{
    switch (type) {
    case CanType::DJI_MOTOR_6020: {
        this->motor_type = type;
        this->motor_torque_constant_ = static_cast<float>(MotorTorqueConstant::GM6020) / 1000.0f;
        this->motor_max_cmd = static_cast<int16_t>(MotorMaxOutput::GM6020);
        // 6020 电机原装无减速比
        this->effort_ratio_ = this->motor_ratio_;
        ecd_cur_to_motor_cur = 3000; // 反馈电流转换为电机实际电流的比例系数
    } break;
    case CanType::DJI_MOTOR_3508: {
        this->motor_type = type;
        this->motor_torque_constant_ = static_cast<float>(MotorTorqueConstant::M3508) / 1000.0f;
        this->motor_max_cmd = static_cast<int16_t>(MotorMaxOutput::M3508);
        if (std::abs(this->motor_ratio_ - 19.0f) > 1e-6f) {
            // 非原装减速比
            effort_ratio_ = this->motor_ratio_ / 19.0f;
        } else {
            effort_ratio_ = 1.0f;
        }
        ecd_cur_to_motor_cur = 20000; // 反馈电流转换为电机实际电流的比例系数
    } break;
    case CanType::DJI_MOTOR_2006: {
        this->motor_type = type;
        this->motor_torque_constant_ = static_cast<float>(MotorTorqueConstant::M2006) / 1000.0f;
        this->motor_max_cmd = static_cast<int16_t>(MotorMaxOutput::M2006);
        if (std::abs(this->motor_ratio_ - 36.0f) > 1e-6f) {
            // 非原装减速比
            effort_ratio_ = this->motor_ratio_ / 36.0f;
        } else {
            effort_ratio_ = 1.0f;
        }
        ecd_cur_to_motor_cur = 10000; // 反馈电流转换为电机实际电流的比例系数
    } break;
    default:
        assert_always(false && "DJI Motor Type Error!");
        break;
    }
    config_cmd_array();
}

void Motor::can_data_solve(const can_frame& frame)
{
    this->set_online();

    ecd_agl = ((frame.data[0] << 8) | frame.data[1]);
    ecd_rpm = ((frame.data[2] << 8) | frame.data[3]);
    ecd_cur = ((frame.data[4] << 8) | frame.data[5]);
    ecd_tmp = frame.data[6];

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

    if (ecd_tmp >= motor_max_temperature)
        over_temperature_ = true;
    else if (ecd_tmp <= motor_recovery_temperature)
        over_temperature_ = false;
}

void Motor::update_info()
{
    rpm_to_angular_velocity();

    delta_angle_ = (float)delta_ecd_agl / ENCODER_MAX_VALUE * 2.0f * std::numbers::pi_v<float>;

    motor_agl_origin_ = (float)ecd_agl / ENCODER_MAX_VALUE * 2.0f * std::numbers::pi_v<float> + (float)ecd_round * 2.0f * std::numbers::pi_v<float>;

    motor_angle_ = motor_agl_origin_ / motor_ratio_ - init_position_;

    float motor_cur_ = (float)ecd_cur / 16384.0f * ecd_cur_to_motor_cur; // mA

    motor_torque_ = motor_cur_ * motor_torque_constant_ * effort_ratio_ * 0.001f; // Nm

    temperature_ = static_cast<uint8_t>(ecd_tmp);
}

void Motor::write_can_cmd(float cmd)
{
    int cmd_int = 0;

    if (!over_temperature_) {
        // cmd 单位为Nm
        float cmd_cur = cmd * 1000.0f / motor_torque_constant_ / effort_ratio_; // mA
        cmd_cur = std::clamp(cmd_cur, -ecd_cur_to_motor_cur, ecd_cur_to_motor_cur);
        cmd_int = static_cast<int>(cmd_cur / ecd_cur_to_motor_cur * motor_max_cmd);
    }

    for (int i = 0; i < this->can_data_format.byte_length; i++)
        this->can_data_format.data[i] = cmd_int >> (8 * (this->can_data_format.byte_length - i - 1));
}
}
