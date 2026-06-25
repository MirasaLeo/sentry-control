#include "./cap.hpp"

namespace module::cap {
Cap::Cap()
{
    to_cap_data_.enableDCDC = 1;
    to_cap_data_.clearError = 0;
    to_cap_data_.systemRestart = 0;
    to_cap_data_.enableActiveChargingLimit = 1;
    to_cap_data_.useNewFeedbackMessage = 1;
    to_cap_data_.refereePowerLimit = 80;
    to_cap_data_.refereeEnergyBuffer = 60;
    to_cap_data_.activeChargingLimitRatio = 245;
    format_.byte_length = 8;
    format_.cmd_id = 0x61;

    format_.byte_start = 0;

    std::memcpy(data, &to_cap_data_, sizeof(ToCapData));

    format_.data = this->data;

    if (to_cap_data_.useNewFeedbackMessage) {
        can_solve_callback_ = [this](can_frame frame) { this->new_can_solve(frame); };
    } else {
        can_solve_callback_ = [this](can_frame frame) { this->old_can_solve(frame); };
    }
}

void Cap::update_chassis_power(float chassis_power)
{
    if (to_cap_data_.refereePowerLimit == static_cast<uint16_t>(chassis_power)) {
        return;
    }

    to_cap_data_.refereePowerLimit = static_cast<uint16_t>(chassis_power);
    std::memcpy(data, &to_cap_data_, sizeof(ToCapData));
}

void Cap::ctrl_charging(uint8_t referee_chassis_energy)
{
    if ((referee_chassis_energy & 0x7F) == 0) {
        // 如果referee_chassis_energy的最低7位为0，说明底盘能量已耗尽，关闭充电
        turn_off_charging();
    } else {
        turn_on_charging();
    }
}

void Cap::turn_off_charging()
{
    if (to_cap_data_.enableActiveChargingLimit == 0) {
        return;
    }

    to_cap_data_.enableActiveChargingLimit = 0;
    std::memcpy(data, &to_cap_data_, sizeof(ToCapData));
}

void Cap::turn_on_charging()
{
    if (to_cap_data_.enableActiveChargingLimit == 1) {
        return;
    }

    to_cap_data_.enableActiveChargingLimit = 1;
    std::memcpy(data, &to_cap_data_, sizeof(ToCapData));
}

void Cap::new_can_solve(can_frame frame)
{
    this->set_online();

    std::memcpy(&new_feedback, frame.data, sizeof(FromCapNewData));
    real_feedback.capEnergy = new_feedback.capEnergy;
    real_feedback.chassisPower = (static_cast<float>(new_feedback.chassisPower)) * scale - sub_scale;
    real_feedback.refereePower = (static_cast<float>(new_feedback.refereePower)) * scale - sub_scale;
    real_feedback.chassisPowerLimit = static_cast<float>(new_feedback.chassisPowerLimit);
}

void Cap::old_can_solve(can_frame frame)
{
    this->set_online();
    std::memcpy(&old_feedback, frame.data, sizeof(FromCapOledData));
}

}