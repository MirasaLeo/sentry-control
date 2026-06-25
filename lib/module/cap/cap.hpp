#pragma once

#include "../can_manager/can_manager.hpp"
#include "../online_state/online_state.hpp"
#include "zephyr/drivers/can.h"
#include <cstring>
#include <functional>

namespace module::cap {
struct ToCapData {
    uint8_t enableDCDC : 1;
    uint8_t systemRestart : 1;
    uint8_t resv0 : 3;
    uint8_t clearError : 1;
    uint8_t enableActiveChargingLimit : 1;
    uint8_t useNewFeedbackMessage : 1;

    uint16_t refereePowerLimit;
    uint16_t refereeEnergyBuffer;
    uint8_t activeChargingLimitRatio;
    int16_t resv2;
} __attribute__((packed));

struct FromCapOledData { // 0x051 (useNewFeedbackMessage = 0)
    uint8_t statusCode;
    float chassisPower;
    uint16_t chassisPowerLimit;
    uint8_t capEnergy; //
} __attribute__((packed));

struct CapNewRealData {
    float chassisPower;
    float refereePower;
    float chassisPowerLimit;
    float capEnergy;
};

struct FromCapNewData { // 0x052 (useNewFeedbackMessage = 1)
    uint8_t statusCode;
    uint16_t chassisPower;
    uint16_t refereePower;
    uint16_t chassisPowerLimit;
    uint8_t capEnergy;
} __attribute__((packed));

class Cap : public module::online_state::OnlineState {
public:
    Cap();

    void update_chassis_power(float chassis_power);
    void ctrl_charging(uint8_t referee_chassis_energy);

    void turn_off_charging();

    void turn_on_charging();
    void new_can_solve(can_frame frame);

    void old_can_solve(can_frame frame);

public:
    module::can_manager::CANDataFormat format_;
    ToCapData to_cap_data_;

    std::function<void(can_frame)> can_solve_callback_;

    FromCapNewData new_feedback;
    FromCapOledData old_feedback;
    CapNewRealData real_feedback;

private:
    uint8_t data[8];

    constexpr static float scale = 1.0f / 64.0f;
    constexpr static float sub_scale = 16384.0f / 64.0f;
};
}