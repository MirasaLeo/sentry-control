#include <algorithm>
#include <numbers>

#include "./hwt101.hpp"
#include "verify/checksum/checksum.hpp"

namespace module::imu::wt {

inline void HWT606::acceleration_solve(const uint8_t* origin_data)
{
    this->set_online();

    constexpr float scale = DATA_SCALE * 16.0f * G;
    status.accel[0] = static_cast<int16_t>(origin_data[3] << 8 | origin_data[2]) * scale;
    status.accel[1] = static_cast<int16_t>(origin_data[5] << 8 | origin_data[4]) * scale;
    status.accel[2] = static_cast<int16_t>(origin_data[7] << 8 | origin_data[6]) * scale;
    this->temp = static_cast<int16_t>(origin_data[9] << 8 | origin_data[8]) / 100.0f;
}

inline void HWT606::gyro_solve(const uint8_t* origin_data)
{
    this->set_online();

    constexpr float scale = DATA_SCALE * 2000.0f / 180.0f * std::numbers::pi_v<float>;
    status.gyro[0] = static_cast<int16_t>(origin_data[3] << 8 | origin_data[2]) * scale;
    status.gyro[1] = static_cast<int16_t>(origin_data[5] << 8 | origin_data[4]) * scale;
    status.gyro[2] = static_cast<int16_t>(origin_data[7] << 8 | origin_data[6]) * scale;
}

inline void HWT606::euler_solve(const uint8_t* origin_data)
{
    this->set_online();
    constexpr float scale = DATA_SCALE * 2.f * std::numbers::pi_v<float>;
    status.euler[0] = static_cast<int16_t>(origin_data[3] << 8 | origin_data[2]) * scale;
    status.euler[1] = static_cast<int16_t>(origin_data[5] << 8 | origin_data[4]) * scale;
    status.euler[2] = static_cast<int16_t>(origin_data[7] << 8 | origin_data[6]) * scale;

    if (!init_) {
        status.yaw_angle_last = status.euler[2];
        status.yaw_round = 0;
        init_ = true;
        return;
    }

    if (status.euler[2] - status.yaw_angle_last > std::numbers::pi_v<float>) {
        status.yaw_round--;
    } else if (status.euler[2] - status.yaw_angle_last < -std::numbers::pi_v<float>) {
        status.yaw_round++;
    }
    status.yaw_total_angle = status.yaw_round * 2.0f * std::numbers::pi_v<float> + status.euler[2];
    status.yaw_angle_last = status.euler[2];
}

inline void HWT606::q_solve(const uint8_t* origin_data)
{
    this->set_online();

    constexpr float scale = DATA_SCALE;
    status.q[0] = static_cast<int16_t>(origin_data[3] << 8 | origin_data[2]) * scale;
    status.q[1] = static_cast<int16_t>(origin_data[5] << 8 | origin_data[4]) * scale;
    status.q[2] = static_cast<int16_t>(origin_data[7] << 8 | origin_data[6]) * scale;
    status.q[3] = static_cast<int16_t>(origin_data[9] << 8 | origin_data[8]) * scale;

    status.euler[0] = std::atan2(2.0f * (status.q[0] * status.q[1] + status.q[2] * status.q[3]), 1.0f - 2.0f * (status.q[1] * status.q[1] + status.q[2] * status.q[2]));

    float temp = 2.0f * (status.q[0] * status.q[2] - status.q[3] * status.q[1]);

    status.euler[1] = std::asin(std::clamp(temp, -1.0f, 1.0f));
    status.euler[2] = std::atan2(2.0f * (status.q[0] * status.q[3] + status.q[1] * status.q[2]), 1.0f - 2.0f * (status.q[2] * status.q[2] + status.q[3] * status.q[3]));

    if (!init_) {
        status.yaw_angle_last = status.euler[2];
        status.yaw_round = 0;
        init_ = true;
        return;
    }

    if (status.euler[2] - status.yaw_angle_last > std::numbers::pi_v<float>) {
        status.yaw_round--;
    } else if (status.euler[2] - status.yaw_angle_last < -std::numbers::pi_v<float>) {
        status.yaw_round++;
    }
    status.yaw_total_angle = status.yaw_round * 2.0f * std::numbers::pi_v<float> + status.euler[2];
    status.yaw_angle_last = status.euler[2];
}

bool HWT606::parse_data(const uint8_t* data, uint8_t len)
{
    if (len != 11) {
        return false;
    }

    if (data[0] == HEADER && algorithm::verify::Checksum::VerifySumCheckSum(data, 11)) {
        DataType type = static_cast<DataType>(data[1]);
        switch (type) {
        case DataType::ACCELERATION:
            acceleration_solve(data);
            break;
        case DataType::GYRO:
            gyro_solve(data);
            break;
        case DataType::QUATERNION:
            q_solve(data);
            break;
        case DataType::EULER:
            euler_solve(data);
            break;
        default:
            break;
        }
        return true;
    }
    return false;
}
}