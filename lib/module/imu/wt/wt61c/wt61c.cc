#include "./wt61c.hpp"

#include "verify/checksum/checksum.hpp"
#include <numbers>

namespace module::imu::wt {
inline void WT61C::acceleration_solve(uint8_t* data)
{
    this->set_online();

    constexpr float scale = 1.0f / 32768.0f * 16.0f * G;
    constexpr float temp_scale = 1.0f / 32768.0f * 96.38f;
    status.accel[0] = static_cast<int16_t>(data[3] << 8 | data[2]) * scale;
    status.accel[1] = static_cast<int16_t>(data[5] << 8 | data[4]) * scale;
    status.accel[2] = static_cast<int16_t>(data[7] << 8 | data[6]) * scale;
    status.temp = static_cast<int16_t>(data[9] << 8 | data[8]) * temp_scale + 36.53f;
}

inline void WT61C::gyro_solve(uint8_t* data)
{
    constexpr float scale = 1.0f / 32768.0f * 2000.0f / 180.0f * std::numbers::pi_v<float>;
    status.gyro[0] = static_cast<int16_t>(data[3] << 8 | data[2]) * scale;
    status.gyro[1] = static_cast<int16_t>(data[5] << 8 | data[4]) * scale;
    status.gyro[2] = static_cast<int16_t>(data[7] << 8 | data[6]) * scale;
}

inline void WT61C::angle_solve(uint8_t* data)
{
    constexpr float scale = 1.0f / 32768.0f * std::numbers::pi_v<float>;
    status.euler[0] = static_cast<int16_t>(data[3] << 8 | data[2]) * scale;
    status.euler[1] = static_cast<int16_t>(data[5] << 8 | data[4]) * scale;
    status.euler[2] = static_cast<int16_t>(data[7] << 8 | data[6]) * scale;

    if (!init_) {
        status.yaw_angle_last = status.euler[2];
        status.yaw_round = 0;
        init_ = true;
    }

    if (status.euler[2] - status.yaw_angle_last > std::numbers::pi_v<float>) {
        status.yaw_round--;
    } else if (status.euler[2] - status.yaw_angle_last < -std::numbers::pi_v<float>) {
        status.yaw_round++;
    }
    status.yaw_total_angle = status.yaw_round * 2.0f * std::numbers::pi_v<float> + status.euler[2];
    status.yaw_angle_last = status.euler[2];
}

bool WT61C::parse_data(const uint8_t* data, uint8_t len)
{
    if (len != 11) {
        return false;
    }

    std::memcpy(origin_data_, data, 11);
    if (origin_data_[0] == HEADER && algorithm::verify::Checksum::VerifySumCheckSum(origin_data_, 11)) {
        DataType type = static_cast<DataType>(origin_data_[1]);
        switch (type) {
        case DataType::ACC:
            acceleration_solve(origin_data_);
            break;
        case DataType::GYRO:
            gyro_solve(origin_data_);
            break;
        case DataType::EULER:
            angle_solve(origin_data_);
            break;
        default:
            break;
        }
        return true;
    }
    return false;
}
}
