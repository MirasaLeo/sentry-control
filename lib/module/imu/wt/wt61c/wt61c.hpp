#pragma once

#include <cmath>
#include <cstdint>
#include <cstring>

#include "../../../online_state/online_state.hpp"
#include "topic_package/package.hpp"
#include "bsp/uart/uart.hpp"
#include "module/topic/topic.hpp"

namespace module::imu::wt {
class WT61C : public module::online_state::OnlineState {
protected:
    uint8_t origin_data_[11] = {};
    bool init_ = false;

    constexpr static float G = 9.8f;
    constexpr static uint8_t HEADER = 0x55;

    enum class DataType {
        ACC = 0x51,
        GYRO = 0x52,
        EULER = 0x53
    };

    inline void acceleration_solve(uint8_t* data);
    inline void gyro_solve(uint8_t* data);

    inline void angle_solve(uint8_t* data);

public:
    WT61C() = default;

    struct {
        float q[4];
        float accel[3];
        float gyro[3];
        float euler[3];
        float yaw_total_angle;
        int yaw_round;
        float yaw_angle_last;
        float temp = 0;
    } status;

    bool parse_data(const uint8_t* data, uint8_t len);
};

class WT61CSensor : public WT61C {
public:
    WT61CSensor(bsp::uart::UART::Lazy& uart, const char* name = "WT61C")
        : uart_(uart.init())
    {
        module::topic::MessageCenter::instance().register_topic(publisher_, name);
    }

    void run()
    {
        while (uart_.rx_ring_buf.readable() >= 11) {
            uint8_t header = 0;
            uart_.rx_ring_buf.peek_front([&header](uint8_t data) {
                header = data;
            });
            if (header != HEADER) {
                uart_.rx_ring_buf.pop_front([](uint8_t&& data) { });
                continue;
            }

            uint8_t data[11] = {};
            size_t idx = 0;
            uart_.rx_ring_buf.peek_front_multi([&data, &idx](uint8_t byte) {
                data[idx++] = byte;
            });
            if (parse_data(data, 11)) {
                uart_.rx_ring_buf.pop_front_multi([](uint8_t&& data) { }, 11);
                std::memcpy(imu_info_.accel, status.accel, sizeof(status.accel));
                std::memcpy(imu_info_.gyro, status.gyro, sizeof(status.gyro));
                std::memcpy(imu_info_.euler, status.euler, sizeof(float) * 2);
                imu_info_.euler[2] = status.yaw_total_angle;
                publisher_.publish(imu_info_);
            } else {
                uart_.rx_ring_buf.pop_front([](uint8_t&& data) { });
            }
        }
    }

private:
    bsp::uart::UART& uart_;
    module::topic::Publisher<app::IMUInfo> publisher_;
    app::IMUInfo imu_info_;
};
}
