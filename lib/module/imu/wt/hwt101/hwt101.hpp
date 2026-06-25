#pragma once

#include <cmath>
#include <cstdint>
#include <cstring>

#include "../../../online_state/online_state.hpp"
#include "topic_package/package.hpp"
#include "bsp/uart/uart.hpp"
#include "module/topic/topic.hpp"
#include "utility/ring_buffer.hpp"

namespace module::imu::wt {
class HWT606 : public module::online_state::OnlineState {
protected:
    constexpr static float DATA_SCALE = 1.0f / 32768.0f;
    bool init_ = false;
    float temp = 0;

    constexpr static float G = 9.8f;
    constexpr static uint8_t HEADER = 0x55;
    enum class DataType : uint8_t {
        ACCELERATION = 0x51,
        GYRO = 0x52,
        EULER = 0x53,
        QUATERNION = 0x59
    };

    inline void acceleration_solve(const uint8_t* origin_data);

    inline void gyro_solve(const uint8_t* origin_data);

    inline void euler_solve(const uint8_t* origin_data);

    inline void q_solve(const uint8_t* origin_data);

public:
    HWT606() = default;

    struct {
        float q[4];
        float accel[3];
        float gyro[3];
        float euler[3];
        float yaw_total_angle;
        int yaw_round;
        float yaw_angle_last;
    } status;

    bool parse_data(const uint8_t* data, uint8_t len);
};

class HWT606Sensor : public HWT606 {
public:
    HWT606Sensor() = default;

    void init(const char* name = "HWT606")
    {
        module::topic::MessageCenter::instance().register_topic(publisher_, name);
    }

    void set_uart(bsp::uart::UART* uart)
    {
        uart_ = uart;
    }

    void run()
    {
        if (uart_ == nullptr) {
            return;
        }

        while (uart_->rx_ring_buf.readable() >= 11) {
            uint8_t header = 0;
            uart_->rx_ring_buf.peek_front([&header](uint8_t data) {
                header = data;
            });
            if (header != HEADER) {
                uart_->rx_ring_buf.pop_front([](uint8_t&& data) { });
                continue;
            }

            uint8_t data[11] = {};
            size_t idx = 0;
            uart_->rx_ring_buf.peek_front_multi([&data, &idx](uint8_t byte) {
                data[idx++] = byte;
            },
                11);
            if (parse_data(data, 11)) {
                uart_->rx_ring_buf.pop_front_multi([](uint8_t&& data) { }, 11);
                std::memcpy(imu_info_.accel, status.accel, sizeof(status.accel));
                std::memcpy(imu_info_.gyro, status.gyro, sizeof(status.gyro));
                std::memcpy(imu_info_.euler, status.euler, sizeof(float) * 2);
                imu_info_.euler[2] = status.yaw_total_angle;
                publisher_.publish(imu_info_);
            } else {
                uart_->rx_ring_buf.pop_front([](uint8_t&& data) { });
            }
        }
    }

private:
    bsp::uart::UART* uart_ = nullptr;
    module::topic::Publisher<app::IMUInfo> publisher_;
    app::IMUInfo imu_info_;
};
}
