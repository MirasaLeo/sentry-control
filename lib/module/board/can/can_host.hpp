#pragma once

#include "../host.hpp"
#include "topic_package/package.hpp"
#include "module/can_manager/can_manager.hpp"
#include "zephyr/drivers/can.h"
#include <algorithm>
#include <variant>

namespace module::board {
struct SlaveToHost {
    bool imu_alive = false;

    float imu_acc[3];
    float imu_gyro[3];
    float imu_euler[3];
};

struct HostToSlave {
    bool referee_alive = false;
    bool big_yaw_alive = false;
    bool yaw_alive = false;

    float target_vel[3];

    app::ChassisMode mode = app::ChassisMode::FREE;
    app::AppState state = app::AppState::OFFLINE;

    uint8_t game_progress;
    uint16_t stage_remain_time;
    uint16_t current_hp;
    uint16_t chassis_power_limit;
    uint16_t buffer_energy;

    float big_yaw_angle;
    float yaw_angle;
};

enum class Type {
    HOST,
    SLAVE
};

class CAN : public Host {
public:
    CAN() = delete;
    CAN(Type type, uint16_t cmd_id)
        : type_(type)
    {
        if (type_ == Type::HOST) {
            tx_data_.emplace<HostToSlave>();
            rx_data_.emplace<SlaveToHost>();
            can_data_format_.byte_length = sizeof(HostToSlave);
            can_data_format_.data = reinterpret_cast<uint8_t*>(&std::get<HostToSlave>(tx_data_));

        } else {
            tx_data_.emplace<SlaveToHost>();
            rx_data_.emplace<HostToSlave>();
            can_data_format_.byte_length = sizeof(SlaveToHost);
            can_data_format_.data = reinterpret_cast<uint8_t*>(&std::get<SlaveToHost>(tx_data_));
        }
        can_data_format_.byte_start = 0;
        can_data_format_.cmd_id = cmd_id;
    }

    ~CAN() = default;

    void update_tx_data(std::variant<SlaveToHost, HostToSlave> tx_data)
    {
        if (std::get_if<HostToSlave>(&tx_data)) {
            assert_always(type_ == Type::HOST);
            this->tx_data_ = tx_data;
            can_data_format_.data = reinterpret_cast<uint8_t*>(&std::get<HostToSlave>(this->tx_data_));
        } else {
            assert_always(type_ == Type::SLAVE);
            this->tx_data_ = tx_data;
            can_data_format_.data = reinterpret_cast<uint8_t*>(&std::get<SlaveToHost>(this->tx_data_));
        }
    }

    void can_data_solve(const can_frame& frame)
    {
        if (type_ == Type::HOST) {
            auto& host_data = rx_data_.emplace<SlaveToHost>();
            std::copy_n(frame.data, sizeof(SlaveToHost), reinterpret_cast<uint8_t*>(&host_data));
        } else {
            auto& slave_data = rx_data_.emplace<HostToSlave>();
            std::copy_n(frame.data, sizeof(HostToSlave), reinterpret_cast<uint8_t*>(&slave_data));
        }
    }

    auto& rx_data() const { return rx_data_; }
    auto& tx_data() const { return tx_data_; }
    auto& can_format() const { return can_data_format_; }

private:
    Type type_;
    module::can_manager::CANDataFormat can_data_format_;
    std::variant<SlaveToHost, HostToSlave> tx_data_;
    std::variant<SlaveToHost, HostToSlave> rx_data_;
};
}
