#pragma once

#include "bsp/can/can.hpp"
#include "utility/immovable.hpp"
#include <array>
#include <atomic>
#include <variant>
#include <vector>

namespace module::can_manager {
struct CANDataFormat {
    uint16_t cmd_id;
    uint8_t byte_start = 0;
    uint8_t byte_length = 0;
    uint8_t* data = nullptr;
};

struct CanReceiveHandler {
    uint32_t id;
    void (*handler)(const can_frame&);
};

enum class Type {
    CANBus1,
    CANBus2,
#if DT_NODE_HAS_STATUS(DT_ALIAS(user_can3), okay)
    CANBus3,
#endif
};

class CanManager : utility::Immovable {
public:
    using RxTap = void (*)(Type, const can_frame&);

    struct SendPacket {
        uint32_t send_id;
        bool update_flag = false;
        std::variant<std::array<uint8_t, 8>, std::array<uint8_t, 64>> datas;
    };

    static CanManager* handle();
    static CanManager* handle(bsp::can::CAN* can1_, bsp::can::CAN* can2_
#if DT_NODE_HAS_STATUS(DT_ALIAS(user_can3), okay)
        ,
        bsp::can::CAN* can3_
#endif
    );

    CanManager& update_packet_data(Type type, const CANDataFormat& can_format);

    void process_send_packets();

    void reset_packet_data(Type type, uint32_t cmd_id);
    void reset_all_packets();
    void set_rx_tap(RxTap rx_tap);

private:
    void internal_update_packet(std::vector<SendPacket>& packets, const CANDataFormat& can_format);
    void internal_process_send_packets(std::vector<SendPacket>& packets, bsp::can::CAN* can);

    CanManager();

    ~CanManager() = default;

    static CanManager manager;
    std::atomic<bool> is_init_ { false };
    std::atomic<RxTap> rx_tap_ { nullptr };

    bsp::can::CAN* can1_ = nullptr;
    bsp::can::CAN* can2_ = nullptr;
    std::vector<SendPacket> can1_send_packets_;
    std::vector<SendPacket> can2_send_packets_;

#if DT_NODE_HAS_STATUS(DT_ALIAS(user_can3), okay)
    bsp::can::CAN* can3_ = nullptr;
    std::vector<SendPacket> can3_send_packets_;
#endif
};
}
