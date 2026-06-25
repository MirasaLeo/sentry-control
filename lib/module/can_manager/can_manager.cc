#include "module/can_manager/can_manager.hpp"
#include "bsp/can/can.hpp"
#include "can_generated.hpp"
#include "utility/user_assert.hpp"
#include "zephyr/drivers/can.h"
#include <algorithm>
#include <atomic>
#include <variant>
#include <zephyr/kernel.h>

namespace module::can_manager {

CanManager CanManager::manager;
K_MUTEX_DEFINE(can_manager_init_mutex);
K_MUTEX_DEFINE(can1_packets_mutex);
K_MUTEX_DEFINE(can2_packets_mutex);
#if DT_NODE_HAS_STATUS(DT_ALIAS(user_can3), okay)
K_MUTEX_DEFINE(can3_packets_mutex);
#endif

CanManager::CanManager()
{
    can1_send_packets_.resize(g_can1_transmit_ids.size());
    for (size_t i = 0; i < g_can1_transmit_ids.size(); ++i) {
        can1_send_packets_[i].send_id = g_can1_transmit_ids[i];
    }

    can2_send_packets_.resize(g_can2_transmit_ids.size());
    for (size_t i = 0; i < g_can2_transmit_ids.size(); ++i) {
        can2_send_packets_[i].send_id = g_can2_transmit_ids[i];
    }

#if DT_NODE_HAS_STATUS(DT_ALIAS(user_can3), okay)
    can3_send_packets_.resize(g_can3_transmit_ids.size());
    for (size_t i = 0; i < g_can3_transmit_ids.size(); ++i) {
        can3_send_packets_[i].send_id = g_can3_transmit_ids[i];
    }
#endif
}

CanManager* CanManager::handle()
{
    if (manager.is_init_.load()) {
        return &manager;
    } else {
        return nullptr;
    }
}

CanManager* CanManager::handle(bsp::can::CAN* can1_, bsp::can::CAN* can2_
#if DT_NODE_HAS_STATUS(DT_ALIAS(user_can3), okay)
    ,
    bsp::can::CAN* can3_
#endif
)
{
    if (manager.is_init_.load()) {
        return &manager;
    }

    k_mutex_lock(&can_manager_init_mutex, K_FOREVER);

    if (manager.is_init_.load()) {
        k_mutex_unlock(&can_manager_init_mutex);
        return &manager;
    }

    manager.can1_ = can1_;
    if (manager.can1_->get_mode() == bsp::can::CanMode::FD) {
        for (auto& package : manager.can1_send_packets_) {
            package.datas = std::array<uint8_t, 64> { };
        }
    } else {
        for (auto& package : manager.can1_send_packets_) {
            package.datas = std::array<uint8_t, 8> { };
        }
    }

    manager.can2_ = can2_;
    if (manager.can2_->get_mode() == bsp::can::CanMode::FD) {
        for (auto& package : manager.can2_send_packets_) {
            package.datas = std::array<uint8_t, 64> { };
        }
    } else {
        for (auto& package : manager.can2_send_packets_) {
            package.datas = std::array<uint8_t, 8> { };
        }
    }

#if DT_NODE_HAS_STATUS(DT_ALIAS(user_can3), okay)
    manager.can3_ = can3_;
    if (manager.can3_->get_mode() == bsp::can::CanMode::FD) {
        for (auto& package : manager.can3_send_packets_) {
            package.datas = std::array<uint8_t, 64> { };
        }
    } else {
        for (auto& package : manager.can3_send_packets_) {
            package.datas = std::array<uint8_t, 8> { };
        }
    }
#endif

    manager.can1_->set_rx_callback([](const can_frame& frame) {
        auto rx_tap = manager.rx_tap_.load(std::memory_order_acquire);
        if (rx_tap) {
            rx_tap(Type::CANBus1, frame);
        } else [[likely]] {
            auto callback = can1_table.find(frame.id);
            if (callback)
                callback(frame);
        }
    });

    manager.can2_->set_rx_callback([](const can_frame& frame) {
        auto rx_tap = manager.rx_tap_.load(std::memory_order_acquire);
        if (rx_tap) {
            rx_tap(Type::CANBus2, frame);
        } else [[likely]] {
            auto callback = can2_table.find(frame.id);
            if (callback)
                callback(frame);
        }
    });

#if DT_NODE_HAS_STATUS(DT_ALIAS(user_can3), okay)
    manager.can3_->set_rx_callback([](const can_frame& frame) {
        auto rx_tap = manager.rx_tap_.load(std::memory_order_acquire);
        if (rx_tap) {
            rx_tap(Type::CANBus3, frame);
        } else [[likely]] {
            auto callback = can3_table.find(frame.id);
            if (callback)
                callback(frame);
        }
    });
#endif

    manager.is_init_.store(true);
    k_mutex_unlock(&can_manager_init_mutex);
    return &manager;
}

void CanManager::internal_update_packet(std::vector<SendPacket>& packets, const CANDataFormat& can_format)
{
    auto it = std::find_if(packets.begin(), packets.end(),
        [&can_format](const SendPacket& p) { return p.send_id == can_format.cmd_id; });

    if (it == packets.end()) {
        assert_always(false && "CAN Data Format Cmd ID Not Found in Transmit List!");
        return;
    }

    if (can_format.data == nullptr) {
        assert_always(false && "CAN Data Format Data Pointer is Null!");
        return;
    }

    it->update_flag = true;

    if (auto data_array = std::get_if<std::array<uint8_t, 8>>(&it->datas)) {
        std::copy_n(can_format.data,
            can_format.byte_length,
            data_array->data() + can_format.byte_start);
    } else if (auto data_array = std::get_if<std::array<uint8_t, 64>>(&it->datas)) {
        std::copy_n(can_format.data,
            can_format.byte_length,
            data_array->data() + can_format.byte_start);
    } else {
        assert_always(false && "CAN Send Packet Data Type Error!");
    }
}

CanManager& CanManager::update_packet_data(Type type, const CANDataFormat& can_format)
{
    switch (type) {
    case Type::CANBus1:
        k_mutex_lock(&can1_packets_mutex, K_FOREVER);
        internal_update_packet(can1_send_packets_, can_format);
        k_mutex_unlock(&can1_packets_mutex);
        break;
    case Type::CANBus2:
        k_mutex_lock(&can2_packets_mutex, K_FOREVER);
        internal_update_packet(can2_send_packets_, can_format);
        k_mutex_unlock(&can2_packets_mutex);
        break;
#if DT_NODE_HAS_STATUS(DT_ALIAS(user_can3), okay)
    case Type::CANBus3:
        k_mutex_lock(&can3_packets_mutex, K_FOREVER);
        internal_update_packet(can3_send_packets_, can_format);
        k_mutex_unlock(&can3_packets_mutex);
        break;
#endif
    default:
        assert_always(false && "CanManager Bind Type Error!");
    }
    return *this;
}

void CanManager::internal_process_send_packets(std::vector<SendPacket>& packets, bsp::can::CAN* can)
{

    for (auto& packet : packets) {
        if (!packet.update_flag) {
            continue;
        } else {
            packet.update_flag = false;
        }

        can_frame frame;
        frame.id = packet.send_id;

        if (can->get_mode() == bsp::can::CanMode::FD) {
            frame.dlc = can_bytes_to_dlc(64);
            frame.flags = CAN_FRAME_FDF | CAN_FRAME_BRS;
            auto data_array = std::get_if<std::array<uint8_t, 64>>(&packet.datas);

            assert_always(data_array != nullptr && "CAN Send Packet Data Type Error!");

            std::copy_n(data_array->data(), 64, frame.data);
            can->send_async(&frame);
        } else {
            frame.dlc = can_bytes_to_dlc(8);
            frame.flags = 0;

            auto data_array = std::get_if<std::array<uint8_t, 8>>(&packet.datas);

            assert_always(data_array != nullptr && "CAN Send Packet Data Type Error!");

            std::copy_n(data_array->data(), 8, frame.data);
            can->send_async(&frame);
        }
    }
}

void CanManager::process_send_packets()
{
    k_mutex_lock(&can1_packets_mutex, K_FOREVER);
    internal_process_send_packets(can1_send_packets_, can1_);
    k_mutex_unlock(&can1_packets_mutex);

    k_mutex_lock(&can2_packets_mutex, K_FOREVER);
    internal_process_send_packets(can2_send_packets_, can2_);
    k_mutex_unlock(&can2_packets_mutex);
#if DT_NODE_HAS_STATUS(DT_ALIAS(user_can3), okay)
    k_mutex_lock(&can3_packets_mutex, K_FOREVER);
    internal_process_send_packets(can3_send_packets_, can3_);
    k_mutex_unlock(&can3_packets_mutex);
#endif
}

void CanManager::reset_packet_data(Type type, uint32_t cmd_id)
{
    std::vector<SendPacket>* packets = nullptr;
    struct k_mutex* packets_mutex = nullptr;
    switch (type) {
    case Type::CANBus1:
        packets = &can1_send_packets_;
        packets_mutex = &can1_packets_mutex;
        break;
    case Type::CANBus2:
        packets = &can2_send_packets_;
        packets_mutex = &can2_packets_mutex;
        break;
#if DT_NODE_HAS_STATUS(DT_ALIAS(user_can3), okay)
    case Type::CANBus3:
        packets = &can3_send_packets_;
        packets_mutex = &can3_packets_mutex;
        break;
#endif
    default:
        assert_always(false && "CanManager Bind Type Error!");
    }

    if (!packets || !packets_mutex) {
        return;
    }

    k_mutex_lock(packets_mutex, K_FOREVER);

    if (packets) {
        auto it = std::find_if(packets->begin(), packets->end(),
            [cmd_id](const SendPacket& p) { return p.send_id == cmd_id; });

        if (it != packets->end()) {
            if (auto data_array = std::get_if<std::array<uint8_t, 8>>(&it->datas)) {
                std::fill_n(data_array->data(), 8, 0);
            } else if (auto data_array = std::get_if<std::array<uint8_t, 64>>(&it->datas)) {
                std::fill_n(data_array->data(), 64, 0);
            } else {
                assert_always(false && "CAN Send Packet Data Type Error!");
            }
            it->update_flag = false;
        }
    }

    k_mutex_unlock(packets_mutex);
    return;
}

void CanManager::reset_all_packets()
{
    k_mutex_lock(&can1_packets_mutex, K_FOREVER);
    for (auto& packet : can1_send_packets_) {
        if (can1_->get_mode() == bsp::can::CanMode::FD) {
            std::fill_n(std::get<std::array<uint8_t, 64>>(packet.datas).data(), 64, 0);
        } else {
            std::fill_n(std::get<std::array<uint8_t, 8>>(packet.datas).data(), 8, 0);
        }
        packet.update_flag = false;
    }
    k_mutex_unlock(&can1_packets_mutex);

    k_mutex_lock(&can2_packets_mutex, K_FOREVER);
    for (auto& packet : can2_send_packets_) {
        if (can2_->get_mode() == bsp::can::CanMode::FD) {
            std::fill_n(std::get<std::array<uint8_t, 64>>(packet.datas).data(), 64, 0);
        } else {
            std::fill_n(std::get<std::array<uint8_t, 8>>(packet.datas).data(), 8, 0);
        }
        packet.update_flag = false;
    }
    k_mutex_unlock(&can2_packets_mutex);

#if DT_NODE_HAS_STATUS(DT_ALIAS(user_can3), okay)
    k_mutex_lock(&can3_packets_mutex, K_FOREVER);
    for (auto& packet : can3_send_packets_) {
        if (can3_->get_mode() == bsp::can::CanMode::FD) {
            std::fill_n(std::get<std::array<uint8_t, 64>>(packet.datas).data(), 64, 0);
        } else {
            std::fill_n(std::get<std::array<uint8_t, 8>>(packet.datas).data(), 8, 0);
        }
        packet.update_flag = false;
    }
    k_mutex_unlock(&can3_packets_mutex);
#endif
}

void CanManager::set_rx_tap(RxTap rx_tap)
{
    rx_tap_.store(rx_tap, std::memory_order_release);
}

}
