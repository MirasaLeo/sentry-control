#pragma once

#include "bsp/usb/cdc.hpp"
#include "module/board/can/can_host.hpp"
#include "module/referee/referee_struct.hpp"
#include "module/topic/topic.hpp"
#include "topic_package/package.hpp"
#include "utility/ring_buffer.hpp"

#include <atomic>
#include <cstdint>
#include <cstring>

namespace app::host {
class Host {
public:
    Host() = delete;
    Host(bsp::usb::Cdc::Lazy& vision_cdc, bsp::usb::Cdc::Lazy& referee_cdc);
    ~Host();

    void sub_update();
    void run();

private:
    void parse_vision_data();

    void parse_referee_data();

    void process_board_data();

private:
    module::topic::Subscriber<app::HostBigBuffStateData, 1> host_big_buff_state_subscriber;
    module::topic::Subscriber<app::HostGimbalStateData, 1> host_gimbal_state_subscriber;
    module::topic::Subscriber<app::HostRefereeOriginData, 32> host_referee_origin_subscriber;

    struct {
        module::topic::Subscriber<app::ChassisRef, 1> chassis_ref_subscriber;
        module::topic::Subscriber<robot_status_t, 1> robot_status_subscriber;
        module::topic::Subscriber<power_heat_data_t, 1> power_heat_data_subscriber;
        module::topic::Subscriber<game_state_t, 1> game_state_subscriber;
        module::topic::Subscriber<app::HostChassisCmdData, 1> host_chassis_cmd_subscriber;
        module::topic::Subscriber<uint64_t, 1> host_nav_mode_subscriber;
        module::topic::Subscriber<app::MotorInfo, 1> big_yaw_motor_info_subscriber;
        module::topic::Subscriber<app::MotorInfo, 1> yaw_motor_info_subscriber;

        app::ChassisRef chassis_ref;
        robot_status_t robot_status;
        power_heat_data_t power_heat_data;
        game_state_t game_state;
        app::HostChassisCmdData host_chassis_cmd_data;
        uint64_t host_nav_mode;
        app::MotorInfo big_yaw_motor_info;
        app::MotorInfo yaw_motor_info;

        bool host_alive = false;
        bool referee_alive = false;
        bool remote_alive = false;
        bool big_yaw_alive = false;
        bool yaw_alive = false;
        float host_timestamp = 0.f;
        float referee_timestamp = 0.f;
        float remote_timestamp = 0.f;
        float big_yaw_timestamp = 0.f;
        float yaw_timestamp = 0.f;

        module::board::HostToSlave tx_data = {};
    } board_host_data_;

    constexpr static uint8_t SEND_HEADER = 0xAA;
    constexpr static uint8_t RECV_HEADER = 0x55;

    struct VisionInfo {
        uint8_t header = SEND_HEADER;
        app::HostBigBuffStateData host_big_buff_state_data_;
        app::HostGimbalStateData host_gimbal_state_data_;
        uint16_t crc16;
    } vision_info;

    struct RefereeInfo {
        app::HostRefereeOriginData host_referee_origin_data_;
    } referee_info;

    struct NavCmd {
        uint8_t header = RECV_HEADER;
        app::HostChassisCmdData host_chassis_cmd_data_;
        uint64_t nav_mode_; // 0位为是否抬pitch 1位为是否开符 2-3位为哨兵姿态模式
        uint16_t crc16;
    } nav_cmd_;

    struct VisionCmd {
        uint8_t header = RECV_HEADER;
        app::HostBigBuffCmdData host_big_buff_cmd_data_;
        app::HostGimbalCmdData host_gimbal_cmd_data_;
        uint16_t crc16;
    } vision_cmd_;

    bsp::usb::Cdc& vision_cdc_;
    bsp::usb::Cdc& referee_cdc_;

    std::atomic<std::size_t> referee_update_count_ { 0 };
    std::atomic<std::size_t> referee_send_count_ { 0 };

    utility::RingBuffer<uint8_t, 512> vision_raw_buffer_;
    utility::RingBuffer<uint8_t, 128> nav_raw_buffer_;

    module::topic::Publisher<app::HostBigBuffCmdData> host_buff_cmd_publisher;
    module::topic::Publisher<app::HostGimbalCmdData> host_vision_cmd_publisher;
    module::topic::Publisher<app::HostChassisCmdData> host_chassis_cmd_publisher;
    module::topic::Publisher<uint64_t> host_nav_mode_publisher;
    app::HostBigBuffCmdData host_big_buff_cmd_data_;
    app::HostGimbalCmdData host_gimbal_cmd_data_;
    app::HostChassisCmdData host_chassis_cmd_data_;
    uint64_t nav_mode_;

    static constexpr float host_detect_time = 2.0f;
    static constexpr float referee_detect_time = 2.0f;
    static constexpr float device_detect_time = 0.5f;

    bool only_can_count = false;
};
}
