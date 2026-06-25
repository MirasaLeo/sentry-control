#include "./host.hpp"
#include "can_generated.hpp"
#include "module/board/can/can_host.hpp"
#include "time/time.hpp"
#include "topic_package/package.hpp"
#include "verify/crc/crc.hpp"
#include <cstring>

namespace app::host {

Host::Host(bsp::usb::Cdc::Lazy& vision_cdc, bsp::usb::Cdc::Lazy& referee_cdc)
    : vision_cdc_(vision_cdc.init())
    , referee_cdc_(referee_cdc.init())
{
    auto& message_center = module::topic::MessageCenter::instance();

    vision_cdc->set_rx_callback([](const uint8_t* data, size_t len, void* user_data) {
        auto host = static_cast<Host*>(user_data);
        host->vision_raw_buffer_.emplace_back_array(const_cast<uint8_t*>(data), len);
        host->parse_vision_data();
    },
        this);

    referee_cdc->set_rx_callback([](const uint8_t* data, size_t len, void* user_data) {
        auto host = static_cast<Host*>(user_data);
        host->nav_raw_buffer_.emplace_back_array(const_cast<uint8_t*>(data), len);
        host->parse_referee_data();
    },
        this);

    message_center.register_topic(host_vision_cmd_publisher, "/vision_cmd");
    message_center.register_topic(host_buff_cmd_publisher, "/buff_cmd");
    message_center.register_topic(host_chassis_cmd_publisher, "/vision_chassis_cmd");
    message_center.register_topic(host_nav_mode_publisher, "/vision_nav_mode");

    message_center.subscribe(host_gimbal_state_subscriber, "/vision_state");
    message_center.subscribe(host_big_buff_state_subscriber, "/big_buff_state");
    message_center.subscribe(host_referee_origin_subscriber, "/referee_origin");

    message_center.subscribe(board_host_data_.chassis_ref_subscriber, "/chassis_ref");
    message_center.subscribe(board_host_data_.robot_status_subscriber, "/referee/robot_status");
    message_center.subscribe(board_host_data_.power_heat_data_subscriber, "/referee/power_heat");
    message_center.subscribe(board_host_data_.game_state_subscriber, "/referee/game_state");
    message_center.subscribe(board_host_data_.host_chassis_cmd_subscriber, "/vision_chassis_cmd");
    message_center.subscribe(board_host_data_.host_nav_mode_subscriber, "/vision_nav_mode");
    message_center.subscribe(board_host_data_.big_yaw_motor_info_subscriber, "/fb/motor/big_yaw");
    message_center.subscribe(board_host_data_.yaw_motor_info_subscriber, "/fb/motor/yaw");
}
Host::~Host()
{
    vision_cdc_.set_rx_callback([](const uint8_t* data, size_t len, void* user_data) {
    },
        nullptr);
    referee_cdc_.set_rx_callback([](const uint8_t* data, size_t len, void* user_data) {
    },
        nullptr);

    auto& message_center = module::topic::MessageCenter::instance();
    message_center.unregister_publisher(&host_vision_cmd_publisher);
    message_center.unregister_publisher(&host_buff_cmd_publisher);
    message_center.unregister_publisher(&host_chassis_cmd_publisher);

    message_center.unsubscribe(host_gimbal_state_subscriber, "/vision_state");
    message_center.unsubscribe(host_big_buff_state_subscriber, "/big_buff_state");
    message_center.unsubscribe(host_referee_origin_subscriber, "/referee_origin");
    message_center.unsubscribe(board_host_data_.chassis_ref_subscriber, "/chassis_ref");
    message_center.unsubscribe(board_host_data_.robot_status_subscriber, "/referee/robot_status");
    message_center.unsubscribe(board_host_data_.power_heat_data_subscriber, "/referee/power_heat");
    message_center.unsubscribe(board_host_data_.game_state_subscriber, "/referee/game_state");
    message_center.unsubscribe(board_host_data_.host_chassis_cmd_subscriber, "/vision_chassis_cmd");
    message_center.unsubscribe(board_host_data_.big_yaw_motor_info_subscriber, "/fb/motor/big_yaw");
    message_center.unsubscribe(board_host_data_.yaw_motor_info_subscriber, "/fb/motor/yaw");
}

void Host::sub_update()
{
    if (host_gimbal_state_subscriber.pop(vision_info.host_gimbal_state_data_)) {
        // Process host_gimbal_state_data_
    }

    if (host_big_buff_state_subscriber.pop(vision_info.host_big_buff_state_data_)) {
        // Process host_big_buff_state_data_
    }

    if (host_referee_origin_subscriber.pop(referee_info.host_referee_origin_data_)) {
        // Process host_referee_origin_data_
        referee_update_count_.fetch_add(1, std::memory_order_release);
    }

    float time_s = algorithm::time::get_current_time_s();

    if (board_host_data_.chassis_ref_subscriber.pop(board_host_data_.chassis_ref)) {
        board_host_data_.remote_alive = true;
        board_host_data_.remote_timestamp = time_s;
    } else {
        if (time_s - board_host_data_.remote_timestamp > device_detect_time) {
            board_host_data_.remote_alive = false;
        }
    }

    if (board_host_data_.robot_status_subscriber.pop(board_host_data_.robot_status)) {
        board_host_data_.referee_alive = true;
        board_host_data_.referee_timestamp = time_s;
    } else {
        if (time_s - board_host_data_.referee_timestamp > referee_detect_time) {
            board_host_data_.referee_alive = false;
        }
    }

    if (board_host_data_.power_heat_data_subscriber.pop(board_host_data_.power_heat_data)) {
        board_host_data_.referee_alive = true;
        board_host_data_.referee_timestamp = time_s;
    } else {
        if (time_s - board_host_data_.referee_timestamp > referee_detect_time) {
            board_host_data_.referee_alive = false;
        }
    }

    if (board_host_data_.game_state_subscriber.pop(board_host_data_.game_state)) {
        board_host_data_.referee_alive = true;
        board_host_data_.referee_timestamp = time_s;
    } else {
        if (time_s - board_host_data_.referee_timestamp > referee_detect_time) {
            board_host_data_.referee_alive = false;
        }
    }

    if (board_host_data_.host_chassis_cmd_subscriber.pop(board_host_data_.host_chassis_cmd_data)) {
        board_host_data_.host_alive = true;
        board_host_data_.host_timestamp = time_s;
    } else {
        if (time_s - board_host_data_.host_timestamp > host_detect_time) {
            board_host_data_.host_alive = false;
        }
    }

    if (board_host_data_.host_nav_mode_subscriber.pop(board_host_data_.host_nav_mode)) {
        board_host_data_.host_alive = true;
        board_host_data_.host_timestamp = time_s;
    } else {
        if (time_s - board_host_data_.host_timestamp > host_detect_time) {
            board_host_data_.host_alive = false;
        }
    }

    if (board_host_data_.big_yaw_motor_info_subscriber.pop(board_host_data_.big_yaw_motor_info)) {
        board_host_data_.big_yaw_alive = true;
        board_host_data_.big_yaw_timestamp = time_s;
    } else {
        if (time_s - board_host_data_.big_yaw_timestamp > device_detect_time) {
            board_host_data_.big_yaw_alive = false;
        }
    }

    if (board_host_data_.yaw_motor_info_subscriber.pop(board_host_data_.yaw_motor_info)) {
        board_host_data_.yaw_alive = true;
        board_host_data_.yaw_timestamp = time_s;
    } else {
        if (time_s - board_host_data_.yaw_timestamp > device_detect_time) {
            board_host_data_.yaw_alive = false;
        }
    }
}

void Host::run()
{
    sub_update();

    process_board_data();

    only_can_count = !only_can_count;

    if (only_can_count) {
        return;
    }

    // Send data to vision CDC
    algorithm::verify::CrcCalculator::AppendCRC16CheckSum(reinterpret_cast<uint8_t*>(&vision_info), sizeof(vision_info));
    vision_cdc_.send(reinterpret_cast<const uint8_t*>(&vision_info), sizeof(vision_info));

    // Send data to referee CDC
    auto update_count = referee_update_count_.load(std::memory_order_acquire);
    auto send_count = referee_send_count_.load(std::memory_order_acquire);
    if (update_count > send_count) {
        referee_cdc_.send(reinterpret_cast<const uint8_t*>(referee_info.host_referee_origin_data_.data), referee_info.host_referee_origin_data_.data_len);
        referee_send_count_.fetch_add(1, std::memory_order_release);
    }
}

void Host::parse_vision_data()
{
    while (vision_raw_buffer_.readable() >= sizeof(VisionCmd)) {
        uint8_t header = 0;
        vision_raw_buffer_.peek_front([&header](uint8_t data) {
            header = data;
        });
        if (header != RECV_HEADER) {
            vision_raw_buffer_.pop_front([](uint8_t&&) { });
            continue;
        }

        uint8_t buf_temp[sizeof(VisionCmd)];
        std::size_t index = 0;
        vision_raw_buffer_.peek_front_multi([&buf_temp, &index](uint8_t data) {
            buf_temp[index++] = data;
        },
            sizeof(VisionCmd));
        if (algorithm::verify::CrcCalculator::VerifyCRC16CheckSum(buf_temp, sizeof(VisionCmd)) == false) {
            vision_raw_buffer_.pop_front([](uint8_t&&) { });
            continue;
        }

        index = 0;
        vision_raw_buffer_.pop_front_multi([&buf_temp, &index](uint8_t&& data) { buf_temp[index++] = std::move(data); },
            sizeof(VisionCmd));

        std::memcpy(&vision_cmd_, buf_temp, sizeof(VisionCmd));
        host_big_buff_cmd_data_ = vision_cmd_.host_big_buff_cmd_data_;
        host_gimbal_cmd_data_ = vision_cmd_.host_gimbal_cmd_data_;
        host_buff_cmd_publisher.publish(host_big_buff_cmd_data_);
        host_vision_cmd_publisher.publish(host_gimbal_cmd_data_);
    }
}

void Host::parse_referee_data()
{
    while (nav_raw_buffer_.readable() >= sizeof(NavCmd)) {
        uint8_t header = 0;
        nav_raw_buffer_.peek_front([&header](uint8_t data) {
            header = data;
        });
        if (header != RECV_HEADER) {
            nav_raw_buffer_.pop_front([](uint8_t&&) { });
            continue;
        }

        uint8_t buf_temp[sizeof(NavCmd)];
        std::size_t index = 0;
        nav_raw_buffer_.peek_front_multi([&buf_temp, &index](uint8_t data) {
            buf_temp[index++] = data;
        },
            sizeof(NavCmd));
        if (algorithm::verify::CrcCalculator::VerifyCRC16CheckSum(buf_temp, sizeof(NavCmd)) == false) {
            nav_raw_buffer_.pop_front([](uint8_t&&) { });
            continue;
        }

        index = 0;
        nav_raw_buffer_.pop_front_multi([&buf_temp, &index](uint8_t&& data) { buf_temp[index++] = std::move(data); },
            sizeof(NavCmd));

        std::memcpy(&nav_cmd_, buf_temp, sizeof(NavCmd));
        host_chassis_cmd_data_ = nav_cmd_.host_chassis_cmd_data_;
        nav_mode_ = nav_cmd_.nav_mode_;
        host_chassis_cmd_publisher.publish(host_chassis_cmd_data_);
        host_nav_mode_publisher.publish(nav_mode_);
    }
}

void Host::process_board_data()
{
    auto visit_func = [](const CanConfig& cfg, const module::board::HostToSlave info) {
        module::can_manager::Type type;
        switch (cfg.which_can) {
        case 1:
            type = module::can_manager::Type::CANBus1;
            break;
        case 2:
            type = module::can_manager::Type::CANBus2;
            break;
        default:
            type = module::can_manager::Type::CANBus3;
            break;
        }

        std::visit([info, type](auto& active_info) {
            using InfoType = std::decay_t<decltype(active_info)>;

            if constexpr (std::is_same_v<InfoType, module::board::CAN*>) {
                if (active_info == nullptr)
                    return;

                active_info->update_tx_data(info);
                auto format_ = active_info->can_format();
                module::can_manager::CanManager::handle()->update_packet_data(type, format_);
            }
        },
            cfg.ptr);
    };

    board_host_data_.tx_data.state = board_host_data_.chassis_ref.state;
    board_host_data_.tx_data.mode = board_host_data_.chassis_ref.mode;
    board_host_data_.tx_data.referee_alive = board_host_data_.referee_alive;

    board_host_data_.tx_data.game_progress = board_host_data_.game_state.game_progress;
    board_host_data_.tx_data.stage_remain_time = board_host_data_.game_state.stage_remain_time;
    board_host_data_.tx_data.current_hp = board_host_data_.robot_status.current_HP;
    board_host_data_.tx_data.chassis_power_limit = board_host_data_.robot_status.chassis_power_limit;
    board_host_data_.tx_data.buffer_energy = board_host_data_.power_heat_data.buffer_energy;
    board_host_data_.tx_data.big_yaw_alive = board_host_data_.big_yaw_alive;
    board_host_data_.tx_data.big_yaw_angle = board_host_data_.big_yaw_motor_info.angle;
    board_host_data_.tx_data.yaw_alive = board_host_data_.yaw_alive;
    board_host_data_.tx_data.yaw_angle = board_host_data_.yaw_motor_info.angle;

    if (!board_host_data_.remote_alive) {
        board_host_data_.tx_data.state = AppState::OFFLINE;
        visit_func(g_can_configs[static_cast<std::size_t>(CanName::host)], board_host_data_.tx_data);
        return;
    }

    if (board_host_data_.chassis_ref.state == AppState::GAME) {
        if (board_host_data_.host_alive) {
            board_host_data_.tx_data.target_vel[0] = board_host_data_.host_chassis_cmd_data.linear_y;
            board_host_data_.tx_data.target_vel[1] = board_host_data_.host_chassis_cmd_data.linear_x;

            board_host_data_.tx_data.target_vel[2] = board_host_data_.host_chassis_cmd_data.angular_z;
        } else {
            std::memset(board_host_data_.tx_data.target_vel, 0, sizeof(board_host_data_.tx_data.target_vel));
        }
    } else {
        board_host_data_.tx_data.target_vel[0] = board_host_data_.chassis_ref.chassis_vx;
        board_host_data_.tx_data.target_vel[1] = board_host_data_.chassis_ref.chassis_vy;
        board_host_data_.tx_data.target_vel[2] = board_host_data_.chassis_ref.chassis_vz;
    }

    visit_func(g_can_configs[static_cast<std::size_t>(CanName::host)], board_host_data_.tx_data);
}
}
