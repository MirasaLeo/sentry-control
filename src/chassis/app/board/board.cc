#include "./board.hpp"
#include "can_generated.hpp"
#include "module/board/can/can_host.hpp"
#include "module/topic/topic.hpp"
#include "time/time.hpp"

namespace app::board {
Board::Board()
{
    module::topic::MessageCenter::instance().subscribe(board_info_.subscriber, "/fb/chassis/imu");
}

Board::~Board()
{
    module::topic::MessageCenter::instance().unsubscribe(board_info_.subscriber, "/fb/chassis/imu");
}

void Board::run()
{
    sub_update();
    process_board_data();
}

void Board::sub_update()
{
    float current_time = algorithm::time::get_current_time_s();

    if (board_info_.subscriber.pop(board_info_.imu_info)) {
        board_info_.imu_alive = true;
        board_info_.imu_timestamp = current_time;
    } else {
        if (current_time - board_info_.imu_timestamp > device_detect_time) {
            board_info_.imu_alive = false;
        }
    }
}

void Board::process_board_data()
{
    auto visit_func = [](const CanConfig& cfg, const module::board::SlaveToHost info) {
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

    board_info_.tx_data.imu_alive = board_info_.imu_alive;
    if (board_info_.tx_data.imu_alive) {
        std::memcpy(board_info_.tx_data.imu_acc, board_info_.imu_info.accel, sizeof(board_info_.tx_data.imu_acc));
        std::memcpy(board_info_.tx_data.imu_gyro, board_info_.imu_info.gyro, sizeof(board_info_.tx_data.imu_gyro));
        std::memcpy(board_info_.tx_data.imu_euler, board_info_.imu_info.euler, sizeof(board_info_.tx_data.imu_euler));
    }

    visit_func(g_can_configs[static_cast<std::size_t>(CanName::slave)], board_info_.tx_data);
}
}
