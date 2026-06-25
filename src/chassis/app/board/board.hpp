#pragma once

#include "topic_package/package.hpp"
#include "module/board/can/can_host.hpp"
#include "module/topic/topic.hpp"

namespace app::board {
class Board {
public:
    void run();

    Board();
    ~Board();
private:
    void sub_update();

    void process_board_data();

    struct {
        module::topic::Subscriber<app::IMUInfo, 1> subscriber;
        app::IMUInfo imu_info;
        bool imu_alive = false;
        float imu_timestamp = 0.f;

        module::board::SlaveToHost tx_data = {};
    } board_info_;

    static constexpr float device_detect_time = 0.1f;
};
}