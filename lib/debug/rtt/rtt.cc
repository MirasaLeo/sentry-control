#if CONFIG_USE_SEGGER_RTT
#include "./rtt.hpp"
#include "SEGGER_RTT.h"
#include "zephyr/sys/printk.h"

namespace debug::rtt {

RTT& RTT::instance()
{
    static auto rtt = new RTT();
    return *rtt;
}

void RTT::get_param()
{
    if (!SEGGER_RTT_HasKey()) {
        return;
    }

    auto writeable = rtt_rx_ring_buf_.writable();

    int len = SEGGER_RTT_Read(0, buf_, std::min(writeable, max_buf_size - 1));
    if (len <= 0) {
        return;
    }

    rtt_rx_ring_buf_.emplace_back_array(buf_, len);
    // 每一帧都以 AA 第二个字节为类型 然后四个字节为浮点数参数 最后以0x00 0x00 0x80 0x7F结尾
    // 例如:AA 00 A2 45 56 BF 00 00 80 7F
    while (true) {
        auto readable = rtt_rx_ring_buf_.readable();
        if (readable < single_frame_size) {
            break;
        }

        uint8_t header = 0;
        rtt_rx_ring_buf_.peek_front([&header](uint8_t data) {
            header = data;
        });

        if (header != header_) {
            rtt_rx_ring_buf_.pop_front([](uint8_t&& data) { });
            continue;
        }

        std::size_t idx = 0;
        rtt_rx_ring_buf_.peek_front_multi([this, &idx](uint8_t data) {
            this->buf_[idx++] = data;
        },
            single_frame_size);

        if (std::memcmp(buf_ + single_frame_size - 4, tail_, 4) != 0) {
            rtt_rx_ring_buf_.pop_front([](uint8_t&& data) { });
            continue;
        }

        // 解析参数
        idx = 0;
        rtt_rx_ring_buf_.pop_front_multi([this, &idx](uint8_t data) {
            this->buf_[idx++] = data;
        },
            single_frame_size);

        auto data_type = static_cast<DataType>(buf_[1]);
        float data = 0.0f;
        std::memcpy(&data, buf_ + 2, sizeof(float));
        distribute_data(data_type, data);
    }
}

float RTT::get_data(DataType data_type) const
{
    switch (data_type) {
    case DataType::pkp:
        return pid_param_.pos[0];
    case DataType::pki:
        return pid_param_.pos[1];
    case DataType::pkd:
        return pid_param_.pos[2];
    case DataType::pdb:
        return pid_param_.pos[3];
    case DataType::pmu:
        return pid_param_.pos[4];
    case DataType::pmi:
        return pid_param_.pos[5];
    case DataType::vkp:
        return pid_param_.vel[0];
    case DataType::vki:
        return pid_param_.vel[1];
    case DataType::vkd:
        return pid_param_.vel[2];
    case DataType::vdb:
        return pid_param_.vel[3];
    case DataType::vmu:
        return pid_param_.vel[4];
    case DataType::vmi:
        return pid_param_.vel[5];
    case DataType::lar:
        return ladrc_param_.r;
    case DataType::lab:
        return ladrc_param_.b0;
    case DataType::lat:
        return ladrc_param_.ts;
    case DataType::lwc:
        return ladrc_param_.wc;
    case DataType::lw0:
        return ladrc_param_.w0;
    case DataType::bt0:
        return ladrc_param_.beta[0];
    case DataType::bt1:
        return ladrc_param_.beta[1];
    case DataType::bt2:
        return ladrc_param_.beta[2];
    case DataType::tar:
        return target_;
    default:
        return 0.0f;
    }
}

void RTT::distribute_data(DataType data_type, float data)
{
    printk("Data %d: %f\n", static_cast<int>(data_type), static_cast<double>(data));

    switch (data_type) {
    case DataType::pkp:
        pid_param_.pos[0] = data;
        break;
    case DataType::pki:
        pid_param_.pos[1] = data;
        break;
    case DataType::pkd:
        pid_param_.pos[2] = data;
        break;
    case DataType::pdb:
        pid_param_.pos[3] = data;
        break;
    case DataType::pmu:
        pid_param_.pos[4] = data;
        break;
    case DataType::pmi:
        pid_param_.pos[5] = data;
        break;
    case DataType::vkp:
        pid_param_.vel[0] = data;
        break;
    case DataType::vki:
        pid_param_.vel[1] = data;
        break;
    case DataType::vkd:
        pid_param_.vel[2] = data;
        break;
    case DataType::vdb:
        pid_param_.vel[3] = data;
        break;
    case DataType::vmu:
        pid_param_.vel[4] = data;
        break;
    case DataType::vmi:
        pid_param_.vel[5] = data;
        break;
    case DataType::lar:
        ladrc_param_.r = data;
        break;
    case DataType::lab:
        ladrc_param_.b0 = data;
        break;
    case DataType::lat:
        ladrc_param_.ts = data;
        break;
    case DataType::lwc:
        ladrc_param_.wc = data;
        break;
    case DataType::lw0:
        ladrc_param_.w0 = data;
        break;
    case DataType::bt0:
        ladrc_param_.beta[0] = data;
        break;
    case DataType::bt1:
        ladrc_param_.beta[1] = data;
        break;
    case DataType::bt2:
        ladrc_param_.beta[2] = data;
        break;
    case DataType::tar:
        target_ = data;
        break;
    default:
        break;
    }
}
}

#endif