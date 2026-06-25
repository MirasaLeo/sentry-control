#if CONFIG_USE_SEGGER_RTT
#pragma once

#include "utility/ring_buffer.hpp"
#include <cstddef>
#include <cstring>
namespace debug::rtt {
class RTT {
public:
    static constexpr std::size_t max_buf_size = 256;
    static constexpr std::size_t single_frame_size = 10;

    enum DataType : uint8_t {
        pkp = 0x00,
        pki = 0x01,
        pkd = 0x02,
        pdb = 0x03,
        pmu = 0x04,
        pmi = 0x05,
        vkp = 0x06,
        vki = 0x07,
        vkd = 0x08,
        vdb = 0x09,
        vmu = 0x0a,
        vmi = 0x0b,
        lar = 0x0c,
        lab = 0x0d,
        lat = 0x0e,
        lwc = 0x0f,
        lw0 = 0x10,
        bt0 = 0x11,
        bt1 = 0x12,
        bt2 = 0x13,
        tar = 0x14
    };

    static RTT& instance();

    void get_param();

    float get_data(DataType data_type) const;

private:
    void distribute_data(DataType data_type, float data);

    RTT() = default;
    ~RTT() = default;

    uint8_t buf_[single_frame_size] = { };

    static constexpr uint8_t header_ = 0xAA;
    static constexpr uint8_t tail_[4] = { 0x00, 0x00, 0x80, 0x7F };

    struct {
        float pos[6];
        float vel[6];
    } pid_param_;

    struct {
        float r;
        float b0;
        float ts;
        float wc;
        float w0;
        float beta[3];
    } ladrc_param_;

    float target_ = 0.0f;

    utility::RingBuffer<uint8_t, max_buf_size> rtt_rx_ring_buf_;
};
}

#endif