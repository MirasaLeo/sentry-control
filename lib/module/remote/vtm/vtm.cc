#include "vtm.hpp"
#include "algorithm/verify/crc/crc.hpp"
namespace module::remote::vtm {

void Remote::sbus_to_rc(const std::byte* sbus_buf, uint8_t data_len)
{
    if (sbus_buf == nullptr || data_len == 0) {
        return;
    }

    this->sbus_buffer_.emplace_back_array(const_cast<std::byte*>(sbus_buf), data_len);

    while (this->sbus_buffer_.readable() >= RC_FRAME_LENGTH) {
        uint8_t header[2] = { };
        std::size_t index = 0;
        this->sbus_buffer_.peek_front_multi([&header, &index](std::byte data) {
            header[index++] = static_cast<uint8_t>(data);
        },
            2);

        if (header[0] != HEADER1 || header[1] != HEADER2) {
            this->sbus_buffer_.pop_front([](std::byte&&) { });
            continue;
        }

        uint8_t buf_temp[RC_FRAME_LENGTH];
        index = 0;
        this->sbus_buffer_.peek_front_multi([&buf_temp, &index](std::byte data) {
            buf_temp[index++] = static_cast<uint8_t>(data);
        },
            RC_FRAME_LENGTH);
        if (!algorithm::verify::CrcCalculator::VerifyCRC16CheckSum(buf_temp, RC_FRAME_LENGTH)) {
            this->sbus_buffer_.pop_front([](std::byte&&) { });
            continue;
        }

        index = 0;
        this->sbus_buffer_.pop_front_multi([&buf_temp, &index](std::byte&& data) { buf_temp[index++] = static_cast<uint8_t>(std::move(data)); },
            RC_FRAME_LENGTH);

        this->set_online();
        std::memcpy(&remote_data, buf_temp + 2, sizeof(remote_data_t));

        update_info();
    }
}

void Remote::update_info()
{
    rc_ctrl.ch[0] = static_cast<int16_t>(remote_data.ch_0) - CH_MID_VALUE;
    rc_ctrl.ch[1] = static_cast<int16_t>(remote_data.ch_1) - CH_MID_VALUE;
    rc_ctrl.ch[2] = static_cast<int16_t>(remote_data.ch_2) - CH_MID_VALUE;
    rc_ctrl.ch[3] = static_cast<int16_t>(remote_data.ch_3) - CH_MID_VALUE;
    rc_ctrl.ch[4] = static_cast<int16_t>(remote_data.wheel) - CH_MID_VALUE;
    rc_ctrl.mode_sw = static_cast<SW_STATE>(remote_data.mode_sw);
    rc_ctrl.press_sw[0] = static_cast<PRESS_SW_STATE>(remote_data.pause);
    rc_ctrl.press_sw[1] = static_cast<PRESS_SW_STATE>(remote_data.fn_1);
    rc_ctrl.press_sw[2] = static_cast<PRESS_SW_STATE>(remote_data.fn_2);
    rc_ctrl.press_sw[3] = static_cast<PRESS_SW_STATE>(remote_data.trigger);
    rc_ctrl.mouse[0] = remote_data.mouse_x;
    rc_ctrl.mouse[1] = remote_data.mouse_y;
    rc_ctrl.mouse[2] = remote_data.mouse_z;
    rc_ctrl.mouse_press[0] = static_cast<int16_t>(remote_data.mouse_left);
    rc_ctrl.mouse_press[1] = static_cast<int16_t>(remote_data.mouse_right);
    rc_ctrl.mouse_press[2] = static_cast<int16_t>(remote_data.mouse_middle);
    rc_ctrl.key_v = remote_data.key;
}

}