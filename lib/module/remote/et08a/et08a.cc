#include "./et08a.hpp"

namespace module::remote::et08 {
void Remote::sbus_to_rc(const std::byte* sbus_buf, uint8_t data_len)
{
    if (sbus_buf == nullptr || data_len == 0) {
        return;
    }

    this->sbus_buffer_.emplace_back_array(const_cast<std::byte*>(sbus_buf), data_len);

    while (this->sbus_buffer_.readable() >= RC_FRAME_LENGTH) {
        uint8_t header = 0;
        this->sbus_buffer_.peek_front([&header](std::byte data) {
            header = static_cast<uint8_t>(data);
        });

        if (header != SBUS_HEADER) {
            this->sbus_buffer_.pop_front([](std::byte&&) { });
            continue;
        }

        uint8_t buf_temp[RC_FRAME_LENGTH];
        std::size_t index = 0;
        this->sbus_buffer_.peek_front_multi([&buf_temp, &index](std::byte data) {
            buf_temp[index++] = static_cast<uint8_t>(data);
        },
            RC_FRAME_LENGTH);
        if (buf_temp[24] != SBUS_END) {
            this->sbus_buffer_.pop_front([](std::byte&&) { });
            continue;
        }

        index = 0;
        this->sbus_buffer_.pop_front_multi([&buf_temp, &index](std::byte&& data) { buf_temp[index++] = static_cast<uint8_t>(std::move(data)); },
            RC_FRAME_LENGTH);

        if (buf_temp[23] == ET08A_CONNECTED || buf_temp[23] == ET08A_CONNECTED_WARNING) {
            this->set_online();
            rc_ctrl.rc_temp.ch[0] = ((buf_temp[2] << 8) | (buf_temp[1])) & 0x07ff;
            rc_ctrl.rc_temp.ch[1] = ((buf_temp[3] << 5) | (buf_temp[2] >> 3)) & 0x07ff;
            rc_ctrl.rc_temp.ch[2] = ((buf_temp[5] << 10) | (buf_temp[4] << 2) | (buf_temp[3] >> 6)) & 0x07ff;
            rc_ctrl.rc_temp.ch[3] = ((buf_temp[6] << 7) | (buf_temp[5] >> 1)) & 0x07ff;
            rc_ctrl.rc_temp.s[0] = ((buf_temp[7] << 4) + (buf_temp[6] >> 4)) & 0x07ff;
            rc_ctrl.rc_temp.s[1] = ((buf_temp[9] << 9) + (buf_temp[8] << 1) + (buf_temp[7] >> 7)) & 0x07ff;
            rc_ctrl.rc_temp.s[2] = ((buf_temp[10] << 6) + (buf_temp[9] >> 2)) & 0x07ff;
            rc_ctrl.rc_temp.s[3] = ((buf_temp[11] << 3) + (buf_temp[10] >> 5)) & 0x07ff;

            update_info();
        }
    }
}

void Remote::update_info()
{
    for (std::size_t i = 0; i < 4; ++i) {
        rc_ctrl.rc.ch[i] = rc_ctrl.rc_temp.ch[i] - CH_MID_VALUE;
    }
    for (std::size_t i = 0; i < 4; ++i) {
        if (rc_ctrl.rc_temp.s[i] == CH_UP_VALUE) {
            rc_ctrl.rc.s[i] = UP;
        } else if (rc_ctrl.rc_temp.s[i] == CH_MID_VALUE) {
            rc_ctrl.rc.s[i] = MID;
        } else {
            rc_ctrl.rc.s[i] = DOWN;
        }
    }
}
}