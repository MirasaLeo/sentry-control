#include "./dt7.hpp"

namespace module::remote::dt7 {
void Remote::RC_DataHandle() // 抑制零漂
{
    if (std::abs(rc_ctrl.rc.ch[0]) < 5)
        rc_ctrl.rc.ch[0] = 0;
    if (std::abs(rc_ctrl.rc.ch[1]) < 5)
        rc_ctrl.rc.ch[1] = 0;
    if (std::abs(rc_ctrl.rc.ch[2]) < 5)
        rc_ctrl.rc.ch[2] = 0;
    if (std::abs(rc_ctrl.rc.ch[3]) < 5)
        rc_ctrl.rc.ch[3] = 0;
    if (std::abs(rc_ctrl.rc.ch[4]) < 5)
        rc_ctrl.rc.ch[4] = 0;
    if (std::abs(rc_ctrl.rc.ch[0]) > 670 || std::abs(rc_ctrl.rc.ch[3]) > 670) {
        std::memset(&rc_ctrl, 0, sizeof(sRemoteInfo)); // 异常值
    }
}

void Remote::update_info()
{
    rc_ctrl.rc.ch[0] -= RC_CH_VALUE_OFFSET;
    rc_ctrl.rc.ch[1] -= RC_CH_VALUE_OFFSET;
    rc_ctrl.rc.ch[2] -= RC_CH_VALUE_OFFSET;
    rc_ctrl.rc.ch[3] -= RC_CH_VALUE_OFFSET;
    rc_ctrl.rc.ch[4] -= RC_CH_VALUE_OFFSET;
    RC_DataHandle();
}

void Remote::sbus_to_rc(const std::byte* sbus_buf, uint8_t data_len)
{
    if (sbus_buf == nullptr || data_len == 0) {
        return;
    }

    this->sbus_buffer_.emplace_back_array(const_cast<std::byte*>(sbus_buf), data_len);

    auto readable = this->sbus_buffer_.readable();

    if (readable < RC_FRAME_LENGTH) {
        return;
    }

    uint8_t buf_temp[RC_FRAME_LENGTH];
    std::size_t index = 0;
    this->sbus_buffer_.pop_front_multi([&buf_temp, &index](std::byte&& data) {
        buf_temp[index++] = static_cast<uint8_t>(std::move(data));
    },
        RC_FRAME_LENGTH);

    this->set_online();

    rc_ctrl.rc.ch[0] = (buf_temp[0] | (buf_temp[1] << 8)) & 0x07ff; //!< Channel 0
    rc_ctrl.rc.ch[1] = ((buf_temp[1] >> 3) | (buf_temp[2] << 5)) & 0x07ff; //!< Channel 1
    rc_ctrl.rc.ch[2] = ((buf_temp[2] >> 6) | (buf_temp[3] << 2) | (buf_temp[4] << 10)) & 0x07ff; //!< Channel 2
    rc_ctrl.rc.ch[3] = ((buf_temp[4] >> 1) | (buf_temp[5] << 7)) & 0x07ff; //!< Channel 3
    rc_ctrl.rc.s[0] = static_cast<SW_STATE>((buf_temp[5] >> 4) & 0x0003); //!< Switch left
    rc_ctrl.rc.s[1] = static_cast<SW_STATE>(((buf_temp[5] >> 4) & 0x000C) >> 2); //!< Switch right
    rc_ctrl.mouse.x = buf_temp[6] | (buf_temp[7] << 8); //!< Mouse X axis
    rc_ctrl.mouse.y = buf_temp[8] | (buf_temp[9] << 8); //!< Mouse Y axis
    rc_ctrl.mouse.z = buf_temp[10] | (buf_temp[11] << 8); //!< Mouse Z axis
    rc_ctrl.mouse.press_l = buf_temp[12]; //!< Mouse Left Is Press ?
    rc_ctrl.mouse.press_r = buf_temp[13]; //!< Mouse Right Is Press ?
    rc_ctrl.key.v = buf_temp[14] | (buf_temp[15] << 8); //!< KeyBoard value
    rc_ctrl.rc.ch[4] = buf_temp[16] | (buf_temp[17] << 8); // NULL
    update_info();
}

}