#pragma once

#include "../../online_state/online_state.hpp"
#include "../remote.hpp"
#include <cctype>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <cstring>

namespace module::remote::et08 {
enum SW_STATE : int16_t {
    UP = 1,
    MID = 3,
    DOWN = 2,
};

struct sRemoteInfo {
    __attribute__((packed)) struct {
        int16_t ch[4];
        SW_STATE s[4];
    } rc;
    __attribute__((packed)) struct {
        int16_t ch[4];
        int16_t s[4];
    } rc_temp;
};

class Remote :  public module::remote::IRemote<sRemoteInfo> {
private:
    constexpr static int16_t CH_MID_VALUE = 1024;
    constexpr static int16_t CH_UP_VALUE = 353;
    constexpr static int16_t CH_DOWN_VALUE = 1694;

    constexpr static uint8_t SBUS_HEADER = 0x0F;
    constexpr static uint8_t SBUS_END = 0x00;
    constexpr static uint8_t ET08A_CONNECTED = 0x03;
    constexpr static uint8_t ET08A_CONNECTED_WARNING = 0x07;

    constexpr static uint8_t RC_FRAME_LENGTH = 25u;

    void update_info();

    sRemoteInfo rc_ctrl {}; // 遥控器控制变量

public:
    void sbus_to_rc(const std::byte* sbus_buf, uint8_t data_len) override;

    const sRemoteInfo& get_processed_data() const override
    {
        return rc_ctrl;
    }
};
}