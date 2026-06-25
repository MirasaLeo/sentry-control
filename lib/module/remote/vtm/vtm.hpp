#pragma once

#include "../../online_state/online_state.hpp"
#include "../remote.hpp"
#include <cctype>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <cstring>

namespace module::remote::vtm {
enum class SW_STATE : int16_t {
    C = 0,
    N = 1,
    S = 2,
};

enum class PRESS_SW_STATE : int16_t {
    RELEASE = 0,
    PRESS = 1,
};

struct remote_data_t {
    uint64_t ch_0 : 11;
    uint64_t ch_1 : 11;
    uint64_t ch_2 : 11;
    uint64_t ch_3 : 11;
    uint64_t mode_sw : 2;
    uint64_t pause : 1;
    uint64_t fn_1 : 1;
    uint64_t fn_2 : 1;
    uint64_t wheel : 11;
    uint64_t trigger : 1;

    int16_t mouse_x;
    int16_t mouse_y;
    int16_t mouse_z;
    uint8_t mouse_left : 2;
    uint8_t mouse_right : 2;
    uint8_t mouse_middle : 2;
    uint16_t key;
} __attribute__((packed));

struct processed_data {
    int16_t ch[5];
    SW_STATE mode_sw;
    PRESS_SW_STATE press_sw[4];
    int16_t mouse[3];
    int16_t mouse_press[3];
    uint16_t key_v;
};

class Remote : public module::remote::IRemote<processed_data> {
private:
    constexpr static int16_t CH_MID_VALUE = 1024;
    constexpr static int16_t CH_MIN_VALUE = 364;
    constexpr static int16_t CH_MAX_VALUE = 1684;

    constexpr static uint8_t HEADER1 = 0xA9;
    constexpr static uint8_t HEADER2 = 0x53;
    constexpr static size_t RC_FRAME_LENGTH = 21;
    static_assert(sizeof(remote_data_t) == 17);

    void update_info();

    remote_data_t remote_data;
    processed_data rc_ctrl;

public:
    void sbus_to_rc(const std::byte* sbus_buf, uint8_t data_len) override;

    const processed_data& get_processed_data() const override
    {
        return rc_ctrl;
    }
};
}