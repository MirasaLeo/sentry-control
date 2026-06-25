#pragma once

#include "../../online_state/online_state.hpp"
#include "../remote.hpp"
#include <cctype>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <cstring>

namespace module::remote::dt7 {
constexpr uint8_t SBUS_RX_BUF_SIZE = 255;
constexpr uint8_t RC_FRAME_LENGTH = 18u;
constexpr uint8_t SBUS_RX_BUF_NUM = 36u;
constexpr uint16_t RC_CH_VALUE_MIN = 364;
constexpr uint16_t RC_CH_VALUE_OFFSET = 1024;
constexpr uint16_t RC_CH_VALUE_MAX = 1684;

enum SW_STATE : int16_t {
    UP = 1,
    MID = 3,
    DOWN = 2,
    UNKNOW = 0
};

/* ----------------------- RC Switch Definition----------------------------- */
constexpr uint16_t RC_SW_UP = 1;
constexpr uint16_t RC_SW_MID = 3;
constexpr uint16_t RC_SW_DOWN = 2;

/* ----------------------- PC Key Definition-------------------------------- */
constexpr uint16_t KEY_PRESSED_OFFSET_W = ((uint16_t)1 << 0);
constexpr uint16_t KEY_PRESSED_OFFSET_S = ((uint16_t)1 << 1);
constexpr uint16_t KEY_PRESSED_OFFSET_A = ((uint16_t)1 << 2);
constexpr uint16_t KEY_PRESSED_OFFSET_D = ((uint16_t)1 << 3);
constexpr uint16_t KEY_PRESSED_OFFSET_SHIFT = ((uint16_t)1 << 4);
constexpr uint16_t KEY_PRESSED_OFFSET_CTRL = ((uint16_t)1 << 5);
constexpr uint16_t KEY_PRESSED_OFFSET_Q = ((uint16_t)1 << 6);
constexpr uint16_t KEY_PRESSED_OFFSET_E = ((uint16_t)1 << 7);
constexpr uint16_t KEY_PRESSED_OFFSET_R = ((uint16_t)1 << 8);
constexpr uint16_t KEY_PRESSED_OFFSET_F = ((uint16_t)1 << 9);
constexpr uint16_t KEY_PRESSED_OFFSET_G = ((uint16_t)1 << 10);
constexpr uint16_t KEY_PRESSED_OFFSET_Z = ((uint16_t)1 << 11);
constexpr uint16_t KEY_PRESSED_OFFSET_X = ((uint16_t)1 << 12);
constexpr uint16_t KEY_PRESSED_OFFSET_C = ((uint16_t)1 << 13);
constexpr uint16_t KEY_PRESSED_OFFSET_V = ((uint16_t)1 << 14);
constexpr uint16_t KEY_PRESSED_OFFSET_B = ((uint16_t)1 << 15);

/* ----------------------- Data Struct ------------------------------------- */
struct sRemoteInfo {
    __attribute__((packed)) struct {
        int16_t ch[5];
        SW_STATE s[2];
    } rc;
    __attribute__((packed)) struct {
        int16_t x;
        int16_t y;
        int16_t z;
        uint8_t press_l;
        uint8_t press_r;
    } mouse;
    __attribute__((packed)) struct {
        uint16_t v;
    } key;
};

class Remote :  public module::remote::IRemote<sRemoteInfo> {
private:
    inline bool switch_is_down(uint16_t s) { return s == RC_SW_DOWN; }
    inline bool switch_is_mid(uint16_t s) { return s == RC_SW_MID; }
    inline bool switch_is_up(uint16_t s) { return s == RC_SW_UP; }

    inline void RC_DataHandle(); // 抑制零漂
private:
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