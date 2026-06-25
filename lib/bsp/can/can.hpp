#pragma once

#include "utility/lazy.hpp"
#include "zephyr/device.h"
#include "zephyr/devicetree.h"
#include "zephyr/drivers/can.h"
#include "zephyr/kernel.h"
#include <functional>
#include <vector>

#ifndef CONFIG_BSP_CAN_RX_RING_DEPTH
#define CONFIG_BSP_CAN_RX_RING_DEPTH 128
#endif

namespace bsp::can {
enum class CanMode {
    NORMAL,
    FD
};

class CAN {
private:
    const device* can_dev_;
    std::vector<int> filter_ids_;
    std::function<void(const can_frame&)> rx_cb_;
    static constexpr size_t kRxQueueDepth = CONFIG_BSP_CAN_RX_RING_DEPTH;
    can_frame rx_frame_queue_[kRxQueueDepth] = {};
    uint16_t rx_queue_head_ = 0;
    uint16_t rx_queue_tail_ = 0;
    uint16_t rx_queue_count_ = 0;
    uint32_t rx_drop_count_ = 0;
    struct k_spinlock rx_queue_lock_ = {};
    struct k_work rx_work_ = {};
    struct k_work_delayable recover_work_;

    // 用于动态切换模式的参数
    CanMode current_mode_ = CanMode::NORMAL;
    int bitrate_ = 1000000;
    int sample_point_ = 750;
    int bitrate_data_ = 1000000;
    int sample_point_data_ = 750;

    static constexpr size_t kMaxAsyncTx = 8;
    struct AsyncTxSlot {
        can_frame frame;
        CAN* self;
        int64_t deadline_uptime_ms;
        int error;
        bool in_use;
        bool completed;
    };

    AsyncTxSlot async_tx_slots_[kMaxAsyncTx] = {};
    struct k_spinlock async_tx_lock_ = {};
    struct k_work tx_done_work_ = {};
    struct k_work_delayable tx_timeout_work_ = {};
    std::function<void(const can_frame&, int error)> tx_done_cb_;
    int pending_async_tx_ = 0;
    int async_tx_timeout_ms_ = 500;

    static void can_state_change_callback(const struct device* dev,
        enum can_state state,
        struct can_bus_err_cnt err_cnt,
        void* user_data);

    static void can_rx_callback(const struct device* dev,
        struct can_frame* frame,
        void* user_data);

    static void rx_work_handler(struct k_work* work);
    void enqueue_rx_frame(const can_frame& frame);

    static void recover_work_handler(struct k_work* work);
    static void async_tx_callback(const struct device* dev, int error, void* user_data);
    static void tx_done_work_handler(struct k_work* work);
    static void tx_timeout_work_handler(struct k_work* work);
    void init(int bitrate, int sample_point, int bitrate_data, int sample_point_data, can_filter* filters, int filter_count);

public:
    using Lazy = utility::Lazy<CAN, const device*, int, int>;
    using LazyFilter = utility::Lazy<CAN, const device*, int, int, can_filter*, int>;
    using LazyTiming = utility::Lazy<CAN, const device*, int, int, int, int>;
    using LazyTimingFilter = utility::Lazy<CAN, const device*, int, int, int, int, can_filter*, int>;
    using LazyFD = utility::Lazy<CAN, const device*, int, int, int, int>;
    using LazyFDFilter = utility::Lazy<CAN, const device*, int, int, int, int, can_filter*, int>;

    CAN(const device* dev, int bitrate, int sample_point, can_filter* filters = nullptr, int filter_count = 0);
    CAN(const device* dev, int bitrate, int sample_point, int bitrate_data, int sample_point_data, can_filter* filters = nullptr, int filter_count = 0);
    ~CAN();

    void set_rx_callback(std::function<void(const can_frame&)> cb);

    int switch_to_normal_can(int bitrate, int sample_point);

    int switch_to_fdcan(int bitrate, int sample_point, int bitrate_data, int sample_point_data);

    CanMode get_mode() const { return current_mode_; }

    int send(const can_frame* frame, k_timeout_t timeout = K_MSEC(100));

    int send_normal_std(uint32_t id, const uint8_t* data, uint8_t data_len, k_timeout_t timeout = K_MSEC(100));

    int send_normal_ext(uint32_t id, const uint8_t* data, uint8_t data_len, k_timeout_t timeout = K_MSEC(100));

    int send_fd_std(uint32_t id, const uint8_t* data, uint8_t data_len, bool brs = true, k_timeout_t timeout = K_MSEC(100));
    int send_fd_ext(uint32_t id, const uint8_t* data, uint8_t data_len, bool brs = true, k_timeout_t timeout = K_MSEC(100));

    int send_async(const can_frame* frame);

    void set_tx_done_callback(std::function<void(const can_frame&, int error)> cb);

    void set_async_tx_timeout(int timeout_ms);
};
}
