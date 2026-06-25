#include "can.hpp"
#include "utility/user_assert.hpp"
#include "zephyr/drivers/can.h"
#include "zephyr/kernel.h"
#include <algorithm>

#ifndef CONFIG_BSP_CAN_RX_WORKQ_STACK_SIZE
#define CONFIG_BSP_CAN_RX_WORKQ_STACK_SIZE 4096
#endif

#ifndef CONFIG_BSP_CAN_RX_WORKQ_PRIO
#define CONFIG_BSP_CAN_RX_WORKQ_PRIO 7
#endif

#ifndef CONFIG_BSP_CAN_RX_WORK_BUDGET
#define CONFIG_BSP_CAN_RX_WORK_BUDGET 16
#endif

namespace bsp::can {
namespace {
    K_THREAD_STACK_DEFINE(can_rx_workq_stack, CONFIG_BSP_CAN_RX_WORKQ_STACK_SIZE);
    struct k_work_q can_rx_workq;
    K_MUTEX_DEFINE(can_rx_workq_init_mutex);
    bool can_rx_workq_started = false;

    void ensure_can_rx_workq_started()
    {
        k_mutex_lock(&can_rx_workq_init_mutex, K_FOREVER);
        if (!can_rx_workq_started) {
            k_work_queue_init(&can_rx_workq);
            k_work_queue_start(&can_rx_workq,
                can_rx_workq_stack,
                K_THREAD_STACK_SIZEOF(can_rx_workq_stack),
                K_PRIO_PREEMPT(CONFIG_BSP_CAN_RX_WORKQ_PRIO),
                nullptr);
            k_thread_name_set(&can_rx_workq.thread, "can_rx_wq");
            can_rx_workq_started = true;
        }
        k_mutex_unlock(&can_rx_workq_init_mutex);
    }
}

void CAN::init(int bitrate, int sample_point, int bitrate_data, int sample_point_data, can_filter* filters, int filter_count)
{
    assert_always(can_dev_);
    assert_always(device_is_ready(can_dev_));

    bitrate_ = bitrate;
    sample_point_ = sample_point;
    bitrate_data_ = bitrate_data;
    sample_point_data_ = sample_point_data;

    can_timing timing;
    auto res = can_calc_timing(can_dev_, &timing, bitrate, sample_point);
    // 采样率偏差 50 代表5%
    assert_always(res >= 0 && res <= 50);
    assert_always(can_set_timing(can_dev_, &timing) == 0);

    if (bitrate_data > 0) {
        can_timing timing_data;
        auto res_data = can_calc_timing_data(can_dev_, &timing_data, bitrate_data, sample_point_data);
        assert_always(res_data >= 0 && res_data <= 50);
        assert_always(can_set_timing_data(can_dev_, &timing_data) == 0);
        assert_always(can_set_mode(can_dev_, CAN_MODE_FD) == 0);
        current_mode_ = CanMode::FD;
    } else {
        assert_always(can_set_mode(can_dev_, CAN_MODE_NORMAL) == 0);
        current_mode_ = CanMode::NORMAL;
    }

    ensure_can_rx_workq_started();
    k_work_init(&rx_work_, rx_work_handler);
    k_work_init_delayable(&recover_work_, recover_work_handler);
    k_work_init(&tx_done_work_, tx_done_work_handler);
    k_work_init_delayable(&tx_timeout_work_, tx_timeout_work_handler);

    can_set_state_change_callback(can_dev_, can_state_change_callback, this);

    if (filters == nullptr) {
        can_filter filter_ {};
        filter_.flags = 0;
        filter_.id = 0x000;
        filter_.mask = 0x000;
        int filter_id = can_add_rx_filter(can_dev_, can_rx_callback, this, &filter_);
        assert_always(filter_id >= 0);
        filter_ids_.push_back(filter_id);
    } else {
        for (int i = 0; i < filter_count; ++i) {
            int filter_id = can_add_rx_filter(can_dev_, can_rx_callback, this, &filters[i]);
            assert_always(filter_id >= 0);
            filter_ids_.push_back(filter_id);
        }
    }
    assert_always(can_start(can_dev_) == 0);
}

CAN::CAN(const device* dev, int bitrate, int sample_point, can_filter* filters, int filter_count)
    : can_dev_(dev)
{
    init(bitrate, sample_point, 0, 0, filters, filter_count);
}

CAN::~CAN()
{
    for (int id : filter_ids_) {
        can_remove_rx_filter(can_dev_, id);
    }
    k_work_cancel_delayable(&recover_work_);
    k_work_cancel(&tx_done_work_);
    k_work_cancel_delayable(&tx_timeout_work_);
}

CAN::CAN(const device* dev, int bitrate, int sample_point, int bitrate_data, int sample_point_data, can_filter* filters, int filter_count)
    : can_dev_(dev)
{
    init(bitrate, sample_point, bitrate_data, sample_point_data, filters, filter_count);
}

void CAN::set_rx_callback(std::function<void(const can_frame&)> cb)
{
    rx_cb_ = cb;
}

void CAN::recover_work_handler(struct k_work* work)
{
    struct k_work_delayable* dwork = k_work_delayable_from_work(work);
    CAN* self = CONTAINER_OF(dwork, CAN, recover_work_);

    can_stop(self->can_dev_);
    can_start(self->can_dev_);
}

void CAN::can_state_change_callback(const struct device* dev,
    enum can_state state,
    struct can_bus_err_cnt err_cnt,
    void* user_data)
{
    assert_always(user_data);
    CAN* self = reinterpret_cast<CAN*>(user_data);

    if (dev != self->can_dev_) {
        return;
    }

    switch (state) {
    case CAN_STATE_ERROR_ACTIVE:
        break;

    case CAN_STATE_ERROR_WARNING:
        break;

    case CAN_STATE_ERROR_PASSIVE:
        break;

    case CAN_STATE_BUS_OFF:
        k_work_schedule(&self->recover_work_, K_MSEC(10));
        break;

    case CAN_STATE_STOPPED:
        break;
    }
}

void CAN::can_rx_callback(const struct device* dev,
    struct can_frame* frame,
    void* user_data)
{
    assert_always(user_data);
    CAN* self = reinterpret_cast<CAN*>(user_data);
    if (dev != self->can_dev_) {
        return;
    }

    self->enqueue_rx_frame(*frame);
    (void)k_work_submit_to_queue(&can_rx_workq, &self->rx_work_);
}

void CAN::enqueue_rx_frame(const can_frame& frame)
{
    k_spinlock_key_t key = k_spin_lock(&rx_queue_lock_);

    if (rx_queue_count_ == kRxQueueDepth) {
        rx_queue_tail_ = (rx_queue_tail_ + 1U) % kRxQueueDepth;
#ifdef CONFIG_BSP_CAN_RX_DROP_STATS
        rx_drop_count_++;
#endif
    } else {
        rx_queue_count_++;
    }

    rx_frame_queue_[rx_queue_head_] = frame;
    rx_queue_head_ = (rx_queue_head_ + 1U) % kRxQueueDepth;

    k_spin_unlock(&rx_queue_lock_, key);
}

void CAN::rx_work_handler(struct k_work* work)
{
    CAN* self = CONTAINER_OF(work, CAN, rx_work_);
    size_t processed = 0U;

    while (true) {
        can_frame frame;

        k_spinlock_key_t key = k_spin_lock(&self->rx_queue_lock_);
        if (self->rx_queue_count_ == 0U) {
            k_spin_unlock(&self->rx_queue_lock_, key);
            break;
        }

        frame = self->rx_frame_queue_[self->rx_queue_tail_];
        self->rx_queue_tail_ = (self->rx_queue_tail_ + 1U) % kRxQueueDepth;
        self->rx_queue_count_--;
        k_spin_unlock(&self->rx_queue_lock_, key);

        if (self->rx_cb_) {
            self->rx_cb_(frame);
        }

        processed++;
        if (processed >= CONFIG_BSP_CAN_RX_WORK_BUDGET) {
            bool has_more = false;
            k_spinlock_key_t key = k_spin_lock(&self->rx_queue_lock_);
            has_more = (self->rx_queue_count_ > 0U);
            k_spin_unlock(&self->rx_queue_lock_, key);

            if (has_more) {
                (void)k_work_submit_to_queue(&can_rx_workq, &self->rx_work_);
            }
            break;
        }
    }
}

int CAN::send(const can_frame* frame, k_timeout_t timeout)
{
    assert_always(can_dev_);
    assert_always(frame);
    return can_send(can_dev_, frame, timeout, nullptr, nullptr);
}

int CAN::send_normal_std(uint32_t id, const uint8_t* data, uint8_t data_len, k_timeout_t timeout)
{
    if (current_mode_ != CanMode::NORMAL) {
        return -EINVAL;
    }

    can_frame frame = {};
    frame.id = id;
    frame.flags = 0; // 标准帧
    frame.dlc = data_len > 8 ? can_bytes_to_dlc(8) : can_bytes_to_dlc(data_len);

    if (data_len > 0 && !data) {
        return -EINVAL;
    }

    if (data && data_len > 0) {
        memcpy(frame.data, data, std::min(data_len, can_dlc_to_bytes(frame.dlc)));
    }

    return send(&frame, timeout);
}

int CAN::send_normal_ext(uint32_t id, const uint8_t* data, uint8_t data_len, k_timeout_t timeout)
{
    if (current_mode_ != CanMode::NORMAL) {
        return -EINVAL;
    }

    can_frame frame = {};
    frame.id = id;
    frame.flags = CAN_FRAME_IDE; // 扩展帧
    frame.dlc = data_len > 8 ? can_bytes_to_dlc(8) : can_bytes_to_dlc(data_len);

    if (data_len > 0 && !data) {
        return -EINVAL;
    }

    if (data && data_len > 0) {
        memcpy(frame.data, data, std::min(data_len, can_dlc_to_bytes(frame.dlc)));
    }

    return send(&frame, timeout);
}

int CAN::send_fd_std(uint32_t id, const uint8_t* data, uint8_t data_len, bool brs, k_timeout_t timeout)
{
    if (current_mode_ != CanMode::FD) {
        return -EINVAL;
    }

    can_frame frame = {};
    frame.id = id;
    frame.flags = CAN_FRAME_FDF; // CAN FD 标准帧
    if (brs) {
        frame.flags |= CAN_FRAME_BRS;
    }

    frame.dlc = data_len > 64 ? can_bytes_to_dlc(64) : can_bytes_to_dlc(data_len);

    if (data_len > 0 && !data) {
        return -EINVAL;
    }

    if (data && data_len > 0) {
        memcpy(frame.data, data, std::min(data_len, can_dlc_to_bytes(frame.dlc)));
    }

    return send(&frame, timeout);
}

int CAN::send_fd_ext(uint32_t id, const uint8_t* data, uint8_t data_len, bool brs, k_timeout_t timeout)
{
    if (current_mode_ != CanMode::FD) {
        return -EINVAL;
    }

    can_frame frame = {};
    frame.id = id;
    frame.flags = CAN_FRAME_FDF | CAN_FRAME_IDE; // CAN FD 扩展帧
    if (brs) {
        frame.flags |= CAN_FRAME_BRS;
    }
    frame.dlc = data_len > 64 ? can_bytes_to_dlc(64) : can_bytes_to_dlc(data_len);

    if (data_len > 0 && !data) {
        return -EINVAL;
    }

    if (data && data_len > 0) {
        memcpy(frame.data, data, std::min(data_len, can_dlc_to_bytes(frame.dlc)));
    }

    return send(&frame, timeout);
}

int CAN::switch_to_normal_can(int bitrate, int sample_point)
{
    if (current_mode_ == CanMode::NORMAL && bitrate_ == bitrate && sample_point_ == sample_point) {
        return 0;
    }

    can_stop(can_dev_);
    k_msleep(10);

    can_timing timing;
    if (can_calc_timing(can_dev_, &timing, bitrate, sample_point) != 0) {
        return -EINVAL;
    }
    if (can_set_timing(can_dev_, &timing) != 0) {
        return -EINVAL;
    }

    if (can_set_mode(can_dev_, CAN_MODE_NORMAL) != 0) {
        return -EINVAL;
    }

    if (can_start(can_dev_) != 0) {
        return -EINVAL;
    }

    current_mode_ = CanMode::NORMAL;
    bitrate_ = bitrate;
    sample_point_ = sample_point;

    return 0;
}

int CAN::switch_to_fdcan(int bitrate, int sample_point, int bitrate_data, int sample_point_data)
{
    if (current_mode_ == CanMode::FD && bitrate_ == bitrate && sample_point_ == sample_point && bitrate_data_ == bitrate_data && sample_point_data_ == sample_point_data) {
        return 0;
    }

    can_stop(can_dev_);
    k_msleep(10);

    can_timing timing;
    if (can_calc_timing(can_dev_, &timing, bitrate, sample_point) != 0) {
        return -EINVAL;
    }
    if (can_set_timing(can_dev_, &timing) != 0) {
        return -EINVAL;
    }

    can_timing timing_data;
    if (can_calc_timing_data(can_dev_, &timing_data, bitrate_data, sample_point_data) != 0) {
        return -EINVAL;
    }
    if (can_set_timing_data(can_dev_, &timing_data) != 0) {
        return -EINVAL;
    }

    if (can_set_mode(can_dev_, CAN_MODE_FD) != 0) {
        return -EINVAL;
    }

    if (can_start(can_dev_) != 0) {
        return -EINVAL;
    }

    current_mode_ = CanMode::FD;
    bitrate_ = bitrate;
    sample_point_ = sample_point;
    bitrate_data_ = bitrate_data;
    sample_point_data_ = sample_point_data;

    return 0;
}

/**
 * @ brief 设置异步发送完成/失败回调 (error: 0=成功, -ETIMEDOUT=超时无ACK), 回调在系统工作队列线程上下文中执行
 */
void CAN::set_tx_done_callback(std::function<void(const can_frame&, int error)> cb)
{
    tx_done_cb_ = cb;
}

/**
 * @brief 设置异步发送无 ACK 超时时间（毫秒），超时后丢弃帧并恢复总线（默认 500ms）
 */
void CAN::set_async_tx_timeout(int timeout_ms)
{
    async_tx_timeout_ms_ = timeout_ms;
}

/**
 * @brief 异步发送CAN帧
 *
 * @param frame 要发送的CAN帧
 * @return 0 成功入队, -EAGAIN TX邮箱满, -ENOMEM 异步上下文池满
 */
int CAN::send_async(const can_frame* frame)
{
    assert_always(can_dev_);
    assert_always(frame);

    k_spinlock_key_t key = k_spin_lock(&async_tx_lock_);

    if (current_mode_ == CanMode::NORMAL && (frame->flags & CAN_FRAME_FDF)) {
        k_spin_unlock(&async_tx_lock_, key);
        return -EINVAL;
    }

    AsyncTxSlot* slot = nullptr;
    for (auto& s : async_tx_slots_) {
        if (!s.in_use) {
            slot = &s;
            break;
        }
    }

    if (!slot) {
        k_spin_unlock(&async_tx_lock_, key);
        return -ENOMEM;
    }

    slot->frame = *frame;
    slot->self = this;
    slot->deadline_uptime_ms = k_uptime_get() + async_tx_timeout_ms_;
    slot->error = 0;
    slot->in_use = true;
    slot->completed = false;
    pending_async_tx_++;

    k_spin_unlock(&async_tx_lock_, key);

    int ret = can_send(can_dev_, &slot->frame, K_NO_WAIT, async_tx_callback, slot);
    if (ret != 0) {
        key = k_spin_lock(&async_tx_lock_);
        slot->in_use = false;
        pending_async_tx_--;
        k_spin_unlock(&async_tx_lock_, key);
        return ret;
    }

    k_work_schedule(&tx_timeout_work_, K_MSEC(async_tx_timeout_ms_));

    return 0;
}

void CAN::async_tx_callback(const struct device* dev, int error, void* user_data)
{
    auto* slot = reinterpret_cast<AsyncTxSlot*>(user_data);
    assert_always(slot && slot->self);

    CAN* self = slot->self;

    k_spinlock_key_t key = k_spin_lock(&self->async_tx_lock_);
    slot->error = error;
    slot->completed = true;
    k_spin_unlock(&self->async_tx_lock_, key);

    k_work_submit(&self->tx_done_work_);
}

void CAN::tx_done_work_handler(struct k_work* work)
{
    CAN* self = CONTAINER_OF(work, CAN, tx_done_work_);

    for (size_t i = 0; i < kMaxAsyncTx; i++) {
        can_frame frame;
        int error;
        bool should_callback = false;

        k_spinlock_key_t key = k_spin_lock(&self->async_tx_lock_);
        auto& slot = self->async_tx_slots_[i];
        if (slot.in_use && slot.completed) {
            frame = slot.frame;
            error = slot.error;
            slot.in_use = false;
            slot.completed = false;
            self->pending_async_tx_--;
            should_callback = true;
        }
        k_spin_unlock(&self->async_tx_lock_, key);

        if (should_callback && self->tx_done_cb_) {
            self->tx_done_cb_(frame, error);
        }
    }
}

void CAN::tx_timeout_work_handler(struct k_work* work)
{
    struct k_work_delayable* dwork = k_work_delayable_from_work(work);
    CAN* self = CONTAINER_OF(dwork, CAN, tx_timeout_work_);

    int64_t now = k_uptime_get();
    bool has_expired = false;

    k_spinlock_key_t key = k_spin_lock(&self->async_tx_lock_);
    for (auto& slot : self->async_tx_slots_) {
        if (slot.in_use && !slot.completed && now >= slot.deadline_uptime_ms) {
            has_expired = true;
            break;
        }
    }
    k_spin_unlock(&self->async_tx_lock_, key);

    if (has_expired) {
        can_stop(self->can_dev_);

        key = k_spin_lock(&self->async_tx_lock_);
        for (auto& slot : self->async_tx_slots_) {
            if (slot.in_use && !slot.completed) {
                slot.error = -ETIMEDOUT;
                slot.completed = true;
            }
        }
        k_spin_unlock(&self->async_tx_lock_, key);

        k_work_submit(&self->tx_done_work_);

        can_start(self->can_dev_);
    }

    key = k_spin_lock(&self->async_tx_lock_);
    bool has_pending = self->pending_async_tx_ > 0;
    k_spin_unlock(&self->async_tx_lock_, key);

    if (has_pending) {
        k_work_schedule(&self->tx_timeout_work_, K_MSEC(50));
    }
}
}
