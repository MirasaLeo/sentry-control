#pragma once

#ifdef CONFIG_USB_DEVICE_STACK_NEXT

#include <atomic>
#include <bit>
#include <cstddef>
#include <cstdint>

#include "utility/immovable.hpp"
#include "utility/lazy.hpp"
#include "utility/ring_buffer.hpp"
#include "zephyr/device.h"
#include "zephyr/devicetree.h"
#include "zephyr/kernel.h"

struct usbd_context;
struct usbd_msg;

namespace bsp::usb {
#ifndef CONFIG_BSP_USB_CDC_RX_CB_RING_DEPTH
#define CONFIG_BSP_USB_CDC_RX_CB_RING_DEPTH 1024
#endif

constexpr std::size_t CDC_RING_BUF_SIZE = 1024;
constexpr std::size_t CDC_RX_CALLBACK_RING_BUF_SIZE = CONFIG_BSP_USB_CDC_RX_CB_RING_DEPTH;
static_assert(std::has_single_bit(CDC_RX_CALLBACK_RING_BUF_SIZE),
    "CONFIG_BSP_USB_CDC_RX_CB_RING_DEPTH must be power-of-two");

class Cdc : private utility::Immovable {
public:
    using RxTap = void (*)(const uint8_t* data, size_t len, void* user_data);

    struct cdc_cfg {
        bool wait_for_dtr;
        int32_t dtr_timeout_ms;
        uint32_t dtr_poll_interval_ms;
        bool assert_host_ctrl_lines;

        constexpr cdc_cfg(bool wait_for_dtr_ = false,
            int32_t dtr_timeout_ms_ = SYS_FOREVER_MS,
            uint32_t dtr_poll_interval_ms_ = 10,
            bool assert_host_ctrl_lines_ = true)
            : wait_for_dtr(wait_for_dtr_)
            , dtr_timeout_ms(dtr_timeout_ms_)
            , dtr_poll_interval_ms(dtr_poll_interval_ms_)
            , assert_host_ctrl_lines(assert_host_ctrl_lines_)
        {
        }
    };

    using Lazy = utility::Lazy<Cdc, const device*, cdc_cfg>;

    utility::RingBuffer<std::uint8_t, CDC_RING_BUF_SIZE> rx_ring_buf;
    utility::RingBuffer<std::uint8_t, CDC_RX_CALLBACK_RING_BUF_SIZE> rx_callback_ring_buf;
    utility::RingBuffer<std::uint8_t, CDC_RING_BUF_SIZE> tx_ring_buf;

    explicit Cdc(const struct device* dev);
    Cdc(const struct device* dev, cdc_cfg config);

    static void usb_msg_cb(struct usbd_context* ctx, const struct usbd_msg* msg);

    int send(const uint8_t* data, size_t len);
    int print(const char* format, ...);
    std::size_t pop_data(uint8_t* data, size_t len);
    std::size_t peek_data(uint8_t* data, size_t len);
    void set_rx_callback(RxTap callback, void* user_data = nullptr);

    int wait_for_dtr(int32_t timeout_ms = SYS_FOREVER_MS);
    bool is_dtr_ready() const;
    int get_baudrate(uint32_t* baudrate) const;

    inline std::size_t ring_buf_readable_size() const { return rx_ring_buf.readable(); }
    inline const struct device* raw_device() const { return dev_; }

private:
    struct HostCtrlLinesWorkItem {
        struct k_work work { };
        Cdc* owner = nullptr;
    };

    static constexpr std::size_t kFifoChunkSize = 64;

    static int enable_usb_device_once();
    static void irq_callback(const struct device* dev, void* user_data);
    static void host_ctrl_lines_work_handler(struct k_work* work);
    static void rx_callback_work_handler(struct k_work* work);
    static void register_instance(Cdc* cdc);
    static void notify_all_instances_vbus_removed();
    static void notify_instance_control_line_change(const struct device* dev);

    void handle_irq();
    void drain_rx_fifo();
    void flush_tx_fifo();
    void assert_host_ctrl_lines();
    void mark_host_ctrl_lines_disconnected();
    void sync_host_ctrl_lines_state();
    void queue_host_ctrl_lines_sync();
    void restore_rx_irq_if_needed();

    const struct device* dev_ = nullptr;
    uint32_t dtr_poll_interval_ms_ = 10;
    bool assert_host_ctrl_lines_ = true;
    std::atomic<bool> rx_throttled_ = false;
    std::atomic<bool> host_ctrl_lines_asserted_ = false;
    std::atomic<uint32_t> host_ctrl_lines_disconnect_generation_ { 0 };
    std::atomic<RxTap> rx_callback_ { };
    std::atomic<void*> rx_callback_user_data_ { };
    std::atomic<uint32_t> rx_callback_drop_count_ { 0 };
    struct k_mutex tx_mutex_;
    struct k_spinlock rx_callback_lock_;
    struct k_work rx_callback_work_;
    HostCtrlLinesWorkItem host_ctrl_lines_work_;
};
}

#endif