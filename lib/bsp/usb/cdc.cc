#ifdef CONFIG_USB_DEVICE_STACK_NEXT

#include "cdc.hpp"

#include "zephyr/drivers/uart.h"
#include "zephyr/usb/usbd.h"

#include <algorithm>
#include <array>
#include <cerrno>
#include <cstdarg>
#include <cstdio>
#include <limits>

#include "utility/user_assert.hpp"

#ifndef CONFIG_BSP_USB_CDC_RX_CB_WORKQ_STACK_SIZE
#define CONFIG_BSP_USB_CDC_RX_CB_WORKQ_STACK_SIZE 2048
#endif

namespace bsp::usb {
namespace {
    K_THREAD_STACK_DEFINE(cdc_rx_cb_workq_stack, CONFIG_BSP_USB_CDC_RX_CB_WORKQ_STACK_SIZE);
    struct k_work_q cdc_rx_cb_workq;
    K_MUTEX_DEFINE(cdc_rx_cb_workq_init_mutex);
    bool cdc_rx_cb_workq_started = false;

    BUILD_ASSERT(IS_ENABLED(CONFIG_USB_DEVICE_STACK_NEXT),
        "bsp::usb::Cdc requires CONFIG_USB_DEVICE_STACK_NEXT");

    K_MUTEX_DEFINE(usb_enable_mutex);
    K_MUTEX_DEFINE(cdc_instances_mutex);

    bool usb_stack_attempted = false;
    int usb_init_result = -EAGAIN;
    std::array<Cdc*, DT_NUM_INST_STATUS_OKAY(zephyr_cdc_acm_uart)> cdc_instances {};

    static const char* const usbd_blocklist[] = {
        "dfu_dfu",
        nullptr,
    };

    USBD_DEVICE_DEFINE(app_usbd,
        DEVICE_DT_GET(DT_NODELABEL(zephyr_udc0)),
        CONFIG_APP_USBD_VID, CONFIG_APP_USBD_PID);

    USBD_DESC_LANG_DEFINE(app_lang);
    USBD_DESC_MANUFACTURER_DEFINE(app_mfr, CONFIG_APP_USBD_MANUFACTURER);
    USBD_DESC_PRODUCT_DEFINE(app_product, CONFIG_APP_USBD_PRODUCT);
    IF_ENABLED(CONFIG_HWINFO, (USBD_DESC_SERIAL_NUMBER_DEFINE(app_sn);))

    USBD_DESC_CONFIG_DEFINE(app_fs_cfg_desc, "FS Configuration");
    USBD_DESC_CONFIG_DEFINE(app_hs_cfg_desc, "HS Configuration");

    static constexpr uint8_t kUsbAttributes
        = (IS_ENABLED(CONFIG_APP_USBD_SELF_POWERED) ? USB_SCD_SELF_POWERED : 0)
        | (IS_ENABLED(CONFIG_APP_USBD_REMOTE_WAKEUP) ? USB_SCD_REMOTE_WAKEUP : 0);

    USBD_CONFIGURATION_DEFINE(app_fs_config,
        kUsbAttributes,
        CONFIG_APP_USBD_MAX_POWER, &app_fs_cfg_desc);

    USBD_CONFIGURATION_DEFINE(app_hs_config,
        kUsbAttributes,
        CONFIG_APP_USBD_MAX_POWER, &app_hs_cfg_desc);

    void ensure_cdc_rx_cb_workq_started()
    {
        k_mutex_lock(&cdc_rx_cb_workq_init_mutex, K_FOREVER);
        if (!cdc_rx_cb_workq_started) {
            k_work_queue_init(&cdc_rx_cb_workq);
            k_work_queue_start(&cdc_rx_cb_workq,
                cdc_rx_cb_workq_stack,
                K_THREAD_STACK_SIZEOF(cdc_rx_cb_workq_stack),
                K_PRIO_PREEMPT(4),
                nullptr);
            k_thread_name_set(&cdc_rx_cb_workq.thread, "cdc_rx_cb_wq");
            cdc_rx_cb_workq_started = true;
        }
        k_mutex_unlock(&cdc_rx_cb_workq_init_mutex);
    }

    void fix_code_triple(struct usbd_context* ctx, enum usbd_speed speed)
    {
        if (IS_ENABLED(CONFIG_USBD_CDC_ACM_CLASS)
            || IS_ENABLED(CONFIG_USBD_CDC_ECM_CLASS)
            || IS_ENABLED(CONFIG_USBD_CDC_NCM_CLASS)
            || IS_ENABLED(CONFIG_USBD_MIDI2_CLASS)
            || IS_ENABLED(CONFIG_USBD_AUDIO2_CLASS)
            || IS_ENABLED(CONFIG_USBD_VIDEO_CLASS)) {
            usbd_device_set_code_triple(ctx, speed, USB_BCC_MISCELLANEOUS, 0x02, 0x01);
        } else {
            usbd_device_set_code_triple(ctx, speed, 0, 0, 0);
        }
    }

    int init_usbd_context()
    {
        int err = 0;

        err = usbd_add_descriptor(&app_usbd, &app_lang);
        if (err != 0) {
            return err;
        }

        err = usbd_add_descriptor(&app_usbd, &app_mfr);
        if (err != 0) {
            return err;
        }

        err = usbd_add_descriptor(&app_usbd, &app_product);
        if (err != 0) {
            return err;
        }

        IF_ENABLED(CONFIG_HWINFO, (err = usbd_add_descriptor(&app_usbd, &app_sn);))
        if (err != 0) {
            return err;
        }

        if (USBD_SUPPORTS_HIGH_SPEED && usbd_caps_speed(&app_usbd) == USBD_SPEED_HS) {
            err = usbd_add_configuration(&app_usbd, USBD_SPEED_HS, &app_hs_config);
            if (err != 0) {
                return err;
            }

            err = usbd_register_all_classes(&app_usbd, USBD_SPEED_HS, 1, usbd_blocklist);
            if (err != 0) {
                return err;
            }

            fix_code_triple(&app_usbd, USBD_SPEED_HS);
        }

        err = usbd_add_configuration(&app_usbd, USBD_SPEED_FS, &app_fs_config);
        if (err != 0) {
            return err;
        }

        err = usbd_register_all_classes(&app_usbd, USBD_SPEED_FS, 1, usbd_blocklist);
        if (err != 0) {
            return err;
        }

        fix_code_triple(&app_usbd, USBD_SPEED_FS);
        usbd_self_powered(&app_usbd, (kUsbAttributes & USB_SCD_SELF_POWERED) != 0U);

        err = usbd_msg_register_cb(&app_usbd, Cdc::usb_msg_cb);
        if (err != 0) {
            return err;
        }

        err = usbd_init(&app_usbd);
        if (err != 0) {
            return err;
        }

        if (!usbd_can_detect_vbus(&app_usbd)) {
            err = usbd_enable(&app_usbd);
            if (err != 0 && err != -EALREADY) {
                return err;
            }
        }

        return 0;
    }
}

int Cdc::enable_usb_device_once()
{
    k_mutex_lock(&usb_enable_mutex, K_FOREVER);

    if (usb_stack_attempted) {
        k_mutex_unlock(&usb_enable_mutex);
        return usb_init_result;
    }

    usb_stack_attempted = true;
    usb_init_result = init_usbd_context();

    k_mutex_unlock(&usb_enable_mutex);
    return usb_init_result;
}

void Cdc::usb_msg_cb(struct usbd_context* ctx, const struct usbd_msg* msg)
{
    if (msg->type == USBD_MSG_VBUS_READY && usbd_can_detect_vbus(ctx)) {
        (void)usbd_enable(ctx);
    }

    if (msg->type == USBD_MSG_VBUS_REMOVED && usbd_can_detect_vbus(ctx)) {
        (void)usbd_disable(ctx);
        notify_all_instances_vbus_removed();
    }

    if (msg->type == USBD_MSG_CDC_ACM_CONTROL_LINE_STATE && msg->dev != nullptr) {
        notify_instance_control_line_change(msg->dev);
    }
}

Cdc::Cdc(const struct device* dev)
    : Cdc(dev, cdc_cfg())
{
}

Cdc::Cdc(const struct device* dev, cdc_cfg config)
    : dev_(dev)
    , dtr_poll_interval_ms_(std::max<uint32_t>(config.dtr_poll_interval_ms, 1U))
    , assert_host_ctrl_lines_(config.assert_host_ctrl_lines)
{
    ensure_cdc_rx_cb_workq_started();
    k_work_init(&rx_callback_work_, rx_callback_work_handler);
    host_ctrl_lines_work_.owner = this;
    k_work_init(&host_ctrl_lines_work_.work, host_ctrl_lines_work_handler);
    k_mutex_init(&tx_mutex_);

    assert_always(dev_ != nullptr);
    assert_always(device_is_ready(dev_));
    assert_always(enable_usb_device_once() == 0);
    register_instance(this);
    assert_always(uart_irq_callback_user_data_set(dev_, irq_callback, this) == 0);

    if (config.wait_for_dtr) {
        assert_always(wait_for_dtr(config.dtr_timeout_ms) == 0);
    } else if (assert_host_ctrl_lines_ && is_dtr_ready()) {
        assert_host_ctrl_lines();
    }

    uart_irq_rx_enable(dev_);
}

int Cdc::send(const uint8_t* data, size_t len)
{
    if (len == 0) {
        return 0;
    }
    if (data == nullptr) {
        return -EINVAL;
    }

    if (k_mutex_lock(&tx_mutex_, K_MSEC(5)) != 0) {
        return -EBUSY;
    }

    if (tx_ring_buf.writable() < len) {
        k_mutex_unlock(&tx_mutex_);
        return -ENOBUFS;
    }

    tx_ring_buf.emplace_back_array(const_cast<uint8_t*>(data), len);

    k_mutex_unlock(&tx_mutex_);

    uart_irq_tx_enable(dev_);
    return 0;
}

int Cdc::print(const char* format, ...)
{
    char temp_buf[256] = {};

    va_list args;
    va_start(args, format);
    int len = vsnprintf(temp_buf, sizeof(temp_buf), format, args);
    va_end(args);

    if (len <= 0) {
        return -EINVAL;
    }

    if (static_cast<size_t>(len) >= sizeof(temp_buf)) {
        len = static_cast<int>(sizeof(temp_buf) - 1);
    }

    return send(reinterpret_cast<const uint8_t*>(temp_buf), static_cast<size_t>(len));
}

std::size_t Cdc::pop_data(uint8_t* data, size_t len)
{
    if (data == nullptr || len == 0) {
        return 0;
    }

    size_t idx = 0;
    size_t popped = rx_ring_buf.pop_front_multi([&](uint8_t byte) {
        data[idx++] = byte;
    },
        len);

    restore_rx_irq_if_needed();
    return popped;
}

std::size_t Cdc::peek_data(uint8_t* data, size_t len)
{
    if (data == nullptr || len == 0) {
        return 0;
    }

    size_t idx = 0;
    return rx_ring_buf.peek_front_multi([&](uint8_t byte) {
        data[idx++] = byte;
    },
        len);
}

void Cdc::set_rx_callback(RxTap callback, void* user_data)
{
    rx_callback_.store(nullptr, std::memory_order_release);
    rx_callback_user_data_.store(user_data, std::memory_order_relaxed);
    rx_callback_.store(callback, std::memory_order_release);
    restore_rx_irq_if_needed();
}

void Cdc::rx_callback_work_handler(struct k_work* work)
{
    auto* cdc = CONTAINER_OF(work, Cdc, rx_callback_work_);

    while (true) {
        uint8_t callback_buf[kFifoChunkSize] = {};
        size_t callback_len = 0;

        k_spinlock_key_t key = k_spin_lock(&cdc->rx_callback_lock_);
        callback_len = cdc->rx_callback_ring_buf.pop_front_multi([&](uint8_t byte) {
            callback_buf[callback_len++] = byte;
        },
            sizeof(callback_buf));
        k_spin_unlock(&cdc->rx_callback_lock_, key);

        if (callback_len == 0) {
            break;
        }

        auto callback = cdc->rx_callback_.load(std::memory_order_acquire);
        if (callback != nullptr) {
            callback(callback_buf,
                callback_len,
                cdc->rx_callback_user_data_.load(std::memory_order_relaxed));
        }
    }
}

int Cdc::wait_for_dtr(int32_t timeout_ms)
{
    if (timeout_ms < 0 && timeout_ms != SYS_FOREVER_MS) {
        return -EINVAL;
    }

    const int64_t deadline = timeout_ms == SYS_FOREVER_MS
        ? std::numeric_limits<int64_t>::max()
        : (k_uptime_get() + static_cast<int64_t>(timeout_ms));

    while (!is_dtr_ready()) {
        if (timeout_ms != SYS_FOREVER_MS && k_uptime_get() >= deadline) {
            return -ETIMEDOUT;
        }

        k_msleep(dtr_poll_interval_ms_);
    }

    if (assert_host_ctrl_lines_) {
        assert_host_ctrl_lines();
    }

    return 0;
}

bool Cdc::is_dtr_ready() const
{
    uint32_t dtr = 0;
    return uart_line_ctrl_get(dev_, UART_LINE_CTRL_DTR, &dtr) == 0 && dtr != 0U;
}

int Cdc::get_baudrate(uint32_t* baudrate) const
{
    if (baudrate == nullptr) {
        return -EINVAL;
    }

    return uart_line_ctrl_get(dev_, UART_LINE_CTRL_BAUD_RATE, baudrate);
}

void Cdc::host_ctrl_lines_work_handler(struct k_work* work)
{
    auto* work_item = CONTAINER_OF(work, HostCtrlLinesWorkItem, work);
    assert_always(work_item->owner != nullptr);
    work_item->owner->sync_host_ctrl_lines_state();
}

void Cdc::irq_callback(const struct device* dev, void* user_data)
{
    if (user_data == nullptr) {
        return;
    }

    auto* cdc = reinterpret_cast<Cdc*>(user_data);
    if (dev != cdc->dev_) {
        return;
    }

    cdc->handle_irq();
}

void Cdc::handle_irq()
{
    while (true) {
        uart_irq_update(dev_);
        if (!uart_irq_is_pending(dev_)) {
            break;
        }

        if (uart_irq_rx_ready(dev_)) {
            drain_rx_fifo();
        }

        if (uart_irq_tx_ready(dev_)) {
            flush_tx_fifo();
        }
    }
}

void Cdc::drain_rx_fifo()
{
    while (uart_irq_rx_ready(dev_)) {
        uint8_t buffer[kFifoChunkSize];
        auto callback = rx_callback_.load(std::memory_order_acquire);

        if (callback != nullptr) {
            int recv_len = uart_fifo_read(dev_, buffer, sizeof(buffer));
            if (recv_len <= 0) {
                return;
            }

            k_spinlock_key_t key = k_spin_lock(&rx_callback_lock_);
#ifdef CONFIG_BSP_USB_CDC_RX_CB_DROP_STATS
            size_t written = rx_callback_ring_buf.emplace_back_array(
                buffer,
                static_cast<size_t>(recv_len));
            if (written < static_cast<size_t>(recv_len)) {
                rx_callback_drop_count_.fetch_add(
                    static_cast<size_t>(recv_len) - written,
                    std::memory_order_relaxed);
            }
#else
            rx_callback_ring_buf.emplace_back_array(
                buffer,
                static_cast<size_t>(recv_len));
#endif
            k_spin_unlock(&rx_callback_lock_, key);

            (void)k_work_submit_to_queue(&cdc_rx_cb_workq, &rx_callback_work_);
            continue;
        } else {
            size_t len = std::min(rx_ring_buf.writable(), sizeof(buffer));
            if (len == 0) {
                uart_irq_rx_disable(dev_);
                rx_throttled_.store(true, std::memory_order_release);
                return;
            }

            int recv_len = uart_fifo_read(dev_, buffer, len);
            if (recv_len <= 0) {
                return;
            }

            rx_ring_buf.emplace_back_array(buffer, static_cast<size_t>(recv_len));
        }
    }
}

void Cdc::flush_tx_fifo()
{
    while (uart_irq_tx_ready(dev_)) {
        if (tx_ring_buf.readable() == 0) {
            uart_irq_tx_disable(dev_);
            return;
        }

        uint8_t buffer[kFifoChunkSize];
        size_t idx = 0;
        size_t len = tx_ring_buf.peek_front_multi([&](uint8_t byte) {
            buffer[idx++] = byte;
        },
            sizeof(buffer));

        if (len == 0) {
            uart_irq_tx_disable(dev_);
            return;
        }

        int sent = uart_fifo_fill(dev_, buffer, len);
        if (sent <= 0) {
            return;
        }

        tx_ring_buf.pop_front_multi([](uint8_t) { }, static_cast<size_t>(sent));

        if (static_cast<size_t>(sent) < len) {
            return;
        }
    }
}

void Cdc::assert_host_ctrl_lines()
{
    sync_host_ctrl_lines_state();
}

void Cdc::mark_host_ctrl_lines_disconnected()
{
    host_ctrl_lines_disconnect_generation_.fetch_add(1, std::memory_order_acq_rel);
    host_ctrl_lines_asserted_.store(false, std::memory_order_release);

    if (!assert_host_ctrl_lines_) {
        return;
    }

    (void)uart_line_ctrl_set(dev_, UART_LINE_CTRL_DCD, 0);
    (void)uart_line_ctrl_set(dev_, UART_LINE_CTRL_DSR, 0);
}

void Cdc::sync_host_ctrl_lines_state()
{
    if (!assert_host_ctrl_lines_) {
        return;
    }

    if (!is_dtr_ready()) {
        mark_host_ctrl_lines_disconnected();
        return;
    }

    if (host_ctrl_lines_asserted_.load(std::memory_order_acquire)) {
        return;
    }

    const uint32_t disconnect_generation
        = host_ctrl_lines_disconnect_generation_.load(std::memory_order_acquire);

    (void)uart_line_ctrl_set(dev_, UART_LINE_CTRL_DCD, 1);
    (void)uart_line_ctrl_set(dev_, UART_LINE_CTRL_DSR, 1);

    // k_msleep(100);

    if (!is_dtr_ready()) {
        mark_host_ctrl_lines_disconnected();
        return;
    }

    if (disconnect_generation
        != host_ctrl_lines_disconnect_generation_.load(std::memory_order_acquire)) {
        queue_host_ctrl_lines_sync();
        return;
    }

    host_ctrl_lines_asserted_.store(true, std::memory_order_release);
}

void Cdc::queue_host_ctrl_lines_sync()
{
    if (!assert_host_ctrl_lines_) {
        return;
    }

    (void)k_work_submit(&host_ctrl_lines_work_.work);
}

void Cdc::register_instance(Cdc* cdc)
{
    k_mutex_lock(&cdc_instances_mutex, K_FOREVER);

    for (auto*& instance : cdc_instances) {
        if (instance == cdc) {
            k_mutex_unlock(&cdc_instances_mutex);
            return;
        }
    }

    for (auto*& instance : cdc_instances) {
        if (instance == nullptr) {
            instance = cdc;
            k_mutex_unlock(&cdc_instances_mutex);
            return;
        }
    }

    k_mutex_unlock(&cdc_instances_mutex);
    assert_always(false && "Too many CDC instances registered");
}

void Cdc::notify_all_instances_vbus_removed()
{
    std::array<Cdc*, DT_NUM_INST_STATUS_OKAY(zephyr_cdc_acm_uart)> snapshot {};

    k_mutex_lock(&cdc_instances_mutex, K_FOREVER);
    snapshot = cdc_instances;
    k_mutex_unlock(&cdc_instances_mutex);

    for (auto* instance : snapshot) {
        if (instance != nullptr) {
            instance->mark_host_ctrl_lines_disconnected();
        }
    }
}

void Cdc::notify_instance_control_line_change(const struct device* dev)
{
    Cdc* instance = nullptr;

    k_mutex_lock(&cdc_instances_mutex, K_FOREVER);
    for (auto* candidate : cdc_instances) {
        if (candidate != nullptr && candidate->raw_device() == dev) {
            instance = candidate;
            break;
        }
    }
    k_mutex_unlock(&cdc_instances_mutex);

    if (instance == nullptr) {
        return;
    }

    if (instance->is_dtr_ready()) {
        instance->queue_host_ctrl_lines_sync();
        return;
    }

    instance->mark_host_ctrl_lines_disconnected();
}

void Cdc::restore_rx_irq_if_needed()
{
    if (!rx_throttled_.load(std::memory_order_acquire)) {
        return;
    }

    if (rx_callback_.load(std::memory_order_acquire) == nullptr
        && rx_ring_buf.writable() == 0) {
        return;
    }

    if (rx_throttled_.exchange(false, std::memory_order_acq_rel)) {
        uart_irq_rx_enable(dev_);
    }
}
}

#endif
