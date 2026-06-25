#pragma once

#include "algorithm/control/PID/pid.hpp"
#include "bsp/pwm/pwm.hpp"
#include "ekf.hpp"
#include "filter/LPF/lpf.hpp"
#include "utility/immovable.hpp"
#include "utility/ring_buffer.hpp"
#include "zephyr/drivers/sensor.h"
#include <array>
#include <atomic>
#include <cmath>
#include <numbers>
#include <sys/types.h>

extern struct k_sem imu_sem_;

void imu_thread_entry(void* p1, void* p2, void* p3);

namespace thread::imu {
void accel_trigger_handler(const struct device* dev, const struct sensor_trigger* trig);
void gyro_trigger_handler(const struct device* dev, const struct sensor_trigger* trig);

constexpr float LOCAL_GRAVITY = 9.7931; // 当地重力加速度

class INS : utility::Immovable {
public:
    enum class IMUInfoStatus {
        ALL_NO_DATA,
        ACCEL_NO_DATA,
        GYRO_NO_DATA,
        ALL_HAVE_DATA
    };
    static constexpr float heat_max_temp = 65.0f;
    static constexpr float heat_recover_temp = 32.0f;
    static constexpr float calibration_gyro_static_threshold = 0.05f; // rad/s
    static constexpr float calibration_accel_dev_threshold = 0.35f; // m/s^2
    static constexpr uint32_t calibration_required_samples = 20000;

    enum class IMUStep {
        HEATING,
        CALIBRATION,
        NORMAL
    };
    IMUStep imu_step_ = IMUStep::HEATING;
    IMUStep imu_step_last = IMUStep::NORMAL;

    static INS* handler()
    {
        if (is_init_.load()) {
            return &imu_;
        } else {
            return nullptr;
        }
    }

    static INS* handler(const struct device* accel_dev, const struct device* gyro_dev, bsp::pwm::PWM* pwm_heater)
    {
        if (is_init_.load()) {
            return &imu_;
        }

        imu_.accel_dev_ = accel_dev;
        imu_.gyro_dev_ = gyro_dev;
        imu_.pwm_heater_ = pwm_heater;
        imu_.accel_lpf_[0].set_param({ 1.929454039488895f, -0.93178349823448126f, 0.002329458745586203f });
        imu_.accel_lpf_[1].set_param({ 1.929454039488895f, -0.93178349823448126f, 0.002329458745586203f });
        imu_.accel_lpf_[2].set_param({ 1.929454039488895f, -0.93178349823448126f, 0.002329458745586203f });

        if (init()) {
            is_init_.store(true);
            return &imu_;
        } else {
            return nullptr;
        }
    }

    void heat(float target_temp);

    bool update(float target_temp);

    IMUInfoStatus update_info();

    inline void get_euler_angles(float euler[3])
    {
        ekf_.get_euler_angles(euler);
    }

    inline void get_quaternion(float q[4])
    {
        ekf_.get_quaternion(q);
    }

    inline void get_temp(float& temperature)
    {
        temperature = temp_.load(std::memory_order_acquire);
    }

    inline void get_gyro(float gyro[3])
    {
        ekf_.get_gyro(gyro);
    }

    inline void get_accel(float accel[3])
    {
        ekf_.get_accel(accel);
    }

    inline bool has_pending_gyro_frame() const
    {
        return gyro_buffer_.readable() > 0;
    }

private:
    struct AccelFrame {
        std::array<struct sensor_value, 3> data;
        uint32_t timestamp_cycles;
    };

    struct GyroFrame {
        std::array<struct sensor_value, 3> data;
        uint32_t timestamp_cycles;
        float dt_s;
    };

    struct TempFrame {
        struct sensor_value data;
        uint32_t timestamp_cycles;
    };

    INS()
        : kCosTiltThreshold(std::cos(6.f * std::numbers::pi_v<float> / 180.f)) { };
    ~INS() = default;

    utility::RingBuffer<AccelFrame, 32> accel_buffer_;
    utility::RingBuffer<GyroFrame, 32> gyro_buffer_;
    utility::RingBuffer<TempFrame, 32> temp_buffer_;

    std::array<float, 3> accel_;
    std::array<float, 3> gyro_;
    std::atomic<float> temp_;

    const struct device* accel_dev_;
    const struct device* gyro_dev_;

    algorithm::control::pid::PID pid_ { 4.5f, 0.0f, 0.0f, 0.0f, 0.0f, 10.0f, algorithm::control::pid::PIDType::POSITION };

    bool stop_heat_flag_ = false;
    bsp::pwm::PWM* pwm_heater_ = nullptr;

    ::imu::ekf::QuaternionEKF ekf_ { 100000.0f, 100.0f, 10.0f, 0.001f, 1e6f, 10000.0f, 10000.0f };

    std::array<float, 3> gyro_bias_ = { 0.0048, -0.0039, 0.0019 };
    std::array<::algorithm::filter::lpf::SimpleLPF2p, 3> accel_lpf_;

    float gyro_dt_ = 0.0f;
    uint32_t last_gyro_trigger_cycles_ = 0;
    bool has_gyro_trigger_timestamp_ = false;

    bool temp_stable_flag_ = false;
    uint32_t temp_stable_start_cycles_ = 0;

    inline static std::atomic<bool> is_init_ { false };

    static INS imu_;
    static bool init();

    friend void accel_trigger_handler(const struct device* dev, const struct sensor_trigger* trig);
    friend void gyro_trigger_handler(const struct device* dev, const struct sensor_trigger* trig);
    friend void ::imu_thread_entry(void* p1, void* p2, void* p3);

#if CONFIG_BMI088_CALIBRATION_GRAVITY
    float accel_norm_total_ = 0;
    float calibration_acc_sum[3] = { 0.0f, 0.0f, 0.0f };
#endif

#if CONFIG_BMI088_CALIBRATION_GYRO
    uint32_t calibration_count_ = 0;
#endif

    const float kCosTiltThreshold;
};
}
