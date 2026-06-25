#include "imu.hpp"
#include "./ekf.hpp"
#include "algorithm/control/PID/pid.hpp"
#include "bsp/pwm/pwm.hpp"
#include "task_generated.hpp"
#include "utility/user_assert.hpp"
#include "zephyr/drivers/sensor.h"
#include "zephyr/kernel.h"
#include <array>
#include <cmath>

K_SEM_DEFINE(imu_sem_, 0, 1);
K_SEM_DEFINE(imu_update_sem_, 0, 1);

namespace thread::imu {
INS INS::imu_;

void accel_trigger_handler(const struct device* dev,
    const struct sensor_trigger* trig)
{
    ARG_UNUSED(dev);
    ARG_UNUSED(trig);

    INS* imu = INS::handler();
    if (!imu) {
        return;
    }

    INS::AccelFrame accel_frame {};
    INS::TempFrame temp_frame {};

    sensor_sample_fetch(imu->accel_dev_);
    sensor_channel_get(imu->accel_dev_, SENSOR_CHAN_ACCEL_XYZ, accel_frame.data.data());
    sensor_channel_get(imu->accel_dev_, SENSOR_CHAN_DIE_TEMP, &temp_frame.data);

    uint32_t timestamp = k_cycle_get_32();
    accel_frame.timestamp_cycles = timestamp;
    temp_frame.timestamp_cycles = timestamp;

    if (!imu->accel_buffer_.emplace_back(accel_frame)) {
        imu->accel_buffer_.clear();
        imu->accel_buffer_.emplace_back(accel_frame);
    }
    if (!imu->temp_buffer_.emplace_back(temp_frame)) {
        imu->temp_buffer_.clear();
        imu->temp_buffer_.emplace_back(temp_frame);
    }
}

void gyro_trigger_handler(const struct device* dev,
    const struct sensor_trigger* trig)
{
    ARG_UNUSED(dev);
    ARG_UNUSED(trig);

    INS* imu = INS::handler();
    if (!imu) {
        return;
    }

    INS::GyroFrame gyro_frame {};

    sensor_sample_fetch(imu->gyro_dev_);
    sensor_channel_get(imu->gyro_dev_, SENSOR_CHAN_GYRO_XYZ, gyro_frame.data.data());

    uint32_t timestamp = k_cycle_get_32();
    gyro_frame.timestamp_cycles = timestamp;
    gyro_frame.dt_s = 0.0f;
    if (imu->has_gyro_trigger_timestamp_) {
        uint32_t cycle_diff = timestamp - imu->last_gyro_trigger_cycles_;

        uint32_t max_cycles = sys_clock_hw_cycles_per_sec();
        if (cycle_diff > max_cycles) {
            gyro_frame.dt_s = 0.0005f;
        } else {
            gyro_frame.dt_s = (float)k_cyc_to_ns_floor64(cycle_diff) * 1e-9f;
        }
    }
    imu->last_gyro_trigger_cycles_ = timestamp;
    imu->has_gyro_trigger_timestamp_ = true;

    if (!imu->gyro_buffer_.emplace_back(gyro_frame)) {
        imu->gyro_buffer_.pop_front([](auto&&) { });
        if (!imu->gyro_buffer_.emplace_back(gyro_frame)) {
            return;
        }
    }

    k_sem_give(&imu_update_sem_);
}

bool INS::init()
{
    if (!device_is_ready(imu_.accel_dev_)) {
        return false;
    }

    if (!device_is_ready(imu_.gyro_dev_)) {
        return false;
    }

    struct sensor_trigger trig = {
        .type = SENSOR_TRIG_DATA_READY,
        .chan = SENSOR_CHAN_ALL,
    };

    if (sensor_trigger_set(imu_.accel_dev_, &trig, accel_trigger_handler) < 0) {
        return false;
    }

    struct sensor_trigger trig_gyro = {
        .type = SENSOR_TRIG_DATA_READY,
        .chan = SENSOR_CHAN_GYRO_XYZ,
    };

    if (sensor_trigger_set(imu_.gyro_dev_, &trig_gyro, gyro_trigger_handler) < 0) {
        return false;
    }

    return true;
}

void INS::heat(float target_temp)
{
    assert_always(target_temp > heat_recover_temp && target_temp < heat_max_temp);
    float current_temp = temp_;

    if (current_temp > heat_max_temp) {
        pwm_heater_->set_duty_cycle_percent(0.0f);
        if (!stop_heat_flag_) {
            pid_.reset();
            stop_heat_flag_ = true;
        }
    } else if (stop_heat_flag_) {
        pwm_heater_->set_duty_cycle_percent(0.0f);
        if (current_temp < heat_recover_temp) {
            pid_.reset();
            stop_heat_flag_ = false;
        }
    } else {
        float output = pid_.compute(target_temp, current_temp);
        pwm_heater_->set_duty_cycle_percent(output);
    }
}

INS::IMUInfoStatus INS::update_info()
{
    size_t accel_readable = accel_buffer_.readable();
    bool accel_flag = accel_readable > 0;
    if (accel_flag) {
        accel_buffer_.pop_front_multi([this](AccelFrame accel_frame) {
            this->accel_[0] = sensor_value_to_float(&accel_frame.data[0]);
            this->accel_[1] = sensor_value_to_float(&accel_frame.data[1]);
            this->accel_[2] = sensor_value_to_float(&accel_frame.data[2]);
        },
            accel_readable);
    }

    size_t gyro_readable = gyro_buffer_.readable();
    bool gyro_flag = false;
    if (gyro_readable > 0) {
        gyro_buffer_.pop_front([this, &gyro_flag](GyroFrame gyro_frame) {
            this->gyro_[0] = sensor_value_to_float(&gyro_frame.data[0]);
            this->gyro_[1] = sensor_value_to_float(&gyro_frame.data[1]);
            this->gyro_[2] = sensor_value_to_float(&gyro_frame.data[2]);
            this->gyro_dt_ = gyro_frame.dt_s;
            gyro_flag = true;
        });
    }

    size_t temp_readable = temp_buffer_.readable();
    if (temp_readable > 0) {
        temp_buffer_.pop_front_multi([this](TempFrame temp_frame) {
            this->temp_.store(sensor_value_to_float(&temp_frame.data), std::memory_order_release);
        },
            temp_readable);
    }

    if (!accel_flag && !gyro_flag) {
        return IMUInfoStatus::ALL_NO_DATA;
    }
    if (!accel_flag) {
        return IMUInfoStatus::ACCEL_NO_DATA;
    }
    if (!gyro_flag) {
        return IMUInfoStatus::GYRO_NO_DATA;
    }
    return IMUInfoStatus::ALL_HAVE_DATA;
}

bool INS::update(float target_temp)
{
    uint32_t current_thread_cycles = k_cycle_get_32();

    if (imu_step_ != imu_step_last) {
        printk("IMU step: %d -> %d\r\n", static_cast<int>(imu_step_last), static_cast<int>(imu_step_));
        imu_step_last = imu_step_;
        if (imu_step_ == IMUStep::NORMAL) {
            k_sem_give(&imu_sem_);
        }
    }

    heat(target_temp);

    auto res = update_info();

    if (imu_step_ == IMUStep::HEATING) {
        float current_temp = temp_.load(std::memory_order_acquire);
        if (std::abs(current_temp - target_temp) < 5.0f) {
            if (!temp_stable_flag_) {
                temp_stable_flag_ = true;
                temp_stable_start_cycles_ = current_thread_cycles;
            }
            uint32_t stable_duration = current_thread_cycles - temp_stable_start_cycles_;
            float stable_time_s = (float)k_cyc_to_ns_floor64(stable_duration) / 1e9f;

            if (stable_time_s >= 5.0f) {
                imu_step_ = IMUStep::CALIBRATION;
                accel_buffer_.clear();
                gyro_buffer_.clear();
                temp_buffer_.clear();
                temp_stable_flag_ = false;

#if CONFIG_BMI088_CALIBRATION_GYRO
                gyro_bias_.fill(0.0f);
                calibration_count_ = 0;
#endif

#if CONFIG_BMI088_CALIBRATION_GRAVITY
                accel_norm_total_ = 0.0f;
                calibration_acc_sum[0] = 0.0f;
                calibration_acc_sum[1] = 0.0f;
                calibration_acc_sum[2] = 0.0f;
#endif
                return false;
            }
            return false;
        } else {
            temp_stable_flag_ = false;
            return false;
        }
    }

    if (imu_step_ == IMUStep::CALIBRATION) {
#if CONFIG_BMI088_CALIBRATION_GYRO
        if (res != IMUInfoStatus::ALL_HAVE_DATA) {
            return false;
        }

        float gyro_norm = std::sqrt(gyro_[0] * gyro_[0] + gyro_[1] * gyro_[1] + gyro_[2] * gyro_[2]);
        float accel_norm = std::sqrt(accel_[0] * accel_[0] + accel_[1] * accel_[1] + accel_[2] * accel_[2]);

        bool is_static = (gyro_norm < calibration_gyro_static_threshold)
            && (std::abs(accel_norm - LOCAL_GRAVITY) < calibration_accel_dev_threshold);

        if (!is_static) {
            return false;
        }

        calibration_count_++;
        gyro_bias_[0] += gyro_[0];
        gyro_bias_[1] += gyro_[1];
        gyro_bias_[2] += gyro_[2];

#if CONFIG_BMI088_CALIBRATION_GRAVITY
        calibration_acc_sum[0] += accel_[0];
        calibration_acc_sum[1] += accel_[1];
        calibration_acc_sum[2] += accel_[2];
        accel_norm_total_ += accel_norm;
#endif

        if (calibration_count_ < calibration_required_samples) {
            return false;
        }

        gyro_bias_[0] /= calibration_count_;
        gyro_bias_[1] /= calibration_count_;
        gyro_bias_[2] /= calibration_count_;
        printk("bias: %.4f, %.4f, %.4f\r\n",
            static_cast<double>(gyro_bias_[0]),
            static_cast<double>(gyro_bias_[1]),
            static_cast<double>(gyro_bias_[2]));

#if CONFIG_BMI088_CALIBRATION_GRAVITY
        accel_norm_total_ /= calibration_count_;
        float avg_accel[3];
        avg_accel[0] = calibration_acc_sum[0] / calibration_count_;
        avg_accel[1] = calibration_acc_sum[1] / calibration_count_;
        avg_accel[2] = calibration_acc_sum[2] / calibration_count_;

        if (std::abs(accel_norm_total_ - LOCAL_GRAVITY) < calibration_accel_dev_threshold) {
            ekf_.gravity = accel_norm_total_;
        } else {
            ekf_.gravity = LOCAL_GRAVITY;
        }

        ekf_.init_orientation_from_accel(avg_accel);
        printk("accel: %.4f\r\n", static_cast<double>(accel_norm_total_));
#else
        ekf_.gravity = LOCAL_GRAVITY;
        ekf_.init_orientation_from_accel(accel_.data());
#endif

        imu_step_ = IMUStep::NORMAL;
        calibration_count_ = 0;
#else
        ekf_.gravity = LOCAL_GRAVITY;
        imu_step_ = IMUStep::NORMAL;
#endif
    } else if (imu_step_ == IMUStep::NORMAL) {
        switch (res) {
        case IMUInfoStatus::ALL_NO_DATA:
            return false;
        case IMUInfoStatus::ACCEL_NO_DATA: {
            gyro_[0] -= gyro_bias_[0];
            gyro_[1] -= gyro_bias_[1];
            gyro_[2] -= gyro_bias_[2];

            ekf_.run(gyro_.data(), accel_.data(), gyro_dt_, false);
            return true;
        }
        case IMUInfoStatus::GYRO_NO_DATA:
            return false;
        case IMUInfoStatus::ALL_HAVE_DATA: {
            gyro_[0] -= gyro_bias_[0];
            gyro_[1] -= gyro_bias_[1];
            gyro_[2] -= gyro_bias_[2];

            accel_[0] = accel_lpf_[0].update(accel_[0]);
            accel_[1] = accel_lpf_[1].update(accel_[1]);
            accel_[2] = accel_lpf_[2].update(accel_[2]);

            ekf_.run(gyro_.data(), accel_.data(), gyro_dt_, true);
            return true;
        }
        }
    }

    return false;
}
}