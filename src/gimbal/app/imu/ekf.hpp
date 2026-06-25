#pragma once

#include "Eigen/Core"
#include "algorithm/filter/KF/kf.hpp"

#include <array>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <numbers>

namespace imu::ekf {
class QuaternionEKF : public ::algorithm::filter::kf::KF<5, 0, 3, true> {
public:
    QuaternionEKF() = delete;
    float gravity = 9.7913f;

    /**
     * @brief 初始化参数
     * @param process_noise_q  四元数过程噪声
     * @param process_noise_w  零偏过程噪声
     * @param measure_noise    加速度计测量噪声
     */
    QuaternionEKF(float p1_weight, float p2_weight, float process_noise_q, float process_noise_w, float measure_noise, float p1_limit = 10000, float p2_limit = 10000);

    /**
     * @brief 快速平方根倒数
     */
    static inline float fast_inv_sqrt(float x)
    {
#if CONFIG_USER_FAST_INV_SQRT_FLAG
        float halfx = 0.5f * x;
        float y = x;
        int32_t i;
        memcpy(&i, &y, sizeof(float));
        i = 0x5f375a86 - (i >> 1);
        memcpy(&y, &i, sizeof(float));
        y = y * (1.5f - (halfx * y * y));
        y = y * (1.5f - (halfx * y * y));
        return y;
#else
        return 1.0f / std::sqrt(x);
#endif
    }

    /**
     * @brief 利用加速度矢量初始化四元数 (Assume Yaw=0)
     * @param accel 平均加速度向量 [m/s^2]
     */
    void init_orientation_from_accel(const float accel[3]);

    /**
     * @brief 预测
     * @param gyro 陀螺仪数据 [rad/s]
     * @param dt   时间间隔 [s]
     */
    void predict_state(const float gyro[3]);

    /**
     * @brief 量测更新
     * @param accel 加速度计数据 [m/s^2]
     */
    void update_measurement(const float accel[3]);

    /**
     * @brief ekf运行
     * @param gyro 角速度 [rad/s]
     * @param accel 加速度 [m/s^2]
     * @param dt 运行周期 [s]
     * @param update_flag 是否进行量测更新
     */
    void run(const float gyro[3], const float accel[3], float dt, bool update_flag);

    /**
     * @brief 获取欧拉角 (Rad)
     */
    inline void get_euler_angles(float euler[3])
    {
        float q[4];
        unsigned int seq;
        do {
            seq = sequence_counter_.load(std::memory_order_acquire);

            q[0] = quaternion_atomic_[0].load(std::memory_order_relaxed);
            q[1] = quaternion_atomic_[1].load(std::memory_order_relaxed);
            q[2] = quaternion_atomic_[2].load(std::memory_order_relaxed);
            q[3] = quaternion_atomic_[3].load(std::memory_order_relaxed);
        } while ((seq & 1) || seq != sequence_counter_.load(std::memory_order_acquire));

        constexpr float PI_2 = std::numbers::pi_v<float> / 2.0f;

        // Roll
        euler[0] = atan2f(2.0f * (q[0] * q[1] + q[2] * q[3]), 1.0f - 2.0f * (q[1] * q[1] + q[2] * q[2]));
        // Pitch
        float sinp = 2.0f * (q[0] * q[2] - q[3] * q[1]);
        if (std::abs(sinp) >= 1.0f)
            euler[1] = copysignf(PI_2, sinp);
        else
            euler[1] = asinf(sinp);
        // Yaw
        euler[2] = atan2f(2.0f * (q[0] * q[3] + q[1] * q[2]), 1.0f - 2.0f * (q[2] * q[2] + q[3] * q[3]));
    }

    inline void get_quaternion(float q[4])
    {
        unsigned int seq;
        do {
            seq = sequence_counter_.load(std::memory_order_acquire);

            std::atomic_thread_fence(std::memory_order_acquire);

            for (int i = 0; i < 4; i++) {
                q[i] = quaternion_atomic_[i].load(std::memory_order_relaxed);
            }

            // 确保读取操作不会被重排到下一次校验之后
            std::atomic_thread_fence(std::memory_order_release);
        } while ((seq & 1) || seq != sequence_counter_.load(std::memory_order_relaxed));
    }

    inline void get_gyro(float gyro[3])
    {
        gyro[0] = final_gyro_[0].load(std::memory_order_acquire);
        gyro[1] = final_gyro_[1].load(std::memory_order_acquire);
        gyro[2] = final_gyro_[2].load(std::memory_order_acquire);
    }

    inline void get_accel(float accel[3])
    {
        accel[0] = final_accel_[0].load(std::memory_order_acquire);
        accel[1] = final_accel_[1].load(std::memory_order_acquire);
        accel[2] = final_accel_[2].load(std::memory_order_acquire);
    }

private:
    enum class ChiSqrtResult {
        INVERSE_FAIL,
        ACCEPT,
        REJECT
    };

    ChiSqrtResult chi_sqrt_test();

    inline void update_F(float gx, float gy, float gz, float dt);
    inline void update_H(float gx, float gy, float gz);
    inline void get_gravity_direction(float gravity_body[3]) const;
    inline void normalize_quaternion_state();
    void inject_error_rotation(const Eigen::Matrix<float, 3, 1>& delta_theta);
    void apply_reset_jacobian(const Eigen::Matrix<float, 3, 1>& delta_theta);
    inline void publish_quaternion_state();

    float base_Q_q_ = 0.0f;
    float base_Q_w_ = 0.0f;
    float base_R_ = 0.0f;

    float dt_ = 0.001f;
    float gyro_norm_ = 0.0f;
    float accel_norm_ = 0.0f;
    float p1_limit_;
    float p2_limit_;

    bool stable_flag_ = false;
    float chi_square_rate_ = 1.0f;
    bool chi_square_res_ = false;

    float chi_square_threshold = 1e-8f;
    uint8_t chi_square_test_times_ = 0;
    bool skip_update_posterior_constraint_ = false;

    MeasVec y_;
    Eigen::Matrix<float, 3, 3> innovation_covariance_;
    Eigen::Matrix<float, 3, 3> nis_matrix_;
    Eigen::LLT<Eigen::Matrix<float, 3, 3>> llt_solver_cache_;

    std::array<float, 4> quaternion_state_ { 1.0f, 0.0f, 0.0f, 0.0f };
    std::array<std::atomic<float>, 4> quaternion_atomic_;
    std::array<std::atomic<float>, 3> final_gyro_;
    std::array<std::atomic<float>, 3> final_accel_;
    std::atomic<unsigned int> sequence_counter_ { 0 };
};
};
