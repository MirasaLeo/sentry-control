#pragma once

#include <Eigen/Core>
#include <Eigen/Dense>
#include <cmath>

namespace app::chassis {

class ImuCorrector {
public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
    ImuCorrector() = default;

    ImuCorrector(const Eigen::Vector3<float>& lever_arm, float w_o[3], float imu_yaw_degrees = 0.0f);

    void set_param(const Eigen::Vector3<float>& lever_arm, float w_o[3], float imu_yaw_degrees = 0.0f);

    /**
     * @brief 修正 IMU 数据到底盘中心
     * @param acc_raw  IMU 原始加速度 (IMU坐标系)
     * @param gyro_raw IMU 原始角速度 (IMU坐标系)
     * @param dt       时间间隔 (s)
     * @return Eigen::Vector3<float> 修正到底盘重心的加速度 (底盘坐标系)
     */
    Eigen::Vector3<float> correct(const Eigen::Vector3<float>& acc_raw, const Eigen::Vector3<float>& gyro_raw, float dt);
    Eigen::Vector3<float> correct(const float acc_raw[3], const float gyro_raw[3], float dt);

    float get_smooth_omega() const
    {
        return td_[2].getSmoothedOmega();
    }

    float get_smooth_omega_acc() const
    {
        return td_[2].getAngularAcc();
    }

private:
    class IMUDifferentiator {
    private:
        float z1 = 0.0f;
        float z2 = 0.0f;

        float beta1;
        float beta2;

    public:
        IMUDifferentiator() = default;
        IMUDifferentiator(float w_o)
        {
            beta1 = 2.0f * w_o;
            beta2 = w_o * w_o;
        }

        void set_param(float w_o)
        {
            beta1 = 2.0f * w_o;
            beta2 = w_o * w_o;
        }

        void update(float gyro_raw, float dt)
        {
            float e = z1 - gyro_raw;

            z1 += (z2 - beta1 * e) * dt;
            z2 += (-beta2 * e) * dt;
        }

        float getSmoothedOmega() const { return z1; }

        float getAngularAcc() const { return z2; }
    } td_[3];

    Eigen::Vector3<float> r_ = Eigen::Vector3<float>::Zero(); // 杆臂向量 (底盘系)
    Eigen::Matrix3<float> rot_imu_to_chassis_; // 旋转矩阵缓存
};

} // namespace app::chassis
