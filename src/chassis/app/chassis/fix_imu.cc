#include "./fix_imu.hpp"

namespace app::chassis {
ImuCorrector::ImuCorrector(const Eigen::Vector3<float>& lever_arm, float w_o[3], float imu_yaw_degrees)
    : r_(lever_arm)
{
    // 预计算旋转矩阵 (IMU -> Chassis)
    float rad = imu_yaw_degrees * std::numbers::pi_v<float> / 180.0f;
    // 假设是绕 Z 轴旋转
    rot_imu_to_chassis_ << std::cos(rad), -std::sin(rad), 0.0f,
        std::sin(rad), std::cos(rad), 0.0f,
        0.0f, 0.0f, 1.0f;

    for (std::size_t i = 0; i < 3; i++) {
        td_[i].set_param(w_o[i]);
    }
}

void ImuCorrector::set_param(const Eigen::Vector3<float>& lever_arm, float w_o[3], float imu_yaw_degrees)
{
    r_ = lever_arm;
    float rad = imu_yaw_degrees * std::numbers::pi_v<float> / 180.0f;
    rot_imu_to_chassis_ << std::cos(rad), -std::sin(rad), 0.0f,
        std::sin(rad), std::cos(rad), 0.0f,
        0.0f, 0.0f, 1.0f;

    for (std::size_t i = 0; i < 3; i++) {
        td_[i].set_param(w_o[i]);
    }
}

Eigen::Vector3<float> ImuCorrector::correct(const Eigen::Vector3<float>& acc_raw, const Eigen::Vector3<float>& gyro_raw, float dt)
{
    if (dt < 1e-6f) {
        return rot_imu_to_chassis_ * acc_raw;
    }

    // 坐标系对齐
    Eigen::Vector3<float> acc_body = rot_imu_to_chassis_ * acc_raw;
    Eigen::Vector3<float> gyro_body = rot_imu_to_chassis_ * gyro_raw;

    Eigen::Vector3<float> angular_acc_raw;
    for (std::size_t i = 0; i < 3; i++) {
        td_[i].update(gyro_body(i), dt);
        angular_acc_raw(i) = td_[i].getAngularAcc();
        gyro_body(i) = td_[i].getSmoothedOmega();
    }

    // 向心分量 仅依赖瞬时角速度
    Eigen::Vector3<float> acc_centripetal = gyro_body.cross(gyro_body.cross(r_));
    Eigen::Vector3<float> acc_cog = acc_body - acc_centripetal; // 基础修正

    // 切向分量
    Eigen::Vector3<float> acc_tangential = angular_acc_raw.cross(r_);

    // 最终修正
    acc_cog -= acc_tangential;

    return acc_cog;
}

Eigen::Vector3<float> ImuCorrector::correct(const float acc_raw[3], const float gyro_raw[3], float dt)
{
    Eigen::Vector3<float> acc_raw_vec(acc_raw[0], acc_raw[1], acc_raw[2]);
    Eigen::Vector3<float> gyro_raw_vec(gyro_raw[0], gyro_raw[1], gyro_raw[2]);
    return correct(acc_raw_vec, gyro_raw_vec, dt);
}
}