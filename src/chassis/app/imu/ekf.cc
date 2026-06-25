#include "./ekf.hpp"
#include "Eigen/Cholesky"

#include <Eigen/Dense>
#include <algorithm>
#include <cmath>

namespace imu::ekf {

namespace {
    constexpr float MinNormSq = 1e-12f;
    constexpr float MaxRScale = 100.0f;
    constexpr float Half = 0.5f;
    constexpr float RightAngle = 1.5707963f;
}

QuaternionEKF::QuaternionEKF(float p1_weight, float p2_weight, float process_noise_q, float process_noise_w, float measure_noise, float p1_limit, float p2_limit)
    : KF<5, 0, 3, true>()
    , p1_limit_(p1_limit)
    , p2_limit_(p2_limit)
{
    x_.setZero();

    P_ << p1_weight, 0.1f, 0.1f, 0.1f, 0.1f,
        0.1f, p1_weight, 0.1f, 0.1f, 0.1f,
        0.1f, 0.1f, p1_weight, 0.1f, 0.1f,
        0.1f, 0.1f, 0.1f, p2_weight, 0.1f,
        0.1f, 0.1f, 0.1f, 0.1f, p2_weight;

    base_Q_q_ = process_noise_q;
    base_Q_w_ = process_noise_w;
    base_R_ = measure_noise;

    Q_.setZero();
    for (int i = 0; i < 3; i++) {
        Q_(i, i) = base_Q_q_;
    }
    for (int i = 3; i < 5; i++) {
        Q_(i, i) = base_Q_w_;
    }

    R_.setIdentity();
    R_ = R_ * base_R_;

    F_.setIdentity();
    H_.setZero();

    publish_quaternion_state();
}

void QuaternionEKF::init_orientation_from_accel(const float accel[3])
{
    float norm_sq = accel[0] * accel[0] + accel[1] * accel[1] + accel[2] * accel[2];

    float inv_norm = fast_inv_sqrt(std::max(norm_sq, MinNormSq));
    float ax = accel[0] * inv_norm;
    float ay = accel[1] * inv_norm;
    float az = accel[2] * inv_norm;

    float roll = std::atan2(ay, az);
    float pitch = std::atan2(-ax, std::sqrt(ay * ay + az * az));

    float cr = std::cos(roll * 0.5f);
    float sr = std::sin(roll * 0.5f);
    float cp = std::cos(pitch * 0.5f);
    float sp = std::sin(pitch * 0.5f);

    float q0 = cr * cp;
    float q1 = sr * cp;
    float q2 = cr * sp;
    float q3 = -sr * sp;

    quaternion_state_[0] = q0;
    quaternion_state_[1] = q1;
    quaternion_state_[2] = q2;
    quaternion_state_[3] = q3;

    publish_quaternion_state();
}

void QuaternionEKF::get_gravity_direction(float gravity_body[3]) const
{
    const float q0 = quaternion_state_[0];
    const float q1 = quaternion_state_[1];
    const float q2 = quaternion_state_[2];
    const float q3 = quaternion_state_[3];

    gravity_body[0] = 2.0f * (q1 * q3 - q0 * q2);
    gravity_body[1] = 2.0f * (q0 * q1 + q2 * q3);
    gravity_body[2] = q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3;
}

void QuaternionEKF::normalize_quaternion_state()
{
    const float norm_sq = quaternion_state_[0] * quaternion_state_[0]
        + quaternion_state_[1] * quaternion_state_[1]
        + quaternion_state_[2] * quaternion_state_[2]
        + quaternion_state_[3] * quaternion_state_[3];
    const float norm_inv = fast_inv_sqrt(std::max(norm_sq, MinNormSq));

    quaternion_state_[0] *= norm_inv;
    quaternion_state_[1] *= norm_inv;
    quaternion_state_[2] *= norm_inv;
    quaternion_state_[3] *= norm_inv;
}

void QuaternionEKF::inject_error_rotation(const Eigen::Matrix<float, 3, 1>& delta_theta)
{
    const float dq0_raw = 1.0f;
    const float dq1_raw = Half * delta_theta(0, 0);
    const float dq2_raw = Half * delta_theta(1, 0);
    const float dq3_raw = Half * delta_theta(2, 0);

    const float dq_norm_sq = dq0_raw * dq0_raw + dq1_raw * dq1_raw + dq2_raw * dq2_raw + dq3_raw * dq3_raw;
    const float dq_norm_inv = fast_inv_sqrt(std::max(dq_norm_sq, MinNormSq));

    const float dq0 = dq0_raw * dq_norm_inv;
    const float dq1 = dq1_raw * dq_norm_inv;
    const float dq2 = dq2_raw * dq_norm_inv;
    const float dq3 = dq3_raw * dq_norm_inv;

    const float q0 = quaternion_state_[0];
    const float q1 = quaternion_state_[1];
    const float q2 = quaternion_state_[2];
    const float q3 = quaternion_state_[3];

    quaternion_state_[0] = q0 * dq0 - q1 * dq1 - q2 * dq2 - q3 * dq3;
    quaternion_state_[1] = q0 * dq1 + q1 * dq0 + q2 * dq3 - q3 * dq2;
    quaternion_state_[2] = q0 * dq2 - q1 * dq3 + q2 * dq0 + q3 * dq1;
    quaternion_state_[3] = q0 * dq3 + q1 * dq2 - q2 * dq1 + q3 * dq0;

    normalize_quaternion_state();
}

void QuaternionEKF::apply_reset_jacobian(const Eigen::Matrix<float, 3, 1>& delta_theta)
{
    Eigen::Matrix<float, 5, 5> G_reset = Eigen::Matrix<float, 5, 5>::Identity();
    Eigen::Matrix<float, 3, 3> delta_cross;

    delta_cross << 0.0f, -delta_theta(2, 0), delta_theta(1, 0),
        delta_theta(2, 0), 0.0f, -delta_theta(0, 0),
        -delta_theta(1, 0), delta_theta(0, 0), 0.0f;

    G_reset.template block<3, 3>(0, 0).noalias() -= Half * delta_cross;
    P_ = G_reset * P_ * G_reset.transpose();
    P_ = 0.5f * (P_ + P_.transpose());
}

void QuaternionEKF::publish_quaternion_state()
{
    sequence_counter_.fetch_add(1, std::memory_order_release);

    std::atomic_thread_fence(std::memory_order_release);

    for (int i = 0; i < 4; i++) {
        quaternion_atomic_[i].store(quaternion_state_[i], std::memory_order_relaxed);
    }

    std::atomic_thread_fence(std::memory_order_release);

    sequence_counter_.fetch_add(1, std::memory_order_release);
}

void QuaternionEKF::update_F(float gx, float gy, float gz, float dt)
{
    F_.setIdentity();

    F_(0, 1) = gz * dt;
    F_(0, 2) = -gy * dt;
    F_(1, 0) = -gz * dt;
    F_(1, 2) = gx * dt;
    F_(2, 0) = gy * dt;
    F_(2, 1) = -gx * dt;

    F_(0, 3) = -dt;
    F_(1, 4) = -dt;
}

void QuaternionEKF::predict_state(const float gyro[3])
{
    const float q0 = quaternion_state_[0];
    const float q1 = quaternion_state_[1];
    const float q2 = quaternion_state_[2];
    const float q3 = quaternion_state_[3];
    const float bx = x_(3, 0);
    const float by = x_(4, 0);

    float gx = gyro[0] - bx;
    float gy = gyro[1] - by;
    float gz = gyro[2];

    final_gyro_[0].store(gx, std::memory_order_release);
    final_gyro_[1].store(gy, std::memory_order_release);
    final_gyro_[2].store(gz, std::memory_order_release);

    float gyro_norm_sq = gx * gx + gy * gy + gz * gz;
    gyro_norm_ = std::sqrt(std::max(gyro_norm_sq, MinNormSq));

    const float half_dt = Half * dt_;
    float q0_new = q0 + (-q1 * gx - q2 * gy - q3 * gz) * half_dt;
    float q1_new = q1 + (q0 * gx - q3 * gy + q2 * gz) * half_dt;
    float q2_new = q2 + (q3 * gx + q0 * gy - q1 * gz) * half_dt;
    float q3_new = q3 + (-q2 * gx + q1 * gy + q0 * gz) * half_dt;

    quaternion_state_[0] = q0_new;
    quaternion_state_[1] = q1_new;
    quaternion_state_[2] = q2_new;
    quaternion_state_[3] = q3_new;
    normalize_quaternion_state();

    x_(0, 0) = 0.0f;
    x_(1, 0) = 0.0f;
    x_(2, 0) = 0.0f;

    update_F(gx, gy, gz, dt_);

    P_(3, 3) = std::clamp(P_(3, 3), 0.0f, p1_limit_);
    P_(4, 4) = std::clamp(P_(4, 4), 0.0f, p2_limit_);

    Q_.setZero();
    for (int i = 0; i < 3; i++) {
        Q_(i, i) = base_Q_q_ * dt_;
    }
    for (int i = 3; i < 5; i++) {
        Q_(i, i) = base_Q_w_ * dt_;
    }

    this->prior_constraint();
}

void QuaternionEKF::update_H(float gx, float gy, float gz)
{
    H_.setZero();
    H_(0, 1) = -gz;
    H_(0, 2) = gy;
    H_(1, 0) = gz;
    H_(1, 2) = -gx;
    H_(2, 0) = -gy;
    H_(2, 1) = gx;
}

void QuaternionEKF::update_measurement(const float accel[3])
{
    final_accel_[0].store(accel[0], std::memory_order_release);
    final_accel_[1].store(accel[1], std::memory_order_release);
    final_accel_[2].store(accel[2], std::memory_order_release);

    float accel_norm_sq = accel[0] * accel[0] + accel[1] * accel[1] + accel[2] * accel[2];
    float acc_inv_norm = fast_inv_sqrt(std::max(accel_norm_sq, MinNormSq));
    accel_norm_ = 1.0f / acc_inv_norm;

    float ax = accel[0] * acc_inv_norm;
    float ay = accel[1] * acc_inv_norm;
    float az = accel[2] * acc_inv_norm;

    float accel_error = std::abs(accel_norm_ - gravity);
    float adaptive_scale = 1.0f + 3.0f * accel_error + gyro_norm_;
    adaptive_scale = std::clamp(adaptive_scale, 1.0f, MaxRScale);

    if (gyro_norm_ < 0.03f && std::abs(1.f / acc_inv_norm - gravity) < 0.5f) {
        stable_flag_ = true;
    } else {
        stable_flag_ = false;
    }

    R_.setIdentity();
    R_ = R_ * (base_R_ * adaptive_scale);

    MeasVec z;
    z(0, 0) = ax;
    z(1, 0) = ay;
    z(2, 0) = az;

    MeasVec h_x;
    get_gravity_direction(h_x.data());
    update_H(h_x(0, 0), h_x(1, 0), h_x(2, 0));

    std::array<float, 2> orientation_cosine { 0.0f, 0.0f };
    for (uint8_t i = 0; i < 3; i++) {
        if (i < 2) {
            float projected_gravity = std::clamp(std::abs(h_x(i, 0)), 0.0f, 1.0f);
            orientation_cosine[i] = std::acos(projected_gravity);
        }
    }

    y_ = z - h_x;

    auto chi_result = chi_sqrt_test();
    if (chi_result == ChiSqrtResult::INVERSE_FAIL) {
        return;
    }

    Kt_ = llt_solver_cache_.solve(M_.transpose());
    K_.noalias() = Kt_.transpose();

    K_ = K_ * chi_square_rate_;

    for (uint8_t i = 3; i <= 4; i++) {
        for (uint8_t j = 0; j < 3; j++) {
            K_(i, j) *= orientation_cosine[i - 3] / RightAngle;
        }
    }

    x_add_temp_.noalias() = K_ * y_;
    if (chi_square_res_) {
        x_add_temp_(3, 0) = std::clamp(x_add_temp_(3, 0), -1e-2f * dt_, 1e-2f * dt_);
        x_add_temp_(4, 0) = std::clamp(x_add_temp_(4, 0), -1e-2f * dt_, 1e-2f * dt_);
    }

    x_add_temp_(2, 0) = 0.0f;
    const Eigen::Matrix<float, 3, 1> delta_theta_hat = x_add_temp_.template topRows<3>();

    inject_error_rotation(delta_theta_hat);

    x_(3, 0) += x_add_temp_(3, 0);
    x_(4, 0) += x_add_temp_(4, 0);
    x_(0, 0) = 0.0f;
    x_(1, 0) = 0.0f;
    x_(2, 0) = 0.0f;

    if (!skip_update_posterior_constraint_) {
        this->posterior_constraint();
        apply_reset_jacobian(delta_theta_hat);
    }
}

void QuaternionEKF::run(const float gyro[3], const float accel[3], float dt, bool update_flag)
{
    dt_ = dt < 1e-6f ? 1e-6f : dt;

    this->predict_state(gyro);
    if (update_flag) {
        this->update_measurement(accel);
    }

    if (!std::isfinite(x_(3, 0))) {
        x_(3, 0) = 0.0f;
    }
    if (!std::isfinite(x_(4, 0))) {
        x_(4, 0) = 0.0f;
    }

    publish_quaternion_state();
}

QuaternionEKF::ChiSqrtResult QuaternionEKF::chi_sqrt_test()
{
    M_.setZero();
    Eigen::Matrix<float, 3, 3> H_3x3 = H_.template block<3, 3>(0, 0);
    M_.template topRows<3>().noalias() = P_.template block<3, 3>(0, 0) * H_3x3.transpose();
    M_.template bottomRows<2>().noalias() = P_.template block<2, 3>(3, 0) * H_3x3.transpose();
  
    S_ = R_;
    S_.noalias() += H_3x3 * M_.template topRows<3>();

    S_ = 0.5f * (S_ + S_.transpose());
    S_.diagonal().array() += 1e-6f;

    llt_solver_cache_.compute(S_);

    if (llt_solver_cache_.info() != Eigen::Success) {
        chi_square_res_ = false;
        return ChiSqrtResult::INVERSE_FAIL;
    }

    float nis = (y_.transpose() * llt_solver_cache_.solve(y_))(0, 0);
    if (nis < 0.5f * chi_square_threshold) {
        chi_square_res_ = true;
    }

    if (nis > chi_square_threshold && chi_square_res_) {
        if (stable_flag_) {
            chi_square_test_times_++;
        } else {
            chi_square_test_times_ = 0;
        }

        if (chi_square_test_times_ >= 50) {
            chi_square_res_ = false;
            skip_update_posterior_constraint_ = false;
        } else {
            skip_update_posterior_constraint_ = true;
            chi_square_rate_ = 0.0f;
            return ChiSqrtResult::REJECT;
        }
    } else {
        if (nis > 0.1f * chi_square_threshold && chi_square_res_) {
            chi_square_rate_ = (chi_square_threshold - nis) / (0.9f * chi_square_threshold);
            chi_square_rate_ = std::clamp(chi_square_rate_, 0.0f, 1.0f);
        } else {
            chi_square_rate_ = 1.f;
        }

        chi_square_test_times_ = 0;
        skip_update_posterior_constraint_ = false;
    }

    return ChiSqrtResult::ACCEPT;
}
}
