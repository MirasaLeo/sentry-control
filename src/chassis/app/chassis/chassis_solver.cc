#include "./chassis_solver.hpp"

namespace app::chassis {
namespace {
    constexpr float kImuOfflinePredictCovariance = 1e6f;
    constexpr float kBaseProcessNoiseVelocity = 0.05f;
    constexpr float kBaseProcessNoiseOmega = 0.01f;
    constexpr float kMinResidualReference = 1e-3f;

    float clamp01(float value)
    {
        return std::clamp(value, 0.0f, 1.0f);
    }
}

Solver::Solver(Config config)
    : cfg_(config)
{
    Eigen::Vector3<float> lever_arm { cfg_.imu_x_offset, cfg_.imu_y_offset, 0.f };

    imu_corrector_.set_param(lever_arm, cfg_.imu_wo, cfg_.imu_horizontal_shift);

    init_matrix();
}

void Solver::set_config(Config config)
{
    this->cfg_ = config;
    Eigen::Vector3<float> lever_arm { cfg_.imu_x_offset, cfg_.imu_y_offset, 0.f };

    imu_corrector_.set_param(lever_arm, cfg_.imu_wo, cfg_.imu_horizontal_shift);
    init_matrix();
}

void Solver::set_param(Param param)
{
    this->param_ = param;
    init_matrix();
}

void Solver::init_matrix()
{
    const float square_root_2 = std::sqrt(2);
    const float inv_square_root_2 = 1.f / square_root_2;

    this->F_ << 1, 0, 0,
        0, 1, 0,
        0, 0, 1;

    this->B_ << cfg_.dt, 0, 0,
        0, cfg_.dt, 0,
        0, 0, cfg_.dt;

    float L = cfg_.car_L_divide_2;
    this->H_ << -inv_square_root_2 / cfg_.omni_wheel_s, inv_square_root_2 / cfg_.omni_wheel_s, cfg_.car_r / cfg_.omni_wheel_s,
        1 / cfg_.steering_wheel_s, 0, -L / cfg_.steering_wheel_s,
        0, 1 / cfg_.steering_wheel_s, -L / cfg_.steering_wheel_s,
        1 / cfg_.steering_wheel_s, 0, L / cfg_.steering_wheel_s,
        0, 1 / cfg_.steering_wheel_s, -L / cfg_.steering_wheel_s,
        inv_square_root_2 / cfg_.omni_wheel_s, inv_square_root_2 / cfg_.omni_wheel_s, cfg_.car_r / cfg_.omni_wheel_s;

    A_ << -inv_square_root_2 / cfg_.omni_wheel_s, 1 / cfg_.steering_wheel_s, 1 / cfg_.steering_wheel_s, inv_square_root_2 / cfg_.omni_wheel_s,
        inv_square_root_2 / cfg_.omni_wheel_s, 0, 0, inv_square_root_2 / cfg_.omni_wheel_s,
        cfg_.car_r / cfg_.omni_wheel_s, -L / cfg_.steering_wheel_s, L / cfg_.steering_wheel_s, cfg_.car_r / cfg_.omni_wheel_s;

    refresh_weight_inv();

    P_.setIdentity();
    P_ *= 0.1f;

    this->R_.setZero();
    this->R_(0, 0) = param_.base_R_omni;
    this->R_(1, 1) = param_.base_R_swerve;
    this->R_(2, 2) = param_.base_R_swerve;
    this->R_(3, 3) = param_.base_R_swerve;
    this->R_(4, 4) = param_.base_R_swerve;
    this->R_(5, 5) = param_.base_R_omni;

    Q_.setIdentity();
    Q_(0, 0) = kBaseProcessNoiseVelocity; // Vx 过程噪声
    Q_(1, 1) = kBaseProcessNoiseVelocity; // Vy 过程噪声
    Q_(2, 2) = kBaseProcessNoiseOmega; // w 的过程噪声
}

void Solver::update_prediction_noise(float smooth_omega, float smooth_omega_acc)
{
    const float min_confidence = std::clamp(param_.imu_prediction_min_confidence, 1e-3f, 1.0f);
    const float omega_term = std::max(param_.imu_prediction_omega_sensitivity, 0.0f) * smooth_omega * smooth_omega;
    const float omega_acc_term = std::max(param_.imu_prediction_omega_acc_sensitivity, 0.0f) * std::abs(smooth_omega_acc);
    const float confidence = std::clamp(1.0f / (1.0f + omega_term + omega_acc_term), min_confidence, 1.0f);
    const float noise_scale = 1.0f / confidence;

    Q_.setZero();
    Q_(Axis::X, Axis::X) = kBaseProcessNoiseVelocity * noise_scale;
    Q_(Axis::Y, Axis::Y) = kBaseProcessNoiseVelocity * noise_scale;
    Q_(Axis::Z, Axis::Z) = kBaseProcessNoiseOmega;
}

void Solver::refresh_weight_inv()
{
    weight_inv_.setZero();

    const float safe_omni_weight = std::max(param_.omni_weight, 1e-3f);
    const float safe_swerve_weight = std::max(param_.swerve_weight, 1e-3f);

    weight_inv_(0, 0) = gravity_weight_scale_[0] * observation.confidence[0] / safe_omni_weight;
    weight_inv_(1, 1) = gravity_weight_scale_[1] * observation.confidence[1] / safe_swerve_weight;
    weight_inv_(2, 2) = gravity_weight_scale_[2] * observation.confidence[2] / safe_swerve_weight;
    weight_inv_(3, 3) = gravity_weight_scale_[3] * observation.confidence[3] / safe_omni_weight;
}

void Solver::update_dt(float dt)
{
    if (std::abs(dt - cfg_.dt) < 1e-6f)
        return;

    cfg_.dt = dt;

    this->B_ << cfg_.dt, 0, 0,
        0, cfg_.dt, 0,
        0, 0, cfg_.dt;
}

void Solver::update_status(Status status, float dt)
{
    if (dt < 1e-6f) {
        return;
    }

    update_dt(dt);
    this->status_ = status;
}

Solver::ABSVelVec& Solver::update()
{
    float smooth_omega = x_(Axis::Z);
    if (status_.imu_alive) {
        auto acc = imu_corrector_.correct(
            Eigen::Map<const Eigen::Vector3<float>>(status_.imu_acc),
            Eigen::Map<const Eigen::Vector3<float>>(status_.imu_gyro),
            cfg_.dt);

        smooth_omega = imu_corrector_.get_smooth_omega();
        auto smooth_omega_acc = imu_corrector_.get_smooth_omega_acc();

        float acc_x = acc(0) + smooth_omega * x_(1);
        float acc_y = acc(1) - smooth_omega * x_(0);
        u << acc_x, acc_y, smooth_omega_acc;
        update_prediction_noise(smooth_omega, smooth_omega_acc);
    } else {
        u.setZero();
    }

    cos_steering1 = std::cos(status_.rubber_motor_angle[0]);
    sin_steering1 = std::sin(status_.rubber_motor_angle[0]);
    cos_steering2 = std::cos(status_.rubber_motor_angle[1]);
    sin_steering2 = std::sin(status_.rubber_motor_angle[1]);

    float steering_vel[4] = { status_.wheel_motor_vel[1] * cos_steering1, status_.wheel_motor_vel[1] * sin_steering1, status_.wheel_motor_vel[2] * cos_steering2, status_.wheel_motor_vel[2] * sin_steering2 };

    y << status_.wheel_motor_vel[0], steering_vel[0], steering_vel[1], steering_vel[2], steering_vel[3], status_.wheel_motor_vel[3];

    if (status_.imu_alive) {
        this->predict(u);
        this->prior_constraint();
    } else {
        P_.setIdentity();
        P_ *= kImuOfflinePredictCovariance;
    }

    if (status_.motor_alive) {
        const MeasVec predicted_measurement = H_ * x_;
        observe_wheel_confidence(predicted_measurement);
    }

    if (status_.motor_alive && this->update_K()) {
        this->optimal_estimate(y);
        this->posterior_constraint();
    }

    if (status_.imu_alive) {
        this->x_(Axis::Z) = smooth_omega;
    }

    abs_vel(Axis::X) = status_.cos_radz * this->x_(Axis::X) - status_.sin_radz * this->x_(Axis::Y);
    abs_vel(Axis::Y) = status_.sin_radz * this->x_(Axis::X) + status_.cos_radz * this->x_(Axis::Y);
    abs_vel(Axis::Z) = this->x_(Axis::Z);
    abs_vel(Axis::A) = std::sqrt(abs_vel(Axis::X) * abs_vel(Axis::X) + abs_vel(Axis::Y) * abs_vel(Axis::Y));

    return abs_vel;
}

Solver::Cmd& Solver::compute_command(const Eigen::Vector3f& target_vel, const Eigen::Vector3f& target_torque)
{
    if (!status_.motor_alive) {
        std::memset(&motor_target.motor_vel, 0, sizeof(motor_target.motor_vel));
        std::memset(&motor_target.rubber_motor_angle, 0, sizeof(motor_target.rubber_motor_angle));
        std::memset(&motor_target.torque_ff, 0, sizeof(motor_target.torque_ff));

        return motor_target;
    }

    target_norm = std::sqrt(target_vel[Axis::X] * target_vel[Axis::X] + target_vel[Axis::Y] * target_vel[Axis::Y] + target_vel[Axis::Z] * target_vel[Axis::Z]);

    compute_kinematics_command(target_vel);
    compute_dynamics_command(target_torque);
    return motor_target;
}

void Solver::injection_body_gravity_torque(float gravity_torque[2])
{
    body_gravity_torque(X) = gravity_torque[0];
    body_gravity_torque(Y) = gravity_torque[1];
    body_gravity_torque(Z) = 0.f; // 重力引起的力矩只影响平面内的运动，不产生旋转速度的直接影响
}

void Solver::injection_gravity_weight(const float gravity_weight[4])
{
    auto safe_weight = [](float w) {
        return std::clamp(w, 0.05f, 1.0f);
    };

    gravity_weight_scale_[0] = safe_weight(gravity_weight[0]);
    gravity_weight_scale_[1] = safe_weight(gravity_weight[1]);
    gravity_weight_scale_[2] = safe_weight(gravity_weight[2]);
    gravity_weight_scale_[3] = safe_weight(gravity_weight[3]);

    refresh_weight_inv();
}

void Solver::compute_kinematics_command(const Eigen::Vector3f& target)
{
    constexpr float PI = std::numbers::pi_v<float>;
    constexpr float pi_over_4 = PI / 4.f;

    target_vel(Axis::X) = status_.cos_radz * target(Axis::X) + status_.sin_radz * target(Axis::Y);
    target_vel(Axis::Y) = -status_.sin_radz * target(Axis::X) + status_.cos_radz * target(Axis::Y);
    target_vel(Axis::Z) = target(Axis::Z);

    is_locked_mode = false;

    if (target_norm < param_.lock_target_threshold && abs_vel(Axis::A) < param_.lock_speed_threshold) {
        lock_timer_ += cfg_.dt;
        if (lock_timer_ >= param_.lock_delay_seconds) {
            is_locked_mode = true;
            lock_timer_ = param_.lock_delay_seconds;
        }
    } else {
        lock_timer_ = 0.0f;
        is_locked_mode = false;
    }

    if (is_locked_mode) {
        // 驻车模式
        std::memset(motor_target.motor_vel, 0, sizeof(motor_target.motor_vel));

        motor_target.rubber_motor_angle[0] = pi_over_4;
        motor_target.rubber_motor_angle[1] = -pi_over_4;

        optimize_swerve(&motor_target.rubber_motor_angle[0], &motor_target.motor_vel[1], status_.rubber_motor_angle[0]);
        optimize_swerve(&motor_target.rubber_motor_angle[1], &motor_target.motor_vel[2], status_.rubber_motor_angle[1]);
        return;
    }

    target_temp.noalias() = this->H_ * target_vel;

    motor_target.motor_vel[0] = target_temp(0);
    motor_target.motor_vel[1] = std::sqrt(target_temp(1) * target_temp(1) + target_temp(2) * target_temp(2));
    motor_target.motor_vel[2] = std::sqrt(target_temp(3) * target_temp(3) + target_temp(4) * target_temp(4));
    motor_target.motor_vel[3] = target_temp(5);

    motor_target.rubber_motor_angle[0] = std::atan2(target_temp(2), target_temp(1));
    motor_target.rubber_motor_angle[1] = std::atan2(target_temp(4), target_temp(3));

    for (std::size_t i = 1; i <= 2; ++i) {
        if (std::abs(motor_target.motor_vel[i]) < 0.01f) {
            motor_target.rubber_motor_angle[i - 1] = rubber_temp_.rubber_motor_angle[i - 1];
        } else {
            rubber_temp_.rubber_motor_angle[i - 1] = motor_target.rubber_motor_angle[i - 1];
        }
    }

    optimize_swerve(&motor_target.rubber_motor_angle[0], &motor_target.motor_vel[1], status_.rubber_motor_angle[0]);
    optimize_swerve(&motor_target.rubber_motor_angle[1], &motor_target.motor_vel[2], status_.rubber_motor_angle[1]);
    desaturate_wheel_speeds();
}

void Solver::compute_dynamics_command(const Eigen::Vector3f& target)
{
    if (is_locked_mode) {
        target_torque.setZero();
        std::memset(motor_target.torque_ff, 0, sizeof(motor_target.torque_ff));
        return;
    }

    target_torque(X) = status_.cos_radz * target(X) + status_.sin_radz * target(Y);
    target_torque(Y) = -status_.sin_radz * target(X) + status_.cos_radz * target(Y);
    target_torque(Z) = target(Z);

    target_torque += body_gravity_torque;

    A_(0, 1) = cos_steering1 / cfg_.steering_wheel_s;
    A_(0, 2) = cos_steering2 / cfg_.steering_wheel_s;
    A_(1, 1) = sin_steering1 / cfg_.steering_wheel_s;
    A_(1, 2) = sin_steering2 / cfg_.steering_wheel_s;
    A_(2, 1) = -cfg_.car_L_divide_2 * (cos_steering1 + sin_steering1) / cfg_.steering_wheel_s;
    A_(2, 2) = cfg_.car_L_divide_2 * (cos_steering2 - sin_steering2) / cfg_.steering_wheel_s;

    Eigen::Matrix<float, 4, 3> A_T_W_inv = weight_inv_ * A_.transpose();
    Eigen::Matrix3f A_A_T = A_ * A_T_W_inv;

    auto ldlt_solver = A_A_T.ldlt();
    if (ldlt_solver.info() != Eigen::Success) [[unlikely]] {
        std::memset(motor_target.torque_ff, 0, sizeof(motor_target.torque_ff));
        return;
    }

    Eigen::Vector3f f_intermediate = ldlt_solver.solve(target_torque);
    Eigen::Vector4f f_wheel = A_T_W_inv * f_intermediate;

    for (std::size_t i = 0; i < 4; i++) {
        motor_target.torque_ff[i] = f_wheel(i);
    }
}

void Solver::optimize_swerve(float* target_angle, float* target_speed, float current_angle)
{
    constexpr float PI = std::numbers::pi_v<float>;
    constexpr float PI2 = 2.0f * std::numbers::pi_v<float>;
    constexpr float HALF_PI = std::numbers::pi_v<float> / 2.f;

    float err = std::remainder(*target_angle - current_angle, PI2);

    if (err > HALF_PI) {
        err -= PI;
        *target_speed = -*target_speed;
    } else if (err < -HALF_PI) {
        err += PI;
        *target_speed = -*target_speed;
    }

    *target_angle = current_angle + err;
}

void Solver::desaturate_wheel_speeds()
{
    float attenuation_gain[2] = { 1.0f, 1.0f };
    for (std::size_t i = 0; i < 2; ++i) {
        float delta_angle = motor_target.rubber_motor_angle[i] - status_.rubber_motor_angle[i];
        attenuation_gain[i] = fit_cos3_attenuation(delta_angle);
    }

    float min_gain = std::min(attenuation_gain[0], attenuation_gain[1]);

    for (auto& speed : motor_target.motor_vel) {
        speed *= min_gain;
    }
}

void Solver::observe_wheel_confidence(const MeasVec& predicted_measurement)
{
    const float residual_deadband = std::max(param_.wheel_residual_deadband, 0.0f);
    const float residual_range = std::max(param_.wheel_residual_threshold - residual_deadband, 1e-3f);
    const float inv_residual_range = 1.0f / residual_range;
    const float reference_speed = std::max(param_.wheel_residual_reference_speed, kMinResidualReference);

    std::array<float, 4> relative_residual = { };
    std::array<float, 4> reference = { };

    reference[0] = std::max(std::abs(predicted_measurement(0)), reference_speed);
    reference[1] = std::max(std::sqrt(predicted_measurement(1) * predicted_measurement(1) + predicted_measurement(2) * predicted_measurement(2)), reference_speed);
    reference[2] = std::max(std::sqrt(predicted_measurement(3) * predicted_measurement(3) + predicted_measurement(4) * predicted_measurement(4)), reference_speed);
    reference[3] = std::max(std::abs(predicted_measurement(5)), reference_speed);

    relative_residual[0] = std::abs(y(0) - predicted_measurement(0)) / reference[0];
    relative_residual[1] = std::sqrt(
                               (y(1) - predicted_measurement(1)) * (y(1) - predicted_measurement(1))
                               + (y(2) - predicted_measurement(2)) * (y(2) - predicted_measurement(2)))
        / reference[1];
    relative_residual[2] = std::sqrt(
                               (y(3) - predicted_measurement(3)) * (y(3) - predicted_measurement(3))
                               + (y(4) - predicted_measurement(4)) * (y(4) - predicted_measurement(4)))
        / reference[2];
    relative_residual[3] = std::abs(y(5) - predicted_measurement(5)) / reference[3];

    const float residual_baseline = *std::min_element(relative_residual.begin(), relative_residual.end());

    for (std::size_t i = 0; i < observation.confidence.size(); ++i) {
        bool is_omni = (i == 0 || i == 3);
        const float min_conf = is_omni ? std::clamp(param_.omni_confidence_min, 1e-3f, 1.0f) : std::clamp(param_.swerve_confidence_min, 1e-3f, 1.0f);
        float excess_residual = std::max(relative_residual[i] - residual_baseline - residual_deadband, 0.0f);
        float slip_indicator = clamp01(excess_residual * inv_residual_range);

        if (is_omni) {
            slip_indicator = clamp01(slip_indicator * param_.omni_slip_sensitivity);
        }

        observation.confidence[i] = 1.0f - (1.0f - min_conf) * slip_indicator;
    }

    observation.mean_confidence = 1.0f;
    for (float confidence : observation.confidence) {
        observation.mean_confidence *= confidence;
    }

    constexpr float min_conf_divisor = 1e-6f;
    const float inv_conf_0_safe = 1.f / std::max(observation.confidence[0], min_conf_divisor);
    const float inv_conf_1_safe = 1.f / std::max(observation.confidence[1], min_conf_divisor);
    const float inv_conf_2_safe = 1.f / std::max(observation.confidence[2], min_conf_divisor);
    const float inv_conf_3_safe = 1.f / std::max(observation.confidence[3], min_conf_divisor);

    this->R_(0, 0) = param_.base_R_omni * inv_conf_0_safe;

    this->R_(1, 1) = param_.base_R_swerve * inv_conf_1_safe;
    this->R_(2, 2) = param_.base_R_swerve * inv_conf_1_safe;

    this->R_(3, 3) = param_.base_R_swerve * inv_conf_2_safe;
    this->R_(4, 4) = param_.base_R_swerve * inv_conf_2_safe;

    this->R_(5, 5) = param_.base_R_omni * inv_conf_3_safe;

    refresh_weight_inv();
}
}
