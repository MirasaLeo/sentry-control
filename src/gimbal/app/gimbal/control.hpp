#pragma once

#include "algorithm/control/PID/pid.hpp"
#include "algorithm/control/forward_feedback/forward_feedback.hpp"
#include <Eigen/Core>
#include <algorithm>
#include <cmath>
#include <cstdint>

#if defined(LQR_CTRL)
#include "./lqr_gaim.hpp"
#include "observer/LESO/leso.hpp"
#include <array>
#include <numbers>
#endif

namespace app::gimbal {
class GimbalAlgorithm {
public:
    struct {
        algorithm::control::pid::PID pid_[2];
        algorithm::control::forward_feedback::ForwardFeedback ff_;
        float output_ = 0.0f;
    } control_;

    GimbalAlgorithm() = default;
    GimbalAlgorithm(algorithm::control::pid::PID pid_position, algorithm::control::pid::PID pid_velocity,
        algorithm::control::forward_feedback::ForwardFeedback ff_position);

    void set_pid_params(float pos_p, float pos_i, float pos_d, float pos_max_integrator, float pos_max_output, float pos_error_deadband,
        float vel_p, float vel_i, float vel_d, float vel_max_integrator, float vel_max_output, float vel_error_deadband);

    void set_ff_params(float pos_kff);

    float out() const;
    void algorithm_compute(float pos_target, float pos_feedback, float vel_feedback, float vel_ff = 0.0f, float acc_ff = 0.0f);
    void reset();
};

class MpcExtrapolator {
public:
    struct Config {
        float max_extrapolate_time_ = 0.05f; // 最大外推时间 100ms
        float decay_factor_ = 0.95f; // 速度衰减系数 (每毫秒衰减5%)
        float max_velocity_ = 13.0f; // 机械极限速度 (rad/s)

        bool enable_position_limit_ = true; // 是否启用位置限制
        float max_position_ = 3.14f; // 机械极限正限位 (rad)
        float min_position_ = -3.14f; // 机械极限负限位 (rad)
        float loop_dt_ = 0.001f; // 1000Hz

        bool enable_acc_ = true;
    };

    struct OutputTarget {
        float p = 0.0f;
        float v = 0.0f;
        float a = 0.0f;
    };

    MpcExtrapolator() = default;

    void set_param(const Config& config)
    {
        config_ = config;
        reset();
    }

    void update_mpc_reference(float p_k, float v_k, float a_k, uint32_t current_timestamp_ms)
    {
        last_mpc_p_ = p_k;
        last_mpc_v_ = v_k;
        last_mpc_a_ = a_k;
        last_timestamp_ms_ = current_timestamp_ms;
        is_valid_ = true;
    }

    OutputTarget compute(uint32_t current_timestamp_ms, float actual_position)
    {
        if (!is_valid_) {
            target_.p = actual_position;
            target_.v = 0.0f;
            target_.a = 0.0f;
            return target_;
        }

        uint32_t delta_ms = current_timestamp_ms - last_timestamp_ms_;
        float delta_t = static_cast<float>(delta_ms) * 0.001f;

        if (delta_t <= config_.max_extrapolate_time_) {
            if (config_.enable_acc_) {
                target_.p = last_mpc_p_ + last_mpc_v_ * delta_t + 0.5f * last_mpc_a_ * delta_t * delta_t;
                target_.v = last_mpc_v_ + last_mpc_a_ * delta_t;
                target_.a = last_mpc_a_;
            } else {
                target_.p = last_mpc_p_ + last_mpc_v_ * delta_t;
                target_.v = last_mpc_v_;
                target_.a = last_mpc_a_;
            }
        }

        target_.v = std::clamp(target_.v, -config_.max_velocity_, config_.max_velocity_);

        if (config_.enable_position_limit_)
            target_.p = std::clamp(target_.p, config_.min_position_, config_.max_position_);

        return target_;
    }

    void reset()
    {
        is_valid_ = false;
        target_ = OutputTarget {};
    }

    bool is_valid_ = false;

private:
    Config config_;
    OutputTarget target_;

    float last_mpc_p_ = 0.0f;
    float last_mpc_v_ = 0.0f;
    float last_mpc_a_ = 0.0f;
    uint32_t last_timestamp_ms_ = 0;
};

#if defined(LQR_CTRL)
class GimbalLQR {
public:
    using StateVec = Eigen::Vector<float, 6>;
    using InputVec = Eigen::Vector<float, 3>;
    using GainMat = Eigen::Matrix<float, 3, 6, Eigen::RowMajor>;

    enum class TotalAxis {
        Yaw = 0,
        BigYaw,
        Pitch
    };

    enum class AbsAxis {
        Yaw = 0,
        Pitch
    };

    inline std::size_t get_axis(TotalAxis axis)
    {
        return static_cast<std::size_t>(axis);
    }

    inline std::size_t get_axis(AbsAxis axis)
    {
        return static_cast<std::size_t>(axis);
    }

    struct Status {
        // 依次为小yaw的绝对角度 小yaw编码器的相对角度 pitch的绝对角度
        float angle[3] = {};
        // 依次为小yaw的绝对速度 小yaw编码器的相对速度 pitch的绝对速度
        float speed[3] = {};
    };

    struct Cmd {
        float cmd[3] = {};
    };

    struct Limit {
        float yaw_limit;
        float big_yaw_limit;
        float pitch_limit;
    };

    GimbalLQR()
    {
        init_K();
    }

    void set_limit(float yaw_limit,
        float big_yaw_limit,
        float pitch_limit)
    {
        limit_.yaw_limit = yaw_limit;
        limit_.big_yaw_limit = big_yaw_limit;
        limit_.pitch_limit = pitch_limit;
    }

    void injection_feedforward(float yaw, float big_yaw, float pitch)
    {
        extern_u_ff_(get_axis(TotalAxis::Yaw)) = yaw;
        extern_u_ff_(get_axis(TotalAxis::BigYaw)) = big_yaw;
        extern_u_ff_(get_axis(TotalAxis::Pitch)) = pitch;
    }

    void update_status(const Status& status, float dt = 0.001f)
    {
        this->status_ = status;

        if (dt > 1e-6f) {
            dt_ = dt;
        }

        float u_nom_rel = -last_cmd_.cmd[get_axis(TotalAxis::BigYaw)] + (1.0f + b0_small_ / b0_big_) * last_cmd_.cmd[get_axis(TotalAxis::Yaw)];
        motor_leso_.update(status_.angle[get_axis(TotalAxis::BigYaw)], u_nom_rel, dt_);

        float u_nom_abs = last_cmd_.cmd[get_axis(TotalAxis::Yaw)];

        gyro_leso_[get_axis(AbsAxis::Yaw)].update(status_.speed[get_axis(TotalAxis::Yaw)], u_nom_abs, dt_);

        float u_nom_pitch = last_cmd_.cmd[get_axis(TotalAxis::Pitch)];
        gyro_leso_[get_axis(AbsAxis::Pitch)].update(status_.speed[get_axis(TotalAxis::Pitch)], u_nom_pitch, dt_);

        float big_yaw_abs_angle = std::abs(this->status_.angle[get_axis(TotalAxis::BigYaw)]);
        if (use_big_yaw_quick_K_) {
            if (big_yaw_abs_angle < yaw_quick_exit_limit_rad) {
                use_big_yaw_quick_K_ = false;
            }
        } else {
            if (big_yaw_abs_angle > yaw_quick_enter_limit_rad) {
                use_big_yaw_quick_K_ = true;
            }
        }
    }

    void on_mpc_packet_received(float p_k[2], float v_k[2], float a_k[2], uint32_t timestamp_ms)
    {
        use_direct_targets_ = false;
        for (std::size_t i = 0; i < 2; i++) {
            extrapolator_[i].update_mpc_reference(p_k[i], v_k[i], a_k[i], timestamp_ms);
        }
    }

    void set_direct_targets(const MpcExtrapolator::OutputTarget& yaw_target, const MpcExtrapolator::OutputTarget& pitch_target)
    {
        target_[get_axis(AbsAxis::Yaw)] = yaw_target;
        target_[get_axis(AbsAxis::Pitch)] = pitch_target;
        use_direct_targets_ = true;
    }

    void clear_direct_targets()
    {
        use_direct_targets_ = false;
    }

    const Cmd& run_control_loop(uint32_t current_timestamp_ms)
    {
        if (!use_direct_targets_) {
            target_[get_axis(AbsAxis::Yaw)] = extrapolator_[get_axis(AbsAxis::Yaw)].compute(current_timestamp_ms, status_.angle[get_axis(TotalAxis::Yaw)]);
            target_[get_axis(AbsAxis::Pitch)] = extrapolator_[get_axis(AbsAxis::Pitch)].compute(current_timestamp_ms, status_.angle[get_axis(TotalAxis::Pitch)]);
        }

        float big_yaw_status[3]; // [z1(p), z2(v), z3(dist)]
        motor_leso_.get_state(big_yaw_status);

        float gyro_yaw_status[2]; // [z2(v), z3(dist)]
        gyro_leso_[get_axis(AbsAxis::Yaw)].get_state(gyro_yaw_status);

        float gyro_pitch_status[2];
        gyro_leso_[get_axis(AbsAxis::Pitch)].get_state(gyro_pitch_status);

        float err_psi = status_.angle[get_axis(TotalAxis::Yaw)] - target_[get_axis(AbsAxis::Yaw)].p;
        float err_pitch = status_.angle[get_axis(TotalAxis::Pitch)] - target_[get_axis(AbsAxis::Pitch)].p;

        lqr_error_ << err_psi,
            gyro_yaw_status[0] - target_[get_axis(AbsAxis::Yaw)].v,
            big_yaw_status[0],
            big_yaw_status[1],
            err_pitch,
            gyro_pitch_status[0] - target_[get_axis(AbsAxis::Pitch)].v;

        // TODO!: 测试，暂时关闭leso的扰动补偿

        // u_ff_ << target_[get_axis(AbsAxis::Yaw)].a - (gyro_yaw_status[1] / b0_small_),
        //     -(big_yaw_status[2] / b0_big_),
        //     target_[get_axis(AbsAxis::Pitch)].a - (gyro_pitch_status[1] / b0_pitch_);
        // u_ff_ << target_[get_axis(AbsAxis::Yaw)].a / b0_small_,
        //     0.0f,
        //     target_[get_axis(AbsAxis::Pitch)].a / b0_pitch_;

        lqr_cmd_ = -current_K() * lqr_error_ + u_ff_ + extern_u_ff_;

        lqr_cmd_(get_axis(TotalAxis::Yaw)) = std::clamp(lqr_cmd_(get_axis(TotalAxis::Yaw)), -limit_.yaw_limit, limit_.yaw_limit);
        lqr_cmd_(get_axis(TotalAxis::BigYaw)) = std::clamp(lqr_cmd_(get_axis(TotalAxis::BigYaw)), -limit_.big_yaw_limit, limit_.big_yaw_limit);
        lqr_cmd_(get_axis(TotalAxis::Pitch)) = std::clamp(lqr_cmd_(get_axis(TotalAxis::Pitch)), -limit_.pitch_limit, limit_.pitch_limit);

        cmd_.cmd[get_axis(TotalAxis::Yaw)] = lqr_cmd_(get_axis(TotalAxis::Yaw));

        cmd_.cmd[get_axis(TotalAxis::BigYaw)] = lqr_cmd_(get_axis(TotalAxis::BigYaw));

        cmd_.cmd[get_axis(TotalAxis::Pitch)] = lqr_cmd_(get_axis(TotalAxis::Pitch));

        last_cmd_ = cmd_;
        return cmd_;
    }

    auto& get_motor_leso()
    {
        return motor_leso_;
    }

    auto& get_gyro_leso(AbsAxis axis)
    {
        return gyro_leso_[get_axis(axis)];
    }

    auto& get_extrapolator(AbsAxis axis)
    {
        return extrapolator_[get_axis(axis)];
    }

    void set_J(float yaw_J, float big_yaw_J, float pitch_J)
    {
        b0_small_ = 1.f / yaw_J;
        b0_big_ = 1.f / big_yaw_J;
        b0_pitch_ = 1.f / pitch_J;
    }

    void reset()
    {
        for (auto& extrapolator : extrapolator_) {
            extrapolator.reset();
        }

        std::memset(this->cmd_.cmd, 0, sizeof(this->cmd_.cmd));
        std::memset(this->last_cmd_.cmd, 0, sizeof(this->last_cmd_.cmd));

        this->motor_leso_.reset();
        for (auto& leso : gyro_leso_) {
            leso.reset();
        }
        use_direct_targets_ = false;
        target_[get_axis(AbsAxis::Yaw)] = MpcExtrapolator::OutputTarget {};
        target_[get_axis(AbsAxis::Pitch)] = MpcExtrapolator::OutputTarget {};
    }

private:
    void init_K()
    {
        normal_K_ = Eigen::Map<const GainMat>(NORMAL_LQR_K_MATRIX.data());
        big_yaw_quick_K_ = Eigen::Map<const GainMat>(BIG_YAW_QUICK_LQR_K_MATRIX.data());
        use_big_yaw_quick_K_ = false;
    }

    const GainMat& current_K() const
    {
        return use_big_yaw_quick_K_ ? big_yaw_quick_K_ : normal_K_;
    }

    MpcExtrapolator extrapolator_[2];
    algorithm::observer::leso::LESO<2> motor_leso_;
    algorithm::observer::leso::LESO<1> gyro_leso_[2];

    Status status_;
    Cmd cmd_;
    Cmd last_cmd_;

    float dt_ = 0.001f;
    MpcExtrapolator::OutputTarget target_[2] = {};

    float b0_big_ = 1.0f / 0.08382114f;
    float b0_small_ = 1.0f / 0.0201404f;
    float b0_pitch_ = 1.0f / 0.018864f;

    StateVec lqr_error_;
    InputVec lqr_cmd_;

    GainMat normal_K_;
    GainMat big_yaw_quick_K_;

    // 大小yaw相对75度则进入优先大yaw，回到70度内再退出，避免临界抖动。
    static constexpr float yaw_quick_enter_limit_rad = 75.f * std::numbers::pi_v<float> / 180.f;
    static constexpr float yaw_quick_exit_limit_rad = 70.f * std::numbers::pi_v<float> / 180.f;

    bool use_big_yaw_quick_K_ = false;
    bool use_direct_targets_ = false;
    InputVec u_ff_ = InputVec::Zero();
    InputVec extern_u_ff_ = InputVec::Zero();

    Limit limit_;
};
#endif

#if defined(ENABLE_GIMBAL_SMC)
class GimbalSMC {
public:
    struct Param {
        float J_ = 0.01f;
        float c_ = 0.5f;
        float k1_ = 0.0f;
        float k2_ = 0.0f;

        float r_ = 0.0f;

        float output_limit_ = 0.f;
    };

    GimbalSMC() = default;
    GimbalSMC(const Param& param)
        : param_(param)
    {
    }

    void set_param(const Param& param, const MpcExtrapolator::Config& mpc_config)
    {
        param_ = param;
        mpc_extrapolator_.set_param(mpc_config);
    }

    void update_norma_cmd(float pos_ref)
    {
        if (status_.control_mode_ != ControlMode::Normal) {
            status_.control_mode_ = ControlMode::Normal;
            reset();
        }
        status_.normal_ref_ = pos_ref;
    }

    void update_vision_cmd(float p_k, float v_k, float a_k, uint32_t current_timestamp_ms)
    {
        if (status_.control_mode_ != ControlMode::Vision) {
            status_.control_mode_ = ControlMode::Vision;
            reset();
        }
        mpc_extrapolator_.update_mpc_reference(p_k, v_k, a_k, current_timestamp_ms);
    }

    void compute(float pos_feedback, float vel_feedback, uint32_t current_timestamp_ms, float dt = 0.001f)
    {
        if (dt < 1e-6f)
            return;

        status_.dt_ = dt;

        if (status_.control_mode_ == ControlMode::Vision) {
            mpc_target_ = mpc_extrapolator_.compute(current_timestamp_ms, pos_feedback);
            if (first_run_) {
                first_run_ = false;
                status_.output_ = 0.f;
                status_.v1_ = mpc_target_.p;
                status_.v2_ = 0.f;
                status_.ref_acc_ = 0.f;
                return;
            }

            status_.v1_ = mpc_target_.p;
            status_.v2_ = mpc_target_.v;
            status_.ref_acc_ = mpc_target_.a;
        } else {
            if (first_run_) {
                first_run_ = false;
                status_.output_ = 0.f;
                status_.v1_ = status_.normal_ref_;
                status_.v2_ = 0.f;
                status_.ref_acc_ = 0.f;
                return;
            }

            td_update(status_.normal_ref_, status_.dt_);
            mpc_extrapolator_.reset();
        }

        status_.error_ = pos_feedback - status_.v1_;
        status_.error_dot_ = vel_feedback - status_.v2_;
        status_.s_ = param_.c_ * status_.error_ + status_.error_dot_;
        status_.sign_s_ = sign(status_.s_);
        status_.sign_s_sum_ += status_.sign_s_ * status_.dt_;

        status_.output_ = param_.J_ * (status_.ref_acc_ - param_.c_ * status_.error_dot_ - param_.k1_ * std::sqrt(std::abs(status_.s_)) * status_.sign_s_ - param_.k2_ * status_.sign_s_sum_);

        status_.output_ = std::clamp(status_.output_, -param_.output_limit_, param_.output_limit_);
    }

    float get_output() const { return status_.output_; }

    void reset()
    {
        status_.s_ = 0.0f;
        status_.sign_s_ = 0.0f;
        status_.sign_s_sum_ = 0.0f;
        status_.error_ = 0.0f;
        status_.error_dot_ = 0.0f;
        status_.output_ = 0.0f;
        status_.v1_ = 0.0f;
        status_.v2_ = 0.0f;
        status_.ref_acc_ = 0.0f;
        first_run_ = true;
        mpc_extrapolator_.reset();
    }

private:
    inline int sign(float val)
    {
        return (val > 0.0f) - (val < 0.0f);
    }

    void td_update(float ref, float dt)
    {
        if (param_.r_ > 0.0f) {
            float d = param_.r_ * dt * dt;
            float a0 = dt * status_.v2_;
            float y = status_.v1_ - ref + a0;

            float a1 = std::sqrt(d * (d + 8.0f * std::abs(y)));
            float a2 = a0 + sign(y) * (a1 - d) / 2.0f;

            float sy = (sign(y + d) - sign(y - d)) / 2.f;
            float a = (a0 + y - a2) * sy + a2;
            float fhan_out = -param_.r_ * (a / d) - sign(a) * (1.f - sy) * param_.r_;

            status_.ref_acc_ = fhan_out;
            status_.v1_ += status_.v2_ * dt;
            status_.v2_ += fhan_out * dt;
        } else {
            status_.v1_ = ref;
            status_.v2_ = 0.f;
            status_.ref_acc_ = 0.f;
        }
    }

    Param param_;

    enum ControlMode {
        Normal,
        Vision,
    };

    struct {
        float normal_ref_ = 0.0f;

        float s_ = 0.0f;

        float sign_s_ = 0.0f;
        float sign_s_sum_ = 0.0f;
        float error_ = 0.0f;
        float error_dot_ = 0.0f;

        float output_ = 0.0f;
        float dt_ = 0.001f;

        float v1_ = 0.0f;
        float v2_ = 0.0f;
        float ref_acc_ = 0.0f;

        ControlMode control_mode_ = Normal;
    } status_;

    bool first_run_ = true;

    MpcExtrapolator mpc_extrapolator_;
    MpcExtrapolator::OutputTarget mpc_target_;
};
#endif
}
