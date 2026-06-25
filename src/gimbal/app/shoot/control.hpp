#pragma once

#include "algorithm/control/PID/pid.hpp"
#include "observer/LESO/leso.hpp"
#include "utility/user_assert.hpp"
#include <algorithm>
#include <array>
#include <cmath>

namespace app::shoot {
enum class ControlMode {
    VEL,
    POS
};

class PluckAlgorithm {
public:
    explicit PluckAlgorithm() = default;
    explicit PluckAlgorithm(const algorithm::control::pid::PID::Param& vel_param, const algorithm::control::pid::PID::Param& pos_param);

    void set_param(const algorithm::control::pid::PID::Param& vel_param, const algorithm::control::pid::PID::Param& pos_param);
    void set_v_ki(float v_ki)
    {
        param_.vel_param_.ki_ = v_ki;
        algorithm_.vel_pid_.set_param(param_.vel_param_);
    }

    float out() const;

    void mode_change(ControlMode mode);
    void algorithm_compute(float ref, std::array<float, 2> feedbacks, float dt = 0.02);

    void reset();

public:
    struct {
        algorithm::control::pid::PID vel_pid_;
        algorithm::control::pid::PID pos_pid_control_;
    } algorithm_;

    ControlMode current_mode_ = ControlMode::VEL;

    struct {
        algorithm::control::pid::PID::Param vel_param_;
        algorithm::control::pid::PID::Param pos_param_;
    } param_;

    float output_ = 0.0f;
};

class PluckADRC {
public:
    enum class State {
        POS,
        VEL,
    };

    struct Param {
        float J_;
        float output_limit_;
        float wo;
        float wc;
        float r_;
    };

    void set_state(State state)
    {
        if (state_ != state) {
            reset();
        }

        state_ = state;
    }

    PluckADRC() = default;

    void set_param(const Param& param)
    {
        assert_always(param.J_ > 0.f);
        assert_always(param.output_limit_ >= 0.f);
        assert_always(param.wo >= 0.f);
        assert_always(param.wc >= 0.f);
        assert_always(param.r_ >= 0.f);

        param_ = param;
        leso_.set_param(1.f / param_.J_, param_.wo);
        gain_.pos_gain_[0] = param_.wc * param_.wc;
        gain_.pos_gain_[1] = 2.f * param_.wc;
        gain_.vel_gain_ = param_.wc;
    }

    void compute(float ref, float pos_feedback, float dt = 0.001f)
    {
        if (dt < 1e-6f) {
            return;
        }

        status_.dt_ = dt;

        leso_.update(pos_feedback, status_.output_, status_.dt_);

        leso_.get_state(status_.leso_state_.data());

        if (first_run_) {
            status_.v1_ = ref;
            status_.v2_ = 0.0f;
            status_.v3_ = 0.0f;
            first_run_ = false;
            return;
        }

        td_update(ref, status_.dt_);

        if (state_ == State::VEL) {
            float error_ = status_.v1_ - status_.leso_state_[1];
            status_.output_ = (gain_.vel_gain_ * error_ - status_.leso_state_[2] + status_.v2_) * param_.J_;
        } else {
            float error_ = status_.v1_ - status_.leso_state_[0];
            status_.output_ = (gain_.pos_gain_[0] * error_ - gain_.pos_gain_[1] * (status_.leso_state_[1] - status_.v2_) - status_.leso_state_[2] + status_.v3_) * param_.J_;
        }

        status_.output_ = std::clamp(status_.output_, -param_.output_limit_, param_.output_limit_);
    }

    void reset()
    {
        status_.output_ = 0.0f;

        status_.v1_ = 0.0f;
        status_.v2_ = 0.0f;
        status_.v3_ = 0.0f;

        status_.leso_state_.fill(0);

        leso_.reset();
        first_run_ = true;
    }

    float get_output() const
    {
        return status_.output_;
    }

private:
    void td_update(float ref, float dt)
    {
        if (param_.r_ > 0.0f) {
            float v1_dot = status_.v2_;
            float v2_dot = -(param_.r_ * param_.r_) * (status_.v1_ - ref)
                - (2.0f * param_.r_) * status_.v2_;

            status_.v1_ += v1_dot * dt;
            status_.v2_ += v2_dot * dt;
            status_.v3_ = v2_dot;
        } else {
            status_.v1_ = ref;
            status_.v2_ = 0.0f;
            status_.v3_ = 0.0f;
        }
    }

    Param param_;
    State state_ = State::VEL;

    algorithm::observer::leso::LESO<2> leso_;

    struct {
        std::array<float, 2> pos_gain_;
        float vel_gain_;
    } gain_;

    struct {
        float dt_ = 0.001f;
        float output_;

        float v1_ = 0.0f;
        float v2_ = 0.0f;
        float v3_ = 0.0f;

        std::array<float, 3> leso_state_;
    } status_;

    bool first_run_ = true;
};

class ShootSMC {
public:
    struct Param {
        float J_ = 0.001f;
        float c_ = 0.0f;
        float k1_ = 0.0f;
        float k2_ = 0.0f;
        float output_limit_ = 0.0f;

        float r_ = 0.0f;

        bool use_ref_ff_ = false;
        bool use_leso_ff_ = false;
    };

    void set_param(const Param& param, float w0)
    {
        assert_always(param.J_ > 0.f);
        assert_always(w0 >= 0.f);
        assert_always(param.output_limit_ >= 0.f);
        assert_always(param.r_ >= 0.f);

        param_ = param;
        leso_.set_param(1.f / param.J_, w0);
    }

    void compute(float ref_vel, float pos_feedback, float dt = 0.001f)
    {
        if (dt < 1e-6f)
            return;

        status_.dt_ = dt;

        leso_.update(pos_feedback, status_.output_, status_.dt_);

        if (first_run_) {
            first_run_ = false;
            status_.ref_last_ = ref_vel;
            status_.output_ = 0.f;
            status_.v1_ = ref_vel;
            status_.v2_ = 0.f;
            return;
        }

        td_update(ref_vel, dt);

        leso_.get_state(status_.leso_status_.data());

        bool is_saturated = (status_.output_ >= param_.output_limit_ && status_.s_ > 0) || (status_.output_ <= -param_.output_limit_ && status_.s_ < 0);

        if (!is_saturated) {
            status_.error_ = status_.leso_status_[1] - status_.v1_;
            status_.error_sum_ += status_.error_ * status_.dt_;
            status_.s_ = status_.error_ + param_.c_ * status_.error_sum_;
            status_.sign_s_ = smooth_sign(status_.s_);
            status_.sign_s_sum_ += status_.sign_s_ * status_.dt_;
        } else {
            status_.error_ = status_.leso_status_[1] - status_.v1_;
            status_.s_ = status_.error_ + param_.c_ * status_.error_sum_;
            status_.sign_s_ = smooth_sign(status_.s_);
        }

        status_.output_ = param_.J_ * (-param_.c_ * status_.error_ - param_.k1_ * std::sqrt(std::abs(status_.s_)) * status_.sign_s_ - param_.k2_ * status_.sign_s_sum_);

        if (param_.use_ref_ff_) {
            if (param_.r_ == 0.0f) {
                float ref_dot = (ref_vel - status_.ref_last_) / status_.dt_;
                status_.output_ += param_.J_ * ref_dot;
                status_.ref_last_ = ref_vel;
            } else [[likely]] {
                status_.output_ += param_.J_ * status_.v2_;
            }
        }

        if (param_.use_leso_ff_) {
            status_.output_ -= param_.J_ * status_.leso_status_[2];
        }

        status_.output_ = std::clamp(status_.output_, -param_.output_limit_, param_.output_limit_);
    }

    void disable(float pos_feedback, float dt = 0.001f)
    {
        if (dt < 1e-6f)
            return;

        status_.dt_ = dt;

        leso_.update(pos_feedback, status_.output_, status_.dt_);

        controller_reset();
    }

    float get_output() const { return status_.output_; }

    void controller_reset()
    {
        first_run_ = true;
        status_.ref_last_ = 0.f;
        status_.output_ = 0.f;
        status_.error_ = 0.f;
        status_.error_sum_ = 0.f;
        status_.s_ = 0.0f;
        status_.sign_s_ = 0.0f;
        status_.sign_s_sum_ = 0.0f;

        status_.leso_status_.fill(0);

        status_.v1_ = 0.f;
        status_.v2_ = 0.f;
    }

    void all_reset()
    {
        first_run_ = true;
        status_.ref_last_ = 0.f;
        status_.output_ = 0.f;
        status_.error_ = 0.f;
        status_.error_sum_ = 0.f;
        status_.s_ = 0.0f;
        status_.sign_s_ = 0.0f;
        status_.sign_s_sum_ = 0.0f;

        status_.leso_status_.fill(0);

        status_.v1_ = 0.f;
        status_.v2_ = 0.f;

        leso_.reset();
    }

private:
    inline float smooth_sign(float value, float phi = 0.05f)
    {
        return value / (std::abs(value) + phi);
    }

    void td_update(float ref, float dt)
    {
        if (param_.r_ > 0.0f) {
            float v1_dot = status_.v2_;
            float v2_dot = -(param_.r_ * param_.r_) * (status_.v1_ - ref)
                - (2.0f * param_.r_) * status_.v2_;

            status_.v1_ += v1_dot * dt;
            status_.v2_ += v2_dot * dt;
        } else {
            status_.v1_ = ref;
            status_.v2_ = 0.0f;
        }
    }

    Param param_;

    struct {
        float s_ = 0.0f;
        float error_ = 0.0f;
        float error_sum_ = 0.0f;
        float output_ = 0.0f;
        float dt_ = 0.001f;
        float ref_last_ = 0.0f;

        float sign_s_ = 0.0f;
        float sign_s_sum_ = 0.0f;

        float v1_ = 0.0f;
        float v2_ = 0.0f;
        std::array<float, 3> leso_status_ = {};
    } status_;

    algorithm::observer::leso::LESO<2> leso_;
    bool first_run_ = true;
};
}
