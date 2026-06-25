#pragma once

#include <array>
#include <cmath>
#include <cstddef>

namespace algorithm::control::ladrc {
template <std::size_t N>
class LADRC {
public:
    struct Param {
        float r_ = 0.0;
        float b0_ = 0.0;
        float ts_ = 0.0;
        float output_limit_ = 0.0;
        float dt_ = 0.0;
        float wc_ = 0.0;
        float w0_ = 0.0;
        std::array<float, N> gain_ = {};
        std::array<float, N + 1> beta_ = {};
    };

    LADRC()
    {
        static_assert(N == 1 || N == 2);
    }

    LADRC(const Param& param)
    {
        static_assert(N == 1 || N == 2);
        set_param(param);
    }

    void auto_set_param();

    void set_param(const Param& param);
    void set_param(float b0, float ts, float output_limit, float r);
    void set_param(float b0, float wc, float w0, float output_limit, float r);

    float compute(float ref, float feedback, float dt = 0.001f);

    void reset();

    inline float out() const
    {
        return state_.output_;
    }

protected:
    struct {
        float ref_ = 0.0;

        float error_ = 0.0;
        std::array<float, N + 1> Z_ = {};
        std::array<float, N + 1> Z_dot_ = {};
        float e1_ = {};
        float output_ = 0.0;

        float v1_;
        float v2_;
    } state_;

    Param param_;

    inline int sign(float val)
    {
        return (val > 0.0f) - (val < 0.0f);
    }

    void td_update(float dt = 0.0);

    bool first_run = true;
};
}

#include "ladrc.tpp"
