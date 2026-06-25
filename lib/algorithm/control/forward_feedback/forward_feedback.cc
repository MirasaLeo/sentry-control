#include "forward_feedback.hpp"

namespace algorithm::control::forward_feedback {
float ForwardFeedback::compute(float ref)
{
    state_.ref_ = ref;
    state_.output_ = param_.gain_ * (state_.ref_ - state_.last_ref_);
    state_.last_ref_ = state_.ref_;
    return state_.output_;
}

void ForwardFeedback::set_gain(float gain)
{
    param_.gain_ = gain;
}

float ForwardFeedback::out() const
{
    return state_.output_;
}

void ForwardFeedback::reset()
{
    state_.output_ = 0.0f;
    state_.last_ref_ = 0.0f;
    state_.ref_ = 0.0f;
}
}