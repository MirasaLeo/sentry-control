#include "encoder.hpp"
#include "utility/user_assert.hpp"
#include <numbers>

namespace bsp::encoder {
Encoder::Encoder(const device* dev, float sample_dt)
    : dev_(dev)
    , data_ { 0 } 
    , dt_(sample_dt)
{
    struct sensor_value attr_val_;
    assert_always(device_is_ready(dev_) && "Encoder device is not ready");
    assert_always(sensor_attr_get(dev_, SENSOR_CHAN_ROTATION,
                      SENSOR_ATTR_CONFIGURATION, &attr_val_)
        == 0);
    encoder_max_ = sensor_value_to_float(&attr_val_);

    if (sensor_sample_fetch(dev_) == 0 && sensor_channel_get(dev_, SENSOR_CHAN_ROTATION, &val_) == 0) {
        sample_data_ = sensor_value_to_float(&val_);
        data_.angle = sample_data_ / encoder_max_ * std::numbers::pi_v<float> * 2.0f;
        data_.angle_last = data_.angle;
        data_.total_angle = 0; 
    }
}

bool Encoder::sampling()
{
    if (sensor_sample_fetch(dev_)) {
        return false;
    }
    if (sensor_channel_get(dev_, SENSOR_CHAN_ROTATION, &val_)) {
        return false;
    }
    sample_data_ = sensor_value_to_float(&val_);

    data_.angle_last = data_.angle;

    data_.angle = sample_data_ / encoder_max_ * std::numbers::pi_v<float> * 2.0f;

    float delta = data_.angle - data_.angle_last;

    if (delta > std::numbers::pi_v<float>) {
        delta -= 2.0f * std::numbers::pi_v<float>;
    }
    else if (delta < -std::numbers::pi_v<float>) {
        delta += 2.0f * std::numbers::pi_v<float>;
    }

    data_.speed = delta / dt_;

    data_.total_angle += delta;

    return true;
}
float Encoder::get_sample_data(EncoderDataType type) const
{
    switch (type) {
    case EncoderDataType::ANGLE:
        return data_.total_angle;
    case EncoderDataType::SPEED:
        return data_.speed;
    default:
        return 0.0f;
    }
}
}