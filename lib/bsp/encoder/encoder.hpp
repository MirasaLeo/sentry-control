#pragma once

#include <zephyr/device.h>
#include <zephyr/drivers/sensor.h>

namespace bsp::encoder {
enum class EncoderDataType {
    ANGLE,
    SPEED
};
class Encoder {
public:
    explicit Encoder(const device* dev, float sample_dt = 0.01f);
    bool sampling();
    float get_sample_data(EncoderDataType type) const;

private:
    const device* dev_;
    struct sensor_value val_;
    float sample_data_;
    float encoder_max_;

    struct {
        float angle;
        float angle_last;
        float total_angle;
        float speed;
    } data_;
    float dt_;
};
}