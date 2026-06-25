#include "./random_speed.hpp"

namespace app::chassis {
cRandomSpeed::cRandomSpeed()
    : gen(rd())
{
    update_status();
}

void cRandomSpeed::set_param(const Param& p)
{
    param = p;
    update_status();
}

void cRandomSpeed::set_randomSpeed()
{
    randomSpeed.random_time_ms = time_dist(gen);
    if (this->type == RandomSpeedType::LOW_SPEED) {
        randomSpeed.random_speed = low_speed_dist_speed(gen);
    } else if (this->type == RandomSpeedType::HIGH_SPEED) {
        randomSpeed.random_speed = speed_dist_speed(gen);
    }
}

void cRandomSpeed::set_mode(RandomSpeedType type)
{
    this->type = type;
}

void cRandomSpeed::set_randomSpeed(RandomSpeedType type)
{
    set_mode(type);

    set_randomSpeed();
}

void cRandomSpeed::update(float dt)
{
    time_since_last_change += dt;
    if (time_since_last_change >= randomSpeed.random_time_ms / 1000.0f) {
        set_randomSpeed();
        time_since_last_change = 0.0f;
    }
}

sRandomSpeed* cRandomSpeed::getRandom()
{
    return &randomSpeed;
}

void cRandomSpeed::update_status()
{
    time_dist = std::uniform_int_distribution<>(param.time_min, param.time_max);
    speed_dist_speed = std::uniform_int_distribution<>(param.high_speed_min, param.high_speed_max);
    low_speed_dist_speed = std::uniform_int_distribution<>(param.low_speed_min, param.low_speed_max);
}
}