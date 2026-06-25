#pragma once

#include <cstdint>
#include <random>

namespace app::chassis {
struct sRandomSpeed {
    uint32_t random_time_ms = 0;
    int random_speed = 0.0f;
};

enum class RandomSpeedType {
    LOW_SPEED = 0,
    HIGH_SPEED = 1,
};

class cRandomSpeed {
public:
    struct Param {
        int time_min = 400; // ms
        int time_max = 600; // ms
        int low_speed_min = 5;
        int low_speed_max = 6;
        int high_speed_min = 9;
        int high_speed_max = 10;
    };

    cRandomSpeed();
    void set_param(const Param& p);

    void set_randomSpeed();
    void set_mode(RandomSpeedType type);
    void set_randomSpeed(RandomSpeedType type);

    sRandomSpeed* getRandom();
    void update(float dt);

private:
    void update_status();
    sRandomSpeed randomSpeed;
    RandomSpeedType type;

    std::random_device rd;
    std::mt19937 gen;
    std::uniform_int_distribution<> time_dist;
    std::uniform_int_distribution<> speed_dist_speed;
    std::uniform_int_distribution<> low_speed_dist_speed;

    Param param;

    float time_since_last_change = 0.0f;
};
}