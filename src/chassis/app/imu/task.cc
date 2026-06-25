#include "./imu.hpp"
#include "topic_package/package.hpp"
#include "module/topic/topic.hpp"
#include "param_generated.hpp"
#include "task_generated.hpp"

namespace {
bool is_nan_bits(float value)
{
    constexpr uint32_t exponent_mask = 0x7F800000u;
    constexpr uint32_t mantissa_mask = 0x007FFFFFu;

    uint32_t bits = std::bit_cast<uint32_t>(value);
    return (bits & exponent_mask) == exponent_mask && (bits & mantissa_mask) != 0;
}

module::topic::Publisher<app::IMUInfo> imu_info_pub;
app::IMUInfo imu_info {};
int yaw_round = 0;
float yaw_last_temp = 0.0f;
}

void generated::task::TaskHooks<generated::task::imu_task_tag>::init(
    void* p1, void* p2, void* p3)
{
    ARG_UNUSED(p1);
    ARG_UNUSED(p2);
    ARG_UNUSED(p3);

    module::topic::MessageCenter::instance().register_topic(imu_info_pub, "/fb/chassis/imu");
    imu_info = {};
    yaw_round = 0;
    yaw_last_temp = 0.0f;
}

void generated::task::TaskHooks<generated::task::imu_task_tag>::loop(
    const generated::task::LoopContext& context)
{
    auto* imu = thread::imu::INS::handler();
    if (imu == nullptr) {
        return;
    }

    do {
        if (context.daemon_service != nullptr) {
            context.daemon_service->feed();
        }

        if (imu->update(param::chassis::imu.constant_temperature)) {
            imu->get_accel(imu_info.accel);
            imu->get_gyro(imu_info.gyro);
            imu->get_euler_angles(imu_info.euler);

            if (imu_info.euler[2] - yaw_last_temp > std::numbers::pi_v<float>) {
                --yaw_round;
            } else if (imu_info.euler[2] - yaw_last_temp < -std::numbers::pi_v<float>) {
                ++yaw_round;
            }
            yaw_last_temp = imu_info.euler[2];
            imu_info.euler[2] += yaw_round * 2 * std::numbers::pi_v<float>;

            if (is_nan_bits(imu_info.euler[0]) || is_nan_bits(imu_info.euler[1]) || is_nan_bits(imu_info.euler[2])) {
                imu->imu_step_ = thread::imu::INS::IMUStep::CALIBRATION;
            }

            imu_info_pub.publish(imu_info);
        }
    } while (imu->has_pending_gyro_frame());
}
