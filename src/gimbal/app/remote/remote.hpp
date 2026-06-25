#pragma once

#include "module/referee/referee_struct.hpp"
#include "topic_package/package.hpp"
#include "bsp/uart/uart.hpp"
#include "module/board/can/can_host.hpp"
#include "module/remote/dt7/dt7.hpp"
#include "module/remote/et08a/et08a.hpp"
#include "module/topic/topic.hpp"

#include <cstring>
#include <functional>
#include <variant>

namespace app::remote {
class Remote {
public:
    Remote() = delete;

    Remote(bsp::uart::UART::Lazy& uart);
    ~Remote();
    void run();

private:
    template <typename InfoType, typename BspType>
    void setup_remote()
    {
        package_.bsp.emplace<BspType>();
        package_.publisher.emplace<module::topic::Publisher<InfoType>>();
        subscriber.emplace<module::topic::Subscriber<InfoType, 1>>();

        auto& pub = std::get<module::topic::Publisher<InfoType>>(package_.publisher);
        auto& sub = std::get<module::topic::Subscriber<InfoType, 1>>(subscriber);

        module::topic::MessageCenter::instance().register_topic(pub, topic_name);
        module::topic::MessageCenter::instance().subscribe(sub, topic_name);

        rx_run_callback_ = [this](const uint8_t* data, size_t len) {
            auto& remote_bsp = std::get<BspType>(this->package_.bsp);

            remote_bsp.sbus_to_rc(reinterpret_cast<const std::byte*>(data), len);
            auto& parsed_data = remote_bsp.get_processed_data();

            InfoType local_info {};

            if constexpr (std::is_same_v<InfoType, app::VTMRemoteInfo>) {
                std::memcpy(&local_info.ch, &parsed_data.ch, sizeof(local_info.ch));
                std::memcpy(&local_info.mode_sw, &parsed_data.mode_sw, sizeof(local_info.mode_sw));
                std::memcpy(&local_info.press_sw, &parsed_data.press_sw, sizeof(local_info.press_sw));
                std::memcpy(&local_info.mouse, &parsed_data.mouse, sizeof(local_info.mouse));
                std::memcpy(&local_info.mouse_press, &parsed_data.mouse_press, sizeof(local_info.mouse_press));
                std::memcpy(&local_info.key_v, &parsed_data.key_v, sizeof(local_info.key_v));
            } else {
                std::memcpy(&local_info.ch, &parsed_data.rc.ch, sizeof(local_info.ch));
                std::memcpy(&local_info.s, &parsed_data.rc.s, sizeof(local_info.s));
            }

            std::get<module::topic::Publisher<InfoType>>(this->package_.publisher).publish(local_info);
        };
    }

    void pub(app::AppState state, app::ChassisMode chassis_mode, float yaw_offset, float pitch_abs, float chassis_vx, float chassis_vy, float chassis_vz, bool fri_on, bool pluck_on);

    void update_sub();

    void set_alive(float current_time);
    void alive_detect();
    void dt7_process(const app::DT7RemoteInfo& info);
    void et08a_process(const app::ET08ARemoteInfo& info);
    void vtm_process(const app::VTMRemoteInfo& info);

    struct PressSW {
        bool now;
        bool last;
        bool flag = false;

        bool get_press_data(bool state)
        {
            now = state;
            if (last && !now) {
                flag = !flag;
            }
            last = now;
            return flag;
        }

        void reset()
        {
            now = false;
            last = false;
            flag = false;
        }
    } vtm_press[4];

    struct PCRemote {
        int16_t mouse[3];
        bool mouse_press[3];
        uint16_t keyboard;
    };

    struct PCKey {
        static constexpr uint16_t S = 1 << 0;
        static constexpr uint16_t W = 1 << 1;
        static constexpr uint16_t D = 1 << 2;
        static constexpr uint16_t A = 1 << 3;
        static constexpr uint16_t SHIFT = 1 << 4;
        static constexpr uint16_t CTRL = 1 << 5;
        static constexpr uint16_t Q = 1 << 6;
        static constexpr uint16_t E = 1 << 7;
        static constexpr uint16_t R = 1 << 8;
    };

    bool vtm_pc_mode = false;

    PressSW mouse_mid;
    PressSW key_spin;

    void vtm_pc_process(const app::AppState& current_state, const PCRemote& pc_remote);
    void vtm_normal_process(const app::AppState& current_state, const app::VTMRemoteInfo& info);

    static constexpr char topic_name[] = "/remote";
    bsp::uart::UART& uart;

    using RemotePublisher = std::variant<module::topic::Publisher<app::DT7RemoteInfo>, module::topic::Publisher<app::ET08ARemoteInfo>, module::topic::Publisher<app::VTMRemoteInfo>>;
    using RemoteSubscriber = std::variant<module::topic::Subscriber<app::DT7RemoteInfo, 1>, module::topic::Subscriber<app::ET08ARemoteInfo, 1>, module::topic::Subscriber<app::VTMRemoteInfo, 1>>;
    using RemoteBSP = std::variant<module::remote::dt7::Remote, module::remote::et08::Remote, module::remote::vtm::Remote>;

    struct RemotePackage {
        RemotePublisher publisher;
        RemoteBSP bsp;
    } package_;

    RemoteSubscriber subscriber;

    module::topic::Publisher<app::GimbalRef> gimbal_ref_publisher;
    module::topic::Publisher<app::ChassisRef> chassis_ref_publisher;
    module::topic::Publisher<app::ShootRef> shoot_ref_publisher;
    app::GimbalRef gimbal_data;
    app::ChassisRef chassis_data;
    app::ShootRef shoot_data;

    constexpr static float remote_max_alive_interval = 0.5f; // s
    float remote_alive_time = 0.0f;
    uint16_t remote_offline_count = 0;

    bool turn_on_autoaim_separately = false;

    std::function<void(const uint8_t* data, size_t len)> rx_run_callback_;

    struct {
        module::topic::Subscriber<app::IMUInfo, 1> sub_;
        app::IMUInfo info_;
        bool alive_;
        float timestamp_;
    } gimbal_imu_sub_;

    struct {
        module::topic::Subscriber<module::board::SlaveToHost, 1> sub_;
        module::board::SlaveToHost info_;
        bool alive_;
        float timestamp_;
    } chassis_imu_sub_;

    struct {
        module::topic::Subscriber<game_state_t, 1> sub_;
        game_state_t info_;
        bool alive_;
        float timestamp_;
    }game_status_sub_;
    

    bool mandatory_protection = false;

    float turn_over_up_limit_cos = 0.f;
    float turn_over_up_free_cos = 0.f;
    float slope_angle_cos = 0.f;
    bool gimbal_imu_protect = false;
    bool chassis_imu_protect = false;

    bool dt7_begin_count_fire = false;
    bool dt7_fire_flag = false;
    float dt7_fire_first_time = 0.f;
    float dt7_hold_time = 0.f;
    bool dt7_action_triggered = false;
    constexpr static float dt7_allow_fire_time = 0.3f;
    
};
}
