#include "bsp/uart/uart.hpp"
#include "module/referee/referee_struct.hpp"
#include "module/topic/topic.hpp"
#include "topic_package/package.hpp"

namespace app::referee {
constexpr uint8_t referee_header = 0xA5;
constexpr std::size_t buffer_size = 512;

struct CmdData {
    std::size_t len;
    uint8_t data[PROTOCAL_FRAME_MAX_SIZE];
};

class Referee {
public:
    Referee() = delete;
    Referee(bsp::uart::UART::Lazy&);
    ~Referee();

    void run();
    void send_referee_cmd();

private:
    void solve_referee_data();

    void update_pub_msg(frame_cmd_id_e id, uint8_t* data);

    bsp::uart::UART& uart_;

    receive_referee_t referee_recv_mesg;

    RefereeFullFrame_t frame;
    robot_interaction_data_t sentry_cmd;
    uint8_t seq = 0;

    module::topic::Publisher<game_state_t> game_state_publisher_;
    module::topic::Publisher<game_result_t> game_result_publisher_;
    module::topic::Publisher<game_robot_HP_t> game_robot_HP_publisher_;
    module::topic::Publisher<event_data_t> event_data_publisher_;
    module::topic::Publisher<ext_supply_projectile_action_t> supply_projectile_action_publisher_;
    module::topic::Publisher<referee_warning_t> referee_warning_publisher_;
    module::topic::Publisher<dart_info_t> pub_dart_info_;
    module::topic::Publisher<robot_status_t> pub_robot_status_;
    module::topic::Publisher<power_heat_data_t> pub_power_heat_;
    module::topic::Publisher<robot_pos_t> pub_robot_position_;
    module::topic::Publisher<buff_t> pub_robot_buff_;
    module::topic::Publisher<air_support_data_t> pub_air_support_data_;
    module::topic::Publisher<hurt_data_t> pub_robot_hurt_;
    module::topic::Publisher<shoot_data_t> pub_robot_shoot_;
    module::topic::Publisher<projectile_allowance_t> pub_bullet_remaining_;
    module::topic::Publisher<rfid_status_t> pub_rfid_status_;
    module::topic::Publisher<dart_client_cmd_t> pub_dart_client_cmd_;
    module::topic::Publisher<ground_robot_position_t> pub_ground_robot_position_;
    module::topic::Publisher<radar_mark_data_t> pub_radar_mark_data;
    module::topic::Publisher<sentry_info_t> pub_sentry_info_;
    module::topic::Publisher<radar_info_t> pub_radar_info_;
    module::topic::Publisher<ext_student_interactive_header_data_t> pub_ext_student_interactive;
    module::topic::Publisher<self_control_interactive_all_data_t> pub_self_control_interactive_all_data_;
    module::topic::Publisher<map_command_t> pub_map_command_;
    module::topic::Publisher<key_and_mouse_t> pub_key_and_mouse_;

    module::topic::Publisher<app::HostRefereeOriginData> host_referee_origin_pub_;
    app::HostRefereeOriginData host_referee_origin_data_ {};

    struct {
        module::topic::Subscriber<uint64_t, 1> sub_;
        uint64_t info;
        float timestamp = 0.0f;
        bool alive;
    } nav_mode_sub_;

    static constexpr float offline_time = 1.0f;
};
}
