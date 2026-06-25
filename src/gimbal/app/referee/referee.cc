#include "referee.hpp"
#include "./module/referee/referee_struct.hpp"
#include "algorithm/verify/crc/crc.hpp"
#include "module/topic/topic.hpp"
#include "time/time.hpp"

namespace app::referee {
Referee::Referee(bsp::uart::UART::Lazy& uart)
    : uart_(uart.init())
{
    module::topic::MessageCenter::instance().subscribe(nav_mode_sub_.sub_, "/vision_nav_mode");

    module::topic::MessageCenter::instance().register_topic(game_state_publisher_, "/referee/game_state");
    module::topic::MessageCenter::instance().register_topic(game_result_publisher_, "/referee/game_result");
    module::topic::MessageCenter::instance().register_topic(game_robot_HP_publisher_, "/referee/game_robot_HP");
    module::topic::MessageCenter::instance().register_topic(event_data_publisher_, "/referee/event_data");
    module::topic::MessageCenter::instance().register_topic(supply_projectile_action_publisher_, "/referee/supply_action");
    module::topic::MessageCenter::instance().register_topic(referee_warning_publisher_, "/referee/warning");
    module::topic::MessageCenter::instance().register_topic(pub_dart_info_, "/referee/dart_info");
    module::topic::MessageCenter::instance().register_topic(pub_robot_status_, "/referee/robot_status");
    module::topic::MessageCenter::instance().register_topic(pub_power_heat_, "/referee/power_heat");
    module::topic::MessageCenter::instance().register_topic(pub_robot_position_, "/referee/robot_position");
    module::topic::MessageCenter::instance().register_topic(pub_robot_buff_, "/referee/robot_buff");
    module::topic::MessageCenter::instance().register_topic(pub_air_support_data_, "/referee/air_support_data");
    module::topic::MessageCenter::instance().register_topic(pub_robot_hurt_, "/referee/robot_hurt");
    module::topic::MessageCenter::instance().register_topic(pub_robot_shoot_, "/referee/robot_shoot");
    module::topic::MessageCenter::instance().register_topic(pub_bullet_remaining_, "/referee/bullet_remaining");
    module::topic::MessageCenter::instance().register_topic(pub_rfid_status_, "/referee/rfid_status");
    module::topic::MessageCenter::instance().register_topic(pub_dart_client_cmd_, "/referee/dart_client_cmd");
    module::topic::MessageCenter::instance().register_topic(pub_ground_robot_position_, "/referee/ground_robot_position");
    module::topic::MessageCenter::instance().register_topic(pub_radar_mark_data, "/referee/radar_mark_data");
    module::topic::MessageCenter::instance().register_topic(pub_sentry_info_, "/referee/sentry_info");
    module::topic::MessageCenter::instance().register_topic(pub_radar_info_, "/referee/radar_info");
    module::topic::MessageCenter::instance().register_topic(pub_ext_student_interactive, "/referee/ext_student_interactive");
    module::topic::MessageCenter::instance().register_topic(pub_self_control_interactive_all_data_, "/referee/self_control_interactive_all_data");
    module::topic::MessageCenter::instance().register_topic(pub_map_command_, "/referee/map_command");
    module::topic::MessageCenter::instance().register_topic(pub_key_and_mouse_, "/referee/key_and_mouse");

    module::topic::MessageCenter::instance().register_topic(host_referee_origin_pub_, "/referee_origin");
    sentry_cmd.sentryMsg.posture = 1;
}

Referee::~Referee()
{
}

void Referee::send_referee_cmd()
{
    float current_time = algorithm::time::get_current_time_s();
    if (nav_mode_sub_.sub_.pop(nav_mode_sub_.info)) {
        nav_mode_sub_.timestamp = current_time;
        nav_mode_sub_.alive = true;
    } else if (current_time - nav_mode_sub_.timestamp > offline_time) {
        nav_mode_sub_.alive = false;
    }

    frame.header.SOF = referee_header;
    frame.header.Seq = seq;
    frame.header.DataLength = sizeof(robot_interaction_data_t);
    if (frame.header.DataLength > PROTOCAL_FRAME_MAX_SIZE) {
        return;
    }

    frame.header.CRC8 = algorithm::verify::CrcCalculator::GetCRC8CheckSum(
        reinterpret_cast<uint8_t*>(&frame.header.SOF), sizeof(frame_header_t) - 1, algorithm::verify::CrcCalculator::CRC8_INIT_NUM);
    frame.frame_cmd_id = frame_cmd_id_e::ROBOT_INTERACTIVE_ID;

    sentry_cmd.data_cmd_id = 0x0120;
    sentry_cmd.sender_id = referee_recv_mesg.robotState.robot_id;
    sentry_cmd.receiver_id = 0x8080;
    sentry_cmd.sentryMsg.decide_relife = 0;
    sentry_cmd.sentryMsg.buy_life = 0;
    sentry_cmd.sentryMsg.apply_for_bullet = 0;
    sentry_cmd.sentryMsg.remote_blood = 0;
    sentry_cmd.sentryMsg.none = 0;
    sentry_cmd.sentryMsg.buy_bullet = 0;
    if (nav_mode_sub_.alive) {
        sentry_cmd.sentryMsg.active_energy_mechanism = (nav_mode_sub_.info >> 1) & 0x01;

        sentry_cmd.sentryMsg.posture = (nav_mode_sub_.info >> 2) & 0x3;
        if (sentry_cmd.sentryMsg.posture == 0) {
            sentry_cmd.sentryMsg.posture = 1;
        }
    } else {
        sentry_cmd.sentryMsg.active_energy_mechanism = 0;
    }

    if (referee_recv_mesg.robotState.current_HP == 0) {
        sentry_cmd.sentryMsg.decide_relife = 1;
    }

    std::memcpy(frame.data, &sentry_cmd, sizeof(robot_interaction_data_t));
    auto crc16 = algorithm::verify::CrcCalculator::GetCRC16CheckSum(
        reinterpret_cast<uint8_t*>(&frame.header.SOF), sizeof(robot_interaction_data_t) + 7,
        algorithm::verify::CrcCalculator::CRC16_INIT_NUM);
    frame.data[sizeof(robot_interaction_data_t) + 0] = static_cast<uint8_t>(crc16 & 0x00FF);
    frame.data[sizeof(robot_interaction_data_t) + 1] = static_cast<uint8_t>((crc16 & 0xFF00) >> 8);

    uint8_t* data_ptr = reinterpret_cast<uint8_t*>(&frame);

    uart_.uart_send(data_ptr, sizeof(frame_header_t) + sizeof(robot_interaction_data_t) + 4);
    seq++;
}

void Referee::update_pub_msg(frame_cmd_id_e id, uint8_t* data)
{
    switch (id) {
    case frame_cmd_id_e::GAME_STATE_ID: {
        memcpy((char*)&referee_recv_mesg.gameState, data,
            sizeof(game_state_t));
        game_state_publisher_.publish(referee_recv_mesg.gameState);
    } break;
    case frame_cmd_id_e::GAME_RESULT_ID: {
        memcpy((char*)&referee_recv_mesg.gameResult, data,
            sizeof(game_result_t));
        game_result_publisher_.publish(referee_recv_mesg.gameResult);
    } break;
    case frame_cmd_id_e::ROBOT_HP_ID: {
        memcpy((char*)&referee_recv_mesg.robotHP, data,
            sizeof(game_robot_HP_t));
        game_robot_HP_publisher_.publish(referee_recv_mesg.robotHP);
    } break;
    case frame_cmd_id_e::FIELD_EVENT_ID: {
        memcpy((char*)&referee_recv_mesg.fieldEvent, data,
            sizeof(event_data_t));
        event_data_publisher_.publish(referee_recv_mesg.fieldEvent);
    } break;
    case frame_cmd_id_e::SUPPLY_ACTION_ID: {
        memcpy((char*)&referee_recv_mesg.supplyAction, data,
            sizeof(ext_supply_projectile_action_t));
        supply_projectile_action_publisher_.publish(referee_recv_mesg.supplyAction);
    } break;
    case frame_cmd_id_e::REFEREE_WARNING_ID: { // 裁判警告数据
        memcpy((char*)&referee_recv_mesg.warning, data,
            sizeof(referee_warning_t));
        referee_warning_publisher_.publish(referee_recv_mesg.warning);
    } break;
    case frame_cmd_id_e::DART_FIRE_COUNTDOWN: { // 飞镖发射口倒计时，1HZ发送
        memcpy((char*)&referee_recv_mesg.DartRemainTime,
            data, sizeof(dart_info_t));
        pub_dart_info_.publish(referee_recv_mesg.DartRemainTime);
    } break;
    case frame_cmd_id_e::ROBOT_STATE_ID: { // 机器人状态（10Hz）
        memcpy((char*)&referee_recv_mesg.robotState, data,
            sizeof(robot_status_t));
        pub_robot_status_.publish(referee_recv_mesg.robotState);
    } break;
    case frame_cmd_id_e::REALTIME_POWER_ID: { // 实时功率热量（50Hz）
        memcpy((char*)&referee_recv_mesg.powerHeat, data,
            sizeof(power_heat_data_t));
        pub_power_heat_.publish(referee_recv_mesg.powerHeat);
    } break;
    case frame_cmd_id_e::ROBOT_POSITION_ID: { // 机器人位置（10Hz）
        memcpy((char*)&referee_recv_mesg.robotPosition,
            data, sizeof(robot_pos_t));
        pub_robot_position_.publish(referee_recv_mesg.robotPosition);
    } break;
    case frame_cmd_id_e::ROBOT_BUFF_ID: { // 机器人增益
        memcpy((char*)&referee_recv_mesg.robotBuff, data,
            sizeof(buff_t));
        pub_robot_buff_.publish(referee_recv_mesg.robotBuff);
    } break;
    case frame_cmd_id_e::DRONE_POWER_ID: { // 空中机器人能量状态数据，10HZ，只有空中机器人主控发送
        memcpy((char*)&referee_recv_mesg.air_support_data,
            data, sizeof(air_support_data_t));
        pub_air_support_data_.publish(referee_recv_mesg.air_support_data);
    } break;
    case frame_cmd_id_e::ROBOT_HURT_ID: { // 伤害数据
        memcpy((char*)&referee_recv_mesg.robotHurt, data,
            sizeof(hurt_data_t));
        pub_robot_hurt_.publish(referee_recv_mesg.robotHurt);
    } break;
    case frame_cmd_id_e::ROBOT_SHOOT_ID: { // 射击数据
        memcpy((char*)&referee_recv_mesg.robotShoot, data,
            sizeof(shoot_data_t));
        pub_robot_shoot_.publish(referee_recv_mesg.robotShoot);
    } break;
    case frame_cmd_id_e::SURPLUS_BULLET_ID: { // 剩余子弹数（哨兵和空中机器人）
        memcpy((char*)&referee_recv_mesg.bulletRemaining,
            data, sizeof(projectile_allowance_t));
        pub_bullet_remaining_.publish(referee_recv_mesg.bulletRemaining);
    } break;
    case frame_cmd_id_e::ROBOT_RFID_STATE: { // 机器人RFID状态，1HZ周期发送
        memcpy((char*)&referee_recv_mesg.rfid_status,
            data, sizeof(rfid_status_t));
        pub_rfid_status_.publish(referee_recv_mesg.rfid_status);
    } break;
    case frame_cmd_id_e::ROBOT_OPERATOR_CMD: { // 飞镖机器人客户端指令数据，10HZ
        memcpy((char*)&referee_recv_mesg.DartClientCmd,
            data, sizeof(dart_client_cmd_t));
        pub_dart_client_cmd_.publish(referee_recv_mesg.DartClientCmd);
    } break;
    case frame_cmd_id_e::ROBOT_INTERACTIVE_ID: { // 机器人间交互，发送触发
        memset((char*)&referee_recv_mesg.student_interactive_all_data, 0,
            sizeof(ext_student_interactive_header_data_t));
        memcpy((char*)&referee_recv_mesg.student_interactive_all_data,
            data,
            sizeof(ext_student_interactive_header_data_t));
        pub_ext_student_interactive.publish(referee_recv_mesg.student_interactive_all_data);
    } break;
    case frame_cmd_id_e::SELF_CONTROL_INTERACTIVE_ID: { /// 自定义控制器交互数据
        memset((char*)&referee_recv_mesg.self_control_interactive_all_data, 0,
            sizeof(self_control_interactive_all_data_t));
        memcpy((char*)&referee_recv_mesg.self_control_interactive_all_data,
            data,
            sizeof(self_control_interactive_all_data_t));
        pub_self_control_interactive_all_data_.publish(referee_recv_mesg.self_control_interactive_all_data);
    } break;
    case frame_cmd_id_e::ROBOT_COMMAND_ID: { // 小地图交互数据，cmd_id == 0x0303
        memcpy((char*)&referee_recv_mesg.robot_command,
            data, sizeof(map_command_t));
        pub_map_command_.publish(referee_recv_mesg.robot_command);
    } break;
    case frame_cmd_id_e::KEY_AND_MOUSE_ID: { // 客户端下发鼠标键盘信息
        memcpy((char*)&referee_recv_mesg.key_and_mouse,
            data, sizeof(key_and_mouse_t));
        pub_key_and_mouse_.publish(referee_recv_mesg.key_and_mouse);
    } break;
    case frame_cmd_id_e::ROBOT_GROUND_L0C: {
        memcpy((char*)&referee_recv_mesg.gRobotPosition,
            data, sizeof(ground_robot_position_t));
        pub_ground_robot_position_.publish(referee_recv_mesg.gRobotPosition);
    } break;
    case frame_cmd_id_e::RADAR_PROGRESS_ID: {
        memcpy((char*)&referee_recv_mesg.RadarMark,
            data, sizeof(radar_mark_data_t));
        pub_radar_mark_data.publish(referee_recv_mesg.RadarMark);
    } break;
    case frame_cmd_id_e::SENTRY_INFO_ID: {
        memcpy((char*)&referee_recv_mesg.SentryInfo,
            data, sizeof(sentry_info_t));
        pub_sentry_info_.publish(referee_recv_mesg.SentryInfo);
    } break;
    case frame_cmd_id_e::RADAR_INFO_ID: {
        memcpy((char*)&referee_recv_mesg.radar_info,
            data, sizeof(radar_info_t));
        pub_radar_info_.publish(referee_recv_mesg.radar_info);
    } break;
    default:
        break;
    }
}

void Referee::solve_referee_data()
{
    // 5 byte header)(1 byte header + 2 byte data_length + 1 byte seq + 1 byte CRC8) + 2 byte cmd_id + n byte data + 2 byte CRC16

    uint8_t temp_header[5];
    static uint8_t final_packet[512]; // 用于存放最终 pop 出来的完整包

    while (true) {
        if (uart_.ring_buf_readable_size() < 1) {
            return;
        }

        uint8_t sof = 0;
        uart_.peek_data(&sof, 1);

        if (sof != FrameHeaderSOF) {
            uint8_t dummy;
            uart_.peek_data(&dummy, 1);
            continue;
        }

        if (uart_.ring_buf_readable_size() < 5) {
            return;
        }

        uart_.peek_data(temp_header, 5);

        if (!algorithm::verify::CrcCalculator::VerifyCRC8CheckSum(temp_header, 5)) {
            uint8_t dummy;
            uart_.peek_data(&dummy, 1);
            continue;
        }

        uint16_t data_length = (static_cast<uint16_t>(temp_header[2]) << 8) | temp_header[1];

        uint16_t total_packet_len = data_length + 9;

        if (total_packet_len > PROTOCAL_FRAME_MAX_SIZE) {
            uint8_t dummy;
            uart_.peek_data(&dummy, 1);
            continue;
        }

        if (uart_.ring_buf_readable_size() < total_packet_len) {
            return;
        }

        uart_.pop_data(final_packet, total_packet_len);

        if (algorithm::verify::CrcCalculator::VerifyCRC16CheckSum(final_packet, total_packet_len)) {
            uint16_t cmd_id = (static_cast<uint16_t>(final_packet[6]) << 8) | final_packet[5];
            auto id = static_cast<frame_cmd_id_e>(cmd_id);
            update_pub_msg(id, &final_packet[7]);

            host_referee_origin_data_.data_len = total_packet_len;
            std::memcpy(host_referee_origin_data_.data, final_packet, total_packet_len);
            host_referee_origin_pub_.publish(host_referee_origin_data_);
        }
    }
}

void Referee::run()
{
    auto readable = uart_.ring_buf_readable_size();
    if (readable == 0)
        return;

    solve_referee_data();
}
}
