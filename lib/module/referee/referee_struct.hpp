#pragma once

#include <stdint.h>

constexpr uint8_t PROTOCAL_FRAME_MAX_SIZE = 128; // 整个交互数据的包总共长最大为 128 个字节
constexpr uint8_t FrameHeaderSOF = 0xA5;
constexpr uint8_t student_interactive_data_max_length = 112; // 发送的内容数据段最大为 112。

#pragma pack(1)

// 哨兵自定义信息
struct s_sentry_msg {
    uint8_t decide_relife : 1;
    uint8_t buy_life : 1;
    uint16_t buy_bullet : 11;
    uint8_t apply_for_bullet : 4;
    uint8_t remote_blood : 4;
    uint8_t posture : 2;
    uint8_t active_energy_mechanism : 1;
    uint16_t none : 8;
};

struct s_sentry_msg_return_t_1 {
    uint16_t local_buy_bullet_success : 11;
    uint8_t apply_for_bullet_success : 4;
    uint8_t remote_blood_success : 4;
    uint8_t relife_free : 1;
    uint8_t relife_remote : 1;
    uint16_t remote_relife_cost : 10;
    uint8_t none : 1;
};

struct s_sentry_msg_return_t_2 {
    uint8_t disengagement_flag : 1;
    uint16_t edeemable_quantity_17mm : 11;
    uint8_t none : 4;
};

struct s_sentry_msg_return_t {
    s_sentry_msg_return_t_1 sentry_msg_return_1;
    s_sentry_msg_return_t_2 sentry_msg_return_2;
};
struct robot_interaction_data_t {
    uint16_t data_cmd_id;
    uint16_t sender_id;
    uint16_t receiver_id;
    s_sentry_msg sentryMsg;
};

struct frame_header_t {
    uint8_t SOF; // 数据帧起始字节，固定值为0xA5;
    uint16_t DataLength; // 数据帧内Data长度;
    uint8_t Seq; // 包序号;
    uint8_t CRC8; // 帧头CRC8;
}; // 一个完整的通信帧里面的帧头详细定义

enum class frame_cmd_id_e : uint16_t {
    GAME_STATE_ID = 0x0001, // 比赛状态（1Hz）///////更新为1Hz
    GAME_RESULT_ID = 0x0002, // 比赛结果
    ROBOT_HP_ID = 0x0003, // 机器人血量数据（3Hz）
    FIELD_EVENT_ID = 0x0101, // 场地事件，1HZ///////更新为1Hz
    SUPPLY_ACTION_ID = 0x0102, // 补给站动作标识
    REFEREE_WARNING_ID = 0x0104, // 裁判警告数据//////判罚/判负时直接触发发送，其余时间1HZ
    DART_FIRE_COUNTDOWN = 0x0105, // 飞镖发射数据相关，1HZ发送
    ROBOT_STATE_ID = 0x0201, // 机器人状态（10Hz）
    REALTIME_POWER_ID = 0x0202, // 实时功率热量（50Hz）
    ROBOT_POSITION_ID = 0x0203, // 机器人位置（1Hz）///////更新为1Hz
    ROBOT_BUFF_ID = 0x0204, // 机器人增益（3Hz）
    DRONE_POWER_ID = 0x0205, // 空中支援时间数据，1HZ
    ROBOT_HURT_ID = 0x0206, // 伤害数据
    ROBOT_SHOOT_ID = 0x0207, // 射击数据
    SURPLUS_BULLET_ID = 0x0208, // 剩余子弹数（哨兵和空中机器人）////允许发弹量，更新为哨、英、步、空
    ROBOT_RFID_STATE = 0x0209, // 机器人RFID状态，3HZ周期发送
    ROBOT_OPERATOR_CMD = 0x020A, // 飞镖机器人客户端指令数据，3HZ
    ROBOT_GROUND_L0C = 0x020B, // 地面机器人位置数据，1HZ
    RADAR_PROGRESS_ID = 0x020C, // 雷达表及进度数据，1HZ
    SENTRY_INFO_ID = 0x020D, // 哨兵自主决策信息同步，1HZ
    RADAR_INFO_ID = 0x020E, // 雷达自主决策信息同步，1HZ
    ROBOT_INTERACTIVE_ID = 0x0301, // 机器人间交互，发送触发（上限30Hz）
    SELF_CONTROL_INTERACTIVE_ID = 0x0302, // 自定义控制器与机器人交互数据////////图传链路（上限30Hz）
    ROBOT_COMMAND_ID = 0x0303, // 客户端小地图交互数据
    KEY_AND_MOUSE_ID = 0x0304, // 键鼠信息//////////////////图传链路（30Hz）
    RADAR_SEND_MAP_ID = 0x0305, // 小地图/////////////接收雷达数据（上限5Hz）
    ALL_FLAG = 0x4000,
    Clear_Flag = 0x00,
};

struct RefereeFullFrame_t {
    frame_header_t header;
    frame_cmd_id_e frame_cmd_id;
    uint8_t data[PROTOCAL_FRAME_MAX_SIZE];
    uint16_t frame_tail;
};
// 一个完整的通信帧格式

/////////////////////////////////////////下面是cmd_id对应的数据格式
// 比赛状态数据，cmd_id == 0x0001
// 这里返回比赛时间
struct game_state_t { // 字节对齐，https://blog.csdn.net/weibo1230123/article/details/84106028
    uint8_t game_type : 4; // 1是机甲大师赛，2是机甲大师单项赛，3是人工智能挑战赛 4是3V3赛 5是步兵对抗赛
    uint8_t game_progress : 4; // 0是未开始比赛，1是准备阶段，2是15S自检阶段，3是5S倒计时，4是对战中，5是比赛结算中
    uint16_t stage_remain_time; // 比赛剩余时间
    uint64_t sync_time_stamp; // 机器人接收到该指令的精确 Unix 时间
};

// 比赛结果，cmd_id == 0x0002
struct game_result_t {
    uint8_t winner; // 0 平局 1 红方胜利 2 蓝方胜利
};

// 机器人血量数据，cmd_id == 0x0003
struct game_robot_HP_t {
    uint16_t red_1_robot_HP; // 红 1 英雄机器人血量。若该机器人未上场或者被罚下，则血量为 0
    uint16_t red_2_robot_HP; // 红 2 工程机器人血量
    uint16_t red_3_robot_HP; // 红 3 步兵机器人血量
    uint16_t red_4_robot_HP; // 红 4 步兵机器人血量
    uint16_t red_5_robot_HP; // 红 5 步兵机器人血量
    uint16_t red_7_robot_HP; // 红 7 哨兵机器人血量
    uint16_t red_outpost_HP; // 红方前哨站血量
    uint16_t red_base_HP; // 红方基地血量
    uint16_t blue_1_robot_HP; // 蓝
    uint16_t blue_2_robot_HP;
    uint16_t blue_3_robot_HP;
    uint16_t blue_4_robot_HP;
    uint16_t blue_5_robot_HP;
    uint16_t blue_7_robot_HP;
    uint16_t blue_outpost_HP;
    uint16_t blue_base_HP;
};

// 场地事件，cmd_id == 0x0101
struct event_data_t {
    uint32_t event_data;
};

// 补给站动作，cmd_id == 0x0102
struct ext_supply_projectile_action_t {
    uint8_t reserved; // 保留
    uint8_t supply_robot_id; // 1段：0机器人无补弹 1红方英雄机器人补弹 3/4/5红方步兵补弹 101蓝方英雄补弹 103/104/105蓝方步兵补弹
    uint8_t supply_projectile_step; // 2段：出弹口开闭 0关闭 1准备中 2弹丸释放
    uint8_t supply_projectile_num; // 3段：数字对应弹丸
};

// 请求补弹，cmd_id == 0x0103，（RM对抗赛尚未开放）
// typedef __packed struct {
//     uint8_t supply_projectile_id;
//     uint8_t supply_robot_id;
//     uint8_t supply_num;
// } ext_supply_projectile_booking_t;

// 警告信息，cmd_id == 0x0104
struct referee_warning_t {
    uint8_t level; // 己方最后一次受到判罚的等级, 1：双方黄牌 2：黄牌 3：红牌 4：判负
    uint8_t offending_robot_id; // 己方最后一次受到判罚的违规机器人 ID。
    uint8_t count; // 己方最后一次受到判罚的违规机器人对应判罚等级的违规次数（开局默认为 0）
};
// 飞镖发射口倒计时，cmd_id == 0x0105
struct dart_info_t {
    uint8_t dart_remaining_time; // 己方飞镖发射剩余时间
    uint16_t dart_info;
};

// 机器人状态，cmd_id == 0x0201
// 大于100是蓝色，小于100是红色
struct robot_status_t {
    uint8_t robot_id;
    uint8_t robot_level;
    uint16_t current_HP;
    uint16_t maximum_HP;
    uint16_t shooter_barrel_cooling_value; // 机器人枪口热量每秒冷却值
    uint16_t shooter_barrel_heat_limit; // 机器人枪口热量上限
    uint16_t chassis_power_limit; // 底盘功率上限
    uint8_t power_management_gimbal_output : 1; // gimbal 口输出：0 为无输出，1 为 24V 输出
    uint8_t power_management_chassis_output : 1; // chassis 口输出：0 为无输出，1 为 24V 输出
    uint8_t power_management_shooter_output : 1; // shooter 口输出：0 为无输出，1 为 24V 输出
};
// 实时功率热量，cmd_id == 0x0202
struct power_heat_data_t {
    uint16_t reserved1;
    uint16_t reserved2;
    float reserved3;
    uint16_t buffer_energy;
    uint16_t shooter_17mm_barrel_heat;
    uint16_t shooter_42mm_barrel_heat;
};

// 机器人位置，cmd_id == 0x0203
struct robot_pos_t {
    float x;
    float y;
    float angle;
};

// 机器人增益，cmd_id == 0x0204
struct buff_t {
    uint8_t recovery_buff; // 机器人回血增益（百分比，值为 10 表示每秒恢复血量上限的 10%）
    uint8_t cooling_buff; // 机器人枪口冷却倍率（直接值，值为 5 表示 5 倍冷却）
    uint8_t defence_buff; // 机器人防御增益（百分比，值为 50 表示 50%防御增益）
    uint8_t vulnerability_buff; // 机器人负防御增益（百分比，值为 30 表示-30%防御增益）
    uint16_t attack_buff; // 机器人攻击增益（百分比，值为 50 表示 50%攻击增益）
};

// 空中机器人能量状态，cmd_id == 0x0205
struct air_support_data_t {
    uint8_t airforce_status; // 空中机器人状态（0 为正在冷却，1 为冷却完毕，2 为正在空中支援）
    uint8_t time_remain; // 此状态的剩余时间,向下取整
};

// 伤害数据，cmd_id == 0x0206
struct hurt_data_t {
    uint8_t armor_id : 4;
    uint8_t HP_deduction_reason : 4; // 血量变化类型
};

// 射击数据，cmd_id == 0x0207
struct shoot_data_t {
    uint8_t bullet_type;
    uint8_t shooter_number; // 发射机构 ID
    uint8_t launching_frequency;
    float initial_speed;
};

// 剩余子弹数，cmd_id == 0x0208
struct projectile_allowance_t {
    uint16_t projectile_allowance_17mm;
    uint16_t projectile_allowance_42mm;
    uint16_t remaining_gold_coin;
    uint16_t projectile_allowance_fortress;
};

// 机器人 RFID 状态：0x0209。发送频率：1Hz，发送范围：单一机器人
struct rfid_status_t {
    uint32_t rfid_status; // bit 位值为 1/0 的含义是否已检测到该增益点 RFID 卡
};

// 飞镖机器人客户端指令数据：0x020A。发送频率：10Hz，发送范围：单一机器人
struct dart_client_cmd_t {
    uint8_t dart_launch_opening_status;
    uint8_t reserved;
    uint16_t target_change_time;
    uint16_t latest_launch_cmd_time;
};

// 地面机器人位置数据:0x020B。
struct ground_robot_position_t {
    float hero_x;
    float hero_y;
    float engineer_x;
    float engineer_y;
    float standard_3_x;
    float standard_3_y;
    float standard_4_x;
    float standard_4_y;
    float standard_5_x;
    float standard_5_y;
};
// 雷达标记位置数据:0x020C/////仅在被标记进度≥100 时发送进度具体值，被标记进度<100 时发送 0。
struct radar_mark_data_t {
    uint8_t mark_hero_progress; // 对方英雄机器人被标记进度：0-120
    uint8_t mark_engineer_progress;
    uint8_t mark_standard_3_progress;
    uint8_t mark_standard_4_progress;
    uint8_t mark_standard_5_progress;
    uint8_t mark_sentry_progress;
};
// 哨兵信息：0x020D
struct sentry_info_t {
    uint32_t sentry_info;
    uint16_t sentry_info_2;
};
// 雷达信息：0x020E。
struct radar_info_t {
    uint8_t radar_info;
};
/*
*bit 0-1：雷达是否拥有触发双倍易伤的机会，开局为 0，数值为雷达拥有触
发双倍易伤的机会，至多为 2
bit 2：对方是否正在被触发双倍易伤
 0：对方未被触发双倍易伤
 1：对方正在被触发双倍易伤
bit 3-7：保留
 *
 */
/////由于存在多个内容 ID，但整个 cmd_id 上行频率最大为 30Hz，请合理安排带宽。
////////////////////////////////////////////////上面是cmd_id对应的数据格式

////////////////////////////////////////////////下面是机器人间交互数据
// 对应的CMD_ID为ROBOT_INTERACTIVE_ID= 0x0301    //机器人间交互，发送触发

enum class Robots_ID_e {
    RedHero = 1, // 红方英雄
    RedEngineer = 2, // 红方工程
    RedInfantry1 = 3, // 红方步兵1
    RedInfantry2 = 4, // 红方步兵2
    RedInfantry3 = 5, // 红方步兵3
    RedAirplane = 6, // 红方无人机
    RedSentry = 7, // 红方哨兵
    RedRadar = 9, // 红方雷达
    ///< 新增
    Redoutpost = 10, // 红方前哨站
    Redbase = 11, // 红方基地

    BlueHero = 101, // 蓝方英雄
    BlueEngineer = 102, // 蓝方工程
    BlueInfantry1 = 103, // 蓝方步兵1
    BlueInfantry2 = 104, // 蓝方步兵2
    BlueInfantry3 = 105, // 蓝方步兵3
    BlueAirplane = 106, // 蓝方无人机
    BlueSentry = 107, // 蓝方哨兵
    BlueRadar = 109, // 蓝方雷达
    ///< 新增
    Blueoutpost = 110, // 蓝方前哨站
    Bluebase = 111, // 蓝方基地
};

enum class Robots_Type_e {
    Hero = 1, // 英雄
    Engineer = 2, // 工程
    Infantry = 3, // 步兵
};
// 选手端ID
enum class Operators_ID_e {
    RedHeroOperator = 0x0101, // 红方英雄
    RedEngineerOperator = 0x0102, // 红方工程
    RedInfantry1Operator = 0x0103, // 红方步兵1
    RedInfantry2Operator = 0x0104, // 红方步兵2
    RedInfantry3Operator = 0x0105, // 红方步兵3
    RedAirplaneOperator = 0x0106, // 红方无人机
    // RedSentryOperator = 7,//红方哨兵
    // RedRadarOperator = 8,//红方雷达

    BlueHeroOperator = 0x0165, // 蓝方英雄
    BlueEngineerOperator = 0x0166, // 蓝方工程
    BlueInfantry1Operator = 0x0167, // 蓝方步兵1
    BlueInfantry2Operator = 0x0168, // 蓝方步兵2
    BlueInfantry3Operator = 0x0169, // 蓝方步兵3
    BlueAirplaneOperator = 0x016A, // 蓝方无人机
    // BlueSentryOperator = 107,//蓝方哨兵
    // BlueRadarOperator = 108,//蓝方雷达
    ///< 新增
    RefereeServer = 0x8080 // 裁判系统服务器（用于哨兵和雷达自主决策指令）
}; // 操作手的ID

// 机器人间交互，包头
struct ext_student_interactive_header_data_t {
    uint16_t data_cmd_id; // 数据段的内容id，注意与整帧的cmd_id区分，各值意义见ext_student_interactive_data_cmd_id_e;
    uint16_t sender_ID;
    uint16_t receiver_ID;
    ///< 新增
    uint8_t user_data[student_interactive_data_max_length]; // 最大为112
};

// 下面定义数据段内容id的枚举
enum class ext_student_interactive_data_cmd_id_e {
    RobotCommunications = 0x0200, // 0x0200~0x02FF之间都认为是己方机器人互相通信通道
    ClientDeleteGraph = 0x0100, // 在客户端删除图形
    ClientAddOneGraph = 0x0101, // 在客户端绘制一个图形
    ClientAddTwoGraph = 0x0102, // 在客户端绘制三个图形
    ClientAddFiveGraph = 0x0103, // 在客户端绘制五个图形
    ClientAddSevenGraph = 0x0104, // 在客户端绘制七个图形
    ClientAddStringGraph = 0x0110, // 在客户端绘制字符图形
};

struct ext_client_custom_graphic_delete_t {
    uint8_t operate_tpye;
    uint8_t layer;
};
// 客户端删除图形

struct graphic_data_struct_t {
    uint8_t graphic_name[3]; // 图形名，
    uint32_t operate_type : 3; // 图像操作，0是空操作，1是增加图形，2是修改图形，3是删除图形
    uint32_t graphic_type : 3; // 图形类型，0是直线，1是矩形，2是整圆，3是椭圆，4是圆弧，5是浮点数，6是整型数，7是字符
    uint32_t layer : 4; // 图层数
    uint32_t color : 4; // 颜色
    ///< 新增下面2行和图形类型有关，需要查表
    uint32_t details_a : 9; // 起始角度
    uint32_t details_b : 9; // 终止角度

    uint32_t width : 10; // 宽度
    uint32_t start_x : 11; // 起点x坐标,[0,1920].左下角为（0,0）中央为（960,540）
    uint32_t start_y : 11; // 起点y坐标,0-1080
    ///< 新增下面3行和图形类型有关，需要查表
    uint32_t details_c : 10;
    uint32_t details_d : 11;
    uint32_t details_e : 11;
};
// 图形数据

struct ext_client_custom_graphic_single_t {
    graphic_data_struct_t grapic_data_struct;
};
// 客户端绘制一个图形

struct ext_client_custom_graphic_double_t {
    graphic_data_struct_t grapic_data_struct[2];
};
////客户端绘制二个图形

struct ext_client_custom_graphic_five_t {
    graphic_data_struct_t grapic_data_struct[5];
};
////客户端绘制五个图形

struct ext_client_custom_graphic_seven_t {
    graphic_data_struct_t grapic_data_struct[7];
};
////客户端绘制七个图形

struct ext_client_custom_character_t {
    graphic_data_struct_t grapic_data_struct;
    uint8_t data[30];
};
// 客户端绘制字符

/// 新增

// 哨兵自主决策指令：0x0120
struct sentry_cmd_t {
    uint32_t sentry_cmd;
};

// 雷达自主决策指令：0x0121
struct radar_cmd_t {
    uint8_t radar_cmd;
};

////////////////////////////////////////////////上面是机器人间交互数据
// 下面是自定义控制器命令交互数据
// SELF_CONTROL_INTERACTIVE_ID
#define self_control_interactive_data_max_length 30 // 发送的内容数据段最大为 30

// 下面是小地图交互数据，cmd_id == 0x0303
struct map_command_t {
    float target_position_x;
    float target_position_y;
    // float target_position_z;
    uint8_t command_keyboard;
    uint8_t target_robot_id;
    uint16_t cmd_source;
};

struct ext_client_map_command_t {
    uint16_t target_robot_ID;
    float target_position_x;
    float target_position_y;
}; // 客户端接收

/// 新增
///
///
///
// 选手端小地图可接收机器人数据
// 命令码 ID：0x0305
struct map_robot_data_t {
    uint16_t hero_position_x;
    uint16_t hero_position_y;
    uint16_t engineer_position_x;
    uint16_t engineer_position_y;
    uint16_t infantry_3_position_x;
    uint16_t infantry_3_position_y;
    uint16_t infantry_4_position_x;
    uint16_t infantry_4_position_y;
    uint16_t infantry_5_position_x;
    uint16_t infantry_5_position_y;
    uint16_t sentry_position_x;
    uint16_t sentry_position_y;
};

// 哨兵机器人或选择半自动控制方式的机器人可通过常规链路向对应的操作手选手端发送路径坐标数据，该路径会在小地图上显示。
// 命令码 ID：0x0307
struct map_data_t {
    uint8_t intention;
    uint16_t start_position_x;
    uint16_t start_position_y;
    int8_t delta_x[49];
    int8_t delta_y[49];
    uint16_t sender_id;
};

// 己方机器人可通过常规链路向己方任意选手端发送自定义的消息，该消息会在己方选手端特定位置显示。
// 命令码 ID：0x0308
struct custom_info_t {
    uint16_t sender_id;
    uint16_t receiver_id;
    uint8_t user_data[30];
};

/// 图传链路

// 自定义控制器，cmd_id == 0x0302
struct self_control_interactive_all_data_t {
    uint8_t Data[self_control_interactive_data_max_length];
};

// 下面是客户端下发鼠标键盘信息，cmd_id == 0x0304
struct key_and_mouse_t {
    int16_t mouse_x;
    int16_t mouse_y;
    int16_t mouse_z;
    int8_t left_button_down;
    int8_t right_button_down;
    uint16_t keyboard_value;
    uint16_t reserved;
};

/// 新增
///
// 非链路数据
// 操作手可使用自定义控制器模拟键鼠操作选手端（只影响选手端，感觉比较鸡肋）
struct custom_client_data_t {
    uint16_t key_value;
    uint16_t x_position : 12;
    uint16_t mouse_left : 4;
    uint16_t y_position : 12;
    uint16_t mouse_right : 4;
    uint16_t reserved;
};

///////////////////////////////////////////////////////////////////////////以上结构体已经把官方给的所有数据定义完毕，下面为方便操作定义结构体

struct receive_referee_t {
    game_state_t gameState; // 比赛状态信息
    game_result_t gameResult;
    game_robot_HP_t robotHP;
    event_data_t fieldEvent; // 场地事件
    ext_supply_projectile_action_t supplyAction; // 补给站动作
    referee_warning_t warning; // 警告信息
    dart_info_t DartRemainTime; // 飞镖发射口倒计时
    robot_status_t robotState; // 机器人状态
    power_heat_data_t powerHeat; // 实时功率热量
    robot_pos_t robotPosition; // 机器人位置
    buff_t robotBuff; // 机器人增益
    air_support_data_t air_support_data; ////空中机器人能量状态
    hurt_data_t robotHurt; // 伤害数据
    shoot_data_t robotShoot; // 射击数据
    projectile_allowance_t bulletRemaining; // 剩余子弹数，只针对无人机和哨兵
    rfid_status_t rfid_status; // 机器人 RFID 状态
    dart_client_cmd_t DartClientCmd; ////飞镖机器人客户端指令数据
    ground_robot_position_t gRobotPosition;
    radar_mark_data_t RadarMark;
    sentry_info_t SentryInfo;
    ext_student_interactive_header_data_t student_interactive_all_data; // 机器人间学生串口数据
    self_control_interactive_all_data_t self_control_interactive_all_data; // 自定义控制器命令交互数据
    map_command_t robot_command; // 小地图交互数据
    key_and_mouse_t key_and_mouse; // 鼠标和键盘数据
    /// 新增，命名可再规范
    radar_info_t radar_info; // 雷达信息
};
// 解包后获得的数据存在此结构体内

struct Referee_UndateFlag_t {
    uint32_t gameState; // 比赛状态信息
    uint32_t gameResult;
    uint32_t robotHP;
    uint32_t DartStatus; // 飞镖发射状态
    uint32_t BuffDebuffStatus; // 人工智能挑战赛加成与惩罚区状态
    uint32_t fieldEvent; // 场地事件
    uint32_t supplyAction; // 补给站动作
    uint32_t warning; // 警告信息
    uint32_t DartRemainTime; // 飞镖发射口倒计时
    uint32_t robotState; // 机器人状态
    uint32_t powerHeat; // 实时功率热量
    uint32_t robotPosition; // 机器人位置
    uint32_t robotBUFF; // 机器人增益
    uint32_t droneEnergy; ////空中机器人能量状态
    uint32_t robotHurt; // 伤害数据
    uint32_t robotShoot; // 射击数据
    uint32_t bulletRemaining; // 剩余子弹数，只针对无人机和哨兵
    uint32_t rfid_status; // 机器人 RFID 状态
    uint32_t DartClientCmd; ////飞镖机器人客户端指令数据
    uint32_t student_interactive_all_data; ////机器人间学生串口数据
    uint32_t self_control_interactive_all_data; // 自定义控制器命令交互数据
    uint32_t ext_robot_command; // 小地图交互数据
    uint32_t key_and_mouse; // 鼠标和键盘数据
    uint32_t radar_mark;
    uint32_t map_robot_data; // 小地图可接收机器人数据
    uint32_t SemiAuto_data; // 半自动控制机器人数据
    uint32_t sentry_info; // 哨兵自主决策指令
    uint32_t radar_info; // 雷达信息
    uint32_t g_robot_position; // 地面机器人位置数据
};

enum class graphic_graphic_tpye_e {
    Line = 0, // 直线
    Rectangle = 1, // 矩形
    Circle = 2, // 整圆
    Ellipse = 3, // 椭圆
    Arc = 4, // 圆弧
    GraphFloat = 5, // 浮点数
    GraphInt = 6, // 整数
    GraphChar = 7, // 字符
}; // 图形类型枚举
enum class graphic_layer_tpye_e {
    RedBlue = 0, // 红蓝色
    Yellow = 1, // 黄色
    Green = 2, // 绿色
    Orange = 3, // 橙色
    Purplish = 4, // 紫红色
    Pink = 5, // 粉色
    Cyan = 6, // 青色
    Black = 7, // 黑色
    White = 8, // 白色
}; // 图形颜色枚举

// 串口通信中尽量不要用到枚举类型，以免因为枚举所占空间大小而发生歧义
// 但这里用枚举确实方便
enum class graphic_operate_tpye_e {
    DoNothing = 0,
    AddGraph = 1,
    ReviseGraph = 2,
    DelGraph = 3,
}; // 图形操作类型枚举

#pragma pack()
