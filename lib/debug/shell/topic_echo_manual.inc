// Manual topic echo registrations.
// Add custom field order, filtered fields, or array preview rules here.

REGISTER_TOPIC_ECHO(MotorInfo,
    TOPIC_ECHO_FIELD(angle),
    TOPIC_ECHO_FIELD(delta_angle),
    TOPIC_ECHO_FIELD(speed),
    TOPIC_ECHO_FIELD(torque),
    TOPIC_ECHO_FIELD(temp))

REGISTER_TOPIC_ECHO(CapInfo,
    TOPIC_ECHO_FIELD(status),
    TOPIC_ECHO_FIELD(chassis_power),
    TOPIC_ECHO_FIELD(referee_power),
    TOPIC_ECHO_FIELD(chassis_power_limit),
    TOPIC_ECHO_FIELD(cap_energy))

REGISTER_TOPIC_ECHO(IMUInfo,
    TOPIC_ECHO_ARRAY_FIELD(euler),
    TOPIC_ECHO_ARRAY_FIELD(accel),
    TOPIC_ECHO_ARRAY_FIELD(gyro))

REGISTER_TOPIC_ECHO(ET08ARemoteInfo,
    TOPIC_ECHO_ARRAY_FIELD(ch),
    TOPIC_ECHO_ARRAY_FIELD(s))

REGISTER_TOPIC_ECHO(DT7RemoteInfo,
    TOPIC_ECHO_ARRAY_FIELD(ch),
    TOPIC_ECHO_ARRAY_FIELD(s))

REGISTER_TOPIC_ECHO(VTMRemoteInfo,
    TOPIC_ECHO_ARRAY_FIELD(ch),
    TOPIC_ECHO_FIELD(mode_sw),
    TOPIC_ECHO_ARRAY_FIELD(press_sw),
    TOPIC_ECHO_ARRAY_FIELD(mouse),
    TOPIC_ECHO_ARRAY_FIELD(mouse_press),
    TOPIC_ECHO_FIELD(key_v))

REGISTER_TOPIC_ECHO(GimbalRef,
    TOPIC_ECHO_FIELD(yaw_offset),
    TOPIC_ECHO_FIELD(pitch_abs),
    TOPIC_ECHO_FIELD(state))

REGISTER_TOPIC_ECHO(ChassisRef,
    TOPIC_ECHO_FIELD(chassis_vx),
    TOPIC_ECHO_FIELD(chassis_vy),
    TOPIC_ECHO_FIELD(chassis_vz),
    TOPIC_ECHO_FIELD(state),
    TOPIC_ECHO_FIELD(mode))

REGISTER_TOPIC_ECHO(ShootRef,
    TOPIC_ECHO_FIELD(fri_on),
    TOPIC_ECHO_FIELD(pluck_on),
    TOPIC_ECHO_FIELD(state))

REGISTER_TOPIC_ECHO(GimbalCMD,
    TOPIC_ECHO_FIELD(yaw_motor_torque),
    TOPIC_ECHO_FIELD(pitch_motor_torque),
    TOPIC_ECHO_FIELD(big_yaw_motor_torque))

REGISTER_TOPIC_ECHO(ChassisCMD,
    TOPIC_ECHO_ARRAY_FIELD(chassis_motor))

REGISTER_TOPIC_ECHO(ShootCMD,
    TOPIC_ECHO_ARRAY_FIELD(fri_motor_torque),
    TOPIC_ECHO_FIELD(pluck_motor_torque))

REGISTER_TOPIC_ECHO(HostChassisCmdData,
    TOPIC_ECHO_FIELD(linear_x),
    TOPIC_ECHO_FIELD(linear_y),
    TOPIC_ECHO_FIELD(angular_z))

REGISTER_TOPIC_ECHO(HostBigBuffCmdData,
    TOPIC_ECHO_FIELD(shoot_count))

REGISTER_TOPIC_ECHO(HostGimbalCmdData,
    TOPIC_ECHO_FIELD(mode),
    TOPIC_ECHO_FIELD(fire),
    TOPIC_ECHO_FIELD(yaw),
    TOPIC_ECHO_FIELD(yaw_vel),
    TOPIC_ECHO_FIELD(yaw_acc),
    TOPIC_ECHO_FIELD(pitch),
    TOPIC_ECHO_FIELD(pitch_vel),
    TOPIC_ECHO_FIELD(pitch_acc))

REGISTER_TOPIC_ECHO(HostChassisTwistData,
    TOPIC_ECHO_FIELD(linear_x),
    TOPIC_ECHO_FIELD(linear_y),
    TOPIC_ECHO_FIELD(angular_z))

REGISTER_TOPIC_ECHO(HostBigBuffStateData,
    TOPIC_ECHO_FIELD(already_shoot_count))

REGISTER_TOPIC_ECHO(HostGimbalStateData,
    TOPIC_ECHO_FIELD(enemy_color),
    TOPIC_ECHO_ARRAY_FIELD(q),
    TOPIC_ECHO_FIELD(yaw),
    TOPIC_ECHO_FIELD(yaw_vel),
    TOPIC_ECHO_FIELD(pitch),
    TOPIC_ECHO_FIELD(pitch_vel),
    TOPIC_ECHO_FIELD(big_yaw_relative_to_yaw_angle),
    TOPIC_ECHO_FIELD(bullet_speed),
    TOPIC_ECHO_FIELD(bullet_count))

REGISTER_TOPIC_ECHO(HostRefereeOriginData,
    TOPIC_ECHO_FIELD(data_len),
    TOPIC_ECHO_COUNTED_ARRAY_FIELD(data, data_len, 16))
