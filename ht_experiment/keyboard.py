"""Keyboard intent mapping, independent of GUI, ROS, SSH and hardware."""
import math


def velocity_from_keys(keys, limits):
    if 'space' not in keys:
        return (0., 0., 0., False)
    v,w=limits['max_linear'],limits['max_yaw']
    vx=v*(('w' in keys)-('s' in keys))
    vy=v*(('q' in keys)-('e' in keys)) if limits['allow_lateral'] else 0.
    wz=w*(('a' in keys)-('d' in keys)) if limits['allow_turn'] else 0.
    length=math.hypot(vx,vy)
    if length>v:vx*=v/length;vy*=v/length
    return vx,max(-.05,min(.05,vy)),wz,True


REASONS={
    'read_only':'只读监测', 'not_armed':'等待人工使能', 'operator_stop':'已请求停止',
    'armed_waiting_for_deadman':'已使能，等待空格与方向键', 'deadman_released':'空格已松开',
    'command_active':'正在处理键盘指令', 'feedback_timeout':'底盘反馈过期',
    'bms_feedback_timeout':'BMS 反馈过期', 'stop_button':'物理急停按下',
    'remote_control_stop':'遥控急停', 'software_stop':'底盘软件停止状态',
    'front_collision':'前碰撞标志', 'rear_collision':'后碰撞标志',
    'motor_drive_error':'驱动错误', 'motor_encoder_error':'编码器错误',
    'motor_drive_offline':'电机离线', 'bms_offline':'BMS 离线', 'bms_warning':'BMS 告警',
    'bms_warning_detail_timeout':'BMS 告警详情缺失或过期，不能使用试验例外',
    'bms_warning_not_allowed':'出现试验范围外的 BMS 告警，已停止',
    'bms_warning_unclassified':'BMS 告警与详情不一致，已停止',
    'bms_discharge_mos_closed':'BMS 放电开关关闭', 'bms_state_unknown':'BMS 充放电状态未知',
    'battery_charging':'正在充电，禁止使能', 'battery_empty':'BMS 电量为零',
    'motor_error_code':'电机错误字非零', 'feedback_overspeed':'反馈速度超限',
    'control_mode_changed':'控制模式发生变化', 'command_timeout':'指令超时，需重新使能',
    'pulse_limit_rearm_required':'单次运动时间已到，需重新使能',
    'pulse_limit_release_required':'点动已到时；松开空格后可再次点动（保持使能）',
    'parameters_updated_rearm_required':'参数已更新，需重新使能',
    'parameters_updated_release_required':'参数已更新并停车；松开空格后可继续，保持使能',
    'control_mode_changed_release_required':'控制模式变化，已停车；松开空格再按可继续，保持使能',
    'operator_pause_release_required':'已暂停，保持使能；松开空格再按继续',
    'command_timeout_release_required':'指令暂时中断，已停车并保持使能；恢复后松开空格再按',
    'expired_network_command_release_required':'旧网络指令已丢弃，已停车并保持使能；松开空格再按',
    'turn_stop_not_confirmed_release_required':'转向前未确认停稳，已停车；松开空格后重试，保持使能',
    'turn_angle_feedback_missing_release_required':'转向轮角反馈缺失或过期，已停车；反馈恢复后松开空格再按',
    'turn_alignment_timeout_release_required':'未确认四轮稳定且低速起转，已停车；检查反馈后松开空格再按',
    'turn_wheels_changed_release_required':'原地转向中轮角明显变化，已停车；检查反馈后松开空格再按',
    'expired_network_command':'网络指令已过期', 'invalid_or_rejected_command':'指令被拒绝',
    'session_finished':'本轮已结束', 'gateway_exception':'S600 网关异常',
}


def reason_text(reason):
    return REASONS.get(reason, str(reason)) if reason else '无阻止状态'
