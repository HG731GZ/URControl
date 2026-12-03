"""标准机器人 RTDE 状态字段与独立样本转换。"""

# 字段顺序同时用于机器人配方与日志；向量在采集时复制为独立列表。
ROBOT_FIELDS = (
    ("timestamp", "DOUBLE", "s", "机器人控制器运行时间"),
    ("runtime_state", "UINT32", None, "机器人程序运行状态"),
    ("actual_q", "VECTOR6D", "rad", "实际关节角"),
    ("actual_qd", "VECTOR6D", "rad/s", "实际关节角速度"),
    ("actual_TCP_pose", "VECTOR6D", ["m"] * 3 + ["rad"] * 3, "基座坐标下的实际 TCP 位姿"),
    ("safety_status_bits", "UINT32", None, "安全状态位"),
    ("robot_mode", "INT32", None, "机器人模式"),
    ("safety_mode", "INT32", None, "安全模式"),
    ("robot_status_bits", "UINT32", None, "机器人状态位"),
    ("speed_scaling", "DOUBLE", "比例", "轨迹限速比例"),
    ("target_speed_fraction", "DOUBLE", "比例", "目标速度比例"),
    ("actual_TCP_speed", "VECTOR6D", ["m/s"] * 3 + ["rad/s"] * 3, "实际 TCP 速度"),
    ("actual_TCP_force", "VECTOR6D", ["N"] * 3 + ["N*m"] * 3, "RTDE 实际 TCP 力和力矩；不是补偿关节力矩"),
    ("actual_current", "VECTOR6D", "A", "实际关节电流；不等同于补偿关节力矩"),
    ("actual_current_as_torque", "VECTOR6D", "N*m", "实际电流换算的六轴 raw 力矩，保留重力、摩擦等分量；不是补偿关节力矩"),
    ("joint_temperatures", "VECTOR6D", "摄氏度", "关节温度"),
    ("target_q", "VECTOR6D", "rad", "控制器轨迹目标关节角；不等同于脚本 q_cmd"),
    ("target_qd", "VECTOR6D", "rad/s", "控制器轨迹目标关节角速度"),
    ("joint_position_deviation_ratios", "VECTOR6D", "比例", "各关节位置偏差比例；达到 1 对应 C153/C159 保护停止条件"),
    ("collision_detection_ratios", "VECTOR6D", "比例", "各关节碰撞检测比例；达到 1 对应 C157/C158 保护停止条件"),
    ("actual_execution_time", "DOUBLE", "ms", "控制器实时线程执行耗时"),
    ("tcp_offset", "VECTOR6D", ["m"] * 3 + ["rad"] * 3, "TCP 相对法兰的配置偏移"),
    ("payload", "DOUBLE", "kg", "当前负载质量"),
    ("payload_cog", "VECTOR3D", "m", "当前负载质心"),
    ("payload_inertia", "VECTOR6D", "kg*m^2", "当前负载惯性张量"),
)

def robot_sample(state) -> dict:
    """提取独立机器人状态，不保留 RTDE 接收对象及其中的向量引用。"""
    result = {}
    for name, field_type, _, _ in ROBOT_FIELDS:
        value = getattr(state, name)
        if field_type.startswith("VECTOR"):
            result[name] = list(value)
        elif field_type in ("INT32", "UINT32"):
            result[name] = int(value)
        else:
            result[name] = float(value)
    return result


