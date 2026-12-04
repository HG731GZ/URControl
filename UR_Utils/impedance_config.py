"""六关节 K/D 阻抗的 SI 参数契约；2026-12-03 急停超调实机调参默认值。"""

from copy import deepcopy
import math
import re
from pathlib import Path

from UR_Utils.impedance_telemetry import VERSION as REGISTER_PROTOCOL_VERSION

POSITION_FOLLOW = "rate_limited_position"
POSITION_VELOCITY = "critically_damped_position_velocity"
PRESET_VERSION = 5

DEFAULTS = {
    "JOINT_K": [1200.0, 1200, 1200, 600, 600, 600],
    "JOINT_D": [120.0, 150, 80, 30, 30, 30],
    "TAU_MAX_NM": [24.0, 32, 24, 12, 12, 12],
    "TAU_RATE_MAX_NM_S": [900.0, 1200, 900, 300, 300, 300],
    "REF_MAX_QD_RAD_S": [0.8235294117647058, 0.8235294187633195, 0.8235294187633195, 1.0, 1.0, 1.0],
    "TELEOP_REF_OMEGA_RAD_S": [40.0] * 6,
    "TELEOP_REF_MODE": POSITION_FOLLOW,
    "TELEOP_FOLLOW_V_RAD_S": [0.8235294117647058] * 3 + [1.0] * 3,
    "TELEOP_FOLLOW_A_RAD_S2": [30, 30, 30, 60, 60, 60],
    "TELEOP_FOLLOW_T_S": [0.08, 0.10, 0.08, 0.05, 0.05, 0.05],
    "REF_MAX_QDD_RAD_S2": [30.0, 30.0, 30.0, 60.0, 60.0, 60.0],
    "JOINT_POSITION_LIMIT_RAD": [6.283185307179586, 6.283185307179586, 6.283185307179586, 6.283185307179586, 6.283185307179586, 6.283185307179586],
    "ACTUAL_MAX_QD_RAD_S": [1.2, 1.2, 1.2, 1.2, 1.2, 1.2],
    "VISCOUS_SCALE": [1.0] * 6,
    "COULOMB_SCALE": [0.8, 0.8, 0.8, 1.0, 1.0, 1.0],
    "SOURCE_TIMEOUT_S": 0.25,
    "HEARTBEAT_TIMEOUT_S": 0.2,
    "FEEDBACK_TIMEOUT_S": 0.25,
    "SEND_TIMEOUT_S": 0.02,
    "HARD_WATCHDOG_HZ": 1.0,
    "STOP_ACCEL_RAD_S2": 8.0,
    "STOP_TIMEOUT_S": 4.0,
    "STATIONARY_QD_RAD_S": 0.01,
    "STOP_CONFIRM_S": 0.1,
    "START_TOLERANCE_RAD": 0.003,
    "RAMP_S": 0.5,
    "START_TIMEOUT_S": 8.0,
    "END_HOLD_S": 1.0,
    "END_SETTLE_TIMEOUT_S": 5.0,
    "PLAYBACK_MAX_LAG_S": 0.1,
    "CYCLE_MAX_S": 0.010,
    "EXPECTED_TCP_OFFSET": [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
}


def snapshot():
    return deepcopy(DEFAULTS)


def teleop_work_speed_limits(cfg):
    """当前遥操作参考模式中，供参考运动和位置追赶共用的各轴速度上限。"""
    if cfg["TELEOP_REF_MODE"] == POSITION_FOLLOW:
        return cfg["TELEOP_FOLLOW_V_RAD_S"]
    return cfg["REF_MAX_QD_RAD_S"]


def reference_motion_limits(cfg, reference_source):
    """连续文件轨迹与主端共用遥操作参考限值；servoJ 和阶跃使用通用参数。"""
    if reference_source in ("teleop", "trajectory"):
        acceleration = (cfg["TELEOP_FOLLOW_A_RAD_S2"]
                        if cfg["TELEOP_REF_MODE"] == POSITION_FOLLOW else cfg["REF_MAX_QDD_RAD_S2"])
        return teleop_work_speed_limits(cfg), acceleration
    return cfg["REF_MAX_QD_RAD_S"], cfg["REF_MAX_QDD_RAD_S2"]


def validate(config=None, *, reference_source=None):
    cfg = snapshot() if config is None else deepcopy(config)
    if set(cfg) != set(DEFAULTS):
        raise ValueError(f"参数键不匹配：{set(cfg)^set(DEFAULTS)}")
    for key, default in DEFAULTS.items():
        value = cfg[key]
        if key == "TELEOP_REF_MODE":
            if value not in (POSITION_FOLLOW, POSITION_VELOCITY):
                raise ValueError("未知遥操作参考模式")
        elif isinstance(default, list):
            if len(value) != 6 or any(not math.isfinite(float(x)) for x in value):
                raise ValueError(f"{key} 必须是六个有限数")
            cfg[key] = [float(x) for x in value]
            if key in ("VISCOUS_SCALE", "COULOMB_SCALE"):
                if any(not 0 <= x <= 1 for x in cfg[key]):
                    raise ValueError(f"{key} 摩擦补偿比例必须在 0～1 范围内")
            elif key != "EXPECTED_TCP_OFFSET" and any(x <= 0 for x in value):
                raise ValueError(f"{key} 必须为正")
        else:
            cfg[key] = float(value)
            if not math.isfinite(cfg[key]) or cfg[key] <= 0:
                raise ValueError(f"{key} 不合法")
    if any(not 0.01 <= x <= 60 for x in cfg["TELEOP_REF_OMEGA_RAD_S"]):
        raise ValueError("遥操作参考带宽应在 0.01～60 rad/s 范围内")
    if reference_source in ("teleop", "trajectory"):
        limits = zip(teleop_work_speed_limits(cfg), cfg["ACTUAL_MAX_QD_RAD_S"])
        for axis, (work, stop) in enumerate(limits, 1):
            if work >= stop:
                raise ValueError(
                    f"遥操作 J{axis} 工作速度上限 {work:g} rad/s 必须低于实际速度停止阈值 {stop:g} rad/s"
                )
    if not 0.002 < cfg["CYCLE_MAX_S"] <= 0.010:
        raise ValueError("循环间隔门槛须大于 2 ms 且不超过 10 ms")
    braking = max(cfg["ACTUAL_MAX_QD_RAD_S"]) / cfg["STOP_ACCEL_RAD_S2"]
    if cfg["HEARTBEAT_TIMEOUT_S"] + braking + 0.1 >= 1 / cfg["HARD_WATCHDOG_HZ"]:
        raise ValueError("软件失联、制动和余量超过硬看门狗预算")
    return cfg


def read_preset(data):
    version = data.get("schema_version")
    if data.get("record_type") != "joint_impedance_preset" or version not in (2, 3, 4, PRESET_VERSION):
        raise ValueError("需要 joint_impedance_preset v2～v5 预设")
    return read_saved_parameters(data["parameters"], version)


def read_saved_parameters(cfg, version=None):
    """读取预设或播放入口的参数快照，旧文件保留原有的参考模式与各轴调参值。"""
    if version != PRESET_VERSION:
        # 旧版预设的相对包络和来源步长字段已退出控制契约。
        cfg = {key: value for key, value in cfg.items()
               if key not in ("MAX_SOURCE_STEP_RAD", "ENVELOPE_RAD")}
    if version == 2 or (version is None and "TELEOP_REF_MODE" not in cfg):
        added = {k for k in DEFAULTS if k.startswith("TELEOP_FOLLOW_") or k == "TELEOP_REF_MODE"}
        if set(cfg) != DEFAULTS.keys() - added:
            raise ValueError("v2 阻抗参数键不匹配")
        cfg = {**cfg, **{k: deepcopy(DEFAULTS[k]) for k in added}, "TELEOP_REF_MODE": POSITION_VELOCITY}
    return validate(cfg)


def render_script(config, run_id, reference_source="trajectory"):
    if reference_source not in ("teleop", "trajectory", "step"):
        raise ValueError("未知阻抗目标源")
    cfg = validate(config, reference_source=reference_source)
    teleop_control = reference_source in ("teleop", "trajectory")
    follow = teleop_control and cfg["TELEOP_REF_MODE"] == POSITION_FOLLOW
    vmax, amax = reference_motion_limits(cfg, reference_source)
    script = (
        Path(__file__)
        .with_name("scripts")
        .joinpath("impedance_control.script")
        .read_text()
    )
    constants = dict(
        cfg,
        REGISTER_PROTOCOL_VERSION=REGISTER_PROTOCOL_VERSION,
        POSITION_FOLLOW=follow,
        VMAX=vmax,
        AMAX=amax,
    )
    constants["FOLLOW_T_EFF"] = [max(t, 2*v/a) for t, v, a in zip(
        cfg["TELEOP_FOLLOW_T_S"], cfg["TELEOP_FOLLOW_V_RAD_S"], cfg["TELEOP_FOLLOW_A_RAD_S2"])]
    for key, value in constants.items():
        script = script.replace("{{" + key + "}}", str(value))
    script = script.replace("{{RUN_ID}}", str(int(run_id)))
    script = script.replace("{{DIRECT_STEP}}", str(reference_source == "step"))
    script = script.replace("{{TELEOP_CONTROL}}", str(teleop_control))
    script = script.replace("{{UDP_SOURCE}}", str(reference_source == "teleop"))
    if "{{" in script:
        raise ValueError("脚本包含未替换的参数")
    # 展开固定六轴循环，使 URScript 指令计算保持在 2 ms 周期内。
    lines = script.splitlines()
    while any("while j < 6:" in line for line in lines):
        begin = next(i for i, line in enumerate(lines) if "while j < 6:" in line)
        depth, end = 1, begin + 1
        while depth:
            stripped = lines[end].strip()
            if stripped.startswith(("if ", "while ", "def ", "thread ")):
                depth += 1
            if stripped == "end":
                depth -= 1
            end += 1
        body = [
            line for line in lines[begin + 1 : end - 1] if line.strip() != "j = j+1"
        ]
        expanded = []
        for axis in range(6):
            expanded.extend(re.sub(r"\bj\b", str(axis), line) for line in body)
        if lines[begin - 1].strip() == "local j = 0":
            begin -= 1
        lines[begin:end] = expanded
    script = "\n".join(lines) + "\n"
    return script
