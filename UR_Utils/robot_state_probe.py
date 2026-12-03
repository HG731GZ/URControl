"""人工联调共用的只读状态检查与连续静止确认。"""

from math import isfinite
import socket
import time

from UR_Utils.robot_state_fields import ROBOT_FIELDS
from UR_Utils.rtde_script_transport import ScriptRTDE


def read_robot_state(host):
    """只读取得控制器身份和连续 300 ms 原始反馈，不查询或更改远程模式。"""
    dashboard = {}
    with socket.create_connection((host, 29999), timeout=3) as connection:
        connection.recv(4096)
        for command in ("running", "robotmode", "safetystatus", "PolyscopeVersion", "get loaded program"):
            connection.sendall((command + "\n").encode())
            dashboard[command] = connection.recv(4096).decode().strip()
    receiver = ScriptRTDE(host, buffer_limit_bytes=4096)
    try:
        receiver.connect()
        version = receiver.get_controller_version()
        names, types = [x[0] for x in ROBOT_FIELDS], [x[1] for x in ROBOT_FIELDS]
        receiver.send_output_setup(names, types, frequency=100)
        if not receiver.send_start():
            raise RuntimeError("只读状态同步启动失败")
        samples = []
        deadline = time.monotonic() + 3
        while len(samples) < 30 and time.monotonic() < deadline:
            state = receiver.receive()
            if state is not None:
                samples.append({name: getattr(state, name) for name in names})
            time.sleep(.001)
        if len(samples) != 30:
            raise RuntimeError("只读状态没有取得足够的新鲜样本")
        return {"robot_address": host, "dashboard": dashboard,
                "controller_version": version, "samples": samples}
    finally:
        receiver.disconnect()


def require_stopped(observation, speed_limit):
    """仅以时间持续推进、程序退出及六轴连续低速确认停止。"""
    samples = observation["samples"]
    if any(not all(isfinite(value) for value in (s["timestamp"], *s["actual_qd"])) for s in samples):
        raise RuntimeError("停止确认包含非有限时间或关节速度")
    if any(b["timestamp"] <= a["timestamp"] for a, b in zip(samples, samples[1:])):
        raise RuntimeError("停止确认的机器人时间未持续推进")
    if any(s["runtime_state"] != 1 or max(map(abs, s["actual_qd"])) > speed_limit for s in samples):
        raise RuntimeError("尚未确认程序退出和六轴静止，不能释放本轮控制权")


