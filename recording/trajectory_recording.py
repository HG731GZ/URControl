"""每轮轨迹自动记录完整实测遥测，启动首帧与运动结束由控制后端协调。"""

import time
from pathlib import Path

from recording.robot_telemetry import RobotTelemetryRecorder, TELEMETRY_FREQUENCY_HZ


class TrajectoryRecording:
    def __init__(self, robot_ip, control_logger, *, mode, play_hz):
        self.control_logger = control_logger
        self.mode = mode
        self.context = {
            "recording_trigger": "trajectory_playback",
            "control_mode": mode,
            "control_log_directory": str(control_logger.directory.resolve()),
            "trajectory_file": str((control_logger.directory / "trajectory.csv").resolve()),
            "play_hz": play_hz,
        }
        self.recorder = RobotTelemetryRecorder(
            robot_ip,
            compensated_torque_provider=None,
            base_dir=control_logger.directory.resolve() / "telemetry",
            separate_measurements=True,
        )
        self.started = False

    def start(self, stop_event, timeout_s):
        """日志文件已打开且收到首帧后才允许运动；等待期间可取消本轮。"""
        self.recorder.start(context=self.context)
        self.started = True
        telemetry_directory = Path(self.progress()["path"])
        self.control_logger.update_context({
            "automatic_telemetry": {
                "directory": str(telemetry_directory), "frequency_hz": TELEMETRY_FREQUENCY_HZ,
                "recording_trigger": "trajectory_playback",
            },
            "log_layout": {
                "version": 3,
                "format": "csv",
                "control_directory": ".",
                "telemetry_directory": str(telemetry_directory.relative_to(
                    self.control_logger.directory.resolve())),
                "standard_state": "robot_telemetry.csv 的 raw_ 列，仅此处保存完整 500 Hz 标准状态",
                "measurements": "compensated_joint_torque.csv、joint_acceleration.csv 按新样本号各写一次",
                "control_diagnostics": "sample.csv 保留机器人同周期冻结的参考、实际位置/速度和指令力矩，用于诊断对齐",
            },
        })
        self.recorder.set_measurements_unavailable(
            "等待阻抗测量首样本" if self.mode == "impedance_teleop" else
            "servoJ 不执行补偿力矩查询或 URScript 实测关节加速度采样")
        deadline = time.monotonic() + timeout_s
        while not stop_event.is_set():
            progress = self.check()
            if progress["sample_count"] > 0 and progress["record_count"] > 0:
                self.control_logger.record("telemetry_ready", progress)
                return True
            if time.monotonic() >= deadline:
                raise TimeoutError("自动遥测在启动期限内未就绪")
            stop_event.wait(0.01)
        return False

    def progress(self):
        """发布轻量记录状态，原始遥测不经 UI 或跨进程状态槽转存。"""
        status = self.recorder.get_status()
        log = status["log"]
        error = status["error"] or log["error"]
        return {
            "phase": status["phase"] if self.started else "not_started",
            "path": log["path"],
            "sample_count": status["sample_count"],
            "record_count": log["record_count"],
            "dropped_count": log["dropped_count"],
            "pending_count": log["pending_count"],
            "measurement_counts": status["measurement_counts"],
            "error": error,
            "complete": (status["phase"] == "finished" and not error
                         and log["dropped_count"] == 0 and status["sample_count"] > 0),
        }

    def check(self):
        """记录中断或队列丢弃交由控制后端停止，不能继续采集并声称日志完整。"""
        progress = self.progress()
        if progress["error"]:
            raise RuntimeError("自动遥测失败：" + progress["error"])
        if progress["dropped_count"]:
            raise RuntimeError(f"自动遥测日志已丢弃 {progress['dropped_count']} 条记录")
        if progress["phase"] == "finished":
            raise RuntimeError("自动遥测在轨迹结束前中断")
        return progress

    def record_measurements(self, measured, acceleration):
        """新测量直接入实测日志，不经过可覆盖的最新值缓存。"""
        if measured is not None:
            self.recorder.record_measurement("compensated_joint_torque", measured)
        if acceleration is not None:
            self.recorder.record_measurement("joint_acceleration", acceleration)

    def end_measurements(self):
        if self.started:
            self.recorder.set_measurements_unavailable("阻抗控制采样已结束")

    def finish(self):
        """停止监督结束后关闭采样，等待落盘，并在控制日志中关联最终记录结果。"""
        if self.started:
            self.recorder.close()
        progress = self.progress()
        self.control_logger.record("telemetry_finished", progress)
        return progress
