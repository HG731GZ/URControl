"""在后台工作线程内按 RTDE 周期播放绝对关节轨迹，独立确认停止。"""

from datetime import datetime
from pathlib import Path
import threading
import time

import numpy as np

from UR_Utils.control_stop import confirm_stopped
from UR_Utils.no_load_trajectory import NoLoadPlaybackCursor
from recording.impedance_logger import ImpedanceLogger
from recording.trajectory_recording import TrajectoryRecording


def idle_servo_trajectory_status():
    return dict(active=False, phase="IDLE", stopped_confirmed=True, last_error=None,
                stop_error=None, completed_trajectory=False, trajectory_row_position=0.0,
                q_source=None, log_directory=None, automatic_telemetry=None)


class ServoTrajectoryPlayer:
    def __init__(self, controller, trajectory, config, stop_event, play_hz):
        self.controller, self.trajectory, self.config = controller, trajectory, config
        self.play_hz = play_hz
        self.stop_event = stop_event
        self.finished = threading.Event()
        self.lock = threading.Lock()
        self.status = dict(idle_servo_trajectory_status(), active=True, phase="PREPARING",
                           stopped_confirmed=False, play_hz=play_hz)
        self.logger = None
        self.recording = None

    @property
    def active(self):
        return self.get_status()["active"]

    def get_status(self):
        with self.lock:
            return self.status.copy()

    def _update(self, **values):
        with self.lock:
            self.status.update(values)

    def request_stop(self):
        self.stop_event.set()
        self._update(phase="STOPPING")

    def run(self):
        c, cfg = self.controller, self.config
        try:
            directory = Path("logs/trajectory") / datetime.now().strftime("%Y%m%d_%H%M%S_%f")
            directory.mkdir(parents=True, exist_ok=False)
            self._update(log_directory=str(directory.resolve()))
            self.logger = ImpedanceLogger(directory, dict(
                record_type="servo_joint_trajectory_run", schema_version=3, robot_ip=c.robot_ip,
                source_file=self.trajectory.path, sample_hz=self.trajectory.sample_hz,
                play_hz=self.play_hz, control_hz=c.frequency,
                parameters=cfg, lookahead_time=c.lookahead_time, gain=c.gain,
                duration_s=self.trajectory.duration(self.play_hz)))
            self.logger.update_context(self.trajectory.playback_metadata(self.play_hz))
            self._update(**self.trajectory.playback_metadata(self.play_hz))
            self.trajectory.save(directory / "trajectory.csv")
            if not self.stop_event.is_set():
                self.recording = TrajectoryRecording(
                    c.robot_ip, self.logger, mode="servoj", play_hz=self.play_hz,
                )
                if self.recording.start(self.stop_event, cfg["START_TIMEOUT_S"]):
                    self._update(automatic_telemetry=self.recording.progress())
                    if not self.stop_event.is_set():
                        self._execute()
        except Exception as exc:
            self._update(last_error=str(exc))
        finally:
            try:
                self.confirm_stop()
                if self.recording is not None:
                    progress = self.recording.finish()
                    self._update(automatic_telemetry=progress)
                    if progress["error"] and not self.get_status()["last_error"]:
                        self._update(last_error="自动遥测收尾失败：" + progress["error"])
                if self.logger is not None:
                    self._update(**self.logger.finish(self.get_status()))
            finally:
                self.finished.set()

    def _execute(self):
        c, cfg, trajectory = self.controller, self.config, self.trajectory
        r = c.rtde_r
        with c._rtde_c_lock:
            if not c.rtde_c.isProgramRunning() and not c.rtde_c.reuploadScript():
                raise RuntimeError("无法启动 RTDE 控制脚本")
        # 控制程序重启后，等待接收通道观察到新的运行帧，再确定播放锚点。
        before = r.getTimestamp()
        deadline = time.monotonic() + cfg['START_TIMEOUT_S']
        while not self.stop_event.is_set():
            if r.getRobotMode() != 7 or r.getSafetyMode() != 1:
                raise ValueError("轨迹播放要求机器人 RUNNING、NORMAL")
            if abs(r.getTargetSpeedFraction() - 1) > 1e-6:
                raise ValueError("轨迹播放要求速度滑条 100%")
            if r.getTimestamp() > before and r.getRuntimeState() == 2 and r.getSpeedScaling() >= .99:
                break
            if time.monotonic() >= deadline:
                raise TimeoutError("未收到 RTDE 控制程序就绪且速度缩放 100% 的新反馈")
            self.stop_event.wait(.002)
        if self.stop_event.is_set():
            return
        anchor = np.asarray(r.getActualQ())
        trajectory.bind(anchor, cfg, self.play_hz, reference_source="servoj")
        if max(map(abs, r.getActualQd())) > cfg["STATIONARY_QD_RAD_S"]:
            raise ValueError("机器人尚未静止，不能开始轨迹")
        self.logger.update_context(dict(anchor=anchor.tolist(), start_robot_timestamp_s=r.getTimestamp()))
        with c._rtde_c_lock:
            if not c.rtde_c.setWatchdog(10):
                raise RuntimeError("无法设置 RTDE 通信看门狗")
        started = previous = last_fresh = time.monotonic()
        last_timestamp = r.getTimestamp()
        next_kick = started
        next_recording_check = started
        settled_since = None
        cursor = NoLoadPlaybackCursor(trajectory, self.play_hz, cfg["PLAYBACK_MAX_LAG_S"])
        peak_interval = 0.0
        self._update(phase="RUNNING")
        while not self.stop_event.is_set():
            with c._rtde_c_lock:
                period = c.rtde_c.initPeriod()
            now = time.monotonic()
            interval = now - previous
            previous = now
            peak_interval = max(peak_interval, interval)
            if interval > cfg["CYCLE_MAX_S"]:
                raise RuntimeError(f"servoJ 调度超期：{interval * 1000:.1f} ms")
            if self.logger.error:
                raise RuntimeError("轨迹日志写盘失败：" + self.logger.error)
            if now >= next_recording_check:
                self._update(automatic_telemetry=self.recording.check())
                next_recording_check = now + .02
            timestamp = r.getTimestamp()
            if timestamp > last_timestamp:
                last_fresh, last_timestamp = now, timestamp
            if now - last_fresh > cfg["FEEDBACK_TIMEOUT_S"]:
                raise RuntimeError("servoJ 机器人反馈停滞")
            if (r.getRobotMode() != 7 or r.getSafetyMode() != 1 or r.getRuntimeState() != 2
                    or abs(r.getTargetSpeedFraction() - 1) > 1e-6 or r.getSpeedScaling() < .99):
                raise RuntimeError("机器人模式、安全状态、程序运行状态或速度缩放改变")
            actual, velocity = np.asarray(r.getActualQ()), np.asarray(r.getActualQd())
            if (np.any(np.abs(actual) > cfg["JOINT_POSITION_LIMIT_RAD"])
                    or np.any(np.abs(velocity) > cfg["ACTUAL_MAX_QD_RAD_S"])):
                raise RuntimeError("实测关节绝对位置或速度超限")
            q, qd, position, eof = cursor.sample(now - started)
            with c._rtde_c_lock:
                if self.stop_event.is_set():
                    break
                if now >= next_kick:
                    if not c.rtde_c.kickWatchdog():
                        raise RuntimeError("RTDE 看门狗更新失败")
                    next_kick = now + .02
                if not c.rtde_c.servoJ(q.tolist(), c.servo_speed, c.servo_acceleration,
                                      c.dt, c.lookahead_time, c.gain):
                    raise RuntimeError("servoJ 拒绝轨迹目标")
            self._update(phase="ENDING" if eof else "RUNNING", q_source=q.tolist(),
                         trajectory_row_position=position, max_interval_s=peak_interval)
            settled = (eof and np.max(np.abs(q - actual)) <= cfg["START_TOLERANCE_RAD"]
                       and np.max(np.abs(velocity)) <= cfg["STATIONARY_QD_RAD_S"]
                       and now - last_fresh < .05)
            c._update_internal_state(actual_q=actual, commanded_q=q, target_q=q, reached=settled)
            self.logger.record("reference", dict(
                robot_timestamp_s=timestamp, elapsed_s=now-started, row_position=position,
                q_source=q.tolist(), qd_source=qd.tolist(), interval_s=interval))
            # 状态读取、离散目标和日志入队计入同一控制周期，播放频率不改变 c.dt。
            with c._rtde_c_lock:
                c.rtde_c.waitPeriod(period)
            if eof:
                settled_since = (now if settled_since is None else settled_since) if settled else None
                if settled_since is not None and now - settled_since >= cfg["END_HOLD_S"]:
                    self._update(completed_trajectory=True)
                    return
                if now - started - trajectory.duration(self.play_hz) > cfg["END_SETTLE_TIMEOUT_S"]:
                    raise RuntimeError("servoJ 末点收敛超时")

    def confirm_stop(self):
        """停止命令失败也继续独立监督；确认失败时保留执行权。"""
        self.request_stop()
        c, cfg = self.controller, self.config
        try:
            try:
                c._stop_motion()
            except Exception as exc:
                error = self.get_status()['last_error']
                self._update(last_error=(error + "；" if error else "") + f"servoJ 停止指令失败：{exc}")
            confirm_stopped(c.robot_ip, deadline=time.monotonic() + cfg["STOP_TIMEOUT_S"],
                            speed_limit=cfg["STATIONARY_QD_RAD_S"], window=cfg["STOP_CONFIRM_S"])
        except Exception as exc:
            self._update(active=True, phase="STOP_UNCONFIRMED", stop_error=str(exc))
        else:
            self._update(active=False, phase="STOPPED_CONFIRMED", stopped_confirmed=True, stop_error=None)

    def stop(self):
        if not self.finished.is_set():
            self.request_stop()
            if not self.finished.wait(self.config["STOP_TIMEOUT_S"] + 3):
                raise RuntimeError("servoJ 播放线程尚未退出")
        elif self.active:
            self.confirm_stop()
        if self.active:
            raise RuntimeError(self.get_status()["stop_error"])
