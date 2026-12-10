"""六轴无负载文件契约：绝对角度、解析导数和固定 500 Hz 时间轴。"""

from dataclasses import dataclass
import math
from pathlib import Path

import numpy as np
from UR_Utils.impedance_config import reference_motion_limits


CSV_COLUMNS = (["time_s"] + [f"q{i}_rad" for i in range(1, 7)]
               + [f"qd{i}_rad_s" for i in range(1, 7)]
               + [f"qdd{i}_rad_s2" for i in range(1, 7)])


@dataclass(frozen=True)
class NoLoadTrajectory:
    samples: np.ndarray
    path: str
    playback_mode: str = "preserve_points"
    sample_hz = 500.0
    coordinate = "absolute"

    def __post_init__(self):
        if self.playback_mode not in ("preserve_time", "preserve_points"):
            raise ValueError("未知轨迹播放模式")
        data = np.array(self.samples, dtype=float, copy=True)
        if data.ndim != 2 or data.shape[1] != 19 or len(data) < 2 or not np.isfinite(data).all():
            raise ValueError("无负载轨迹须至少两行、固定 19 列，且所有数值有限")
        if not np.allclose(data[:, 0], np.arange(len(data)) / self.sample_hz, rtol=0, atol=1e-9):
            raise ValueError("time_s 必须从 0 开始，采样间隔固定为 0.002 s")
        q, qd, qdd = data[:, 1:7], data[:, 7:13], data[:, 13:19]
        if np.max(np.abs(data[[0, -1], 7:])) > 1e-9:
            raise ValueError("轨迹首尾速度和加速度必须为零")
        # 位置积分采用端点加速度修正，避免高速小幅轨迹被梯形公式的截断误差拒绝。
        mean_velocity = ((qd[:-1] + qd[1:]) / 2
                         - np.diff(qdd, axis=0) / (12 * self.sample_hz))
        if len(data) >= 3:
            # 两个时间间隔使用 Simpson 积分；首个间隔用三点二次积分锚定奇偶两组。
            acceleration_error = np.vstack((
                (qd[2:] - qd[:-2]) * self.sample_hz / 2
                - (qdd[:-2] + 4 * qdd[1:-1] + qdd[2:]) / 6,
                (qd[1] - qd[0]) * self.sample_hz
                - (5 * qdd[0] + 8 * qdd[1] - qdd[2]) / 12,
            ))
        else:
            # 两点文件没有内部节点，仍按原来的梯形积分契约检查。
            acceleration_error = np.diff(qd, axis=0) * self.sample_hz - (qdd[:-1] + qdd[1:]) / 2
        if (np.max(np.abs(np.diff(q, axis=0) * self.sample_hz - mean_velocity)) > 1e-5
                or np.max(np.abs(acceleration_error)) > 1e-4):
            raise ValueError("文件中的位置、速度和加速度不一致")
        data.setflags(write=False)
        object.__setattr__(self, "samples", data)
        object.__setattr__(self, "q_min", tuple(q.min(axis=0)))
        object.__setattr__(self, "q_max", tuple(q.max(axis=0)))
        object.__setattr__(self, "peak_speed", tuple(np.abs(qd).max(axis=0)))
        object.__setattr__(self, "peak_acceleration", tuple(np.abs(qdd).max(axis=0)))

    @property
    def rows(self):
        return self.samples[:, 1:7]

    @property
    def moving_axes(self):
        """返回有位置变化的关节索引，仅供界面展示，不限制联动轴数。"""
        return tuple(index for index, (low, high) in enumerate(zip(self.q_min, self.q_max))
                     if high - low > 1e-9)

    def duration(self, play_hz=None):
        hz = self.sample_hz if play_hz is None else play_hz
        if not math.isfinite(hz) or hz <= 0:
            raise ValueError("播放频率必须为正有限数，单位为 Hz")
        return (len(self.samples) - 1) / (self.sample_hz if self.playback_mode == "preserve_time" else hz)

    def speed_ratio(self, play_hz):
        return 1.0 if self.playback_mode == "preserve_time" else play_hz / self.sample_hz

    def point_count(self, play_hz):
        """非整周期的保时长轨迹额外保留末点，最后一个间隔缩短。"""
        if self.playback_mode == "preserve_points":
            return len(self.samples)
        return math.ceil(round(self.duration(play_hz) * play_hz, 9)) + 1

    def point_time(self, index, play_hz):
        if index == self.point_count(play_hz) - 1:
            return self.duration(play_hz)
        return index / play_hz

    def sample_point(self, index, play_hz):
        """保点数直接读取原行；保时长在原时间轴上插值位置和导数。"""
        eof = index == self.point_count(play_hz) - 1
        if self.playback_mode == "preserve_points":
            position = index
            values = self.samples[index, 1:]
        else:
            position = (len(self.samples) - 1 if eof else
                        self.point_time(index, play_hz) * self.sample_hz)
            row = min(int(position), len(self.samples) - 2)
            values = self.samples[row, 1:] + (position - row) * (
                self.samples[row + 1, 1:] - self.samples[row, 1:])
        return values[:6], values[6:12] * self.speed_ratio(play_hz), position, eof

    def playback_metadata(self, play_hz):
        return dict(playback_mode=self.playback_mode, speed_ratio=self.speed_ratio(play_hz),
                    source_point_count=len(self.samples), playback_point_count=self.point_count(play_hz),
                    duration_s=self.duration(play_hz))

    def sample(self, elapsed, play_hz):
        """离线按播放时间取已到期的离散目标，点间保持当前目标。"""
        index = (self.point_count(play_hz) - 1 if elapsed >= self.duration(play_hz) else
                 int(max(0.0, elapsed) * play_hz))
        return self.sample_point(index, play_hz)

    def at(self, elapsed, play_hz):
        self.duration(play_hz)
        q, _, position, eof = self.sample(elapsed, play_hz)
        return tuple(q), position, eof

    def validate_playback(self, config, play_hz, *, reference_source="trajectory"):
        self.duration(play_hz)
        if play_hz > 500:
            raise ValueError("轨迹播放频率不能超过控制链路的 500 Hz")
        ratio = self.speed_ratio(play_hz)
        vmax, amax = reference_motion_limits(config, reference_source)
        if np.any(np.abs([self.q_min, self.q_max]) > config["JOINT_POSITION_LIMIT_RAD"]):
            raise ValueError("轨迹超出绝对关节范围")
        # 阻抗实验允许源目标超限，机器人端仍执行原参考整形和实际速度停止保护。
        # servoJ 直接跟随位置目标，继续保留全部速度、加速度预算检查。
        if reference_source == "trajectory":
            return
        if np.any(np.asarray(self.peak_speed) * ratio > np.asarray(vmax) * .9):
            raise ValueError("所选播放频率超过已应用参数的参考速度预算")
        if np.any(np.asarray(self.peak_acceleration) * ratio**2 > np.asarray(amax) * .9):
            raise ValueError("所选播放频率超过已应用参数的参考加速度预算")
        if np.any(np.asarray(self.peak_speed) * ratio >= np.asarray(config["ACTUAL_MAX_QD_RAD_S"])):
            raise ValueError("所选播放频率达到实际速度停止阈值")

    def reference_limit_warnings(self, config, play_hz):
        """报告超出阻抗源目标预算的各轴；不修改机器人工作限值。"""
        vmax, amax = map(np.asarray, reference_motion_limits(config, "trajectory"))
        ratio = self.speed_ratio(play_hz)
        velocity = np.asarray(self.peak_speed) * ratio
        acceleration = np.asarray(self.peak_acceleration) * ratio**2
        messages = []
        for j in range(6):
            if velocity[j] > .9*vmax[j]:
                messages.append(f"J{j+1} 目标速度 {velocity[j]:.3f} rad/s（工作限速的 {velocity[j]/vmax[j]:.2f} 倍）")
            if acceleration[j] > .9*amax[j]:
                messages.append(f"J{j+1} 目标加速度 {acceleration[j]:.2f} rad/s²（工作限值的 {acceleration[j]/amax[j]:.2f} 倍）")
        return messages

    def bind(self, anchor, config, play_hz, *, reference_source="trajectory"):
        self.validate_playback(config, play_hz, reference_source=reference_source)
        if np.max(np.abs(self.rows[0] - anchor)) > config["START_TOLERANCE_RAD"]:
            raise ValueError("轨迹起点未同步，请先点击“移到轨迹起点”并等待停稳")
        return self

    def save(self, path):
        np.savetxt(path, self.samples, delimiter=",", header=",".join(CSV_COLUMNS),
                   comments="", fmt="%.12f")

    @classmethod
    def load(cls, path):
        path = Path(path).resolve()
        with path.open(encoding="utf-8-sig") as stream:
            if stream.readline().strip().split(",") != CSV_COLUMNS:
                raise ValueError("需要 time_s、q1_rad～q6_rad、qd1_rad_s～qd6_rad_s、qdd1_rad_s2～qdd6_rad_s2 共 19 列")
            samples = np.loadtxt(stream, delimiter=",", ndmin=2)
        return cls(samples, str(path))


class NoLoadPlaybackCursor:
    """按截止时间逐点交付，调度延迟时不跳点；积压超限交由后端停止。"""

    def __init__(self, trajectory, play_hz, max_lag):
        self.trajectory, self.play_hz, self.max_lag = trajectory, play_hz, max_lag
        self.count = trajectory.point_count(play_hz)
        self.index = -1
        self.current = None

    def due(self, elapsed):
        return (self.index + 1 < self.count
                and elapsed >= self.trajectory.point_time(self.index + 1, self.play_hz))

    def sample(self, elapsed):
        if self.due(elapsed):
            scheduled = self.trajectory.point_time(self.index + 1, self.play_hz)
            if elapsed - scheduled > self.max_lag:
                raise RuntimeError("轨迹目标发布积压超限")
            self.index += 1
            self.current = self.trajectory.sample_point(self.index, self.play_hz)
        return self.current
