"""单关节无负载文件契约：绝对角度、解析导数和固定 500 Hz 时间轴。"""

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
    sample_hz = 500.0
    coordinate = "absolute"

    def __post_init__(self):
        data = np.array(self.samples, dtype=float, copy=True)
        if data.ndim != 2 or data.shape[1] != 19 or len(data) < 2 or not np.isfinite(data).all():
            raise ValueError("无负载轨迹须至少两行、固定 19 列，且所有数值有限")
        if not np.allclose(data[:, 0], np.arange(len(data)) / self.sample_hz, rtol=0, atol=1e-9):
            raise ValueError("time_s 必须从 0 开始，采样间隔固定为 0.002 s")
        q, qd, qdd = data[:, 1:7], data[:, 7:13], data[:, 13:19]
        if np.max(np.abs(data[[0, -1], 7:])) > 1e-9:
            raise ValueError("轨迹首尾速度和加速度必须为零")
        if np.count_nonzero(np.max(np.abs(q - q[0]), axis=0) > 1e-9) != 1:
            raise ValueError("每个文件只允许一个关节运动，其余关节保持文件起点")
        # 文件导数用于播放速度校核和记录，须与位置差分一致。
        if (np.max(np.abs(np.diff(q, axis=0) * self.sample_hz - (qd[:-1] + qd[1:]) / 2)) > 1e-5
                or np.max(np.abs(np.diff(qd, axis=0) * self.sample_hz - (qdd[:-1] + qdd[1:]) / 2)) > 1e-4):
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
    def axis(self):
        return int(np.argmax(np.ptp(self.rows, axis=0)))

    def duration(self, play_hz=None):
        hz = self.sample_hz if play_hz is None else play_hz
        if not math.isfinite(hz) or hz <= 0:
            raise ValueError("播放频率必须为正有限数，单位为行/秒")
        return (len(self.samples) - 1) / hz

    def sample(self, elapsed, play_hz):
        """按播放时钟定位到小数行并线性插值；速度随时间倍率缩放。"""
        position = min(max(0.0, elapsed * play_hz), len(self.samples) - 1)
        index = min(int(position), len(self.samples) - 2)
        values = self.samples[index, 1:] + (position - index) * (
            self.samples[index + 1, 1:] - self.samples[index, 1:])
        return values[:6], values[6:12] * (play_hz / self.sample_hz), position, position >= len(self.samples) - 1

    def at(self, elapsed, play_hz):
        self.duration(play_hz)
        q, _, position, eof = self.sample(elapsed, play_hz)
        return tuple(q), position, eof

    def validate_playback(self, config, play_hz, *, reference_source="trajectory"):
        self.duration(play_hz)
        ratio = play_hz / self.sample_hz
        vmax, amax = reference_motion_limits(config, reference_source)
        if np.any(np.abs([self.q_min, self.q_max]) > config["JOINT_POSITION_LIMIT_RAD"]):
            raise ValueError("轨迹超出绝对关节范围")
        if np.any(np.asarray(self.peak_speed) * ratio > np.asarray(vmax) * .9):
            raise ValueError("所选播放频率超过已应用参数的参考速度预算")
        if np.any(np.asarray(self.peak_acceleration) * ratio**2 > np.asarray(amax) * .9):
            raise ValueError("所选播放频率超过已应用参数的参考加速度预算")
        if np.any(np.asarray(self.peak_speed) * ratio >= np.asarray(config["ACTUAL_MAX_QD_RAD_S"])):
            raise ValueError("所选播放频率达到实际速度停止阈值")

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
