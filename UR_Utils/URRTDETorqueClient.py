from __future__ import annotations

import threading
from UR_Utils.udp_events import monotonic_us

import numpy as np
from rtde.rtde import RTDE, RTDEException


class URRTDETorqueClient:
    """
    持续订阅实际电流换算的关节力矩，保留重力、摩擦等分量。

    同时订阅实际位置/速度、机器人目标位置/速度和 raw 力矩，供 UDP 使用同帧状态。
    需要控制器版本 5.23.0 或 10.11.0 及以上，最高采集频率为 500 Hz。
    可同步调用 read()，或启动后台读取后通过 get_latest() 获取缓存。
    """

    def __init__(self, host: str, frequency: float = 500.0):
        self._stop_event = threading.Event()
        self._reader_thread = None
        self._lock = threading.Lock()
        self._latest = None
        self._last_error = None
        self._receiver = RTDE(host)
        try:
            self._receiver.connect()
            self._receiver.send_output_setup(
                ["timestamp", "actual_q", "actual_qd", "target_q", "target_qd", "actual_current_as_torque"],
                ["DOUBLE"] + ["VECTOR6D"] * 5,
                frequency=frequency,
            )
            self._receiver.send_start()
        except (OSError, RTDEException, ValueError):
            self._receiver.disconnect()
            raise

    def _receive_sample(self):
        """一次接收完整 RTDE 帧；同帧实际状态、目标及 raw 力矩共用 PC 时刻。"""
        state = self._receiver.receive()
        received_us = monotonic_us()
        if state is None:
            raise RuntimeError('关节状态订阅接收超时')
        return dict(robot_timestamp_s=state.timestamp, t_state_us=received_us,
                    actual_q=list(state.actual_q), actual_qd=list(state.actual_qd),
                    target_q=list(state.target_q), target_qd=list(state.target_qd),
                    actual_current_as_torque=list(state.actual_current_as_torque))

    def read(self) -> tuple[float, np.ndarray]:
        """同步读法保留原接口：返回控制器秒时刻和六轴 raw 力矩。"""
        sample = self._receive_sample()
        return sample['robot_timestamp_s'], np.asarray(sample['actual_current_as_torque'], dtype=float)

    def start_reader_thread(self) -> None:
        """启动缓存读取线程；同一连接只启动一次。"""
        self._reader_thread = threading.Thread(
            target=self._reader_loop, name='URTorqueReader', daemon=True)
        self._reader_thread.start()

    def _reader_loop(self) -> None:
        try:
            while not self._stop_event.is_set():
                sample = self._receive_sample()
                with self._lock:
                    self._latest = sample
        except (OSError, RTDEException, RuntimeError) as exc:
            with self._lock:
                self._latest = None
                self._last_error = exc

    def get_snapshot(self):
        """返回最新同帧样本；500 ms 未更新、连接关闭或读取错误时不可用。"""
        with self._lock:
            sample = self._latest
            if sample is None or monotonic_us() - sample['t_state_us'] > 500_000:
                return None
            return sample

    def get_latest(self):
        """界面继续读取控制器时间和 raw 力矩，不影响 UDP 的同帧快照。"""
        sample = self.get_snapshot()
        return None if sample is None else (
            sample['robot_timestamp_s'], np.asarray(sample['actual_current_as_torque'], dtype=float))

    def get_last_error(self):
        """返回后台读取错误，交给界面显示。"""
        with self._lock:
            return self._last_error

    def close(self) -> None:
        """等待当前读取完成或超时，再关闭只读订阅连接。"""
        self._stop_event.set()
        if self._reader_thread is not None:
            self._reader_thread.join()
            self._reader_thread = None
        self._receiver.disconnect()
        with self._lock:
            self._latest = None

    def __enter__(self) -> URRTDETorqueClient:
        return self

    def __exit__(self, exc_type, exc_value, traceback) -> None:
        self.close()
