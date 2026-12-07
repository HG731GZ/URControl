"""轨迹源按绝对时间推进；UDP 源读取后台接收身份，不依赖 Qt。"""

import threading
import time
import json
from recording.impedance_logger import RecordWriter
from UR_Utils.impedance_reference import JointTargetFrame
from UR_Utils.no_load_trajectory import NoLoadTrajectory, NoLoadPlaybackCursor


class TrajectorySource:
    def __init__(self, trajectory, play_hz, run_id, max_lag, source="trajectory"):
        self.trajectory, self.play_hz, self.run_id = trajectory, play_hz, run_id
        self.source = source
        self.start_time = None
        self.previous = None
        self.sequence = 0
        self.max_lag = max_lag
        self.cursor = (NoLoadPlaybackCursor(trajectory, play_hz, max_lag)
                       if isinstance(trajectory, NoLoadTrajectory) else None)

    def due(self, now, running):
        """无负载目标按所选频率到期；点间每 10 ms 重申保持目标以维持源有效性。"""
        if self.previous is None or (running and self.start_time is None):
            return True
        return (now - self.previous >= .01 or
                (running and self.cursor.due(now - self.start_time)))

    def sample(self, now, running):
        if running and self.start_time is None:
            self.start_time = now
        if self.previous is not None and now - self.previous > self.max_lag:
            raise RuntimeError("轨迹发布调度超期")
        self.previous = now
        elapsed = 0 if self.start_time is None else now - self.start_time
        if self.source == "step":
            q, pos, eof = self.trajectory.at(elapsed, self.play_hz)
            qd = None
        else:
            q, qd, pos, eof = (self.cursor.sample(elapsed) if self.cursor is not None else
                              self.trajectory.sample(elapsed, self.play_hz))
            # 渐入阶段只保持起点，播放时钟与同帧速度一起从 RUNNING 开始。
            if not running:
                qd = (0.0,) * 6
        self.sequence += 1
        return JointTargetFrame(
            self.run_id,
            self.source,
            self.sequence,
            q,
            now,
            end_of_source=eof,
            trajectory_row_position=pos,
            qd_rad_s=qd,
        )


class UDPImpedanceSource:
    def __init__(self, client, backend, control_event_seq):
        self.client, self.backend = client, backend
        self.control_event_seq = control_event_seq
        self.stop_event = threading.Event()
        self.thread = threading.Thread(
            target=self._run, daemon=True, name="ImpedanceUDPSource"
        )

    def start(self):
        self.trace = RecordWriter(self.backend.directory / "source_timing")
        self.thread.start()

    def request_stop(self):
        """只通知退出；日志排空由生命周期线程等待，不占用通信节拍。"""
        self.stop_event.set()
        self.client.wake_control_waiters()

    def close(self):
        self.request_stop()
        self.thread.join(6)
        if self.thread.is_alive():
            raise RuntimeError("UDP 目标适配器尚未完成日志收尾")

    def _run(self):
        try:
            self._receive()
        except (ValueError, TimeoutError) as exc:
            self.backend.request_stop(str(exc))
        except Exception as exc:
            self.backend.request_stop("UDP 目标异常：" + str(exc))
        finally:
            result = self.trace.finish()
            (self.backend.directory / "source_timing_summary.json").write_text(
                json.dumps(result, ensure_ascii=False, indent=2))

    def _receive(self):
        timeout = self.backend.parameters["SOURCE_TIMEOUT_S"]
        previous_seq = None
        deadline = None
        while not self.stop_event.is_set():
            if self.trace.error:
                raise RuntimeError(self.trace.error)
            target = self.client.wait_joint_target(previous_seq, self.control_event_seq, self.stop_event, deadline)
            if target is None:
                return
            previous_seq, received, q, qd, identity = target
            if time.monotonic() >= received + timeout or (deadline is not None and received > deadline):
                self.backend.request_stop("UDP 目标断流")
                return
            deadline = received + timeout
            frame = JointTargetFrame(self.backend.run_id, "teleop", previous_seq, q, received, qd_rad_s=qd, udp_identity=identity)
            started = time.monotonic()
            if self.backend.submit_reference(frame):
                self.trace.record("adapter_submit", dict(
                    source_seq=frame.source_seq, submit_start_monotonic_s=started,
                    submit_done_monotonic_s=time.monotonic(), q_source=frame.q_rad,
                    source_monotonic_s=received))
