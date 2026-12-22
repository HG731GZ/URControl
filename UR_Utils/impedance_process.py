"""spawn 隔离通信，独立停止事件和父进程租约；停止未确认保持执行权。"""

from dataclasses import replace
from copy import deepcopy
from datetime import datetime
from multiprocessing.connection import wait
from pathlib import Path
import multiprocessing as mp
import threading
import time
import secrets
from UR_Utils.control_process_ipc import LatestSnapshot
from UR_Utils.impedance_reference import JointTargetFrame, ReferencePublisher
from UR_Utils.impedance_config import validate
from UR_Utils.URImpedanceController import URImpedanceController, idle_impedance_status


def _main(args, status_slot, torque_slot, reference_slot, input_wakeup, stop_reason_slot, stop_event, lease,
          communication):
    parent = mp.parent_process()
    sequence = 0
    stop_sequence = 0
    last_publish = 0
    communication_stop_sequence = 0

    def publish_status(status):
        if communication is not None:
            communication.status.publish(dict(run_id=args["run_id"], status=status))
        return status_slot.publish(status)

    def publish_torque(bundle):
        torque_slot.publish(bundle)
        if communication is not None:
            communication.feedback.publish(dict(run_id=args["run_id"], bundle=bundle))

    def wait_for_input(timeout):
        # 下一次读取总在清除通知之后，期间到达的新帧仍在单格槽中。
        input_wakeup.wait(timeout)
        input_wakeup.clear()

    def service(backend):
        nonlocal sequence, stop_sequence, last_publish, communication_stop_sequence
        now = time.monotonic()
        if not parent.is_alive() or now - lease.value > 1:
            backend.request_stop("父进程租约失效")
        if communication is not None:
            if not stop_event.is_set() and now - communication.heartbeat.value > 1:
                backend.request_stop("UDP 通信进程租约失效")
            if communication.stopping_run.value == args["run_id"]:
                communication_stop_sequence, reason = communication.stop_reason.read(communication_stop_sequence)
                error = reason["reason"] if reason is not None and reason["run_id"] == args["run_id"] else None
                if not stop_event.is_set() or error:
                    backend.request_stop(error)
            if stop_event.is_set():
                communication.request_stop(args["run_id"])
        if stop_event.is_set():
            stop_sequence, data = stop_reason_slot.read(stop_sequence)
            if data is not None:
                backend.request_stop(data["stop_reason"])
        else:
            sequence, data = reference_slot.read(sequence)
            if data is not None and data["run_id"] == args["run_id"]:
                read_at = time.monotonic()
                backend.frame = JointTargetFrame(**data)
                backend.logger.record("ipc_read", dict(
                    source_seq=backend.frame.source_seq, ipc_read_monotonic_s=read_at,
                    source_monotonic_s=backend.frame.source_monotonic_s, q_source=backend.frame.q_rad))
        if (
            now - last_publish >= 0.02
            or not backend.status["active"]
            or backend.status["phase"] == "STOP_UNCONFIRMED"
        ):
            publish_status(backend.status)
            last_publish = now

    try:
        backend = URImpedanceController(**args, stop_event=stop_event, service=service,
                                        publish_torque=publish_torque, wait_for_input=wait_for_input)
        backend.run()
        # 显示读取短暂占用槽位时，仍需发布最终状态。
        deadline = time.monotonic() + 0.5
        while not publish_status(backend.status) and time.monotonic() < deadline:
            time.sleep(0.001)
    except Exception as exc:
        # 进程级故障必须独立确认停止后才能释放控制权。
        if communication is not None:
            communication.request_stop(args["run_id"], "阻抗进程异常：" + str(exc))
        publish_status(
            dict(
                active=True,
                phase="STOP_UNCONFIRMED",
                running=False,
                stopped_confirmed=False,
                last_error=str(exc),
                run_id=args["run_id"],
            )
        )


class ImpedanceProcess:
    def __init__(
        self,
        robot_ip,
        reference_source="trajectory",
        *,
        config=None,
        trajectory=None,
        play_hz=None,
        stop_event=None,
        log_directory=None,
        initial_reference=None,
        parameter_revision=None,
        udp_client=None,
        control_event_seq=None,
    ):
        self.robot_ip, self.reference_source = robot_ip, reference_source
        self._udp_client = udp_client
        self._udp_feedback_log = None
        self._communication = None if udp_client is None else udp_client.channels
        self._communication_attached = False
        self._communication_error = None
        self._control_event_seq = control_event_seq
        if udp_client is not None and reference_source == "teleop" and control_event_seq is None:
            raise ValueError("遥操作通信必须提供启动时的 UDP 控制事件序号")
        self.parameters = validate(config, reference_source=reference_source)
        if reference_source not in ("trajectory", "step", "teleop"):
            raise ValueError("未知目标源")
        if reference_source in ("trajectory", "step") and trajectory is None:
            raise ValueError("请先生成目标或加载轨迹")
        self.play_hz = (
            trajectory.sample_hz
            if play_hz is None and trajectory is not None
            else play_hz
        )
        if trajectory is not None:
            trajectory.validate_playback(self.parameters, self.play_hz)
        self.run_id = secrets.randbelow(2**30 - 1) + 1
        ctx = mp.get_context("spawn")
        self._status_slot = LatestSnapshot(ctx, 131072)
        # 力矩与加速度单独跨进程交付，避免受 50 Hz 界面状态发布节拍限制。
        self._torque_slot = LatestSnapshot(ctx, 4096)
        self._torque_sequence = 0
        self._latest_torque = None
        self._reference_slot = (LatestSnapshot(ctx, 8192) if self._communication is None
                                else self._communication.reference)
        self._input_wakeup = ctx.Event() if self._communication is None else self._communication.input_wakeup
        self._stop_reason_slot = LatestSnapshot(ctx, 8192)
        self._event = ctx.Event()
        self._lease = ctx.RawValue("d", time.monotonic())
        self._external_event = stop_event
        self._sequence = 0
        self._status_lock = threading.RLock()
        self._status = {
            **idle_impedance_status(),
            "active": True,
            "phase": "PREPARING",
            "stopped_confirmed": False,
            "run_id": self.run_id,
            "source": reference_source,
            "parameter_revision": parameter_revision,
        }
        directory = Path(
            log_directory
            or Path("logs/impedance")
            / (datetime.now().strftime("%Y%m%d_%H%M%S") + f"_{self.run_id}")
        ).resolve()
        directory.mkdir(parents=True, exist_ok=False)
        self.directory = directory
        self._status["log_directory"] = str(directory)
        self._args = dict(
            ip=robot_ip,
            parameters=self.parameters,
            run_id=self.run_id,
            source=reference_source,
            parameter_revision=parameter_revision,
            trajectory=trajectory,
            play_hz=self.play_hz,
            directory=str(directory),
            udp_feedback_logging=udp_client is not None and reference_source in ("teleop", "trajectory"),
        )
        self._process = ctx.Process(
            target=_main,
            args=(
                self._args,
                self._status_slot,
                self._torque_slot,
                self._reference_slot,
                self._input_wakeup,
                self._stop_reason_slot,
                self._event,
                self._lease,
                self._communication,
            ),
            daemon=True,
        )
        self._bridge = None
        self._process_exited = threading.Event()
        self._stop_deadline = None
        self._stop_reason = None
        self._reference_publisher = ReferencePublisher(
            self.run_id, self.reference_source, self.parameters, self._reference_slot,
            self._input_wakeup, lambda: self.stop_requested, self.request_stop)
        if initial_reference is not None:
            self.submit_reference(
                replace(initial_reference, run_id=self.run_id)
            )

    @property
    def active(self):
        return self.get_status()["active"]

    @property
    def stop_requested(self):
        """界面或控制进程已请求停止，终态确认可能仍在进行。"""
        return (self._event.is_set()
                or (self._external_event is not None and self._external_event.is_set())
                or (self._communication is not None and self._communication.stopping_run.value == self.run_id))

    def get_status(self):
        with self._status_lock:
            self._sequence, value = self._status_slot.read(self._sequence)
            if value is not None:
                self._status.update(value)
            if self._status["active"] and self._process_exited.is_set():
                self._status.update(phase="STOP_UNCONFIRMED", running=False)
            # 机器人停止确认和本机进程退出是两个时刻，终态先到时仍保留执行权。
            self._status["cleanup_pending"] = (
                not self._status["active"] and self._process.pid is not None
                and (not self._process_exited.is_set() or self._communication_attached)
            )
            if self._stop_reason and not self._status.get("last_error"):
                self._status["last_error"] = self._stop_reason
            if self._communication_error:
                self._status["communication_error"] = self._communication_error
            if self._udp_feedback_log is not None:
                self._status["udp_feedback_log"] = self._udp_feedback_log.status()
            return deepcopy(self._status)

    def get_feedback_bundle(self):
        """一次读取整份不可变 IPC 快照，数值与其原时刻、采用身份共同交付。"""
        with self._status_lock:
            self._torque_sequence, value = self._torque_slot.read(self._torque_sequence)
            if value is not None:
                self._latest_torque = value
            bundle = self._latest_torque
        if bundle is None:
            return dict(standard=None, measured=None, command=None, acceleration=None, applied=None)
        running = not self._event.is_set() and not self._process_exited.is_set()
        now = time.monotonic()
        return {kind: sample if kind == "applied" or (running and sample is not None and
                now - sample["received_monotonic_s"] <= self.parameters["FEEDBACK_TIMEOUT_S"]) else None
                for kind, sample in bundle.items()}

    def get_feedback_snapshot(self, kind):
        """界面单项读取仍沿用原数据源和新鲜度条件。"""
        return self.get_feedback_bundle()[kind]

    def start(self):
        if self.stop_requested:
            self.cancel_before_start()
            return
        self._lease.value = time.monotonic()
        self.prepare_communication()
        try:
            if self._udp_client is not None and self.reference_source in ("teleop", "trajectory"):
                self._udp_feedback_log = self._udp_client.start_feedback_log(self.directory, self.run_id)
            self._process.start()
        except Exception:
            self._finish_communication()
            raise
        self._bridge = threading.Thread(target=self._bridge_loop, daemon=True)
        self._bridge.start()

    def _bridge_loop(self):
        """只有桥接线程回收子进程，避免其他线程的 is_alive 与 join 争用退出状态。"""
        try:
            while not wait([self._process.sentinel], timeout=0.02):
                self._lease.value = time.monotonic()
                if self._external_event is not None and self._external_event.is_set():
                    self.request_stop()
                self.get_status()
            self._process.join()
            self._process_exited.set()
            if self._communication is not None:
                self._communication.request_stop(self.run_id)
        finally:
            self._finish_communication()

    def prepare_communication(self):
        """在普通控制交接前绑定目标来源，初始帧之后由通信进程持续更新目标。"""
        if self._udp_client is None or self._communication_attached:
            return
        self._udp_client.attach_impedance(
            run_id=self.run_id, source=self.reference_source, parameters=self.parameters,
            directory=self.directory, submitted_seq=self._reference_publisher.sequence,
            control_event_seq=self._control_event_seq)
        self._communication_attached = True

    def _finish_communication(self):
        if not self._communication_attached:
            return
        try:
            self._udp_client.finish_impedance(self.run_id)
        except (RuntimeError, OSError, TimeoutError, EOFError) as exc:
            self._communication_error = str(exc)
        finally:
            self._communication_attached = False

    def submit_reference(self, frame):
        return self._reference_publisher.submit(frame)

    def request_stop(self, reason=None):
        with self._status_lock:
            if self._stop_deadline is None:
                self._stop_deadline = time.monotonic() + self.parameters["STOP_TIMEOUT_S"]
            try:
                if reason and not self._stop_reason:
                    self._stop_reason = reason
                    # 首次停止先写独立原因槽，再置位停止事件；子进程只在置位后读取。
                    self._stop_reason_slot.publish({"stop_reason": reason})
            finally:
                self._event.set()
                if self._communication is not None:
                    self._communication.request_stop(self.run_id)
                self._input_wakeup.set()

    def stop(self):
        self.request_stop()
        while self.active and time.monotonic() < self._stop_deadline:
            if self._process_exited.is_set():
                break
            time.sleep(0.01)
        if self.active:
            # 子进程崩溃不能释放控制权，必须执行独立停止确认。
            from UR_Utils.control_stop import confirm_stopped

            confirm_stopped(
                self.robot_ip,
                deadline=time.monotonic() + self.parameters["STOP_TIMEOUT_S"],
                speed_limit=self.parameters["STATIONARY_QD_RAD_S"],
                window=self.parameters["STOP_CONFIRM_S"],
            )
            self._status.update(
                active=False,
                phase="STOPPED_CONFIRMED",
                stopped_confirmed=True,
                running=False,
                stop_error=None,
            )
        self.close()

    def cancel_before_start(self, error=None):
        if self._process.pid:
            self.request_stop(error)
            return
        self.request_stop(error)
        self._finish_communication()
        self._status.update(
            active=False, phase="CANCELLED", stopped_confirmed=True, last_error=error
        )

    def close(self):
        if self.active:
            raise RuntimeError("停止未确认，不能释放阻抗执行权")
        if self._bridge is not None:
            if not self._process_exited.wait(self.parameters["STOP_TIMEOUT_S"]):
                raise RuntimeError("阻抗进程尚未退出，不能复用通信共享内存")
            self._bridge.join()
        else:
            self._finish_communication()
