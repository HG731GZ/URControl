"""UDP 收发、反馈节拍及目标适配器独立运行，直接与阻抗后端交换共享内存快照。"""

from copy import deepcopy
from pathlib import Path
import math
import multiprocessing as mp
import threading
import time

from UR_Utils.control_process_ipc import LatestSnapshot
from UR_Utils.impedance_reference import ReferencePublisher
from UR_Utils.impedance_sources import UDPImpedanceSource
from UR_Utils.URUdpClient import URUDPClient, UDPFeedback, TeleopState
from utils.HighPreciseTimer import run_periodic


class ImpedanceCommunicationChannels:
    """在通信进程启动前创建；后续每轮阻抗子进程继承同一组槽位，以 run_id 隔离轮次。"""

    def __init__(self, context):
        self.reference = LatestSnapshot(context, 8192)
        self.input_wakeup = context.Event()
        self.feedback = LatestSnapshot(context, 16384)
        self.status = LatestSnapshot(context, 131072)
        self.stop_reason = LatestSnapshot(context, 8192)
        self.stopping_run = context.RawValue("Q", 0)
        self.heartbeat = context.RawValue("d", 0)

    def request_stop(self, run_id, reason=None):
        """停止标志独立于数据槽，始终置位；原因槽只承载说明，不承担停止触发。"""
        try:
            if reason and self.stopping_run.value != run_id:
                self.stop_reason.publish(dict(run_id=run_id, reason=reason), blocking=True, timeout=0.005)
        finally:
            self.stopping_run.value = run_id
            self.input_wakeup.set()


class _CommunicationRun:
    def __init__(self, context, channels):
        self.run_id = context["run_id"]
        self.reference_source = context["source"]
        self.parameters = context["parameters"]
        self.directory = Path(context["directory"])
        self.channels = channels
        self.publisher = ReferencePublisher(
            self.run_id, self.reference_source, self.parameters,
            channels.reference, channels.input_wakeup, self.stopped, self.request_stop,
            context["submitted_seq"])
        self.status_sequence = self.feedback_sequence = 0
        self.status = dict(active=True, phase="PREPARING")
        self.bundle = dict(standard=None, measured=None, command=None, acceleration=None, applied=None)
        self.adapter = None
        self.log = None

    def stopped(self):
        return self.channels.stopping_run.value == self.run_id

    def request_stop(self, reason=None):
        self.channels.request_stop(self.run_id, reason)

    def submit_reference(self, frame):
        return self.publisher.submit(frame)

    def feedback(self, gripper):
        self.status_sequence, value = self.channels.status.read(self.status_sequence)
        if value is not None and value["run_id"] == self.run_id:
            self.status = value["status"]
        self.feedback_sequence, value = self.channels.feedback.read(self.feedback_sequence)
        if value is not None and value["run_id"] == self.run_id:
            self.bundle = value["bundle"]
        stopped = self.stopped()
        if stopped and self.adapter is not None:
            self.adapter.request_stop()
        commanding = (not stopped and self.status["active"]
                      and self.status["phase"] in ("RAMPING", "RUNNING", "ENDING"))
        now = time.monotonic()
        samples = {kind: sample if not stopped and sample is not None
                   and now - sample["received_monotonic_s"] <= self.parameters["FEEDBACK_TIMEOUT_S"]
                   else None for kind, sample in self.bundle.items() if kind != "applied"}
        feedback = UDPFeedback.from_samples(
            standard=samples["standard"], control=samples["command"] if commanding else None,
            measured=samples["measured"], acceleration=samples["acceleration"] if commanding else None,
            reference_source=2,
            teleop_state=TeleopState.IMPEDANCE if commanding and self.reference_source == "teleop"
            else TeleopState.OFF, gripper=gripper)
        applied = max((event for event in (self.bundle["applied"], self.status.get("udp_applied"))
                       if event is not None), key=lambda event: event["t_apply_us"], default=None)
        return feedback, applied


class _CommunicationRuntime:
    def __init__(self, client, channels, base_slot, monitor_slot, log_slot, peer):
        self.client, self.channels, self.peer = client, channels, peer
        self.base_slot, self.monitor_slot, self.log_slot = base_slot, monitor_slot, log_slot
        self.base_sequence = 0
        self.base = None
        self.run = None
        self.halt = threading.Event()
        self.error = None

    def tick(self):
        self.channels.heartbeat.value = time.monotonic()
        self.base_sequence, value = self.base_slot.read(self.base_sequence)
        if value is not None:
            self.base = value
        base = self.base
        feedback = (base["feedback"] if base is not None and time.monotonic() <= base["expires"]
                    else UDPFeedback())
        if base is not None:
            self.client.note_applied(base["applied"])
        run = self.run
        if run is not None:
            feedback, applied = run.feedback(feedback.gripper)
            self.client.note_applied(applied)
            if run.log is not None:
                self.log_slot.publish(dict(run_id=run.run_id, status=run.log.status()))
        self.client.queue_send_to(self.peer, feedback)
        self.monitor_slot.publish(self.client.get_monitor_snapshot())

    def periodic(self, frequency):
        try:
            run_periodic(frequency, self.halt, self.tick)
        except Exception as exc:
            self.error = str(exc)
            if self.run is not None:
                self.run.request_stop("UDP 通信调度异常：" + self.error)
            self.halt.set()

    def attach(self, context):
        if self.run is not None:
            raise RuntimeError("上一轮 UDP 通信尚未收尾")
        run = _CommunicationRun(context, self.channels)
        if run.reference_source == "teleop":
            run.adapter = UDPImpedanceSource(self.client, run, context["control_event_seq"])
            run.adapter.start()
        self.run = run

    def start_log(self, run_id):
        if self.run is None or self.run.run_id != run_id:
            raise ValueError("UDP 日志运行身份错误")
        self.run.log = self.client.start_feedback_log(self.run.directory, run_id)
        return self.run.log.status()

    def finish(self, run_id):
        run = self.run
        if run is None or run.run_id != run_id:
            raise ValueError("UDP 收尾运行身份错误")
        run.request_stop()
        if run.adapter is not None:
            run.adapter.close()
        result = None
        if run.log is not None:
            result = self.client.stop_feedback_log()
            self.log_slot.publish(dict(run_id=run_id, status=result), blocking=True, timeout=0.1)
        self.run = None
        return result


def _communication_main(settings, channels, base_slot, monitor_slot, log_slot, connection):
    """生命周期命令和日志收尾留在主线程，200 Hz 调度不等待界面 RPC。"""
    client = URUDPClient(bind_host=settings["bind_host"], bind_port=settings["bind_port"], peer=settings["peer"])
    runtime = _CommunicationRuntime(client, channels, base_slot, monitor_slot, log_slot, settings["peer"])
    timer = None
    try:
        client.start()
        runtime.tick()
        timer = threading.Thread(target=runtime.periodic, args=(settings["frequency"],),
                                 daemon=True, name="UDPFeedbackTimer")
        timer.start()
        connection.send((True, client.get_monitor_snapshot()))
        parent = mp.parent_process()
        while not runtime.halt.is_set() and parent.is_alive():
            if not connection.poll(0.05):
                continue
            operation, argument = connection.recv()
            try:
                if operation == "attach":
                    result = runtime.attach(argument)
                elif operation == "start_log":
                    result = runtime.start_log(argument)
                elif operation == "finish":
                    result = runtime.finish(argument)
                elif operation == "stop":
                    connection.send((True, None))
                    break
                else:
                    raise ValueError("未知 UDP 通信生命周期命令")
                connection.send((True, result))
            except Exception as exc:
                connection.send((False, str(exc)))
        if runtime.error:
            raise RuntimeError(runtime.error)
    except (EOFError, BrokenPipeError):
        if runtime.run is not None:
            runtime.run.request_stop("父进程通信管道已关闭")
    except Exception as exc:
        snapshot = client.get_monitor_snapshot()
        snapshot.update(last_error=str(exc), send_last_error=str(exc))
        monitor_slot.publish(snapshot)
        if timer is None:
            connection.send((False, str(exc)))
        raise
    finally:
        runtime.halt.set()
        if runtime.run is not None:
            runtime.run.request_stop("UDP 通信进程退出")
        if timer is not None:
            timer.join()
        try:
            if runtime.run is not None:
                runtime.finish(runtime.run.run_id)
        finally:
            client.stop()
            connection.close()


class _RemoteFeedbackLog:
    def __init__(self, owner, run_id, status):
        self.owner, self.run_id = owner, run_id
        self.value, self.sequence = status, 0
        self.finished = False

    def status(self):
        if not self.finished:
            self.sequence, value = self.owner._log_slot.read(self.sequence)
            if value is not None and value["run_id"] == self.run_id:
                self.value = value["status"]
            if not self.owner._process.is_alive():
                self.value = dict(self.value, log_error="UDP 通信进程已退出，日志收尾未确认", log_complete=False)
        return dict(self.value)


class URUDPProcess:
    """界面仅发布普通控制/夹爪快照和读取监视快照，阻抗高频数据不经界面中转。"""

    def __init__(self, *, bind_host, bind_port, peer, frequency=200):
        if not math.isfinite(frequency) or frequency <= 0:
            raise ValueError("UDP 反馈频率必须为有限正数")
        self.bind_host, self.bind_port, self.peer = bind_host, bind_port, peer
        context = mp.get_context("spawn")
        self.channels = ImpedanceCommunicationChannels(context)
        self._base_slot = LatestSnapshot(context, 8192)
        self._monitor_slot = LatestSnapshot(context, 16384)
        self._log_slot = LatestSnapshot(context, 8192)
        self._connection, child = context.Pipe()
        self._child_connection = child
        self._process = context.Process(
            target=_communication_main, name="UDPCommunication", daemon=True,
            args=(dict(bind_host=bind_host, bind_port=bind_port, peer=peer, frequency=frequency),
                  self.channels, self._base_slot, self._monitor_slot, self._log_slot, child))
        self._rpc_lock = threading.Lock()
        self._rpc_error = None
        self._snapshot_lock = threading.Lock()
        self._monitor_sequence = 0
        self._applied = None
        self._log = None

    def _receive_reply(self):
        deadline = time.monotonic() + 15
        while not self._connection.poll(0.05):
            if not self._process.is_alive():
                raise RuntimeError("UDP 通信进程已退出")
            if time.monotonic() >= deadline:
                raise TimeoutError("UDP 通信生命周期操作超时")
        ok, result = self._connection.recv()
        if not ok:
            raise RuntimeError(result)
        return result

    def _rpc(self, operation, argument=None):
        with self._rpc_lock:
            if self._rpc_error is not None:
                raise RuntimeError(self._rpc_error)
            if not self._process.is_alive():
                raise RuntimeError("UDP 通信进程未运行")
            try:
                self._connection.send((operation, argument))
                return self._receive_reply()
            except (TimeoutError, OSError, EOFError) as exc:
                # 操作结果不再确定时关闭管道；不能把迟到回复当作下一次操作的结果。
                self._rpc_error = "UDP 通信生命周期失败：" + str(exc)
                self._connection.close()
                raise

    def start(self):
        self._process.start()
        self._child_connection.close()
        self._monitor = self._receive_reply()
        self.bind_port = self._monitor["bind_address"][1]

    def get_monitor_snapshot(self):
        with self._snapshot_lock:
            self._monitor_sequence, value = self._monitor_slot.read(self._monitor_sequence)
            if value is not None:
                self._monitor = value
            result = deepcopy(self._monitor)
        if not self._process.is_alive():
            result.update(last_error="UDP 通信进程已退出", send_last_error="UDP 通信进程已退出")
        return result

    def note_applied(self, event):
        self._applied = event

    def queue_send_to(self, target, feedback, *, max_age=0.5):
        """仅发布非阻抗来源；通信进程用自己的时钟组帧并发送。"""
        if target != self.peer:
            raise ValueError("反馈地址必须与通信进程启动时一致")
        return self._base_slot.publish(dict(feedback=feedback, applied=self._applied,
                                            expires=time.monotonic() + max_age))

    def attach_impedance(self, *, run_id, source, parameters, directory, submitted_seq, control_event_seq):
        self._rpc("attach", dict(run_id=run_id, source=source, parameters=parameters,
                                 directory=str(directory), submitted_seq=submitted_seq,
                                 control_event_seq=control_event_seq))

    def start_feedback_log(self, directory, run_id):
        status = self._rpc("start_log", run_id)
        self._log = _RemoteFeedbackLog(self, run_id, status)
        return self._log

    def finish_impedance(self, run_id):
        result = self._rpc("finish", run_id)
        if self._log is not None:
            self._log.value, self._log.finished = result, True
            self._log = None

    def stop(self):
        if self._process.is_alive() and self._rpc_error is None:
            self._rpc("stop")
        self._process.join(15)
        if self._process.is_alive():
            raise RuntimeError("UDP 通信进程尚未完成退出")
        self._connection.close()
