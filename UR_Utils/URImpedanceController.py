"""唯一通信进程内的阻抗控制后端；闭环只在 URScript 内执行。"""

import sys
from importlib.metadata import version as package_version
import time
import traceback
from pathlib import Path
from UR_Utils import impedance_config as config
from UR_Utils import impedance_telemetry as protocol
from UR_Utils.impedance_sources import TrajectorySource
from UR_Utils.no_load_trajectory import NoLoadTrajectory
from UR_Utils.rtde_script_transport import ScriptRTDE, ScriptClient
from UR_Utils.control_stop import confirm_stopped
from recording.impedance_logger import ImpedanceLogger
from recording.trajectory_recording import TrajectoryRecording
from UR_Utils.udp_events import monotonic_us, applied_event


def idle_impedance_status():
    return dict(
        active=False,
        phase="IDLE",
        running=False,
        stopped_confirmed=True,
        cleanup_pending=False,
        last_error=None,
        sample=None,
        q_source=None,
        run_id=None,
        log_directory=None,
        automatic_telemetry=None,
    )


class URImpedanceController:
    def __init__(
        self,
        ip,
        parameters,
        run_id,
        source,
        trajectory,
        play_hz,
        directory,
        stop_event,
        service,
        publish_torque,
        parameter_revision=None,
        wait_for_input=time.sleep,
        udp_feedback_logging=False,
    ):
        self.ip = ip
        self.parameters = config.validate(parameters, reference_source=source)
        self.run_id = run_id
        self.source, self.trajectory, self.play_hz = source, trajectory, play_hz
        self.no_load_trajectory = isinstance(trajectory, NoLoadTrajectory)
        self.teleop_control = source in ("teleop", "trajectory")
        self.stop_event, self.service = stop_event, service
        self.publish_torque = publish_torque
        self.wait_for_input = wait_for_input
        self.status = {
            **idle_impedance_status(),
            "active": True,
            "phase": "PREPARING",
            "stopped_confirmed": False,
            "run_id": run_id,
            "source": source,
            "control_branch": "teleop" if self.teleop_control else "joint_step",
            "play_hz": play_hz,
            "log_directory": str(directory),
        }
        self.frame = None
        self.recording = None
        self.conn = self.script_client = None
        self.uploaded = False
        self.stop_deadline = None
        self.stage = "初始化"
        self.logger = ImpedanceLogger(
            directory,
            dict(
                record_type="joint_impedance_run",
                register_protocol_version=protocol.VERSION,
                joint_acceleration={
                    "source": "get_actual_joint_accelerations",
                    "unit": "rad/s²", "axis_order": ["J1", "J2", "J3", "J4", "J5", "J6"],
                    "register_resolution": 1e-6, "nominal_sample_hz": 250,
                    "filter": "none", "timestamp": "first_rtde_observation",
                },
                schema_version=7,
                control_branch="teleop" if self.teleop_control else "joint_step",
                torque_control=(
                    {
                        "law": "velocity_limited_pd",
                        "work_speed_limit_rad_s": config.teleop_work_speed_limits(self.parameters),
                    }
                    if self.teleop_control else {"law": "pd"}
                ),
                teleop_velocity_input={
                    "source": ("UDP J1-J6" if source == "teleop" else
                               "scaled_csv_qd" if self.no_load_trajectory else "linear_position_slope"),
                    "target_submission": ("on_new_source_frame" if source == "teleop" else
                                          "playback_points_with_hold_refresh" if self.no_load_trajectory else "100_hz"),
                    "unit": "rad/s",
                    "master_filter": "none",
                    "receiver_filter": "none",
                    "input_limit": ("REF_MAX_QD_RAD_S" if self.parameters["TELEOP_REF_MODE"] == config.POSITION_VELOCITY
                                    else "zero"),
                    "reference_model": self.parameters["TELEOP_REF_MODE"],
                } if self.teleop_control else None,
                parameters=self.parameters,
                parameter_revision=parameter_revision,
                run_id=run_id,
                source=source,
                udp_feedback_log={
                    "enabled": udp_feedback_logging,
                    "file": "udp_feedback.csv",
                    "metadata": "udp_feedback_metadata.json",
                    "summary": "udp_feedback_summary.json",
                    "writer": "UDP 通信进程发送线程提交，进程内独立日志线程解包落盘",
                },
                robot_ip=ip,
                play_hz=play_hz,
                source_file=trajectory.path if self.no_load_trajectory else None,
                python_version=sys.version,
                dependencies={
                    name: package_version(name)
                    for name in ("numpy", "UrRtde", "ur-rtde")
                },
                environment="URSim" if ip in ("localhost", "127.0.0.1") else "robot",
                time_definition=(
                    "sample.csv 为机器人同周期快照；reference.csv 使用主机单调时钟，按 adopted_reference_seq 关联"
                    + ("；遥测 robot_telemetry.csv 保存 500 Hz 标准状态，raw_timestamp 为机器人时间；"
                       "compensated_joint_torque.csv/joint_acceleration.csv 每个来源样本单独记录，"
                       "robot_timestamp_s 为首次 RTDE 观测时间"
                       if source == "trajectory" else
                       "；standard.csv 的 actual_TCP_force_1～_6 为 Fx/Fy/Fz（N）、Mx/My/Mz（N*m）；"
                       "timestamp 与 sample.csv 的 robot_timestamp_s 对应快照观测时间；"
                       "compensated_joint_torque_ 前缀列保存新的 get_joint_torques() 样本，"
                       "values_nm_1～_6 按 J1～J6 排列，robot_timestamp_s 为首次 RTDE 观测时间"
                       if self.teleop_control else "")
                ),
            ),
        )

    def request_stop(self, error=None):
        if error and not self.status["last_error"]:
            self.status["last_error"] = error
        if self.stop_deadline is None:
            self.stop_deadline = time.monotonic() + self.parameters["STOP_TIMEOUT_S"]
            self.logger.record(
                "stop_requested", {"error": error, "deadline": self.stop_deadline}
            )
        self.stop_event.set()
        self.status.update(phase="STOPPING", running=False)

    def run(self):
        cfg = self.parameters
        try:
            self._execute()
            # 停止标志可能在本轮读取输入后置位，写终态前取出对应的停止原因。
            self.service(self)
        except Exception as exc:
            self.logger.record("backend_error", {
                "stage": self.stage,
                "exception_type": type(exc).__name__,
                "message": str(exc),
                "traceback": traceback.format_exc(),
            })
            self.request_stop(f"{self.stage}：{exc}")
        finally:
            if self.recording is not None:
                self.recording.end_measurements()
            # 停止监督独立于故障数据通道，旧的 RTDE 时间戳不参与静止确认。
            if self.uploaded:
                self.request_stop()
                try:
                    confirm_stopped(
                        self.ip,
                        deadline=self.stop_deadline,
                        speed_limit=cfg["STATIONARY_QD_RAD_S"],
                        window=cfg["STOP_CONFIRM_S"],
                        record=self.logger.record,
                    )
                    self.status.update(
                        active=False, phase="STOPPED_CONFIRMED", stopped_confirmed=True
                    )
                except Exception as exc:
                    self.status.update(
                        active=True, phase="STOP_UNCONFIRMED", stop_error=str(exc)
                    )
            else:
                self.status.update(
                    active=False, phase="CANCELLED", stopped_confirmed=True
                )
            self.status["running"] = False
            if self.conn is not None:
                self.conn.disconnect()
            if self.script_client is not None:
                self.script_client.close()
            if self.recording is not None:
                progress = self.recording.finish()
                self.status["automatic_telemetry"] = progress
                if progress["error"] and not self.status["last_error"]:
                    self.status["last_error"] = "自动遥测收尾失败：" + progress["error"]
            self.logger.record("terminal", self.status.copy())
            self.status.update(self.logger.finish(self.status))

    def _set_stage(self, stage):
        """记录启动与运行阶段，供异常定位和启动耗时分析。"""
        self.stage = stage
        self.logger.record("backend_stage", {"stage": stage})

    def _execute(self):
        cfg = self.parameters
        udp_source = self.source == "teleop"
        self.service(self)
        if self.stop_event.is_set():
            return
        self._set_stage("准备运行文件")
        # 开启 RTDE 数据流后必须持续读取，整条轨迹存档和脚本生成在建连前完成。
        if self.source in ("trajectory", "step"):
            self.trajectory.save(
                self.logger.directory / (
                    "step.json" if self.source == "step" else "trajectory.csv"
                )
            )
            self.logger.update_context({"file_hz": self.trajectory.sample_hz})
            if self.no_load_trajectory:
                self.logger.update_context(self.trajectory.playback_metadata(self.play_hz))
                self.status.update(self.trajectory.playback_metadata(self.play_hz))
        script = config.render_script(cfg, self.run_id, self.source)
        (self.logger.directory / "control.script").write_text(script)
        self.service(self)
        if self.stop_event.is_set():
            return
        if self.source == "trajectory":
            self._set_stage("准备自动轨迹日志")
            self.recording = TrajectoryRecording(
                self.ip, self.logger, mode="impedance_teleop", play_hz=self.play_hz,
            )
            if not self.recording.start(self.stop_event, cfg["START_TIMEOUT_S"]):
                return
            self.status["automatic_telemetry"] = self.recording.progress()
            self.service(self)
            if self.stop_event.is_set():
                return
        self._set_stage("建立控制连接")
        conn = self.conn = ScriptRTDE(self.ip, buffer_limit_bytes=1048576)
        conn.connect()
        version = conn.get_controller_version()
        if version[0] != 5 or version[1] < 26:
            raise RuntimeError(f"要求 PolyScope 5.26+，实际 {version}")
        packet = conn.send_input_setup(protocol.INPUT_NAMES, protocol.INPUT_TYPES)
        standard_fields = protocol.TELEOP_STANDARD if self.teleop_control else protocol.STANDARD
        output_fields = {**standard_fields, **protocol.OUTPUT_REGISTERS}
        conn.send_output_setup(list(output_fields), list(output_fields.values()), frequency=500)
        self.script_client = ScriptClient(
            self.ip, port=30001, timeout=1, auto_connect=True
        )
        self._set_stage("RTDE 同步与预检")
        if not conn.send_start():
            raise RuntimeError("RTDE 拒绝同步")
        baseline = conn.receive()
        if baseline is None:
            raise RuntimeError("没有预检反馈")
        if (
            baseline.runtime_state != 1
            or baseline.robot_mode != 7
            or baseline.safety_mode != 1
        ):
            raise RuntimeError("要求程序已退出、机器人 RUNNING、NORMAL")
        if max(map(abs, baseline.actual_qd)) > cfg["STATIONARY_QD_RAD_S"]:
            raise RuntimeError("预检要求机器人静止")
        if any(
            abs(a - b) > 1e-6
            for a, b in zip(baseline.tcp_offset, cfg["EXPECTED_TCP_OFFSET"])
        ):
            raise RuntimeError("实际 TCP 与本轮配置不匹配")
        if baseline.target_speed_fraction != 1:
            raise RuntimeError("要求速度滑条及速度缩放 100%")
        anchor = list(baseline.actual_q)
        if self.no_load_trajectory:
            self.trajectory.bind(anchor, cfg, self.play_hz)
        # 上传前初始化输入，收到机器人就绪锚点后才允许进入运行。
        self.logger.update_context(
            {
                "controller_version": version,
                "preflight_anchor": anchor,
                "payload": baseline.payload,
                "tcp_offset": baseline.tcp_offset,
            }
        )
        for name in protocol.INPUT_NAMES:
            setattr(packet, name, 0)
        setattr(packet, "input_int_register_24", protocol.VERSION)
        setattr(packet, "input_int_register_25", self.run_id)
        self._set_stage("初始化 RTDE 输入")
        self._send(packet)
        self.service(self)
        if self.stop_event.is_set():
            return
        self._set_stage("上传阻抗脚本")
        self.uploaded = True  # 部分上传也可能已经启动程序，需要停止监督。
        self.script_client.send_script(script)
        self._set_stage("等待阻抗就绪")
        start = time.monotonic()
        last_feedback = start
        next_playback_send = next_heartbeat = start
        last_timestamp = baseline.timestamp
        last_cycle = -1
        last_phase = None
        backlog_since = None
        reference_seq = heartbeat = 0
        submitted_sources = {}
        last_adopted = 0
        last_torque_seq = 0
        last_acceleration_seq = 0
        torques = {"standard": None, "measured": None, "command": None, "acceleration": None, "applied": None}
        torques_updated = False
        player = None
        ready = False
        seen_running = False
        end_since = settled_since = None
        while True:
            now = time.monotonic()
            self.service(self)
            if self.stop_event.is_set():
                self.request_stop()
                setattr(packet, "input_int_register_26", 2)
                self._send(packet)
                self._drain_terminal()
                return
            if self.logger.error:
                raise RuntimeError("日志写盘失败：" + self.logger.error)
            # 有界排空接收队列，避免把历史积压反馈当作新鲜状态。
            for _ in range(32):
                state = conn.receive_once()
                if state is None:
                    break
                if state.timestamp <= last_timestamp:
                    continue
                sample_us = monotonic_us()
                torques["standard"] = {
                    "actual_q": list(state.actual_q), "actual_qd": list(state.actual_qd),
                    "actual_current_as_torque": list(state.actual_current_as_torque),
                    "t_state_us": sample_us, "received_monotonic_s": sample_us / 1e6,
                }
                torques_updated = True
                last_timestamp = state.timestamp
                last_feedback = now
                measured = protocol.decode_compensated_torque(state, self.run_id, last_torque_seq, now)
                if measured is not None:
                    last_torque_seq = measured["sample_seq"]
                    torques["measured"] = measured
                    torques_updated = True
                acceleration = protocol.decode_joint_acceleration(state, self.run_id, last_acceleration_seq, now)
                if acceleration is not None:
                    last_acceleration_seq = acceleration["sample_seq"]
                    torques["acceleration"] = acceleration
                    torques_updated = True
                if measured is not None:
                    measured["t_tau_us"] = sample_us
                if acceleration is not None:
                    acceleration["t_ddq_us"] = sample_us
                if self.recording is not None:
                    self.recording.record_measurements(measured, acceleration)
                else:
                    standard = {name: getattr(state, name) for name in standard_fields}
                    standard["joint_acceleration"] = acceleration
                    if self.teleop_control:
                        standard["compensated_joint_torque"] = measured
                    self.logger.record("standard", standard)
                if self.teleop_control and state.output_int_register_24 == self.run_id:
                    adopted = state.output_int_register_47
                    if adopted > last_adopted:
                        self.logger.record("adoption", dict(reference_seq=adopted,
                                                           robot_timestamp_s=state.timestamp))
                        last_adopted = adopted
                sample = protocol.decode(state, self.run_id)
                if ready and (
                    state.safety_mode != 1
                    or state.robot_mode != 7
                    or state.target_speed_fraction != 1
                    or (seen_running and state.speed_scaling < 0.99)
                ):
                    raise RuntimeError("机器人模式/安全状态/速度缩放改变")
                new_sample = sample is not None and sample["cycle_seq"] != last_cycle
                if new_sample:
                    last_cycle = sample["cycle_seq"]
                    adopted_seq = sample["adopted_reference_seq"]
                    source_sample = submitted_sources.get(adopted_seq)
                    # 已跳过的提交不会再出现在更新的冻结页；保留当前采纳及尚待采纳的提交。
                    for sequence in list(submitted_sources):
                        if sequence < adopted_seq:
                            del submitted_sources[sequence]
                    commanding = sample["phase"] in ("RAMPING", "RUNNING", "ENDING") and not sample["final"]
                    torques["command"] = (
                        {"values_nm": sample["tau_cmd"], "q_ref": sample["q_ref"], "qd_ref": sample["qd_ref"],
                         "received_monotonic_s": sample_us / 1e6, "t_tau_us": sample_us,
                         "udp_source": source_sample}
                        if commanding and state.runtime_state == 2 else None
                    )
                    torques_updated = True
                # 第五步之间增发的命令快照只供 UDP 使用，常规诊断仍按原周期处理。
                if new_sample and (last_cycle % 5 == 0 or sample["phase"] == "ARMED" or sample["final"]):
                    self.status.update(
                        sample=sample,
                        phase=sample["phase"],
                        running=sample["phase"] in ("RUNNING", "ENDING"),
                    )
                    if sample["phase"] != last_phase:
                        self.logger.record(
                            "state_transition",
                            dict(
                                previous=last_phase,
                                current=sample["phase"],
                                cycle_seq=sample["cycle_seq"],
                            ),
                        )
                        last_phase = sample["phase"]
                    self.logger.record("sample", sample)
                    if sample.get("final"):
                        self.status["final_statistics_received"] = True
                    if sample["fault"]:
                        raise RuntimeError(sample["fault"])
                    if not ready and sample["phase"] == "ARMED":
                        anchor = sample["q_actual"]
                        self.logger.update_context({"anchor": anchor})
                        if self.source in ("trajectory", "step"):
                            bound = self.trajectory.bind(anchor, cfg, self.play_hz)
                            player = TrajectorySource(
                                bound,
                                self.play_hz,
                                self.run_id,
                                cfg["PLAYBACK_MAX_LAG_S"],
                                self.source,
                            )
                        ready = True
                    if sample["phase"] in ("RUNNING", "ENDING"):
                        if not seen_running:
                            self._set_stage("阻抗运行")
                        seen_running = True
                if seen_running and state.runtime_state != 2:
                    raise RuntimeError("运行程序中断或暂停")
            if conn.last_receive_drained:
                backlog_since = None
                if torques_updated:
                    self.publish_torque(torques)
                    torques_updated = False
            elif backlog_since is None:
                backlog_since = now
            elif now - backlog_since > cfg["FEEDBACK_TIMEOUT_S"]:
                raise RuntimeError("RTDE 反馈缓冲持续积压，不能确认当前状态")
            if now - last_feedback > cfg["FEEDBACK_TIMEOUT_S"]:
                raise RuntimeError("RTDE 反馈停滞")
            if not seen_running and now - start > cfg["START_TIMEOUT_S"]:
                raise RuntimeError("阻抗启动握手超时")
            error = self.script_client.poll_script_error(
                deadline=now + 0.001, max_read_bytes=65536, buffer_limit_bytes=65536
            )
            if error:
                raise RuntimeError(error)
            heartbeat_due = now >= next_heartbeat
            if heartbeat_due:
                if self.recording is not None:
                    self.status["automatic_telemetry"] = self.recording.check()
                heartbeat += 1
                setattr(packet, "input_int_register_27", heartbeat)
                self.status["heartbeat_seq"] = heartbeat
                next_heartbeat = now + 0.02
            if udp_source:
                # 输入寄存器 29 保存上次提交的源帧号。同角度的新包也有自己的身份。
                new_target = ready and (reference_seq == 0 or self.frame.source_seq > packet.input_int_register_29)
                send_due = new_target or heartbeat_due
            elif self.no_load_trajectory:
                new_target = ready and player.due(now, seen_running)
                send_due = new_target or heartbeat_due
            else:
                send_due = now >= next_playback_send
                new_target = ready and send_due
                if send_due:
                    next_playback_send = now + 0.01
            if new_target:
                if player is not None:
                    self.frame = player.sample(now, seen_running)
                frame = self.frame
                if frame is None:
                    raise RuntimeError("没有有效首目标")
                age = frame.check(self.run_id, time.monotonic(), cfg)
                if (
                    self.source != "teleop"
                    and not seen_running
                    and max(abs(a - b) for a, b in zip(frame.q_rad, anchor))
                    > cfg["START_TOLERANCE_RAD"]
                ):
                    raise RuntimeError("首目标未与实际锚点同步")
                reference_seq += 1
                ints = [
                    protocol.VERSION,
                    self.run_id,
                    1,
                    heartbeat,
                    {"teleop": 1, "trajectory": 2, "step": 3}[self.source],
                    frame.source_seq,
                    reference_seq,
                    1,
                    int(frame.end_of_source),
                    reference_seq,
                ]
                for n, v in enumerate(ints, 24):
                    setattr(packet, f"input_int_register_{n}", v)
                for n, v in enumerate(
                    (*frame.q_rad, age, frame.trajectory_row_position), 24
                ):
                    setattr(packet, f"input_double_register_{n}", v)
                qd_used = None
                if self.teleop_control:
                    qd_used = [0.0] * 6
                    if cfg["TELEOP_REF_MODE"] == config.POSITION_VELOCITY:
                        qd_used = [max(-limit, min(limit, speed))
                                   for speed, limit in zip(frame.qd_rad_s, cfg["REF_MAX_QD_RAD_S"])]
                    for n, speed in enumerate(qd_used, 32):
                        setattr(packet, f"input_double_register_{n}", speed)
                self.status.update(
                    q_source=list(frame.q_rad),
                    source_age_s=age,
                    reference_seq=reference_seq,
                    trajectory_row_position=frame.trajectory_row_position,
                )
                self.logger.record(
                    "reference",
                    dict(
                        reference_seq=reference_seq,
                        source_seq=frame.source_seq,
                        q_source=frame.q_rad,
                        qd_source_raw=frame.qd_rad_s,
                        qd_source_used=qd_used,
                        source_monotonic_s=frame.source_monotonic_s,
                        source_age_s=age,
                        row_position=frame.trajectory_row_position,
                    ),
                )
                if frame.end_of_source:
                    if end_since is None:
                        end_since = now
                    sample = self.status["sample"]
                    settled = (
                        sample
                        and max(
                            abs(a - b) for a, b in zip(frame.q_rad, sample["q_ref"])
                        )
                        < 0.0005
                        and max(map(abs, sample["qd_actual"]))
                        < cfg["STATIONARY_QD_RAD_S"]
                        and (not self.no_load_trajectory or max(
                            abs(a - b) for a, b in zip(frame.q_rad, sample["q_actual"]))
                             <= cfg["START_TOLERANCE_RAD"])
                    )
                    if settled:
                        if settled_since is None:
                            settled_since = now
                        if now - settled_since >= cfg["END_HOLD_S"]:
                            self.status["completed_trajectory"] = True
                            self.request_stop()
                    else:
                        settled_since = None
                    if now - end_since > cfg["END_SETTLE_TIMEOUT_S"]:
                        raise RuntimeError("末点收敛超时")
            if send_due:
                if self.stop_event.is_set():
                    continue
                send_started = time.monotonic()
                if udp_source and reference_seq:
                    # 纯心跳包复用已提交的目标身份，源年龄始终从原始收包时刻计算。
                    age = self.frame.check(self.run_id, send_started, cfg)
                    packet.input_double_register_30 = age
                    self.status["source_age_s"] = age
                self._send(packet)
                if self.teleop_control and new_target:
                    # 文件轨迹沿用实际播放目标及源速度，主端身份为零；按采纳序号与控制页对齐。
                    identity = frame.udp_identity if udp_source else (0, 0)
                    submitted_sources[reference_seq] = dict(
                        master_session=identity[0], cmd_seq=identity[1],
                        q_source=frame.q_rad, qd_source=frame.qd_rad_s)
                if udp_source and new_target:
                    event = applied_event(frame.udp_identity, frame.q_rad, "impedance.send_prepared 返回成功")
                    torques["applied"] = event
                    self.status["udp_applied"] = event
                    torques_updated = True
                    self.publish_torque(torques)
                if self.teleop_control and new_target:
                    self.logger.record("rtde_send", dict(
                        reference_seq=reference_seq, source_seq=frame.source_seq,
                        send_start_monotonic_s=send_started, send_done_monotonic_s=time.monotonic()))
            # 无目标时仍按反馈服务周期检查 RTDE，新帧或停止通知可提前唤醒。
            self.wait_for_input(0.0005)

    def _drain_terminal(self):
        deadline = min(self.stop_deadline, time.monotonic() + 0.15)
        while time.monotonic() < deadline:
            state = self.conn.receive_once()
            if state is not None:
                sample = protocol.decode(state, self.run_id)
                if sample and sample.get("final"):
                    self.status["sample"] = sample
                    self.status["final_statistics_received"] = True
                    self.logger.record("sample", sample)
                    return
            time.sleep(0.0005)

    def _send(self, packet):
        self.conn.send_prepared(
            self.conn.prepare_inputs(packet),
            deadline=time.monotonic() + self.parameters["SEND_TIMEOUT_S"],
        )
