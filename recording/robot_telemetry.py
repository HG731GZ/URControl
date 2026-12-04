"""机器人遥测：标准状态独立采集，轨迹测量按来源样本记录，不上传脚本。"""

from pathlib import Path
import threading
import time

from recording.telemetry_logger import TelemetryLogger
from UR_Utils.robot_state_fields import ROBOT_FIELDS, robot_sample
from UR_Utils.rtde_script_transport import ScriptRTDE


TELEMETRY_FREQUENCY_HZ = 500
RATIO_FIELDS = ("joint_position_deviation_ratios", "collision_detection_ratios")
MEASUREMENT_FIELDS = {
    "compensated_joint_torque": "values_nm",
    "joint_acceleration": "values_rad_s2",
}


class RobotTelemetryRecorder:
    """每轮创建一个实例；停止后保留状态和文件路径供界面展示。"""

    def __init__(self, robot_ip, *, compensated_torque_provider, base_dir=None, separate_measurements=False):
        self.robot_ip = robot_ip
        self._compensated_torque_provider = compensated_torque_provider
        self._separate_measurements = separate_measurements
        self._measurement_available = {kind: False for kind in MEASUREMENT_FIELDS}
        self._measurement_counts = {kind: 0 for kind in MEASUREMENT_FIELDS}
        self._measurement_peaks = {kind: None for kind in MEASUREMENT_FIELDS}
        self._logger = TelemetryLogger(
            base_dir=Path(__file__).resolve().parents[1] / "logs" / "telemetry"
            if base_dir is None else base_dir,
            embedded_compensation=not separate_measurements)
        self._stop = threading.Event()
        self._lock = threading.Lock()
        self._thread = threading.Thread(target=self._receive_loop, name="RobotTelemetry", daemon=True)
        self._status = {"phase": "starting", "error": None, "sample_count": 0, "latest": None,
                        "compensated_joint_torque": None}

    def start(self, context=None):
        """开启后台连接；主界面无需等待网络协商或磁盘操作。"""
        self._logger.start({
            "run_id": f"telemetry_{time.time_ns()}",
            "recording_kind": "robot_telemetry",
            "robot_ip": self.robot_ip,
            "frequency_hz": TELEMETRY_FREQUENCY_HZ,
            "measurement_storage": "separate_records" if self._separate_measurements else "embedded_cache",
            "independent_measurements": {
                "compensated_joint_torque": {
                    "source": "get_joint_torques", "values_field": "values_nm", "unit": "N*m",
                    "nominal_sample_hz": 250, "identity": ["run_id", "sample_seq"],
                    "timestamp": "robot_timestamp_s 为控制通道首次观测该样本的机器人时间；t_tau_us 为主机单调微秒",
                },
                "joint_acceleration": {
                    "source": "get_actual_joint_accelerations", "values_field": "values_rad_s2", "unit": "rad/s²",
                    "nominal_sample_hz": 250, "identity": ["run_id", "sample_seq"],
                    "timestamp": "robot_timestamp_s 为控制通道首次观测该样本的机器人时间；t_ddq_us 为主机单调微秒",
                },
            } if self._separate_measurements else None,
            "robot_fields": {
                name: {"rtde_type": field_type, "unit": unit, "description": description}
                for name, field_type, unit, description in ROBOT_FIELDS
            },
            "joint_torque_schema": {
                "version": 3,
                "unit": "N*m", "axis_order": ["J1", "J2", "J3", "J4", "J5", "J6"],
                "raw": "robot_telemetry.csv 的 raw_actual_current_as_torque_1～_6，实际电流换算力矩，保留重力、摩擦等分量",
                "compensated": ("compensated_joint_torque.csv 的 values_nm_1～_6，每个来源样本独立记录"
                                if self._separate_measurements else
                                "robot_telemetry.csv 的 compensated_joint_torque_sample_values_nm_1～_6，UR get_joint_torques() 补偿力矩，未滤波、未过死区"),
                "compensated_meaning": "UR 内部修正重力、摩擦等机器人自身运动所需力矩后的关节测量值",
                "compensated_processing": "保留接口返回值，主机不再扣除重力、摩擦或零偏，不做滤波和死区；阻抗寄存器量化分辨率为 1e-6 N*m",
                "compensated_reference": "https://www.universal-robots.com/manuals/EN/HTML/SW5_26/Content/prod-scriptmanual/all_scripts/get_joint_torques.htm",
                "availability": ("events.csv 的 kind=measurement_status 记录可用性变化及原因"
                                 if self._separate_measurements else
                                 "compensated_joint_torque_status 为 available 时样本列有效；unavailable 时样本列留空并记录 reason；读取错误结束本轮并报告"),
                "ordinary_time": "source=rtde_control_getJointTorques：保留调用的主机起止时间；robot_timestamp_s 为返回时关联的 RTDE 时间，不是精确力矩采样时刻",
                "impedance_time": "source=impedance_get_joint_torques：run_id/sample_seq 标识力矩测量，robot_timestamp_s 为首次观测该样本的 RTDE 帧时间",
                "sampling": ("标准状态目标 500 Hz；补偿力矩和加速度按新来源样本写入，不在标准帧中重复附带"
                             if self._separate_measurements else
                             "标准状态目标 500 Hz；补偿力矩复用独立后台缓存，保留来源时间，不保证同频或与 raw 同步"),
            },
            "scope": ("标准 RTDE 字段、独立补偿力矩和实测加速度样本"
                      if self._separate_measurements else "标准 RTDE 字段与当前控制通道的补偿力矩缓存"),
            "context": context,
        })
        self._thread.start()

    def request_stop(self):
        """仅停止本次记录，不发送机器人停止或其他控制命令。"""
        self._stop.set()
        with self._lock:
            if self._status["phase"] != "finished":
                self._status["phase"] = "stopping"

    def close(self):
        """断开设备或关闭应用时等待接收结束及日志排空。"""
        self.request_stop()
        self._thread.join()

    def get_status(self):
        """返回已发布快照；原始样本发布后不再修改。"""
        with self._lock:
            status = dict(self._status)
            status["measurement_counts"] = dict(self._measurement_counts)
        status["log"] = self._logger.get_status()
        return status

    def record_measurement(self, kind, sample):
        """控制通道只提交新采样号，完整保留来源身份、观测时间及六轴值。"""
        if not self._measurement_available[kind]:
            self._logger.record("measurement_status", {
                "measurement": kind, "status": "available", "reason": None,
                "run_id": sample["run_id"], "sample_seq": sample["sample_seq"],
                "robot_timestamp_s": sample["robot_timestamp_s"],
            })
            self._measurement_available[kind] = True
        if not self._logger.record(kind, sample):
            error = self._logger.get_status()["error"]
            raise RuntimeError(f"实测样本写入失败：{error or '日志队列已满或记录已经结束'}")
        values = [abs(value) for value in sample[MEASUREMENT_FIELDS[kind]]]
        with self._lock:
            self._measurement_counts[kind] += 1
            peak = self._measurement_peaks[kind]
            self._measurement_peaks[kind] = values if peak is None else [
                max(a, b) for a, b in zip(peak, values)]

    def set_measurements_unavailable(self, reason):
        """状态变化只写一次；停止边界即使日志已失败也继续执行运动停止监督。"""
        for kind in MEASUREMENT_FIELDS:
            self._logger.record("measurement_status", {
                "measurement": kind, "status": "unavailable", "reason": reason,
            })
            self._measurement_available[kind] = False

    def _receive_loop(self):
        """独立采样，明确记录接收错误与观测缺口，不自动重连。"""
        connection = None
        summary = {
            "sample_count": 0, "first_timestamp_s": None, "last_timestamp_s": None,
            "max_timestamp_interval_s": None, "timestamp_gap_count": 0,
            "estimated_missing_frames": 0, "nonpositive_timestamp_interval_count": 0,
            "max_actual_execution_time_ms": None,
            "max_ratios": {name: None for name in RATIO_FIELDS},
            "max_abs_raw_joint_torque_nm": None, "max_abs_compensated_joint_torque_nm": None,
            "compensated_available_frame_count": 0, "compensated_unavailable_frame_count": 0,
            "compensated_source_frame_counts": {},
            "compensated_count_scope": "按附带有效补偿缓存的标准 RTDE 帧计数，不是独立补偿采样数量",
            "gap_scope": "只统计已接收 RTDE 样本的时间缺口，不表示伺服帧缺失",
            "error": None,
        }
        if self._separate_measurements:
            # 旧字段按附带缓存的帧计数；独立测量使用各自的样本数量。
            for key in ("compensated_available_frame_count", "compensated_unavailable_frame_count",
                        "compensated_source_frame_counts", "compensated_count_scope"):
                del summary[key]
        try:
            connection = ScriptRTDE(self.robot_ip, buffer_limit_bytes=65536)
            connection.connect()
            version = connection.get_controller_version()
            names = [field[0] for field in ROBOT_FIELDS]
            types = [field[1] for field in ROBOT_FIELDS]
            connection.send_output_setup(names, types, frequency=TELEMETRY_FREQUENCY_HZ)
            self._logger.update_context({"controller_version": list(version)})
            if not connection.send_start():
                raise RuntimeError("控制器拒绝开始遥测同步")
            with self._lock:
                self._status["phase"] = "stopping" if self._stop.is_set() else "recording"
            while not self._stop.is_set():
                state = connection.receive()
                if state is None:
                    raise TimeoutError("遥测一秒内未收到机器人状态")
                raw = robot_sample(state)
                payload = {"host_monotonic_s": time.monotonic(), "raw": raw}
                compensated = None
                if not self._separate_measurements:
                    compensated = self._compensated_torque_provider()
                    if compensated["status"] == "error":
                        raise RuntimeError(f"补偿力矩读取失败：{compensated['reason']}")
                    payload["compensated_joint_torque"] = compensated
                accepted = self._logger.record("robot_telemetry", payload)
                if not accepted:
                    log_error = self._logger.get_status()["error"]
                    if log_error is not None:
                        raise RuntimeError(f"遥测写盘失败：{log_error}")
                previous = summary["last_timestamp_s"]
                if previous is None:
                    summary["first_timestamp_s"] = raw["timestamp"]
                    summary["max_actual_execution_time_ms"] = raw["actual_execution_time"]
                    summary["max_ratios"] = {name: raw[name] for name in RATIO_FIELDS}
                    summary["max_abs_raw_joint_torque_nm"] = [abs(value) for value in raw["actual_current_as_torque"]]
                else:
                    interval = raw["timestamp"] - previous
                    maximum = summary["max_timestamp_interval_s"]
                    summary["max_timestamp_interval_s"] = interval if maximum is None else max(maximum, interval)
                    summary["nonpositive_timestamp_interval_count"] += int(interval <= 0)
                    if interval > 1.5 / TELEMETRY_FREQUENCY_HZ:
                        summary["timestamp_gap_count"] += 1
                        summary["estimated_missing_frames"] += round(interval * TELEMETRY_FREQUENCY_HZ) - 1
                    summary["max_actual_execution_time_ms"] = max(
                        summary["max_actual_execution_time_ms"], raw["actual_execution_time"])
                    summary["max_ratios"] = {
                        name: [max(old, current) for old, current in zip(summary["max_ratios"][name], raw[name])]
                        for name in RATIO_FIELDS
                    }
                    summary["max_abs_raw_joint_torque_nm"] = [
                        max(old, abs(value)) for old, value in
                        zip(summary["max_abs_raw_joint_torque_nm"], raw["actual_current_as_torque"])
                    ]
                if compensated is not None and compensated["status"] == "available":
                    summary["compensated_available_frame_count"] += 1
                    sample = compensated["sample"]
                    counts = summary["compensated_source_frame_counts"]
                    counts[sample["source"]] = counts.get(sample["source"], 0) + 1
                    torques = [abs(value) for value in sample["values_nm"]]
                    maximum = summary["max_abs_compensated_joint_torque_nm"]
                    summary["max_abs_compensated_joint_torque_nm"] = (torques if maximum is None else
                        [max(old, current) for old, current in zip(maximum, torques)])
                elif compensated is not None:
                    summary["compensated_unavailable_frame_count"] += 1
                summary["last_timestamp_s"] = raw["timestamp"]
                summary["sample_count"] += 1
                with self._lock:
                    self._status.update(sample_count=summary["sample_count"], latest=raw,
                                        compensated_joint_torque=compensated)
        except Exception as exc:
            # 后台异常必须进入界面和结束摘要，不能让线程静默退出。
            summary["error"] = f"{type(exc).__name__}: {exc}"
            with self._lock:
                self._status["error"] = summary["error"]
        finally:
            if connection is not None:
                connection.disconnect()
            if self._separate_measurements:
                with self._lock:
                    summary.update(
                        measurement_sample_counts=dict(self._measurement_counts),
                        measurement_count_scope="按已提交的独立来源样本计数，实际落盘完整性以丢弃与错误统计为准",
                        max_abs_compensated_joint_torque_nm=self._measurement_peaks["compensated_joint_torque"],
                        max_abs_joint_acceleration_rad_s2=self._measurement_peaks["joint_acceleration"],
                    )
            self._logger.finish(summary)
            with self._lock:
                self._status["phase"] = "finished"
