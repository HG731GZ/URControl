"""数值日志按类型写 CSV；固定列展开向量，事件详情完整保留。"""

from contextlib import ExitStack
import csv
import heapq
import json
import math
from pathlib import Path

from UR_Utils.robot_state_fields import ROBOT_FIELDS
from UR_Utils.impedance_telemetry import TELEOP_STANDARD


CONTROL_ENVELOPE = {"seq": int, "host_monotonic_s": float}
TELEMETRY_ENVELOPE = {
    "log_schema_version": int, "run_id": str, "seq": int,
    "wall_time_ns": int, "monotonic_ns": int, "logging_enabled": bool,
}
ROBOT_SCHEMA = {
    name: (float, int(rtde_type[6])) if rtde_type.startswith("VECTOR") else
    float if rtde_type == "DOUBLE" else int
    for name, rtde_type, _, _ in ROBOT_FIELDS
}
TORQUE_SCHEMA = {
    "source": str, "run_id": int, "sample_seq": int, "robot_timestamp_s": float,
    "received_monotonic_s": float, "read_started_monotonic_s": float,
    "read_finished_monotonic_s": float, "t_tau_us": int, "values_nm": (float, 6),
}
ACCELERATION_SCHEMA = {
    "source": str, "run_id": int, "sample_seq": int, "robot_timestamp_s": float,
    "received_monotonic_s": float, "t_ddq_us": int, "values_rad_s2": (float, 6),
}
COMPENSATED_CACHE_SCHEMA = {"status": str, "reason": str, "sample": TORQUE_SCHEMA}
UDP_FEEDBACK_METADATA_SCHEMA = dict.fromkeys((
    "version", "kind", "reference_source", "teleop_state", "slave_session", "fb_seq",
    "echo_master_session", "echo_cmd_seq", "echo_t1_us", "t2_us", "t3_us",
    "applied_master_session", "applied_cmd_seq", "t_apply_us",
    "source_master_session", "source_cmd_seq", "t_state_us", "t_control_us",
    "t_tau_measured_us", "t_ddq_us",
), int)
UDP_FEEDBACK_VALUE_SCHEMA = {
    **dict.fromkeys(("q_actual", "qd_actual", "qdd_actual", "q_ref", "qd_ref",
                     "q_source", "qd_source", "tau_cmd", "tau_measured", "tau_raw"), (float, 6)),
    "gripper": (float, 3),
}
DATA_SCHEMAS = {
    "udp_feedback": {
        "send_done_us": int, "target_host": str, "target_port": int,
        "success": bool, "error": str,
        **UDP_FEEDBACK_METADATA_SCHEMA, **UDP_FEEDBACK_VALUE_SCHEMA,
    },
    "robot_telemetry": {"host_monotonic_s": float, "raw": ROBOT_SCHEMA},
    "compensated_joint_torque": TORQUE_SCHEMA,
    "joint_acceleration": ACCELERATION_SCHEMA,
    "standard": {
        **{name: ROBOT_SCHEMA[name] for name in TELEOP_STANDARD},
        "joint_acceleration": ACCELERATION_SCHEMA,
        "compensated_joint_torque": TORQUE_SCHEMA,
    },
    "reference": {
        "reference_seq": int, "source_seq": int, "q_source": (float, 6),
        "qd_source_raw": (float, 6), "qd_source_used": (float, 6),
        "source_monotonic_s": float, "source_age_s": float, "row_position": float,
        "robot_timestamp_s": float, "elapsed_s": float,
        "qd_source": (float, 6), "interval_s": float,
    },
    "sample": {
        "run_id": int, "cycle_seq": int, "adopted_reference_seq": int, "source_seq": int,
        "phase": str, "fault": str, "fault_code": int,
        "q_ref": (float, 6), "q_actual": (float, 6), "qd_actual": (float, 6),
        "tau_cmd": (float, 6), "final": bool, "missed_cycles": int, "limit_mask": int,
        "max_interval_s": float, "max_compute_s": float,
        "saturated_cycles": int, "shaped_cycles": int,
        "peak_error_rad": (float, 6), "qd_ref": (float, 6),
        "sample_time_s": float, "robot_timestamp_s": float,
    },
    "rtde_send": {
        "reference_seq": int, "source_seq": int,
        "send_start_monotonic_s": float, "send_done_monotonic_s": float,
    },
    "adoption": {"reference_seq": int, "robot_timestamp_s": float},
    "adapter_submit": {
        "source_seq": int, "submit_start_monotonic_s": float,
        "submit_done_monotonic_s": float, "q_source": (float, 6), "source_monotonic_s": float,
    },
}
CSV_FORMAT = {
    "version": 1, "encoding": "UTF-8", "delimiter": ",",
    "data_files": {kind: f"{kind}.csv" for kind in DATA_SCHEMAS},
    "events_file": "events.csv",
    "creation": "收到该类型首条记录时创建对应文件",
    "columns": "嵌套字段以下划线连接；向量追加 _1、_2 等一基分量序号；record_ 前缀为日志外层身份与时间",
    "axes": "六轴关节量的 _1～_6 对应 J1～J6；TCP 力对应 Fx/Fy/Fz/Mx/My/Mz；其余向量沿用原接口顺序",
    "missing": "空单元格表示该模式或阶段无此字段值；不以 0 填充，空字符串与缺测统一为空单元格",
    "numeric": "浮点数保留 Python 往返精度；NaN、正负无穷使用 nan、inf、-inf；布尔值使用 1/0",
    "events": "kind 标识事件，payload_json 单元格保留结构不固定的完整详情；CSV 转义保留逗号、引号和换行",
}


def json_value(value):
    """元数据和事件详情用明确对象保存非有限浮点数，数值 CSV 直接写 nan/inf。"""
    if isinstance(value, float) and not math.isfinite(value):
        return {"non_finite_float": "NaN" if math.isnan(value) else
                "Infinity" if value > 0 else "-Infinity"}
    if isinstance(value, dict):
        return {key: json_value(item) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [json_value(item) for item in value]
    return value


def columns(schema, prefix=""):
    """列结构由采集契约确定，不依赖首帧是否存在有效测量。"""
    result = []
    for name, spec in schema.items():
        column = prefix + name
        if isinstance(spec, dict):
            result.extend(columns(spec, column + "_"))
        elif isinstance(spec, tuple):
            result.extend(f"{column}_{index}" for index in range(1, spec[1] + 1))
        else:
            result.append(column)
    return result


def encode_values(schema, payload):
    """可选字段按模式留空；契约外字段和向量长度错误必须报告，不能静默丢失。"""
    if payload is None:
        return [None] * len(columns(schema))
    extra = payload.keys() - schema.keys()
    if extra:
        raise ValueError(f"CSV 字段未在采集契约中声明：{sorted(extra)}")
    result = []
    for name, spec in schema.items():
        value = payload.get(name)
        if isinstance(spec, dict):
            result.extend(encode_values(spec, value))
        elif isinstance(spec, tuple):
            if value is not None and len(value) != spec[1]:
                raise ValueError(f"CSV 向量 {name} 要求 {spec[1]} 个分量")
            result.extend([None] * spec[1] if value is None else value)
        else:
            result.append(int(value) if spec is bool and value is not None else value)
    return result


def decode_values(schema, row, prefix=""):
    """CSV 数值按声明类型读取，整数时钟和采样号不经过浮点数。"""
    result = {}
    for name, spec in schema.items():
        column = prefix + name
        if isinstance(spec, dict):
            nested = decode_values(spec, row, column + "_")
            result[name] = None if all(value is None for value in nested.values()) else nested
        elif isinstance(spec, tuple):
            values = [row[f"{column}_{index}"] for index in range(1, spec[1] + 1)]
            result[name] = None if all(value == "" for value in values) else [spec[0](value) for value in values]
        else:
            value = row[column]
            result[name] = None if value == "" else bool(int(value)) if spec is bool else spec(value)
    return result


class CsvRecordFiles:
    """由一个写线程拥有；各类型各写一张表，事件按原身份和时刻排序。"""

    def __init__(self, directory, envelope, *, embedded_compensation=False, events_table="events"):
        self.directory = Path(directory)
        self.envelope = envelope
        self.events_table = events_table
        self.schemas = dict(DATA_SCHEMAS)
        if embedded_compensation:
            self.schemas["robot_telemetry"] = {
                **DATA_SCHEMAS["robot_telemetry"],
                "compensated_joint_torque": COMPENSATED_CACHE_SCHEMA,
            }
        self._headers = {
            kind: columns(envelope, "record_") + columns(schema)
            for kind, schema in self.schemas.items()
        }
        self._headers[events_table] = columns(envelope, "record_") + ["kind", "payload_json"]
        self._files = ExitStack()
        self._streams = {}
        self._writers = {}

    def __enter__(self):
        self.directory.mkdir(parents=True, exist_ok=True)
        return self

    def __exit__(self, *args):
        return self._files.__exit__(*args)

    def encode(self, record):
        """字段展开在写线程执行，控制及采集线程只入队。"""
        values = encode_values(self.envelope, {name: record[name] for name in self.envelope})
        kind = record["kind"]
        if kind in self.schemas:
            return kind, values + encode_values(self.schemas[kind], record["payload"])
        return self.events_table, values + [kind, json.dumps(json_value(record["payload"]),
                                                  ensure_ascii=False, allow_nan=False, separators=(",", ":"))]

    def write_encoded(self, table, values):
        if table not in self._writers:
            stream = self._files.enter_context((self.directory / f"{table}.csv").open(
                "x", encoding="utf-8", newline=""))
            writer = csv.writer(stream)
            writer.writerow(self._headers[table])
            self._streams[table], self._writers[table] = stream, writer
        self._writers[table].writerow(values)

    def write(self, record):
        self.write_encoded(*self.encode(record))

    def flush(self):
        for stream in self._streams.values():
            stream.flush()


def read_records(directory, kinds, *, telemetry=False, embedded_compensation=False):
    """只读取当前 CSV 格式，按外层日志序号合并指定数据表。"""
    directory = Path(directory)
    envelope = TELEMETRY_ENVELOPE if telemetry else CONTROL_ENVELOPE

    def read_table(kind):
        schema = DATA_SCHEMAS[kind]
        if kind == "robot_telemetry" and embedded_compensation:
            schema = {**schema, "compensated_joint_torque": COMPENSATED_CACHE_SCHEMA}
        with (directory / f"{kind}.csv").open(encoding="utf-8", newline="") as stream:
            for row in csv.DictReader(stream):
                yield {
                    **decode_values(envelope, row, "record_"),
                    "kind": kind, "payload": decode_values(schema, row),
                }

    return heapq.merge(*(read_table(kind) for kind in kinds), key=lambda record: record["seq"])
