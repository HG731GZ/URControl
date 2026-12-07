"""逐次保存实际 UDP 发送字段；解包、字段展开和磁盘写入均由日志线程完成。"""

import json
import os
from pathlib import Path
import struct
import sys

from network.udp_settings import FEEDBACK_HZ
from recording.csv_records import (
    CONTROL_ENVELOPE, CsvRecordFiles, UDP_FEEDBACK_METADATA_SCHEMA, UDP_FEEDBACK_VALUE_SCHEMA,
)
from recording.impedance_logger import RecordWriter


class UDPFeedbackLogger(RecordWriter):
    """与控制日志共用轮次目录，独占 udp_feedback 前缀的文件。"""

    def __init__(self, directory, run_id):
        self.written_count = 0
        self.send_error_count = 0
        self.result = None
        metadata = {
            "run_id": run_id, "file": "udp_feedback.csv", "nominal_hz": FEEDBACK_HZ,
            "feedback_version": 5, "packet_bytes": 648,
            "python_thread_switch_interval_s": sys.getswitchinterval(),
            "writer_process_id": os.getpid(),
            "boundary": "实际 sendto 调用，每次尝试一行；不依赖主端在线或确认接收",
            "scope": "阻抗进程启动前开始，运行及停止确认期间持续记录，父进程收尾时结束",
            "success": "1 表示本机 sendto 成功，不能证明主端收到；0 表示发送失败，error 保存原因",
            "timestamps": "协议时间及 send_done_us 为本机单调微秒整数；record_host_monotonic_s 为日志入队秒数",
            "values": "从实际报文字节解码；六轴展开为 _1～_6，夹爪为 _1～_3；保留 NaN 和原采样时间",
            "source_targets": "q_source/qd_source 按控制页采纳序号关联源目标；遥操作取主端原始值，文件轨迹取实际播放目标位置和按播放倍率换算的源速度，主端身份为零",
            "units": "位置 rad、速度 rad/s、加速度 rad/s²、力矩 N·m；夹爪依次为开度、原始电流、原始位置",
            "integrity": "udp_feedback_summary.json 保存条数、发送失败数、队列丢弃和写盘错误；缺口事件单独写 udp_feedback_events.csv",
        }
        (Path(directory) / "udp_feedback_metadata.json").write_text(
            json.dumps(metadata, ensure_ascii=False, indent=2), encoding="utf-8")
        super().__init__(directory)

    def _write(self):
        # 运行时导入，避免 UDP 客户端与日志类的模块初始化互相依赖。
        from UR_Utils.URUdpClient import URUDPClient

        try:
            with CsvRecordFiles(self.path, CONTROL_ENVELOPE,
                                events_table="udp_feedback_events") as files:
                while True:
                    row = self.queue.get()
                    if row is None:
                        break
                    if row["kind"] == "udp_feedback":
                        packet, target, success, error, send_done_us = row["payload"]
                        metadata = URUDPClient.FEEDBACK_METADATA.unpack_from(packet, 4)
                        values = struct.unpack_from(
                            URUDPClient.FEEDBACK_FORMAT, packet, 4 + URUDPClient.FEEDBACK_METADATA.size)
                        payload = dict(zip(UDP_FEEDBACK_METADATA_SCHEMA, metadata))
                        offset = 0
                        for name, (_, length) in UDP_FEEDBACK_VALUE_SCHEMA.items():
                            payload[name] = values[offset:offset + length]
                            offset += length
                        payload.update(send_done_us=send_done_us, target_host=target[0],
                                       target_port=target[1], success=success, error=error)
                        row = {**row, "payload": payload}
                        files.write(row)
                        self.written_count += 1
                        self.send_error_count += not success
                    else:
                        files.write(row)
        except Exception as exc:
            self.error = str(exc)

    def status(self):
        """读取记录进度；尚未结束时不宣称完整，未发包的轮次也不宣称完整。"""
        if self.result is not None:
            return dict(self.result)
        return dict(path=str(self.path / "udp_feedback.csv"), record_count=self.written_count,
                    send_error_count=self.send_error_count, log_dropped=self.dropped,
                    log_error=self.error, log_complete=False)

    def finish(self):
        result = {**self.status(), **super().finish()}
        result.update(record_count=self.written_count, send_error_count=self.send_error_count)
        result["log_complete"] = result["log_complete"] and self.written_count > 0
        try:
            (self.path / "udp_feedback_summary.json").write_text(
                json.dumps(result, ensure_ascii=False, indent=2), encoding="utf-8")
        except OSError as exc:
            result.update(log_error=f"UDP 反馈日志摘要保存失败：{exc}", log_complete=False)
        self.result = result
        return dict(result)
