"""从已记录的无外力轨迹保持段估计稳定时间，不连接设备。"""

import csv
import json
from pathlib import Path

import numpy as np

from tools.trajectory.generate_no_load_trajectories import ROOT


def numeric_columns(path, names):
    """按现有日志列契约读取需要的数值，空值保留为 NaN。"""
    with path.open() as stream:
        reader = csv.reader(stream)
        header = next(reader)
        indices = [header.index(name) for name in names]
        return np.asarray([[float(row[i]) if row[i] else np.nan for i in indices] for row in reader])


def estimate():
    """用参考采纳序号对齐保持起点，只使用仍处于阻抗运行状态的实测样本。"""
    records = []
    for metadata_path in sorted((ROOT/"logs/impedance/无外力").glob("*/metadata.json")):
        directory = metadata_path.parent
        metadata = json.loads(metadata_path.read_text())
        summary = json.loads((directory/"summary.json").read_text())
        source = np.loadtxt(directory/"trajectory.csv", delimiter=",", skiprows=1)
        stationary = (np.abs(source[:, 7:]).max(axis=1) < 1e-9)
        transitions = np.diff(np.r_[False, stationary, False].astype(int))
        ranges = list(zip(np.flatnonzero(transitions == 1), np.flatnonzero(transitions == -1)))
        references = numeric_columns(directory/"reference.csv", ["reference_seq", "row_position"])
        references = references[np.isfinite(references).all(axis=1)]
        columns = ["robot_timestamp_s", "adopted_reference_seq"] + [
            f"{prefix}_{j}" for prefix in ("q_actual", "qd_actual") for j in range(1, 7)]
        with (directory/"sample.csv").open() as stream:
            rows = csv.DictReader(stream)
            samples = np.asarray([[float(row[c]) for c in columns] for row in rows
                                  if row["phase"] in ("RUNNING", "ENDING")])
        ref_index = np.searchsorted(references[:, 0], samples[:, 1], side="right")-1
        valid = ref_index >= 0
        samples, ref_index = samples[valid], ref_index[valid]
        row_position = references[ref_index, 1]
        for start, end in ranges:
            if start == 0 or (end-start)/500 < .5:
                continue
            selected = (row_position >= start) & (row_position <= end-1)
            block = samples[selected]
            if len(block) < 2 or block[-1, 0]-block[0, 0] < .5:
                continue
            t = block[:, 0]-block[0, 0]
            q, velocity = block[:, 2:8], block[:, 8:14]
            tail = np.median(q[t >= t[-1]-.3], axis=0)
            stable = (np.abs(velocity) <= .01) & (np.abs(q-tail) <= .003)
            reached = (np.abs(velocity) <= .01) & (np.abs(q-source[start, 1:7]) <= .003)
            settling, arrival = [], []
            for criteria, output in ((stable, settling), (reached, arrival)):
                for axis in range(6):
                    outside = np.flatnonzero(~criteria[:, axis])
                    index = int(outside[-1]+1) if len(outside) else 0
                    value = (float(t[index]) if index < len(t) and t[-1]-t[index] >= .3 else None)
                    output.append(value)
            records.append(dict(run=directory.name, source_file=Path(metadata["source_file"]).name,
                                hold_start_file_s=float(source[start, 0]),
                                observed_hold_s=float(t[-1]), samples=len(t),
                                maximum_sample_gap_s=float(np.diff(t).max()),
                                settling_to_stationary_band_s=settling,
                                arrival_within_003rad_s=arrival,
                                tail_position_error_rad=(tail-source[start, 1:7]).tolist(),
                                run_last_error=summary["last_error"], log_complete=summary["log_complete"]))
    maxima = [max(r["settling_to_stationary_band_s"][j] for r in records
                  if r["settling_to_stationary_band_s"][j] is not None) for j in range(6)]
    return dict(method="采纳参考序号对齐；速度≤0.01 rad/s，距末尾0.3 s中位位置≤0.003 rad，持续至保持段末尾且至少0.3 s；精确到位另列。",
                limitations="数据来自已有低速/90%限速工况；超限参考下的稳定时间属于外推，固定等待不能保证精确到位。窗口不足或始终不满足时记 null，不能当作零秒。",
                maximum_observed_settling_s_by_joint=maxima,
                unresolved_stability_windows_by_joint=[sum(r["settling_to_stationary_band_s"][j] is None for r in records) for j in range(6)],
                unresolved_arrival_windows_by_joint=[sum(r["arrival_within_003rad_s"][j] is None for r in records) for j in range(6)],
                records=records)


if __name__ == "__main__":
    report = estimate()
    path = ROOT/"trajectories/no_load_overlimit_500hz"
    path.mkdir(exist_ok=True)
    (path/"settling_analysis.json").write_text(json.dumps(report, ensure_ascii=False, indent=2)+"\n")
    print(json.dumps({k: v for k, v in report.items() if k != "records"}, ensure_ascii=False, indent=2))
    print(f"分析了 {len(report['records'])} 个保持段")
