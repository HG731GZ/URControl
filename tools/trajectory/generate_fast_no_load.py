"""按当前阻抗限值生成十二条快速无负载轨迹，保持解析路径与 500 Hz 文件契约。"""

import argparse
import json
from pathlib import Path
from zipfile import ZipFile, ZIP_DEFLATED

import numpy as np

from UR_Utils.impedance_config import read_preset, reference_motion_limits
from UR_Utils.no_load_trajectory import NoLoadTrajectory
from tools.trajectory.generate_no_load_trajectories import COLUMNS, HOME, HZ, ROOT, Workspace
from tools.trajectory.generate_multi_joint_no_load import inspect_and_certify, workspace_record


OUTPUT = ROOT / "trajectories" / "no_load_fast_500hz"
TARGET_RATIO = .8999
PEAK_GRID = 65536


def waveform(record, u):
    """计算归一化周期的位置偏移及对周期相位的一、二阶解析导数。"""
    u = np.asarray(u)[:, None]
    if "plan" in record:
        plan = record["plan"]
        bias, amplitude, phase = [np.deg2rad(plan[key]) for key in
                                  ("bias_deg", "amplitude_deg", "phase_deg")]
        frequency = 2 * np.pi * np.asarray(plan["harmonics"])
        s, c = np.sin(np.pi * u), np.cos(np.pi * u)
        e = s**4
        ed = 4 * np.pi * s**3 * c
        edd = 4 * np.pi**2 * (3 * s**2 * c**2 - s**4)
        w = bias + amplitude * np.sin(frequency * u + phase)
        wd = amplitude * frequency * np.cos(frequency * u + phase)
        wdd = -amplitude * frequency**2 * np.sin(frequency * u + phase)
        q, qd, qdd = e*w, ed*w + e*wd, edd*w + 2*ed*wd + e*wdd
        emax = 3 * np.sqrt(3) * np.pi / 4
        a_bound = (4*np.pi**2*(np.abs(bias)+amplitude)
                   + 2*emax*amplitude*frequency + amplitude*frequency**2)
    else:
        axis = record["active_joint"] - 1
        amplitude = np.deg2rad(record["excursion_deg"][1]
                              if record["excursion_deg"][1] else record["excursion_deg"][0])
        bilateral = record["waveform"] == "bilateral"
        asymmetric = record["waveform"] == "asymmetric"
        if asymmetric:
            amplitude = np.deg2rad(np.where(u[:, 0] <= .5, record["excursion_deg"][1],
                                           record["excursion_deg"][0]))
        frequency = (2 if bilateral or asymmetric else 1) * np.pi
        s, c = np.sin(frequency*u[:, 0]), np.cos(frequency*u[:, 0])
        q, qd, qdd = [np.zeros((len(u), 6)) for _ in range(3)]
        if bilateral:
            q[:, axis] = amplitude*s**5
            qd[:, axis] = amplitude*5*frequency*s**4*c
            qdd[:, axis] = amplitude*5*frequency**2*(4*s**3*c**2-s**5)
        else:
            q[:, axis] = amplitude*s**4
            qd[:, axis] = amplitude*4*frequency*s**3*c
            qdd[:, axis] = amplitude*4*frequency**2*(3*s**2*c**2-s**4)
        a_bound = np.zeros(6)
        a_bound[axis] = np.max(np.abs(amplitude))*(5 if bilateral else 4)*frequency**2
    endpoints = (u[:, 0] == 0) | (u[:, 0] == 1)
    q[endpoints], qd[endpoints], qdd[endpoints] = 0, 0, 0
    return q, qd, qdd, a_bound


def assemble(record, periods):
    """运动周期取整数个 2 ms；保留原文件的首尾及档间停留时间。"""
    chunks = [np.zeros((1, 18))]
    phases = []
    elapsed = 0.0
    block = 0
    for source_phase in record["phases"]:
        phase = dict(source_phase)
        phase["start_s"] = elapsed
        if "period_s" in phase:
            period = periods[block]
            count = round(period * HZ)
            q, qd, qdd, _ = waveform(record, np.arange(1, count+1)/count)
            cycle = np.hstack((q, qd/period, qdd/period**2))
            chunks.extend([cycle] * phase["cycles"])
            elapsed += period * phase["cycles"]
            phase["period_s"] = period
            phase["fundamental_hz"] = 1/period
            block += 1
        else:
            count = round((source_phase["end_s"] - source_phase["start_s"]) * HZ)
            chunks.append(np.zeros((count, 18)))
            elapsed += count/HZ
        phase["end_s"] = elapsed
        phases.append(phase)
    values = np.concatenate(chunks)
    values[:, :6] += HOME
    return np.column_stack((np.arange(len(values))/HZ, values)), phases


def write_document(output, manifest):
    """写入源文件对应关系、播放条件和可复现的数值、几何检查结果。"""
    lines = [
        "# 十二条无负载轨迹快速版", "",
        "每条对应已有一条无负载轨迹，保持角度范围、波形、各轴相位、每档两个周期及停留时间；仅缩短运动周期。原始文件不覆盖。",
        "",
        "文件仍为 500 Hz、19 列：time_s、q1_rad～q6_rad、qd1_rad_s～qd6_rad_s、qdd1_rad_s2～qdd6_rad_s2。位置为绝对关节角，速度和加速度为解析导数；首尾均为工作零位，速度、加速度为零。",
        "",
        "## 限速依据", "",
        "读取 presets/impedance_real_robot.json，经 reference_motion_limits(config, 'trajectory') 取得当前阻抗文件参考限值：前三轴 0.8235294118 rad/s，后三轴 1 rad/s；加速度限值分别为 30 和 60 rad/s²。",
        "",
        "每条以最先达到速度预算的关节为准同步加快，目标取限速的 89.99%，留出小量采样与舍入余量；运动周期向上取整为 2 ms。其他活动轴按原比例运动，不要求每轴同时达到 90%。加速度也检查不超过其限值的 90%。这里使用参考工作限速，不使用 1.2 rad/s 的实际速度停止阈值。",
        "",
        "归一化波形分成 65536 个区间，采样速度峰值加上解析加速度上界乘半个区间，得到连续速度上界。manifest.json 保存实际峰值、连续界、逐轴利用率及参数快照。",
        "",
        "| 文件 | 原时长 / s | 快速版 / s | 峰值速度 / rad/s | 最大限速利用率 | 峰值加速度 / rad/s² |",
        "|---|---:|---:|---:|---:|---:|",
    ]
    for item in manifest["trajectories"]:
        lines.append(f"| {item['file']} | {item['source_duration_s']:.3f} | {item['duration_s']:.3f} | "
                     f"{max(item['peak_abs_qd_rad_s']):.6f} | {100*max(item['speed_limit_utilization']):.3f}% | "
                     f"{max(item['peak_abs_qdd_rad_s2']):.4f} |")
    lines += [
        "", "## 几何与文件检查", "",
        "采用前两批同一胶囊包络，夹钳覆盖默认指部张开和闭合尺寸；表面只用于初始化包络，逐点检查不使用 mesh 碰撞。安装区、相邻刚体排除规则和桌面高度沿用原批次，完整记录见 manifest.json。",
        "",
        "单轴逐点检查，并重新验证完整关节角区间；J2、J3 使用扩展后的 XY 半径 0.709922 m，其余单轴保持原半径 0.509922 m。J2 范围为 −94°～−69°，J3 为 −90°～90°。多轴逐点检查并按新连续速度界扣除 1 ms 内位移余量，XY 半径为 0.709922 m。桌面检查平面已在估计桌面上额外抬高 20 mm，要求所有需检查部件再保留至少 20 mm 净空。",
        "",
        "胶囊净空结论覆盖解析目标及相邻点的关节线性插值，不覆盖实际跟踪误差、停车超调、额外指套、工件和线缆；提速不能据此证明实际跟踪与停车净空。没有执行设备运动。",
        "",
        "每个导出 CSV 已由当前 NoLoadTrajectory.load 回读，并通过 validate_playback(config, 500) 离线校验。J3 小幅高速运动使旧梯形导数检查误差显著；播放器仅改为端点加速度修正积分和 Simpson 积分，原误差阈值与运动约束不变。未编写或运行回归测试。",
        "",
        "## 使用与复现", "",
        "在主 UI 的无负载轨迹播放中通过“加载 CSV…”选择本目录文件。以 500 Hz 播放达到本文件峰值；保点数模式下选择较低频率会相应减速。实际应用的阻抗参数若不同，播放器会按已应用参数重新检查。先移到文件起点并确认稳定，再开始。",
        "",
        "生成命令：`python -m tools.trajectory.generate_fast_no_load`。可用 `--output` 指定输出目录，`--preset` 指定阻抗预设。预览为 speed_preview.png；压缩包包含全部 CSV、清单、说明及预览。",
        "",
    ]
    (output / "README.md").write_text("\n".join(lines), encoding="utf-8")


def preview(output, manifest):
    """绘制十二条快速轨迹各轴的参考限速利用率，便于离线人工检查。"""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig, axes = plt.subplots(6, 2, figsize=(15, 18), constrained_layout=True)
    limits = np.asarray(manifest["reference_speed_limits_rad_s"])
    for axis, item in zip(axes.T.flat, manifest["trajectories"]):
        data = np.loadtxt(output/item["file"], delimiter=",", skiprows=1)[::5]
        for joint in item["active_joints"]:
            axis.plot(data[:, 0], 100*data[:, 6+joint]/limits[joint-1], label=f"J{joint}", lw=.8)
        axis.axhline(90, color="red", ls="--", lw=.7)
        axis.axhline(-90, color="red", ls="--", lw=.7)
        axis.set(title=item["file"].removesuffix(".csv"), xlabel="Time (s)",
                 ylabel="Speed / joint limit (%)", ylim=(-100, 100))
        axis.grid(alpha=.2)
        axis.legend(loc="upper right", ncol=3, fontsize=7)
    fig.savefig(output/"speed_preview.png", dpi=140)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=OUTPUT)
    parser.add_argument("--preset", type=Path, default=ROOT/"presets"/"impedance_real_robot.json")
    parser.add_argument("--joints", nargs="+", type=int, choices=range(1, 7),
                        help="仅更新已有目录中的指定单轴快速版，其余记录与文件保留")
    args = parser.parse_args()
    config = read_preset(json.loads(args.preset.read_text()))
    limits, acceleration_limits = map(np.asarray, reference_motion_limits(config, "trajectory"))
    args.output.mkdir(parents=True, exist_ok=True)
    previous = ({item["file"]: item for item in
                 json.loads((args.output/"manifest.json").read_text())["trajectories"]}
                if args.joints else {})
    workspace = Workspace()
    original_radius = workspace.radius
    workspace.radius = original_radius + .2
    manifest = dict(schema="ur5e_fast_no_load_v1", sample_hz=HZ, columns=COLUMNS,
                    target_speed_ratio=TARGET_RATIO, preset_path=str(args.preset.resolve()),
                    parameters=config, reference_speed_limits_rad_s=limits.tolist(),
                    reference_acceleration_limits_rad_s2=acceleration_limits.tolist(),
                    geometry=workspace_record(workspace), trajectories=[])
    for folder in ("no_load_500hz", "no_load_multi_500hz"):
        source_dir = ROOT/"trajectories"/folder
        source_manifest = json.loads((source_dir/"manifest.json").read_text())
        for record in source_manifest["trajectories"]:
            name = Path(record["file"]).stem + "_fast90.csv"
            if args.joints and record.get("active_joint") not in args.joints:
                manifest["trajectories"].append(previous[name])
                continue
            source = NoLoadTrajectory.load(source_dir/record["file"])
            old_periods = np.array([p["period_s"] for p in record["phases"] if "period_s" in p])
            rebuilt, _ = assemble(record, old_periods)
            source_error = float(np.max(np.abs(rebuilt-source.samples)))
            if source_error > 1e-9:
                raise ValueError(f"源文件与记录的解析波形不一致：{record['file']}")
            _, v, _, a_bound = waveform(record, np.linspace(0, 1, PEAK_GRID+1))
            v_bound = np.abs(v).max(axis=0) + a_bound/(2*PEAK_GRID)
            shortest = float(np.max(v_bound/(limits*TARGET_RATIO)))
            shortest = max(shortest, float(np.sqrt(a_bound/(acceleration_limits*.9)).max()))
            periods = np.ceil(old_periods/old_periods.min()*shortest*HZ)/HZ
            if periods.min() >= old_periods.min():
                raise ValueError("当前参数不能在原波形上生成更快版本")
            data, phases = assemble(record, periods)
            continuous_v = v_bound/periods.min()
            continuous_a = a_bound/periods.min()**2
            np.savetxt(args.output/name, data, delimiter=",", fmt="%.12f",
                       header=",".join(COLUMNS), comments="")
            exported = NoLoadTrajectory.load(args.output/name)
            exported.validate_playback(config, HZ)
            if "active_joint" in record:
                workspace.radius = (source_manifest["tcp_xy_radius_limits_by_joint_m"]
                                    [record["active_joint"]-1])
                axis = record["active_joint"]-1
                low, high = np.deg2rad(record["excursion_deg"])
                continuous = workspace.certify_interval(axis, low, high)
                samples, _ = workspace.inspect_samples(exported.rows)
                geometry = dict(continuous_geometry_certificate=continuous, sample_inspection=samples)
            else:
                workspace.radius = original_radius + .2
                geometry, _ = inspect_and_certify(workspace, exported.samples, continuous_v)
            item = dict(file=name, source_file=str((source_dir/record["file"]).relative_to(ROOT)),
                        source_duration_s=source.duration(), duration_s=exported.duration(),
                        samples=len(data), source_reconstruction_max_error=source_error,
                        tcp_xy_radius_limit_m=workspace.radius,
                        active_joints=[j+1 for j in exported.moving_axes],
                        original_periods_s=old_periods.tolist(), periods_s=periods.tolist(),
                        motion_speedup_by_block=(old_periods/periods).tolist(), phases=phases,
                        peak_abs_qd_rad_s=list(exported.peak_speed),
                        peak_abs_qdd_rad_s2=list(exported.peak_acceleration),
                        speed_limit_utilization=(np.asarray(exported.peak_speed)/limits).tolist(),
                        continuous_speed_bound_rad_s=continuous_v.tolist(),
                        continuous_acceleration_bound_rad_s2=continuous_a.tolist(),
                        joint_min_deg=np.rad2deg(exported.q_min).tolist(),
                        joint_max_deg=np.rad2deg(exported.q_max).tolist(),
                        geometry=geometry, playback_validation="通过当前播放器加载与 500 Hz 阻抗参数校验")
            manifest["trajectories"].append(item)
            print(f"{name}: {source.duration():.3f} -> {exported.duration():.3f} s, "
                  f"限速利用率 {100*max(item['speed_limit_utilization']):.4f}%", flush=True)
    (args.output/"manifest.json").write_text(json.dumps(manifest, ensure_ascii=False, indent=2)+"\n")
    write_document(args.output, manifest)
    preview(args.output, manifest)
    with ZipFile(args.output.with_suffix(".zip"), "w", ZIP_DEFLATED, compresslevel=6) as archive:
        for path in sorted(args.output.iterdir()):
            archive.write(path, f"{args.output.name}/{path.name}")


if __name__ == "__main__":
    main()
