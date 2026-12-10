"""生成六条单轴和六条联动的超限参考实验轨迹，每次往返后固定保持。"""

import json
from pathlib import Path
from zipfile import ZipFile, ZIP_DEFLATED

import numpy as np

from UR_Utils.impedance_config import read_preset, reference_motion_limits
from UR_Utils.no_load_trajectory import NoLoadTrajectory
from tools.trajectory.generate_no_load_trajectories import ROOT, HOME, HZ, COLUMNS, Workspace
from tools.trajectory.generate_multi_joint_no_load import reach_bounds, workspace_record


OUTPUT = ROOT/"trajectories/no_load_overlimit_500hz"
MULTIPLIERS = np.array([4., 3., 5., 6., 8., 10.])
SPEED_FRACTIONS = (.5, .5, .75, .75, 1., 1.)
EXTRA_WAIT_S = 3.0
PATH_GRID = 16384
SINGLE_EXCURSIONS_DEG = ((45., -45.), (21., -4.), (180.,), (-30.,), (40.,), (45., -45.))
MULTI_EXCURSIONS_DEG = (
    (-30., 10., 25., 0., 0., 0.),
    (0., 0., 0., -22., 25., 35.),
    (0., 15., 40., -20., 0., 0.),
    (35., 0., 0., -20., 20., 35.),
    (25., 10., 25., -20., 20., 30.),
    (-35., 8., 40., -15., 20., -35.),
)


def line_certificate(workspace, excursion):
    """验证整条关节空间直线，涵盖任意重定时及 CSV 相邻行线性插值。"""
    reach, tcp_reach, relative = reach_bounds(workspace)
    half_angle = np.abs(excursion)/(2*PATH_GRID) + 5e-13
    minimum_pair = np.full(len(workspace.pairs), np.inf)
    minimum_height = np.full(len(workspace.capsules), np.inf)
    maximum_radius = 0.
    minimum_q, maximum_q = np.minimum(HOME, HOME+excursion), np.maximum(HOME, HOME+excursion)
    if np.any(minimum_q < workspace.model.lowerPositionLimit) or np.any(maximum_q > workspace.model.upperPositionLimit):
        raise ValueError("目标直线超出模型关节范围")
    for start in range(0, PATH_GRID+1, 2000):
        u = np.arange(start, min(start+2000, PATH_GRID+1))/PATH_GRID
        q = HOME + u[:, None]*excursion
        a, b, tcp = workspace.placements(q)
        distance, height = workspace.clearance(a, b)
        minimum_pair = np.minimum(minimum_pair, distance.min(axis=0))
        minimum_height = np.minimum(minimum_height, height.min(axis=0))
        maximum_radius = max(maximum_radius, float(np.linalg.norm(tcp[:, :2], axis=1).max()))
    pair = minimum_pair-relative@half_angle
    height = minimum_height-reach@half_angle
    radial = maximum_radius+float(tcp_reach@half_angle)
    if pair.min() <= 0 or height[workspace.table_indices].min() < .02 or radial > workspace.radius:
        raise ValueError(f"目标直线未通过胶囊约束：self={pair.min()}, table={height[workspace.table_indices].min()}, xy={radial}")
    return dict(grid_points=PATH_GRID+1, continuous_minimum_self_clearance_m=float(pair.min()),
                continuous_minimum_table_clearance_m=float(height[workspace.table_indices].min()),
                continuous_minimum_gripper_table_clearance_m=float(height[workspace.tool_indices].min()),
                continuous_maximum_tcp_xy_radius_m=radial,
                method="关节直线标量网格；半格角位移乘各轴转动半径，扣除胶囊净空、增大XY半径。整条直线包含所有解析目标及逐关节线性插值。")


def make_record(name, excursions, limits, cfg, settling, workspace):
    """同一往返中各轴共用 sin⁴ 进度；文件固定等待，与实时反馈无关。"""
    amplitudes = np.deg2rad(excursions)
    unit_peak = np.max(np.abs(amplitudes), axis=0)*3*np.sqrt(3)*np.pi/4
    minimum_period = float(np.max(unit_peak/(limits*MULTIPLIERS)))
    span = np.maximum(amplitudes.max(axis=0), 0)-np.minimum(amplitudes.min(axis=0), 0)
    active = np.flatnonzero(span > 0)
    observed = max(settling["maximum_observed_settling_s_by_joint"])
    travel = float((span[active]/limits[active]).max())
    shaping = float(2*np.asarray(cfg["TELEOP_FOLLOW_T_S"])[active].max())
    hold = float(np.ceil(observed + travel + shaping + EXTRA_WAIT_S))
    certificates = [line_certificate(workspace, excursion) for excursion in amplitudes]
    chunks = [np.zeros((3*HZ+1, 18))]
    phases = [dict(kind="initial_hold", start_s=0., end_s=3.)]
    elapsed = 3.
    speed_bound = np.zeros(6)
    acceleration_bound = np.zeros(6)
    for cycle, fraction in enumerate(SPEED_FRACTIONS):
        excursion = amplitudes[cycle % len(amplitudes)]
        count = int(np.ceil(minimum_period/fraction*HZ))
        period = count/HZ
        u = np.arange(1, count+1)/count
        w = np.pi/period
        s, c = np.sin(np.pi*u), np.cos(np.pi*u)
        q = s[:, None]**4*excursion
        qd = (4*w*s**3*c)[:, None]*excursion
        qdd = (4*w*w*(3*s*s*c*c-s**4))[:, None]*excursion
        values = np.hstack((q, qd, qdd))
        values[-1] = 0
        chunks.append(values)
        phases.append(dict(kind="round_trip", cycle=cycle+1, speed_fraction=fraction,
                           start_s=elapsed, end_s=elapsed+period, duration_s=period,
                           excursion_deg=np.rad2deg(excursion).tolist()))
        elapsed += period
        chunks.append(np.zeros((round(hold*HZ), 18)))
        phases.append(dict(kind="fixed_hold", cycle=cycle+1, start_s=elapsed, end_s=elapsed+hold,
                           duration_s=hold, realtime_arrival_condition=False))
        elapsed += hold
        speed_bound = np.maximum(speed_bound, np.abs(excursion)*3*np.sqrt(3)/4*w)
        acceleration_bound = np.maximum(acceleration_bound, np.abs(excursion)*4*w*w)
    values = np.concatenate(chunks)
    values[:, :6] += HOME
    data = np.column_stack((np.arange(len(values))/HZ, values))
    np.savetxt(OUTPUT/f"{name}.csv", data, delimiter=",", header=",".join(COLUMNS), comments="", fmt="%.12f")
    loaded = NoLoadTrajectory.load(OUTPUT/f"{name}.csv")
    loaded.validate_playback(cfg, HZ, reference_source="trajectory")
    # 直接位置跟随入口必须继续拒绝这些超过参考预算的文件。
    try:
        loaded.validate_playback(cfg, HZ, reference_source="servoj")
    except ValueError as error:
        servo_message = str(error)
    else:
        raise ValueError("超限文件未被 servoJ 入口阻止")
    sample_inspection, tcp = workspace.inspect_samples(loaded.rows)
    if np.any(speed_bound > limits*MULTIPLIERS + 1e-10):
        raise ValueError("文件超过本批指定的源目标速度上限")
    np.savez_compressed(OUTPUT/f"{name}_preview.npz", samples=data[::5], tcp_m=tcp[::5])
    record = dict(file=f"{name}.csv", active_joints=(active+1).tolist(), duration_s=loaded.duration(),
                  samples=len(data), phases=phases, fixed_hold_s=hold,
                  fixed_hold_calculation=dict(observed_settling_max_s=observed,
                      full_span_at_work_limit_s=travel, twice_follow_time_s=shaping,
                      additional_wait_s=EXTRA_WAIT_S, rounding="向上取整到整秒"),
                  joint_min_deg=np.rad2deg(loaded.q_min).tolist(), joint_max_deg=np.rad2deg(loaded.q_max).tolist(),
                  peak_speed_rad_s=list(loaded.peak_speed), peak_acceleration_rad_s2=list(loaded.peak_acceleration),
                  peak_speed_multipliers=(np.asarray(loaded.peak_speed)/limits).tolist(),
                  continuous_speed_bound_rad_s=speed_bound.tolist(), continuous_acceleration_bound_rad_s2=acceleration_bound.tolist(),
                  continuous_geometry_certificates=certificates, sample_inspection=sample_inspection,
                  impedance_warnings=loaded.reference_limit_warnings(cfg, HZ), servoJ_rejection=servo_message)
    print(f"{name}: {loaded.duration():.3f} s, 固定保持 {hold:g} s, 峰值倍数 {np.round(record['peak_speed_multipliers'],3)}", flush=True)
    return record


def write_preview(records):
    """生成含固定保持段的关节位置和目标速度预览。"""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, axes = plt.subplots(12, 2, figsize=(15, 28), constrained_layout=True)
    for row, record in enumerate(records):
        data = np.load(OUTPUT/record["file"].replace(".csv", "_preview.npz"))["samples"]
        for joint in record["active_joints"]:
            axes[row, 0].plot(data[:, 0], np.rad2deg(data[:, joint]-HOME[joint-1]), lw=.8, label=f"J{joint}")
            axes[row, 1].plot(data[:, 0], data[:, joint+6], lw=.8, label=f"J{joint}")
        for ax in axes[row]:
            for phase in record["phases"]:
                if phase["kind"] == "fixed_hold":
                    ax.axvspan(phase["start_s"], phase["end_s"], color="gray", alpha=.12)
            ax.grid(alpha=.2)
            ax.set_xlabel("Time (s)")
            ax.legend(ncol=6, fontsize=6, loc="upper right")
        axes[row, 0].set(title=record["file"].removesuffix(".csv"), ylabel="Offset (deg)")
        axes[row, 1].set(title=f"Fixed hold: {record['fixed_hold_s']:g} s after each round trip", ylabel="Target speed (rad/s)")
    fig.savefig(OUTPUT/"trajectory_preview.png", dpi=120)
    plt.close(fig)


def main():
    OUTPUT.mkdir(exist_ok=True)
    cfg = read_preset(json.loads((ROOT/"presets/impedance_real_robot.json").read_text()))
    limits = np.asarray(reference_motion_limits(cfg, "trajectory")[0])
    settling = json.loads((OUTPUT/"settling_analysis.json").read_text())
    workspace = Workspace()
    workspace.radius += .2
    records = []
    for axis, excursions in enumerate(SINGLE_EXCURSIONS_DEG):
        vectors = np.zeros((len(excursions), 6))
        vectors[:, axis] = excursions
        records.append(make_record(f"single_j{axis+1}_overlimit", vectors, limits, cfg, settling, workspace))
    for index, vector in enumerate(MULTI_EXCURSIONS_DEG, 1):
        records.append(make_record(f"multi_{index:02d}_overlimit", [vector], limits, cfg, settling, workspace))
    manifest = dict(schema="ur5e_overlimit_reference_v1", sample_hz=HZ, columns=COLUMNS,
                    reference_work_speed_limits_rad_s=limits.tolist(), requested_multipliers=MULTIPLIERS.tolist(),
                    source_speed_caps_rad_s=(limits*MULTIPLIERS).tolist(), parameters=cfg,
                    geometry=workspace_record(workspace), trajectories=records,
                    scope="超限源目标实验；实际工作限速与停止保护不变。目标曲线几何检查不能证明饱和跟随后实际机器人路径无碰撞。",
                    fixed_hold_note="每次 home→偏移→home 后保持固定秒数；源进度不由实时反馈推进。末尾原有停止监督保留。")
    (OUTPUT/"manifest.json").write_text(json.dumps(manifest, ensure_ascii=False, indent=2)+"\n")
    write_preview(records)
    lines = ["# 超限参考无负载轨迹（6 条单轴、6 条多轴）", "",
             "每条 500 Hz、19 列绝对角度/解析速度/解析加速度。三个速度档为本条最高目标速度的 50%、75%、100%，每档两次独立往返；每次往返后均有固定保持，首段保持 3 s。原轨迹文件不覆盖。", "",
             "J1～J6 目标峰值上限分别为阻抗工作限速的 4、3、5、6、8、10 倍，即 3.294118、2.470588、4.117647、6、8、10 rad/s。多轴使用同一标量进度保持联动直线路径，由最先达到这组逐轴上限的关节决定周期；不是每个活动轴都达到各自上限。周期向上取整到 2 ms，因此实际文件峰值略低。", "",
             "| 文件 | 活动轴 | 时长 / s | 每次往返后的固定保持 / s |", "|---|---|---:|---:|"]
    for record in records:
        lines.append(f"| {record['file']} | {record['active_joints']} | {record['duration_s']:.3f} | {record['fixed_hold_s']:g} |")
    lines += ["", "## 固定等待依据", "",
              f"分析 logs/impedance/无外力 的 24 次采集、{len(settling['records'])} 个保持段，以采纳参考序号对齐。速度≤0.01 rad/s、位置进入末尾稳态位置±0.003 rad并持续至少0.3 s，所见最大稳定时间为 {max(settling['maximum_observed_settling_s_by_joint']):.3f} s；多数已在保持开始前稳定。", "",
              "固定等待 = 向上取整（所见最大稳定时间 + 本条全角度跨度/工作限速的最大值 + 两倍最大跟随时间 + 3 s）。全跨度项为饱和后追赶的工程估计，不是收敛时间上界；已有数据没有覆盖此次高倍目标速度。各文件的计算分项见 manifest.json。等待直接写成重复零位、零速度、零加速度的 CSV 行，不进行实时到位判断。", "",
              "稳定与到位不同：已有 J3 的部分保持段存在残余位置误差，增加等待不保证进入0.003 rad到位带。settling_analysis.json保留所有窗口、未满足到位条件的窗口以及原始运行错误。末尾原有停止确认和故障处理保留。", "",
              "## 几何与播放", "",
              "所有关节保持原工作零位起止，XY 半径上限 0.709921563 m，桌面及夹钳开合胶囊沿用前批。每条往返是关节空间直线，完整直线按 16384 个区间及位移上界验证，并检查全部导出点。该结论覆盖源目标和逐关节线性插值；多轴饱和时不同关节的实际跟随进度可能不同，实际路径、停车超调、工件及线缆不在此几何证明内。", "",
              "在主界面无负载轨迹播放中选择遥操作阻抗、500 Hz。播放器对源目标超过参考速度/加速度预算显示持续提示，并在启动前弹出说明；不再因源目标超限拒绝阻抗播放。机器人参考整形、工作限速、力矩限幅、实际速度停止阈值保持不变。servoJ 入口仍拒绝超限文件。目标速度不是实际关节速度，实际也不要求达到文件速度。", "",
              "仅进行了离线生成、文件回读、几何检查和界面预览，没有连接或驱动机械臂，没有编写或运行回归测试。", "",
              "```bash", "python -m tools.trajectory.estimate_no_load_settling", "python -m tools.trajectory.generate_overlimit_no_load", "```", ""]
    (OUTPUT/"README.md").write_text("\n".join(lines))
    with ZipFile(OUTPUT.with_suffix(".zip"), "w", ZIP_DEFLATED, compresslevel=6) as archive:
        for path in sorted(OUTPUT.iterdir()):
            archive.write(path, f"{OUTPUT.name}/{path.name}")


if __name__ == "__main__":
    main()
