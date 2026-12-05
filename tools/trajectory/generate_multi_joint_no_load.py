"""生成六条 500 Hz 多关节无负载轨迹，并重新校核连续运动的胶囊净空。"""

import argparse
from dataclasses import asdict, dataclass
import json
from pathlib import Path

import numpy as np

from tools.trajectory.generate_no_load_trajectories import (
    ARM_INFLATION_M, COLUMNS, HOME, HOME_DEG, HZ, MAX_ACCEL_RAD_S2,
    MAX_SPEED_RAD_S, ROOT, TABLE_CLEARANCE_M, TABLE_UNCERTAINTY_M, Workspace,
)


DEFAULT_OUTPUT = ROOT / "trajectories" / "no_load_multi_500hz"
XY_EXTENSION_M = 0.20
PERIODS_S = (24.0, 18.0, 14.0)
CYCLES_PER_BLOCK = 2
PREVIEW_STRIDE = 25


@dataclass(frozen=True)
class Plan:
    """按 J1～J6 指定加窗多频激励，角度参数单位为度。"""

    name: str
    title: str
    bias_deg: tuple
    amplitude_deg: tuple
    harmonics: tuple
    phase_deg: tuple


PLANS = (
    Plan("multi_01_proximal", "前三轴联动",
         (0, 6, 15, 0, 0, 0), (35, 9, 12, 0, 0, 0),
         (1, 2, 3, 1, 1, 1), (0, 60, -45, 0, 0, 0)),
    Plan("multi_02_wrist", "腕部三轴联动",
         (0, 0, 0, -10, 10, 0), (0, 0, 0, 18, 22, 25),
         (1, 1, 1, 1, 2, 2), (0, 0, 0, 0, 80, -70)),
    Plan("multi_03_lift_extend", "肩肘腕配合外伸",
         (0, -10, 37, -12, 0, 0), (0, 9, 12, 16, 0, 0),
         (1, 1, 2, 3, 1, 1), (0, 120, -60, 45, 0, 0)),
    Plan("multi_04_base_wrist", "底座与腕部联动",
         (0, 0, 0, -10, 8, 0), (40, 0, 0, 18, 18, 25),
         (1, 1, 1, 2, 3, 2), (30, 0, 0, -60, 60, 150)),
    Plan("multi_05_six_axis_a", "六轴错相激励 A",
         (0, 6, 16, -10, 10, 0), (28, 9, 12, 14, 18, 24),
         (1, 2, 2, 3, 2, 2), (0, 60, -40, 100, -90, 150)),
    Plan("multi_06_six_axis_b", "六轴错相外伸 B",
         (0, -10, 36, 5, 8, 0), (40, 10, 14, 18, 18, 25),
         (1, 1, 2, 2, 3, 2), (60, 120, -60, 90, 45, -90)),
)


def windowed_cycle(plan, period_s):
    """使用 sin⁴ 窗和解析导数；周期首尾的速度、加速度、jerk 均为零。"""
    count = round(period_s * HZ)
    u = np.arange(1, count + 1, dtype=float)[:, None] / count
    bias = np.deg2rad(plan.bias_deg)
    amplitude = np.deg2rad(plan.amplitude_deg)
    phase = np.deg2rad(plan.phase_deg)
    frequency = 2 * np.pi * np.asarray(plan.harmonics)
    s, c = np.sin(np.pi * u), np.cos(np.pi * u)
    envelope = s ** 4
    envelope_d = 4 * np.pi * s ** 3 * c
    envelope_dd = 4 * np.pi ** 2 * (3 * s ** 2 * c ** 2 - s ** 4)
    wave = bias + amplitude * np.sin(frequency * u + phase)
    wave_d = amplitude * frequency * np.cos(frequency * u + phase)
    wave_dd = -amplitude * frequency ** 2 * np.sin(frequency * u + phase)
    offset = envelope * wave
    velocity = (envelope_d * wave + envelope * wave_d) / period_s
    acceleration = (envelope_dd * wave + 2 * envelope_d * wave_d + envelope * wave_dd) / period_s ** 2
    values = np.hstack((offset, velocity, acceleration))
    values[-1] = 0.0
    # 三角不等式给出整个连续周期的上界，不以采样峰值代替全时域上界。
    envelope_speed = 3 * np.sqrt(3) * np.pi / 4
    magnitude = np.abs(bias) + amplitude
    speed_bound = (envelope_speed * magnitude + amplitude * frequency) / period_s
    acceleration_bound = (
        4 * np.pi ** 2 * magnitude + 2 * envelope_speed * amplitude * frequency
        + amplitude * frequency ** 2
    ) / period_s ** 2
    return values, speed_bound, acceleration_bound


def make_trajectory(plan):
    """每档两个同步多轴周期，首尾停留 2 s，档间停留 1 s。"""
    chunks = [np.zeros((2 * HZ + 1, 18))]
    phases = [{"phase": "initial_hold", "start_s": 0.0, "end_s": 2.0}]
    speed_bound = np.zeros(6)
    acceleration_bound = np.zeros(6)
    elapsed = 2.0
    for block, period in enumerate(PERIODS_S, 1):
        cycle, vmax, amax = windowed_cycle(plan, period)
        speed_bound = np.maximum(speed_bound, vmax)
        acceleration_bound = np.maximum(acceleration_bound, amax)
        start = elapsed
        for _ in range(CYCLES_PER_BLOCK):
            chunks.append(cycle)
            elapsed += period
        phases.append({"phase": f"excitation_{block}", "start_s": start, "end_s": elapsed,
                       "period_s": period, "cycles": CYCLES_PER_BLOCK})
        hold = 2.0 if block == len(PERIODS_S) else 1.0
        chunks.append(np.zeros((round(hold * HZ), 18)))
        phases.append({"phase": "hold", "start_s": elapsed, "end_s": elapsed + hold})
        elapsed += hold
    if speed_bound.max() > MAX_SPEED_RAD_S or acceleration_bound.max() > MAX_ACCEL_RAD_S2:
        raise ValueError(f"{plan.name} 超出速度或加速度上限")
    values = np.concatenate(chunks)
    values[:, :6] += HOME
    data = np.column_stack((np.arange(len(values)) / HZ, values))
    return data, phases, speed_bound, acceleration_bound


def reach_bounds(workspace):
    """用连杆平移长度和局部中心线端点范数，界定任意姿态下的转动半径。"""
    model = workspace.model
    lengths = np.array([np.linalg.norm(p.translation) for p in model.jointPlacements])
    capsule_reach = np.zeros((len(workspace.capsules), 6))
    for index, capsule in enumerate(workspace.capsules):
        local_reach = max(np.linalg.norm(capsule.start), np.linalg.norm(capsule.end))
        for joint in range(1, capsule.joint + 1):
            capsule_reach[index, joint - 1] = lengths[joint + 1:capsule.joint + 1].sum() + local_reach
    frame = model.frames[workspace.kin.frame_id]
    tcp_reach = np.array([
        lengths[joint + 1:frame.parentJoint + 1].sum() + np.linalg.norm(frame.placement.translation)
        for joint in range(1, 7)
    ])
    left, right = workspace.pairs.T
    common_parent = np.minimum(workspace.joints[left], workspace.joints[right])
    relative = capsule_reach[left] + capsule_reach[right]
    # 两个胶囊共享祖先关节的运动是同一刚体变换，不改变它们的距离。
    relative[np.arange(1, 7)[None, :] <= common_parent[:, None]] = 0.0
    return capsule_reach, tcp_reach, relative


def inspect_and_certify(workspace, data, speed_bound):
    """逐点检查目标，并用 1 ms 内的最大位移包住相邻采样点之间的运动。"""
    capsule_reach, tcp_reach, relative_reach = reach_bounds(workspace)
    # CSV 保留 12 位小数；同时覆盖文件舍入误差和精确解析轨迹。
    half_step_angle = speed_bound / (2 * HZ) + 5e-13
    pair_allowance = relative_reach @ half_step_angle
    height_allowance = capsule_reach @ half_step_angle
    xy_allowance = float(tcp_reach @ half_step_angle)
    min_pairs = np.full(len(workspace.pairs), np.inf)
    min_height = np.full(len(workspace.capsules), np.inf)
    max_xy = 0.0
    tool_minimum_index = 0
    tool_minimum = np.inf
    radial_maximum_index = 0
    preview_rows = []
    q_min = data[:, 1:7].min(axis=0)
    q_max = data[:, 1:7].max(axis=0)
    if np.any(q_min - half_step_angle < workspace.model.lowerPositionLimit) or np.any(
            q_max + half_step_angle > workspace.model.upperPositionLimit):
        raise ValueError("连续轨迹的关节角范围超出 MJCF 限制")
    for start in range(0, len(data), 2000):
        samples = data[start:start + 2000]
        p, e, tcp = workspace.placements(samples[:, 1:7])
        distance, height = workspace.clearance(p, e)
        radial = np.linalg.norm(tcp[:, :2], axis=1)
        min_pairs = np.minimum(min_pairs, distance.min(axis=0))
        min_height = np.minimum(min_height, height.min(axis=0))
        index = int(np.argmax(radial))
        if radial[index] > max_xy:
            max_xy = float(radial[index])
            radial_maximum_index = start + index
        tool_height = height[:, workspace.tool_indices].min(axis=1)
        index = int(np.argmin(tool_height))
        if tool_height[index] < tool_minimum:
            tool_minimum = float(tool_height[index])
            tool_minimum_index = start + index
        # 2000 能被 25 整除，预览时间轴始终为精确的 20 Hz。
        preview_rows.append(np.column_stack((samples[::PREVIEW_STRIDE], tcp[::PREVIEW_STRIDE],
            radial[::PREVIEW_STRIDE], distance.min(axis=1)[::PREVIEW_STRIDE],
            height[:, workspace.table_indices].min(axis=1)[::PREVIEW_STRIDE],
            tool_height[::PREVIEW_STRIDE])))
    pair_bounds = min_pairs - pair_allowance
    height_bounds = min_height - height_allowance
    radial_bound = max_xy + xy_allowance
    if pair_bounds.min() <= 0:
        raise ValueError(f"连续胶囊自碰撞净空不足：{pair_bounds.min():.6f} m")
    if height_bounds[workspace.table_indices].min() < TABLE_CLEARANCE_M:
        raise ValueError(f"连续桌面净空不足：{height_bounds[workspace.table_indices].min():.6f} m")
    if radial_bound > workspace.radius:
        raise ValueError(f"连续法兰半径越界：{radial_bound:.6f} m > {workspace.radius:.6f} m")
    nearest = int(np.argmin(pair_bounds))
    record = {
        "checked_points": len(data), "checked_intervals": len(data) - 1,
        "interval_s": 1 / HZ, "maximum_time_to_nearest_sample_s": .5 / HZ,
        "sample_minimum_self_clearance_m": float(min_pairs.min()),
        "continuous_minimum_self_clearance_m": float(pair_bounds.min()),
        "nearest_self_pair": [workspace.capsules[i].name for i in workspace.pairs[nearest]],
        "sample_minimum_table_clearance_m": float(min_height[workspace.table_indices].min()),
        "continuous_minimum_table_clearance_m": float(height_bounds[workspace.table_indices].min()),
        "sample_minimum_gripper_table_clearance_m": float(min_height[workspace.tool_indices].min()),
        "continuous_minimum_gripper_table_clearance_m": float(height_bounds[workspace.tool_indices].min()),
        "sample_maximum_tcp_xy_radius_m": max_xy,
        "continuous_maximum_tcp_xy_radius_m": radial_bound,
        "continuous_xy_margin_m": workspace.radius - radial_bound,
        "xy_between_sample_allowance_m": xy_allowance,
        "nearest_self_pair_between_sample_allowance_m": float(pair_allowance[nearest]),
        "minimum_gripper_clearance_sample": tool_minimum_index,
        "maximum_radius_sample": radial_maximum_index,
        "method": "全量 500 Hz 采样；按解析速度上界乘 1 ms 与各轴转动半径上界，扣减胶囊净空并增大法兰半径；自碰撞剔除共同祖先的刚体运动。",
        "interpolation_scope": "覆盖解析曲线，以及相邻行之间逐关节线性插值的目标位置；不含实际跟踪或停车轨迹。",
    }
    return record, np.concatenate(preview_rows)


def workspace_record(workspace):
    """记录当前模型、夹钳开合包络和连续路径校核使用的全部几何条件。"""
    capsule_reach, tcp_reach, _ = reach_bounds(workspace)
    return {
        "model": "UR_Utils/universal_robots_ur5e/ur5e.xml",
        "home_flange_xyz_m": workspace.home_tcp.tolist(),
        "original_tcp_xy_radius_m": workspace.radius - XY_EXTENSION_M,
        "tcp_xy_radius_extension_m": XY_EXTENSION_M,
        "tcp_xy_radius_limit_m": workspace.radius,
        "table_nominal_z_m": workspace.table_nominal_z,
        "table_height_uncertainty_m": TABLE_UNCERTAINTY_M,
        "table_check_z_m": workspace.table_check_z,
        "required_table_clearance_m": TABLE_CLEARANCE_M,
        "gripper_envelope": workspace.gripper_coverage,
        "arm_inflation_m": ARM_INFLATION_M,
        "arm_surface_coverage": workspace.mesh_bounds,
        "capsules": [c.record() for c in workspace.capsules],
        "capsule_endpoint_reach_bounds_by_joint_m": capsule_reach.tolist(),
        "tcp_reach_bounds_by_joint_m": tcp_reach.tolist(),
        "checked_self_collision_pairs": [[workspace.capsules[i].name, workspace.capsules[j].name]
                                         for i, j in workspace.pairs],
        "collision_exclusions": {
            "self": "同一刚体和直接相邻关节的装配接触，以及基座与肩关节轴壳的胶囊近似重叠。",
            "table_capsules": sorted(workspace.mounting_names),
            "mounting_reason": "J1 仅旋转已确认无碰撞的安装扫掠体；J2 的轴壳绕自身中心线旋转，J3～J6 不影响安装区域。多轴联动没有扩大这三个胶囊的安装扫掠体。",
        },
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=DEFAULT_OUTPUT)
    args = parser.parse_args()
    workspace = Workspace()
    workspace.radius += XY_EXTENSION_M
    args.output.mkdir(parents=True, exist_ok=True)
    manifest = {
        "schema": "ur5e_no_load_multi_joint_trajectory_v1", "sample_hz": HZ,
        "sample_interval_s": 1 / HZ, "coordinate": "absolute", "columns": COLUMNS,
        "home_deg": HOME_DEG.tolist(), "periods_s": PERIODS_S,
        "cycles_per_block": CYCLES_PER_BLOCK,
        "waveform": "q_i=q0_i+sin(pi*u)^4*(b_i+A_i*sin(2*pi*k_i*u+phi_i)), u=t/T",
        "target_speed_limit_rad_s": MAX_SPEED_RAD_S,
        "target_acceleration_limit_rad_s2": MAX_ACCEL_RAD_S2,
        "geometry": workspace_record(workspace), "trajectories": [],
        "scope": "离线目标轨迹，不连接设备。夹钳不抓工件，采用上一批的默认指部开合包络；未覆盖额外工装、线缆、跟踪误差和停车超调。",
        "playback": "主 UI 无负载轨迹播放支持多关节联动，可选 RTDE servoJ 或遥操作阻抗；通过所选播放频率的运动校验后，先移到文件起点并确认稳定，再手动开始。",
        "references": ["https://iris.polito.it/handle/11583/2901812",
                       "https://www.mdpi.com/1424-8220/25/18/5749",
                       "https://en.changingtek.com/diandong/147"],
    }
    for plan in PLANS:
        data, phases, vmax, amax = make_trajectory(plan)
        inspection, preview = inspect_and_certify(workspace, data, vmax)
        path = args.output / f"{plan.name}.csv"
        np.savetxt(path, data, delimiter=",", fmt="%.12f", header=",".join(COLUMNS), comments="")
        np.savez_compressed(args.output / f"{plan.name}_preview.npz", time_s=preview[:, 0],
            q_rad=preview[:, 1:7], qd_rad_s=preview[:, 7:13], qdd_rad_s2=preview[:, 13:19],
            tcp_m=preview[:, 19:22], radius_m=preview[:, 22], self_clearance_m=preview[:, 23],
            table_clearance_m=preview[:, 24], gripper_clearance_m=preview[:, 25])
        active = np.flatnonzero(np.ptp(data[:, 1:7], axis=0) > 1e-9) + 1
        moving_count = (np.abs(data[:, 7:13]) > 1e-3).sum(axis=1)
        record = {
            "file": path.name, "title": plan.title, "plan": asdict(plan),
            "active_joints": active.tolist(), "duration_s": float(data[-1, 0]),
            "samples": len(data), "phases": phases,
            "joint_min_deg": np.rad2deg(data[:, 1:7].min(axis=0)).tolist(),
            "joint_max_deg": np.rad2deg(data[:, 1:7].max(axis=0)).tolist(),
            "peak_abs_qd_rad_s": np.abs(data[:, 7:13]).max(axis=0).tolist(),
            "peak_abs_qdd_rad_s2": np.abs(data[:, 13:19]).max(axis=0).tolist(),
            "continuous_speed_bound_rad_s": vmax.tolist(),
            "continuous_acceleration_bound_rad_s2": amax.tolist(),
            "simultaneous_motion_threshold_rad_s": .001,
            "at_least_two_joints_moving_fraction_of_motion_samples": float(
                np.count_nonzero(moving_count >= 2) / np.count_nonzero(moving_count >= 1)),
            "geometry_inspection": inspection,
        }
        manifest["trajectories"].append(record)
        print(f"{path.name}：{len(data)} 点，{data[-1, 0]:g} s，"
              f"连续桌面净空 ≥ {inspection['continuous_minimum_table_clearance_m'] * 1000:.2f} mm，"
              f"法兰半径 ≤ {inspection['continuous_maximum_tcp_xy_radius_m']:.4f} m", flush=True)
    (args.output / "manifest.json").write_text(json.dumps(manifest, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
