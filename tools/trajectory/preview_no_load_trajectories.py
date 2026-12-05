"""绘制单关节无负载轨迹和胶囊包络的离线预览，不连接设备。"""

import argparse
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from tools.trajectory.generate_no_load_trajectories import DEFAULT_OUTPUT, HOME, Workspace


def capsule_surface(start, end, radius):
    """生成圆柱和两个球头的显示采样；此处不参与碰撞计算。"""
    direction = (end - start) / np.linalg.norm(end - start)
    reference = np.eye(3)[np.argmin(np.abs(direction))]
    side = np.cross(direction, reference)
    side /= np.linalg.norm(side)
    other = np.cross(direction, side)
    angles = np.linspace(0, 2 * np.pi, 16)
    circular = np.cos(angles)[:, None] * side + np.sin(angles)[:, None] * other
    latitudes = np.linspace(-np.pi / 2, np.pi / 2, 13)
    pieces = []
    for center in (start, end):
        pieces.append(center + radius * (
            np.sin(latitudes)[:, None, None] * direction
            + np.cos(latitudes)[:, None, None] * circular))
    pieces.append(np.stack((start + radius * circular, end + radius * circular)))
    return pieces


def preview(directory):
    manifest = json.loads((directory / "manifest.json").read_text(encoding="utf-8"))
    plt.rcParams.update({"font.family": "Noto Sans CJK JP", "axes.unicode_minus": False,
                         "font.size": 10, "axes.spines.top": False, "axes.spines.right": False})
    colors = ["#1565c0", "#00897b", "#d97706", "#7e57c2", "#c62828", "#546e7a"]
    fig, axes = plt.subplots(6, 3, figsize=(15, 15), constrained_layout=True)
    for row, record in enumerate(manifest["trajectories"]):
        data = np.load(directory / f"j{row + 1}_preview.npz")
        quantities = [np.rad2deg(data["q_rad"]), data["qd_rad_s"], data["qdd_rad_s2"]]
        for col, values in enumerate(quantities):
            ax = axes[row, col]
            ax.plot(data["time_s"], values, color=colors[row], linewidth=1.15)
            ax.set_xlim(0, record["duration_s"])
            ax.grid(alpha=.18)
            for phase in record["phases"]:
                if "hold" in phase["phase"]:
                    ax.axvspan(phase["start_s"], phase["end_s"], color="#64748b", alpha=.08)
            if row == 0:
                ax.set_title(["目标关节角 / °", "目标关节速度 / (rad/s)", "目标关节加速度 / (rad/s²)"][col])
            if col == 0:
                ax.set_ylabel(f"J{row + 1} · {record['duration_s']:g} s")
            if row == 5:
                ax.set_xlabel("时间 / s")
    fig.suptitle("UR5e 单关节无负载轨迹 · 500 Hz\n其余五轴保持工作零位；每条含低、中、高三档，各两周期", fontsize=17)
    fig.savefig(directory / "trajectory_preview.png", dpi=150)
    plt.close(fig)

    workspace = Workspace()
    fig = plt.figure(figsize=(16, 11))
    fig.subplots_adjust(left=.02, right=.92, bottom=.06, top=.88, wspace=.24, hspace=.18)
    theta = np.linspace(0, 2 * np.pi, 200)
    for axis, record in enumerate(manifest["trajectories"]):
        workspace.radius = manifest["tcp_xy_radius_limits_by_joint_m"][axis]
        ax = fig.add_subplot(2, 3, axis + 1, projection="3d")
        low, high = record["excursion_deg"]
        angle_samples = np.linspace(low, high, 121)
        positions = np.tile(HOME, (len(angle_samples), 1))
        positions[:, axis] += np.deg2rad(angle_samples)
        starts, ends, tcp = workspace.placements(positions)
        target_index = int(np.argmax(np.abs(angle_samples)))
        for i, capsule in enumerate(workspace.capsules):
            color = "#eab308" if capsule.name.startswith("gripper_") else "#78a5c9"
            for surface in capsule_surface(starts[target_index, i], ends[target_index, i], capsule.radius):
                ax.plot_surface(surface[:, :, 0], surface[:, :, 1], surface[:, :, 2],
                                color=color, alpha=.32, linewidth=0, shade=True)
        ax.plot(tcp[:, 0], tcp[:, 1], tcp[:, 2], color=colors[axis], linewidth=2.5)
        ax.plot(workspace.radius * np.cos(theta), workspace.radius * np.sin(theta),
                np.full_like(theta, workspace.table_check_z), color="#b91c1c", linestyle="--", linewidth=1)
        ax.set(xlim=(-.8, .8), ylim=(-.8, .8), zlim=(0, 1.5), xlabel="X / m", ylabel="Y / m", zlabel="Z / m")
        ax.set_box_aspect((1, 1, .85))
        ax.tick_params(labelsize=8, pad=1)
        ax.view_init(elev=26, azim=-55)
        ax.set_title(f"J{axis + 1}：{record['joint_range_deg'][0]:g}° ～ {record['joint_range_deg'][1]:g}°")
    fig.suptitle("最大偏移姿态的胶囊包络与完整法兰路径\n黄色为夹钳开合包络；虚线为 XY 圆在保守桌面高度上的投影", fontsize=16)
    fig.savefig(directory / "capsule_preview.png", dpi=150)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--directory", type=Path, default=DEFAULT_OUTPUT)
    preview(parser.parse_args().directory)


if __name__ == "__main__":
    main()
