"""绘制多关节轨迹、法兰 XY 路径和胶囊包络的离线预览。"""

import argparse
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
import numpy as np

from tools.trajectory.generate_multi_joint_no_load import DEFAULT_OUTPUT
from tools.trajectory.generate_no_load_trajectories import HOME_DEG, Workspace
from tools.trajectory.preview_no_load_trajectories import capsule_surface


COLORS = ["#1565c0", "#00897b", "#d97706", "#7e57c2", "#c62828", "#546e7a"]


def preview(directory):
    manifest = json.loads((directory / "manifest.json").read_text(encoding="utf-8"))
    records = manifest["trajectories"]
    traces = [np.load(directory / f"{Path(r['file']).stem}_preview.npz") for r in records]
    geometry = manifest["geometry"]
    radius = geometry["tcp_xy_radius_limit_m"]
    original_radius = geometry["original_tcp_xy_radius_m"]
    plt.rcParams.update({"font.family": "Noto Sans CJK JP", "axes.unicode_minus": False,
                         "font.size": 10, "axes.spines.top": False, "axes.spines.right": False})
    fig, axes = plt.subplots(6, 3, figsize=(16, 16))
    fig.subplots_adjust(left=.08, right=.98, bottom=.045, top=.91, hspace=.40, wspace=.23)
    for row, (record, trace) in enumerate(zip(records, traces)):
        values = [np.rad2deg(trace["q_rad"]) - HOME_DEG, trace["qd_rad_s"], trace["qdd_rad_s2"]]
        for column, quantity in enumerate(values):
            ax = axes[row, column]
            for joint in record["active_joints"]:
                ax.plot(trace["time_s"], quantity[:, joint - 1], color=COLORS[joint - 1], linewidth=1.05)
            for phase in record["phases"]:
                if "hold" in phase["phase"]:
                    ax.axvspan(phase["start_s"], phase["end_s"], color="#64748b", alpha=.09)
            ax.set_xlim(0, record["duration_s"])
            ax.grid(alpha=.18)
            if row == 0:
                ax.set_title(["相对工作零位的偏移 / °", "目标速度 / (rad/s)", "目标加速度 / (rad/s²)"][column])
            if column == 0:
                ax.set_ylabel(f"{row + 1:02d} {record['title']}")
            if row == 5:
                ax.set_xlabel("时间 / s")
    fig.suptitle("UR5e 多关节无负载轨迹 · 500 Hz\n每条 118 s，低、中、高三档各两个周期；首尾回工作零位", fontsize=17, y=.987)
    fig.legend([Line2D([0], [0], color=color, lw=2) for color in COLORS],
               [f"J{i}" for i in range(1, 7)], ncol=6, loc="upper center", bbox_to_anchor=(.5, .947), frameon=False)
    fig.savefig(directory / "trajectory_preview.png", dpi=150)
    plt.close(fig)

    angle = np.linspace(0, 2 * np.pi, 240)
    fig, axes = plt.subplots(2, 3, figsize=(15, 10))
    fig.subplots_adjust(left=.07, right=.98, bottom=.06, top=.87, hspace=.25, wspace=.20)
    for index, (ax, record, trace) in enumerate(zip(axes.flat, records, traces)):
        ax.plot(original_radius * np.cos(angle), original_radius * np.sin(angle), "--", color="#94a3b8", lw=1.2)
        ax.plot(radius * np.cos(angle), radius * np.sin(angle), "--", color="#b91c1c", lw=1.3)
        first_cycle = (trace["time_s"] >= 2) & (trace["time_s"] <= 26)
        path = trace["tcp_m"][first_cycle]
        ax.plot(path[:, 0], path[:, 1], color=COLORS[index], lw=2)
        ax.scatter(path[0, 0], path[0, 1], color="#111827", s=25, zorder=4)
        ax.set(xlim=(-.76, .76), ylim=(-.76, .76), xlabel="X / m", ylabel="Y / m", aspect="equal")
        ax.grid(alpha=.17)
        ax.set_title(f"{index + 1:02d} {record['title']}")
        result = record["geometry_inspection"]
        ax.text(.03, .97, f"连续半径上界 {result['continuous_maximum_tcp_xy_radius_m']:.4f} m\n"
                f"连续桌面净空 ≥ {result['continuous_minimum_table_clearance_m'] * 1000:.2f} mm",
                transform=ax.transAxes, ha="left", va="top", fontsize=9,
                bbox={"facecolor": "white", "alpha": .8, "edgecolor": "none"})
    fig.suptitle("法兰 XY 路径 · 半径上限向外扩展 20 cm\n同一条轨迹三档速度重复相同几何路径；净空数值采用全量连续检查结果", fontsize=16, y=.98)
    fig.legend([Line2D([0], [0], color="#94a3b8", ls="--"), Line2D([0], [0], color="#b91c1c", ls="--")],
               [f"原圆：{original_radius:.3f} m", f"扩展圆：{radius:.3f} m"],
               loc="upper center", ncol=2, bbox_to_anchor=(.5, .925), frameon=False)
    fig.savefig(directory / "workspace_preview.png", dpi=150)
    plt.close(fig)

    workspace = Workspace()
    fig = plt.figure(figsize=(16, 11))
    fig.subplots_adjust(left=.02, right=.92, bottom=.06, top=.88, wspace=.24, hspace=.18)
    for index, (record, trace) in enumerate(zip(records, traces)):
        ax = fig.add_subplot(2, 3, index + 1, projection="3d")
        row = record["geometry_inspection"]["maximum_radius_sample"]
        q = np.loadtxt(directory / record["file"], delimiter=",", skiprows=row + 1,
                       max_rows=1, usecols=range(1, 7), ndmin=2)
        start, end, _ = workspace.placements(q)
        for i, capsule in enumerate(workspace.capsules):
            color = "#eab308" if capsule.name.startswith("gripper_") else "#78a5c9"
            for surface in capsule_surface(start[0, i], end[0, i], capsule.radius):
                ax.plot_surface(surface[:, :, 0], surface[:, :, 1], surface[:, :, 2],
                                color=color, alpha=.30, linewidth=0)
        first_cycle = (trace["time_s"] >= 2) & (trace["time_s"] <= 26)
        path = trace["tcp_m"][first_cycle]
        ax.plot(path[:, 0], path[:, 1], path[:, 2], color=COLORS[index], lw=2)
        ax.plot(radius * np.cos(angle), radius * np.sin(angle),
                np.full_like(angle, geometry["table_check_z_m"]), color="#b91c1c", ls="--", lw=1)
        ax.set(xlim=(-.8, .8), ylim=(-.8, .8), zlim=(0, 1.05), xlabel="X / m", ylabel="Y / m", zlabel="Z / m")
        ax.set_box_aspect((1, 1, .85))
        ax.tick_params(labelsize=8, pad=1)
        ax.view_init(elev=26, azim=-55)
        ax.set_title(f"{index + 1:02d} {record['title']}")
    fig.suptitle("法兰半径最大时的胶囊姿态与完整路径\n黄色为夹钳张开/闭合统一包络；虚线位于抬高 20 mm 的桌面检查平面", fontsize=16)
    fig.savefig(directory / "capsule_preview.png", dpi=150)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--directory", type=Path, default=DEFAULT_OUTPUT)
    preview(parser.parse_args().directory)


if __name__ == "__main__":
    main()
