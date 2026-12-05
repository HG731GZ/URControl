"""离线生成六条 500 Hz 单关节空载轨迹，并校核胶囊碰撞和工作空间。"""

import argparse
from dataclasses import dataclass
import json
from pathlib import Path

import numpy as np
import pinocchio as pin
import trimesh

from UR_Utils.ur5e_kinematics import UR5eKinematics


ROOT = Path(__file__).resolve().parents[2]
DEFAULT_OUTPUT = ROOT / "trajectories" / "no_load_500hz"
HOME_DEG = np.array([-90.0, -90.0, -90.0, -90.0, 90.0, 0.0])
HOME = np.deg2rad(HOME_DEG)
HZ = 500
TABLE_UNCERTAINTY_M = 0.020
TABLE_CLEARANCE_M = 0.020
ARM_INFLATION_M = 0.002
ANGLE_GRID_RAD = np.deg2rad(0.01)
MAX_SPEED_RAD_S = 0.6
MAX_ACCEL_RAD_S2 = 1.2
# J2、J3 使用向外扩展 20 cm 的圆；J2 的两侧行程仍受桌面净空限制。
PLANS = (
    ("j1", 45.0, "bilateral", (24.0, 16.0, 12.0)),
    ("j2", (-4.0, 21.0), "asymmetric", (16.0, 10.0, 7.0)),
    ("j3", 180.0, "unilateral", (40.0, 30.0, 22.0)),
    ("j4", -30.0, "unilateral", (12.0, 8.0, 5.0)),
    ("j5", 40.0, "unilateral", (12.0, 8.0, 5.0)),
    ("j6", 45.0, "bilateral", (24.0, 16.0, 12.0)),
)
XY_EXTENSION_BY_JOINT_M = (0.0, 0.20, 0.20, 0.0, 0.0, 0.0)
COLUMNS = (
    ["time_s"]
    + [f"q{i}_rad" for i in range(1, 7)]
    + [f"qd{i}_rad_s" for i in range(1, 7)]
    + [f"qdd{i}_rad_s2" for i in range(1, 7)]
)


@dataclass
class Capsule:
    """端点位于所属 Pinocchio 关节坐标系，半径和长度单位为米。"""

    name: str
    joint: int
    start: np.ndarray
    end: np.ndarray
    radius: float

    def record(self):
        return {
            "name": self.name,
            "parent_joint": self.joint,
            "start_m": self.start.tolist(),
            "end_m": self.end.tolist(),
            "radius_m": float(self.radius),
        }


def point_segment_distance(points, start, end):
    """点到有限线段的欧氏距离；本模型的中心线均有非零长度。"""
    direction = end - start
    fraction = np.clip(
        np.sum((points - start) * direction, axis=-1)
        / np.sum(direction * direction, axis=-1),
        0.0,
        1.0,
    )
    return np.linalg.norm(points - start - fraction[..., None] * direction, axis=-1)


def segment_distance(a, b, c, d):
    """批量计算有限线段距离，分别处理内部垂足和平行线段。"""
    distances = np.stack(
        [point_segment_distance(a, c, d), point_segment_distance(b, c, d),
         point_segment_distance(c, a, b), point_segment_distance(d, a, b)],
        axis=-1,
    )
    u, v, w = b - a, d - c, a - c
    uu = np.sum(u * u, axis=-1)
    vv = np.sum(v * v, axis=-1)
    uv = np.sum(u * v, axis=-1)
    uw = np.sum(u * w, axis=-1)
    vw = np.sum(v * w, axis=-1)
    determinant = uu * vv - uv * uv
    nonparallel = determinant > 1e-12 * uu * vv
    s = np.zeros_like(determinant)
    t = np.zeros_like(determinant)
    np.divide(uv * vw - vv * uw, determinant, out=s, where=nonparallel)
    np.divide(uu * vw - uv * uw, determinant, out=t, where=nonparallel)
    interior = nonparallel & (s >= 0) & (s <= 1) & (t >= 0) & (t <= 1)
    interior_distance = np.linalg.norm(w + s[..., None] * u - t[..., None] * v, axis=-1)
    return np.minimum(distances.min(axis=-1), np.where(interior, interior_distance, np.inf))


class Workspace:
    """从本项目 MJCF 建立一次胶囊包络，逐点阶段不使用网格碰撞。"""

    def __init__(self):
        self.kin = UR5eKinematics(load_geometry=True)
        self.model = self.kin.model
        self.capsules = self._arm_capsules()
        self.mesh_bounds = self._enclose_arm_surfaces()
        self._add_gripper()
        self.joints = np.array([c.joint for c in self.capsules])
        self.local_start = np.array([c.start for c in self.capsules])
        self.local_end = np.array([c.end for c in self.capsules])
        self.radii = np.array([c.radius for c in self.capsules])
        # 这些胶囊的扫掠体在本批轨迹中不变，属于用户已确认无碰撞的安装空间。
        self.mounting_names = {"base", "shoulder_linkGeom_3", "upper_arm_linkGeom_4"}
        self.table_indices = np.array([
            i for i, c in enumerate(self.capsules) if c.name not in self.mounting_names
        ])
        self.tool_indices = np.array([
            i for i, c in enumerate(self.capsules) if c.name.startswith("gripper_")
        ])
        self.pairs = np.array([
            (i, j)
            for i, a in enumerate(self.capsules)
            for j, b in enumerate(self.capsules)
            if i < j and abs(a.joint - b.joint) > 1
            and {a.name, b.name} != {"base", "upper_arm_linkGeom_4"}
        ])
        self.kin.forward_kinematics(HOME)
        pad_points = np.concatenate([
            self._visual_points(o, world=True)
            for o in self.kin.visual_model.geometryObjects if "pad" in o.name.lower()
        ])
        self.home_tip_z = float(pad_points[:, 2].min())
        self.table_nominal_z = self.home_tip_z - 0.15
        self.table_check_z = self.table_nominal_z + TABLE_UNCERTAINTY_M
        self.home_tcp = self.kin.forward_kinematics(HOME)[2]
        self.radius = float(np.linalg.norm(self.home_tcp[:2]))

    def _arm_capsules(self):
        result = [Capsule("base", 0, np.array([0., 0., .025]), np.array([0., 0., .075]), .078)]
        for geom in self.kin.collision_model.geometryObjects:
            axis = geom.placement.rotation[:, 2]
            half = geom.geometry.halfLength
            start = geom.placement.translation - half * axis
            end = geom.placement.translation + half * axis
            if geom.name == "upper_arm_linkGeom_5":
                start, end = np.array([0., 0., .10]), np.array([0., 0., .425])
            if geom.name == "wrist_1_linkGeom_3":
                start, end = np.array([0., .06, 0.]), np.array([0., .127, 0.])
            # 法兰的圆柱改为同半径、同中心线的胶囊，随后再包住实体表面。
            result.append(Capsule(geom.name, geom.parentJoint, start, end, geom.geometry.radius))
        result.append(Capsule("wrist_1_head", 4, np.array([0., .127, -.025]),
                              np.array([0., .127, .025]), .04))
        return result

    def _visual_points(self, geom, world=False):
        mesh = trimesh.load_mesh(geom.meshPath, process=False)
        points = np.asarray(mesh.vertices) * geom.meshScale
        points = points @ geom.placement.rotation.T + geom.placement.translation
        if world:
            pose = self.kin.data.oMi[geom.parentJoint]
            points = points @ pose.rotation.T + pose.translation
        return points

    def _enclose_arm_surfaces(self):
        """每个三角面完整分配给一个凸胶囊，避免只包住顶点而遗漏面内部。"""
        records = []
        for joint in range(7):
            caps = [c for c in self.capsules if c.joint == joint]
            original_radii = np.array([c.radius for c in caps])
            required = original_radii.copy()
            faces_total = 0
            for geom in self.kin.visual_model.geometryObjects:
                if geom.parentJoint != joint or "gripper" in geom.name or "ctag" in geom.name:
                    continue
                mesh = trimesh.load_mesh(geom.meshPath, process=False)
                points = np.asarray(mesh.vertices) * geom.meshScale
                points = points @ geom.placement.rotation.T + geom.placement.translation
                distance = np.array([
                    point_segment_distance(points, c.start, c.end)[mesh.faces].max(axis=1)
                    for c in caps
                ])
                assignment = np.argmin(distance - original_radii[:, None], axis=0)
                for index in range(len(caps)):
                    selected = assignment == index
                    if np.any(selected):
                        required[index] = max(required[index], distance[index, selected].max())
                faces_total += len(mesh.faces)
            for cap, radius in zip(caps, required):
                cap.radius = float(radius + ARM_INFLATION_M)
            records.append({"parent_joint": joint, "enclosed_triangle_count": faces_total})
        return records

    def _add_gripper(self):
        """用固定的两段胶囊覆盖夹钳本体，以及闭合至 90 mm 开口的指部包络。"""
        frame = self.model.frames[self.model.getFrameId("ctag2f90d")]
        definitions = (("gripper_body", .028, .080, .058),
                       ("gripper_fingers_open_closed", .080, .170, .105))
        for name, low, high, radius in definitions:
            self.capsules.append(Capsule(name, 6,
                frame.placement.act(np.array([0., 0., low])),
                frame.placement.act(np.array([0., 0., high])), radius))
        # 只在初始化时检查包络：两指各向外 45 mm，另包住轴向回缩 60 mm/前伸 10 mm。
        # 这不是夹钳运动仿真；逐点碰撞使用同一个涵盖中间开度的静态胶囊。
        max_distance = 0.0
        body_distance = 0.0
        for geom in self.kin.visual_model.geometryObjects:
            if "gripper" not in geom.name and "ctag" not in geom.name:
                continue
            points = self._visual_points(geom)
            local = (points - frame.placement.translation) @ frame.placement.rotation
            if "ctag" in geom.name:
                body_distance = max(body_distance, float(point_segment_distance(
                    local, np.array([0., 0., .028]), np.array([0., 0., .080])).max()))
            else:
                for lateral in (-.045, .045):
                    for axial in (-.060, .010):
                        swept = local + np.array([0., lateral, axial])
                        max_distance = max(max_distance, float(point_segment_distance(
                            swept, np.array([0., 0., .080]), np.array([0., 0., .170])).max()))
        if body_distance > .058 or max_distance > .105:
            raise ValueError(f"夹钳包络超限：本体所需半径 {body_distance:.6f} m，"
                             f"指部所需半径 {max_distance:.6f} m")
        self.gripper_coverage = {
            "maximum_opening_m": .090,
            "finger_lateral_expansion_each_side_m": .045,
            "finger_axial_expansion_m": [-.060, .010],
            "body_required_radius_m": body_distance,
            "finger_swept_required_radius_m": max_distance,
            "note": "覆盖默认 CAD 指部及上述开合尺寸包络，不含加长指套、工件和线缆。",
        }

    def placements(self, positions):
        count = len(positions)
        starts = np.empty((count, len(self.capsules), 3))
        ends = np.empty_like(starts)
        tcp = np.empty((count, 3))
        for index, q in enumerate(positions):
            pin.framesForwardKinematics(self.model, self.kin.data, q)
            rotations = np.array([pose.rotation for pose in self.kin.data.oMi])
            translations = np.array([pose.translation for pose in self.kin.data.oMi])
            starts[index] = np.einsum("nij,nj->ni", rotations[self.joints], self.local_start) + translations[self.joints]
            ends[index] = np.einsum("nij,nj->ni", rotations[self.joints], self.local_end) + translations[self.joints]
            tcp[index] = self.kin.data.oMf[self.kin.frame_id].translation
        return starts, ends, tcp

    def clearance(self, starts, ends):
        left, right = self.pairs.T
        self_distance = segment_distance(starts[:, left], ends[:, left],
                                         starts[:, right], ends[:, right])
        self_distance -= self.radii[left] + self.radii[right]
        height = np.minimum(starts[:, :, 2], ends[:, :, 2]) - self.radii - self.table_check_z
        return self_distance, height

    def analytic_xy_max(self, axis, low, high):
        """求单个转动关节圆弧在 XY 平面的半径极值，包含端点和所有驻点。"""
        points = []
        for offset in (0., np.pi, np.pi / 2):
            q = HOME.copy()
            q[axis] += offset
            points.append(self.kin.forward_kinematics(q)[2][:2])
        center = (points[0] + points[1]) / 2
        a = points[0] - center
        b = points[2] - center
        ca, cb, ab = center @ a, center @ b, a @ b
        difference = b @ b - a @ a
        coefficients = np.array([cb + ab, -2 * ca + 2 * difference,
                                 -6 * ab, -2 * ca - 2 * difference, -cb + ab])
        candidates = [low, high]
        if np.max(np.abs(coefficients)) > 1e-12:
            roots = np.polynomial.polynomial.polyroots(coefficients)
            for root in roots:
                if abs(root.imag) < 1e-9:
                    angle = 2 * np.arctan(root.real)
                    if low < angle < high:
                        candidates.append(float(angle))
        # 区间内部位于 (-pi, pi)，可能出现的 ±pi 端点已单独纳入候选。
        return float(max(np.linalg.norm(center + a * np.cos(t) + b * np.sin(t)) for t in candidates))

    def certify_interval(self, axis, low, high):
        """角度网格配合转动位移上界，校核整个连续区间而不只抽查轨迹点。"""
        steps = int(np.ceil((high - low) / ANGLE_GRID_RAD))
        angles = np.linspace(low, high, steps + 1)
        positions = np.tile(HOME, (len(angles), 1))
        positions[:, axis] += angles
        starts, ends, _ = self.placements(positions)
        self_distance, height = self.clearance(starts, ends)
        self.kin.forward_kinematics(HOME)
        pivot = self.kin.data.oMi[axis + 1].translation
        home_start, home_end, _ = self.placements(HOME[None])
        # 以到转轴原点的距离作为转动半径上界；球半径不影响球心的转动位移。
        reach = np.maximum(np.linalg.norm(home_start[0] - pivot, axis=1),
                           np.linalg.norm(home_end[0] - pivot, axis=1))
        moving = self.joints >= axis + 1
        left, right = self.pairs.T
        # 同属活动关节下游的两个胶囊做同一刚体转动，相互距离严格不变。
        relative_reach = np.where(moving[left] != moving[right],
                                  reach[left] * moving[left] + reach[right] * moving[right], 0.)
        half_step = (high - low) / steps / 2
        pair_bounds = self_distance.min(axis=0) - relative_reach * half_step
        table_bounds = height.min(axis=0) - reach * moving * half_step
        xy_max = self.analytic_xy_max(axis, low, high)
        if pair_bounds.min() <= 0:
            raise ValueError(f"J{axis + 1} 的连续区间无法通过胶囊自碰撞约束")
        if table_bounds[self.table_indices].min() < TABLE_CLEARANCE_M:
            raise ValueError(f"J{axis + 1} 的连续区间无法保留桌面净空")
        if xy_max > self.radius + 1e-10:
            raise ValueError(f"J{axis + 1} 的连续区间超出法兰 XY 圆")
        nearest = int(np.argmin(pair_bounds))
        return {
            "angle_grid_points": len(angles),
            "max_angle_step_rad": 2 * half_step,
            "minimum_self_clearance_bound_m": float(pair_bounds.min()),
            "nearest_self_pair": [self.capsules[i].name for i in self.pairs[nearest]],
            "minimum_table_clearance_bound_m": float(table_bounds[self.table_indices].min()),
            "minimum_gripper_table_clearance_bound_m": float(table_bounds[self.tool_indices].min()),
            "analytic_max_tcp_xy_radius_m": xy_max,
            "method": "中心线段距离减半径；角度网格最小值再减转动位移界；XY 圆弧求解析驻点。",
        }

    def inspect_samples(self, positions):
        """检查每一个输出点，按块计算以限制内存。"""
        minimum_self = np.inf
        minimum_table = np.inf
        minimum_tool = np.inf
        maximum_xy = 0.0
        trace = []
        for start in range(0, len(positions), 2000):
            p, e, tcp = self.placements(positions[start:start + 2000])
            distances, height = self.clearance(p, e)
            minimum_self = min(minimum_self, distances.min())
            minimum_table = min(minimum_table, height[:, self.table_indices].min())
            minimum_tool = min(minimum_tool, height[:, self.tool_indices].min())
            maximum_xy = max(maximum_xy, np.linalg.norm(tcp[:, :2], axis=1).max())
            trace.append(tcp)
        if minimum_self <= 0 or minimum_table < TABLE_CLEARANCE_M or maximum_xy > self.radius + 1e-10:
            raise ValueError("输出采样点不符合胶囊碰撞或工作空间约束")
        return {
            "checked_points": len(positions),
            "minimum_self_clearance_m": float(minimum_self),
            "minimum_table_clearance_m": float(minimum_table),
            "minimum_gripper_table_clearance_m": float(minimum_tool),
            "maximum_tcp_xy_radius_m": float(maximum_xy),
        }, np.concatenate(trace)


def make_trajectory(axis, amplitude_deg, kind, periods):
    """生成解析位置、一阶导数和二阶导数；段间速度、加速度均连续为零。"""
    amplitude = np.deg2rad(amplitude_deg)
    chunks = [np.zeros((2 * HZ + 1, 3))]
    phases = [{"phase": "initial_hold", "start_s": 0.0, "end_s": 2.0}]
    elapsed = 2.0
    peak_speed_bound = 0.0
    peak_accel_bound = 0.0
    for block, period in enumerate(periods, 1):
        block_start = elapsed
        for _ in range(2):
            count = round(period * HZ)
            t = np.arange(1, count + 1) / HZ
            if kind == "bilateral":
                omega = 2 * np.pi / period
                s, c = np.sin(omega * t), np.cos(omega * t)
                displacement = amplitude * s ** 5
                velocity = amplitude * 5 * omega * s ** 4 * c
                acceleration = amplitude * 5 * omega ** 2 * (4 * s ** 3 * c ** 2 - s ** 5)
                speed_bound = abs(amplitude) * 16 / (5 * np.sqrt(5)) * omega
                accel_bound = abs(amplitude) * 5 * omega ** 2
            else:
                omega = (2 if kind == "asymmetric" else 1) * np.pi / period
                s, c = np.sin(omega * t), np.cos(omega * t)
                excursion = (np.where(t <= period / 2, amplitude[1], amplitude[0])
                             if kind == "asymmetric" else amplitude)
                displacement = excursion * s ** 4
                velocity = excursion * 4 * omega * s ** 3 * c
                acceleration = excursion * 4 * omega ** 2 * (3 * s ** 2 * c ** 2 - s ** 4)
                speed_bound = np.max(np.abs(amplitude)) * 3 * np.sqrt(3) / 4 * omega
                accel_bound = np.max(np.abs(amplitude)) * 4 * omega ** 2
            samples = np.column_stack((displacement, velocity, acceleration))
            samples[-1] = 0.0
            chunks.append(samples)
            elapsed += period
            peak_speed_bound = max(peak_speed_bound, speed_bound)
            peak_accel_bound = max(peak_accel_bound, accel_bound)
        phases.append({"phase": f"excitation_{block}", "start_s": block_start,
                       "end_s": elapsed, "period_s": period, "cycles": 2,
                       "fundamental_hz": 1 / period})
        hold = 1.0 if block < 3 else 2.0
        chunks.append(np.zeros((round(hold * HZ), 3)))
        phases.append({"phase": "hold", "start_s": elapsed, "end_s": elapsed + hold})
        elapsed += hold
    values = np.concatenate(chunks)
    q = np.tile(HOME, (len(values), 1))
    qd = np.zeros_like(q)
    qdd = np.zeros_like(q)
    q[:, axis] += values[:, 0]
    qd[:, axis], qdd[:, axis] = values[:, 1], values[:, 2]
    if peak_speed_bound > MAX_SPEED_RAD_S or peak_accel_bound > MAX_ACCEL_RAD_S2:
        raise ValueError("轨迹超出本批速度或加速度上限")
    return np.column_stack((np.arange(len(q)) / HZ, q, qd, qdd)), phases, {
        "speed_bound_rad_s": peak_speed_bound,
        "acceleration_bound_rad_s2": peak_accel_bound,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=DEFAULT_OUTPUT)
    parser.add_argument("--joints", nargs="+", type=int, choices=range(1, 7),
                        help="仅更新已有目录中的指定关节，其余文件与记录保留")
    args = parser.parse_args()
    workspace = Workspace()
    original_radius = workspace.radius
    previous = (json.loads((args.output / "manifest.json").read_text())["trajectories"]
                if args.joints else [])
    args.output.mkdir(parents=True, exist_ok=True)
    manifest = {
        "schema": "ur5e_no_load_joint_trajectory_v1",
        "sample_hz": HZ,
        "sample_interval_s": 1 / HZ,
        "coordinate": "absolute",
        "joint_order": ["J1", "J2", "J3", "J4", "J5", "J6"],
        "home_deg": HOME_DEG.tolist(),
        "columns": COLUMNS,
        "model": "UR_Utils/universal_robots_ur5e/ur5e.xml",
        "home_flange_xyz_m": workspace.home_tcp.tolist(),
        "original_tcp_xy_radius_limit_m": original_radius,
        "tcp_xy_radius_limit_m": original_radius + max(XY_EXTENSION_BY_JOINT_M),
        "tcp_xy_radius_limits_by_joint_m": [original_radius + d for d in XY_EXTENSION_BY_JOINT_M],
        "home_closed_pad_min_z_m": workspace.home_tip_z,
        "table_nominal_z_m": workspace.table_nominal_z,
        "table_height_uncertainty_m": TABLE_UNCERTAINTY_M,
        "table_check_z_m": workspace.table_check_z,
        "required_clearance_above_check_plane_m": TABLE_CLEARANCE_M,
        "gripper_envelope": workspace.gripper_coverage,
        "arm_surface_inflation_m": ARM_INFLATION_M,
        "arm_surface_coverage": workspace.mesh_bounds,
        "capsules": [c.record() for c in workspace.capsules],
        "checked_self_collision_pairs": [[workspace.capsules[i].name, workspace.capsules[j].name]
                                         for i, j in workspace.pairs],
        "collision_exclusions": {
            "self": "同一刚体及直接相邻关节的装配接触；基座与肩关节轴壳的已知安装重叠。",
            "table": sorted(workspace.mounting_names),
            "mounting_reason": "这些近基座胶囊绕 J1 的扫掠体已由用户确认无碰撞；绕 J2 轴的肩关节轴壳为旋转对称体，J2～J6 不扩大该安装扫掠体。",
        },
        "scope": "离线目标轨迹；默认指部、无工件；不含未建模工装、线缆、控制器跟踪及停止超调。",
        "references": [
            "https://www.mdpi.com/1424-8220/25/18/5749",
            "https://iris.polito.it/handle/11583/2901812",
            "https://en.changingtek.com/diandong/147",
        ],
        "trajectories": [],
    }
    for axis, (name, amplitude, kind, periods) in enumerate(PLANS):
        if args.joints and axis + 1 not in args.joints:
            manifest["trajectories"].append(previous[axis])
            continue
        workspace.radius = original_radius + XY_EXTENSION_BY_JOINT_M[axis]
        data, phases, derivative_bounds = make_trajectory(axis, amplitude, kind, periods)
        if np.any(data[:, 1:7] < workspace.model.lowerPositionLimit) or np.any(data[:, 1:7] > workspace.model.upperPositionLimit):
            raise ValueError(f"{name} 超出 MJCF 关节角范围")
        amplitude_rad = np.deg2rad(amplitude)
        if kind == "asymmetric":
            low, high = amplitude_rad
        else:
            low, high = (-amplitude_rad, amplitude_rad) if kind == "bilateral" else sorted((0., amplitude_rad))
        certificate = workspace.certify_interval(axis, low, high)
        inspection, tcp = workspace.inspect_samples(data[:, 1:7])
        filename = f"{name}_no_load.csv"
        np.savetxt(args.output / filename, data, delimiter=",", fmt="%.12f",
                   header=",".join(COLUMNS), comments="")
        np.savez_compressed(args.output / f"{name}_preview.npz", time_s=data[::25, 0],
                            q_rad=data[::25, 1 + axis], qd_rad_s=data[::25, 7 + axis],
                            qdd_rad_s2=data[::25, 13 + axis], tcp_m=tcp[::25])
        record = {
            "file": filename, "active_joint": axis + 1, "waveform": kind,
            "tcp_xy_radius_limit_m": workspace.radius,
            "excursion_deg": [float(np.rad2deg(low)), float(np.rad2deg(high))],
            "joint_range_deg": [float(HOME_DEG[axis] + np.rad2deg(low)), float(HOME_DEG[axis] + np.rad2deg(high))],
            "duration_s": float(data[-1, 0]), "samples": len(data),
            "peak_abs_qd_rad_s": float(np.abs(data[:, 7 + axis]).max()),
            "peak_abs_qdd_rad_s2": float(np.abs(data[:, 13 + axis]).max()),
            "continuous_derivative_bounds": derivative_bounds,
            "phases": phases, "continuous_geometry_certificate": certificate,
            "sample_inspection": inspection,
        }
        manifest["trajectories"].append(record)
        print(f"{filename}: {len(data)} 点，{data[-1, 0]:.1f} s，"
              f"桌面连续净空 ≥ {certificate['minimum_table_clearance_bound_m'] * 1000:.2f} mm", flush=True)
    (args.output / "manifest.json").write_text(json.dumps(manifest, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
