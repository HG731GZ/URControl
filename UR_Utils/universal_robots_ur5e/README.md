# UR5e · CTAG2F90D · D435i

主界面和遥操作窗口默认使用 [ur5e.xml](ur5e.xml)。实际模型和半透明目标模型共用同一套网格，均显示闭合夹钳。张开模型可独立加载，两套外观均不随夹爪反馈切换。重启程序即可刷新缓存。

保留模型与 `assets/` 的相对位置。项目的 `UR5eKinematics` 已对 MJCF 做基座旋转修正。独立使用 Pinocchio 时，可直接加载 URDF，并将模型所在目录作为网格查找目录。

| 夹钳姿态 | 带地面场景 | MJCF | URDF |
|---|---|---|---|
| 闭合 0 mm | [scene.xml](scene.xml) | [ur5e.xml](ur5e.xml) | [ur5e.urdf](ur5e.urdf) |
| 张开 90 mm | [scene_open.xml](scene_open.xml) | [ur5e_open.xml](ur5e_open.xml) | [ur5e_open.urdf](ur5e_open.urdf) |

![两种夹钳姿态和共用碰撞包络](tool_preview.png)

## 使用说明

- 带地面场景先载入 home 关键帧再运行。六轴全零时相机和支架会与地面相交。
- 机械臂保留六个关节。D435i、支架、两片配合法兰和夹钳共同组成一个固定刚体 ctag2f90d。两种姿态为独立静态模型。
- 两种姿态共用 14 个碰撞胶囊，覆盖两套末端外形。URDF 用圆柱和端球表示相同包络。适合整体避障，未模拟夹持接触或连续开合。
- URDF 的关节速度上限暂填 π rad/s。Pinocchio 4.0.0 直接加载 MJCF 时会忽略固定基座绕 Z 轴的 180° 旋转，使用 URDF 可与 MuJoCo 世界坐标对齐。

离线界面预览可运行 `python -m tools.preview_ui` 或 `python -m tools.preview_ui --teleop-impedance`。

## 法兰与备选 TCP

`ctag2f90d` 原点位于腕部网格安装面，相对 `wrist_3_link` 的平移为 `(0, 0.0989, 0)` m。项目沿用原来的 `attachment_site` 作为零偏置 TCP，位于安装面沿工具 +Z 方向 1.1 mm 处。

tcp_pad_center 位于闭合夹垫接触面的中心。MJCF 以 site 表示，URDF 以固定坐标系表示。其方向与 attachment_site 一致，+Z 指向夹指，X 沿开合方向，相机位于 −Y 侧。

| 参考坐标系 | TCP 平移量 (x, y, z)，单位 mm |
|---|---|
| 腕部安装面 ctag2f90d | (0, 0, 198.200837) |
| attachment_site | (0, 0, 197.100837) |
| wrist_3_link | (0, 297.100837, 0) |

这些偏置根据装配几何计算，尚未做实机标定。

## 末端负载

2026-12-21 通过 RTDE 只读查询 UR 控制器（版本 5.26.3.0），将当前配置同步到两种姿态的 URDF 和 MJCF。负载仅计入固定刚体 `ctag2f90d`，不包含腕部自身质量。

| RTDE 字段 | 控制器配置 | 模型中的含义 |
|---|---|---|
| `payload` | 1.12 kg | 末端总质量 |
| `payload_cog` | (0.008, −0.005, 0.046) m | 质心相对法兰安装面的位置 |
| `payload_inertia` | (0.001859, 0.001859, 0.001859, 0, 0, 0) kg·m² | 绕质心的惯量，顺序为 Ixx、Iyy、Izz、Ixy、Ixz、Iyz |

两种夹钳姿态共用同一组配置值，未单独辨识各姿态的惯量。查询时控制器的 `tcp_offset` 六项均为零。字段和坐标约定见 [UR RTDE 指南](https://docs.universal-robots.com/tutorials/communication-protocol-tutorials/rtde-guide.html) 与 [UR 负载参数说明](https://www.universal-robots.com/manuals/EN/HTML/SW5_26/Content/prod-scriptmanual/all_scripts/set_target_payload.htm)。

## 模型来源

版本记录见[项目现状](../../docs/URControl_项目现状.md#model-provenance)。末端网格由用户提供的 CAD 导出，机械臂沿用原有 UR5e 模型，要求 MuJoCo 2.3.3 或更高版本。

This package contains a simplified robot description (MJCF) of the
[UR5e](https://www.universal-robots.com/products/ur5-robot/) developed by
[Universal Robots](https://www.universal-robots.com/). It is derived from the
[publicly available URDF
description](https://github.com/ros-industrial/universal_robot/tree/kinetic-devel/ur_e_description).

以下为上游原始裸臂模型示意：

<p float="left">
  <img src="ur5e.png" width="400">
</p>

### URDF → MJCF derivation steps

1. Converted the DAE [mesh
   files](https://github.com/ros-industrial/universal_robot/tree/kinetic-devel/ur_e_description/meshes/ur5e/visual)
   to OBJ format using [Blender](https://www.blender.org/).
2. Processed `.obj` files with  [`obj2mjcf`](https://github.com/kevinzakka/obj2mjcf).
3. Added `<mujoco> <compiler discardvisual="false"/> </mujoco>` to the URDF's
   `<robot>` clause in order to preserve visual geometries.
4. Loaded the URDF into MuJoCo and saved a corresponding MJCF.
5. Added a tracking light to the base.
6. Manually edited the MJCF to extract common properties into the `<default>` section.
7. Added position-controlled actuators. Max joint torque values were taken from
   [here](https://www.universal-robots.com/articles/ur/robot-care-maintenance/max-joint-torques/).
8. Added home joint configuration as a `keyframe`.
9. Manually designed collision geometries.
10. Added `scene.xml` which includes the robot, with a textured ground plane, skybox and haze.

## 授权

原始 UR5e 模型采用 [BSD-3-Clause License](LICENSE)。
