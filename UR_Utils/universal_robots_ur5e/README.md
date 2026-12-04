# Universal Robots UR5e Description (MJCF)

> [!IMPORTANT]
> Requires MuJoCo 2.3.3 or later.

## Changelog

模型版本记录已整合至[项目现状](../../docs/URControl_项目现状.md#model-provenance)。

## Overview

This package contains a simplified robot description (MJCF) of the
[UR5e](https://www.universal-robots.com/products/ur5-robot/) developed by
[Universal Robots](https://www.universal-robots.com/). It is derived from the
[publicly available URDF
description](https://github.com/ros-industrial/universal_robot/tree/kinetic-devel/ur_e_description).

## 本项目的夹钳装配

`ur5e.xml` 是主界面和遥操作窗口共用的模型入口，已合并用户提供的 CTAG2F90D 夹钳。11 个 STL 网格统一存放在 `assets/ctag2f90d/`；原 `UR5e/` 中重复的 20 个机械臂 OBJ 网格及独立仿真 XML 已清理。

夹钳以 CAD 零位的闭合外观固定在 `wrist_3_link` 下，实际模型与半透明目标模型都会跟随各自的六轴姿态显示夹钳。夹钳网格采用 `gripper_visual`，密度为零、接触关闭；模型保留机械臂的 6 个关节和 6 个驱动，不包含夹钳开合动画、驱动器或闭环仿真约束。

安装参数按网格的实际接触面确定，单位均为米：

| 项目 | 数值 |
|---|---|
| 腕部网格的法兰端面 | `wrist_3_link` 局部 `y ≈ 0.0989` |
| 夹钳底座后安装面 | 夹钳局部 `z = -0.014` |
| 夹钳根节点 `ctag2f90d` | `pos="0 0.1129 0"`，`quat="0.5 -0.5 0.5 0.5"` |

该旋转把夹钳的局部 +Z 轴对齐腕部的 +Y 轴，再绕该法兰轴旋转 +90°，按用户实机观察修正夹钳朝向。安装面落在 `0.1129 - 0.014 = 0.0989`，消除原 `pos="0 0.12 0"` 留下的约 7.1 mm 间隙。`attachment_site` 继续表示原法兰坐标系，TCP 按现有工具偏置计算；夹钳尖端不是自动标定的 TCP。

已通过 Pinocchio 模型加载、MuJoCo 的 `ur5e.xml` / `scene.xml` 编译及项目 OpenGL 渲染器的离线多视角预览。桌面离线预览入口为 `python -m tools.preview_ui` 和 `python -m tools.preview_ui --teleop-impedance`。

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

## License

原始 UR5e 模型采用 [BSD-3-Clause License](LICENSE)。`assets/ctag2f90d/` 为本次用户提供的夹钳资源，来源目录未附单独的授权说明。
