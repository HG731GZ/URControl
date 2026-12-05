"""仅预览界面，不导入主程序、不连接设备、不创建采集或调试日志文件。"""

import argparse
import math
from pathlib import Path
import time
import sys
from types import SimpleNamespace

from PyQt5 import QtCore, QtWidgets

from ui.window_display import WindowDisplayController, configure_high_dpi
from ui.ui_classic_window import Ui_MainWindow


class PreviewWindow(QtWidgets.QMainWindow):
    """经典主界面的独立预览外壳。"""

    def __init__(self, settings=None):
        super().__init__()
        self.settings = (settings if settings is not None
                         else QtCore.QSettings('URControl', 'Display'))
        self.ui = Ui_MainWindow()
        self.ui.setupUi(self)
        self.display = WindowDisplayController(self, self.ui, self.settings)
        self._teleop_window = None
        self.trajectory_window = create_trajectory_preview(self)
        from UR_Utils.ur5e_visualizer import UR5eDualVisualizer
        self.robot_visualizer = UR5eDualVisualizer(
            str(Path(__file__).resolve().parents[1] / "UR_Utils/universal_robots_ur5e/ur5e.xml"),
            camera_azimuth_deg=-120, camera_elevation_deg=21)
        self.ui.verticalLayout_RobotViewport.addWidget(self.robot_visualizer.widget)
        self._configure_preview()
        self.ui.pushButton_TeleopImpedance.clicked.connect(self.open_teleop_impedance)
        self.ui.pushButton_Trajectory.clicked.connect(self.open_trajectory)

    def _configure_preview(self):
        self.setWindowTitle('URControl · 离线界面预览')
        self.ui.label_ClassicTitle.setText('离线界面预览 · 不连接设备')

    def open_teleop_impedance(self):
        if self._teleop_window is None:
            self._teleop_window = create_teleop_impedance_preview('ready')
        self._teleop_window.show()
        self._teleop_window.raise_()

    def open_trajectory(self):
        self.trajectory_window.showNormal()
        self.trajectory_window.raise_()
        self.trajectory_window.activateWindow()


def create_trajectory_preview(parent=None):
    """预览实际文件列表及窗口交互，设备操作保持禁用。"""
    from ui.trajectory_playback import TrajectoryWindow
    from ui.impedance_parameters import ImpedanceParameters

    window = TrajectoryWindow(ImpedanceParameters(), parent)
    window.setWindowTitle('无负载轨迹播放 · 离线预览，不连接设备')
    window.panel.update_controls(ready=False, idle=True, can_stop=False)
    return window





def create_teleop_impedance_preview(scenario='ready'):
    """明确标记的固定演示快照，不创建 UDP、设备或运行日志。"""
    from ui.teleop_impedance_window import TeleopImpedanceWindow
    from UR_Utils.impedance_config import snapshot

    window = TeleopImpedanceWindow()
    window.setWindowTitle('遥操作阻抗 · 离线演示，不连接设备')
    actual = [-1.57, -1.16, -1.72, -1.20, 1.55, 0.02]
    master = [q + 0.08 for q in actual]
    phases = {'ready': '可以直接开启；同步可选', 'sync': 'SYNC_MOVING',
              'preparing': 'PREPARING', 'running': 'RUNNING', 'stopping': 'STOPPING',
              'unconfirmed': 'STOP_UNCONFIRMED', 'stopped': '已确认停止',
              'offline': '机器人未连接', 'stale': '主端目标已过期', 'mode': '主端不是关节跟踪模式'}
    active = scenario in ('sync', 'preparing', 'running', 'stopping', 'unconfirmed')
    def refresh():
        now = time.monotonic()
        udp = dict(command=None if scenario == 'offline' else SimpleNamespace(mode=0 if scenario == 'mode' else 1, q_arm=master, qd_arm=[0.0]*6),
                   frame_count=500, received_monotonic=now-(1.0 if scenario == 'stale' else .008), last_error=None)
        window.update_context(snapshot=udp, actual_q=None if scenario == 'offline' else actual,
                              command_torques=[1.25, -2.5, 0.0, 0.75, -0.125, 0.25] if scenario == 'running' else None,
                              config=snapshot(), revision=3, dirty=False,
                              reason=phases[scenario], phase=phases[scenario],
                              can_sync=scenario in ('ready', 'stopped'), can_start=scenario in ('ready', 'stopped'),
                              can_stop=active, result='演示数据；主端与实际不同，生效参考不替代主端。关闭只隐藏。', now=now)
    # 过期场景先展示曾经收到的姿态，再将数值标记为无效。
    if scenario == 'stale':
        window._master = tuple(master)
        window.visualizer.update_virtual(master)
    refresh()
    window._preview_timer = QtCore.QTimer(window)
    window._preview_timer.timeout.connect(refresh)
    window._preview_timer.start(50)
    return window


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description='URControl 离线界面预览，不连接设备')
    parser.add_argument('--teleop-impedance', action='store_true', help='预览遥操作阻抗独立窗口')
    parser.add_argument('--teleop-state', choices=('offline', 'mode', 'ready', 'sync', 'preparing', 'running', 'stale', 'stopping', 'unconfirmed', 'stopped'), default='ready')
    parser.add_argument('--capture', type=Path, help='保存离线窗口截图后退出')
    parser.add_argument('--impedance', action='store_true', help='预览关节阻抗窗口')
    parser.add_argument('--impedance-tuning', action='store_true', help='预览 J1～J6 阶跃及往返调参窗口')
    parser.add_argument('--trajectory', action='store_true', help='预览独立轨迹播放窗口')
    args = parser.parse_args()
    configure_high_dpi()
    app = QtWidgets.QApplication(sys.argv)
    if args.trajectory:
        window = create_trajectory_preview()
    elif args.teleop_impedance:
        window = create_teleop_impedance_preview(args.teleop_state)
    elif args.impedance_tuning:
        from ui.impedance_tuning_window import ImpedanceTuningWindow
        from UR_Utils.impedance_config import snapshot
        from UR_Utils.URImpedanceController import idle_impedance_status

        from ui.impedance_parameters import ImpedanceParameters
        window = ImpedanceTuningWindow(ImpedanceParameters())
        window._load_tuned_defaults()
        window.setWindowTitle('J1 阻抗调参 · 离线预览，不连接设备')
        window.update_context(idle_impedance_status(), True, False,
                              [-1.71, -0.81, -2.06, -1.05, 1.57, 0.02], [0.0] * 6)
        window.generate()
        window._preview_timer = QtCore.QTimer(window)
        window._preview_timer.timeout.connect(lambda: window.update_context(
            idle_impedance_status(), True, False,
            [-1.71, -0.81, -2.06, -1.05, 1.57, 0.02], [0.0] * 6))
        window._preview_timer.start(100)
        window.start_requested.connect(lambda _: window.start_failed('离线预览不启动设备'))
    elif args.impedance:
        from ui.impedance_window import ImpedanceWindow
        from UR_Utils.impedance_trajectory import generate
        from UR_Utils.URImpedanceController import idle_impedance_status
        from ui.impedance_parameters import ImpedanceParameters
        window = ImpedanceWindow(ImpedanceParameters())
        window.trajectory = generate()
        window.update_status(idle_impedance_status(), ready=True)
    else:
        window = PreviewWindow()
    window.show()
    if args.capture:
        def capture():
            window.grab().save(str(args.capture))
            app.quit()
        QtCore.QTimer.singleShot(1200, capture)
    sys.exit(app.exec_())
