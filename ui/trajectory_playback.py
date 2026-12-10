"""无负载轨迹子窗口、播放状态及两种控制后端的交接。"""

from pathlib import Path
from copy import deepcopy
from dataclasses import replace
import threading
import time

import numpy as np
from PyQt5 import QtCore, QtGui, QtWidgets

from UR_Utils.control_stop import confirm_stopped
from UR_Utils.impedance_config import snapshot, validate
from UR_Utils.no_load_trajectory import NoLoadTrajectory
from ui.ui_trajectory_window import Ui_TrajectoryWindow


TRAJECTORY_DIRECTORY = Path(__file__).resolve().parents[1] / "trajectories"


class TrajectoryPanel(QtCore.QObject):
    changed = QtCore.pyqtSignal()

    def __init__(self, ui, parameters, parent=None):
        super().__init__(parent)
        self.ui, self.parameters = ui, parameters
        self.trajectory = None
        self.config_error = None
        self.log_directory = None
        for path in sorted(TRAJECTORY_DIRECTORY.rglob("*")):
            if path.is_file() and path.suffix.lower() == ".csv":
                ui.comboBox_TrajectoryFile.addItem(
                    path.relative_to(TRAJECTORY_DIRECTORY).as_posix(), str(path.resolve()))
        ui.comboBox_TrajectoryFile.currentIndexChanged.connect(self.select_file)
        ui.comboBox_TrajectoryMode.currentIndexChanged.connect(self.describe)
        ui.comboBox_TrajectoryPlaybackMode.currentIndexChanged.connect(self.select_playback_mode)
        ui.doubleSpinBox_TrajectoryPlayHz.valueChanged.connect(self.describe)
        ui.pushButton_TrajectoryLoad.clicked.connect(self.browse)
        ui.pushButton_TrajectoryOpenLog.clicked.connect(self.open_log)
        parameters.changed.connect(self.describe)
        self.select_file()

    @property
    def mode(self):
        return "impedance" if self.ui.comboBox_TrajectoryMode.currentIndex() == 1 else "servoj"

    @property
    def play_hz(self):
        return self.ui.doubleSpinBox_TrajectoryPlayHz.value()

    @property
    def playback_mode(self):
        return ("preserve_time" if self.ui.comboBox_TrajectoryPlaybackMode.currentIndex() == 0
                else "preserve_points")

    def select_playback_mode(self):
        if self.trajectory is not None:
            self.trajectory = replace(self.trajectory, playback_mode=self.playback_mode)
        self.describe()

    @property
    def start_tolerance(self):
        cfg = self.parameters.prepared if self.mode == "impedance" else snapshot()
        return cfg["START_TOLERANCE_RAD"]

    def config(self):
        cfg = deepcopy(self.parameters.prepared) if self.mode == "impedance" else snapshot()
        source = "trajectory" if self.mode == "impedance" else "servoj"
        cfg = validate(cfg, reference_source=source)
        self.trajectory.validate_playback(cfg, self.play_hz, reference_source=source)
        return cfg

    def browse(self):
        path, _ = QtWidgets.QFileDialog.getOpenFileName(
            self.ui.groupBox_Trajectory, "加载 500 Hz 无负载轨迹（支持多关节联动）", str(TRAJECTORY_DIRECTORY), "CSV (*.csv)")
        if path:
            path = str(Path(path).resolve())
            combo = self.ui.comboBox_TrajectoryFile
            index = combo.findData(path)
            if index < 0:
                combo.addItem(Path(path).name, path)
                index = combo.count() - 1
            if combo.currentIndex() == index:
                self.select_file()
            else:
                combo.setCurrentIndex(index)

    def select_file(self):
        self.trajectory = None
        path = self.ui.comboBox_TrajectoryFile.currentData()
        if path is not None:
            try:
                self.trajectory = replace(NoLoadTrajectory.load(path), playback_mode=self.playback_mode)
            except (OSError, ValueError) as exc:
                self.ui.label_TrajectoryStatus.setText("加载失败：" + str(exc))
            else:
                self.ui.label_TrajectoryStatus.setText(
                    "已加载；先移到轨迹起点，确认稳定后再手动开始。播放自动记录实测数据，结束自动保存。")
        self.describe()

    def prepare_recording(self):
        """每次播放创建独立记录，界面等待后台发布本轮目录。"""
        self.log_directory = None
        self.ui.pushButton_TrajectoryOpenLog.setEnabled(False)
        self.ui.label_TrajectoryLog.setText("自动日志：正在准备 500 Hz 实测记录")
        self.ui.label_TrajectoryLog.setToolTip("")

    def open_log(self):
        QtGui.QDesktopServices.openUrl(QtCore.QUrl.fromLocalFile(self.log_directory))

    def show_recording(self, status):
        """显示本轮记录进度及完整性，保留最终目录供停止后查看。"""
        self.log_directory = status['log_directory']
        self.ui.pushButton_TrajectoryOpenLog.setEnabled(self.log_directory is not None)
        telemetry = status.get('automatic_telemetry')
        if telemetry is None:
            text = '正在准备实测记录' if status['active'] else '实测记录未启动'
            detail = ''
        else:
            error = telemetry['error']
            if error:
                text = '记录失败：' + error
            elif telemetry['phase'] == 'not_started':
                text = '实测记录未启动'
            elif telemetry['complete']:
                text = f"已保存 {telemetry['sample_count']} 帧"
            elif telemetry['phase'] == 'finished':
                text = f"已结束 · {telemetry['sample_count']} 帧 · 记录不完整"
            else:
                text = f"记录中 · {telemetry['sample_count']} 帧"
            if telemetry['dropped_count']:
                text += f" · 丢弃 {telemetry['dropped_count']} 条"
            detail = (f"实测日志：{telemetry['path']}\n"
                      f"已写 {telemetry['record_count']} 条；待写 {telemetry['pending_count']} 条")
        if status.get('log_error'):
            text += '；控制日志失败：' + status['log_error']
        elif status.get('log_dropped'):
            text += f"；控制日志丢弃 {status['log_dropped']} 条"
        elif status.get('log_complete') is False:
            text += '；控制日志未完成保存'
        path_text = '' if self.log_directory is None else '\n' + self.log_directory
        self.ui.label_TrajectoryLog.setText('自动日志：' + text + path_text)
        self.ui.label_TrajectoryLog.setToolTip(detail)

    def describe(self):
        t = self.trajectory
        self.config_error = None
        self.ui.label_TrajectoryWarning.hide()
        duration = 0 if t is None else t.duration(self.play_hz)
        self.ui.progressBar_Trajectory.setValue(0)
        self.ui.progressBar_Trajectory.setFormat(f"0.0 / {duration:.1f} s")
        ratio = 1.0 if self.playback_mode == "preserve_time" else self.play_hz / 500
        control = "阻抗闭环 500 Hz" if self.mode == "impedance" else "servoJ 控制 500 Hz"
        self.ui.label_TrajectoryTiming.setText(
            f"文件 500 Hz · 速度 {ratio:.3g} 倍 · {control}")
        if t is None:
            self.ui.label_TrajectoryInfo.setText("尚未加载有效的 19 列无负载轨迹")
        else:
            axes = t.moving_axes
            low, high = np.rad2deg([t.q_min, t.q_max])
            if len(axes) == 1:
                axis = axes[0]
                motion = f"J{axis+1} · {low[axis]:.1f}°～{high[axis]:.1f}°"
            elif axes:
                motion = f"{len(axes)} 轴联动（" + "、".join(f"J{axis+1}" for axis in axes) + "）"
            else:
                motion = "六轴保持"
            ratio = t.speed_ratio(self.play_hz)
            detail = (f"{motion} · {duration:g} s · 原始 {len(t.rows)} 点 → 播放 {t.point_count(self.play_hz)} 点 · "
                      f"六轴最大速度峰值 {max(t.peak_speed) * ratio:.3f} rad/s")
            try:
                cfg = self.config()
            except ValueError as exc:
                self.config_error = str(exc)
                detail += "\n不能播放：" + self.config_error
            else:
                if self.mode == "impedance":
                    detail += f" · 阻抗参数 v{self.parameters.revision}"
                    warnings = t.reference_limit_warnings(cfg, self.play_hz)
                    if warnings:
                        self.ui.label_TrajectoryWarning.setText(
                            "阻抗文件目标超出参考预算：\n" + "；".join(warnings)
                            + "\n实际运动仍受阻抗限速、参考整形和停止保护约束；文件目标速度不是实际速度。")
                        self.ui.label_TrajectoryWarning.show()
                    if self.parameters.dirty:
                        detail += "（有未应用修改）"
            self.ui.label_TrajectoryInfo.setText(detail)
            self.ui.label_TrajectoryInfo.setToolTip(
                t.path + "\n起点：" + ", ".join(f"{q:.1f}°" for q in np.rad2deg(t.rows[0]))
                + "\n" + "\n".join(
                    f"J{axis+1}：{low[axis]:.1f}°～{high[axis]:.1f}°；"
                    f"速度峰值 {t.peak_speed[axis] * ratio:.3f} rad/s；"
                    f"加速度峰值 {t.peak_acceleration[axis] * ratio**2:.3f} rad/s²"
                    for axis in range(6))
                + ("\n按原时间轴插值或抽帧；总时长不变，首末点保留，最后间隔可缩短。"
                   if self.playback_mode == "preserve_time" else
                   "\n按原始点顺序播放，不插值、不抽帧；速度和加速度按时间倍率换算。")
                + "\n点间保持当前目标；控制周期不变。")
        self.changed.emit()

    def update_controls(self, *, ready, idle, can_stop):
        loaded = self.trajectory is not None
        for widget in (self.ui.comboBox_TrajectoryFile, self.ui.comboBox_TrajectoryMode,
                       self.ui.comboBox_TrajectoryPlaybackMode,
                       self.ui.pushButton_TrajectoryLoad, self.ui.doubleSpinBox_TrajectoryPlayHz):
            widget.setEnabled(idle)
        self.ui.pushButton_TrajectoryMoveStart.setEnabled(ready and idle and loaded)
        self.ui.pushButton_TrajectoryStart.setEnabled(
            ready and idle and loaded and self.config_error is None
            and (self.mode != "impedance" or not self.parameters.dirty))
        self.ui.pushButton_TrajectoryStop.setEnabled(can_stop)

    def show_status(self, status):
        phases = dict(IDLE="未运行", PREPARING="准备中", RUNNING="播放中", RAMPING="阻抗渐入",
                      ARMED="等待首目标", ENDING="末点保持", STOPPING="正在停止，等待确认",
                      STOP_UNCONFIRMED="停止未确认，控制入口保持锁定",
                      STOPPED_CONFIRMED="已确认停止", CANCELLED="已取消")
        result = phases.get(status['phase'], status['phase'])
        if status.get('completed_trajectory') and status['stopped_confirmed']:
            result = "播放完成，已确认停止"
        error = status.get('stop_error') or status.get('last_error')
        if error:
            result += "：" + error
        self.ui.label_TrajectoryStatus.setText(result)
        self.ui.label_TrajectoryStatus.setToolTip("日志：" + str(status.get('log_directory')))
        self.show_recording(status)
        duration = self.trajectory.duration(self.play_hz)
        source_hz = self.trajectory.sample_hz * self.trajectory.speed_ratio(self.play_hz)
        elapsed = min(duration, status.get('trajectory_row_position', 0) / source_hz)
        self.ui.progressBar_Trajectory.setValue(round(elapsed / duration * 100))
        self.ui.progressBar_Trajectory.setFormat(f"{elapsed:.1f} / {duration:.1f} s")


class TrajectoryWindow(QtWidgets.QWidget):
    """非模态轨迹窗口，关闭仅隐藏，控制归属和停止流程由主窗口管理。"""

    def __init__(self, parameters, parent=None):
        super().__init__(parent, QtCore.Qt.Window)
        self.ui = Ui_TrajectoryWindow()
        self.ui.setupUi(self)
        self.panel = TrajectoryPanel(self.ui, parameters, self)

    def closeEvent(self, event):
        event.ignore()
        self.hide()


class TrajectoryWorker(QtCore.QThread):
    def __init__(self, controller, operation, *, trajectory=None, config=None, stop_event=None, play_hz=None, parent=None):
        super().__init__(parent)
        self.controller, self.operation = controller, operation
        self.trajectory, self.config, self.stop_event = trajectory, config, stop_event
        self.play_hz = play_hz
        self.error = None

    def run(self):
        try:
            if self.operation == "play":
                self.controller.play_servo_trajectory(
                    self.trajectory, self.config, self.stop_event, play_hz=self.play_hz)
            else:
                self.controller.stop(stop_script=True)
                confirm_stopped(self.controller.robot_ip,
                                deadline=time.monotonic() + self.config['STOP_TIMEOUT_S'],
                                speed_limit=self.config['STATIONARY_QD_RAD_S'],
                                window=self.config['STOP_CONFIRM_S'])
        except Exception as exc:
            self.error = str(exc)


class TrajectoryIntegration:
    def init_trajectory(self):
        self._servo_worker = None
        self._servo_owned = False
        self._servo_start_error = None
        self._servo_after_stop = None
        self._servo_stop_event = None
        self._trajectory_run_mode = None
        self._trajectory_start_error = None
        self._trajectory_sync = False
        self.trajectory_window = TrajectoryWindow(self.impedance_parameters, self)
        self.trajectory_panel = self.trajectory_window.panel
        self.trajectory_panel.changed.connect(self._trajectory_selection_changed)
        self.pushButton_Trajectory.clicked.connect(self.on_trajectory_window)
        ui = self.trajectory_window.ui
        ui.pushButton_TrajectoryStart.clicked.connect(self.on_trajectory_start)
        ui.pushButton_TrajectoryMoveStart.clicked.connect(self.on_trajectory_move_start)
        ui.pushButton_TrajectoryStop.clicked.connect(self.on_trajectory_stop)
        ui.pushButton_TrajectoryParameters.clicked.connect(self.on_impedance_tuning)

    def on_trajectory_window(self):
        self.refresh_trajectory()
        self.update_trajectory_controls()
        self.trajectory_window.showNormal()
        self.trajectory_window.raise_()
        self.trajectory_window.activateWindow()

    def _trajectory_selection_changed(self):
        self._trajectory_run_mode = None
        self._trajectory_start_error = None
        self.update_trajectory_controls()

    def servo_trajectory_busy(self):
        return (self._servo_owned or self._servo_worker is not None
                or (self.rtde_controller is not None
                    and self.rtde_controller.get_servo_trajectory_status()['active']))

    def update_trajectory_controls(self):
        active = (self.servo_trajectory_busy() or self._trajectory_sync
                  or (self.impedance_busy() and self._impedance_origin == 'no_load'))
        self.pushButton_Trajectory.setText('轨迹播放 · 进行中' if active else '轨迹播放')
        self.trajectory_panel.update_controls(
            ready=self.robot_ready and self.rtde_controller is not None,
            idle=self.control_source == 'idle' and not self.impedance_busy()
            and not self.servo_trajectory_busy() and not self._control_stop_failed,
            can_stop=active)

    def on_trajectory_move_start(self):
        reason = self._idle_reason(self.get_robot_snapshot())
        if reason:
            self.trajectory_panel.ui.label_TrajectoryStatus.setText(reason)
            return
        t = self.trajectory_panel.trajectory
        if t is not None and self.move_joint(t.rows[0].tolist()):
            self._trajectory_run_mode = None
            self._trajectory_sync = True
            self.trajectory_panel.ui.label_TrajectoryStatus.setText('正在用低速 moveJ 定位；到达后请确认稳定，再手动点击开始播放')
            self.update_buttons()

    def on_trajectory_start(self):
        panel = self.trajectory_panel
        state = self.get_robot_snapshot()
        reason = self._idle_reason(state)
        if reason:
            self.trajectory_panel.ui.label_TrajectoryStatus.setText(reason)
            return
        if panel.trajectory is None:
            return
        self._trajectory_start_error = None
        try:
            cfg = panel.config()
            if state.robot_mode != 7 or state.safety_mode != 1:
                raise ValueError('轨迹播放要求机器人 RUNNING、NORMAL')
            if max(map(abs, state.qd_actual)) > cfg['STATIONARY_QD_RAD_S']:
                raise ValueError('机器人尚未静止')
            if self.horizontalSlider_SpeedSlider.value() != 100:
                raise ValueError('请先将主界面速度滑条设为 100%，播放速度由“播放频率”设置')
            panel.trajectory.bind(state.q_actual, cfg, panel.play_hz,
                                  reference_source="trajectory" if panel.mode == "impedance" else "servoj")
        except ValueError as exc:
            self.trajectory_panel.ui.label_TrajectoryStatus.setText('未开始：' + str(exc))
            return
        self._trajectory_run_mode = None
        if panel.mode == 'impedance':
            warnings = panel.trajectory.reference_limit_warnings(cfg, panel.play_hz)
            if warnings:
                QtWidgets.QMessageBox.information(
                    self, '阻抗目标超限提示', "\n".join(warnings)
                    + "\n\n本次播放用于超限参考实验。机器人工作限速、力矩和停止保护保持不变。"
                    + "轨迹中的固定保持段按时间执行，不等待实时到位。")
            if not self.start_impedance_run(dict(reference_source='trajectory',
                                                trajectory=panel.trajectory, play_hz=panel.play_hz), 'no_load'):
                return
        else:
            self._servo_stop_event = threading.Event()
            self._servo_start_error = None
            self._servo_owned = True
            self.control_source = 'trajectory_servoj'
            if self.gripper is not None:
                self.gripper.pause()
            self._launch_trajectory_worker('play', cfg)
        self._trajectory_run_mode = panel.mode
        panel.prepare_recording()
        self.set_joint_targets_readonly(True)
        self.trajectory_panel.ui.label_TrajectoryStatus.setText('正在准备自动日志，收到实测首帧后开始播放')
        self.append_message(f"轨迹开始：{panel.trajectory.path}；{panel.mode}；"
                            f"{panel.ui.comboBox_TrajectoryPlaybackMode.currentText()}；"
                            f"播放频率 {panel.play_hz:g} Hz，{panel.trajectory.duration(panel.play_hz):g} s")
        self.update_buttons()

    def _launch_trajectory_worker(self, operation, cfg):
        worker = TrajectoryWorker(self.rtde_controller, operation,
                                  trajectory=self.trajectory_panel.trajectory, config=cfg,
                                  play_hz=self.trajectory_panel.play_hz,
                                  stop_event=self._servo_stop_event, parent=self)
        self._servo_worker = worker
        worker.finished.connect(self._trajectory_worker_finished)
        worker.start()

    def _trajectory_worker_finished(self):
        worker = self._servo_worker
        self._servo_worker = None
        self._servo_start_error = worker.error
        if worker.error:
            self._trajectory_start_error = worker.error
            self._control_stop_failed = True
            self.append_message('轨迹工作线程退出，需停止确认：' + worker.error)
        elif worker.operation == 'stop':
            self._control_stop_failed = False
        worker.deleteLater()
        self.refresh_trajectory()
        self.update_buttons()

    def request_servo_trajectory_stop(self):
        self._servo_stop_event.set()
        self.rtde_controller.request_servo_trajectory_stop()
        if self._servo_worker is None:
            self._launch_trajectory_worker('stop', self.trajectory_panel.config())
        self.trajectory_panel.ui.label_TrajectoryStatus.setText('正在停止轨迹，等待程序退出和连续静止确认')

    def on_trajectory_stop(self):
        if (self.servo_trajectory_busy() or self._trajectory_sync
                or (self.impedance_busy() and self._impedance_origin == 'no_load')):
            self.on_stop_control()

    def defer_until_control_stopped(self, action):
        if self.servo_trajectory_busy():
            self._servo_after_stop = action
            self.request_servo_trajectory_stop()
            return True
        return self.defer_until_impedance_stopped(action)

    def refresh_trajectory(self):
        if self._trajectory_sync and self.control_source == 'idle':
            self._trajectory_sync = False
            self.trajectory_panel.ui.label_TrajectoryStatus.setText('定位已停止；请确认稳定且处于轨迹起点后，再手动开始播放')
        if self._trajectory_run_mode is None or self.rtde_controller is None:
            return
        if self._trajectory_run_mode == 'impedance':
            if self._impedance_origin != 'no_load':
                self._trajectory_run_mode = None
                return
            status = self.rtde_controller.get_impedance_status()
            if self._impedance_worker is not None and not status['active']:
                return
        else:
            status = self.rtde_controller.get_servo_trajectory_status()
            if self._servo_start_error:
                status = dict(status, active=True, phase='STOP_UNCONFIRMED',
                              stopped_confirmed=False, last_error=self._servo_start_error)
            if self._servo_owned and self._servo_worker is None and not status['active']:
                self._servo_owned = False
                self.control_source = 'idle'
                self._control_stop_failed = False
                self.set_joint_targets_readonly(False)
                self.append_message('servoJ 轨迹结束：' + str(status['last_error'] or status['phase'])
                                    + '；日志 ' + str(status['log_directory']))
                action, self._servo_after_stop = self._servo_after_stop, None
                if action is not None:
                    QtCore.QTimer.singleShot(0, action)
            if self._servo_worker is not None and not status['active']:
                return
        if self._trajectory_start_error and not status['active']:
            status = dict(status, last_error=self._trajectory_start_error,
                          completed_trajectory=False, trajectory_row_position=0.0)
        self.trajectory_panel.show_status(status)
