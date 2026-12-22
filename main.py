import os
import sys
import time
import threading
from network.NetWorkSet import is_valid_ipv4

import numpy as np
from rtde.rtde import RTDEException
from PyQt5 import QtCore
from PyQt5.QtCore import Qt
from PyQt5.QtGui import QImage, QPixmap
from PyQt5.QtWidgets import QApplication, QMainWindow

from network import udp_settings
from recording.DataCollector import DataCollector
from devices.GripperController import GripperController, GRIPPER_SPEED_DEFAULT, GRIPPER_FORCE_DEFAULT
from utils.HighPreciseTimer import run_periodic
from devices.RealSenseCamera import Camera, CameraError
from ui.window_display import WindowDisplayController, configure_high_dpi
from ui.ui_classic_window import Ui_MainWindow
from ui.impedance_lifecycle import ImpedanceIntegration
from ui.trajectory_playback import TrajectoryIntegration
from recording.robot_telemetry import RobotTelemetryRecorder
from UR_Utils.URDashboardClient import URDashboardClient
from UR_Utils.URRealtimeMonitor import URRealtimeMonitor
from UR_Utils.URRTDEController import URRTDEController
from UR_Utils.URRTDETorqueClient import URRTDETorqueClient
from UR_Utils.URCompensatedTorqueReader import URCompensatedTorqueReader
from UR_Utils.URTcpClient import URTcpError
from UR_Utils.URUdpClient import UDPControlMode, TeleopState, UDPFeedback
from UR_Utils.udp_process import URUDPProcess
from UR_Utils.ur5e_visualizer import UR5eDualVisualizer

UR_REAL_IP = '192.168.3.15'
UR_SIM_IP = '127.0.0.1'
JOINT_JOG_SPEED_RAD_S = 0.1
TCP_JOG_LINEAR_SPEED_M_S = 0.05
TCP_JOG_ANGULAR_SPEED_RAD_S = 0.5
CAMERA_RESOLUTION = (1280, 720)
CAMERA_FPS = 30
LOCAL_IP = udp_settings.LOCAL_IP
UDP_LOCAL_PORT = udp_settings.LOCAL_PORT
UDP_REMOTE_PORT = udp_settings.REMOTE_PORT
UDP_REMOTE_IP = udp_settings.REMOTE_IP
UDP_FEEDBACK_HZ = udp_settings.FEEDBACK_HZ  # 从端发往主端的状态反馈频率，单位 Hz。
UDP_COMMAND_TIMEOUT_S = udp_settings.COMMAND_TIMEOUT_S
STATIONARY_MAX_QD_RAD_S = 0.01
ROBOT_STATE_TIMEOUT_S = 0.5
ROBOT_MODE_RUNNING = 7
UR_HOME_RAD = [-np.pi / 2, -np.pi / 2, -np.pi / 2, -np.pi / 2, np.pi / 2, 0]
UR_RTDE_FREQ_HZ = 500
# 主窗口勾选“力矩”后的显示来源；修改后重启程序生效。
# True：raw（actual_current_as_torque）；False：UR 内部补偿力矩（get_joint_torques）。
# 补偿值未经过滤波或死区；本开关只影响显示。
SHOW_RAW_JOINT_TORQUES = False
UR_485_PORT = 54321
DATA_COLLECT_FREQ = 20.0
DATA_DIRECTORY = 'data'
SESSION_NAME_FORMAT = 'URCollect_%Y%m%d_%H%M%S'


class MainWindow(TrajectoryIntegration, ImpedanceIntegration, QMainWindow):
    def __init__(self):
        super().__init__()
        self._display_settings = QtCore.QSettings('URControl', 'Display')
        self._ui = Ui_MainWindow()
        self._ui.setupUi(self)
        vars(self).update(vars(self._ui))
        self._zero_ft_tip = self.pushButton_ZeroFT.toolTip()
        self.robot_ip = UR_REAL_IP
        self.connected_ip = None
        self._connecting_robot = False
        self._robot_connection_error = None
        self.dashboard_client = None
        self.realtime_client = None
        self.rtde_controller = None
        self.torque_client = None
        self._raw_subscription_failed = False
        self.compensated_torque_client = None
        self._udp_snapshot_lock = threading.Lock()
        self._udp_samples_enabled = False
        self._udp_link_notice = None
        self._udp_follow_event_seq = 0
        self._udp_auxiliary_thread = None
        self._udp_auxiliary_stop = threading.Event()
        self.gripper = None
        self.robot_state = None
        self.robot_ready = False
        self.control_source = 'idle'
        self._telemetry_recorder = None
        self._telemetry_finish_reported = False
        self._control_stop_failed = False
        self._udp_sync_pending = False
        self._move_target = None
        self._jog_velocity = None
        self._jog_mode = None
        self._last_collected_udp_time = None
        self._last_collected_robot_time = None
        self.init_impedance()
        self.init_trajectory()
        self.initialize_devices()
        self.initialize_collector()
        self.create_timers()
        self.initialize_visualizer()
        self.display_controller = WindowDisplayController(self, self._ui, self._display_settings)
        self.bind_signals()
        self.lineEdit_IP.setText(self.robot_ip)
        self.update_connection_label()
        self.update_buttons()
        self.status_timer.start(100)
        self.robot_view_timer.start(10)
        self.camera_timer.start(50)

    def initialize_devices(self):
        self.udp_client = URUDPProcess(bind_host=udp_settings.LOCAL_IP, bind_port=UDP_LOCAL_PORT,
                                      peer=(UDP_REMOTE_IP, UDP_REMOTE_PORT), frequency=UDP_FEEDBACK_HZ)
        self.udp_client.start()
        self._udp_auxiliary_thread = threading.Thread(
            name='UDPAuxiliarySnapshot', target=run_periodic, daemon=True,
            args=(UDP_FEEDBACK_HZ, self._udp_auxiliary_stop, self.publish_udp_auxiliary))
        self._udp_auxiliary_thread.start()
        self.camera_1 = Camera('d405', resolution=CAMERA_RESOLUTION, fps=CAMERA_FPS, rotation=180)
        self.camera_2 = Camera('d435i', resolution=(640, 480), fps=CAMERA_FPS, rotation=90)

    def initialize_collector(self):
        self.collector = DataCollector(
            base_dir=DATA_DIRECTORY, session_name=time.strftime(SESSION_NAME_FORMAT),
            write_mode='realtime', async_write=True,
            extra_metadata={'collection_hz': DATA_COLLECT_FREQ})
        for name, columns, units in (
            ('UR_TCP_POSE', ['x', 'y', 'z', 'rx', 'ry', 'rz'], ['m'] * 3 + ['rad'] * 3),
            ('UR_JOINT', [f'q{i}' for i in range(1, 7)], ['rad'] * 6),
            ('MASTER_GRIPPER', ['position'], ['0..1=无量纲开度；>1=设备原始位置']),
            ('UR_GRIPPER', ['open', 'current'], ['无量纲开度，0..1', '设备原始电流单位']),
            ('MASTER_JOINT', [f'q{i}' for i in range(1, 7)], ['rad'] * 6),
        ):
            self.collector.register_numeric(name, columns, units=units)
        for index, camera in enumerate((self.camera_1, self.camera_2), 1):
            if camera is not None:
                self.collector.register_image(
                    f'CAMERA_{index}', camera_id=camera.device_name,
                    storage='video', video_fps=DATA_COLLECT_FREQ)

    def create_timers(self):
        for name, callback in (
            ('status_timer', self.update_robot_status),
            ('robot_view_timer', self.update_robot_view),
            ('jog_timer', self.update_jog),
            ('udp_control_timer', self.update_udp_control),
            ('camera_timer', self.update_cameras),
            ('collection_timer', self.collect_sample),
        ):
            timer = QtCore.QTimer(self)
            timer.setTimerType(Qt.PreciseTimer)
            timer.timeout.connect(callback)
            setattr(self, name, timer)


    def initialize_visualizer(self):
        mjcf_path = os.path.join(os.path.dirname(__file__), 'UR_Utils/universal_robots_ur5e/ur5e.xml')
        self.robot_visualizer = UR5eDualVisualizer(
            mjcf_path, camera_azimuth_deg=-120, camera_elevation_deg=21)
        self.robot_view = self.robot_visualizer.widget
        self.verticalLayout_RobotViewport.addWidget(self.robot_view)

    def bind_signals(self):
        for name, callback in (
            ('IP', self.on_set_ip), ('ConnectUR', self.on_connect_robot),
            ('URPowerOn', self.on_power_on), ('URBrakeRelease', self.on_brake_release),
            ('Shutdown', self.on_power_off), ('Stop', self.on_stop_control),
            ('URScriptMoveJ', self.on_move_joint), ('RTDEUDP', self.on_start_udp),
            ('StopRTDE', self.on_stop_control), ('HOME', self.on_home),
            ('ZeroFT', self.on_zero_ft_sensor),
            ('UDPSync', self.on_sync_udp), ('Collect', self.on_collect),
            ('Impedance', self.on_impedance), ('TeleopImpedance', self.on_teleop_impedance), ('Telemetry', self.on_telemetry),
        ):
            getattr(self, f'pushButton_{name}').clicked.connect(callback)
        self.horizontalSlider_SpeedSlider.valueChanged.connect(self.on_speed_changed)
        self.checkBox_URSim.stateChanged.connect(self.on_simulator_changed)
        self.checkBox_FTSwitch.stateChanged.connect(self.update_torque_subscription)
        self.pushButton_ClampClose.clicked.connect(lambda: self.on_move_gripper(0.0))
        self.pushButton_ClampOpen.clicked.connect(lambda: self.on_move_gripper(1.0))
        self.bind_jog_buttons()
        self.bind_joint_validation()

    def update_connection_label(self):
        state = f'已连接 {self.connected_ip}' if self.connected_ip else '未连接'
        if self._robot_connection_error is not None:
            state = f'连接异常：{self._robot_connection_error}'
        self.label_IP_now.setText(self.connected_ip or '未连接')
        self.label_IP_now.setToolTip(f'目标 {self.robot_ip} | {state}')
        self.lineEdit_IP.setToolTip(f'待连接目标：{self.robot_ip}，修改后点击“修改IP”应用')
        if self._connecting_robot:
            text, tooltip = '连接中…', f'正在连接 {self.robot_ip}，等待实时状态'
        elif self._robot_connection_error is not None:
            text, tooltip = '重连UR', f'{state}；点击后先停止控制，再重新连接'
        elif self.connected_ip is not None:
            text, tooltip = '断开UR', f'已连接 {self.connected_ip}，点击后先停止控制，再断开 UR'
        else:
            text, tooltip = '连接UR', '连接目标 UR，收到实时状态后确认连接成功'
        self.pushButton_ConnectUR.setText(text)
        self.pushButton_ConnectUR.setToolTip(tooltip)

    def on_set_ip(self):
        robot_ip = self.lineEdit_IP.text().strip()
        if not is_valid_ipv4(robot_ip):
            self.append_message('请输入合法的 IP 地址')
            return
        if robot_ip != self.robot_ip:
            if self.defer_until_control_stopped(self.on_set_ip):
                return
            try:
                self.disconnect_robot()
            except (RuntimeError, OSError, RTDEException, URTcpError) as exc:
                self.append_message(f'未切换 IP，需先确认机器人停止：{exc}')
                self.lineEdit_IP.setText(self.robot_ip)
                self.checkBox_URSim.blockSignals(True)
                self.checkBox_URSim.setChecked(self.robot_ip == UR_SIM_IP)
                self.checkBox_URSim.blockSignals(False)
                return
            self.robot_ip = robot_ip
        self.checkBox_URSim.blockSignals(True)
        self.checkBox_URSim.setChecked(self.robot_ip == UR_SIM_IP)
        self.checkBox_URSim.blockSignals(False)
        self.update_connection_label()

    def on_simulator_changed(self):
        self.lineEdit_IP.setText(UR_SIM_IP if self.checkBox_URSim.isChecked() else UR_REAL_IP)
        self.on_set_ip()

    def on_connect_robot(self):
        if self.connected_ip is not None and self._robot_connection_error is None:
            self.on_disconnect_robot()
            return
        if self.defer_until_control_stopped(self.on_connect_robot):
            return
        self._connecting_robot = True
        self.update_connection_label()
        self.update_buttons()
        self.pushButton_ConnectUR.repaint()
        try:
            self.connect_robot()
        except (URTcpError, OSError, RuntimeError, RTDEException) as exc:
            self.append_message(f'机器人连接失败：{exc}')
            if not self._control_stop_failed:
                try:
                    self.disconnect_robot()
                except (RuntimeError, OSError, RTDEException, URTcpError) as stop_exc:
                    self.append_message(f'连接清理中停止未确认：{stop_exc}')
        finally:
            self._connecting_robot = False
            self.update_connection_label()
            self.update_buttons()

    def on_disconnect_robot(self):
        """用户主动断开时先走现有运动停止确认，不把停止失败显示为连接失败。"""
        if self.defer_until_control_stopped(self.on_disconnect_robot):
            return
        try:
            if self.disconnect_robot():
                self.append_message('UR 已断开')
        except (RuntimeError, OSError, RTDEException, URTcpError) as exc:
            self.append_message(f'未断开 UR，需先确认机器人停止：{exc}')

    def connect_robot(self):
        if not self.disconnect_robot():
            return
        self.dashboard_client = URDashboardClient(self.robot_ip)
        self.append_message(self.dashboard_client.connect())
        self.realtime_client = URRealtimeMonitor(self.robot_ip)
        self.realtime_client.connect()
        self.connected_ip = self.robot_ip
        # 模拟器没有夹爪串口转发服务。
        if self.robot_ip != UR_SIM_IP:
            try:
                self.gripper = GripperController(
                    port=f'{self.robot_ip}:{UR_485_PORT}', slave_id=1,
                    connection_type='tcp', debug=False)
                self.gripper.start(interval=0.05)
            except OSError as exc:
                self.append_message(f'夹爪未连接，继续使用机械臂：{exc}')
        self.update_connection_label()
        self.update_robot_status()
        with self._udp_snapshot_lock:
            self._udp_samples_enabled = True

    def disconnect_robot(self):
        if self.defer_until_control_stopped(self.disconnect_robot):
            return False
        with self._udp_snapshot_lock:
            self._udp_samples_enabled = False
        self.stop_control()
        if self._telemetry_recorder is not None:
            self._telemetry_recorder.close()
            self.update_telemetry_status()
        # 确认运动退出后才能释放连接；停止失败时保留当前控制后端。
        for name in ('torque_client', 'compensated_torque_client', 'rtde_controller', 'gripper',
                     'realtime_client', 'dashboard_client'):
            client = getattr(self, name)
            if client is not None:
                client.close()
                setattr(self, name, None)
        self.connected_ip = None
        self._raw_subscription_failed = False
        self._robot_connection_error = None
        self.robot_state = None
        self.robot_ready = False
        self.update_connection_label()
        self.update_buttons()
        return True

    def on_stop_control(self):
        if self.servo_trajectory_busy():
            self.request_servo_trajectory_stop()
            return False
        if self.impedance_busy():
            self.request_impedance_stop()
            return False
        try:
            self.stop_control()
            return True
        except (RuntimeError, OSError, RTDEException, URTcpError) as exc:
            self.append_message(f'停止尚未确认，控制入口保持锁定：{exc}')
            return False

    def stop_control(self, *, stop_script=False):
        """先关闭指令来源，确认执行后端停止后才解除运动互斥。"""
        if self.servo_trajectory_busy():
            self.request_servo_trajectory_stop()
            return False
        if self.impedance_busy():
            self.request_impedance_stop()
            return False
        self.jog_timer.stop()
        self.udp_control_timer.stop()
        self.control_source = 'stopping'
        self._jog_velocity = None
        self._jog_mode = None
        self._udp_sync_pending = False
        self._move_target = None
        if self.gripper is not None:
            self.gripper.pause()
        try:
            if self.rtde_controller is not None:
                self.rtde_controller.stop(stop_script=stop_script)
        except (RuntimeError, OSError, RTDEException, URTcpError):
            self._control_stop_failed = True
            self.update_buttons()
            raise
        self._control_stop_failed = False
        self.control_source = 'idle'
        self.set_joint_targets_readonly(False)
        self.update_buttons()

    def on_power_on(self):
        self.append_message(self.dashboard_client.power_on())

    def on_brake_release(self):
        self.append_message(self.dashboard_client.brake_release())

    def on_power_off(self):
        if self.defer_until_control_stopped(self.on_power_off):
            return
        try:
            self.stop_control(stop_script=True)
        except (RuntimeError, OSError, RTDEException, URTcpError) as exc:
            self.append_message(f'未下电，需先确认机器人停止：{exc}')
            return
        for name in ('torque_client', 'compensated_torque_client', 'rtde_controller'):
            client = getattr(self, name)
            if client is not None:
                client.close()
                setattr(self, name, None)
        self.robot_ready = False
        self.append_message(self.dashboard_client.power_off())
        self.update_buttons()

    def get_gripper_feedback(self):
        return None if self.gripper is None else self.gripper.get_feedback()

    def zero_ft_block_reason(self):
        """刷新按钮和点击时均取最新反馈，避免使用运动开始前的静止状态。"""
        if self._connecting_robot:
            return '正在连接机器人'
        if self.control_source == 'impedance_cleanup':
            return '机械臂已停止，等待阻抗进程退出和 UDP 通信收尾'
        if self.control_source == 'rtde_restore':
            return '正在恢复普通 RTDE'
        state = self.get_robot_snapshot()
        reason = self._idle_reason(state)
        if reason:
            return reason
        if self.servo_trajectory_busy():
            return '轨迹控制尚未退出'
        if state.robot_mode != ROBOT_MODE_RUNNING or state.safety_mode not in (1, 2):
            return '机器人当前不可运行'
        if not all(abs(qd) <= STATIONARY_MAX_QD_RAD_S for qd in state.qd_actual):
            return '机械臂尚未停稳'
        if not self.rtde_controller.ordinary_program_running:
            return '普通 RTDE 脚本未运行，请查看消息区的恢复结果'
        return ''

    def on_zero_ft_sensor(self):
        try:
            reason = self.zero_ft_block_reason()
            if reason:
                self.append_message('未置零：' + reason)
                return
            self.rtde_controller.zero_ft_sensor()
        except (RuntimeError, OSError, RTDEException) as exc:
            self.append_message(f'末端力置零失败：{exc}')
            return
        self.append_message('TCP 三轴力和三轴力矩已置零，关节力矩不变')

    def can_move_gripper(self):
        """手动开合只在夹钳在线、控制空闲且无待确认停止时开放。"""
        return (self.connected_ip is not None and not self._connecting_robot
                and self.get_gripper_feedback() is not None
                and self.control_source == 'idle' and not self._control_stop_failed
                and not self.impedance_busy() and not self.servo_trajectory_busy())

    def on_move_gripper(self, opening):
        """提交无量纲开度，由现有夹钳线程下发运动参数。"""
        if not self.can_move_gripper():
            self.append_message('夹钳手动开合不可用：请确认夹钳有反馈且控制已停止')
            return
        self.gripper.move(opening, speed=GRIPPER_SPEED_DEFAULT, force=GRIPPER_FORCE_DEFAULT)
        action = '闭合' if opening == 0.0 else '张开'
        self.append_message(f'已提交夹钳{action}指令')

    def get_robot_snapshot(self):
        return self.get_robot_snapshot_and_error()[0]

    def get_robot_snapshot_and_error(self):
        """以接收进程的单调时钟判定新鲜度，保留断流原因供界面提示。"""
        if self.realtime_client is None:
            return None, None
        snapshot = self.realtime_client.get_snapshot()
        if snapshot['error'] is not None:
            return None, snapshot['error']
        if snapshot['state'] is None:
            return None, None
        if time.monotonic() - snapshot['received_monotonic'] > ROBOT_STATE_TIMEOUT_S:
            return None, f'实时状态超过 {ROBOT_STATE_TIMEOUT_S:g} 秒未更新'
        return snapshot['state'], None

    def get_udp_snapshot(self):
        return self.get_udp_snapshot_and_count()[0]

    def get_udp_snapshot_and_count(self, timeout_s=UDP_COMMAND_TIMEOUT_S):
        """一次读取指令与来源帧身份，重复提交缓存不产生新帧。"""
        snapshot = self.udp_client.get_monitor_snapshot()
        command, source_seq = snapshot['command'], snapshot['frame_count']
        if snapshot['last_error'] is not None:
            return None, source_seq
        if command is None or time.monotonic() - snapshot['received_monotonic'] > timeout_s:
            return None, source_seq
        return command, source_seq

    def update_robot_status(self):
        udp = self.udp_client.get_monitor_snapshot()
        link_notice = (udp['link_event_count'], udp['slave_session'], udp['send_last_error'])
        if link_notice != self._udp_link_notice:
            self._udp_link_notice = link_notice
            self.append_message(
                f"UDP {udp['link_state']}：主端会话={udp['master_session']}，"
                f"从端会话={udp['slave_session']}，事件={udp['link_reason']}，"
                f"发送错误={udp['send_last_error']}")
        state, connection_error = self.get_robot_snapshot_and_error()
        if connection_error != self._robot_connection_error:
            self._robot_connection_error = connection_error
            if connection_error is not None:
                self.append_message(f'UR 实时状态异常：{connection_error}')
            self.update_connection_label()
        was_ready = self.robot_ready
        self.robot_ready = (state is not None and state.robot_mode == ROBOT_MODE_RUNNING
                            and state.safety_mode in (1, 2))
        if was_ready and not self.robot_ready:
            if self.impedance_busy() or self.servo_trajectory_busy():
                self.defer_until_control_stopped(self.release_unready_controller)
            else:
                self.on_stop_control()
                self.release_unready_controller()
        # 仅在进入可运行状态时创建，失败后通过显式重连重试。
        if self.robot_ready and not was_ready and self.rtde_controller is None:
            try:
                self.rtde_controller = URRTDEController(
                    self.connected_ip, frequency=UR_RTDE_FREQ_HZ,
                    use_safety_check=False, auto_start_on_command=False)
                self.on_speed_changed()
            except (RuntimeError, OSError, RTDEException) as exc:
                self.append_message(f'RTDE 初始化失败：{exc}')
        self.update_motion_status(state)
        self.refresh_trajectory()
        self.update_telemetry_status()
        self.update_torque_subscription()
        self.update_buttons()
        mode = f'机器人模式 {state.robot_mode}' if state else '无实时状态'
        if self.control_source == 'impedance_cleanup':
            ready = '阻抗进程收尾中'
        elif self.control_source == 'rtde_restore':
            ready = '普通 RTDE 恢复中'
        elif self.rtde_controller is None:
            ready = 'RTDE 未就绪'
        elif self.control_source == 'idle' and not self.rtde_controller.ordinary_program_running:
            ready = '普通 RTDE 未运行'
        else:
            ready = 'RTDE 就绪'
        gripper_status = '夹爪在线' if self.get_gripper_feedback() is not None else '夹爪未连接/无反馈'
        feedback_error = self.udp_client.get_monitor_snapshot()['send_last_error']
        feedback_status = ' | 主端反馈发送失败，正在重试' if feedback_error is not None else ''
        self.statusbar.showMessage(
            f'UDP {LOCAL_IP}:{self.udp_client.bind_port} | {self.label_IP_now.toolTip()} | '
            f'{mode} | {ready} | {gripper_status} | 控制来源 {self.control_source}{feedback_status}')

    def update_buttons(self):
        self.pushButton_ConnectUR.setEnabled(not self._connecting_robot)
        self.pushButton_IP.setEnabled(not self._connecting_robot)
        self.checkBox_URSim.setEnabled(not self._connecting_robot)
        connected = self.connected_ip is not None
        ready = connected and self.robot_ready
        rtde_ready = ready and self.rtde_controller is not None
        idle = self.control_source == 'idle' and not self.impedance_busy()
        zero_reason = self.zero_ft_block_reason()
        self.pushButton_ZeroFT.setEnabled(not zero_reason)
        self.pushButton_ZeroFT.setToolTip(zero_reason or self._zero_ft_tip)
        gripper_ready = self.can_move_gripper()
        self.pushButton_ClampClose.setEnabled(gripper_ready)
        self.pushButton_ClampOpen.setEnabled(gripper_ready)
        for name in ('Shutdown', 'URPowerOn', 'URBrakeRelease', 'Stop', 'StopRTDE'):
            getattr(self, f'pushButton_{name}').setEnabled(connected)
        for name in ('HOME', 'URScriptMoveJ'):
            getattr(self, f'pushButton_{name}').setEnabled(rtde_ready and idle)
        command = self.get_udp_snapshot()
        joint_command = command is not None and command.mode == UDPControlMode.JOINT_TRACK
        self.pushButton_UDPSync.setEnabled(rtde_ready and idle and joint_command)
        self.pushButton_RTDEUDP.setEnabled(rtde_ready and idle and joint_command)
        telemetry_phase = (None if self._telemetry_recorder is None else
                           self._telemetry_recorder.get_status()['phase'])
        self.pushButton_Telemetry.setEnabled(connected and telemetry_phase != 'stopping')
        self.horizontalSlider_SpeedSlider.setEnabled(
            rtde_ready and not self.impedance_busy() and not self.servo_trajectory_busy())
        for button in self.jog_buttons:
            button.setEnabled(rtde_ready and (idle or self.control_source == 'jog'))
        self.update_trajectory_controls()

    def update_motion_status(self, state):
        """点位运动完成并停稳后解锁入口，保留主从同步完成提示。"""
        if self.control_source != 'moveJ' or state is None:
            return
        tolerance = self.trajectory_panel.start_tolerance if self._trajectory_sync else 0.01
        reached = np.max(np.abs(np.asarray(state.q_actual) - self._move_target)) <= tolerance
        stationary = np.max(np.abs(state.qd_actual)) <= STATIONARY_MAX_QD_RAD_S
        if reached and stationary:
            was_sync = self._udp_sync_pending
            if not self.on_stop_control():
                return
            if self._trajectory_sync:
                self._trajectory_sync = False
                self.trajectory_panel.ui.label_TrajectoryStatus.setText('已到轨迹起点；请确认机械臂稳定后，再点击“开始播放”')
            if was_sync:
                self.append_message('主从同步完成，可显式开启 UDP 跟随')

    def release_unready_controller(self):
        """机器人失去就绪状态后，仅在停止确认后释放原控制器。"""
        if not self.robot_ready and self.rtde_controller is not None and not self._control_stop_failed:
            for name in ('torque_client', 'compensated_torque_client'):
                client = getattr(self, name)
                if client is not None:
                    client.close()
                    setattr(self, name, None)
            self.rtde_controller.close()
            self.rtde_controller = None


    def on_telemetry(self):
        """标准 RTDE 遥测可以在静止或其他控制模式运行时独立开关。"""
        if (self._telemetry_recorder is not None
                and self._telemetry_recorder.get_status()['phase'] != 'finished'):
            self._telemetry_recorder.request_stop()
        else:
            self._telemetry_recorder = RobotTelemetryRecorder(
                self.connected_ip, compensated_torque_provider=self.get_telemetry_compensated_torque)
            self._telemetry_finish_reported = False
            self.update_torque_subscription()
            self._telemetry_recorder.start()
            self.append_message('正在开始 500 Hz 机器人遥测')
        self.update_telemetry_status()
        self.update_buttons()

    def get_telemetry_compensated_torque(self):
        """遥测仅取后台缓存；不在标准 RTDE 接收线程中等待力矩控制查询。"""
        reader = self.compensated_torque_client
        if reader is None:
            return {'status': 'unavailable', 'sample': None, 'reason': '补偿力矩读取通道未就绪'}
        return reader.get_snapshot()

    def update_telemetry_status(self):
        """显示记录进度和最终文件位置；按钮停止后的收尾由后台完成。"""
        if self._telemetry_recorder is None:
            return
        status = self._telemetry_recorder.get_status()
        phase, log = status['phase'], status['log']
        error = status['error'] or log['error']
        path = log['path']
        compensated = status['compensated_joint_torque']
        torque_text = ('' if compensated is None else '\n补偿力矩：' +
                      ('可用' if compensated['status'] == 'available' else compensated['reason']))
        self.label_TelemetryStatus.setToolTip(
            f"{path}\n接收 {status['sample_count']} 帧；写盘 {log['record_count']} 条；"
            f"丢弃 {log['dropped_count']} 条；待写 {log['pending_count']} 条"
            + torque_text + (f'\n{error}' if error else ''))
        if phase == 'finished':
            self.pushButton_Telemetry.setText('开始遥测')
            self.label_TelemetryStatus.setText('遥测记录失败' if error else f"遥测已保存 · {status['sample_count']} 帧")
            if not self._telemetry_finish_reported:
                self.append_message(f'遥测结束：{path}' + (f'；{error}' if error else '')
                                    + f"；日志丢弃 {log['dropped_count']} 条")
                self._telemetry_finish_reported = True
        elif phase == 'stopping':
            self.pushButton_Telemetry.setText('收尾中…')
            self.label_TelemetryStatus.setText('正在保存遥测')
        else:
            self.pushButton_Telemetry.setText('停止遥测')
            latest = status['latest']
            self.label_TelemetryStatus.setText('正在连接遥测' if latest is None else
                f"记录中 · 偏差 {max(latest['joint_position_deviation_ratios']):.3f} · "
                f"碰撞 {max(latest['collision_detection_ratios']):.3f}")


    def on_jog_pressed(self, mode, index, direction):
        if self._control_stop_failed:
            return
        if not self.on_stop_control():
            return
        if not self.rtde_controller.start():
            self.append_message(self.rtde_controller.get_status()['last_error'])
            return
        velocity = [0.0] * 6
        if mode == 'joint':
            speed = JOINT_JOG_SPEED_RAD_S
        else:
            speed = TCP_JOG_LINEAR_SPEED_M_S if index <= 3 else TCP_JOG_ANGULAR_SPEED_RAD_S
        velocity[index - 1] = direction * speed
        self._jog_velocity = velocity
        self._jog_mode = mode
        self.control_source = 'jog'
        self.set_joint_targets_readonly(True)
        self.jog_timer.start(2)

    def on_jog_released(self):
        if self.control_source == 'jog':
            self.on_stop_control()

    def update_jog(self):
        if self.control_source != 'jog':
            return
        if self._jog_mode == 'joint':
            self.rtde_controller.speedJ(
                qd=self._jog_velocity, time_s=self.rtde_controller.dt, acceleration=0.1)
        else:
            frame = 'tool' if self._jog_mode == 'tcp_tool' else 'base_add'
            self.rtde_controller.speedL(
                xd=self._jog_velocity, time_s=self.rtde_controller.dt, frame=frame)

    def on_move_joint(self):
        q_rad = [np.deg2rad(self.get_valid_qtarget_degree(i, commit=True)) for i in range(1, 7)]
        self.move_joint(q_rad)

    def on_home(self):
        self.move_joint(UR_HOME_RAD)

    def move_joint(self, q_rad):
        if self._control_stop_failed:
            return False
        if not self.on_stop_control():
            return False
        try:
            self.rtde_controller.moveJ(q_rad, speed=0.1, asynchronous=True)
        except (RuntimeError, OSError, RTDEException, ValueError) as exc:
            self.append_message(f'关节目标运动未启动：{exc}')
            return False
        self._move_target = np.asarray(q_rad, dtype=float)
        self.control_source = 'moveJ'
        self.update_buttons()
        return True

    def on_start_udp(self):
        if self._control_stop_failed:
            return
        if not self.on_stop_control():
            return
        self._udp_follow_event_seq = self.udp_client.get_monitor_snapshot()['control_event_seq']
        command = self.get_udp_snapshot()
        if command is None or command.mode != UDPControlMode.JOINT_TRACK:
            self.append_message('没有有效的 UDP 关节跟踪指令')
            return
        if not self.rtde_controller.start():
            self.append_message(self.rtde_controller.get_status()['last_error'])
            return
        self.control_source = 'udp'
        self.set_joint_targets_readonly(True)
        self.udp_control_timer.start(10)
        self.update_buttons()

    def update_udp_control(self):
        if self.control_source != 'udp':
            return
        udp = self.udp_client.get_monitor_snapshot()
        if udp['control_event_seq'] != self._udp_follow_event_seq:
            self.on_stop_control()
            self.append_message('UDP 跟随已停止：' + str(udp['control_event_reason']))
            return
        command, source_seq = self.get_udp_snapshot_and_count()
        if command is None or command.mode != UDPControlMode.JOINT_TRACK:
            self.on_stop_control()
            self.append_message('UDP 跟随已停止：关闭、断流或不支持的控制模式')
            return
        try:
            self.rtde_controller.track_joint(command.q_arm, dq_max=1, source_seq=source_seq,
                                             udp_identity=(command.master_session, command.cmd_seq), udp_qd=command.qd_arm)
        except (RuntimeError, OSError, RTDEException, ValueError) as exc:
            self.on_stop_control()
            self.append_message(f'UDP 目标提交失败：{exc}')
            return
        if self.get_gripper_feedback() is not None:
            self.gripper.set_target_position(command.q_gripper[0])
            if self.gripper.is_paused:
                self.gripper.resume()

    def on_sync_udp(self, checked=False):
        if (self._control_stop_failed or
                self.control_source != 'idle' or not self.robot_ready or self.rtde_controller is None):
            return
        command, _ = self.get_udp_snapshot_and_count()
        if command is None or command.mode != UDPControlMode.JOINT_TRACK:
            return
        if not self.move_joint(command.q_arm):
            return
        self._udp_sync_pending = True
        if self.get_gripper_feedback() is not None:
            self.gripper.move(command.q_gripper[0], speed=GRIPPER_SPEED_DEFAULT,
                              force=GRIPPER_FORCE_DEFAULT)
            self.gripper.resume()

    def on_speed_changed(self):
        speed_percent = self.horizontalSlider_SpeedSlider.value()
        self.label_SpeedSlider.setText(f'限速: {speed_percent}%')
        if (self.rtde_controller is not None and not self.impedance_busy()
                and not self.servo_trajectory_busy()):
            self.rtde_controller.set_speed_slider(speed_percent / 100)

    def update_torque_subscription(self):
        """UDP 需要同帧位置、速度、目标和 raw 力矩；显示开关不关闭采样。"""
        source_text = ('raw：实际电流换算关节力矩，保留重力、摩擦等分量。'
                       if SHOW_RAW_JOINT_TORQUES else
                       'UR 内部补偿关节力矩：未滤波、未过死区。无有效当前测量时留空。')
        self.checkBox_FTSwitch.setToolTip(source_text + ' 取消勾选显示 TCP 广义力。')
        enabled = self.robot_ready
        if not enabled:
            self._raw_subscription_failed = False
        if enabled and self.torque_client is None and not self._raw_subscription_failed:
            try:
                self.torque_client = URRTDETorqueClient(self.connected_ip, UR_RTDE_FREQ_HZ)
                self.torque_client.start_reader_thread()
            except (OSError, RTDEException, RuntimeError, ValueError) as exc:
                self._raw_subscription_failed = True
                self.append_message(f'UDP 同帧状态/raw 力矩订阅失败，重连后再试：{exc}')
        elif not enabled and self.torque_client is not None:
            self.torque_client.close()
            self.torque_client = None
        compensated_needed = self.robot_ready and self.rtde_controller is not None
        if compensated_needed and self.compensated_torque_client is None:
            self.compensated_torque_client = URCompensatedTorqueReader(self.rtde_controller)
            self.compensated_torque_client.start_reader_thread()
        elif not compensated_needed and self.compensated_torque_client is not None:
            self.compensated_torque_client.close()
            self.compensated_torque_client = None

    def get_display_torque_reader(self):
        """显示开关只控制显示来源，不关闭遥测仍在使用的补偿采样。"""
        if not self.checkBox_FTSwitch.isChecked():
            return None
        return self.torque_client if SHOW_RAW_JOINT_TORQUES else self.compensated_torque_client

    def publish_udp_auxiliary(self):
        """发布普通控制及夹爪缓存；网络发送节拍由独立通信进程负责。"""
        with self._udp_snapshot_lock:
            self._publish_udp_auxiliary()

    def _publish_udp_auxiliary(self):
        """阻抗反馈由后端直达通信进程；界面只补充夹爪，不中转阻抗样本。"""
        ordinary = self._udp_samples_enabled and self.control_source not in ('impedance', 'impedance_cleanup')
        raw_reader = self.torque_client if ordinary else None
        standard = None if raw_reader is None else raw_reader.get_snapshot()
        controller = self.rtde_controller if ordinary else None
        if controller is None:
            samples = dict(standard=standard, control=None, measured=None, acceleration=None,
                           reference_source=0, teleop_state=TeleopState.OFF, applied=None)
        else:
            samples = controller.get_udp_feedback(
                self.compensated_torque_client, ordinary_following=self.control_source == 'udp',
                standard_sample=standard)
        self.udp_client.note_applied(samples.pop('applied'))
        fb = self.get_gripper_feedback() if self._udp_samples_enabled else None
        gripper = (float('nan'),) * 3 if fb is None else (fb.open, fb.current, fb.position)
        feedback = UDPFeedback.from_samples(**samples, gripper=gripper)
        self.udp_client.queue_send_to((UDP_REMOTE_IP, UDP_REMOTE_PORT), feedback)

    def update_robot_view(self):
        command = self.get_udp_snapshot()
        impedance = self.rtde_controller.get_impedance_status() if self.rtde_controller else {}
        servo = self.rtde_controller.get_servo_trajectory_status() if self.rtde_controller else {}
        if impedance.get('active'):
            sample = impedance.get('sample')
            target = sample['q_ref'] if sample else impedance.get('q_source')
            self.lineEdit_UDP1.setText('阻抗生效参考')
            if target is not None:
                for index, angle_rad in enumerate(target, 2):
                    getattr(self, f'lineEdit_UDP{index}').setText(f'{np.rad2deg(angle_rad):.4f}')
                if self.checkBox_UDPVisual.isChecked():
                    self.robot_visualizer.update_virtual(np.append(target, 0.0))
            self.lineEdit_UDP8.clear()
        elif servo.get('active'):
            self.lineEdit_UDP1.setText('servoJ 轨迹目标')
            target = servo['q_source']
            if target is not None:
                for index, angle_rad in enumerate(target, 2):
                    getattr(self, f'lineEdit_UDP{index}').setText(f'{np.rad2deg(angle_rad):.4f}')
                if self.checkBox_UDPVisual.isChecked():
                    self.robot_visualizer.update_virtual(np.append(target, 0.0))
            self.lineEdit_UDP8.clear()
        elif command is None:
            for index in range(1, 9):
                getattr(self, f'lineEdit_UDP{index}').clear()
        else:
            self.lineEdit_UDP1.setText(UDPControlMode.cn_name(command.mode))
            for index, angle_rad in enumerate(command.q_arm, 2):
                getattr(self, f'lineEdit_UDP{index}').setText(f'{np.rad2deg(angle_rad):.4f}')
            self.lineEdit_UDP8.setText(f'{command.q_gripper[0]:.4f}')
            if self.checkBox_UDPVisual.isChecked() and command.mode == UDPControlMode.JOINT_TRACK:
                self.robot_visualizer.update_virtual(np.append(command.q_arm, 0.0))
        if self.realtime_client is not None:
            self.robot_state = self.get_robot_snapshot()
            if self.robot_state is not None:
                for i in range(6):
                    # 实时关节角
                    line_edit = getattr(self, f"lineEdit_QA{i + 1}")
                    line_edit.setText(f"{self.robot_state.q_actual[i] * 180 / np.pi:.3f}")
                    # 末端位姿
                    line_edit = getattr(self, f"lineEdit_TA{i + 1}")
                    if i < 3:
                        line_edit.setText(f"{self.robot_state.tcp_pose[i] * 1000:.3f}")
                    else:
                        line_edit.setText(f"{self.robot_state.tcp_pose[i] * 180 / np.pi:.3f}")
                    # 末端广义力
                    if self.checkBox_FTSwitch.checkState() != Qt.Checked:
                        line_edit = getattr(self, f"lineEdit_Fex{i + 1}")
                        line_edit.setText(f"{self.robot_state.tcp_force[i] :.3f}")

                    # 目标关节角
                    line_edit = getattr(self, f"lineEdit_QT{i + 1}")
                    if line_edit.isReadOnly():
                        line_edit.setText(f"{self.robot_state.fields['q_target'][i] * 180 / np.pi:.3f}")

                # 更新可视化：真实机械臂=当前关节角，虚拟机械臂=目标关节角
                q_actual_7 = np.append(self.robot_state.q_actual, 0.0)
                self.robot_visualizer.update_actual(q_actual_7)
                if self.checkBox_UDPVisual.checkState() != Qt.Checked:
                    q_target_deg = [self.get_valid_qtarget_degree(i + 1) for i in range(6)]
                    q_target_rad = np.deg2rad(q_target_deg)
                    q_target_7 = np.append(q_target_rad, 0.0)
                    self.robot_visualizer.update_virtual(q_target_7)

        # 夹钳实时反馈
        fb = self.get_gripper_feedback()
        if fb is not None:
            self.lineEdit_Clamp1.setText(f"{fb.position}")
            self.lineEdit_Clamp2.setText(f"{fb.current}")
        else:
            text = '未连接' if self.gripper is None else '无反馈'
            self.lineEdit_Clamp1.setText(text)
            self.lineEdit_Clamp2.setText(text)
        if self.checkBox_FTSwitch.isChecked():
            reader = self.get_display_torque_reader()
            sample = None if reader is None else reader.get_latest()
            for index in range(1, 7):
                text = '' if sample is None else f'{sample[1][index - 1]:.3f}'
                getattr(self, f'lineEdit_Fex{index}').setText(text)
            error = None if reader is None else reader.get_last_error()
            if error is not None:
                self.checkBox_FTSwitch.setChecked(False)
                self.append_message(f'力矩读取失败：{error}')

    def get_camera_frames(self):
        frames = []
        for index in (1, 2):
            camera = getattr(self, f'camera_{index}')
            frame = None
            if camera is not None:
                try:
                    frame = camera.get_rgb_frame()
                except CameraError as exc:
                    self.append_message(f'相机 {index} 取帧失败：{exc}')
                    camera.close()
                    setattr(self, f'camera_{index}', None)
            frames.append(frame)
        return frames

    def update_cameras(self):
        for index, frame in enumerate(self.get_camera_frames(), 1):
            label = getattr(self, f'label_camera{index}')
            if frame is None:
                label.setText(f'相机 {index} 未连接')
            else:
                label.setPixmap(self.rgb_to_pixmap(frame.image))

    def on_collect(self):
        if self.collector.episode_active:
            self.collection_timer.stop()
            self.collector.end_episode()
            self.pushButton_Collect.setText('开始采集')
        else:
            self._last_collected_udp_time = None
            self._last_collected_robot_time = None
            self.collector.start_episode()
            self.collection_timer.start(round(1000 / DATA_COLLECT_FREQ))
            self.pushButton_Collect.setText('采集结束')

    def collect_sample(self):
        timestamp = time.time()
        command = self.get_udp_snapshot()
        state = self.get_robot_snapshot()
        feedback = self.get_gripper_feedback()
        frames = self.get_camera_frames()
        # 每个采样周期使用同一数值时间戳，未更新的数据源不重复入库。
        if (command is not None
                and command.recv_time != self._last_collected_udp_time):
            self.collector.push_numeric('MASTER_GRIPPER', [command.q_gripper[0]], timestamp)
            self.collector.push_numeric('MASTER_JOINT', command.q_arm, timestamp)
            self._last_collected_udp_time = command.recv_time
        if state is not None and state.time != self._last_collected_robot_time:
            self.collector.push_numeric('UR_TCP_POSE', state.tcp_pose, timestamp)
            self.collector.push_numeric('UR_JOINT', state.q_actual, timestamp)
            self._last_collected_robot_time = state.time
        if feedback is not None and not self.gripper.is_paused:
            self.collector.push_numeric('UR_GRIPPER', [feedback.open, feedback.current], timestamp)
        for index, frame in enumerate(frames, 1):
            if frame is not None:
                # 保留相机后台接收该帧的时间，避免用本次取帧时间覆盖来源时间。
                self.collector.push_image(f'CAMERA_{index}', frame.image, timestamp=frame.received_time)
        self.collector.step()


    @staticmethod
    def rgb_to_pixmap(image: np.ndarray) -> QPixmap:
        h, w, ch = image.shape
        bytes_per_line = ch * w

        qimg = QImage(
            image.data,
            w,
            h,
            bytes_per_line,
            QImage.Format_RGB888
        )

        pixmap = QPixmap.fromImage(qimg)
        return pixmap

    def append_message(self, message):
        if message is not None:
            message = time.strftime("%H:%M:%S", time.localtime()) + ': ' + message
            self.plainTextEdit_DashboardMessage.appendPlainText(message)

    def bind_jog_buttons(self):
        self.jog_buttons = []
        for prefix, mode in (("J", "joint"), ("T", "tcp_tool"), ("TW", "tcp_base")):
            for direction_name, direction in (("Up", 1), ("Down", -1)):
                for index in range(1, 7):
                    button = getattr(self, f"pushButton_{prefix}{direction_name}{index}")
                    self.jog_buttons.append(button)
                    button.pressed.connect(
                        lambda m=mode, i=index, d=direction: self.on_jog_pressed(m, i, d))
                    button.released.connect(self.on_jog_released)

    def bind_joint_validation(self):
        for i in range(1, 7):
            getattr(self, f"lineEdit_QT{i}").editingFinished.connect(
                lambda idx=i: self.validate_qtarget_input(idx))

    def validate_qtarget_input(self, index: int) -> None:
        line_edit = getattr(self, f"lineEdit_QT{index}")
        if line_edit.isReadOnly():
            return
        self.get_valid_qtarget_degree(index, commit=True)

    def get_actual_q_degree(self, index: int) -> float:
        actual_edit = getattr(self, f"lineEdit_QA{index}")
        actual_text = actual_edit.text().strip()
        try:
            return float(actual_text)
        except ValueError:
            return 0.0

    def get_valid_qtarget_degree(self, index: int, commit: bool = False) -> float:
        target_edit = getattr(self, f"lineEdit_QT{index}")
        actual_value = self.get_actual_q_degree(index)
        actual_text = f"{actual_value:.3f}"

        target_text = target_edit.text().strip()
        try:
            target_value = float(target_text)
        except ValueError:
            if commit:
                target_edit.setText(actual_text)
            return actual_value

        if not (-360.0 <= target_value <= 360.0):
            if commit:
                target_edit.setText(actual_text)
            return actual_value

        if commit:
            target_edit.setText(f"{target_value:.3f}")

        return target_value

    def set_joint_targets_readonly(self, flag: bool) -> None:
        for i in range(6):
            line_edit = getattr(self, f"lineEdit_QT{i + 1}")
            line_edit.setReadOnly(flag)

    def closeEvent(self, event):
        if self.defer_until_control_stopped(self.close):
            event.ignore()
            return
        for timer in (self.status_timer, self.robot_view_timer, self.jog_timer,
                      self.udp_control_timer, self.camera_timer, self.collection_timer):
            timer.stop()
        try:
            self.disconnect_robot()
        except (RuntimeError, OSError, RTDEException, URTcpError) as exc:
            self.append_message(f'关闭取消，需先确认机器人停止：{exc}')
            self.status_timer.start(100)
            self.robot_view_timer.start(10)
            self.camera_timer.start(50)
            if self.collector.episode_active:
                self.collection_timer.start(round(1000 / DATA_COLLECT_FREQ))
            event.ignore()
            return
        self._impedance_timer.stop()
        self.trajectory_window.hide()
        self.trajectory_window.deleteLater()
        if self.impedance_tuning_window is not None:
            self.impedance_tuning_window._wait_report()
            self.impedance_tuning_window.hide()
            self.impedance_tuning_window.deleteLater()
        if self.teleop_impedance_window is not None:
            self.teleop_impedance_window.hide()
            self.teleop_impedance_window.visualizer.close()
            self.teleop_impedance_window.deleteLater()
        if self.impedance_window is not None:
            self.impedance_window.hide()
            self.impedance_window.deleteLater()
        self._udp_auxiliary_stop.set()
        self._udp_auxiliary_thread.join()
        self.udp_client.stop()
        for camera in (self.camera_1, self.camera_2):
            if camera is not None:
                camera.close()
        self.collector.close()
        self.robot_visualizer.close()
        event.accept()


if __name__ == '__main__':
    configure_high_dpi()
    app = QApplication(sys.argv)
    window = MainWindow()
    window.show()
    sys.exit(app.exec_())
