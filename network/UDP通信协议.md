# DMArm ↔ UR 从端 UDP 通信协议

当前主→从保持 **命令 v3、159 B**，从→主使用 **反馈 v5、648 B**。新增对应采用的主端原始目标位置、速度及独立来源身份。本次只调整反馈协议；主端发送字段、布局、版本、CRC 算法及命令准入不变。主端需要更新反馈解码，不要将发送版本随反馈一起改为 5。

所有偏移从完整 UDP 数据报第 0 字节开始，六轴顺序为 J1～J6。

## 1. 端点与发送周期

| 角色 | 绑定地址 | 对端地址 | 发布周期 |
| --- | --- | --- | --- |
| DMArm 主端 | `192.168.1.5:6005` | `192.168.1.14:5005` | 5 ms |
| UR 从端 | `192.168.1.14:5005` | `192.168.1.5:6005` | 5 ms（200 Hz） |

配置见 [udp_settings.py](udp_settings.py)，支持 `UR_UDP_LOCAL_IP`、`UR_UDP_LOCAL_PORT`、`UR_UDP_REMOTE_IP`、`UR_UDP_REMOTE_PORT` 环境变量覆盖。发送和接收共用已绑定 socket。两端独立接收并按本地周期发送，无需先收到对端首帧。

UR 主程序由独立 `UDPCommunication` 进程运行收发、200 Hz 反馈定时器和遥操作目标适配器。目标和阻抗后端反馈直接经共享内存交换，界面只参与启停与显示；进程拆分不改变线上协议、命令准入、来源身份或字段采样时间。

## 2. 通用编码与校验

每个 UDP 数据报恰好包含一帧，所有多字节数大端、无填充。Python struct 中 `B=uint8`、`Q=uint64`、`d=IEEE 754 float64`。

- 帧头：`55 AA 55 AA`。
- 帧尾：`0D 0A 0D 0A`。
- CRC32：`zlib.crc32(packet[4:-8]) & 0xFFFFFFFF`，结果为大端 uint32；不覆盖帧头、CRC 自身和帧尾。
- `kind=0` 正常业务，`kind=1` 仅测网络；两端 kind 必须相同。
- 会话、序号、微秒时刻均为整数；不能转为浮点数后再保存或回传。

| 方向 | 帧内布局 | 总长度 |
| --- | --- | ---: |
| 主→从 | 帧头 + 命令业务 `>6dB3d6d` + 扩展 `>BB3Q` + CRC + 帧尾 | 159 B |
| 从→主 | 帧头 + 元数据 `>4B16Q` + 数值 `>6d6d6d6d6d6d6d6d6d6d3d` + CRC + 帧尾 | 648 B |

## 3. 主→从：命令 v3，保持不变

| 偏移 | 字节数 | 字段 | 类型 | 含义 |
| ---: | ---: | --- | --- | --- |
| 0 | 4 | 帧头 | bytes | 固定值 |
| 4 | 48 | `q_arm` | 6d | 六轴目标关节角，rad |
| 52 | 1 | `mode` | B | 控制模式 |
| 53 | 24 | `q_gripper` | 3d | 三个原有夹爪命令字段 |
| 77 | 48 | `qd_arm` | 6d | 六轴目标关节速度，rad/s |
| 125 | 1 | `version` | B | **3** |
| 126 | 1 | `kind` | B | 0 正常；1 仅测网络 |
| 127 | 8 | `master_session` | Q | 非零主端发送会话 |
| 135 | 8 | `cmd_seq` | Q | 会话内从 1 递增 |
| 143 | 8 | `t1_us` | Q | 主端临近发送的单调微秒时刻 |
| 151 | 4 | CRC32 | uint32 | 覆盖 `packet[4:151]` |
| 155 | 4 | 帧尾 | bytes | 固定值 |

`mode` 枚举：`0=OFF`、`1=JOINT_TRACK`、`2=JOINT_DELTA`、`3=TCP_DELTA`、`4=TCP_VEL`。枚举存在不代表运动路径已启用；当前关节跟随消费 `JOINT_TRACK`，仍受从端使能和既有控制约束管理。

正常命令所有业务浮点量必须为有限数。诊断命令的 121 字节业务载荷全部为零。

## 4. 从→主：反馈 v5

字段按通信与测时、采用来源身份、采样时间、实际运动状态、控制参考、源目标、三类力矩、夹爪排列。原来固定为 OFF 的反馈 `mode` 删除，使用 `reference_source` 和 `teleop_state` 表达来源与跟随状态。

### 4.1 元数据：132 B

| 偏移 | 字节数 | 字段 | 含义 |
| ---: | ---: | --- | --- |
| 0 | 4 | 帧头 | 固定值 |
| 4 | 1 | `version` | **5**，仅反馈方向使用 |
| 5 | 1 | `kind` | 0 正常；1 仅测网络 |
| 6 | 1 | `reference_source` | 0 无有效参考；1 机器人 RTDE target；2 阻抗参考模型 |
| 7 | 1 | `teleop_state` | 0 未遥操作跟随；1 普通 UDP 跟随；2 阻抗遥操作 |
| 8 | 8 | `slave_session` | 非零从端发送会话 |
| 16 | 8 | `fb_seq` | 会话内反馈序号，从 1 递增 |
| 24 | 8 | `echo_master_session` | 被回显命令所属主端会话 |
| 32 | 8 | `echo_cmd_seq` | 被回显命令序号 |
| 40 | 8 | `echo_t1_us` | 被回显命令携带的 t1_us |
| 48 | 8 | `t2_us` | 从端收到该命令的时刻 |
| 56 | 8 | `t3_us` | 从端临近发送本反馈帧的时刻 |
| 64 | 8 | `applied_master_session` | 最近 PC 成功提交目标所属主端会话 |
| 72 | 8 | `applied_cmd_seq` | 最近 PC 成功提交目标的命令序号 |
| 80 | 8 | `t_apply_us` | 对应的 PC 控制接口提交时刻 |
| 88 | 8 | `source_master_session` | 本控制快照对应主端原始目标的会话 |
| 96 | 8 | `source_cmd_seq` | 本控制快照对应主端原始目标的命令序号 |
| 104 | 8 | `t_state_us` | 实际位置、速度、raw 力矩同一 RTDE 帧的 PC 更新时间 |
| 112 | 8 | `t_control_us` | 参考位置、参考速度、阻抗命令力矩同一控制页的 PC 更新时间 |
| 120 | 8 | `t_tau_measured_us` | 补偿实测力矩原 PC 更新时间 |
| 128 | 8 | `t_ddq_us` | 加速度原 PC 更新时间 |

前四项为 B，其余十六项为 Q。`reference_source` 只说明参考量来源，不是机器人上电、使能或安全状态；文件轨迹阻抗可为 `reference_source=2`、`teleop_state=0`。

### 4.2 数值：504 B

| 偏移 | 字节数 | 字段 | 单位/含义 | 对应时间 |
| ---: | ---: | --- | --- | --- |
| 136 | 48 | `q_actual` | 六轴实际关节角，rad | `t_state_us` |
| 184 | 48 | `qd_actual` | 六轴实际速度，rad/s | `t_state_us` |
| 232 | 48 | `qdd_actual` | 六轴实际加速度，rad/s² | `t_ddq_us` |
| 280 | 48 | `q_ref` | 当前有效参考位置，rad | `t_control_us` |
| 328 | 48 | `qd_ref` | 当前有效参考速度，rad/s | `t_control_us` |
| 376 | 48 | `q_source` | 已采用源目标位置（主端或文件轨迹），rad | `source_*` 与 `t_control_us` |
| 424 | 48 | `qd_source` | 同一源目标速度（主端原值或文件播放速度），rad/s | `source_*` 与 `t_control_us` |
| 472 | 48 | `tau_cmd` | 六轴阻抗命令力矩，N·m | `t_control_us` |
| 520 | 48 | `tau_measured` | 六轴补偿实测力矩，N·m | `t_tau_measured_us` |
| 568 | 48 | `tau_raw` | 六轴 `actual_current_as_torque`，N·m | `t_state_us` |
| 616 | 8 | `gripper[0]` | 夹爪开度，0 闭合、1 张开 | 无独立采样时刻 |
| 624 | 8 | `gripper[1]` | 夹爪设备原始电流值，未换算为 A | 无独立采样时刻 |
| 632 | 8 | `gripper[2]` | 夹爪设备原始位置值 | 无独立采样时刻 |
| 640 | 4 | CRC32 | 覆盖 `packet[4:640]` | — |
| 644 | 4 | 帧尾 | 固定值 | — |

所有关节数组均为 6d，夹爪为 3d。缺测值为 NaN；整组无有效样本时对应时间为 0。不同物理含义的力矩不能互相补位。

### 4.3 参考量与力矩的准确含义

- **阻抗参考**：`q_ref/qd_ref` 为机器人脚本当前参考模型的输出，与 `tau_cmd` 取自同一份冻结控制页。它们不是主端原始命令，也不是 PC 最近一次提交的源目标；参考模型可能仍在追赶主端目标。
- **普通控制参考**：`q_ref/qd_ref` 直接取同一 RTDE 帧的 `target_q/target_qd`，与该帧实际位置、速度、raw 力矩一起更新，所以 `t_control_us=t_state_us`。普通控制不提供同语义的阻抗命令力矩，`tau_cmd` 为 NaN。
- **命令力矩 `tau_cmd`**：限幅及变化率限制后的阻抗控制输出；未提供新鲜控制页、停止等情况下为 NaN，不冒充实测值。
- **补偿实测力矩 `tau_measured`**：阻抗脚本 `get_joint_torques()` 的既有测量缓存；普通控制复用既有补偿力矩读取器。没有来源或样本过期时为 NaN。
- **原始力矩 `tau_raw`**：RTDE 的 `actual_current_as_torque`，为实际电流换算的关节力矩，保留重力、摩擦等分量。与补偿实测力矩、命令力矩分别发送，不做滤波、死区或替换。
- **加速度 `qdd_actual`**：既有阻抗脚本 `get_actual_joint_accelerations()` 测量页；非阻抗、停止或样本过期时为 NaN。

`q_source/qd_source` 保存控制快照对应的源目标：遥操作取主端原始业务值，阻抗文件轨迹取实际播放的文件目标位置和源速度。源速度尚未经过控制输入限幅或参考模型处理；文件速度沿用播放模式及时间倍率换算，渐入保持阶段沿用播放源的零速度。两组六轴值与来源身份成对冻结，不从最近回显推测。持续保持或追赶同一目标时沿用同一来源和值。

- 阻抗 `reference_source=2`：成功提交 RTDE 输入时按本地 reference_seq 保存主端原始目标或文件播放目标；收到控制页后，以该页 `adopted_reference_seq` 查回目标，再与同页 q_ref/qd_ref/tau_cmd 一起交付。因此主端已发送或 PC 已提交但机器人尚未采用的新目标，不会提前覆盖该页的源目标。采用身份来自机器人冻结页，`t_control_us` 仍是 PC 首次观察此页的时刻。
- 普通 `reference_source=1`：servoJ 成功返回才记录来源；按标准 RTDE 帧的 PC 接收时刻，选取不晚于该时刻的最近成功提交。普通控制接口没有主端命令采纳回报，因此这是 **PC 提交边界关联**，不能证明该 RTDE target_q/target_qd 已在机器人内采用此命令。最近提交晚于该帧时不会向前套用；关联历史覆盖 500 ms 状态有效期并保留之前最后一个保持目标。
- 阻抗文件轨迹：`q_source/qd_source` 与该采纳序号的 `reference.csv.q_source/qd_source_raw` 一致；`source_master_session/source_cmd_seq` 均为 0，不将文件序号伪装成主端命令序号。`reference_source=2`、`teleop_state=0`，实际 UDP 反馈与日志使用同一字段值。
- 其他无源目标的本地控制、尚无采用、无法关联或控制快照缺测时，两个 source 身份字段为 0，q_source/qd_source 为 NaN。

`applied_*` 继续表示最近 PC 提交事件，可能比当前控制页的 `source_*` 更新。遥操作时主端应使用 `source_*` 识别原始目标，而非 echo 或 applied 身份；文件轨迹的两个 source 身份字段不提供目标编号。即使源目标不变，参考模型仍可连续更新 q_ref/qd_ref。

## 5. 为什么保留四组时间，而不是全部共用一个时间

一起读取缓存或一起发送，不等于同时采样。当前实现已经将同源数据合并时间：

| 组 | 数据及实际边界 | 共用时间 |
| --- | --- | --- |
| 实际状态组 | 同一 RTDE 帧的 actual_q、actual_qd、actual_current_as_torque | `t_state_us` |
| 控制参考组 | 同一冻结阻抗控制页的 q_ref、qd_ref、tau_cmd；普通控制为同一 RTDE 帧的 target_q/target_qd | `t_control_us` |
| 补偿实测力矩组 | 首次解码新力矩页，或普通补偿接口返回 | `t_tau_measured_us` |
| 加速度组 | 首次解码新加速度页 | `t_ddq_us` |

阻抗控制页名义约 200 Hz；标准 RTDE 状态按 500 Hz 接收；补偿力矩和加速度交替发布，名义各约 250 Hz。各页的观察时刻独立。普通控制参考组与实际状态组已可共用相同的时间值，但阻抗参考页不能伪装成同一标准 RTDE 样本。

因此新增 raw 力矩与参考位置/速度后，仍只使用 **四个采样时间字段**，没有为每个新增量单独增加时间戳。将四组时间全部改成发送时刻会丢失真实样本年龄，造成表面同步。若将来要求所有数据严格同周期，需另行设计机器人侧同步采样、寄存器承载和提交协议，不能仅在 PC 上改写缓存时间。

所有 PC 时间使用 `time.monotonic_ns() // 1000`。重复发送缓存时沿用原时间；这些边界不是网卡硬件时间或机器人内部采样时间，不承诺硬件同时采样。夹爪仍为异步附带状态，没有可用于严格时序辨识的独立时间。

## 6. 会话、模式与测时

- 会话 ID 非零；发送方重启发布时生成新 ID，序号从 1 递增。每个方向独立维护。
- 主端先启动时，从端可自动接入任意首见序号，无需人工输入 ID。
- 新主端会话清除旧目标、回显和采用快照；退役会话迟到帧、重复/乱序帧不更新运动目标或有效新命令年龄。
- 四个回显字段必须来自同一条有效新命令；尚无命令或断流清除回显时四项全零。同一命令可以被多个不同 fb_seq 回显。
- 从端通信层超过 250 ms 无有效新帧会报告断流，实际报告受轮询调度影响；网络错误或断流会请求下一周期更换从端发布会话。通信恢复不自动恢复运动。
- 同步切换的是 kind，不要求双向使用相同 version：当前命令 version=3，反馈 version=5。
- 仅测网络反馈中 `reference_source`、`teleop_state`、三个采用字段、两个 source 身份、四个采样时间、全部 504 字节数值区都为零；通信身份、回显、t3 正常工作。诊断帧不进入运动路径。
- 退役集合在当前客户端实例内保留；随机 ID 无法证明从未见过的历史会话的真实先后，不属于重放认证。

`t2_us` 紧跟从端 `recvfrom` 返回；`t3_us` 在反馈快照冻结后、临近发送时取得，之后完成元数据编码和 CRC。主端 `t4_us` 紧跟反馈 socket 接收返回，仅记在主端。

```text
命令到回显耗时       = t4_us − echo_t1_us
从端驻留时间         = t3_us − t2_us
应用层双向传输耗时   = (t4_us − echo_t1_us) − (t3_us − t2_us)
```

只对当前主端会话、有效非零回显计算。绝对单向时延仍需独立时钟同步；应用层双向指标包含 PC socket 和调度开销，不等于交换机硬件延迟。

按发送会话核对命令/反馈序号。首见序号前的空白不能直接判为丢包；尾部缺失需发送端最终序号和发送结果。sendto 成功不等于对端收到，重复回显也不等于反馈重复。

## 7. 主端反馈解码及升级要点

主端命令编码保持原样，只修改反馈接收端：校验 648 B、version=5、头尾及 CRC，然后按以下布局解析。

```python
# 元数据在前，共 132 字节。
(version, kind, reference_source, teleop_state,
 slave_session, fb_seq, echo_master_session, echo_cmd_seq, echo_t1_us,
 t2_us, t3_us, applied_master_session, applied_cmd_seq, t_apply_us,
 source_master_session, source_cmd_seq, t_state_us, t_control_us, t_tau_measured_us, t_ddq_us
) = struct.unpack('>4B16Q', packet[4:136])

# 数值共 63 个 float64，其中前 60 个为十组六轴量。
values = struct.unpack('>63d', packet[136:640])
q_actual, qd_actual, qdd_actual = values[0:6], values[6:12], values[12:18]
q_ref, qd_ref = values[18:24], values[24:30]
q_source, qd_source = values[30:36], values[36:42]
tau_cmd, tau_measured, tau_raw = values[42:48], values[48:54], values[54:60]
gripper = values[60:63]
```

旧反馈 `tau_arm` 的随模式变化语义取消；主端应显式选择上述三类力矩。旧 `t_qdq_us/t_tau_us` 改为按来源分组的 `t_state_us/t_control_us`。旧 `mode` 删除；不再按原 v3 偏移解码。普通反馈 NaN 表示缺测，不应据此否认帧结构和会话有效性。

## 8. 离线人工核对样例

诊断命令业务全零，扩展 `(3,1,1,1,1000000)`：159 B，CRC32 **EE240C71**，与上一版命令完全一致。

诊断反馈 504 字节数值区全零，元数据按 `>4B16Q`：

```text
(5, 1, 0, 0,
 2, 1, 1, 1, 1000000, 2000000, 2000500,
 0, 0, 0, 0, 0, 0, 0, 0, 0)
```

反馈 648 B，CRC32 **C8089880**。主端在 t4=1001500 µs 收到时，命令到回显 1500 µs、从端驻留 500 µs、扣除驻留后 1000 µs。

## 9. 工程入口与验证边界

- 正常入口：[main.py](../main.py)。阻抗遥操作和阻抗文件轨迹自动在各轮目录保存 `udp_feedback.csv`，按原有 200 Hz 节拍逐次记录实际发送尝试，主端离线也保存。全部 v5 字段从实际报文解码为独立数值列，`success/error` 区分发送结果；`send_done_us` 为调用返回后的本机单调微秒时间。普通运行不记录此表，不新增逐包接收记录。
- 无驱动诊断：[udp_diagnostic.py](../tools/diagnostics/udp_diagnostic.py)。PyCharm 按模块 `tools.diagnostics.udp_diagnostic` 运行，默认 network/120 秒；先退出占用同一端口的主程序。主端发 v3/kind=1，收 v5/kind=1。
- 独立诊断才写 `logs/udp/`；元数据分别记录 `command_version=3`、`feedback_version=5`。发送事件的 `metadata` 数组按 `>4B16Q` 保存，`payload_hex` 为实际线上数值区。原控制日志按各自流程保留。阻抗反馈日志的字段和离线读取方法见 [UDP 发送反馈](../logs/日志字段说明.md#udp-发送反馈)。
- 编解码与冻结快照：[URUdpClient.py](../UR_Utils/URUdpClient.py) 的 `UDPFeedback`、`pack`、`queue_send_to`。
- 普通状态组：[URRTDETorqueClient.py](../UR_Utils/URRTDETorqueClient.py) 一次订阅六个字段，500 Hz，只读；界面显示开关不关闭 UDP 状态订阅。500 ms 未更新或读取失败时样本不可用。
- 阻抗状态与参考：[URImpedanceController.py](../UR_Utils/URImpedanceController.py) 复用标准 RTDE 帧和已有冻结控制页；[impedance_process.py](../UR_Utils/impedance_process.py) 统一检查来源新鲜度并交付 IPC 快照。没有改变控制律、驱动节拍或机器人脚本采样布局。
- 反馈选择：[URRTDEController.py](../UR_Utils/URRTDEController.py) 的 `get_udp_feedback`、`main.py::_queue_udp_feedback`。每个字段与其来源时间成对复制，入发送队列前冻结。

主端升级后先做无驱动两分钟静止对测，再按原操作流程核对正常状态与参考变化。离线格式核对不能替代实机采样和主端解码联调。

v5 新增的两组原始目标使用控制快照已有时间，不增加采样时间戳。新增身份字段负责区分连续同值命令与跨会话目标；主端发送仍使用原 v3 布局。

本轮完成 85 个 Python 文件 AST 静态检查、修改模块编译和项目环境模块导入。主端命令编码、解码和准入函数与修改前 AST 一致。离线人工解码用 source_seq=10、echo/applied_seq=11 区分来源、回显和最近提交，核对了两组六轴原始目标、缺测 NaN、诊断全零、uint64 身份及 CRC；样例见 [offline_decode.json](../results/udp_feedback_v5_20261205/offline_decode.json)、[normal_frame.hex](../results/udp_feedback_v5_20261205/normal_frame.hex)、[diagnostic_frame.hex](../results/udp_feedback_v5_20261205/diagnostic_frame.hex)。这些是人工构造的离线样例，本次未连接机器人或启动网络联调，未运行回归测试。
