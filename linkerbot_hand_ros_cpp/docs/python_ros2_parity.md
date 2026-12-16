# ROS 2 v3 接口与 C++ SDK 支持范围

C++ 驱动与 Python 驱动使用同一套 `linkerbot_hand_msgs` 3.x 定义。未配置时只提供 `~/can_configuration` 业务服务。
配置后按机型创建管理服务和状态发布者，激活后才接受请求和订阅控制命令。
停用时停止轮询并保留 SDK 连接，清理时关闭连接并销毁本次配置创建的 ROS 接口。
默认节点名为 `/linkerbot_hand`，下文的 `~` 表示节点私有命名空间。

## 从 2.x 迁移

| 使用场景 | 3.x 接口与处理方式 |
| --- | --- |
| 识别设备、获取关节顺序 | 订阅 `~/device_info` 获取身份。应用通过 `HandCommandClient.model`、`joint_names` 和 `is_ready()` 获取控制信息 |
| 获取角度和实测数据 | 读取 `header.stamp`、`unit`、`raw`。需要百分比或物理单位时在消费端显式换算 |
| 配置加速度、运动时间、限位补偿和控制增益 | 调用对应的 `~/set_*` 服务，用返回的 `command_id` 跟踪异步结果 |
| 读取配置 | 调用对应的 `~/get_*` 服务。先检查 `success`，再读取响应顶层的数组、单位和时间戳 |
| 读取触觉 | 先调用 `~/get_sensor_info` 确认传感器顺序、布局和字段，再订阅对应的 `~/state/force_*` |
| 监控故障 | 查看 `/diagnostics` 中当前节点的故障项。使用 `faults_hz` 设置采样频率 |
| 测量命令延迟 | 启用 `publish_command_history` 和 `diagnostics_verbose`。默认配置下 `transitions` 为空 |

## 命令和回执

| 话题 | 消息类型 | 说明 |
| --- | --- | --- |
| `~/command/angles` | `HandJointCommand` | `representation` 指定百分比或协议原值，`values` 按关节顺序排列 |
| `~/command/speeds`、`~/command/current_limits` | `HandRawCommand` | 配置速度、电流上限 |
| `~/command/torques_limits`、`~/command/torques` | `HandRawCommand` | 转矩限制、协议输出或模式原值，含义随型号变化 |
| `~/command/status` | `HandCommandStatusBatch` | 遍历 `statuses`，检查每条命令的当前阶段和可选阶段历史 |

五种连续命令使用 best effort、深度 1。不同发布者应使用不同的非零 `client_id`，
通过 `(client_id, user_sequence)` 关联回执。SDK 接纳前拒绝的话题命令返回
`FAILED` 和 `command_id=0`。服务命令的 `client_id` 为 0，通过 `command_id` 关联。
`ACK_UNSUPPORTED` 设备的成功终态为 `DISPATCHED`，支持协议确认的命令还需等待
`ACKNOWLEDGED`。机械到位需要独立检查反馈。

## 28 个业务服务

下表省略各服务名的 `~/` 前缀。命令服务返回 `accepted`，其余服务返回 `success`。
除 `ConfigureCAN` 外，失败时按 `error_code` 分类。

| 类型 | 服务名 | C++ 行为 |
| --- | --- | --- |
| `SetRawValues` | `set_accelerations`、`set_motion_times`、`set_limit_compensations` | 提交原值配置，异步获取结果 |
| `SetRawValues` | `set_stall_detection_times`、`set_stall_thresholds`、`set_stall_hold_currents` | 提交堵转保护配置 |
| `SetRawValues` | `set_position_kp`、`set_position_kd`、`set_torque_kd` | 提交控制增益 |
| `GetRawValues` | `get_configured_speeds`、`get_configured_accelerations`、`get_motion_times` | 按 SDK 的读取方式查询或返回对应缓存 |
| `GetRawValues` | `get_current_limits`、`get_torques_limits`、`get_limit_compensations` | 返回配置原值，时间戳保留原样本采集时间 |
| `GetRawValues` | `get_position_kp`、`get_position_kd`、`get_torque_kd` | 按需读取控制增益 |
| `SubmitCommand` | `clear_faults`、`enable`、`disable`、`calibrate`、`save_parameters` | 提交对应 SDK 操作，请求体为 `{}` |
| `GetDeviceInfo` | `get_device_info` | 主动读取设备身份和支持的版本信息 |
| `GetStallProtection` | `get_stall_protection` | 在同一超时预算内读取支持的堵转配置，返回各数组、单位和最早采样时间 |
| `GetSensorInfo` | `get_sensor_info` | 使用 SDK 能力和当前连接已知的触觉描述，返回 `connection_generation` 和 `sensors`。描述尚未就绪时可返回 `device_not_ready` |
| `ConfigureCAN` | `can_configuration` | 读取 HOP 设备配置。写入与保存前核验序列号，切换后重新核验身份。失败原因见 `message` |
| `Recover` | `recover` | 重新校验身份并恢复轮询。与读取服务一样，需在 `shutdown_timeout_s` 内预留至少 50 ms 和请求时长 10% 中的较大值 |

## 状态、布局和诊断

| 话题 | 消息类型 | 数据语义 |
| --- | --- | --- |
| `~/state/angles` | `HandJointState` | SDK 角度原值。按 `HandCommandClient.joint_names` 解释数组 |
| `~/joint_states` | `sensor_msgs/msg/JointState` | 启动时设置 `publish_joint_states=true` 才启用。仅填采集时间和原始 `position`，消费者需自行换算为弧度 |
| `~/state/measured_speeds`、`~/state/currents`、`~/state/torques`、`~/state/temperatures`、`~/state/voltages` | `HandStateTelemetry` | 各通道的采样时间、单位和原值，未知单位留空 |
| `~/state/force_<字段>` | `HandForceField` | 按传感器顺序读取 `sensors[i].raw` 和 `units[i]`。空数组表示无样本，NaN 表示无效点 |
| `~/state/stall_protection` | `HandStallProtectionState` | `detection_times`、`thresholds`、`hold_currents` 及各自单位。缺失项为空数组 |
| `~/device_info` | `HandDeviceInfo` | 设备身份，版本字段只含 `text`，未知字符串为空 |
| `~/_internal/description` | `HandDeviceDescription` | 客户端和 Web 内部使用的关节范围、命令、数据流和传感器布局 |
| `/diagnostics` | `diagnostic_msgs/msg/DiagnosticArray` | 连接、故障和健康信息。SDK 未提供的指标保留未知值 |
| `~/interface_support` | `diagnostic_msgs/msg/DiagnosticArray` | C++ 额外提供的接口支持清单，按当前设备和 SDK 判断可用性 |

驱动用 SDK 单调时钟计算样本年龄，再从节点当前 ROS 时间减去这段时长得到采集时间。
仿真时钟暂停或跳变时，该估算可能与采集时刻的仿真时间不同。

触觉字段按设备能力动态创建或撤销。SDK 可提供 `fn`、`fns`、`ft`、`fts`、
`fd`、`fds`、`px`。通用 `force_hz` 和显式字段频率同时设置时取适用的较大值。
`xyz`、`xs`、`ys`、`zs`、`t`、`x`、`y`、`z` 暂无 C++ 数据源，频率只接受 0。
L20 的 C++ SDK 只声明固定的 `fn` 布局，配置阶段先标记为未发现。Python 还可由设备描述获取 `fns`。

## 协议和机型差异

| 配置 | 验证范围和限制 |
| --- | --- |
| L6、O6 经典协议，L20Lite、L20、L30 | 使用 SDK 的 Python 兼容运行策略。按设备声明和实测能力开放命令、服务与反馈。L20Lite 堵转配置只有命令反馈，无主动读取服务 |
| O30 | 使用 HOP CAN FD 和紧凑 V25 布局。按 Python 配置排除加速度、转矩限制、运动时间、堵转阈值等不适用的对象。故障位解码要求协议版本 0.0.4。触觉批量读取保持开启 |
| L6、O6 HOP | 手工配置 `protocol=hop`，可指定 `hop_request_id`。O6 支持 `hop_transport=can` 或 `can_fd`，L6 仅支持 CAN FD。六轴 HOP 使用原生轮询，角度仅支持主动查询。两者都缺实测速度、电压、转矩流和转矩上限、运动时间部分接口 |
| L6 HOP | 还缺加速度、位置增益和堵转保护接口。SDK 的角度原值范围为 0..65535，Python 为 0..255，不能直接复用原值目标。请按实际设备描述换算 |
| O20、直接 RS485 | 当前 C++ SDK 无对应的完整设备后端，需使用 Python 驱动 |

`~/can_configuration` 支持 HOP L6、O6 和 O30 的配置读取和校验。设备身份不完整或不匹配时拒绝写入。
手动指定的 O6 HOP 使用支持 FD 的 SocketCAN 或 MiniCANFD 时可切换经典 CAN 与 CAN FD。
不支持更改 BRS。保存时等待确认，丢失确认不会自动重发写入。

`transaction_timeout_s=0` 使用 SDK 默认响应窗口。默认角度策略为 `adaptive`。
`angle_echo_test` 在激活后手动开启，测试期间拒绝外部命令和管理服务，时钟回跳、连接丢失、
续租超时或停用都会停止回传。详细诊断包含各轮询通道、触觉频率和回传测试状态。
SDK 未提供总线错误计数和估算利用率，诊断中标记为 `none`。

## 验证边界

[构建和验证说明](../README.md#验证)中的离线测试使用内存传输、真实 SDK 和无硬件 ROS 节点。
接口测试从 Python ROS 2 源码提取话题、服务、参数和客户端签名，在独立的 C++ 驱动环境中检查。
各型号机械动作、适配器连接、断线恢复、实际触觉数据及 Web 联动仍需真机验证。
