# ROS 2 v3 接口与 C++ SDK 支持范围

C++ 驱动与 Python 驱动使用同一套 `linkerbot_hand_msgs` 3.x 定义。C++ 驱动在未激活时
也会创建业务服务和命令订阅，便于检查 ROS 图。实际调用前请检查生命周期状态和设备能力。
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
| `ConfigureCAN` | `can_configuration` | 当前 C++ SDK 未提供设备侧 CAN 配置接口。所有请求均返回 `success=false`，`message` 含 `unsupported_operation` |
| `Recover` | `recover` | 重新校验身份并恢复轮询。请求的 `timeout_s` 至少等于 `shutdown_timeout_s` |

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

C++ 驱动声明 15 个触觉字段话题。当前 SDK 可按型号提供 `fn`、`fns`、`ft`、`fts`、
`fd`、`fds`、`px`。另外八个字段 `xyz`、`xs`、`ys`、`zs`、`t`、`x`、`y`、`z`
缺少 SDK 数据源，相应的 `force_<字段>_hz` 只接受 0。对于没有可用样本的通道，
驱动不生成占位数据。`force_hz` 与 `force_fn_hz` 或 `force_fns_hz` 不能同时为正。

## 启动与 SDK 限制

- 单手驱动使用 `hand.launch.py`。开启 `discover:=true` 后，激活时只接受唯一匹配的设备。
  多手驱动使用 `multi_hand.launch.py`，支持发现、保存部署配置和重新绑定。每个物理通道连接一只手。
- C++ SDK 0.3 支持 L6、O6、L20Lite、L20、L30 和 O30。O20 缺少 C++ 后端。
  O30 仅在协议版本确认为 0.0.4 时解码故障位。
- `angle_feedback` 只支持 `query_only`。`transaction_timeout_s` 必须为正数。
  `protocol` 和 `hop_transport` 保持空字符串，`hop_request_id=-1`、`hop_brs=false`、
  `o30_tactile_batch_reads=true` 只保留默认配置，SDK 未提供这些覆盖选项。
- `mailbox_capacity` 和 `route_queue_capacity` 只接受默认值 256。
  `recovery_timeout_s` 只接受 2.0。SDK 恢复使用 `shutdown_timeout_s`。
- `linkerbot_hand_ros_cpp.client.HandCommandClient`、`angle_command`、`angle_controller`、
  `state_monitor` 和 `frequency_benchmark` 仅依赖 ROS 及同包客户端代码。
  测频工具默认请求详细诊断和命令历史，缺少必需的 SDK 计数器时会报告无法验证。

## 验证边界

[构建和验证说明](../README.md#验证)中的离线测试使用内存传输、真实 SDK 和无硬件 ROS 节点。
接口测试从 Python ROS 2 源码提取话题、服务、参数和客户端签名，在独立的 C++ 驱动环境中检查。
各型号机械动作、适配器连接、断线恢复、实际触觉数据及 Web 联动仍需真机验证。
