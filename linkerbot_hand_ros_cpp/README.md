# Linkerbot Hand C++ ROS 2 驱动

`linkerbot_hand_ros_cpp` 使用 `rclcpp_lifecycle` 调用 C++17 Hand SDK，与 Python ROS 2
驱动共用 `linkerbot_hand_msgs` 3.x。可用功能取决于 C++ SDK、型号及设备固件。
各话题、服务和参数的支持范围见 [接口对照](docs/python_ros2_parity.md)。

从 2.x 升级时，在新终端中只加载对应的 ROS 发行版。使用新的构建和安装目录，
重新构建消息包、驱动及所有下游节点，确保驱动和客户端加载同一套 3.x 消息定义。

## 构建

以下示例使用 Ubuntu 24.04 和 ROS 2 Jazzy。将三个仓库放在同一目录下。

```text
sdk-build/
├── linkerbot-hand-cpp-sdk/
├── linkerbot-transport-cpp/
└── linkerbot-hand-ros2-sdk/
```

在 ROS 仓库根目录执行下列命令。构建完成后会生成 `install/cpp-v3/setup.bash`。

```bash
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths linkerbot_hand_msgs linkerbot_hand_ros_cpp \
  --ignore-src -y --rosdistro "$ROS_DISTRO"

CMAKE_BUILD_PARALLEL_LEVEL=4 colcon --log-base log/cpp-v3 build \
  --base-paths linkerbot_hand_msgs linkerbot_hand_ros_cpp \
  --packages-up-to linkerbot_hand_ros_cpp \
  --build-base build/cpp-v3 --install-base install/cpp-v3 \
  --cmake-args \
    -DLINKERBOT_HAND_SOURCE_DIR="$(realpath ../linkerbot-hand-cpp-sdk)" \
    -DLINKERBOT_COMM_SOURCE_DIR="$(realpath ../linkerbot-transport-cpp)" \
    -DPython3_EXECUTABLE=/usr/bin/python3 -DCMAKE_BUILD_TYPE=Release
source install/cpp-v3/setup.bash
ros2 interface show linkerbot_hand_msgs/msg/HandJointState
ros2 pkg prefix linkerbot_hand_ros_cpp
```

也可使用已安装的 C++ SDK 0.3.x。将 SDK 安装前缀加入 `CMAKE_PREFIX_PATH`，并将
`LINKERBOT_HAND_SOURCE_DIR` 置空。通信 SDK 导出的 CMake 包名是 `linkerbot-comm`。
本包不依赖 Python Hand SDK。ROS launch 及附带的纯 ROS 客户端工具使用系统 Python。
设备 I/O 和 ROS 驱动节点使用 C++。Humble 需要在对应环境另行验证。

## L30 角度控制

先根据设备要求配置 `can0` 的 CAN FD 和波特率。在每个终端从 ROS 仓库根目录加载环境。
只在第一个终端启动驱动。

```bash
source /opt/ros/jazzy/setup.bash
source install/cpp-v3/setup.bash

ros2 launch linkerbot_hand_ros_cpp hand.launch.py \
  model:=l30 side:=not_applicable channel:=can0
```

默认自动 configure、activate。启动和恢复不会重放运动目标，也不自动执行标定。
在另一终端查看设备身份、角度样本和接口支持情况。

```bash
ros2 topic echo --once --qos-durability transient_local /linkerbot_hand/device_info
ros2 topic echo --once --qos-reliability best_effort /linkerbot_hand/state/angles
ros2 topic echo --once --qos-durability transient_local /linkerbot_hand/interface_support
```

角度消息中的 `header.stamp` 表示采样时间，`raw` 保存协议原值，`unit` 为空表示单位未知。
通过 `HandCommandClient.joint_names` 查看当前关节顺序。L30 有 17 个关节。
**下例会移动设备。** 确认各关节目标及周围空间安全后，发送一次百分比目标。

```bash
ros2 run linkerbot_hand_ros_cpp angle_command \
  --values 50 50 50 50 50 50 50 50 50 50 50 50 50 50 50 50 50
```

默认 `--values` 接收 0 到 100 的百分比目标。加 `--raw` 使用协议原值。
命令状态仅表示协议进度，机械到位需结合当前连接的最新角度反馈判断。
还提供 `angle_controller`、`state_monitor`、`frequency_benchmark`，使用 `--help` 查看参数。
这些工具只收发 ROS 消息，不打开设备。Python 业务代码可使用
`linkerbot_hand_ros_cpp.client.HandCommandClient`。客户端自动订阅驱动内部描述，
根据关节顺序和控制范围检查输入。发送前用 `is_ready()` 确认驱动已激活。

## 生命周期与参数

若要手动控制生命周期，先停止之前的驱动，在一个终端启动节点。

```bash
ros2 launch linkerbot_hand_ros_cpp hand.launch.py \
  model:=l30 side:=not_applicable channel:=can0 autostart:=false
```

在另一个已加载环境的终端按需执行各次状态切换。

```bash
ros2 lifecycle set /linkerbot_hand configure
ros2 lifecycle set /linkerbot_hand activate
ros2 lifecycle set /linkerbot_hand deactivate
ros2 lifecycle set /linkerbot_hand cleanup
```

configure 创建配置，activate 打开设备并执行身份校验、初始化及轮询。
deactivate 停止接纳命令并关闭 SDK，cleanup 释放设备。手动 deactivate 后需显式激活。
未激活时，依赖设备的业务调用返回 `device_not_ready`。

启动参数支持 Python ROS2 的全部公开参数名，另保留 `channel`、`address`、
`host_address`、`command_timeout_s`、`angle_mapping_path` 等 C++ 参数。
使用 `ros2 launch linkerbot_hand_ros_cpp hand.launch.py --show-args` 查看入口。
`params_file` 可加载 YAML。显式 launch 参数覆盖 YAML。

采样频率、`publish_rate_hz`、`diagnostic_rate_hz` 可运行时更新，0 表示暂停对应项。
型号、端点、队列及 SDK 连接配置在 cleanup 后才能更改。`angle_feedback` 当前仅支持
`query_only`，其他策略明确拒绝。轮询非零范围为 `0.001..1000 Hz`，按 SDK 整数毫秒
周期向上取整。提高发布频率无法提高设备实际采样频率。

`publish_joint_states` 默认关闭。启动时设为 `true` 可在 `~/joint_states` 上获取
`sensor_msgs/msg/JointState`，其中 `position` 使用设备协议原值，按弧度处理前必须先转换。
`publish_command_history` 和 `diagnostics_verbose` 默认关闭，均可在运行时开启。

```bash
ros2 param set /linkerbot_hand current_hz 10.0
ros2 param set /linkerbot_hand faults_hz 1.0
ros2 param set /linkerbot_hand publish_command_history true
ros2 param set /linkerbot_hand diagnostics_verbose true
```

型号不支持的轮询会被拒绝。驱动支持 `auto_reconnect`、重连退避、恢复次数及重试间隔。
`protocol`、`hop_*`、`o30_tactile_batch_reads`、`recovery_timeout_s`、
`mailbox_capacity` 和 `route_queue_capacity` 只接受兼容默认值。

## 连接、发现与多手

手动连接支持 SocketCAN / SocketCAN FD、MiniCANFD，以及经典 CAN 的 PCAN。
兼容 Python ROS 的 `transport_json` 字段。`python_can` 表示配置格式，其可用子集映射到
C++ transport，不会导入 Python SDK。任意 Python 插件及未映射选项明确拒绝。

```bash
ros2 launch linkerbot_hand_ros_cpp hand.launch.py model:=l30 side:=not_applicable \
  transport_json:='{"backend":"socketcan","channel":"can0"}'

# 单手发现，在 activate 时执行扫描，必须唯一匹配
ros2 launch linkerbot_hand_ros_cpp hand.launch.py discover:=true channels:=can0

# 静态多手，示例默认 autostart=false，不连接设备
ros2 launch linkerbot_hand_ros_cpp multi_hand.launch.py

# 多手发现并保存部署配置（不会覆盖已有文件）
ros2 launch linkerbot_hand_ros_cpp multi_hand.launch.py \
  discover:=true channels:=can0,can1 output:=/tmp/hands.yaml

# 重新发现并按保存的身份和端点绑定
ros2 launch linkerbot_hand_ros_cpp multi_hand.launch.py config:=/tmp/hands.yaml
```

发现可通过 `discovery_config` 配置 SocketCAN、PCAN、SLCAN、MiniCANFD 的原生 SDK
后端，模板位于 [config](config)。部署文件使用 Python 相同的 schema/version。
多手各自有 namespace，全组 configure 成功后才逐一 activate，失败逆序回滚。
每个物理通道只连接一只手，同一设备只启动一套驱动。

## ROS 接口与报错

默认节点为 `/linkerbot_hand`。下文的 `~` 表示该节点的私有命名空间。连续命令和高频遥测
使用 best effort、深度 1。设备信息、内部描述和堵转配置使用 reliable、transient local、深度 1。
`~/command/status` 使用 reliable、深度 32。

- 连续命令保留角度、速度、电流上限、转矩限制和转矩输出五种话题。
  加速度、运动时间、限位补偿、控制增益和堵转参数改用 `~/set_*` 服务。
- 读取配置时先检查服务响应的 `success`。原值与单位位于响应顶层，时间戳保留采样时间。
  读取触觉布局使用 `~/get_sensor_info`。实时触觉数据按字段发布到 `~/state/force_*`。
- 故障信息发布到 `/diagnostics`。使用 `~/interface_support` 查询当前设备的支持情况。
  驱动不会为缺失的状态发送占位样本。
- 不支持的业务操作返回 `unsupported_operation`。其中 `~/can_configuration` 的
  `ConfigureCAN` 响应使用 `success=false` 和 `message` 表示不支持，设备配置保持不变。
- 被拒绝的话题命令在 `~/command/status` 返回 `FAILED`，保留 `client_id` 和
  `user_sequence`。`command_id=0` 表示 SDK 接纳前拒绝。

普通读取 `timeout_s` 必须有限、正数且小于 `shutdown_timeout_s / 2`。
`~/recover` 的 `timeout_s` 不能小于 SDK 的 `shutdown_timeout_s`，SDK 恢复使用共享超时预算。
离散操作 `SubmitCommand` 的请求是空对象 `{}`。服务返回 `accepted=true` 后，
通过返回的 `command_id` 和 `~/command/status` 跟踪结果。
完整的 28 个业务服务及型号限制见 [接口对照](docs/python_ros2_parity.md)。

## C++ 格式与命名

本目录的 `.clang-format` 与 `.clang-tidy` 只约束本包的 C++ 代码，排版沿用
`linkerbot-hand-cpp-sdk` 的配置。以下示例在独立环境安装 LLVM 18.1.8 工具。

```bash
python3 -m venv /tmp/linkerbot-ros-cpp-style
/tmp/linkerbot-ros-cpp-style/bin/python -m pip install \
  clang-format==18.1.8 clang-tidy==18.1.8
export PATH="/tmp/linkerbot-ros-cpp-style/bin:$PATH"
```

- 使用 4 个空格缩进、120 列行宽，左花括号放在行末，命名空间内缩进。
- `if/else/for/while` 的语句体始终加花括号，保留 `else if` 链式写法。
- 类、结构体、枚举、类型别名和模板类型参数使用 `CamelCase`。
- 函数、变量、参数、命名空间和公开数据成员使用 `snake_case`，类的私有成员加 `_` 后缀。
- 枚举值和非局部常量使用 `kCamelCase`，局部常量保持 `snake_case`。
- 普通函数使用前置返回类型，lambda 优先推导返回类型。
- GoogleTest 的 `SetUp`、`TearDown`、`SetUpTestSuite`、`TearDownTestSuite` 保留框架名称。
  ROS 和第三方定义的接口、消息字段、参数键及生成代码保留原名，不对依赖运行重命名。

在 ROS 仓库根目录运行以下命令，扫描包目录中所有 C++ 文件，包括尚未纳入 Git 的文件。

```bash
mapfile -d '' cpp_files < <(rg --files --null linkerbot_hand_ros_cpp \
  -g '*.cpp' -g '*.hpp' -g '*.h')
clang-format -i "${cpp_files[@]}"
clang-format --dry-run --Werror "${cpp_files[@]}"
```

命名检查仅启用 `readability-identifier-naming`，违规作为错误处理。先生成编译数据库并
运行已有测试，再检查本包的源文件和测试。工具会同时检查各源文件引用的包内头文件。

```bash
source /opt/ros/jazzy/setup.bash
CMAKE_EXPORT_COMPILE_COMMANDS=ON bash tests/cpp/verify.sh \
  ../linkerbot-hand-cpp-sdk ../linkerbot-transport-cpp /tmp/linkerbot-ros-cpp-check
rg --files --null linkerbot_hand_ros_cpp/src linkerbot_hand_ros_cpp/test -g '*.cpp' \
  | xargs -0 -r -n 1 clang-tidy \
      -p /tmp/linkerbot-ros-cpp-check/build/linkerbot_hand_ros_cpp
```

## 验证

在 ROS 仓库根目录加载构建环境后，执行以下命令。

```bash
colcon --log-base log/cpp-v3-test test \
  --base-paths linkerbot_hand_msgs linkerbot_hand_ros_cpp \
  --packages-select linkerbot_hand_ros_cpp \
  --build-base build/cpp-v3 --install-base install/cpp-v3 --return-code-on-test-failure
colcon test-result --test-result-base build/cpp-v3/linkerbot_hand_ros_cpp/test_results --verbose
```

也可运行 `bash tests/cpp/verify.sh ../linkerbot-hand-cpp-sdk ../linkerbot-transport-cpp` 进行隔离
构建。契约测试只读 Python ROS 源码，默认从仓库根目录的 `linkerbot_hand_ros` 读取。可用
`LINKERBOT_PYTHON_ROS_BASELINE` 指向另一份只读基准。测试用内存 FakeTransport 运行真实
SDK codec/runtime，并启动无硬件 ROS 节点检查图接口、工具及配置失败回滚。
这些检查不替代适配器、CAN FD 与六种型号的真机验收。
