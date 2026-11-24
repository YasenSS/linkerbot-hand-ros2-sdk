# Linkerbot Hand ROS 2

[English](README.md) | 简体中文

本仓库包含三个可由 ROS 2 独立发现的 package：

- [`linkerbot_hand_msgs`](./linkerbot_hand_msgs)：类型化消息和服务。
- [`linkerbot_hand_ros`](./linkerbot_hand_ros)：Lifecycle 驱动和配套工具。
- [`linkerbot_hand_gui`](./linkerbot_hand_gui)：多型号 ROS 灵巧手 Web 上位机。

## 快速启动

Ubuntu 22.04 使用 ROS 2 Humble，Ubuntu 24.04 使用 Jazzy；依赖和本仓库使用最新
`main`。使用对应的系统 Python，各 ROS 发行版使用独立工作空间。

1. 按[快速入门](linkerbot_hand_ros/docs/zh/quick_start.md)安装并构建。
2. [准备通信接口](linkerbot_hand_ros/docs/zh/connection.md)，启动唯一一只手：

   ```bash
   ros2 launch linkerbot_hand_ros hand.launch.py discover:=true
   ```

3. 在另一个已加载环境的终端读取首组角度：

   ```bash
   ros2 topic echo --once --qos-reliability best_effort /linkerbot_hand/state/angles
   ```

[完整使用手册](linkerbot_hand_ros/README_zh.md) ·
[型号功能](linkerbot_hand_ros/docs/zh/models.md) ·
[ROS API](linkerbot_hand_ros/docs/zh/ros_api.md) ·
[更新源码](linkerbot_hand_ros/docs/zh/update.md)

运行 `ros2 launch linkerbot_hand_gui hand_gui.launch.py` 打开[Web 上位机](linkerbot_hand_ros/docs/zh/gui.md)。
