# Linkerbot Hand ROS 2

English | [简体中文](README_zh.md)

This repository contains four independently discoverable ROS 2 packages:

- [`linkerbot_hand_msgs`](./linkerbot_hand_msgs): typed messages and services.
- [`linkerbot_hand_ros`](./linkerbot_hand_ros): the Lifecycle driver and tools.
- [`linkerbot_hand_ros_cpp`](./linkerbot_hand_ros_cpp): the C++ SDK Lifecycle
  driver and offline validation tools.
- [`linkerbot_hand_gui`](./linkerbot_hand_gui): browser console for ROS hand drivers.

## Quick Start

The following uses the Python driver. For the C++ SDK, follow the
[C++ driver guide](linkerbot_hand_ros_cpp/README.md). Run one device driver per hand.

Use ROS 2 Humble on Ubuntu 22.04 or Jazzy on Ubuntu 24.04, with the latest `main`
of Transport, Hand Python and this repository. Use the matching system Python
and a separate workspace for each ROS distribution.

1. [Install and build](linkerbot_hand_ros/docs/quick_start.md).
2. [Prepare the adapter](linkerbot_hand_ros/docs/connection.md), then launch one hand:

   ```bash
   ros2 launch linkerbot_hand_ros hand.launch.py discover:=true
   ```

3. In another configured terminal, read the first angle sample:

   ```bash
   ros2 topic echo --once --qos-reliability best_effort /linkerbot_hand/state/angles
   ```

[User manual](linkerbot_hand_ros/README.md) ·
[Model guide](linkerbot_hand_ros/docs/models.md) ·
[ROS API](linkerbot_hand_ros/docs/ros_api.md) ·
[Update sources](linkerbot_hand_ros/docs/update.md)

Open the [Web console](linkerbot_hand_ros/docs/gui.md) with `ros2 launch linkerbot_hand_gui hand_gui.launch.py`.

After upgrading to `linkerbot_hand_msgs` 3.x, rebuild the messages, driver and GUI
and source the same workspace in every terminal. Subscribe to `state/force_<field>`
for tactile samples and use `get_sensor_info` for sensor layouts.

Project-specific validation commands are documented in [Development checks](DEVELOPMENT.md).

## Contributing and license

English and Chinese contributions are welcome. Follow the
[Linkerbot contribution guide](https://github.com/linker-bot/.github/blob/main/CONTRIBUTING.md).
Report vulnerabilities privately using the
[organization security policy](https://github.com/linker-bot/.github/blob/main/SECURITY.md).

Licensed under the [MIT License](LICENSE).
