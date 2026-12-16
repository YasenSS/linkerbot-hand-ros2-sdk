#pragma once

#include "linkerbot_hand_ros_cpp/driver_config.hpp"
#include "linkerbot_hand_ros_cpp/hand_node.hpp"
#include <linkerbot_hand_msgs/srv/configure_can.hpp>
#include <memory>

namespace linkerbot_hand_ros_cpp {
    // O6 HOP selects classic or FD per frame, including probes after a mode
    // write. Preserve that choice on adapters which default untagged frames to FD.
    hand::HandDevice::TransportFactory hop_frame_factory(hand::HandDevice::TransportFactory factory);
    std::unique_ptr<hand::HandDevice> make_o6_socketcan(const hand::HandDeviceConfig &config);

    // Called under the lifecycle node's exclusive device lock. A mode change may
    // replace the facade. If neither wire can be verified the device stays closed.
    void configure_can(std::unique_ptr<hand::HandDevice> &device, DriverConfig &config,
                       const HandNode::DeviceFactory &factory,
                       const linkerbot_hand_msgs::srv::ConfigureCAN::Request &request,
                       linkerbot_hand_msgs::srv::ConfigureCAN::Response &response);
} // namespace linkerbot_hand_ros_cpp
