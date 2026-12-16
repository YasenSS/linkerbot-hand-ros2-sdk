#pragma once
#include "linkerbot_hand_ros_cpp/driver_config.hpp"
#include <diagnostic_msgs/msg/diagnostic_status.hpp>
#include <linkerbot_hand_msgs/msg/hand_command_status.hpp>
#include <linkerbot_hand_msgs/msg/hand_device_description.hpp>
#include <linkerbot_hand_msgs/msg/hand_device_info.hpp>
#include <linkerbot_hand_msgs/msg/hand_force_field.hpp>
#include <linkerbot_hand_msgs/msg/hand_joint_state.hpp>
#include <linkerbot_hand_msgs/msg/hand_state_telemetry.hpp>
#include <linkerbot_hand_msgs/msg/sensor_info.hpp>

namespace linkerbot_hand_ros_cpp {
    namespace msg = linkerbot_hand_msgs::msg;
    std::string wire_model(hand::Model model);
    hand::DeviceCapabilities ros_capabilities(hand::DeviceCapabilities caps);
    std::string semantic_name(hand::CommandSemantic value);
    std::string semantic_name(hand::TelemetrySemantic value);
    builtin_interfaces::msg::Time project_time(std::chrono::steady_clock::time_point value, const rclcpp::Time &now);
    msg::HandDeviceDescription device_description(const hand::DeviceCapabilities &caps,
                                                  const std::optional<hand::DeviceIdentity> &identity,
                                                  uint64_t generation, const hand::ForceSample *force = nullptr);
    std::vector<msg::SensorInfo> sensor_info(const hand::DeviceCapabilities &caps,
                                             const hand::ForceSample *force = nullptr);
    std::string ros_serial_number(const hand::DeviceIdentity &value);
    msg::HandDeviceInfo device_info(const hand::DeviceIdentity &value);
    msg::HandJointState angles(const hand::AngleSample &value, const hand::DeviceCapabilities &caps,
                               const rclcpp::Time &now);
    msg::HandStateTelemetry telemetry(const hand::RawVectorSample &value, const hand::TelemetryCapability &caps,
                                      const rclcpp::Time &now);
    msg::HandForceField force_field(const hand::ForceFieldSample &value, const hand::DeviceCapabilities &caps,
                                    const rclcpp::Time &now);
    uint8_t command_stage(hand::CommandStage value);
    std::string error_code(const std::exception &error);
    bool state_supported(const std::string &name, const hand::DeviceCapabilities &caps);
    diagnostic_msgs::msg::DiagnosticStatus fault_diagnostics(const std::string &node_name,
                                                             const hand::HandSnapshot &snapshot,
                                                             const hand::DeviceCapabilities &caps,
                                                             const std::optional<hand::DeviceIdentity> &identity,
                                                             const rclcpp::Time &now);
} // namespace linkerbot_hand_ros_cpp
