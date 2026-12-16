#include "linkerbot_hand_ros_cpp/conversions.hpp"
#include "linkerbot/hand/api/commands.hpp"
#include "linkerbot/hand/api/readings.hpp"
#include "linkerbot/hand/capabilities.hpp"
#include "linkerbot/hand/errors.hpp"
#include "linkerbot/hand/identity.hpp"
#include "linkerbot_hand_ros_cpp/driver_config.hpp"
#include <algorithm>
#include <builtin_interfaces/msg/time.hpp>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <functional>
#include <initializer_list>
#include <iterator>
#include <limits>
#include <linkerbot_hand_msgs/msg/force_sensor_value.hpp>
#include <linkerbot_hand_msgs/msg/hand_command_status.hpp>
#include <linkerbot_hand_msgs/msg/hand_device_description.hpp>
#include <linkerbot_hand_msgs/msg/hand_device_info.hpp>
#include <linkerbot_hand_msgs/msg/hand_force_field.hpp>
#include <linkerbot_hand_msgs/msg/hand_joint_state.hpp>
#include <linkerbot_hand_msgs/msg/hand_state_telemetry.hpp>
#include <linkerbot_hand_msgs/msg/joint_control.hpp>
#include <linkerbot_hand_msgs/msg/numeric_range.hpp>
#include <linkerbot_hand_msgs/msg/raw_command_spec.hpp>
#include <linkerbot_hand_msgs/msg/sensor_info.hpp>
#include <linkerbot_hand_msgs/msg/stream_policy.hpp>
#include <linkerbot_hand_msgs/msg/tactile_field_layout.hpp>
#include <linkerbot_hand_msgs/msg/tactile_sensor_layout.hpp>
#include <numeric>
#include <optional>
#include <rclcpp/time.hpp>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace linkerbot_hand_ros_cpp {
    std::string semantic_name(hand::CommandSemantic value) {
        switch (value) {
        case hand::CommandSemantic::kAngles:
            return "angles";
        case hand::CommandSemantic::kSpeeds:
            return "speeds";
        case hand::CommandSemantic::kAccelerations:
            return "accelerations";
        case hand::CommandSemantic::kCurrentLimits:
            return "current_limits";
        case hand::CommandSemantic::kPositionKp:
            return "position_kp";
        case hand::CommandSemantic::kPositionKd:
            return "position_kd";
        case hand::CommandSemantic::kTorqueKd:
            return "torque_kd";
        case hand::CommandSemantic::kTorqueLimits:
            return "torques_limits";
        case hand::CommandSemantic::kTorques:
            return "torques";
        case hand::CommandSemantic::kMotionTimes:
            return "motion_times";
        case hand::CommandSemantic::kStallDetectionTimes:
            return "stall_detection_times";
        case hand::CommandSemantic::kStallThresholds:
            return "stall_thresholds";
        case hand::CommandSemantic::kStallHoldCurrents:
            return "stall_hold_currents";
        case hand::CommandSemantic::kLimitCompensations:
            return "limit_compensations";
        }
        throw std::logic_error("unknown command semantic");
    }
    std::string semantic_name(hand::TelemetrySemantic value) {
        switch (value) {
        case hand::TelemetrySemantic::kAngles:
            return "angles";
        case hand::TelemetrySemantic::kMeasuredSpeeds:
            return "measured_speeds";
        case hand::TelemetrySemantic::kConfiguredSpeeds:
            return "configured_speeds";
        case hand::TelemetrySemantic::kConfiguredAccelerations:
            return "configured_accelerations";
        case hand::TelemetrySemantic::kCurrents:
            return "currents";
        case hand::TelemetrySemantic::kPositionKp:
            return "position_kp";
        case hand::TelemetrySemantic::kPositionKd:
            return "position_kd";
        case hand::TelemetrySemantic::kTorqueKd:
            return "torque_kd";
        case hand::TelemetrySemantic::kCurrentLimits:
            return "current_limits";
        case hand::TelemetrySemantic::kTorqueLimits:
            return "torques_limits";
        case hand::TelemetrySemantic::kTorques:
            return "torques";
        case hand::TelemetrySemantic::kTemperatures:
            return "temperatures";
        case hand::TelemetrySemantic::kForce:
            return "force";
        case hand::TelemetrySemantic::kForceFns:
            return "force_fns";
        case hand::TelemetrySemantic::kForceFt:
            return "force_ft";
        case hand::TelemetrySemantic::kForceFts:
            return "force_fts";
        case hand::TelemetrySemantic::kForceFd:
            return "force_fd";
        case hand::TelemetrySemantic::kForceFds:
            return "force_fds";
        case hand::TelemetrySemantic::kForcePx:
            return "force_px";
        case hand::TelemetrySemantic::kFaults:
            return "faults";
        case hand::TelemetrySemantic::kVoltages:
            return "voltages";
        case hand::TelemetrySemantic::kMotionTimes:
            return "motion_times";
        case hand::TelemetrySemantic::kStallDetectionTimes:
            return "stall_detection_times";
        case hand::TelemetrySemantic::kStallThresholds:
            return "stall_thresholds";
        case hand::TelemetrySemantic::kStallHoldCurrents:
            return "stall_hold_currents";
        case hand::TelemetrySemantic::kLimitCompensations:
            return "limit_compensations";
        }
        throw std::logic_error("unknown telemetry semantic");
    }
    builtin_interfaces::msg::Time project_time(std::chrono::steady_clock::time_point value, const rclcpp::Time &now) {
        const auto age =
            std::max(std::chrono::steady_clock::duration::zero(), std::chrono::steady_clock::now() - value);
        const auto ns = std::chrono::duration_cast<std::chrono::nanoseconds>(age).count();
        return rclcpp::Time(std::max<int64_t>(0, now.nanoseconds() - ns), now.get_clock_type());
    }
    uint8_t command_stage(hand::CommandStage value) {
        switch (value) {
        case hand::CommandStage::kAccepted:
            return msg::HandCommandStatus::STAGE_ACCEPTED;
        case hand::CommandStage::kDispatched:
            return msg::HandCommandStatus::STAGE_DISPATCHED;
        case hand::CommandStage::kAcknowledged:
            return msg::HandCommandStatus::STAGE_ACKNOWLEDGED;
        case hand::CommandStage::kSuperseded:
            return msg::HandCommandStatus::STAGE_SUPERSEDED;
        case hand::CommandStage::kFailed:
        case hand::CommandStage::kCancelled:
            return msg::HandCommandStatus::STAGE_FAILED;
        }
        throw std::logic_error("unknown command stage");
    }
    std::string error_code(const std::exception &error) {
        if (const auto *typed = dynamic_cast<const hand::HandError *>(&error)) {
            return std::string(hand::error_code_name(typed->code()));
        }
        if (dynamic_cast<const std::invalid_argument *>(&error) != nullptr) {
            return "validation";
        }
        return "internal";
    }

    // The public model spelling differs from the lower-case launch parameter.
    std::string wire_model(hand::Model model) {
        switch (model) {
        case hand::Model::kL6:
            return "L6";
        case hand::Model::kO6:
            return "O6";
        case hand::Model::kL20Lite:
            return "L20Lite";
        case hand::Model::kL20:
            return "L20";
        case hand::Model::kL30:
            return "L30";
        case hand::Model::kO30:
            return "O30";
        default:
            return "";
        }
    }

    namespace {
        msg::NumericRange range(const hand::NumericRange &value) {
            msg::NumericRange result;
            result.minimum = value.minimum;
            result.maximum = value.maximum;
            result.integer_only = value.integer_only;
            result.has_step = value.step.has_value();
            result.step = value.step.value_or(0.0);
            return result;
        }

        void append_controls(msg::HandDeviceDescription &result, const hand::DeviceCapabilities &caps) {
            if (const auto *angle = caps.command(hand::CommandSemantic::kAngles)) {
                result.angle_command_feedback = angle->returns_current_state;
                result.joints.reserve(caps.joints.size());
                for (const auto &value : caps.joints) {
                    msg::JointControl joint;
                    joint.name = value.name;
                    joint.raw_range = range(value.raw_angle_range);
                    if (value.percent_mapping) {
                        joint.percent.supported = true;
                        joint.percent.raw_at_zero = value.percent_mapping->raw_at_zero;
                        joint.percent.raw_at_hundred = value.percent_mapping->raw_at_hundred;
                    }
                    result.joints.push_back(std::move(joint));
                }
            }
            for (const auto &value : caps.commands) {
                if (value.semantic == hand::CommandSemantic::kAngles) {
                    continue;
                }
                msg::RawCommandSpec command;
                command.semantic = semantic_name(value.semantic);
                command.raw_ranges.reserve(value.channels.size());
                for (size_t i = 0; i < value.channels.size(); ++i) {
                    const auto *bounds = value.range_for(i);
                    if (bounds == nullptr) {
                        throw hand::ValidationError("missing command channel bounds for " + command.semantic);
                    }
                    command.raw_ranges.push_back(range(*bounds));
                }
                result.commands.push_back(std::move(command));
            }
        }

        bool uses_descriptors(const hand::DeviceCapabilities &caps) {
            const auto *channel = caps.telemetry_channel(hand::TelemetrySemantic::kForce);
            return channel != nullptr && (channel->raw_encoding == "o30_tactile_descriptor" ||
                                          channel->raw_encoding == "hop_tactile_descriptor");
        }

        // The SDK merges repeated descriptor segments in wire order and keeps
        // missing finger slots. Use that projection for the counts and units too.
        std::vector<msg::TactileSensorLayout> descriptor_layouts(const hand::ForceSample &force) {
            std::vector<msg::TactileSensorLayout> sensors;
            sensors.reserve(force.sensors.size());
            for (const auto &input : force.sensors) {
                auto &sensor = sensors.emplace_back();
                sensor.sensor_name = input.sensor_name;
                if (input.sensor_type != "UNKNOWN") {
                    sensor.sensor_type = input.sensor_type;
                }
                sensor.data_unit = input.data_unit;
                // A requested HOP window alone does not prove physical occupancy.
                // This SDK does not expose the rectangle-fill bit on a ForceSample.
                for (const auto &field : force.fields) {
                    const auto slot =
                        std::find(field.sensor_names.begin(), field.sensor_names.end(), input.sensor_name);
                    if (slot == field.sensor_names.end()) {
                        continue;
                    }
                    const auto i = static_cast<size_t>(slot - field.sensor_names.begin());
                    if (i >= field.raw.size()) {
                        continue;
                    }
                    const auto &points = field.raw[i];
                    if (!points || points->empty()) {
                        continue;
                    }
                    auto &layout = sensor.fields.emplace_back();
                    layout.semantic = field.name;
                    layout.component_count = 1;
                    layout.element_count = static_cast<uint32_t>(points->size());
                    if (i < field.units.size()) {
                        layout.unit = field.units[i].value_or("");
                    }
                    if (i < field.encodings.size()) {
                        layout.encoding = field.encodings[i].value_or("");
                    }
                }
            }
            return sensors;
        }

        std::vector<msg::TactileSensorLayout> sensor_layouts(const hand::DeviceCapabilities &caps,
                                                             const hand::ForceSample *force) {
            if (uses_descriptors(caps)) {
                return force != nullptr ? descriptor_layouts(*force) : std::vector<msg::TactileSensorLayout>{};
            }
            std::vector<msg::TactileSensorLayout> result;
            for (const auto &field : caps.force_fields()) {
                if (!field.supported.value_or(false) || !field.query_channel || !caps.supports(*field.query_channel)) {
                    continue;
                }
                const auto *channel = caps.telemetry_channel(*field.query_channel);
                msg::TactileFieldLayout layout;
                layout.semantic = field.name;
                layout.encoding = field.raw_encoding.value_or("");
                layout.unit = field.raw_unit.value_or("");
                layout.component_count = 1;
                layout.element_count = 1;
                if (channel->shape.size() == 3) {
                    layout.rows = static_cast<uint16_t>(channel->shape[1]);
                    layout.columns = static_cast<uint16_t>(channel->shape[2]);
                    layout.element_count = static_cast<uint32_t>(layout.rows) * layout.columns;
                }
                for (const auto name : field.sensor_names) {
                    const auto found = std::find_if(result.begin(), result.end(),
                                                    [name](const auto &sensor) { return sensor.sensor_name == name; });
                    auto &sensor = found == result.end() ? result.emplace_back() : *found;
                    sensor.sensor_name = name;
                    if (layout.rows != 0 && layout.columns != 0) {
                        sensor.rows = layout.rows;
                        sensor.columns = layout.columns;
                        sensor.layout.assign(layout.element_count, 1);
                    }
                    sensor.fields.push_back(layout);
                }
            }
            return result;
        }

        std::string tactile_state(const hand::DeviceCapabilities &caps,
                                  const std::vector<msg::TactileSensorLayout> &sensors) {
            if (!sensors.empty() && std::all_of(sensors.begin(), sensors.end(),
                                                [](const auto &sensor) { return sensor.sensor_type == "NO_SENSOR"; })) {
                return "absent";
            }
            if (std::any_of(sensors.begin(), sensors.end(),
                            [](const auto &sensor) { return !sensor.fields.empty(); })) {
                return "available";
            }
            const auto fields = caps.force_fields();
            if (std::any_of(fields.begin(), fields.end(),
                            [](const auto &field) { return !field.supported.has_value(); })) {
                return "undiscovered";
            }
            return std::any_of(
                       fields.begin(), fields.end(),
                       [](const auto &field) { return field.supported.value_or(false) && !field.firmware_unsupported; })
                       ? "available"
                       : "unsupported";
        }
        // Keep the declaration order used by the Python ROS clients. Unsupported
        // entries stay absent and new SDK entries keep their relative order.
        template <class Capability, class Semantic>
        void order_profile(std::vector<Capability> &items, std::initializer_list<Semantic> order) {
            auto next = items.begin();
            for (const auto semantic : order) {
                const auto found =
                    std::find_if(next, items.end(), [semantic](const auto &item) { return item.semantic == semantic; });
                if (found != items.end()) {
                    std::rotate(next, found, std::next(found));
                    ++next;
                }
            }
        }
    } // namespace

    hand::DeviceCapabilities ros_capabilities(hand::DeviceCapabilities caps) {
        using Command = hand::CommandSemantic;
        using Stream = hand::TelemetrySemantic;
        // Only the compact V25 SDK profile declares motion times. The Python
        // O30 profile excludes these shared HOP objects for installed slots.
        if (caps.model == hand::Model::kO30 && caps.command(Command::kMotionTimes) != nullptr) {
            auto &commands = caps.commands;
            commands.erase(std::remove_if(commands.begin(), commands.end(),
                                          [](const auto &command) {
                                              const auto key = command.semantic;
                                              return key == Command::kAccelerations || key == Command::kTorqueLimits ||
                                                     key == Command::kMotionTimes || key == Command::kStallThresholds;
                                          }),
                           commands.end());
            auto &streams = caps.telemetry;
            streams.erase(std::remove_if(streams.begin(), streams.end(),
                                         [](const auto &stream) {
                                             const auto key = stream.semantic;
                                             return key == Stream::kConfiguredAccelerations ||
                                                    key == Stream::kTorqueLimits || key == Stream::kVoltages ||
                                                    key == Stream::kTorques || key == Stream::kMotionTimes ||
                                                    key == Stream::kStallThresholds;
                                         }),
                          streams.end());
        }
        if (uses_descriptors(caps)) {
            // Classic and HOP feedback have different ROS freshness windows.
            // Keep the actual raw ranges and the channels provided by the SDK.
            if (caps.model == hand::Model::kL6 || caps.model == hand::Model::kO6) {
                for (auto &channel : caps.telemetry) {
                    switch (channel.semantic) {
                    case Stream::kAngles:
                        channel.freshness_ms = 1000.0 / 15.0;
                        break;
                    case Stream::kConfiguredSpeeds:
                    case Stream::kCurrentLimits:
                        channel.freshness_ms = 100.0;
                        break;
                    case Stream::kCurrents:
                    case Stream::kForce:
                        channel.freshness_ms = 300.0;
                        break;
                    default:
                        break;
                    }
                }
            }
            order_profile(caps.telemetry,
                          {Stream::kAngles, Stream::kMeasuredSpeeds, Stream::kConfiguredSpeeds,
                           Stream::kConfiguredAccelerations, Stream::kTorqueLimits, Stream::kTemperatures,
                           Stream::kForce, Stream::kCurrents, Stream::kCurrentLimits, Stream::kTorques, Stream::kFaults,
                           Stream::kVoltages});
        } else if (caps.model == hand::Model::kL6) {
            order_profile(caps.commands, {Command::kAngles, Command::kTorques, Command::kPositionKp,
                                          Command::kPositionKd, Command::kTorqueKd});
            order_profile(caps.telemetry,
                          {Stream::kTorques, Stream::kPositionKp, Stream::kPositionKd, Stream::kTorqueKd,
                           Stream::kAngles, Stream::kConfiguredSpeeds, Stream::kCurrentLimits, Stream::kForce,
                           Stream::kTemperatures, Stream::kCurrents});
        } else if (caps.model == hand::Model::kL20Lite) {
            order_profile(caps.commands, {Command::kAngles, Command::kStallThresholds, Command::kStallDetectionTimes,
                                          Command::kStallHoldCurrents});
            order_profile(caps.telemetry,
                          {Stream::kStallThresholds, Stream::kStallDetectionTimes, Stream::kStallHoldCurrents,
                           Stream::kConfiguredSpeeds, Stream::kCurrentLimits, Stream::kConfiguredAccelerations,
                           Stream::kAngles, Stream::kMeasuredSpeeds, Stream::kCurrents, Stream::kForce,
                           Stream::kForceFns, Stream::kForceFts, Stream::kForceFds, Stream::kForcePx});
        } else {
            order_profile(caps.telemetry,
                          {Stream::kAngles, Stream::kConfiguredSpeeds, Stream::kConfiguredAccelerations,
                           Stream::kMeasuredSpeeds, Stream::kCurrents, Stream::kCurrentLimits, Stream::kForce});
        }
        return caps;
    }

    msg::HandDeviceDescription device_description(const hand::DeviceCapabilities &caps,
                                                  const std::optional<hand::DeviceIdentity> &identity,
                                                  uint64_t generation, const hand::ForceSample *force) {
        msg::HandDeviceDescription result;
        result.connection_generation = generation;
        result.verified = identity.has_value();
        result.model = wire_model(caps.model);
        result.side = side_name(caps.side);
        result.protocol =
            (caps.operations.read_can_configuration || caps.model == hand::Model::kO30 || uses_descriptors(caps))
                ? "hop"
                : "legacy";
        result.transport = caps.transport.kind == hand::TransportKind::kCan ? "can" : "can_fd";
        result.enable = caps.operations.enable;
        result.disable = caps.operations.disable;
        append_controls(result, caps);
        result.streams.reserve(caps.telemetry.size());
        for (const auto &channel : caps.telemetry) {
            if (!caps.supports(channel.semantic)) {
                continue;
            }
            auto &stream = result.streams.emplace_back();
            stream.semantic = semantic_name(channel.semantic);
            stream.channel_names = std::vector<std::string>(channel.channels.begin(), channel.channels.end());
            stream.stale_after_s = channel.freshness_ms.value_or(0.0) / 1000.0;
        }
        // L20's declared matrix is not evidence of a present sensor. Wait for
        // the verified profile before advertising any tactile layout.
        if (caps.model == hand::Model::kL20 && !identity && force == nullptr) {
            result.tactile_state = "undiscovered";
            return result;
        }
        result.sensors = sensor_layouts(caps, force);
        result.tactile_state = tactile_state(caps, result.sensors);
        return result;
    }

    std::vector<msg::SensorInfo> sensor_info(const hand::DeviceCapabilities &caps, const hand::ForceSample *force) {
        std::vector<msg::SensorInfo> result;
        for (const auto &sensor : sensor_layouts(caps, force)) {
            auto &info = result.emplace_back();
            info.sensor_name = sensor.sensor_name;
            info.sensor_type = sensor.sensor_type;
            info.rows = sensor.rows;
            info.columns = sensor.columns;
            info.layout = sensor.layout;
            for (const auto &field : sensor.fields) {
                info.fields.push_back(field.semantic);
                info.units.push_back(field.unit);
            }
        }
        return result;
    }

    std::string ros_serial_number(const hand::DeviceIdentity &value) {
        // Python HOP uses the complete UID as its serial. The SDK may also
        // expose a shorter product-code component shared by several devices.
        if (value.device_uid) {
            return *value.device_uid;
        }
        return value.serial_number.value_or("");
    }

    msg::HandDeviceInfo device_info(const hand::DeviceIdentity &value) {
        msg::HandDeviceInfo result;
        result.model = wire_model(value.model);
        result.side = side_name(value.side);
        result.serial_number = ros_serial_number(value);
        result.product_code = value.product_code.value_or("");
        result.pcb_version.text = value.hardware_version.value_or("");
        result.firmware_version.text = value.firmware_version.value_or("");
        result.mechanical_version.text = value.mechanical_version.value_or("");
        result.protocol_name = value.protocol_name.value_or("");
        result.protocol_version = value.protocol_version.value_or("");
        // The unified SDK does not expose HOP's separate MCU UID register.
        return result;
    }

    msg::HandJointState angles(const hand::AngleSample &value, const hand::DeviceCapabilities &caps,
                               const rclcpp::Time &now) {
        if (value.raw.size() != caps.joints.size()) {
            throw hand::ValidationError("angle sample shape does not match capabilities");
        }
        msg::HandJointState result;
        if (value.meta.collected_at) {
            result.header.stamp = project_time(*value.meta.collected_at, now);
        }
        if (const auto *channel = caps.telemetry_channel(hand::TelemetrySemantic::kAngles)) {
            result.unit = channel->raw_unit.value_or("");
        }
        result.raw = value.raw;
        return result;
    }

    msg::HandStateTelemetry telemetry(const hand::RawVectorSample &value, const hand::TelemetryCapability &caps,
                                      const rclcpp::Time &now) {
        const auto count = std::accumulate(caps.shape.begin(), caps.shape.end(), size_t{1}, std::multiplies<>{});
        if (value.raw.size() != count) {
            throw hand::ValidationError("telemetry sample shape does not match capabilities");
        }
        msg::HandStateTelemetry result;
        if (value.meta.collected_at) {
            result.header.stamp = project_time(*value.meta.collected_at, now);
        }
        result.unit = caps.raw_unit.value_or("");
        result.raw = value.raw;
        return result;
    }

    namespace {
        bool field_shape(msg::HandForceField &result, const hand::ForceFieldSample &value,
                         const hand::DeviceCapabilities &caps) {
            const auto *channel = caps.telemetry_channel(value.query_channel);
            const bool matrix = channel != nullptr && channel->shape.size() == 3 && value.name == "fn";
            const auto count = matrix ? channel->shape[1] * channel->shape[2] : size_t{1};
            if (!std::all_of(value.raw.begin(), value.raw.end(),
                             [count](const auto &slot) { return !slot || slot->empty() || slot->size() == count; })) {
                return false;
            }
            if (matrix) {
                result.rows = static_cast<uint16_t>(channel->shape[1]);
                result.cols = static_cast<uint16_t>(channel->shape[2]);
                result.layout.assign(count, 1);
                if (caps.model == hand::Model::kL20 && result.rows == 12 && result.cols == 6) {
                    std::swap(result.rows, result.cols);
                    return true;
                }
            } else if (std::any_of(value.raw.begin(), value.raw.end(),
                                   [](const auto &slot) { return slot && !slot->empty(); })) {
                result.rows = result.cols = 1;
            }
            return false;
        }
    }

    msg::HandForceField force_field(const hand::ForceFieldSample &value, const hand::DeviceCapabilities &caps,
                                    const rclcpp::Time &now) {
        if (value.raw.size() != value.units.size() ||
            (!value.valid_values.empty() && value.raw.size() != value.valid_values.size())) {
            throw hand::ValidationError("force units and validity masks must match sensor slots");
        }
        msg::HandForceField result;
        if (value.meta.collected_at) {
            result.header.stamp = project_time(*value.meta.collected_at, now);
        }
        result.fields.push_back(value.name);
        const bool transpose = field_shape(result, value, caps);
        result.sensors.reserve(value.raw.size());
        result.units.reserve(value.raw.size());
        for (size_t i = 0; i < value.raw.size(); ++i) {
            result.units.push_back(value.units[i].value_or(""));
            auto &sensor = result.sensors.emplace_back();
            const auto &slot = value.raw[i];
            if (!slot) {
                continue;
            }
            const auto &points = *slot;
            const std::vector<bool> *mask = nullptr;
            if (!value.valid_values.empty()) {
                const auto &validity = value.valid_values[i];
                if (validity) {
                    mask = &*validity;
                }
            }
            if (mask != nullptr && mask->size() != points.size()) {
                throw hand::ValidationError("force validity mask does not match sensor values");
            }
            sensor.raw.reserve(points.size());
            for (size_t j = 0; j < points.size(); ++j) {
                const auto index = transpose ? (j % result.cols) * result.rows + j / result.cols : j;
                sensor.raw.push_back(mask == nullptr || (*mask)[index] ? points[index]
                                                                       : std::numeric_limits<double>::quiet_NaN());
            }
        }
        return result;
    }
} // namespace linkerbot_hand_ros_cpp
