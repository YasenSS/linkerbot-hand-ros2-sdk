#include "fake_hand.hpp"
#include "linkerbot/hand/api/commands.hpp"
#include "linkerbot/hand/api/config.hpp"
#include "linkerbot/hand/api/device.hpp"
#include "linkerbot/hand/api/readings.hpp"
#include "linkerbot/hand/api/snapshot.hpp"
#include "linkerbot/hand/capabilities.hpp"
#include "linkerbot/hand/discovery.hpp"
#include "linkerbot/hand/errors.hpp"
#include "linkerbot/hand/identity.hpp"
#include "linkerbot_hand_ros_cpp/commands.hpp"
#include "linkerbot_hand_ros_cpp/conversions.hpp"
#include "linkerbot_hand_ros_cpp/driver_config.hpp"
#include "linkerbot_hand_ros_cpp/hand_node.hpp"
#include "linkerbot_hand_ros_cpp/posix.h"
#include "linkerbot_hand_ros_cpp/qos.hpp"
#include <algorithm>
#include <atomic>
#include <bits/chrono.h>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <diagnostic_msgs/msg/diagnostic_status.hpp>
#include <future>
#include <gtest/gtest.h>
#include <lifecycle_msgs/msg/state.hpp>
#include <limits>
#include <linkerbot/can/fake_transport.hpp>
#include <linkerbot_hand_msgs/msg/hand_command_status.hpp>
#include <linkerbot_hand_msgs/msg/hand_command_status_batch.hpp>
#include <linkerbot_hand_msgs/msg/hand_device_description.hpp>
#include <linkerbot_hand_msgs/msg/hand_force_field.hpp>
#include <linkerbot_hand_msgs/msg/hand_joint_command.hpp>
#include <linkerbot_hand_msgs/msg/hand_joint_state.hpp>
#include <linkerbot_hand_msgs/msg/hand_stall_protection_state.hpp>
#include <linkerbot_hand_msgs/msg/hand_state_telemetry.hpp>
#include <linkerbot_hand_msgs/srv/configure_can.hpp>
#include <linkerbot_hand_msgs/srv/get_device_info.hpp>
#include <linkerbot_hand_msgs/srv/get_raw_values.hpp>
#include <linkerbot_hand_msgs/srv/get_sensor_info.hpp>
#include <linkerbot_hand_msgs/srv/get_stall_protection.hpp>
#include <linkerbot_hand_msgs/srv/recover.hpp>
#include <map>
#include <memory>
#include <optional>
#include <rclcpp/executors/single_threaded_executor.hpp>
#include <rclcpp/node.hpp>
#include <rclcpp/node_options.hpp>
#include <rclcpp/parameter.hpp>
#include <rclcpp/qos.hpp>
#include <rclcpp/time.hpp>
#include <rclcpp/utilities.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <string>
#include <thread>
#include <unistd.h>
#include <vector>

namespace driver = linkerbot_hand_ros_cpp;
namespace hand = linkerbot::hand;
namespace msg = linkerbot_hand_msgs::msg;
namespace srv = linkerbot_hand_msgs::srv;
using namespace std::chrono_literals;

using driver::test::reply;

class DriverTest : public testing::Test {
protected:
    static void SetUpTestSuite() {
        driver::set_environment("ROS_DOMAIN_ID", "89", 0);
        int const argc = 0;
        rclcpp::init(argc, nullptr);
    }
    static void TearDownTestSuite() { rclcpp::shutdown(); }
    std::atomic<int> transports{0};
    std::atomic<int> requests{0};
    hand::HandDevice *sdk = nullptr;
    static std::string topic(const std::string &suffix) {
        return "/cpp_driver_test_" + std::to_string(getpid()) + "/linkerbot_hand/" + suffix;
    }
    std::shared_ptr<driver::HandNode> node;
    std::shared_ptr<rclcpp::Node> client;
    rclcpp::executors::SingleThreadedExecutor executor;

    void make(std::vector<rclcpp::Parameter> parameters = {}) {
        parameters.emplace_back("angle_mapping_path", "/tmp/linkerbot-ros-cpp-test-mapping-unused.toml");
        parameters.emplace_back("command_timeout_s", 1.0);
        rclcpp::NodeOptions options;
        options.parameter_overrides(parameters);
        options.arguments({"--ros-args", "-r", "__ns:=/cpp_driver_test_" + std::to_string(getpid())});
        node = std::make_shared<driver::HandNode>(options, [this](const auto &cfg) {
            auto result = std::make_unique<hand::HandDevice>(cfg, [this] {
                ++transports;
                auto transport = std::make_unique<linkerbot::can::FakeTransport>();
                transport->on_request(0x28, [this](const auto &request) {
                    ++requests;
                    return reply(request);
                });
                return transport;
            });
            sdk = result.get();
            return result;
        });
        client = std::make_shared<rclcpp::Node>("cpp_driver_test_client");
        executor.add_node(node->get_node_base_interface());
        executor.add_node(client);
    }
    template <typename Predicate> bool until(Predicate predicate, std::chrono::seconds limit = 5s) {
        const auto deadline = std::chrono::steady_clock::now() + limit;
        while (std::chrono::steady_clock::now() < deadline) {
            executor.spin_some();
            if (predicate()) {
                return true;
            }
            std::this_thread::sleep_for(5ms);
        }
        return predicate();
    }
    template <typename Service>
    typename Service::Response::SharedPtr call(const std::string &name, const typename Service::Request &request) {
        auto service = client->create_client<Service>(topic(name));
        if (!until([&] { return service->service_is_ready(); })) {
            return nullptr;
        }
        auto future = service->async_send_request(std::make_shared<typename Service::Request>(request));
        if (!until([&] { return future.wait_for(0ms) == std::future_status::ready; })) {
            return nullptr;
        }
        return future.get();
    }
    void TearDown() override {
        if (node) {
            executor.remove_node(node->get_node_base_interface());
            node.reset();
        }
        if (client) {
            executor.remove_node(client);
            client.reset();
        }
    }
};

TEST_F(DriverTest, ConfigureDoesNotOpenTransportAndMetadataIsLatched) {
    make();
    ASSERT_EQ(node->configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
    EXPECT_EQ(transports, 0);
    msg::HandDeviceDescription received;
    auto sub = client->create_subscription<msg::HandDeviceDescription>(
        topic("_internal/description"), driver::metadata_qos(),
        [&](const msg::HandDeviceDescription::ConstSharedPtr &value) { received = *value; });
    ASSERT_TRUE(until([&] { return !received.joints.empty(); }));
    EXPECT_FALSE(received.verified);
    EXPECT_EQ(received.connection_generation, 0u);
    EXPECT_EQ(received.model, "L6");
    EXPECT_EQ(received.joints.size(), 6u);
    EXPECT_EQ(node->cleanup().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
    EXPECT_EQ(transports, 0);
}
TEST_F(DriverTest, RealSdkPublishesAnglesAndCommandDelivery) {
    make({rclcpp::Parameter("publish_joint_states", true)});
    node->configure();
    ASSERT_EQ(node->activate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
    EXPECT_EQ(transports, 1);
    msg::HandJointState feedback;
    sensor_msgs::msg::JointState joints;
    bool compact = false;
    bool delivered = false;
    auto state = client->create_subscription<msg::HandJointState>(
        topic("state/angles"), driver::state_qos(),
        [&](const msg::HandJointState::ConstSharedPtr &value) { feedback = *value; });
    auto joint_state = client->create_subscription<sensor_msgs::msg::JointState>(
        topic("joint_states"), driver::state_qos(),
        [&](const sensor_msgs::msg::JointState::ConstSharedPtr &value) { joints = *value; });
    auto status = client->create_subscription<msg::HandCommandStatusBatch>(
        topic("command/status"), driver::status_qos(), [&](const msg::HandCommandStatusBatch::ConstSharedPtr &value) {
            for (const auto &item : value->statuses) {
                if (item.client_id == 42 && item.user_sequence == 6 &&
                    item.stage == msg::HandCommandStatus::STAGE_DISPATCHED) {
                    EXPECT_TRUE(item.transitions.empty());
                    compact = true;
                }
                if (item.client_id == 42 && item.user_sequence == 7) {
                    for (const auto &change : item.transitions) {
                        if (change.stage == msg::HandCommandStatus::STAGE_DISPATCHED) {
                            delivered = true;
                        }
                    }
                }
            }
        });
    auto pub = client->create_publisher<msg::HandJointCommand>(topic("command/angles"), driver::command_qos());
    ASSERT_TRUE(until([&] {
        return feedback.header.stamp.sec > 0 && feedback.header.stamp == joints.header.stamp &&
               pub->get_subscription_count() == 1;
    }));
    EXPECT_EQ(feedback.unit, "count");
    EXPECT_EQ(feedback.raw, std::vector<double>(6, 64.0));
    EXPECT_EQ(joints.position, feedback.raw);
    EXPECT_TRUE(joints.name.empty());
    EXPECT_TRUE(joints.velocity.empty());
    EXPECT_TRUE(joints.effort.empty());
    msg::HandJointCommand command;
    command.client_id = 42;
    command.user_sequence = 6;
    command.publisher_stamp = client->now();
    command.representation = msg::HandJointCommand::REPRESENTATION_RAW;
    command.values.assign(6, 64);
    pub->publish(command);
    ASSERT_TRUE(until([&] { return compact; }));
    ASSERT_TRUE(node->set_parameter(rclcpp::Parameter("publish_command_history", true)).successful);
    command.user_sequence = 7;
    command.publisher_stamp = client->now();
    pub->publish(command);
    ASSERT_TRUE(until([&] { return delivered; }));
    ASSERT_EQ(node->deactivate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
    EXPECT_TRUE(sdk->is_open());
    EXPECT_FALSE(sdk->get_health().polling_active);
    ASSERT_TRUE(until([&] { return pub->get_subscription_count() == 0; }));
    ASSERT_EQ(node->activate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
    ASSERT_TRUE(until([&] { return pub->get_subscription_count() == 1; }));
    EXPECT_EQ(transports, 1);
    node->deactivate();
    node->cleanup();
}
TEST_F(DriverTest, InactiveServicesRejectWithoutIo) {
    make();
    node->configure();
    auto service = client->create_client<linkerbot_hand_msgs::srv::GetDeviceInfo>(topic("get_device_info"));
    ASSERT_TRUE(until([&] { return service->service_is_ready(); }));
    auto request = std::make_shared<linkerbot_hand_msgs::srv::GetDeviceInfo::Request>();
    request->timeout_s = 0.2;
    auto future = service->async_send_request(request);
    ASSERT_TRUE(until([&] { return future.wait_for(0ms) == std::future_status::ready; }));
    const auto response = future.get();
    EXPECT_FALSE(response->success);
    EXPECT_EQ(response->error_code, "device_not_ready");
    EXPECT_EQ(transports, 0);
}
TEST_F(DriverTest, RejectsInvalidPollingBeforeDeviceIo) {
    make({rclcpp::Parameter("speeds_hz", 100.0)});
    EXPECT_EQ(node->configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
    EXPECT_EQ(transports, 0);
}
TEST_F(DriverTest, RejectsNanBeforeIo) {
    make({rclcpp::Parameter("angles_hz", std::numeric_limits<double>::quiet_NaN())});
    EXPECT_EQ(node->configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
    EXPECT_EQ(transports, 0);
}
TEST_F(DriverTest, RejectsInvalidAddressBeforeIo) {
    make({rclcpp::Parameter("address", int64_t(-2))});
    EXPECT_EQ(node->configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
    EXPECT_EQ(transports, 0);
}
TEST_F(DriverTest, RejectsUnrepresentablePollingPeriodBeforeIo) {
    make({rclcpp::Parameter("angles_hz", 1e-300)});
    EXPECT_EQ(node->configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
    EXPECT_EQ(transports, 0);
}
TEST_F(DriverTest, InvalidAnglesNeverReachTransport) {
    make({rclcpp::Parameter("angles_hz", 0.0)});
    node->configure();
    ASSERT_EQ(node->activate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
    const auto frames = requests.load();
    msg::HandJointCommand command;
    command.client_id = 1;
    command.representation = msg::HandJointCommand::REPRESENTATION_RAW;
    command.values.assign(6, 1.5);
    EXPECT_THROW(driver::submit_angles(*sdk, command), hand::ValidationError);
    command.values.assign(6, std::numeric_limits<double>::infinity());
    EXPECT_THROW(driver::submit_angles(*sdk, command), hand::ValidationError);
    command.values.assign(6, 256);
    EXPECT_THROW(driver::submit_angles(*sdk, command), hand::ValidationError);
    command.values.assign(5, 64);
    EXPECT_THROW(driver::submit_angles(*sdk, command), hand::ValidationError);
    command.values.assign(6, 64);
    command.client_id = 0;
    EXPECT_THROW(driver::submit_angles(*sdk, command), hand::ValidationError);
    command.client_id = 1;
    command.representation = msg::HandJointCommand::REPRESENTATION_PERCENT;
    command.values.assign(6, 100.001);
    EXPECT_THROW(driver::submit_angles(*sdk, command), hand::ValidationError);
    EXPECT_EQ(requests.load(), frames);
}
TEST_F(DriverTest, IdentityMismatchRollsBackActivation) {
    make({rclcpp::Parameter("model", "o6")});
    ASSERT_EQ(node->configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
    // The endpoint reports L6, while this node was configured for O6.
    EXPECT_EQ(node->activate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
    EXPECT_FALSE(sdk->is_open());
    EXPECT_EQ(node->cleanup().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
}
TEST_F(DriverTest, ActiveInfoServiceValidatesTimeoutAndReturnsIdentity) {
    make();
    node->configure();
    node->activate();
    const auto generation = sdk->get_health().connection_generation;
    auto service = client->create_client<linkerbot_hand_msgs::srv::GetDeviceInfo>(topic("get_device_info"));
    ASSERT_TRUE(until([&] { return service->service_is_ready(); }));
    auto request = std::make_shared<linkerbot_hand_msgs::srv::GetDeviceInfo::Request>();
    request->timeout_s = 0.2;
    auto future = service->async_send_request(request);
    ASSERT_TRUE(until([&] { return future.wait_for(0ms) == std::future_status::ready; }));
    const auto response = future.get();
    ASSERT_TRUE(response->success) << response->message;
    EXPECT_EQ(response->info.model, "L6");
    EXPECT_FALSE(response->info.serial_number.empty());
    const auto after = sdk->get_health();
    EXPECT_TRUE(after.connected());
    EXPECT_TRUE(after.identity_verified);
    EXPECT_TRUE(after.polling_active);
    EXPECT_EQ(after.connection_generation, generation);
    request->timeout_s = -1;
    auto rejected = service->async_send_request(request);
    ASSERT_TRUE(until([&] { return rejected.wait_for(0ms) == std::future_status::ready; }));
    EXPECT_EQ(rejected.get()->error_code, "validation");
}
TEST_F(DriverTest, ReadServicesReturnStampedRawValuesAndFlattenedStallSettings) {
    make({rclcpp::Parameter("angles_hz", 0.0)});
    node->configure();
    ASSERT_EQ(node->activate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
    srv::GetRawValues::Request raw_request;
    raw_request.timeout_s = 0.5;
    const auto limits = call<srv::GetRawValues>("get_current_limits", raw_request);
    ASSERT_TRUE(limits);
    ASSERT_TRUE(limits->success) << limits->message;
    EXPECT_GT(limits->header.stamp.sec, 0);
    EXPECT_EQ(limits->unit, "count");
    const std::vector<double> expected(6, 64.0);
    EXPECT_EQ(limits->raw, expected);

    srv::GetStallProtection::Request stall_request;
    stall_request.timeout_s = 0.5;
    const auto stall = call<srv::GetStallProtection>("get_stall_protection", stall_request);
    ASSERT_TRUE(stall);
    ASSERT_TRUE(stall->success) << stall->message;
    EXPECT_GT(stall->header.stamp.sec, 0);
    EXPECT_EQ(stall->detection_times, expected);
    EXPECT_EQ(stall->thresholds, expected);
    EXPECT_EQ(stall->hold_currents, expected);
    EXPECT_EQ(stall->detection_times_unit, "count");
    EXPECT_EQ(stall->thresholds_unit, "count");
    EXPECT_EQ(stall->hold_currents_unit, "count");

    msg::HandStallProtectionState state;
    auto sub = client->create_subscription<msg::HandStallProtectionState>(
        topic("state/stall_protection"), driver::metadata_qos(),
        [&](const msg::HandStallProtectionState::ConstSharedPtr &value) { state = *value; });
    ASSERT_TRUE(until([&] { return !state.hold_currents.empty(); }));
    EXPECT_EQ(state.detection_times, stall->detection_times);
    EXPECT_EQ(state.thresholds, stall->thresholds);
    EXPECT_EQ(state.hold_currents, stall->hold_currents);
    EXPECT_GT(state.header.stamp.sec, 0);
}
TEST_F(DriverTest, SensorLayoutAndUnsupportedCanConfigurationDoNotWriteToDevice) {
    make({rclcpp::Parameter("angles_hz", 0.0)});
    node->configure();
    ASSERT_EQ(node->activate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
    const auto frames = requests.load();
    srv::GetSensorInfo::Request info_request;
    info_request.timeout_s = 0.2;
    const auto info = call<srv::GetSensorInfo>("get_sensor_info", info_request);
    ASSERT_TRUE(info);
    ASSERT_TRUE(info->success) << info->message;
    EXPECT_EQ(info->connection_generation, sdk->get_health().connection_generation);
    ASSERT_EQ(info->sensors.size(), 5u);
    for (const auto &sensor : info->sensors) {
        EXPECT_FALSE(sensor.sensor_name.empty());
        EXPECT_EQ(sensor.rows, 12u);
        EXPECT_EQ(sensor.columns, 6u);
        EXPECT_EQ(sensor.layout.size(), 72u);
        EXPECT_EQ(sensor.fields, std::vector<std::string>{"fn"});
        EXPECT_EQ(sensor.units.size(), sensor.fields.size());
    }
    srv::ConfigureCAN::Request config;
    config.action = "read";
    const auto response = call<srv::ConfigureCAN>("can_configuration", config);
    ASSERT_TRUE(response);
    EXPECT_FALSE(response->success);
    EXPECT_FALSE(response->saved);
    EXPECT_FALSE(response->can_switch_mode);
    EXPECT_NE(response->message.find("unsupported_operation"), std::string::npos);
    EXPECT_EQ(requests.load(), frames);
}
TEST_F(DriverTest, RecoveryHonorsConfiguredBudgetAndChangesGeneration) {
    make();
    node->configure();
    node->activate();
    const auto generation = sdk->get_health().connection_generation;
    auto service = client->create_client<linkerbot_hand_msgs::srv::Recover>(topic("recover"));
    ASSERT_TRUE(until([&] { return service->service_is_ready(); }));
    auto request = std::make_shared<linkerbot_hand_msgs::srv::Recover::Request>();
    request->timeout_s = 1.9;
    auto rejected = service->async_send_request(request);
    ASSERT_TRUE(until([&] { return rejected.wait_for(0ms) == std::future_status::ready; }));
    EXPECT_EQ(rejected.get()->error_code, "validation");
    EXPECT_EQ(sdk->get_health().connection_generation, generation);
    request->timeout_s = 1.5;
    auto future = service->async_send_request(request);
    ASSERT_TRUE(until([&] { return future.wait_for(0ms) == std::future_status::ready; }));
    const auto response = future.get();
    ASSERT_TRUE(response->success) << response->message;
    EXPECT_GT(sdk->get_health().connection_generation, generation);
    EXPECT_TRUE(sdk->get_health().polling_active);
}
TEST_F(DriverTest, DiscoveryConfigureDoesNotProbe) {
    make({rclcpp::Parameter("discover", true)});
    EXPECT_EQ(node->configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
    EXPECT_EQ(transports, 0);
}
TEST_F(DriverTest, EndpointsAndSchedulingParametersAreReadOnly) {
    make();
    node->configure();
    EXPECT_FALSE(node->set_parameter(rclcpp::Parameter("channel", "can1")).successful);
    EXPECT_EQ(node->get_parameter("channel").as_string(), "can0");
}
TEST(Conversions, DeviceDescriptionPreservesControlBoundsAndStreamPolicyForEveryModel) {
    for (auto model : hand::supported_models()) {
        const auto caps = hand::declared_capabilities(model, hand::HandSide::kLeft);
        const auto message = driver::device_description(caps, {}, 7);
        EXPECT_FALSE(message.verified);
        EXPECT_EQ(message.connection_generation, 7u);
        EXPECT_EQ(message.enable, caps.operations.enable);
        EXPECT_EQ(message.disable, caps.operations.disable);
        const auto *angle = caps.command(hand::CommandSemantic::kAngles);
        ASSERT_NE(angle, nullptr);
        EXPECT_EQ(message.angle_command_feedback, angle->returns_current_state);
        ASSERT_EQ(message.joints.size(), caps.joints.size());
        for (size_t i = 0; i < caps.joints.size(); ++i) {
            const auto &source = caps.joints[i];
            const auto &joint = message.joints[i];
            EXPECT_EQ(joint.name, source.name);
            EXPECT_EQ(joint.raw_range.minimum, source.raw_angle_range.minimum);
            EXPECT_EQ(joint.raw_range.maximum, source.raw_angle_range.maximum);
            EXPECT_EQ(joint.percent.supported, source.percent_mapping.has_value());
            if (source.percent_mapping) {
                EXPECT_EQ(joint.percent.raw_at_zero, source.percent_mapping->raw_at_zero);
                EXPECT_EQ(joint.percent.raw_at_hundred, source.percent_mapping->raw_at_hundred);
            }
        }
        EXPECT_EQ(message.commands.size() + 1, caps.commands.size());
        for (const auto &command : caps.commands) {
            if (command.semantic == hand::CommandSemantic::kAngles) {
                continue;
            }
            const auto found = std::find_if(message.commands.begin(), message.commands.end(), [&](const auto &item) {
                return item.semantic == driver::semantic_name(command.semantic);
            });
            ASSERT_NE(found, message.commands.end());
            ASSERT_EQ(found->raw_ranges.size(), command.channels.size());
            for (size_t i = 0; i < command.channels.size(); ++i) {
                const auto *range = command.range_for(i);
                ASSERT_NE(range, nullptr);
                EXPECT_EQ(found->raw_ranges[i].minimum, range->minimum);
                EXPECT_EQ(found->raw_ranges[i].maximum, range->maximum);
                EXPECT_EQ(found->raw_ranges[i].integer_only, range->integer_only);
            }
        }
        ASSERT_EQ(message.streams.size(), caps.telemetry.size());
        for (const auto &channel : caps.telemetry) {
            const auto found = std::find_if(message.streams.begin(), message.streams.end(), [&](const auto &item) {
                return item.semantic == driver::semantic_name(channel.semantic);
            });
            ASSERT_NE(found, message.streams.end());
            EXPECT_TRUE(std::equal(found->channel_names.begin(), found->channel_names.end(), channel.channels.begin(),
                                   channel.channels.end()));
            if (channel.freshness_ms) {
                EXPECT_DOUBLE_EQ(found->stale_after_s, *channel.freshness_ms / 1000.0);
            }
        }
    }
}
TEST(Conversions, DescriptionOmitsFirmwareRejectedStreams) {
    auto caps = hand::declared_capabilities(hand::Model::kL6, hand::HandSide::kLeft);
    caps.firmware_unsupported_telemetry.push_back(hand::TelemetrySemantic::kTorques);
    const auto message = driver::device_description(caps, {}, 1);
    EXPECT_EQ(message.streams.size() + 1, caps.telemetry.size());
    EXPECT_TRUE(std::none_of(message.streams.begin(), message.streams.end(),
                             [](const auto &stream) { return stream.semantic == "torques"; }));
}
TEST(Conversions, DescriptorSensorsRetainEmptySlotsWithoutInventingPhysicalLayout) {
    const auto caps = hand::declared_capabilities(hand::Model::kO30, hand::HandSide::kLeft);
    EXPECT_EQ(driver::device_description(caps, {}, 0).tactile_state, "undiscovered");
    hand::ForceSample sample;
    sample.sensors.resize(2);
    sample.sensors[0].sensor_name = "thumb";
    sample.sensors[0].sensor_type = "NO_SENSOR";
    auto &index = sample.sensors[1];
    index.sensor_name = "index";
    index.available = true;
    index.rows = 1;
    index.columns = 2;
    auto &field = sample.fields.emplace_back();
    field.name = "fn";
    field.sensor_names = {"thumb", "index"};
    field.raw = {std::nullopt, std::vector<double>{42, 0}};
    field.units = {std::nullopt, "count"};
    const auto description = driver::device_description(caps, {}, 1, &sample);
    EXPECT_EQ(description.tactile_state, "available");
    ASSERT_EQ(description.sensors.size(), 2u);
    EXPECT_EQ(description.sensors[0].sensor_type, "NO_SENSOR");
    EXPECT_TRUE(description.sensors[0].fields.empty());
    ASSERT_EQ(description.sensors[1].fields.size(), 1u);
    EXPECT_EQ(description.sensors[1].fields.front().element_count, 2u);
    const auto sensors = driver::sensor_info(caps, &sample);
    ASSERT_EQ(sensors.size(), 2u);
    EXPECT_EQ(sensors[0].sensor_name, "thumb");
    EXPECT_TRUE(sensors[0].fields.empty());
    EXPECT_EQ(sensors[1].sensor_name, "index");
    EXPECT_EQ(sensors[1].fields, std::vector<std::string>{"fn"});
    EXPECT_EQ(sensors[1].units, std::vector<std::string>{"count"});
    EXPECT_EQ(sensors[1].rows, 0u);
    EXPECT_EQ(sensors[1].columns, 0u);
    EXPECT_TRUE(sensors[1].layout.empty());
}
TEST(Conversions, CommandStagesAreMappedExplicitly) {
    EXPECT_EQ(driver::family_name(hand::CommandFamily::kMotionTime), "motion_time_setting");
    EXPECT_EQ(driver::command_stage(hand::CommandStage::kAccepted), msg::HandCommandStatus::STAGE_ACCEPTED);
    EXPECT_EQ(driver::command_stage(hand::CommandStage::kDispatched), msg::HandCommandStatus::STAGE_DISPATCHED);
    EXPECT_EQ(driver::command_stage(hand::CommandStage::kCancelled), msg::HandCommandStatus::STAGE_FAILED);
}
TEST(Conversions, RawStateUsesAcquisitionTimeAndSdkUnits) {
    const auto caps = hand::declared_capabilities(hand::Model::kL6, hand::HandSide::kLeft);
    hand::AngleSample angles;
    angles.raw = {0, 1, 2, 3, 4, 255};
    angles.meta.valid = true;
    angles.meta.stale = false;
    angles.meta.collected_at = std::chrono::steady_clock::now() - 1s;
    const rclcpp::Time now(10000000000LL);
    const auto state = driver::angles(angles, caps, now);
    EXPECT_EQ(state.raw, angles.raw);
    EXPECT_EQ(state.unit, "count");
    EXPECT_GT(state.header.stamp.sec, 0);
    EXPECT_LT(state.header.stamp.sec, 10);
    const auto *channel = caps.telemetry_channel(hand::TelemetrySemantic::kTemperatures);
    ASSERT_NE(channel, nullptr);
    hand::RawVectorSample temperatures;
    temperatures.raw = {0, 35, 0, 0, 0, 21};
    temperatures.meta = angles.meta;
    const auto reading = driver::telemetry(temperatures, *channel, now);
    EXPECT_EQ(reading.unit, "degree_celsius");
    EXPECT_EQ(reading.raw, temperatures.raw);
    EXPECT_GT(reading.header.stamp.sec, 0);
    EXPECT_LT(reading.header.stamp.sec, 10);
}
TEST(Conversions, ForceFieldDistinguishesMissingSensorInvalidPointAndTrueZero) {
    const auto caps = hand::declared_capabilities(hand::Model::kL6, hand::HandSide::kLeft);
    hand::ForceFieldSample input;
    input.name = "fn";
    input.sensor_names = {"thumb", "index", "middle", "ring", "pinky"};
    input.raw.resize(5);
    input.raw[1].emplace(72, 0.0).at(1) = 5.0;
    input.units.resize(5);
    input.units[1] = "count";
    input.valid_values.resize(5);
    input.valid_values[1].emplace(72, true).at(1) = false;
    input.meta.valid = true;
    input.meta.stale = false;
    input.meta.collected_at = std::chrono::steady_clock::now();
    const auto result = driver::force_field(input, caps, rclcpp::Time(10000000000LL));
    EXPECT_GT(result.header.stamp.sec, 0);
    EXPECT_EQ(result.fields, std::vector<std::string>{"fn"});
    EXPECT_EQ(result.rows, 12u);
    EXPECT_EQ(result.cols, 6u);
    EXPECT_EQ(result.layout.size(), 72u);
    ASSERT_EQ(result.sensors.size(), 5u);
    EXPECT_TRUE(result.sensors[0].raw.empty());
    ASSERT_EQ(result.sensors[1].raw.size(), 72u);
    EXPECT_DOUBLE_EQ(result.sensors[1].raw[0], 0.0);
    EXPECT_TRUE(std::isnan(result.sensors[1].raw[1]));
    ASSERT_EQ(result.units.size(), 5u);
    EXPECT_TRUE(result.units[0].empty());
    EXPECT_EQ(result.units[1], "count");
    input.units.pop_back();
    EXPECT_THROW(driver::force_field(input, caps, rclcpp::Time(0LL)), hand::ValidationError);
}

TEST_F(DriverTest, UnsupportedServicesAndCommandSubscriptionsAreAbsent) {
    make({rclcpp::Parameter("angles_hz", 0.0)});
    ASSERT_EQ(node->configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
    ASSERT_EQ(node->activate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
    const auto frames = requests.load();
    ASSERT_TRUE(until([&] { return client->count_subscribers(topic("command/angles")) == 1; }));
    const auto services = client->get_service_names_and_types();
    EXPECT_EQ(services.count(topic("get_current_limits")), 1u);
    EXPECT_EQ(services.count(topic("get_torques_limits")), 0u);
    EXPECT_EQ(services.count(topic("enable")), 0u);
    EXPECT_EQ(client->count_subscribers(topic("command/torques_limits")), 0u);
    EXPECT_EQ(requests.load(), frames);
}

TEST_F(DriverTest, AngleEchoCannotStartFromLaunchOrBeforeActivation) {
    make({rclcpp::Parameter("angle_echo_test", true)});
    ASSERT_EQ(node->configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
    EXPECT_EQ(node->activate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
    EXPECT_EQ(transports, 0);
    ASSERT_TRUE(node->set_parameter(rclcpp::Parameter("angle_echo_test", false)).successful);
    EXPECT_FALSE(node->set_parameter(rclcpp::Parameter("angle_echo_test", true)).successful);
    EXPECT_EQ(transports, 0);
}

TEST_F(DriverTest, ActiveEchoExcludesManagementAndRateChangesUntilStopped) {
    make({rclcpp::Parameter("angle_feedback", "command_feedback_only"), rclcpp::Parameter("angles_hz", 50.0)});
    ASSERT_EQ(node->configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
    ASSERT_EQ(node->activate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
    const auto enabled = node->set_parameter(rclcpp::Parameter("angle_echo_test", true));
    ASSERT_TRUE(enabled.successful) << enabled.reason;
    EXPECT_TRUE(node->set_parameter(rclcpp::Parameter("angle_echo_test", true)).successful);
    EXPECT_FALSE(node->set_parameter(rclcpp::Parameter("angles_hz", 80.0)).successful);
    srv::GetDeviceInfo::Request req;
    req.timeout_s = 0.5;
    auto response = call<srv::GetDeviceInfo>("get_device_info", req);
    ASSERT_TRUE(response);
    EXPECT_FALSE(response->success);
    EXPECT_NE(response->message.find("angle_echo_test"), std::string::npos);
    ASSERT_TRUE(node->set_parameter(rclcpp::Parameter("angle_echo_test", false)).successful);
    response = call<srv::GetDeviceInfo>("get_device_info", req);
    ASSERT_TRUE(response);
    EXPECT_TRUE(response->success) << response->message;
}

TEST_F(DriverTest, DynamicRatesAndPauseAreAppliedWithoutChangingGeneration) {
    make();
    node->configure();
    node->activate();
    const auto generation = sdk->get_health().connection_generation;
    const auto accepted = node->set_parameters_atomically(
        {rclcpp::Parameter("angles_hz", 50.0), rclcpp::Parameter("publish_rate_hz", 0.0)});
    ASSERT_TRUE(accepted.successful) << accepted.reason;
    EXPECT_EQ(sdk->get_health().connection_generation, generation);
    EXPECT_TRUE(sdk->get_health().polling_active);
    EXPECT_EQ(node->get_parameter("publish_rate_hz").as_double(), 0.0);
    const auto rejected = node->set_parameters_atomically(
        {rclcpp::Parameter("speeds_hz", 100.0), rclcpp::Parameter("publish_rate_hz", 60.0)});
    EXPECT_FALSE(rejected.successful);
    EXPECT_EQ(node->get_parameter("publish_rate_hz").as_double(), 0.0);
    EXPECT_TRUE(node->set_parameter(rclcpp::Parameter("publish_rate_hz", 100.0)).successful);
}
TEST_F(DriverTest, RuntimeDefaultsAndOverridesReachDirectAndDiscoveredSdkDevices) {
    make();
    const auto defaults = driver::read_config(*node);
    EXPECT_EQ(defaults.device.runtime_behavior, hand::RuntimeBehavior::kPython);
    EXPECT_EQ(defaults.device.identity_timeout, 200ms);
    EXPECT_FALSE(defaults.device.response_timeout);
    EXPECT_EQ(defaults.device.recovery_attempts, 3u);
    EXPECT_EQ(defaults.device.recovery_timeout, 5s);
    EXPECT_EQ(defaults.device.recovery_quiet, 200ms);
    EXPECT_TRUE(defaults.device.empty_polling_plan_disables);
    EXPECT_EQ(defaults.angle_feedback, "adaptive");
    EXPECT_FALSE(defaults.angle_echo_test);
    ASSERT_EQ(defaults.polling.size(), 1u);
    EXPECT_EQ(defaults.polling.front().angle_feedback, hand::AngleFeedbackPolicy::kAdaptive);
    EXPECT_TRUE(node->describe_parameter("publish_joint_states").read_only);
    const std::vector<rclcpp::Parameter> settings{
        rclcpp::Parameter("mailbox_capacity", int64_t(8)), rclcpp::Parameter("route_queue_capacity", int64_t(24)),
        rclcpp::Parameter("recovery_timeout_s", 3.0),      rclcpp::Parameter("transaction_timeout_s", 0.25),
        rclcpp::Parameter("recovery_retry_delay_s", 0.5),  rclcpp::Parameter("recovery_max_attempts", int64_t(4))};
    const auto accepted = node->set_parameters_atomically(settings);
    ASSERT_TRUE(accepted.successful) << accepted.reason;
    const auto next = driver::read_config(*node);
    EXPECT_EQ(next.device.read_waiter_capacity, 8u);
    EXPECT_EQ(next.device.route_queue_capacity, 24u);
    EXPECT_EQ(next.device.response_timeout, 250ms);
    EXPECT_EQ(next.runtime.read_waiter_capacity, 8u);
    EXPECT_EQ(next.runtime.route_queue_capacity, 24u);
    EXPECT_EQ(next.runtime.recovery_attempts, 4u);
    EXPECT_EQ(next.runtime.recovery_timeout, 3s);
    EXPECT_EQ(next.runtime.recovery_quiet, 500ms);
    EXPECT_EQ(next.runtime.response_timeout, 250ms);
    EXPECT_EQ(next.runtime.runtime_behavior, hand::RuntimeBehavior::kPython);
    EXPECT_EQ(driver::runtime_config(next.device, hand::Model::kO30).o30_layout, hand::O30Layout::kPythonV25);
    ASSERT_EQ(node->configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
    for (const auto &parameter : settings) {
        const auto result = node->set_parameter(parameter);
        EXPECT_FALSE(result.successful);
        EXPECT_NE(result.reason.find("cleanup"), std::string::npos) << result.reason;
    }
    EXPECT_EQ(transports, 0);
}
TEST_F(DriverTest, DynamicFeedbackAndDisabledPollingReachTheSdk) {
    make();
    ASSERT_EQ(node->configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
    ASSERT_EQ(node->activate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
    const auto generation = sdk->get_health().connection_generation;
    for (const auto &[name, policy] : std::map<std::string, hand::AngleFeedbackPolicy>{
             {"query_only", hand::AngleFeedbackPolicy::kQueryOnly},
             {"command_feedback_only", hand::AngleFeedbackPolicy::kCommandFeedbackOnly},
             {"adaptive", hand::AngleFeedbackPolicy::kAdaptive}}) {
        const auto result = node->set_parameter(rclcpp::Parameter("angle_feedback", name));
        ASSERT_TRUE(result.successful) << result.reason;
        const auto health = sdk->get_health();
        EXPECT_EQ(health.connection_generation, generation);
        EXPECT_TRUE(
            std::any_of(health.channels.begin(), health.channels.end(),
                        [expected = policy](const auto &channel) { return channel.feedback_policy == expected; }));
    }
    EXPECT_FALSE(node->set_parameter(rclcpp::Parameter("angle_feedback", "unknown")).successful);
    ASSERT_TRUE(node->set_parameter(rclcpp::Parameter("angles_hz", 0.0)).successful);
    EXPECT_FALSE(sdk->get_health().polling_active);
}
TEST_F(DriverTest, ForceSelectorsRespectExplicitFieldsAndDefaultFallback) {
    make();
    const auto settings =
        driver::read_config(*node, {rclcpp::Parameter("model", "l20lite"), rclcpp::Parameter("force_hz", 25.0),
                                    rclcpp::Parameter("force_px_hz", 50.0)});
    ASSERT_EQ(settings.polling.size(), 2u);
    const auto &force = settings.polling.back();
    EXPECT_EQ(force.semantic, hand::TelemetrySemantic::kForce);
    EXPECT_EQ(force.interval, 20ms);
    ASSERT_EQ(force.force_fields.size(), 3u);
    EXPECT_EQ(settings.force_rates.at("fn"), 25.0);
    EXPECT_EQ(settings.force_rates.at("fns"), 25.0);
    EXPECT_EQ(settings.force_rates.at("px"), 50.0);
    const auto single =
        driver::read_config(*node, {rclcpp::Parameter("model", "l20lite"), rclcpp::Parameter("force_fn_hz", 20.0)});
    ASSERT_EQ(single.polling.back().force_fields.size(), 1u);
    EXPECT_EQ(single.polling.back().force_fields.front().field, "fn");
    EXPECT_EQ(single.polling.back().force_fields.front().interval, 50ms);
    const auto classic = driver::read_config(*node, {rclcpp::Parameter("force_hz", 20.0)});
    EXPECT_EQ(classic.force_rates.at("fns"), 0.0);
    EXPECT_THROW(driver::read_config(*node, {rclcpp::Parameter("force_fns_hz", 5.0)}), hand::UnsupportedOperationError);
    EXPECT_THROW(
        driver::read_config(*node, {rclcpp::Parameter("force_hz", 5.0), rclcpp::Parameter("force_fn_hz", 2.0)}),
        hand::ValidationError);
    EXPECT_EQ(transports, 0);
}
TEST_F(DriverTest, HopProfilesPreserveAddressTransportAndDescriptorRates) {
    make();
    auto profile = [&](const char *model, const char *wire) {
        return driver::read_config(*node,
                                   {rclcpp::Parameter("angle_mapping_path", ""), rclcpp::Parameter("model", model),
                                    rclcpp::Parameter("protocol", "hop"), rclcpp::Parameter("hop_transport", wire),
                                    rclcpp::Parameter("hop_request_id", int64_t(35)),
                                    rclcpp::Parameter("force_hz", 10.0), rclcpp::Parameter("force_px_hz", 50.0)});
    };
    auto o30 = profile("o30", "can_fd");
    EXPECT_EQ(o30.device.address, 35u);
    EXPECT_EQ(o30.device.o30_layout, hand::O30Layout::kPythonV25);
    EXPECT_EQ(o30.device.runtime_behavior, hand::RuntimeBehavior::kPython);
    ASSERT_EQ(o30.polling.back().force_fields.size(), hand::kForceFields.size());
    auto caps = hand::declared_capabilities(o30.device);
    caps.observed_force_fields = caps.force_fields();
    for (auto &field : caps.observed_force_fields) {
        field.supported = field.name == "px" || field.name == "ft";
    }
    driver::resolve_polling(o30, caps);
    ASSERT_EQ(o30.polling.back().force_fields.size(), 2u);
    EXPECT_EQ(o30.force_rates.at("fn"), 0.0);
    EXPECT_EQ(o30.force_rates.at("ft"), 10.0);
    EXPECT_EQ(o30.force_rates.at("px"), 50.0);
    const auto l6 = profile("l6", "can_fd");
    EXPECT_EQ(l6.device.l6_protocol, hand::L6Protocol::kHopV004);
    EXPECT_EQ(l6.device.runtime_behavior, hand::RuntimeBehavior::kNative);
    EXPECT_TRUE(l6.polling.back().force_fields.empty());
    EXPECT_EQ(l6.polling.back().interval, 20ms);
    EXPECT_EQ(profile("o6", "can_fd").device.o6_protocol, hand::O6Protocol::kHopV004);
    EXPECT_EQ(profile("o6", "can").device.o6_protocol, hand::O6Protocol::kHopV004Can);
    EXPECT_THROW(profile("l6", "can"), hand::UnsupportedOperationError);
    EXPECT_THROW(profile("l20", "can_fd"), hand::ValidationError);
    EXPECT_THROW(driver::read_config(*node, {rclcpp::Parameter("hop_request_id", int64_t(1))}), hand::ValidationError);
    EXPECT_THROW(
        driver::read_config(*node, {rclcpp::Parameter("protocol", "hop"), rclcpp::Parameter("discover", true)}),
        hand::ValidationError);
    EXPECT_EQ(transports, 0);
}
TEST_F(DriverTest, UnsupportedForceRatesCanBeDisabledButNeverRedirectedToAnotherQuery) {
    make();
    ASSERT_EQ(node->configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
    const auto disabled =
        node->set_parameters_atomically({rclcpp::Parameter("force_xyz_hz", 0.0), rclcpp::Parameter("force_x_hz", 0.0)});
    ASSERT_TRUE(disabled.successful) << disabled.reason;
    const auto enabled =
        node->set_parameters_atomically({rclcpp::Parameter("force_xyz_hz", 1.0), rclcpp::Parameter("angles_hz", 0.0)});
    EXPECT_FALSE(enabled.successful);
    EXPECT_NE(enabled.reason.find("unsupported_operation"), std::string::npos) << enabled.reason;
    EXPECT_EQ(node->get_parameter("force_xyz_hz").as_double(), 0.0);
    EXPECT_GT(node->get_parameter("angles_hz").as_double(), 0.0);
    EXPECT_EQ(transports, 0);
}
TEST_F(DriverTest, UnknownModelBackendIsMockedBeforeIo) {
    make({rclcpp::Parameter("model", "o20")});
    EXPECT_EQ(node->configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
    EXPECT_EQ(transports, 0);
}
TEST_F(DriverTest, StaticParametersCanChangeAfterCleanup) {
    make();
    node->configure();
    node->cleanup();
    EXPECT_TRUE(node->set_parameter(rclcpp::Parameter("channel", "can2")).successful);
    EXPECT_EQ(node->get_parameter("channel").as_string(), "can2");
    EXPECT_EQ(transports, 0);
}
TEST(DiscoveryConfiguration, AdapterFieldsMapToRealSdkAndUnknownOptionsReject) {
    hand::DiscoveryConfig config;
    driver::apply_discovery_configuration(config,
                                          "backends: [pcan]\nl30_node_ids: [13]\npcan:\n  channels: [PCAN_USBBUS1]\n  "
                                          "probe_protocols: [can_fd]\n  library_path: libpcan.so\n",
                                          "/tmp");
    EXPECT_EQ(config.l30_node_ids.at(0), 13);
    EXPECT_EQ(config.pcan.channels.at(0), "PCAN_USBBUS1");
    EXPECT_EQ(config.pcan.library_path.value_or(std::filesystem::path{}).string(), "/tmp/libpcan.so");
    EXPECT_THROW(driver::apply_discovery_configuration(config, "pcan: {bus_options: {unmapped: 1}}"),
                 hand::UnsupportedOperationError);
    EXPECT_THROW(driver::apply_discovery_configuration(config, "l30_node_ids: [256]"), hand::ValidationError);
}

namespace {
    using Status = diagnostic_msgs::msg::DiagnosticStatus;

    std::string diagnostic_value(const Status &status, const std::string &key) {
        const auto found =
            std::find_if(status.values.begin(), status.values.end(), [&](const auto &item) { return item.key == key; });
        return found == status.values.end() ? "" : found->value;
    }

    // The v3 fault contract names each defined bit and groups reserved bits.
    std::vector<std::string> fault_codes(hand::Model model) {
        if (model == hand::Model::kL6) {
            return {"phase_b_over_current", "phase_c_over_current",   "phase_a_over_current", "overload_1",
                    "overload_2",           "motor_over_temperature", "mcu_over_temperature", "unknown_fault"};
        }
        if (model == hand::Model::kL20) {
            return {"motor_rotor_lock",         "over_current",     "motor_stall",     "voltage_abnormal",
                    "motor_self_test_abnormal", "over_temperature", "soft_rotor_lock", "motor_communication_abnormal"};
        }
        if (model == hand::Model::kO30) {
            return {"hand_layer_stall", "actuator_layer_stall", "over_current",      "over_temperature",
                    "unknown_fault",    "unknown_fault",        "actuator_abnormal", "actuator_offline"};
        }
        return {"voltage_abnormal", "magnetic_encoder_abnormal",
                "over_temperature", "over_current",
                "unknown_fault",    "load_overload",
                "unknown_fault",    "unknown_fault"};
    }

    hand::HandSnapshot fault_snapshot(size_t joint_count, uint8_t raw) {
        hand::HandSnapshot snapshot;
        snapshot.connection_generation = 8;
        auto &sample = snapshot.faults.emplace();
        sample.raw.assign(joint_count, raw);
        sample.meta.valid = true;
        sample.meta.stale = false;
        sample.meta.connection_generation = snapshot.connection_generation;
        sample.meta.sequence = raw + 1;
        sample.meta.collected_at = std::chrono::steady_clock::now() - 1s;
        return snapshot;
    }
} // namespace

TEST(Conversions, DiagnosticsDecodeAllFaultBytesByModelAndReportReservedBits) {
    for (auto model : hand::supported_models()) {
        const auto caps = hand::declared_capabilities(model, hand::HandSide::kLeft);
        const auto *channel = caps.telemetry_channel(hand::TelemetrySemantic::kFaults);
        ASSERT_NE(channel, nullptr);
        ASSERT_FALSE(channel->channels.empty());
        const auto first = std::string(channel->channels.front());
        hand::DeviceIdentity identity;
        identity.model = model;
        identity.protocol_version = "0.0.4";
        const auto codes = fault_codes(model);
        for (unsigned raw = 0; raw <= 255; ++raw) {
            const auto snapshot = fault_snapshot(channel->channels.size(), static_cast<uint8_t>(raw));
            const auto result =
                driver::fault_diagnostics("/hand", snapshot, caps, identity, rclcpp::Time(10000000000LL));
            EXPECT_EQ(result.name, "/hand: faults");
            EXPECT_EQ(result.level, raw == 0 ? Status::OK : Status::ERROR);
            EXPECT_EQ(diagnostic_value(result, "sequence"), std::to_string(raw + 1));
            EXPECT_FALSE(diagnostic_value(result, "collected_at.sec").empty());
            EXPECT_FALSE(diagnostic_value(result, "collected_at.nanosec").empty());
            EXPECT_EQ(result.values.size(), 3 + (raw == 0 ? 0 : channel->channels.size()));
            const auto text = diagnostic_value(result, first);
            std::map<std::string, bool> expected;
            for (size_t bit = 0; bit < codes.size(); ++bit) {
                expected[codes[bit]] |= (raw & (1u << bit)) != 0;
            }
            for (const auto &entry : expected) {
                EXPECT_EQ(text.find(entry.first + ":") != std::string::npos, entry.second)
                    << "raw=" << raw << ", code=" << entry.first;
            }
        }
    }
}

TEST(Conversions, LegacyUnknownStaleAndPreviousGenerationFaultsAreNotReportedAsCurrent) {
    const auto caps = hand::declared_capabilities(hand::Model::kO30, hand::HandSide::kLeft);
    const auto *channel = caps.telemetry_channel(hand::TelemetrySemantic::kFaults);
    ASSERT_NE(channel, nullptr);
    auto snapshot = fault_snapshot(channel->channels.size(), 0xff);
    const rclcpp::Time now(10000000000LL);
    hand::DeviceIdentity identity;
    identity.model = hand::Model::kO30;
    for (const auto &version : {"0.0.3", "0.0.5", "", "unknown"}) {
        identity.protocol_version = version;
        const auto result = driver::fault_diagnostics("/hand", snapshot, caps, identity, now);
        EXPECT_EQ(result.level, Status::STALE);
        const auto text = diagnostic_value(result, std::string(channel->channels.front()));
        EXPECT_EQ(text.find("actuator_offline"), std::string::npos);
        EXPECT_NE(text.find("unknown_status"), std::string::npos);
    }
    identity.protocol_version = "0.0.4";
    if (!snapshot.faults) {
        FAIL() << "expected a fault sample in the fixture";
    }
    auto &meta = snapshot.faults->meta;
    meta.stale = true;
    EXPECT_EQ(driver::fault_diagnostics("/hand", snapshot, caps, identity, now).level, Status::STALE);
    meta.stale = false;
    ++snapshot.connection_generation;
    EXPECT_EQ(driver::fault_diagnostics("/hand", snapshot, caps, identity, now).level, Status::STALE);
    snapshot.faults.reset();
    EXPECT_EQ(driver::fault_diagnostics("/hand", snapshot, caps, identity, now).level, Status::STALE);
}

TEST_F(DriverTest, UnsupportedFieldsStaySilentAndLatchedDescriptionTracksRecovery) {
    make({rclcpp::Parameter("angles_hz", 0.0), rclcpp::Parameter("diagnostic_rate_hz", 10.0)});
    node->configure();
    ASSERT_EQ(node->activate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
    const auto frames = requests.load();
    bool field_published = false;
    bool unsupported = false;
    msg::HandDeviceDescription description;
    auto field = client->create_subscription<msg::HandForceField>(
        topic("state/force_px"), driver::state_qos(),
        [&](const msg::HandForceField::ConstSharedPtr &) { field_published = true; });
    auto support = client->create_subscription<diagnostic_msgs::msg::DiagnosticArray>(
        topic("interface_support"), driver::metadata_qos(),
        [&](const diagnostic_msgs::msg::DiagnosticArray::ConstSharedPtr &array) {
            for (const auto &entry : array->status) {
                if (entry.name == topic("state/force_px")) {
                    unsupported = entry.level == Status::ERROR &&
                                  entry.message.find("unsupported_operation") != std::string::npos;
                }
            }
        });
    auto sub = client->create_subscription<msg::HandDeviceDescription>(
        topic("_internal/description"), driver::metadata_qos(),
        [&](const msg::HandDeviceDescription::ConstSharedPtr &value) { description = *value; });
    ASSERT_TRUE(until([&] { return unsupported && description.verified && field->get_publisher_count() == 0; }));
    EXPECT_EQ(requests.load(), frames);
    EXPECT_EQ(description.connection_generation, sdk->get_health().connection_generation);
    const auto previous_generation = description.connection_generation;
    srv::Recover::Request request;
    request.timeout_s = 1.5;
    const auto result = call<srv::Recover>("recover", request);
    ASSERT_TRUE(result);
    ASSERT_TRUE(result->success) << result->message;
    const auto recovered_frames = requests.load();
    ASSERT_TRUE(until([&] { return description.verified && description.connection_generation > previous_generation; }));
    EXPECT_EQ(description.connection_generation, sdk->get_health().connection_generation);
    EXPECT_EQ(requests.load(), recovered_frames);
    EXPECT_FALSE(field_published);
}

TEST_F(DriverTest, DiagnosticsExposeDecodedFaultsAndVerboseChannelMetrics) {
    make({rclcpp::Parameter("faults_hz", 20.0), rclcpp::Parameter("diagnostic_rate_hz", 10.0),
          rclcpp::Parameter("diagnostics_verbose", true)});
    node->configure();
    node->activate();
    bool faults = false;
    std::map<std::string, std::string> values;
    auto d = client->create_subscription<diagnostic_msgs::msg::DiagnosticArray>(
        "/diagnostics", rclcpp::QoS(10), [&](const diagnostic_msgs::msg::DiagnosticArray::ConstSharedPtr &array) {
            for (const auto &status : array->status) {
                if (status.name == std::string(node->get_fully_qualified_name()) + ": faults") {
                    faults = status.level == Status::ERROR &&
                             diagnostic_value(status, "thumb_flex").find("mcu_over_temperature") != std::string::npos;
                } else if (status.name.find("cpp_driver_test_") != std::string::npos) {
                    for (const auto &value : status.values) {
                        values[value.key] = value.value;
                    }
                }
            }
        });
    ASSERT_TRUE(until([&] { return faults && values.count("force_fn_achieved_hz"); }));
    EXPECT_EQ(values.at("transport_bus_errors"), "none");
    EXPECT_EQ(values.at("channel_angles_paused"), "False");
    EXPECT_EQ(values.at("angle_echo_test.running"), "false");
    EXPECT_EQ(values.at("angle_echo_test.completed"), "0");
    EXPECT_GT(std::stoull(values.at("ros_state_successes")), 0u);
    EXPECT_EQ(values.at("discrete_queue_depth"), "0");
    EXPECT_EQ(values.at("channel_angles_command_feedback_samples"), "0");
    EXPECT_EQ(values.at("channel_angles_feedback_policy"), "adaptive");
    EXPECT_GT(std::stod(values.at("last_successful_receive_at")), 0);
    EXPECT_EQ(values.at("unsupported_state_error_code"), "unsupported_operation");
}

TEST(ContainerConfiguration, NamespacesAndPhysicalAliasesCannotHideDuplicates) {
    EXPECT_EQ(driver::normalize_namespace("//left///hand/"), "/left/hand");
    EXPECT_EQ(driver::normalize_namespace("hand", "/robot"), "/robot/hand");
    EXPECT_THROW(driver::normalize_namespace("/"), hand::ValidationError);
    EXPECT_THROW(driver::normalize_namespace("/bad-name"), hand::ValidationError);
    driver::DriverConfig config;
    config.device.interface_name = "can3";
    const auto key = driver::physical_channel(config);
    config.transport_json = R"({"backend":"python_can","interface_type":"socketcan","interface_name":"can3"})";
    EXPECT_EQ(driver::physical_channel(config), key);
}

TEST(DiscoveryConfiguration, GeneratedSettingsRoundTripAdaptersBudgetsAndZeroDelays) {
    hand::DiscoveryConfig input;
    driver::apply_discovery_configuration(
        input,
        "backends: [pcan, slcan, minicanfd]\nchannels: [pcan:PCAN_USBBUS2]\ninter_request_delay_s: 0\n"
        "pcan: {channels: [PCAN_USBBUS2], probe_protocols: [can_fd], library_path: pcan.so}\n"
        "slcan: {channels: [/dev/ttyUSB0], protocol: canable_fd, startup_delay_s: 0}\n"
        "minicanfd: {linux_channels: {2: [1]}, library_path: mini.so, config: {nominal_bitrate: 1000000}}",
        "/tmp");
    const auto serialized = driver::discovery_configuration(input);
    hand::DiscoveryConfig output;
    driver::apply_discovery_configuration(output, serialized, "/different-directory");
    EXPECT_EQ(output.backends, input.backends);
    EXPECT_EQ(output.channels, input.channels);
    EXPECT_EQ(output.pcan.library_path, input.pcan.library_path);
    EXPECT_EQ(output.pcan.probe_protocols, input.pcan.probe_protocols);
    EXPECT_EQ(output.pcan.fd_timing.clock_hz, input.pcan.fd_timing.clock_hz);
    EXPECT_EQ(output.slcan.channels, input.slcan.channels);
    EXPECT_EQ(output.slcan.startup_delay, 0ms);
    EXPECT_EQ(output.inter_request_delay, 0ms);
    EXPECT_EQ(output.minicanfd.library_path, input.minicanfd.library_path);
    ASSERT_EQ(output.minicanfd.channels.size(), 1u);
    EXPECT_EQ(output.minicanfd.channels[0].device_index, 2u);
    EXPECT_EQ(output.minicanfd.channels[0].channel_index, 1u);
    EXPECT_EQ(driver::discovery_configuration(output), serialized);
}
