#include "linkerbot_hand_ros_cpp/conversions.hpp"
#include <gtest/gtest.h>
#include <linkerbot/hand/api/config.hpp>
#include <linkerbot/hand/capabilities.hpp>
#include <linkerbot/hand/identity.hpp>
#include <string>

namespace {
    namespace driver = linkerbot_hand_ros_cpp;
    namespace hand = linkerbot::hand;

    template <class Entries> std::string semantics(const Entries &entries) {
        std::string names;
        for (const auto &entry : entries) {
            if (!names.empty()) {
                names += ",";
            }
            names += entry.semantic;
        }
        return names;
    }

} // namespace

// These contracts come from the configured, unactivated Python ROS driver.
// None of the conversions creates an SDK transport.
TEST(RosDescription, CompactO30ExcludesUninstalledObjects) {
    hand::HandDeviceConfig config;
    config.model = hand::Model::kO30;
    config.side = hand::HandSide::kLeft;
    config.o30_layout = hand::O30Layout::kPythonV25;
    config.runtime_behavior = hand::RuntimeBehavior::kPython;
    const auto caps = driver::ros_capabilities(hand::declared_capabilities(config));
    const auto message = driver::device_description(caps, {}, 0);
    EXPECT_EQ(message.model, "O30");
    EXPECT_EQ(message.protocol, "hop");
    EXPECT_EQ(message.transport, "can_fd");
    EXPECT_EQ(message.joints.size(), 20U);
    EXPECT_EQ(semantics(message.commands), "speeds,current_limits,stall_detection_times,stall_hold_currents");
    EXPECT_EQ(semantics(message.streams),
              "angles,measured_speeds,configured_speeds,temperatures,force,currents,current_limits,faults,"
              "stall_detection_times,stall_hold_currents");
    EXPECT_EQ(driver::device_description(driver::ros_capabilities(caps), {}, 0), message);
}

TEST(RosDescription, L20DefersSensorLayoutUntilVerification) {
    const auto caps = driver::ros_capabilities(hand::declared_capabilities(hand::Model::kL20, hand::HandSide::kLeft));
    const auto message = driver::device_description(caps, {}, 0);
    EXPECT_EQ(message.model, "L20");
    EXPECT_EQ(message.protocol, "legacy");
    EXPECT_EQ(message.transport, "can");
    EXPECT_EQ(message.tactile_state, "undiscovered");
    EXPECT_TRUE(message.sensors.empty());
    EXPECT_EQ(semantics(message.streams), "angles,measured_speeds,currents,force,temperatures,faults");
    hand::DeviceIdentity identity;
    identity.model = hand::Model::kL20;
    identity.side = hand::HandSide::kLeft;
    const auto verified = driver::device_description(caps, identity, 1);
    EXPECT_TRUE(verified.verified);
    EXPECT_EQ(verified.tactile_state, "available");
    EXPECT_EQ(verified.sensors.size(), 5U);
}

TEST(RosDescription, SixAxisHopKeepsActualSdkControlRanges) {
    hand::HandDeviceConfig config;
    config.model = hand::Model::kL6;
    config.side = hand::HandSide::kLeft;
    config.l6_protocol = hand::L6Protocol::kHopV004;
    const auto caps = driver::ros_capabilities(hand::declared_capabilities(config));
    const auto message = driver::device_description(caps, {}, 0);
    EXPECT_EQ(message.model, "L6");
    EXPECT_EQ(message.protocol, "hop");
    EXPECT_EQ(message.transport, "can_fd");
    EXPECT_EQ(semantics(message.commands), "speeds,current_limits");
    ASSERT_FALSE(message.streams.empty());
    ASSERT_EQ(message.streams.front().semantic, "angles");
    EXPECT_DOUBLE_EQ(message.streams.front().stale_after_s, 1.0 / 15.0);
    ASSERT_EQ(message.joints.size(), 6U);
    EXPECT_EQ(message.joints.front().raw_range.maximum, caps.joints.front().raw_angle_range.maximum);
    EXPECT_EQ(message.tactile_state, "undiscovered");
}
