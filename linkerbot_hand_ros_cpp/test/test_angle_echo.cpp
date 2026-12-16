#include "fake_hand.hpp"
#include "linkerbot_hand_ros_cpp/angle_echo_test.hpp"
#include "linkerbot_hand_ros_cpp/driver_config.hpp"
#if __has_include(<bits/chrono.h>)
#include <bits/chrono.h>
#endif
#include <chrono>
#include <cstdint>
#include <gtest/gtest.h>
#include <linkerbot/can/fake_transport.hpp>
#include <linkerbot/can/message.hpp>
#include <linkerbot/hand/api/config.hpp>
#include <linkerbot/hand/api/device.hpp>
#include <linkerbot/hand/api/events.hpp>
#include <linkerbot/hand/capabilities.hpp>
#include <linkerbot/hand/l6/frame.hpp>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

namespace {
    namespace driver = linkerbot_hand_ros_cpp;
    namespace hand = linkerbot::hand;
    using namespace std::chrono_literals;
    using Message = linkerbot::can::Message;

    bool angle_command(const Message &request) { return request.data[0] == hand::l6::kAngleOpcode && request.dlc == 7; }

    template <class Predicate> bool until(Predicate predicate, std::chrono::milliseconds timeout = 2s) {
        const auto deadline = std::chrono::steady_clock::now() + timeout;
        while (!predicate()) {
            if (std::chrono::steady_clock::now() >= deadline) {
                return false;
            }
            std::this_thread::sleep_for(2ms);
        }
        return true;
    }

    class AngleEchoTest : public testing::Test {
    protected:
        driver::DriverConfig config;
        linkerbot::can::FakeTransport *transport = nullptr;
        std::unique_ptr<hand::HandDevice> device;
        driver::AngleEchoTest echo;

        void SetUp() override {
            config.device.runtime_behavior = hand::RuntimeBehavior::kPython;
            config.device.model = hand::Model::kL6;
            config.device.side = hand::HandSide::kLeft;
            config.device.interface_name = "fake-angle-echo";
            config.device.angle_mapping_path = "/tmp/linkerbot-ros-cpp-test-mapping-unused.toml";
            config.angle_feedback = "command_feedback_only";
            config.angles_hz = 50;
            device = std::make_unique<hand::HandDevice>(config.device, [this] {
                auto fake = std::make_unique<linkerbot::can::FakeTransport>();
                transport = fake.get();
                fake->on_request(hand::l6::kLeftArbitrationId, driver::test::reply);
                return fake;
            });
            device->open();
            hand::PollingChannel channel;
            channel.semantic = hand::TelemetrySemantic::kAngles;
            channel.angle_feedback = hand::AngleFeedbackPolicy::kCommandFeedbackOnly;
            channel.interval = 20ms;
            config.polling = {channel};
            device->start_polling(config.polling);
            transport->clear_sent();
        }

        void TearDown() override {
            transport->release_tx_gate();
            echo.stop(2s);
            device->close();
        }

        std::vector<uint8_t> targets() const {
            std::vector<uint8_t> values;
            for (const auto &message : transport->sent()) {
                if (angle_command(message)) {
                    values.push_back(message.data[1]);
                }
            }
            return values;
        }

        void drop_feedback() {
            transport->on_request(hand::l6::kLeftArbitrationId, [](const Message &request) {
                return angle_command(request) ? std::vector<Message>{} : driver::test::reply(request);
            });
        }
    };

} // namespace

TEST_F(AngleEchoTest, RequiresExplicitStartAndFeedbackPolicy) {
    EXPECT_FALSE(echo.enabled());
    EXPECT_FALSE(echo.status().running);
    EXPECT_THROW(echo.renew(), std::runtime_error);
    config.angle_feedback = "query_only";
    EXPECT_THROW(echo.start(*device, config), std::runtime_error);
    config.angle_feedback = "adaptive";
    config.polling.front().angle_feedback = hand::AngleFeedbackPolicy::kQueryOnly;
    EXPECT_THROW(echo.start(*device, config), std::runtime_error);
    config.polling.front().angle_feedback = hand::AngleFeedbackPolicy::kAdaptive;
    config.angles_hz = 0;
    EXPECT_THROW(echo.start(*device, config), std::runtime_error);
    EXPECT_FALSE(echo.enabled());
    EXPECT_TRUE(targets().empty());
}

TEST_F(AngleEchoTest, UsesEachNewMeasurementAndPreservesPolling) {
    transport->on_request(hand::l6::kLeftArbitrationId, [](const Message &request) {
        auto responses = driver::test::reply(request);
        if (angle_command(request)) {
            ++responses.front().data[1];
        }
        return responses;
    });
    echo.start(*device, config);
    ASSERT_TRUE(until([this] { return echo.status().completed >= 3; }));
    echo.renew();
    echo.stop(2s);
    const auto sent = targets();
    ASSERT_GE(sent.size(), 3U);
    EXPECT_EQ(sent[0], 64);
    EXPECT_EQ(sent[1], 65);
    EXPECT_EQ(sent[2], 66);
    const auto status = echo.status();
    EXPECT_FALSE(status.running);
    EXPECT_TRUE(status.error.empty()) << status.error;
    EXPECT_GT(status.achieved_hz, 0);
    EXPECT_TRUE(device->get_health().polling_active);
    std::this_thread::sleep_for(50ms);
    EXPECT_EQ(targets(), sent);
    EXPECT_DOUBLE_EQ(echo.status().achieved_hz, status.achieved_hz);
}

TEST_F(AngleEchoTest, DispatchAndQueryAreNotCommandFeedback) {
    drop_feedback();
    config.device.shutdown_timeout = 400ms;
    echo.start(*device, config);
    ASSERT_TRUE(until([this] { return !targets().empty(); }));
    (void)device->get_angles(1s);
    ASSERT_TRUE(until([this] { return !echo.status().running; }));
    EXPECT_TRUE(echo.enabled());
    EXPECT_EQ(echo.status().completed, 0U);
    EXPECT_FALSE(echo.status().error.empty());
    EXPECT_THROW(echo.renew(), std::runtime_error);
    EXPECT_THROW(echo.start(*device, config), std::runtime_error);
    EXPECT_EQ(targets().size(), 1U);
    echo.stop(2s);
    EXPECT_FALSE(echo.enabled());
}

TEST_F(AngleEchoTest, CancelInterruptsFeedbackWait) {
    drop_feedback();
    config.device.shutdown_timeout = 10s;
    echo.start(*device, config);
    ASSERT_TRUE(until([this] { return !targets().empty(); }));
    echo.cancel();
    EXPECT_THROW(echo.renew(), std::runtime_error);
    echo.stop(1s);
    EXPECT_FALSE(echo.enabled());
    EXPECT_EQ(targets().size(), 1U);
    EXPECT_EQ(echo.status().completed, 0U);
}

TEST_F(AngleEchoTest, StopRetainsOwnershipUntilPendingCommandFinishes) {
    transport->arm_tx_gate();
    echo.start(*device, config);
    ASSERT_TRUE(transport->wait_until_tx_entered(2s));
    EXPECT_THROW(echo.stop(1ms), std::runtime_error);
    EXPECT_TRUE(echo.enabled());
    EXPECT_THROW(echo.renew(), std::runtime_error);
    transport->release_tx_gate();
    echo.stop(2s);
    EXPECT_FALSE(echo.enabled());
    EXPECT_EQ(targets().size(), 1U);
}

TEST_F(AngleEchoTest, ConnectionLossLatchesFailure) {
    echo.start(*device, config);
    ASSERT_TRUE(until([this] { return echo.status().completed > 0; }));
    transport->fail_reads("connection lost");
    ASSERT_TRUE(until([this] { return !echo.status().running; }, 3s));
    EXPECT_TRUE(echo.enabled());
    EXPECT_FALSE(echo.status().error.empty());
    EXPECT_THROW(echo.renew(), std::runtime_error);
}

TEST_F(AngleEchoTest, RenewalExtendsLeaseAndExpiryInterruptsLongPeriod) {
    config.angles_hz = 0.05;
    echo.start(*device, config);
    ASSERT_TRUE(until([this] { return echo.status().completed == 1; }));
    std::this_thread::sleep_for(1s);
    const auto renewed = std::chrono::steady_clock::now();
    echo.renew();
    ASSERT_TRUE(until([this] { return !echo.status().running; }, 7s));
    EXPECT_GE(std::chrono::steady_clock::now() - renewed, 5s);
    EXPECT_NE(echo.status().error.find("续租超时"), std::string::npos);
    EXPECT_TRUE(echo.enabled());
    EXPECT_THROW(echo.renew(), std::runtime_error);
    EXPECT_EQ(targets().size(), 1U);
}
