#include "linkerbot/can/message.hpp"
#include "linkerbot/hand/api/commands.hpp"
#include "linkerbot/hand/api/config.hpp"
#include "linkerbot/hand/api/device.hpp"
#include "linkerbot/hand/api/events.hpp"
#include "linkerbot/hand/capabilities.hpp"
#include "linkerbot/hand/errors.hpp"
#include "linkerbot/hand/health.hpp"
#include "linkerbot/hand/protocol/hop.hpp"
#include "linkerbot_hand_ros_cpp/can_settings.hpp"
#include "linkerbot_hand_ros_cpp/conversions.hpp"
#include "linkerbot_hand_ros_cpp/driver_config.hpp"
#include "linkerbot_hand_ros_cpp/hand_node.hpp"
#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <gtest/gtest.h>
#include <linkerbot/can/fake_transport.hpp>
#include <linkerbot_hand_msgs/srv/configure_can.hpp>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

namespace {
    namespace driver = linkerbot_hand_ros_cpp;
    namespace hand = linkerbot::hand;
    namespace can = linkerbot::can;
    namespace hop = hand::protocol::hop;
    using Service = linkerbot_hand_msgs::srv::ConfigureCAN;

    // Exercise the real HandDevice HOP transactions on an in-memory bus,
    // including a replacement facade when the firmware switches wire format.
    enum class Behavior { kImmediate, kAfterReboot, kRejectWrite, kWrongSerial, kWrongRequestId, kLostSaveAck };
    struct Firmware {
        explicit Firmware(Behavior action) : kBehavior(action) {}
        const Behavior kBehavior;
        std::atomic<int> writes{0};
        std::atomic<int> saves{0};
        std::mutex mutex;
        bool fd = true;
        std::array<uint8_t, 256> registers{1, 0, 0, 0, 0, 0, 2, 0, 1, 2};

        [[nodiscard]] std::array<uint8_t, 256> identity() const {
            std::array<uint8_t, 256> info{};
            auto put = [&](int offset, const std::string &text) {
                std::copy(text.begin(), text.end(), info.begin() + offset);
            };
            put(0, "LHO6");
            // Deliberately share the short serial component across both UIDs.
            put(0x39, !fd && kBehavior == Behavior::kWrongSerial ? "LHO6-2-123-R" : "LHO6-1-123-R");
            put(0x59, "HOP");
            put(0x61, "1.0.0");
            put(0xa1, "1.0.3");
            put(0xf1, "RIGHT");
            return info;
        }

        std::vector<can::Message> receive(const can::Message &frame) {
            const std::lock_guard<std::mutex> lock(mutex);
            const auto format = fd ? can::FrameFormat::kFd : can::FrameFormat::kClassic;
            if (frame.is_fd != fd || frame.format != format) {
                return {};
            }
            const uint8_t mi = frame.data[0] & 0x7fU;
            const auto offset = frame.data[1];
            const auto size = frame.data[2];
            std::vector<uint8_t> data(size, 0);
            if (mi == 0x41) {
                const auto info = identity();
                std::copy_n(info.begin() + offset, size, data.begin());
            } else if (mi == 0x35) {
                if (frame.dlc > 3 && offset == 6) {
                    ++writes;
                    if (kBehavior != Behavior::kRejectWrite) {
                        registers[6] = frame.data[3];
                        if (kBehavior == Behavior::kWrongRequestId) {
                            registers[0] = 2;
                        }
                        if (kBehavior != Behavior::kAfterReboot) {
                            fd = registers[6] == 2;
                        }
                    }
                } else if (frame.dlc > 3 && offset == 0x1e) {
                    ++saves;
                    if (kBehavior == Behavior::kLostSaveAck) {
                        return {};
                    }
                    registers[0x1e] = 1;
                }
                std::copy_n(registers.begin() + offset, size, data.begin());
            }
            auto reply = hop::build_message(frame.id, mi, offset, size, data, hop::rts_of(frame.data[0]));
            reply.is_fd = fd;
            reply.id = hop::expected_response_id(frame.id);
            return {reply};
        }
    };

    struct CanSession {
        explicit CanSession(Behavior behavior = Behavior::kImmediate) : firmware(std::make_shared<Firmware>(behavior)) {
            config.device.model = hand::Model::kO6;
            config.device.side = hand::HandSide::kRight;
            config.device.o6_protocol = hand::O6Protocol::kHopV004;
            config.transport_json = R"({"backend":"socketcan","channel":"can1"})";
            config.polling.emplace_back();
            factory = [bus = firmware](const hand::HandDeviceConfig &settings) {
                return std::make_unique<hand::HandDevice>(
                    settings, driver::hop_frame_factory([bus] {
                        auto transport = std::make_unique<can::FakeTransport>();
                        transport->on_request(1, [bus](const auto &frame) { return bus->receive(frame); });
                        return transport;
                    }));
            };
            device = factory(config.device);
            device->open();
            device->start_polling(config.polling);
            request.serial_number = "LHO6-1-123-R";
            request.action = "mode";
            request.mode = "can";
        }

        void run() { driver::configure_can(device, config, factory, request, response); }
        std::shared_ptr<Firmware> firmware;
        driver::DriverConfig config;
        driver::HandNode::DeviceFactory factory;
        std::unique_ptr<hand::HandDevice> device;
        Service::Request request;
        Service::Response response;
    };

} // namespace

TEST(CanSettings, ReadsWithoutSerialButGuardsEveryWrite) {
    CanSession session;
    session.request.serial_number.clear();
    session.request.action = "read";
    session.run();
    EXPECT_TRUE(session.response.success);
    EXPECT_TRUE(session.response.can_switch_mode);
    EXPECT_EQ(session.response.active_mode, "can_fd");
    EXPECT_EQ(session.response.mode, "can_fd");
    EXPECT_FALSE(session.response.brs);
    session.request.action = "save";
    EXPECT_THROW(session.run(), hand::IdentityMismatchError);
    EXPECT_FALSE(session.response.success);
    session.request.serial_number = "123";
    session.request.action = "mode";
    EXPECT_THROW(session.run(), hand::IdentityMismatchError);
    const auto identity = session.device->get_identity();
    if (!identity) {
        ADD_FAILURE() << "verified HOP identity missing";
        return;
    }
    session.request.serial_number = driver::device_info(*identity).serial_number;
    EXPECT_EQ(session.request.serial_number, "LHO6-1-123-R");
    session.request.action = "brs";
    session.request.brs = true;
    EXPECT_THROW(session.run(), hand::UnsupportedOperationError);
    session.request.action = "mode";
    session.config.discover = true;
    EXPECT_THROW(session.run(), hand::UnsupportedOperationError);
    EXPECT_FALSE(session.response.can_switch_mode);
    EXPECT_EQ(session.firmware->writes.load(), 0);
    EXPECT_EQ(session.firmware->saves.load(), 0);
    EXPECT_TRUE(session.device->get_health().polling_active);
}

TEST(CanSettings, FollowsBothFrameFormatsAndPersistsOnlyAfterVerification) {
    CanSession session;
    session.request.save = true;
    session.run();
    EXPECT_TRUE(session.response.success);
    EXPECT_TRUE(session.response.saved);
    EXPECT_EQ(session.response.mode, "can");
    EXPECT_EQ(session.response.active_mode, "can");
    EXPECT_EQ(session.config.device.interface_name, "can1");
    EXPECT_EQ(session.config.device.o6_protocol, hand::O6Protocol::kHopV004Can);
    EXPECT_TRUE(session.device->get_health().polling_active);
    session.request.mode = "can_fd";
    session.request.save = false;
    session.run();
    EXPECT_TRUE(session.response.success);
    EXPECT_FALSE(session.response.saved);
    EXPECT_EQ(session.response.active_mode, "can_fd");
    EXPECT_EQ(session.config.device.o6_protocol, hand::O6Protocol::kHopV004);
    EXPECT_TRUE(session.device->get_health().polling_active);
    EXPECT_EQ(session.firmware->writes.load(), 2);
    EXPECT_EQ(session.firmware->saves.load(), 1);
}

TEST(CanSettings, DistinguishesPendingRebootAndSavesWithoutRewriting) {
    CanSession session(Behavior::kAfterReboot);
    session.run();
    EXPECT_TRUE(session.response.success);
    EXPECT_EQ(session.response.mode, "can");
    EXPECT_EQ(session.response.active_mode, "can_fd");
    EXPECT_TRUE(session.device->get_health().polling_active);
    session.request.action = "save";
    session.run();
    EXPECT_TRUE(session.response.saved);
    EXPECT_EQ(session.firmware->writes.load(), 1);
    EXPECT_EQ(session.firmware->saves.load(), 1);
}

TEST(CanSettings, KeepsMiniCanFdOptionsAcrossModeChanges) {
    CanSession session;
    const std::string transport = R"({"backend":"vendor_canfd","device_index":1,"channel_index":0})";
    session.config.transport_json = transport;
    session.run();
    EXPECT_TRUE(session.response.success);
    EXPECT_EQ(session.response.active_mode, "can");
    EXPECT_EQ(session.config.transport_json, transport);
    session.request.mode = "can_fd";
    session.run();
    EXPECT_TRUE(session.response.success);
    EXPECT_EQ(session.response.active_mode, "can_fd");
    EXPECT_EQ(session.config.transport_json, transport);
    EXPECT_EQ(session.firmware->writes.load(), 2);
}

TEST(CanSettings, KeepsVerifiedOriginalConnectionAfterRejectedWrite) {
    CanSession session(Behavior::kRejectWrite);
    session.request.save = true;
    EXPECT_THROW(session.run(), hand::ProtocolError);
    EXPECT_FALSE(session.response.success);
    EXPECT_FALSE(session.response.saved);
    EXPECT_EQ(session.response.active_mode, "can_fd");
    EXPECT_TRUE(session.device->get_health().polling_active);
    EXPECT_EQ(session.firmware->writes.load(), 1);
    EXPECT_EQ(session.firmware->saves.load(), 0);
}

TEST(CanSettings, DoesNotAdoptOrPersistAnotherDevice) {
    CanSession session(Behavior::kWrongSerial);
    session.request.save = true;
    EXPECT_THROW(session.run(), hand::IdentityMismatchError);
    EXPECT_FALSE(session.response.success);
    EXPECT_FALSE(session.response.saved);
    EXPECT_FALSE(session.device->is_open());
    EXPECT_EQ(session.firmware->writes.load(), 1);
    EXPECT_EQ(session.firmware->saves.load(), 0);
}

TEST(CanSettings, NeverRepeatsUnconfirmedFlashSave) {
    CanSession session(Behavior::kLostSaveAck);
    session.request.action = "save";
    EXPECT_THROW(session.run(), hand::TimeoutError);
    EXPECT_FALSE(session.response.success);
    EXPECT_FALSE(session.response.saved);
    EXPECT_EQ(session.firmware->writes.load(), 0);
    EXPECT_EQ(session.firmware->saves.load(), 1);
}

TEST(CanSettings, ChecksTheFullRegisterBlockBeforeSaving) {
    CanSession session(Behavior::kWrongRequestId);
    session.request.save = true;
    EXPECT_THROW(session.run(), hand::ProtocolError);
    EXPECT_FALSE(session.response.success);
    EXPECT_FALSE(session.response.saved);
    EXPECT_FALSE(session.device->is_open());
    EXPECT_EQ(session.firmware->writes.load(), 1);
    EXPECT_EQ(session.firmware->saves.load(), 0);
}

TEST(CanSettings, RejectsInvalidRequestsAndVerifiesNoOpWithoutWriting) {
    CanSession session;
    session.request.mode = "classic";
    EXPECT_THROW(session.run(), hand::ValidationError);
    session.request.action = "unknown";
    EXPECT_THROW(session.run(), hand::ValidationError);
    session.request.action = "brs";
    session.request.brs = false;
    session.run();
    EXPECT_TRUE(session.response.success);
    EXPECT_FALSE(session.response.brs);
    EXPECT_EQ(session.firmware->writes.load(), 0);
    EXPECT_EQ(session.firmware->saves.load(), 0);
}

namespace {
    std::vector<can::Message> o30_reply(const can::Message &request) {
        const auto mi = hop::mi_of(request.data[0]);
        const auto rts = hop::rts_of(request.data[0]);
        std::array<uint8_t, 256> object{};
        if (mi == 0x41) {
            // Deployed 225-byte O30 identity. A single read returns several
            // HOP fragments, each with its own SI and payload length.
            auto put = [&](int offset, const std::string &value) {
                std::copy(value.begin(), value.end(), object.begin() + offset);
            };
            put(0, "O30");
            put(0x39, "O30-1-123-L");
            put(0x59, "HOP");
            put(0x61, "0.0.3");
            put(0x89, "1.1.0");
            put(0xD9, "left");
        }
        // Baseline V25 samples and the one-byte Flash completion are zero.
        std::vector<can::Message> replies;
        const size_t end = static_cast<size_t>(request.data[1]) + request.data[2];
        for (size_t start = request.data[1]; start < end; start += hop::kMaxHopPayload) {
            const auto count = std::min(hop::kMaxHopPayload, end - start);
            const auto *const first = object.begin() + static_cast<std::ptrdiff_t>(start);
            const std::vector<uint8_t> bytes(first, first + static_cast<std::ptrdiff_t>(count));
            auto reply = hop::build_message(request.id, mi, static_cast<uint8_t>(start), static_cast<uint8_t>(count),
                                            bytes, rts);
            reply.id = hop::expected_response_id(request.id);
            replies.push_back(reply);
        }
        return replies;
    }
} // namespace

TEST(CanSettings, O30V25SaveParametersRequiresAConfirmedFlashTransaction) {
    hand::HandDeviceConfig config;
    config.model = hand::Model::kO30;
    config.side = hand::HandSide::kLeft;
    config.address = 1;
    config.o30_layout = hand::O30Layout::kPythonV25;
    config.runtime_behavior = hand::RuntimeBehavior::kPython;
    can::FakeTransport *bus = nullptr;
    hand::HandDevice device(config, [&bus] {
        auto transport = std::make_unique<can::FakeTransport>();
        transport->on_request(1, o30_reply);
        bus = transport.get();
        return transport;
    });
    device.open();
    ASSERT_NE(bus, nullptr);
    const auto identity = device.get_identity();
    if (!identity) {
        ADD_FAILURE() << "verified HOP identity missing";
        return;
    }
    EXPECT_EQ(driver::device_info(*identity).serial_number, "O30-1-123-L");
    const auto caps = device.get_capabilities();
    ASSERT_TRUE(caps.operations.save_parameters);
    ASSERT_TRUE(caps.operations.acknowledged(hand::DeviceOperation::kSaveParameters));
    bus->clear_sent();
    const auto command = device.save_parameters();
    ASSERT_TRUE(command.wait_for(std::chrono::seconds(1)));
    EXPECT_EQ(command.stage(), hand::CommandStage::kAcknowledged);
    EXPECT_EQ(command.sent_frames(), 1U);
    const auto frames = bus->sent();
    ASSERT_EQ(frames.size(), 1U);
    const auto &write = frames.front();
    EXPECT_TRUE(write.is_fd);
    EXPECT_EQ(write.id, 1U);
    EXPECT_EQ(write.dlc, 4U);
    EXPECT_EQ(write.data[0], 0x35);
    EXPECT_EQ(write.data[1], 0x1E);
    EXPECT_EQ(write.data[2], 1U);
    EXPECT_EQ(write.data[3], 1U);
}
