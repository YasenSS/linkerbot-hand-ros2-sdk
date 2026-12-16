#include "linkerbot_hand_ros_cpp/can_settings.hpp"
#include "linkerbot/can/message.hpp"
#include "linkerbot/can/transport.hpp"
#include "linkerbot/hand/api/can_configuration.hpp"
#include "linkerbot/hand/api/commands.hpp"
#include "linkerbot/hand/api/config.hpp"
#include "linkerbot/hand/api/device.hpp"
#include "linkerbot/hand/capabilities.hpp"
#include "linkerbot/hand/errors.hpp"
#include "linkerbot/hand/health.hpp"
#include "linkerbot_hand_ros_cpp/conversions.hpp"
#include "linkerbot_hand_ros_cpp/driver_config.hpp"
#include "linkerbot_hand_ros_cpp/hand_node.hpp"
#include <chrono>
#include <exception>
#include <fstream>
#include <linkerbot_hand_msgs/srv/configure_can.hpp>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#ifdef __linux__
#include <linkerbot/can/socketcan_transport.hpp>
#include <linux/can.h>
#endif

namespace linkerbot_hand_ros_cpp {
    namespace {
        namespace can = linkerbot::can;
        using Service = linkerbot_hand_msgs::srv::ConfigureCAN;
        using Mode = hand::HopCanInterfaceMode;
        using Settings = hand::HopCanConfiguration;
        constexpr std::string_view kSocketPrefix = "socketcan:";

        class HopFrameTransport final : public can::CANTransport {
        public:
            explicit HopFrameTransport(std::unique_ptr<can::CANTransport> transport)
                : transport_(std::move(transport)) {
                if (!transport_) {
                    throw hand::InternalError("HOP transport factory returned null");
                }
            }
            std::optional<can::Message> read() override { return transport_->read(); }
            void close() override { transport_->close(); }
            void write(const can::Message &message) override {
                auto frame = message;
                if (frame.format == can::FrameFormat::kUnspecified) {
                    frame.format = frame.is_fd ? can::FrameFormat::kFd : can::FrameFormat::kClassic;
                }
                transport_->write(frame);
            }

        private:
            std::unique_ptr<can::CANTransport> transport_;
        };

        bool socket_supports_fd(const std::string &name) {
#ifdef __linux__
            // Same read-only MTU check as the SDK's SocketCAN discovery.
            if (name.find('/') != std::string::npos) {
                return false;
            }
            std::ifstream file("/sys/class/net/" + name + "/mtu");
            unsigned mtu = 0;
            return (file >> mtu) && mtu >= CANFD_MTU;
#else
            (void)name;
            return false;
#endif
        }

        bool can_switch(const DriverConfig &config, const hand::DeviceCapabilities &caps,
                        const HandNode::DeviceFactory &factory) {
            if (config.discover || !caps.operations.write_can_configuration || caps.model != hand::Model::kO6 ||
                config.device.model != caps.model || config.device.o6_protocol == hand::O6Protocol::kClassic) {
                return false;
            }
            const auto channel = physical_channel(config);
            if (channel.rfind(kSocketPrefix, 0) == 0) {
                return factory || caps.transport.kind == hand::TransportKind::kCanFd ||
                       socket_supports_fd(channel.substr(kSocketPrefix.size()));
            }
            return channel.rfind("minicanfd:", 0) == 0;
        }

        const char *mode_name(Mode mode) { return mode == Mode::kCanFd ? "can_fd" : "can"; }

        Mode active_mode(const hand::DeviceCapabilities &caps) {
            return caps.transport.kind == hand::TransportKind::kCanFd ? Mode::kCanFd : Mode::kCan20;
        }

        void describe(Service::Response &response, Mode wire, const Settings &settings) {
            response.active_mode = mode_name(wire);
            response.mode = mode_name(settings.interface_mode);
            response.brs = settings.brs;
        }

        bool matches(const Settings &actual, const Settings &expected) {
            return actual.request_id == expected.request_id && actual.interface_mode == expected.interface_mode &&
                   actual.brs == expected.brs && actual.nominal_bitrate == expected.nominal_bitrate &&
                   actual.data_bitrate == expected.data_bitrate;
        }

        void check_serial(const hand::HandDevice &device, const std::string &serial) {
            const auto identity = device.get_identity();
            if (serial.empty() || !device.get_health().identity_verified || !identity ||
                ros_serial_number(*identity) != serial) {
                throw hand::IdentityMismatchError("CAN configuration requires the verified device serial number");
            }
        }

        Settings target_settings(const Service::Request &request, Settings target, bool switch_supported) {
            if (request.action == "mode") {
                if (request.mode != "can" && request.mode != "can_fd") {
                    throw hand::ValidationError("CAN mode must be can or can_fd");
                }
                const auto mode = request.mode == "can_fd" ? Mode::kCanFd : Mode::kCan20;
                if (mode != target.interface_mode && !switch_supported) {
                    throw hand::UnsupportedOperationError(
                        "cannot verify both HOP frame formats on this device/adapter");
                }
                target.interface_mode = mode;
            } else if (request.action == "brs") {
                if (request.brs != target.brs) {
                    throw hand::UnsupportedOperationError("the C++ SDK cannot write BRS");
                }
            } else if (request.action != "save") {
                throw hand::ValidationError("unknown CAN configuration action");
            }
            if (target.interface_mode == Mode::kCan20 && target.brs) {
                throw hand::ValidationError("disable BRS before selecting classic CAN");
            }
            return target;
        }

        struct Alternate {
            DriverConfig config;
            std::unique_ptr<hand::HandDevice> device;
        };

        Alternate prepare_alternate(const DriverConfig &config, const HandNode::DeviceFactory &factory,
                                    const Settings &target) {
            // Reuse the original channel, adapter options and host bitrates.
            auto replacement = config;
            auto &next = replacement.device;
            const auto channel = physical_channel(config);
            if (channel.rfind(kSocketPrefix, 0) == 0) {
                next.interface_name = channel.substr(kSocketPrefix.size());
                replacement.transport_json.clear();
            }
            next.address = target.request_id;
            next.o6_protocol =
                target.interface_mode == Mode::kCanFd ? hand::O6Protocol::kHopV004 : hand::O6Protocol::kHopV004Can;
            auto alternate = factory ? factory(next) : make_device(replacement);
            if (!alternate) {
                throw hand::InternalError("CAN device factory returned null");
            }
            const auto caps = alternate->get_capabilities();
            if (caps.model != next.model || caps.side != next.side || active_mode(caps) != target.interface_mode ||
                !caps.operations.read_can_configuration || caps.transport.request_id != next.address) {
                throw hand::UnsupportedOperationError("alternate CAN profile cannot verify the target configuration");
            }
            validate_polling(config.polling, caps);
            return {std::move(replacement), std::move(alternate)};
        }

        Settings verify_connection(hand::HandDevice &device, const std::string &serial, const Settings &before,
                                   const Settings &target) {
            check_serial(device, serial);
            const auto current = device.get_can_configuration();
            if (!matches(current, target) && !matches(current, before)) {
                throw hand::ProtocolError("unexpected CAN request ID, BRS or bitrates after mode change");
            }
            return current;
        }

        // A failed write can mean an ACK was lost after the frame format
        // changed. Only read during recovery and preserve the original failure.
        Settings reconnect(std::unique_ptr<hand::HandDevice> &device, DriverConfig &config, Alternate &alternate,
                           const std::string &serial, const Settings &before, const Settings &target,
                           bool changed_wire) {
            if (!changed_wire) {
                try {
                    (void)device->refresh_device_info();
                    return verify_connection(*device, serial, before, target);
                } catch (const hand::HandError &error) {
                    const bool lost_wire = error.code() == hand::ErrorCode::kTimeout ||
                                           error.code() == hand::ErrorCode::kTransport ||
                                           error.code() == hand::ErrorCode::kDeviceNotReady;
                    if (!alternate.device || !lost_wire) {
                        throw;
                    }
                }
            }
            device->close();
            if (!alternate.device) {
                throw hand::ProtocolError("device changed to an unexpected CAN frame format");
            }
            alternate.device->open();
            const auto current = verify_connection(*alternate.device, serial, before, target);
            validate_polling(config.polling, alternate.device->get_capabilities());
            config = std::move(alternate.config);
            device = std::move(alternate.device);
            return current;
        }

        void change_mode(std::unique_ptr<hand::HandDevice> &device, DriverConfig &config,
                         const HandNode::DeviceFactory &factory, const std::string &serial, const Settings &before,
                         const Settings &target, Service::Response &response) {
            Alternate alternate;
            if (active_mode(device->get_capabilities()) != target.interface_mode) {
                alternate = prepare_alternate(config, factory, target);
            }
            const bool polling = device->get_health().polling_active;
            std::exception_ptr failure;
            Settings current;
            try {
                if (polling) {
                    device->stop_polling();
                }
                bool changed_wire = false;
                response.mode.clear();
                response.active_mode.clear();
                try {
                    // Defer Flash until the owning facade has verified the serial
                    // number and the full configuration on the actual wire.
                    const auto result = device->set_can_interface_mode(target.interface_mode);
                    changed_wire = result.active_format_changed;
                    if (!matches(result.before, before) || !matches(result.after, target)) {
                        throw hand::ProtocolError("CAN mode switch returned inconsistent settings");
                    }
                } catch (...) {
                    failure = std::current_exception();
                }
                current = reconnect(device, config, alternate, serial, before, target, changed_wire);
                describe(response, active_mode(device->get_capabilities()), current);
                if (polling) {
                    device->start_polling(config.polling);
                }
            } catch (...) {
                device->close();
                throw;
            }
            if (failure) {
                std::rethrow_exception(failure);
            }
            if (!matches(current, target)) {
                throw hand::ProtocolError("device did not retain the requested CAN mode");
            }
            response.message = response.mode == response.active_mode
                                   ? "CAN mode verified and driver connection restored"
                                   : "CAN register updated; rediscover after reboot to use the new frame format";
        }

        void persist(hand::HandDevice &device, const Settings &target, Service::Response &response) {
            const auto caps = device.get_capabilities();
            if (caps.operations.acknowledged(hand::DeviceOperation::kSaveParameters)) {
                const auto command = device.save_parameters();
                if (!command.wait_for(std::chrono::seconds(1)) ||
                    command.stage() != hand::CommandStage::kAcknowledged) {
                    throw hand::ProtocolError("CAN Flash save was not acknowledged; no retry sent");
                }
            } else {
                // O30 has no general save command. With the already verified
                // mode selected the SDK skips the mode write and saves once.
                const auto result = device.set_can_interface_mode(target.interface_mode, true);
                if (result.active_format_changed) {
                    device.close();
                    throw hand::ProtocolError("CAN wire format changed during save; rediscover the device");
                }
                if (result.write_sent || !result.saved_to_flash || !matches(result.after, target)) {
                    throw hand::ProtocolError("CAN Flash save was not confirmed");
                }
            }
            if (!matches(device.get_can_configuration(), target)) {
                throw hand::ProtocolError("CAN configuration changed during Flash save");
            }
            response.saved = true;
        }
    } // namespace

    hand::HandDevice::TransportFactory hop_frame_factory(hand::HandDevice::TransportFactory factory) {
        return [factory = std::move(factory)] { return std::make_unique<HopFrameTransport>(factory()); };
    }

    std::unique_ptr<hand::HandDevice> make_o6_socketcan(const hand::HandDeviceConfig &config) {
#ifdef __linux__
        const bool fd = config.o6_protocol == hand::O6Protocol::kHopV004;
        auto factory = hop_frame_factory([name = config.interface_name, fd] {
            return std::make_unique<can::SocketCANTransport>(name, fd || socket_supports_fd(name));
        });
        return std::make_unique<hand::HandDevice>(config, std::move(factory));
#else
        return std::make_unique<hand::HandDevice>(config);
#endif
    }

    void configure_can(std::unique_ptr<hand::HandDevice> &device, DriverConfig &config,
                       const HandNode::DeviceFactory &factory, const Service::Request &request,
                       Service::Response &response) {
        response = Service::Response{};
        const auto caps = device->get_capabilities();
        if (!caps.operations.read_can_configuration) {
            throw hand::UnsupportedOperationError("device does not support reading CAN configuration");
        }
        const auto before = device->get_can_configuration();
        describe(response, active_mode(caps), before);
        // L6 HOP and O30 only have a CAN FD backend. Discovery currently
        // provides no alternate O6 HOP transport recipe.
        response.can_switch_mode = can_switch(config, caps, factory);
        if (request.action == "read") {
            response.success = true;
            return;
        }
        check_serial(*device, request.serial_number);
        const auto target = target_settings(request, before, response.can_switch_mode);
        const bool save = request.save || request.action == "save";
        if (save && !caps.operations.write_can_configuration) {
            throw hand::UnsupportedOperationError("device cannot save CAN configuration");
        }
        if (caps.transport.request_id && *caps.transport.request_id != before.request_id) {
            throw hand::ProtocolError("device CAN request ID differs from the active endpoint");
        }
        (void)device->refresh_device_info();
        check_serial(*device, request.serial_number);
        if (!matches(device->get_can_configuration(), before)) {
            throw hand::ProtocolError("CAN configuration changed before request execution");
        }
        if (!matches(target, before)) {
            change_mode(device, config, factory, request.serial_number, before, target, response);
        }
        if (save) {
            persist(*device, target, response);
        }
        response.success = true;
    }
} // namespace linkerbot_hand_ros_cpp
