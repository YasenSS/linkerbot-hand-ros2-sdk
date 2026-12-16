#include "linkerbot_hand_ros_cpp/driver_config.hpp"
#include "linkerbot/can/pcan_transport.hpp"
#include "linkerbot/can/vendor_canfd_transport.hpp"
#include "linkerbot/hand/api/config.hpp"
#include "linkerbot/hand/api/device.hpp"
#include "linkerbot/hand/api/events.hpp"
#include "linkerbot/hand/capabilities.hpp"
#include "linkerbot/hand/discovery.hpp"
#include "linkerbot/hand/errors.hpp"
#include "linkerbot_hand_ros_cpp/can_settings.hpp"
#include "linkerbot_hand_ros_cpp/conversions.hpp"
#include <algorithm>
#include <array>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <initializer_list>
#include <iterator>
#include <json/reader.h>
#include <json/value.h>
#include <limits>
#include <linkerbot/hand/adapter_transport.hpp>
#include <map>
#include <memory>
#include <optional>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <rclcpp/parameter.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <set>
#include <string>
#include <utility>
#include <vector>
#include <yaml-cpp/node/node.h>
#include <yaml-cpp/node/parse.h>
#include <yaml-cpp/yaml.h> // IWYU pragma: keep

namespace linkerbot_hand_ros_cpp {
    namespace {
        struct Rate {
            const char *name{};
            hand::TelemetrySemantic semantic{};
            double initial{};
        };
        const std::array<Rate, 7> kRates = {{
            {"angles_hz", hand::TelemetrySemantic::kAngles, 100.0},
            {"speeds_hz", hand::TelemetrySemantic::kMeasuredSpeeds, 0.0},
            {"current_hz", hand::TelemetrySemantic::kCurrents, 0.0},
            {"temperature_hz", hand::TelemetrySemantic::kTemperatures, 0.0},
            {"faults_hz", hand::TelemetrySemantic::kFaults, 0.0},
            {"voltage_hz", hand::TelemetrySemantic::kVoltages, 0.0},
            {"torques_hz", hand::TelemetrySemantic::kTorques, 0.0},
        }};
        constexpr auto kDefaultTransport = R"({"backend":"socketcan","channel":"can0"})";
        std::string trim(const std::string &value) {
            const auto first = value.find_first_not_of(" \t\r\n");
            return first == std::string::npos ? "" : value.substr(first, value.find_last_not_of(" \t\r\n") - first + 1);
        }
        std::chrono::milliseconds interval(double hz) {
            return std::chrono::milliseconds(static_cast<int64_t>(std::ceil(1000.0 / hz)));
        }
        // Leave room for adding validated durations to a steady-clock deadline.
        constexpr double kMaxTimeoutSeconds =
            std::chrono::duration<double>(std::chrono::steady_clock::duration::max() / 2).count();
        double positive_seconds(double value, const std::string &name) {
            if (!std::isfinite(value) || value <= 0.0 || value > kMaxTimeoutSeconds) {
                throw hand::ValidationError(name + " must be positive and fit a steady-clock duration");
            }
            return value;
        }
        std::chrono::milliseconds duration(double value, const std::string &name) {
            return std::chrono::milliseconds(static_cast<int64_t>(std::ceil(1000.0 * positive_seconds(value, name))));
        }
    } // namespace

    hand::Model parse_model(const std::string &input) {
        std::string value = trim(input);
        std::transform(value.begin(), value.end(), value.begin(), [](unsigned char c) { return std::tolower(c); });
        if (value == "o20") {
            throw hand::UnsupportedOperationError("model o20: no C++ HandDevice backend is exposed by SDK 0.3");
        }
        if (value == "l6") {
            return hand::Model::kL6;
        }
        if (value == "o6") {
            return hand::Model::kO6;
        }
        if (value == "l20lite" || value == "l20_lite" || value == "l20-lite") {
            return hand::Model::kL20Lite;
        }
        if (value == "l20") {
            return hand::Model::kL20;
        }
        if (value == "l30") {
            return hand::Model::kL30;
        }
        if (value == "o30") {
            return hand::Model::kO30;
        }
        throw hand::ValidationError("unsupported model: " + value);
    }
    std::string model_name(hand::Model value) {
        switch (value) {
        case hand::Model::kL6:
            return "l6";
        case hand::Model::kO6:
            return "o6";
        case hand::Model::kL20Lite:
            return "l20lite";
        case hand::Model::kL20:
            return "l20";
        case hand::Model::kL30:
            return "l30";
        case hand::Model::kO30:
            return "o30";
        default:
            return "unknown";
        }
    }
    std::string side_name(hand::HandSide value) {
        if (value == hand::HandSide::kLeft) {
            return "left";
        }
        if (value == hand::HandSide::kRight) {
            return "right";
        }
        return "not_applicable";
    }
    // The v3 client sets all field rates atomically. Zero disables fields
    // absent from this SDK. Never redirect an unsupported request to another query.
    static constexpr std::array kUnavailableRates{"force_xyz_hz", "force_xs_hz", "force_ys_hz", "force_zs_hz",
                                                  "force_t_hz",   "force_x_hz",  "force_y_hz",  "force_z_hz"};

    void declare_parameters(rclcpp_lifecycle::LifecycleNode &node) {
        // Keep public parameters discoverable. The node callback applies supported
        // live updates and rejects static changes until cleanup.
        rcl_interfaces::msg::ParameterDescriptor descriptor;
        auto declare = [&](const std::string &name, const auto &value) {
            node.declare_parameter(name, value, descriptor);
        };
        descriptor.read_only = true;
        declare("publish_joint_states", false);
        descriptor.read_only = false;
        declare("angle_echo_test", false);
        declare("publish_command_history", false);
        declare("diagnostics_verbose", false);
        declare("protocol", std::string());
        declare("hop_transport", std::string());
        declare("hop_request_id", int64_t(-1));
        declare("hop_brs", false);
        declare("o30_tactile_batch_reads", true);
        for (const auto *rate : kUnavailableRates) {
            declare(rate, 0.0);
        }
        declare("transport_json", std::string(kDefaultTransport));
        declare("angle_feedback", std::string("adaptive"));
        declare("mailbox_capacity", int64_t(256));
        declare("route_queue_capacity", int64_t(256));
        declare("auto_reconnect", false);
        declare("reconnect_initial_delay_s", 0.1);
        declare("reconnect_max_delay_s", 2.0);
        declare("recovery_max_attempts", int64_t(3));
        declare("recovery_timeout_s", 5.0);
        declare("recovery_retry_delay_s", 0.2);
        declare("force_hz", 0.0);
        for (const auto field : hand::kForceFields) {
            declare("force_" + std::string(field) + "_hz", 0.0);
        }
        declare("discovery_config", std::string());
        declare("model", std::string("l6"));
        declare("side", std::string("left"));
        declare("channel", std::string("can0"));
        declare("address", int64_t(-1));
        declare("host_address", int64_t(-1));
        declare("angle_mapping_path", std::string());
        declare("discover", false);
        declare("channels", std::vector<std::string>{});
        declare("discovery_timeout_s", 10.0);
        declare("command_timeout_s", 0.1);
        declare("identity_timeout_s", 0.2);
        declare("transaction_timeout_s", 0.0);
        declare("shutdown_timeout_s", 2.0);
        declare("command_rate_hz", 250.0);
        declare("discrete_queue_capacity", int64_t(16));
        declare("max_tracked_commands", int64_t(1024));
        declare("publish_rate_hz", 100.0);
        declare("diagnostic_rate_hz", 1.0);
        for (const auto &rate : kRates) {
            declare(rate.name, rate.initial);
        }
        const auto &explicit_values = node.get_node_parameters_interface()->get_parameter_overrides();
        const auto unknown = std::find_if(explicit_values.begin(), explicit_values.end(),
                                          [&](const auto &value) { return !node.has_parameter(value.first); });
        if (unknown != explicit_values.end()) {
            throw hand::UnsupportedOperationError("unknown hand parameter: " + unknown->first);
        }
    }
    hand::HandRuntimeConfig runtime_config(const hand::HandDeviceConfig &config, hand::Model model) {
        hand::HandRuntimeConfig runtime;
        runtime.angle_mapping_path = config.angle_mapping_path;
        runtime.command_timeout = config.command_timeout;
        runtime.identity_timeout = config.identity_timeout;
        runtime.transaction_timeout = config.transaction_timeout;
        runtime.shutdown_timeout = config.shutdown_timeout;
        runtime.command_rate_hz = config.command_rate_hz;
        runtime.discrete_queue_capacity = config.discrete_queue_capacity;
        runtime.recovery_attempts = config.recovery_attempts;
        runtime.recovery_backoff = config.recovery_backoff;
        runtime.runtime_behavior = config.runtime_behavior;
        runtime.o30_layout = model == hand::Model::kO30 ? hand::O30Layout::kPythonV25 : hand::O30Layout::kMountedV36;
        runtime.empty_polling_plan_disables = config.empty_polling_plan_disables;
        runtime.read_waiter_capacity = config.read_waiter_capacity;
        runtime.response_timeout = config.response_timeout;
        runtime.recovery_timeout = config.recovery_timeout;
        runtime.recovery_quiet = config.recovery_quiet;
        runtime.route_queue_capacity = config.route_queue_capacity;
        return runtime;
    }
    namespace {
        struct ParameterReader {
            ~ParameterReader() = default;
            ParameterReader(const rclcpp_lifecycle::LifecycleNode &node_source,
                            const std::vector<rclcpp::Parameter> &parameter_overrides)
                : node(node_source), overrides(parameter_overrides) {}
            ParameterReader(const ParameterReader &) = delete;
            ParameterReader &operator=(const ParameterReader &) = delete;
            ParameterReader(ParameterReader &&) = delete;
            ParameterReader &operator=(ParameterReader &&) = delete;

            const rclcpp_lifecycle::LifecycleNode &node;
            const std::vector<rclcpp::Parameter> &overrides;
            DriverConfig result;
            hand::HandDeviceConfig &cfg = result.device;

            [[nodiscard]] rclcpp::Parameter parameter(const std::string &name) const {
                const auto found = std::find_if(overrides.begin(), overrides.end(),
                                                [&](const auto &value) { return value.get_name() == name; });
                return found != overrides.end() ? *found : node.get_parameter(name);
            }

            double number(const char *name) const { return parameter(name).as_double(); }

            std::string text(const char *name) const { return parameter(name).as_string(); }

            void read_endpoint() {
                result.discover = parameter("discover").as_bool();
                cfg.model = parse_model(text("model"));
                const auto side = trim(text("side"));
                if (side != "left" && side != "right" && !side.empty() && side != "not_applicable") {
                    throw hand::ValidationError("side must be left, right or not_applicable");
                }
                if (cfg.model == hand::Model::kL30 && !side.empty() && side != "not_applicable") {
                    throw hand::ValidationError("L30 requires empty side or not_applicable");
                }
                cfg.side = hand::HandSide::kUnknown;
                if (side == "left") {
                    cfg.side = hand::HandSide::kLeft;
                } else if (side == "right") {
                    cfg.side = hand::HandSide::kRight;
                }
                cfg.interface_name = text("channel");
                if (cfg.interface_name.empty()) {
                    throw hand::ValidationError("channel must not be empty");
                }
                auto address = [&](const char *name) -> std::optional<uint32_t> {
                    const auto value = parameter(name).as_int();
                    if (value < -1 || value > std::numeric_limits<uint32_t>::max()) {
                        throw hand::ValidationError(std::string(name) + " is out of range");
                    }
                    if (value == -1) {
                        return {};
                    }
                    return static_cast<uint32_t>(value);
                };
                cfg.address = address("address");
                cfg.host_address = address("host_address");
                if (!text("angle_mapping_path").empty()) {
                    cfg.angle_mapping_path = text("angle_mapping_path");
                }
            }

            void read_protocol() {
                cfg.runtime_behavior = hand::RuntimeBehavior::kPython;
                cfg.empty_polling_plan_disables = true;
                const auto protocol = text("protocol");
                const auto wire = text("hop_transport");
                const auto request_id = parameter("hop_request_id").as_int();
                const auto brs = parameter("hop_brs").as_bool();
                if (!protocol.empty() && protocol != "legacy" && protocol != "hop") {
                    throw hand::ValidationError("protocol must be empty, legacy or hop");
                }
                if (!wire.empty() && wire != "can" && wire != "can_fd") {
                    throw hand::ValidationError("hop_transport must be empty, can or can_fd");
                }
                if (request_id < -1 || request_id > 0x3FE) {
                    throw hand::ValidationError("hop_request_id must be -1 or 0..0x3FE");
                }
                if (result.discover && (!protocol.empty() || !wire.empty() || request_id != -1 || brs)) {
                    throw hand::ValidationError("discovery owns protocol and HOP addressing");
                }
                const bool o30 = cfg.model == hand::Model::kO30;
                if (o30 && protocol == "legacy") {
                    throw hand::ValidationError("O30 requires HOP");
                }
                if (!o30 && protocol != "hop") {
                    if (!wire.empty() || request_id != -1 || brs) {
                        throw hand::ValidationError("HOP parameters require protocol=hop");
                    }
                    return;
                }
                select_hop(wire, request_id, brs);
            }

            void select_hop(const std::string &wire, int64_t request_id, bool brs) {
                if (brs || (wire == "can" && cfg.model != hand::Model::kO6)) {
                    throw hand::UnsupportedOperationError(
                        "this HOP model/transport or BRS mode has no C++ SDK backend");
                }
                if (request_id >= 0) {
                    if (cfg.address && *cfg.address != static_cast<uint32_t>(request_id)) {
                        throw hand::ValidationError("address disagrees with hop_request_id");
                    }
                    cfg.address = static_cast<uint32_t>(request_id);
                }
                if (cfg.model == hand::Model::kO30) {
                    cfg.o30_layout = hand::O30Layout::kPythonV25;
                    return;
                }
                // The SDK only exposes six-axis HOP through its native backend.
                cfg.runtime_behavior = hand::RuntimeBehavior::kNative;
                if (cfg.model == hand::Model::kL6) {
                    cfg.l6_protocol = hand::L6Protocol::kHopV004;
                } else if (cfg.model == hand::Model::kO6) {
                    cfg.o6_protocol = wire == "can" ? hand::O6Protocol::kHopV004Can : hand::O6Protocol::kHopV004;
                } else {
                    throw hand::ValidationError("HOP requires L6, O6 or O30");
                }
            }

            size_t capacity(const char *name) const {
                const auto value = parameter(name).as_int();
                if (value < 1 || static_cast<uint64_t>(value) > std::numeric_limits<size_t>::max()) {
                    throw hand::ValidationError(std::string(name) + " must be a positive capacity");
                }
                return static_cast<size_t>(value);
            }

            void read_scheduling() {
                cfg.command_timeout = duration(number("command_timeout_s"), "command_timeout_s");
                cfg.identity_timeout = duration(number("identity_timeout_s"), "identity_timeout_s");
                const auto timeout = number("transaction_timeout_s");
                if (timeout != 0.0) {
                    cfg.transaction_timeout = duration(timeout, "transaction_timeout_s");
                    if (cfg.runtime_behavior == hand::RuntimeBehavior::kPython) {
                        cfg.response_timeout = cfg.transaction_timeout;
                    }
                }
                cfg.shutdown_timeout = duration(number("shutdown_timeout_s"), "shutdown_timeout_s");
                cfg.command_rate_hz = rate_hz("command_rate_hz", 1e9);
                if (cfg.command_rate_hz == 0.0) {
                    throw hand::ValidationError("command_rate_hz must be positive");
                }
                cfg.discrete_queue_capacity = capacity("discrete_queue_capacity");
                cfg.read_waiter_capacity = capacity("mailbox_capacity");
                const auto route_capacity = capacity("route_queue_capacity");
                if (cfg.runtime_behavior == hand::RuntimeBehavior::kPython) {
                    cfg.route_queue_capacity = route_capacity;
                } else if (route_capacity != 256) {
                    throw hand::UnsupportedOperationError("route_queue_capacity is fixed for the native HOP backend");
                }
                result.max_tracked_commands = capacity("max_tracked_commands");
                if (result.max_tracked_commands > 65536) {
                    throw hand::ValidationError("max_tracked_commands must not exceed 65536");
                }
                result.publish_rate_hz = rate_hz("publish_rate_hz", 1e9);
                result.diagnostic_rate_hz = rate_hz("diagnostic_rate_hz", 1e9);
            }

            [[nodiscard]] double rate_hz(const std::string &name, double maximum = 1000.0) const {
                const auto value = parameter(name).as_double();
                if (!std::isfinite(value) || value < 0.0 || value > maximum ||
                    (value > 0.0 && 1.0 / value > kMaxTimeoutSeconds)) {
                    throw hand::ValidationError(name + " must be zero or a representable positive rate");
                }
                return value;
            }

            void read_polling() {
                const auto *const unsupported = std::find_if(kUnavailableRates.begin(), kUnavailableRates.end(),
                                                             [this](const char *rate) { return number(rate) != 0.0; });
                if (unsupported != kUnavailableRates.end()) {
                    throw hand::UnsupportedOperationError(std::string(*unsupported) + ": unsupported by this C++ SDK");
                }
                result.force_hz = rate_hz("force_hz");
                for (const auto field : hand::kForceFields) {
                    result.explicit_force_rates.emplace(field, rate_hz("force_" + std::string(field) + "_hz"));
                }
                if (result.force_hz > 0 &&
                    (result.explicit_force_rates.at("fn") > 0 || result.explicit_force_rates.at("fns") > 0)) {
                    throw hand::ValidationError("force_hz conflicts with force_fn_hz/force_fns_hz");
                }
                const auto feedback = feedback_policy();
                for (const auto &rate : kRates) {
                    const auto hz = rate_hz(rate.name);
                    if (rate.semantic == hand::TelemetrySemantic::kAngles) {
                        result.angles_hz = hz;
                    }
                    if (hz > 0) {
                        hand::PollingChannel channel;
                        channel.semantic = rate.semantic;
                        channel.interval = interval(hz);
                        if (rate.semantic == hand::TelemetrySemantic::kAngles) {
                            channel.angle_feedback = feedback;
                        }
                        result.polling.push_back(std::move(channel));
                    }
                }
            }

            [[nodiscard]] hand::AngleFeedbackPolicy feedback_policy() const {
                if (result.angle_feedback == "query_only") {
                    return hand::AngleFeedbackPolicy::kQueryOnly;
                }
                if (result.angle_feedback == "command_feedback_only") {
                    if (cfg.runtime_behavior == hand::RuntimeBehavior::kNative) {
                        throw hand::UnsupportedOperationError("six-axis HOP only supports active angle queries");
                    }
                    return hand::AngleFeedbackPolicy::kCommandFeedbackOnly;
                }
                if (result.angle_feedback != "adaptive") {
                    throw hand::ValidationError("unknown angle_feedback policy");
                }
                return cfg.runtime_behavior == hand::RuntimeBehavior::kPython ? hand::AngleFeedbackPolicy::kAdaptive
                                                                              : hand::AngleFeedbackPolicy::kQueryOnly;
            }

            void read_policy() {
                result.publish_joint_states = parameter("publish_joint_states").as_bool();
                result.publish_command_history = parameter("publish_command_history").as_bool();
                result.diagnostics_verbose = parameter("diagnostics_verbose").as_bool();
                result.angle_echo_test = parameter("angle_echo_test").as_bool();
                if (!parameter("o30_tactile_batch_reads").as_bool() &&
                    (result.discover || cfg.model == hand::Model::kO30)) {
                    throw hand::UnsupportedOperationError("C++ SDK does not expose o30_tactile_batch_reads");
                }
                result.transport_json = text("transport_json");
                if (result.transport_json == kDefaultTransport && (result.discover || cfg.interface_name != "can0")) {
                    result.transport_json.clear();
                }
                if (result.discover && !result.transport_json.empty()) {
                    throw hand::ValidationError("discovery conflicts with transport_json");
                }
                result.angle_feedback = trim(text("angle_feedback"));
                std::transform(result.angle_feedback.begin(), result.angle_feedback.end(),
                               result.angle_feedback.begin(), [](unsigned char c) { return std::tolower(c); });
                const auto attempts = capacity("recovery_max_attempts");
                if (attempts > std::numeric_limits<uint32_t>::max()) {
                    throw hand::ValidationError("recovery_max_attempts exceeds uint32 range");
                }
                cfg.recovery_attempts = static_cast<uint32_t>(attempts);
                cfg.recovery_timeout = duration(number("recovery_timeout_s"), "recovery_timeout_s");
                cfg.recovery_backoff = duration(number("recovery_retry_delay_s"), "recovery_retry_delay_s");
                cfg.recovery_quiet = cfg.recovery_backoff;
            }

            void read_reconnect() {
                result.auto_reconnect = parameter("auto_reconnect").as_bool();
                result.reconnect_initial_delay_s =
                    positive_seconds(number("reconnect_initial_delay_s"), "reconnect_initial_delay_s");
                result.reconnect_max_delay_s =
                    positive_seconds(number("reconnect_max_delay_s"), "reconnect_max_delay_s");
                if (result.reconnect_max_delay_s < result.reconnect_initial_delay_s) {
                    throw hand::ValidationError("reconnect delay maximum is less than initial delay");
                }
            }

            void finish() {
                // Construction is deliberately zero I/O, including vendor transport factories.
                if (!result.discover && !result.transport_json.empty()) {
                    (void)make_device(result);
                }
                result.runtime = runtime_config(cfg, cfg.model);
                result.discovery.backends = {"socketcan"};
                result.discovery.channels = parameter("channels").as_string_array();
                result.discovery.total_timeout = duration(number("discovery_timeout_s"), "discovery_timeout_s");
                const auto discovery_file = text("discovery_config");
                if (!discovery_file.empty()) {
                    std::ifstream stream(discovery_file);
                    if (!stream) {
                        throw hand::ValidationError("cannot read discovery_config");
                    }
                    std::string const content((std::istreambuf_iterator<char>(stream)), {});
                    apply_discovery_configuration(result.discovery, content,
                                                  std::filesystem::absolute(discovery_file).parent_path());
                }
                if (!result.discover) {
                    resolve_polling(result, ros_capabilities(hand::declared_capabilities(cfg)));
                }
            }
        };
    }
    DriverConfig read_config(const rclcpp_lifecycle::LifecycleNode &node,
                             const std::vector<rclcpp::Parameter> &overrides) {
        ParameterReader reader{node, overrides};
        reader.read_endpoint();
        reader.read_protocol();
        reader.read_scheduling();
        reader.read_policy();
        reader.read_polling();
        reader.read_reconnect();
        reader.finish();
        return std::move(reader.result);
    }
    namespace {
        struct DiscoveryReader {
            ~DiscoveryReader() = default;
            DiscoveryReader(hand::DiscoveryConfig &source, const YAML::Node &source_settings,
                            const std::filesystem::path &base_path)
                : config(source), settings(source_settings), base(base_path) {}
            DiscoveryReader(const DiscoveryReader &) = delete;
            DiscoveryReader &operator=(const DiscoveryReader &) = delete;
            DiscoveryReader(DiscoveryReader &&) = delete;
            DiscoveryReader &operator=(DiscoveryReader &&) = delete;

            hand::DiscoveryConfig &config;
            YAML::Node settings;
            const std::filesystem::path &base;

            static void check(const YAML::Node &map, std::initializer_list<std::string> allowed) {
                if (!map.IsMap()) {
                    throw hand::ValidationError("discovery section must be a map");
                }
                std::set<std::string> seen;
                for (const auto &pair : map) {
                    const auto key = pair.first.as<std::string>();
                    if (!seen.insert(key).second) {
                        throw hand::ValidationError("duplicate discovery key: " + key);
                    }
                    if (std::find(allowed.begin(), allowed.end(), key) == allowed.end()) {
                        throw hand::UnsupportedOperationError("discovery field " + key +
                                                              ": no C++ SDK configuration mapping");
                    }
                }
            }

            template <typename T> static void budget(const YAML::Node &node, const char *key, T &target) {
                if (node[key]) {
                    target = duration(node[key].as<double>(), key);
                }
            }

            std::filesystem::path path(const YAML::Node &node) const {
                auto value = std::filesystem::path(node.as<std::string>());
                return value.is_relative() && !base.empty() ? base / value : value;
            }

            template <typename T> static void protocols(const YAML::Node &node, T &target) {
                if (!node) {
                    return;
                }
                target.clear();
                for (const auto &value : node) {
                    const auto name = value.template as<std::string>();
                    if (name != "can" && name != "can_fd") {
                        throw hand::ValidationError("probe_protocols must use can or can_fd");
                    }
                    target.push_back(name == "can" ? hand::TransportKind::kCan : hand::TransportKind::kCanFd);
                }
            }

            void read_core() {
                if (settings["backends"]) {
                    config.backends = settings["backends"].as<std::vector<std::string>>();
                }
                if (settings["channels"]) {
                    config.channels = settings["channels"].as<std::vector<std::string>>();
                }
                budget(settings, "total_timeout_s", config.total_timeout);
                budget(settings, "response_timeout_s", config.response_timeout);
                budget(settings, "send_timeout_s", config.send_timeout);
                if (settings["inter_request_delay_s"] && settings["inter_request_delay_s"].as<double>() == 0) {
                    config.inter_request_delay = std::chrono::milliseconds(0);
                } else {
                    budget(settings, "inter_request_delay_s", config.inter_request_delay);
                }
                if (settings["route_queue_capacity"]) {
                    auto value = settings["route_queue_capacity"].as<int64_t>();
                    if (value < 1 || value > 65536) {
                        throw hand::ValidationError("discovery route_queue_capacity out of range");
                    }
                    config.route_queue_capacity = value;
                }
                if (settings["l30_node_ids"]) {
                    config.l30_node_ids.clear();
                    for (const auto &node : settings["l30_node_ids"]) {
                        const auto value = node.as<int>();
                        if (value < 1 || value > 31) {
                            throw hand::ValidationError("L30 node id must be 1..31");
                        }
                        config.l30_node_ids.push_back(value);
                    }
                }
                if (settings["o30_request_ids"]) {
                    config.o30_request_ids = settings["o30_request_ids"].as<std::vector<uint32_t>>();
                }
            }

            void read_pcan(const YAML::Node &section) {
                auto &target = config.pcan;
                if (section["channels"]) {
                    target.channels = section["channels"].as<std::vector<std::string>>();
                }
                if (section["bitrate"]) {
                    target.nominal_bitrate = section["bitrate"].as<uint32_t>();
                }
                if (section["nominal_bitrate"]) {
                    target.nominal_bitrate = section["nominal_bitrate"].as<uint32_t>();
                }
                if (section["data_bitrate"]) {
                    target.data_bitrate = section["data_bitrate"].as<uint32_t>();
                }
                if (section["library_path"]) {
                    target.library_path = path(section["library_path"]);
                }
                protocols(section["probe_protocols"], target.probe_protocols);
                if (section["fd_timing"]) {
                    const auto timing = section["fd_timing"];
                    check(timing, {"f_clock", "nom_brp", "nom_tseg1", "nom_tseg2", "nom_sjw", "data_brp", "data_tseg1",
                                   "data_tseg2", "data_sjw"});
                    std::map<std::string, uint32_t *> const fields{{"f_clock", &target.fd_timing.clock_hz},
                                                                   {"nom_brp", &target.fd_timing.nominal_prescaler},
                                                                   {"nom_tseg1", &target.fd_timing.nominal_tseg1},
                                                                   {"nom_tseg2", &target.fd_timing.nominal_tseg2},
                                                                   {"nom_sjw", &target.fd_timing.nominal_sjw},
                                                                   {"data_brp", &target.fd_timing.data_prescaler},
                                                                   {"data_tseg1", &target.fd_timing.data_tseg1},
                                                                   {"data_tseg2", &target.fd_timing.data_tseg2},
                                                                   {"data_sjw", &target.fd_timing.data_sjw}};
                    for (const auto &field : fields) {
                        if (timing[field.first]) {
                            *field.second = timing[field.first].as<uint32_t>();
                        }
                    }
                }
                for (const auto *key : {"serial_baud", "command_timeout_s", "startup_delay_s", "protocol"}) {
                    if (section[key]) {
                        throw hand::UnsupportedOperationError(std::string("pcan.") + key + ": no matching SDK field");
                    }
                }
            }

            void read_slcan(const YAML::Node &section) {
                auto &target = config.slcan;
                if (section["channels"]) {
                    target.channels = section["channels"].as<std::vector<std::string>>();
                }
                if (section["bitrate"]) {
                    target.nominal_bitrate = section["bitrate"].as<uint32_t>();
                }
                if (section["nominal_bitrate"]) {
                    target.nominal_bitrate = section["nominal_bitrate"].as<uint32_t>();
                }
                if (section["data_bitrate"]) {
                    target.data_bitrate = section["data_bitrate"].as<uint32_t>();
                }
                if (section["serial_baud"]) {
                    target.serial_baud = section["serial_baud"].as<uint32_t>();
                }
                budget(section, "command_timeout_s", target.command_timeout);
                if (section["startup_delay_s"] && section["startup_delay_s"].as<double>() == 0) {
                    target.startup_delay = std::chrono::milliseconds(0);
                } else {
                    budget(section, "startup_delay_s", target.startup_delay);
                }
                protocols(section["probe_protocols"], target.probe_protocols);
                if (section["protocol"]) {
                    const auto name = section["protocol"].as<std::string>();
                    if (name != "lawicel_classic" && name != "canable_fd") {
                        throw hand::ValidationError("unknown SLCAN protocol");
                    }
                    target.protocol =
                        name == "canable_fd" ? hand::SLCANProtocol::kCanableFd : hand::SLCANProtocol::kLawicelClassic;
                }
                if (section["fd_timing"] || section["library_path"]) {
                    throw hand::UnsupportedOperationError("SLCAN SDK exposes no fd_timing/library_path option");
                }
            }

            void read_adapters() {
                for (const auto *backend : {"pcan", "slcan"}) {
                    const auto section = settings[backend];
                    if (!section) {
                        continue;
                    }
                    check(section, {"channels", "bitrate", "nominal_bitrate", "data_bitrate", "probe_protocols",
                                    "library_path", "fd_timing", "serial_baud", "command_timeout_s", "startup_delay_s",
                                    "protocol", "bus_options"});
                    if (section["bus_options"] && (section["bus_options"].size() != 0u)) {
                        throw hand::UnsupportedOperationError(
                            std::string(backend) +
                            ".bus_options: generic python-can plugin options have no C++ mapping");
                    }
                    if (std::string(backend) == "pcan") {
                        read_pcan(section);
                    } else {
                        read_slcan(section);
                    }
                }
            }

            void read_minicanfd_options(const YAML::Node &section) {
                if (section["config"]) {
                    const auto options = section["config"];
                    check(options, {"nominal_bitrate", "data_bitrate", "nom_baud", "dat_baud"});
                    if (options["nominal_bitrate"]) {
                        config.minicanfd.nominal_bitrate = options["nominal_bitrate"].as<uint32_t>();
                    }
                    if (options["nom_baud"]) {
                        config.minicanfd.nominal_bitrate = options["nom_baud"].as<uint32_t>();
                    }
                    if (options["data_bitrate"]) {
                        config.minicanfd.data_bitrate = options["data_bitrate"].as<uint32_t>();
                    }
                    if (options["dat_baud"]) {
                        config.minicanfd.data_bitrate = options["dat_baud"].as<uint32_t>();
                    }
                }
            }
            void read_minicanfd() {
                if (const auto section = settings["minicanfd"]) {
                    check(section, {"library_path", "linux_channels", "config"});
                    if (section["library_path"]) {
                        config.minicanfd.library_path = path(section["library_path"]);
                    }
                    if (section["linux_channels"]) {
                        config.minicanfd.channels.clear();
                        for (const auto &entry : section["linux_channels"]) {
                            for (const auto &channel : entry.second) {
                                config.minicanfd.channels.push_back(
                                    {entry.first.as<uint32_t>(), channel.as<uint32_t>()});
                            }
                        }
                    }
                    read_minicanfd_options(section);
                }
            }
        };
    }
    void apply_discovery_configuration(hand::DiscoveryConfig &config, const std::string &text,
                                       const std::filesystem::path &base) {
        DiscoveryReader reader{config, YAML::Load(text), base};
        DiscoveryReader::check(reader.settings, {"backends", "channels", "total_timeout_s", "response_timeout_s",
                                                 "send_timeout_s", "inter_request_delay_s", "route_queue_capacity",
                                                 "l30_node_ids", "o30_request_ids", "pcan", "slcan", "minicanfd"});
        reader.read_core();
        reader.read_adapters();
        reader.read_minicanfd();
    }
    bool dynamic_parameter(const std::string &name) {
        if (name == "publish_rate_hz" || name == "diagnostic_rate_hz" || name == "angle_feedback" ||
            name == "force_hz" || name == "angle_echo_test" || name == "publish_command_history" ||
            name == "diagnostics_verbose" ||
            std::any_of(hand::kForceFields.begin(), hand::kForceFields.end(),
                        [&](auto field) { return name == "force_" + std::string(field) + "_hz"; }) ||
            std::find(kUnavailableRates.begin(), kUnavailableRates.end(), name) != kUnavailableRates.end()) {
            return true;
        }
        return std::any_of(kRates.begin(), kRates.end(), [&](const Rate &rate) { return name == rate.name; });
    }

    namespace {
        std::unique_ptr<hand::HandDevice> socketcan_device(const hand::HandDeviceConfig &cfg) {
            if (cfg.o6_protocol != hand::O6Protocol::kClassic) {
                return make_o6_socketcan(cfg);
            }
            return std::make_unique<hand::HandDevice>(cfg);
        }
        struct TransportReader {
            ~TransportReader() = default;
            explicit TransportReader(hand::HandDeviceConfig configuration) : cfg(std::move(configuration)) {}
            TransportReader(const TransportReader &) = delete;
            TransportReader &operator=(const TransportReader &) = delete;
            TransportReader(TransportReader &&) = delete;
            TransportReader &operator=(TransportReader &&) = delete;

            hand::HandDeviceConfig cfg;
            Json::Value value;
            hand::DeviceCapabilities caps;
            uint32_t nominal = 0;
            uint32_t data = 0;

            void parse(const std::string &text) {
                Json::CharReaderBuilder builder;
                builder["rejectDupKeys"] = true;
                builder["failIfExtra"] = true;
                builder["allowComments"] = false;
                auto reader = std::unique_ptr<Json::CharReader>(builder.newCharReader());
                std::string errors;
                if (!reader->parse(text.data(), text.data() + text.size(), &value, &errors) || !value.isObject()) {
                    throw hand::ValidationError("transport_json must be a strict JSON object: " + errors);
                }
            }

            std::string string(const char *key, const std::string &initial = {}) const {
                if (!value.isMember(key)) {
                    return initial;
                }
                if (!value[key].isString() || value[key].asString().empty()) {
                    throw hand::ValidationError(std::string(key) + " must be a nonempty string");
                }
                return value[key].asString();
            }

            uint32_t integer(const char *key, uint32_t initial, std::optional<uint32_t> maximum = std::nullopt) const {
                if (!value.isMember(key)) {
                    return initial;
                }
                if (!value[key].isUInt() || (maximum && value[key].asUInt() > maximum.value())) {
                    throw hand::ValidationError(std::string(key) + " is out of range");
                }
                return value[key].asUInt();
            }

            void allowed(std::initializer_list<std::string> keys) const {
                const auto names = value.getMemberNames();
                const auto invalid = std::find_if(names.begin(), names.end(), [&](const auto &key) {
                    return std::find(keys.begin(), keys.end(), key) == keys.end();
                });
                if (invalid != names.end()) {
                    throw hand::UnsupportedOperationError("transport_json." + *invalid + ": no C++ SDK mapping");
                }
            }

            void prepare_rates() {
                caps = hand::declared_capabilities(cfg);
                nominal = integer("nominal_bitrate", caps.transport.nominal_bitrate.value_or(1000000));
                data = integer("data_bitrate", caps.transport.data_bitrate.value_or(5000000));
                if ((caps.transport.nominal_bitrate && nominal != *caps.transport.nominal_bitrate) ||
                    (caps.transport.data_bitrate && data != *caps.transport.data_bitrate)) {
                    throw hand::ValidationError("transport bitrate disagrees with device capability");
                }
            }

            std::unique_ptr<hand::HandDevice> socketcan() {
                allowed({"backend", "channel", "nominal_bitrate", "data_bitrate", "auto_reconfigure",
                         "receive_own_messages"});
                cfg.interface_name = string("channel");
                if (cfg.interface_name.empty()) {
                    throw hand::ValidationError("socketcan.channel is required");
                }
                for (const auto *key : {"auto_reconfigure", "receive_own_messages"}) {
                    if (value.isMember(key)) {
                        if (!value[key].isBool()) {
                            throw hand::ValidationError(std::string(key) + " must be boolean");
                        }
                        if (value[key].asBool()) {
                            throw hand::UnsupportedOperationError(std::string(key) +
                                                                  ": no HandDevice transport option");
                        }
                    }
                }
                return socketcan_device(cfg);
            }

            std::unique_ptr<hand::HandDevice> vendor_canfd() {
                allowed({"backend", "device_index", "channel_index", "library_path", "nominal_bitrate", "data_bitrate",
                         "config_flags", "model", "can_type", "frame_type"});
                if (caps.transport.kind != hand::TransportKind::kCanFd &&
                    cfg.o6_protocol == hand::O6Protocol::kClassic) {
                    throw hand::UnsupportedOperationError("vendor_canfd requires a CAN FD device");
                }
                linkerbot::can::VendorCanFdTransport::Config transport;
                transport.device_index = integer("device_index", 0);
                transport.channel_index = integer("channel_index", 0);
                transport.nom_baud = nominal;
                transport.dat_baud = data;
                transport.config_flags = integer("config_flags", 7, 255);
                transport.model = integer("model", 0, 255);
                transport.cantype = integer("can_type", 1, 255);
                if (value.isMember("frame_type") && integer("frame_type", 4, 255) != 4) {
                    throw hand::UnsupportedOperationError("vendor frame_type override is not applied by SDK");
                }
                if (value.isMember("library_path")) {
                    transport.library_path = string("library_path");
                }
                auto factory = hand::make_minicanfd_transport_factory(transport);
                if (cfg.o6_protocol != hand::O6Protocol::kClassic) {
                    factory = hop_frame_factory(std::move(factory));
                }
                return std::make_unique<hand::HandDevice>(cfg, std::move(factory));
            }

            std::unique_ptr<hand::HandDevice> python_can() {
                allowed({"backend", "interface_name", "interface_type", "nominal_bitrate"});
                const auto type = string("interface_type");
                const auto channel = string("interface_name");
                if (caps.transport.kind != hand::TransportKind::kCan) {
                    throw hand::UnsupportedOperationError("python_can manual interface is classic CAN only");
                }
                if (type == "socketcan") {
                    if (channel.empty()) {
                        throw hand::ValidationError("interface_name is required");
                    }
                    cfg.interface_name = channel;
                    return socketcan_device(cfg);
                }
                if (type == "pcan") {
                    linkerbot::can::PcanConfig transport;
                    if (channel.rfind("PCAN_USBBUS", 0) != 0) {
                        throw hand::UnsupportedOperationError("PCAN channel name is not mapped: " + channel);
                    }
                    const auto number_text = channel.substr(11);
                    size_t consumed = 0;
                    unsigned long number = 0;
                    try {
                        number = std::stoul(number_text, &consumed);
                    } catch (...) {
                        throw hand::ValidationError("invalid PCAN USB channel");
                    }
                    if (consumed != number_text.size() || number < 1 || number > 16) {
                        throw hand::ValidationError("PCAN USB channel must be 1..16");
                    }
                    transport.channel = number <= 8 ? 0x50 + number : 0x500 + number;
                    transport.nominal_bitrate = nominal;
                    return std::make_unique<hand::HandDevice>(cfg, hand::make_pcan_transport_factory(transport));
                }
                throw hand::UnsupportedOperationError("python_can interface_type=" + type +
                                                      ": no corresponding C++ transport factory");
            }
        };
    }
    std::unique_ptr<hand::HandDevice> make_device(const DriverConfig &configuration) {
        if (configuration.transport_json.empty()) {
            return socketcan_device(configuration.device);
        }
        TransportReader reader{configuration.device};
        reader.parse(configuration.transport_json);
        reader.prepare_rates();
        const auto backend = reader.string("backend");
        if (backend == "socketcan") {
            return reader.socketcan();
        }
        if (backend == "vendor_canfd") {
            return reader.vendor_canfd();
        }
        if (backend == "python_can") {
            return reader.python_can();
        }
        throw hand::UnsupportedOperationError("transport backend=" + backend + ": no corresponding C++ factory");
    }

    void resolve_polling(DriverConfig &config, const hand::DeviceCapabilities &caps) {
        // Rebuild the force selector from the requested rates when descriptor
        // discovery or firmware capability checks change the set of fields.
        auto &plan = config.polling;
        plan.erase(
            std::remove_if(plan.begin(), plan.end(),
                           [](const auto &channel) { return channel.semantic == hand::TelemetrySemantic::kForce; }),
            plan.end());
        const auto *force = caps.telemetry_channel(hand::TelemetrySemantic::kForce);
        const bool descriptor = force != nullptr && (force->raw_encoding == "o30_tactile_descriptor" ||
                                                     force->raw_encoding == "hop_tactile_descriptor");
        hand::PollingChannel channel;
        channel.semantic = hand::TelemetrySemantic::kForce;
        bool has_default = false;
        double fastest = 0.0;
        config.force_rates = config.explicit_force_rates;
        for (auto &[name, hz] : config.force_rates) {
            const auto field = caps.force_field(name);
            const bool available = field.supported.value_or(true) && !field.firmware_unsupported;
            if (available && (descriptor || name == "fn" || name == "fns")) {
                has_default = true;
                hz = std::max(hz, config.force_hz);
            }
            if (hz == 0.0) {
                continue;
            }
            if (!available) {
                if (field.firmware_unsupported) {
                    throw hand::UnsupportedFirmwareError("firmware does not support force field: " + name);
                }
                throw hand::UnsupportedOperationError("unsupported force field: " + name);
            }
            fastest = std::max(fastest, hz);
            // Native six-axis HOP exposes one shared descriptor read only.
            if (config.device.runtime_behavior == hand::RuntimeBehavior::kPython) {
                channel.force_fields.push_back({name, interval(hz)});
            }
        }
        if (config.force_hz > 0 && !has_default) {
            throw hand::UnsupportedOperationError("no default force fields are available");
        }
        if (fastest > 0) {
            channel.interval = interval(fastest);
            plan.push_back(std::move(channel));
        }
        validate_polling(plan, caps);
    }

    void validate_polling(const hand::PollingPlan &plan, const hand::DeviceCapabilities &caps) {
        for (const auto &channel : plan) {
            if (channel.semantic == hand::TelemetrySemantic::kForce && !channel.force_fields.empty()) {
                // Each selected field resolves to its own (possibly shared)
                // query. A model can offer fns without a separate fn query.
                for (const auto &selected : channel.force_fields) {
                    const auto field = caps.force_field(selected.field);
                    if (!field.supported.value_or(true) || field.firmware_unsupported) {
                        throw hand::PollingPlanError("requested force field is unavailable: " + selected.field);
                    }
                }
                continue;
            }
            if (channel.semantic == hand::TelemetrySemantic::kAngles &&
                channel.angle_feedback == hand::AngleFeedbackPolicy::kCommandFeedbackOnly) {
                const auto *command = caps.command(hand::CommandSemantic::kAngles);
                if (command == nullptr || !command->returns_current_state) {
                    throw hand::PollingPlanError("angle command does not return current state");
                }
            }
            const auto *capability = caps.telemetry_channel(channel.semantic);
            if ((capability == nullptr) || !capability->can_query ||
                capability->read_mode == hand::ReadMode::kCommandCache ||
                capability->read_mode == hand::ReadMode::kCommandResponse ||
                std::find(caps.firmware_unsupported_telemetry.begin(), caps.firmware_unsupported_telemetry.end(),
                          channel.semantic) != caps.firmware_unsupported_telemetry.end()) {
                throw hand::PollingPlanError("requested channel does not support active polling");
            }
        }
    }
} // namespace linkerbot_hand_ros_cpp
