#include "driver_diagnostics.hpp"
#include "linkerbot/hand/api/commands.hpp"
#include "linkerbot/hand/api/readings.hpp"
#include "linkerbot/hand/api/snapshot.hpp"
#include "linkerbot/hand/capabilities.hpp"
#include "linkerbot/hand/errors.hpp"
#include "linkerbot/hand/health.hpp"
#include "linkerbot_hand_ros_cpp/angle_echo_test.hpp"
#include "linkerbot_hand_ros_cpp/commands.hpp"
#include "linkerbot_hand_ros_cpp/conversions.hpp"
#include "linkerbot_hand_ros_cpp/driver_config.hpp"
#include "linkerbot_hand_ros_cpp/public_contract.hpp"
#include <algorithm>
#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <diagnostic_msgs/msg/diagnostic_status.hpp>
#include <diagnostic_msgs/msg/key_value.hpp>
#include <functional>
#include <iterator>
#include <map>
#include <sstream>
#include <string>
#include <string_view>
#include <type_traits>
#include <utility>
namespace linkerbot_hand_ros_cpp {
    namespace {
        struct Diagnostics {
            bool verbose;
            std::reference_wrapper<const std::map<std::string, double>> force_rates;
            bool active;
            std::reference_wrapper<const DriverMetrics> ros_metrics;
            static const char *connection_name(const hand::HandHealth &health) {
                constexpr std::array names = {"closed", "connecting", "connected", "reconnecting", "faulted"};
                return names.at(static_cast<size_t>(health.connection_state));
            }
            static bool channel_paused(const hand::ChannelMetrics &channel) {
                // A disabled firmware feature is not a paused polling request.
                return channel.supported && channel.requested_hz > 0.0 && !channel.polling_active;
            }
            static std::string diagnostic_family(const std::string &family) {
                using Family = hand::CommandFamily;
                static const std::map<std::string, Family> names{{"angle_targets", Family::kAngleTarget},
                                                                 {"speed_targets", Family::kSpeedSetting},
                                                                 {"acceleration_targets", Family::kAccelerationSetting},
                                                                 {"current_limits", Family::kCurrentLimit},
                                                                 {"control_gains", Family::kControlGain},
                                                                 {"torque_limits", Family::kTorqueLimit},
                                                                 {"torque_targets", Family::kTorqueTarget},
                                                                 {"motion_times", Family::kMotionTime},
                                                                 {"stall", Family::kStallConfiguration},
                                                                 {"discrete_operations", Family::kDiscreteOperation}};
                const auto found = names.find(family);
                return found == names.end() ? family : family_name(found->second);
            }
            template <typename Value>
            void append_basic_diagnostics(const hand::HandHealth &health,
                                          const diagnostic_msgs::msg::DiagnosticStatus &status, const Value &value) {
                value("connected", health.connected());
                value("connection_state", connection_name(health));
                value("identity_verified", health.identity_verified);
                value("polling_active", health.polling_active);
                value("connection_generation", health.connection_generation);
                value("consecutive_errors", health.consecutive_errors);
                value("transport_dropped_frames", health.session.overflows + health.session.dropped_rx_on_close);
                value("transport_route_misses", health.session.route_misses);
                // These optional CAN metrics are absent from the C++ transport snapshot.
                value("transport_bus_errors", "none");
                if (!verbose) {
                    return;
                }
                constexpr std::array lifecycles = {"closed", "opening", "open", "closing", "recovering", "faulted"};
                value("model", status.hardware_id);
                value("lifecycle_state", lifecycles.at(static_cast<size_t>(health.lifecycle_state)));
                value("reconnect_count", health.reconnect_count);
                value("pending_commands", health.pending_commands());
                value("superseded_commands", health.superseded_commands());
                auto instant = [&](const char *key, const auto &time) {
                    if (time) {
                        value(key, std::chrono::duration<double>(time->time_since_epoch()).count());
                    } else {
                        value(key, "none");
                    }
                };
                instant("last_successful_send_at", health.last_successful_send);
                instant("last_successful_receive_at", health.last_successful_receive);
                instant("last_successful_transaction_at", health.last_successful_transaction);
                value("recent_error_type", health.recent_error ? health.recent_error->error_type : "none");
                auto seconds = [&](const char *key, const auto &duration) {
                    if (duration) {
                        value(key, std::chrono::duration<double>(*duration).count());
                    } else {
                        value(key, "none");
                    }
                };
                value("transaction_count", health.transaction_latency.count);
                seconds("transaction_p50_s", health.transaction_latency.p50);
                seconds("transaction_p95_s", health.transaction_latency.p95);
                seconds("transaction_p99_s", health.transaction_latency.p99);
                value("transport_tx_frames", health.session.tx_frames);
                value("transport_rx_frames", health.session.rx_frames);
                value("transport_tx_bytes", health.session.tx_bytes);
                value("transport_rx_bytes", health.session.rx_bytes);
                value("transport_pending_tx", health.session.pending_tx);
                value("transport_pending_rx", health.session.pending_rx);
                value("transport_estimated_utilization", "none");
                size_t depth = 0;
                for (const auto &family : health.command_families) {
                    const auto name = diagnostic_family(family.family);
                    // The SDK uses latest-value slots for four command families.
                    if (name != "angle_target" && name != "speed_setting" && name != "current_limit" &&
                        name != "torque_limit") {
                        depth += family.queue.depth;
                    }
                    const auto prefix = "command_" + name;
                    value(prefix + "_pending", family.pending);
                    value(prefix + "_accepted", family.accepted);
                    value(prefix + "_dispatched", family.dispatched);
                    value(prefix + "_acknowledged", family.acknowledged);
                    value(prefix + "_failed", family.failed);
                    value(prefix + "_superseded", family.superseded);
                }
                value("discrete_queue_depth", depth);
            }
            void diagnostic_level(const hand::HandHealth &health,
                                  diagnostic_msgs::msg::DiagnosticStatus &status) const {
                using Status = diagnostic_msgs::msg::DiagnosticStatus;
                status.level = Status::WARN;
                if (!active) {
                    status.message = "lifecycle node is inactive";
                } else if (health.connection_state == hand::ConnectionState::kReconnecting) {
                    status.message = "SDK is reconnecting";
                } else if (!health.connected()) {
                    status.level = Status::ERROR;
                    status.message = std::string("SDK connection is ") + connection_name(health);
                } else if (!health.identity_verified) {
                    status.level = Status::ERROR;
                    status.message = "device identity is not verified";
                } else if (health.consecutive_errors >= 3) {
                    status.level = Status::ERROR;
                    status.message = "repeated SDK errors";
                } else if (health.consecutive_errors != 0) {
                    status.message = "latest SDK operation failed";
                } else if (std::any_of(health.channels.begin(), health.channels.end(), channel_paused)) {
                    status.message = "SDK polling channel paused after repeated failures";
                } else {
                    const auto angle = std::find_if(health.channels.begin(), health.channels.end(),
                                                    [](const auto &channel) { return channel.channel == "angles"; });
                    if (angle == health.channels.end() || !angle->data_age.valid) {
                        status.message = "waiting for first valid angle sample";
                    } else if (angle->data_age.stale) {
                        status.message = "cached angle state is stale";
                    } else {
                        status.level = Status::OK;
                        status.message = "operational";
                    }
                }
            }
            template <typename Value>
            void append_error_diagnostics(const hand::HandHealth &health,
                                          diagnostic_msgs::msg::DiagnosticStatus &status, const Value &value) {
                diagnostic_level(health, status);
                if (verbose || (health.recent_error &&
                                (health.consecutive_errors ||
                                 std::any_of(health.channels.begin(), health.channels.end(), channel_paused)))) {
                    value("recent_error_code",
                          health.recent_error ? hand::error_code_name(health.recent_error->code) : "none");
                    value("recent_error_message", health.recent_error ? health.recent_error->message : "");
                }
                const auto &driver = ros_metrics.get();
                if (driver.state_metrics.failed || driver.command_metrics.failed || driver.feedback_metrics.failed) {
                    status.level = std::max<uint8_t>(status.level, diagnostic_msgs::msg::DiagnosticStatus::WARN);
                    status.message = "ROS operation failed: " + driver.last_ros_error;
                    value("ros_error", driver.last_ros_error);
                }
                if (verbose) {
                    value("ros_state_successes", driver.state_metrics.successes);
                    value("ros_state_errors", driver.state_metrics.errors);
                    value("ros_command_successes", driver.command_metrics.successes);
                    value("ros_command_errors", driver.command_metrics.errors);
                    value("ros_feedback_errors", driver.feedback_metrics.errors);
                }
            }
            static std::string diagnostic_channel(const std::string &channel) {
                static const std::map<std::string, std::string> names{{"speeds", "measured_speeds"},
                                                                      {"configured_speed", "configured_speeds"},
                                                                      {"acceleration", "configured_accelerations"},
                                                                      {"current_limit", "current_limits"},
                                                                      {"torque_limits", "torques_limits"},
                                                                      {"stall_time", "stall_detection_times"},
                                                                      {"stall_threshold", "stall_thresholds"},
                                                                      {"stall_torque", "stall_hold_currents"}};
                const auto found = names.find(channel);
                return found == names.end() ? channel : found->second;
            }
            static const char *diagnostic_origin(const hand::SampleMeta &meta) {
                using Delivery = hand::TelemetryDelivery;
                if (!meta.valid) {
                    return "none";
                }
                if (meta.delivery == Delivery::kCommandCache ||
                    meta.origin == hand::TelemetryValueOrigin::kCommandCache) {
                    return "command_cache";
                }
                if (meta.delivery == Delivery::kPeriodicReport) {
                    return "device_report";
                }
                if (meta.origin == hand::TelemetryValueOrigin::kDeviceConfigured) {
                    return "device_config_response";
                }
                if (meta.delivery == Delivery::kCommandResponse) {
                    return "device_command_feedback";
                }
                return meta.delivery == Delivery::kQueryResponse ? "device_response" : "none";
            }
            using ChannelMetadata = std::map<std::string, const hand::SampleMeta *>;
            static ChannelMetadata channel_metadata(const hand::HandSnapshot &snapshot) {
                ChannelMetadata result;
                auto add = [&](const std::string &name, const auto &sample) {
                    if (sample) {
                        result.emplace(name, &sample->meta);
                    }
                };
                add("angles", snapshot.angles);
                add("measured_speeds", snapshot.measured_speeds);
                add("configured_speeds", snapshot.configured_speeds);
                add("configured_accelerations", snapshot.configured_accelerations);
                add("currents", snapshot.currents);
                add("current_limits", snapshot.current_limits);
                add("torques", snapshot.torques);
                add("temperatures", snapshot.temperatures);
                add("force", snapshot.force);
                add("faults", snapshot.faults);
                add("voltages", snapshot.voltages);
                add("stall_detection_times", snapshot.stall_detection_times);
                add("stall_thresholds", snapshot.stall_thresholds);
                add("stall_hold_currents", snapshot.stall_hold_currents);
                add("position_kp", snapshot.position_kp);
                add("position_kd", snapshot.position_kd);
                add("torque_kd", snapshot.torque_kd);
                add("torques_limits", snapshot.torque_limits);
                add("motion_times", snapshot.motion_times);
                add("limit_compensations", snapshot.limit_compensations);
                if (snapshot.force) {
                    for (const auto &field : snapshot.force->fields) {
                        result.emplace("force_" + field.name, &field.meta);
                    }
                }
                return result;
            }
            static const char *feedback_name(const hand::ChannelMetrics &channel) {
                if (!channel.feedback_policy) {
                    return "none";
                }
                switch (*channel.feedback_policy) {
                case hand::AngleFeedbackPolicy::kAdaptive:
                    return "adaptive";
                case hand::AngleFeedbackPolicy::kCommandFeedbackOnly:
                    return "command_feedback_only";
                case hand::AngleFeedbackPolicy::kQueryOnly:
                    return "query_only";
                }
                return "none";
            }
            template <typename Value>
            void append_channel_diagnostics(const hand::HandHealth &health, const hand::HandSnapshot &snapshot,
                                            const Value &value) {
                const auto metadata = verbose ? channel_metadata(snapshot) : ChannelMetadata{};
                for (const auto &channel : health.channels) {
                    const bool paused = channel_paused(channel);
                    if (!verbose && channel.requested_hz == 0 && !paused && channel.timeouts == 0) {
                        continue;
                    }
                    const auto name = diagnostic_channel(channel.channel);
                    const auto prefix = "channel_" + name;
                    value(prefix + "_requested_hz", channel.requested_hz);
                    value(prefix + "_achieved_hz", channel.achieved_hz);
                    value(prefix + "_timeouts", channel.timeouts);
                    value(prefix + "_missed_deadlines", channel.missed_deadlines);
                    value(prefix + "_paused", paused);
                    if (!verbose) {
                        continue;
                    }
                    value(prefix + "_completed_reads", channel.completed_reads);
                    value(prefix + "_feedback_samples", channel.feedback_samples);
                    value(prefix + "_command_feedback_samples", channel.command_feedback_samples);
                    value(prefix + "_feedback_policy", feedback_name(channel));
                    const auto sample = metadata.find(name);
                    const auto &age = channel.data_age;
                    // The two SDK cache snapshots can advance independently.
                    const bool same_sample = sample != metadata.end() &&
                                             age.generation == sample->second->connection_generation &&
                                             age.sequence == sample->second->sequence;
                    value(prefix + "_origin", same_sample ? diagnostic_origin(*sample->second) : "none");
                    if (age.age) {
                        value(prefix + "_age_s", std::chrono::duration<double>(*age.age).count());
                    } else {
                        value(prefix + "_age_s", "none");
                    }
                    value(prefix + "_valid", age.valid);
                    value(prefix + "_stale", age.stale);
                    value(prefix + "_sequence", age.sequence);
                    value(prefix + "_generation", age.generation);
                }
            }
            static const char *bool_text(bool value) { return value ? "True" : "False"; }
            template <typename Value>
            void append_force_diagnostics(const hand::HandHealth &health, const hand::DeviceCapabilities &caps,
                                          const Value &value) {
                for (const auto &field : caps.force_fields()) {
                    const auto name = std::string(field.name);
                    const auto requested = force_rates.get().find(name);
                    const auto rate = requested == force_rates.get().end() ? 0.0 : requested->second;
                    if (!verbose && rate == 0) {
                        continue;
                    }
                    const auto prefix = "force_" + name;
                    value(prefix + "_requested_hz", rate);
                    const auto metrics = std::find_if(health.force_fields.begin(), health.force_fields.end(),
                                                      [&](const auto &row) { return row.field == field.name; });
                    auto query = field.query_channel;
                    auto supported = field.supported;
                    double query_rate = 0;
                    double achieved = 0;
                    if (metrics != health.force_fields.end()) {
                        query = metrics->query_channel;
                        supported = metrics->supported;
                        query_rate = metrics->query_hz;
                        achieved = metrics->achieved_hz;
                    } else if (query) {
                        // Native HOP shares one physical query across all descriptor fields.
                        const auto channel =
                            std::find_if(health.channels.begin(), health.channels.end(),
                                         [&](const auto &row) { return row.channel == semantic_name(*query); });
                        if (channel != health.channels.end()) {
                            query_rate = channel->requested_hz;
                            achieved = channel->achieved_hz;
                        }
                    }
                    value(prefix + "_query_hz", query_rate);
                    value(prefix + "_achieved_hz", achieved);
                    value(prefix + "_query_channel", query ? semantic_name(*query) : "none");
                    if (verbose) {
                        value(prefix + "_supported", supported ? bool_text(*supported) : "none");
                    }
                }
            }
            template <typename Value>
            void append_projection_diagnostics(const hand::HandHealth &health, const hand::DeviceCapabilities &caps,
                                               const Value &value) {
                append_force_diagnostics(health, caps, value);
                if (verbose) {
                    std::string unavailable_states;
                    for (const auto *name : {"angles", "stall_protection"}) {
                        if (!state_supported(name, caps)) {
                            unavailable_states += std::string(name) + " ";
                        }
                    }
                    for (auto semantic : kStateInterfaces) {
                        if (!state_supported(semantic_name(semantic), caps)) {
                            unavailable_states += semantic_name(semantic) + " ";
                        }
                    }
                    for (const auto *field_name : kForceInterfaces) {
                        const std::string field(field_name);
                        if (!state_supported("force_" + field, caps)) {
                            unavailable_states += "force_" + field + " ";
                        }
                    }
                    value("unsupported_state_interfaces", unavailable_states);
                    value("unsupported_state_error_code",
                          unavailable_states.empty() ? "none" : "unsupported_operation");
                }
            }

            void append(diagnostic_msgs::msg::DiagnosticStatus &status, const hand::HandHealth &health,
                        const hand::HandSnapshot &snapshot, const hand::DeviceCapabilities &caps,
                        const AngleEchoTest::Status &echo_state) {
                auto value = [&](const std::string &key, const auto &data) {
                    diagnostic_msgs::msg::KeyValue item;
                    item.key = key;
                    std::ostringstream stream;
                    stream.precision(15);
                    if constexpr (std::is_same_v<std::decay_t<decltype(data)>, bool>) {
                        stream << bool_text(data);
                    } else if constexpr (std::is_array_v<std::remove_reference_t<decltype(data)>>) {
                        stream << std::string_view(std::data(data), std::size(data) - 1);
                    } else {
                        stream << data;
                    }
                    item.value = stream.str();
                    status.values.push_back(std::move(item));
                };
                append_basic_diagnostics(health, status, value);
                append_error_diagnostics(health, status, value);
                value("angle_echo_test.running", echo_state.running ? "true" : "false");
                value("angle_echo_test.completed", echo_state.completed);
                value("angle_echo_test.error", echo_state.error);
                value("angle_echo_test.achieved_hz", echo_state.achieved_hz);
                append_channel_diagnostics(health, snapshot, value);
                if (caps.model != hand::Model::kUnknown) {
                    append_projection_diagnostics(health, caps, value);
                }
            }
        };
    }
    void append_diagnostics(diagnostic_msgs::msg::DiagnosticStatus &status, const DriverConfig &config, bool active,
                            const DriverMetrics &metrics, const hand::HandHealth &health,
                            const hand::HandSnapshot &snapshot, const hand::DeviceCapabilities &caps,
                            const AngleEchoTest::Status &echo_state) {
        Diagnostics{config.diagnostics_verbose, config.force_rates, active, metrics}.append(status, health, snapshot,
                                                                                            caps, echo_state);
    }
}
