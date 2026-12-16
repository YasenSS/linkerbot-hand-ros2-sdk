#include "linkerbot_hand_ros_cpp/hand_node.hpp"
#include "driver_diagnostics.hpp"
#include "linkerbot/hand/api/commands.hpp"
#include "linkerbot/hand/api/config.hpp"
#include "linkerbot/hand/api/device.hpp"
#include "linkerbot/hand/api/readings.hpp"
#include "linkerbot/hand/api/snapshot.hpp"
#include "linkerbot/hand/capabilities.hpp"
#include "linkerbot/hand/discovery.hpp"
#include "linkerbot/hand/errors.hpp"
#include "linkerbot/hand/health.hpp"
#include "linkerbot_hand_ros_cpp/angle_echo_test.hpp"
#include "linkerbot_hand_ros_cpp/can_settings.hpp"
#include "linkerbot_hand_ros_cpp/commands.hpp"
#include "linkerbot_hand_ros_cpp/conversions.hpp"
#include "linkerbot_hand_ros_cpp/driver_config.hpp"
#include "linkerbot_hand_ros_cpp/public_contract.hpp"
#include "linkerbot_hand_ros_cpp/qos.hpp"
#include <algorithm>
#include <atomic>
#include <bits/chrono.h>
#include <builtin_interfaces/msg/time.hpp>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <diagnostic_msgs/msg/diagnostic_status.hpp>
#include <exception>
#include <linkerbot_hand_msgs/msg/hand_command_status.hpp>
#include <linkerbot_hand_msgs/msg/hand_command_status_batch.hpp>
#include <linkerbot_hand_msgs/msg/hand_device_description.hpp>
#include <linkerbot_hand_msgs/msg/hand_device_info.hpp>
#include <linkerbot_hand_msgs/msg/hand_force_field.hpp>
#include <linkerbot_hand_msgs/msg/hand_joint_command.hpp>
#include <linkerbot_hand_msgs/msg/hand_joint_state.hpp>
#include <linkerbot_hand_msgs/msg/hand_raw_command.hpp>
#include <linkerbot_hand_msgs/msg/hand_stall_protection_state.hpp>
#include <linkerbot_hand_msgs/msg/hand_state_telemetry.hpp>
#include <linkerbot_hand_msgs/srv/configure_can.hpp>
#include <linkerbot_hand_msgs/srv/get_device_info.hpp>
#include <linkerbot_hand_msgs/srv/get_raw_values.hpp>
#include <linkerbot_hand_msgs/srv/get_sensor_info.hpp>
#include <linkerbot_hand_msgs/srv/get_stall_protection.hpp>
#include <linkerbot_hand_msgs/srv/recover.hpp>
#include <linkerbot_hand_msgs/srv/set_raw_values.hpp>
#include <linkerbot_hand_msgs/srv/submit_command.hpp>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <rcl/time.h>
#include <rcl_interfaces/msg/set_parameters_result.hpp>
#include <rclcpp/callback_group.hpp>
#include <rclcpp/clock.hpp>
#include <rclcpp/create_publisher.hpp>
#include <rclcpp/logging.hpp>
#include <rclcpp/node_interfaces/node_parameters_interface.hpp>
#include <rclcpp/node_options.hpp>
#include <rclcpp/parameter.hpp>
#include <rclcpp/publisher.hpp>
#include <rclcpp/qos.hpp>
#include <rclcpp/service.hpp>
#include <rclcpp/subscription_base.hpp>
#include <rclcpp/time.hpp>
#include <rclcpp/timer.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <rclcpp_lifecycle/state.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <shared_mutex>
#include <string>
#include <string_view>
#include <thread>
#include <type_traits>
#include <utility>
#include <vector>

namespace linkerbot_hand_ros_cpp {
    namespace srv = linkerbot_hand_msgs::srv;
    using namespace std::chrono_literals;

    struct HandNode::Impl {
        HandNode &node;
        DeviceFactory factory;
        DriverConfig config;
        std::unique_ptr<hand::HandDevice> device;
        std::shared_ptr<AngleEchoTest> echo = std::make_shared<AngleEchoTest>();
        rclcpp::JumpHandler::SharedPtr jump_handler;
        rclcpp::Service<srv::ConfigureCAN>::SharedPtr can_service;
        rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr parameter_callback;
        std::atomic<bool> worker_stop{true};
        std::thread cache_worker;
        std::mutex publication_mutex;
        rclcpp::CallbackGroup::SharedPtr state_group;

        // Lifecycle owns an exclusive lease; bounded reads own a shared lease.
        // Topic/timer callbacks try-lock, so they never wait behind recovery/close.
        std::shared_timed_mutex gate;
        bool configured = false;
        bool active = false;
        bool interfaces_created = false;
        // A queued callback from a previous activation must not reach the new device.
        uint64_t command_session = 0;
        rclcpp::CallbackGroup::SharedPtr management_group;
        rclcpp::TimerBase::SharedPtr publish_timer, diagnostic_timer;
        std::vector<rclcpp::SubscriptionBase::SharedPtr> subscriptions;
        std::vector<rclcpp::ServiceBase::SharedPtr> services;

        template <typename T> using Publisher = typename rclcpp::Publisher<T>::SharedPtr;
        Publisher<msg::HandDeviceDescription> description_pub;
        Publisher<msg::HandDeviceInfo> info_pub;
        Publisher<msg::HandJointState> angles_pub;
        Publisher<sensor_msgs::msg::JointState> joint_states_pub;
        Publisher<diagnostic_msgs::msg::DiagnosticArray> support_pub;
        Publisher<msg::HandCommandStatusBatch> status_pub;
        Publisher<diagnostic_msgs::msg::DiagnosticArray> diagnostic_pub;
        std::map<hand::TelemetrySemantic, Publisher<msg::HandStateTelemetry>> telemetry_pubs;
        std::map<std::string, Publisher<msg::HandForceField>> field_pubs;
        Publisher<msg::HandStallProtectionState> stall_pub;
        std::optional<msg::HandDeviceDescription> published_description;
        uint64_t published_identity_generation = 0;
        std::optional<std::chrono::steady_clock::time_point> published_identity_timestamp;
        // v3 publishes each acquisition once, keyed by connection and SDK sequence.
        using Signature = std::pair<uint64_t, uint64_t>;
        std::map<std::string, Signature> published;

        struct Tracked {
            hand::CommandHandle handle;
            uint64_t client_id{};
            uint64_t sequence{};
            builtin_interfaces::msg::Time published, received;
            uint8_t last_stage = 0;
            uint64_t sent_frames = 0;
        };
        std::mutex tracker_mutex;
        std::vector<Tracked> tracked;
        std::mutex metrics_mutex;
        DriverMetrics counters;
        bool state_published = false; // Protected by publication_mutex.

        void record_operation(OperationCounters &metrics, const std::exception *error = nullptr) {
            std::lock_guard<std::mutex> const lock(metrics_mutex);
            metrics.failed = error != nullptr;
            if (error != nullptr) {
                ++metrics.errors;
                counters.last_ros_error = error->what();
            } else {
                ++metrics.successes;
            }
        }

        bool has_pending_commands() {
            std::lock_guard<std::mutex> const lock(tracker_mutex);
            return std::any_of(tracked.begin(), tracked.end(), [](const auto &item) { return !item.handle.done(); });
        }
        [[nodiscard]] DriverConfig validated_update(const std::vector<rclcpp::Parameter> &parameters) const {
            for (const auto &value : parameters) {
                const auto &name = value.get_name();
                if (configured && name != "use_sim_time" && !dynamic_parameter(name)) {
                    throw hand::LifecycleError(name + ": cleanup before changing static parameters");
                }
            }
            auto next = read_config(node, parameters);
            if (configured && device) {
                // A verified CAN change can replace the endpoint without changing
                // the original ROS startup parameters.
                next.device = config.device;
                next.transport_json = config.transport_json;
                resolve_polling(next, ros_capabilities(device->get_capabilities()));
            }

            return next;
        }
        [[nodiscard]] bool polling_changed(const DriverConfig &next) const {
            return config.angle_feedback != next.angle_feedback || config.force_rates != next.force_rates ||
                   !std::equal(config.polling.begin(), config.polling.end(), next.polling.begin(), next.polling.end(),
                               [](const auto &lhs, const auto &rhs) {
                                   return lhs.semantic == rhs.semantic && lhs.interval == rhs.interval;
                               });
        }
        void validate_echo(const DriverConfig &next, bool changes_polling) {
            if (!active || !device) {
                throw hand::LifecycleError("enable angle_echo_test manually after activation");
            }
            if (echo->enabled() && (changes_polling || next.publish_rate_hz != config.publish_rate_hz ||
                                    next.diagnostic_rate_hz != config.diagnostic_rate_hz)) {
                throw hand::LifecycleError("stop angle_echo_test before changing rates");
            }
            if (!echo->enabled() && has_pending_commands()) {
                throw hand::DeviceNotReadyError("wait for pending commands before starting angle_echo_test");
            }
            AngleEchoTest::validate(*device, next);
        }
        void apply_runtime_update(const DriverConfig &next, bool changes_polling, bool update_echo) {
            echo->stop(config.device.shutdown_timeout);
            try {
                if (changes_polling) {
                    device->stop_polling();
                }
                if (changes_polling && !next.polling.empty()) {
                    device->start_polling(next.polling);
                }
                if (update_echo && next.angle_echo_test) {
                    echo->start(*device, next);
                }
            } catch (...) {
                const auto cause = std::current_exception();
                try {
                    device->stop_polling();
                    if (!config.polling.empty()) {
                        device->start_polling(config.polling);
                    }
                } catch (const std::exception &rollback) {
                    active = false;
                    report(rollback);
                }
                std::rethrow_exception(cause);
            }
        }
        rcl_interfaces::msg::SetParametersResult update_parameters(const std::vector<rclcpp::Parameter> &parameters) {
            rcl_interfaces::msg::SetParametersResult result;
            try {
                const auto toggle = std::find_if(parameters.begin(), parameters.end(), [](const auto &parameter) {
                    return parameter.get_name() == "angle_echo_test";
                });
                const bool update_echo = toggle != parameters.end();
                std::unique_lock<std::shared_timed_mutex> lease(gate, std::defer_lock);
                if (update_echo && toggle->as_bool()) {
                    if (!lease.try_lock_for(30ms)) {
                        throw hand::DeviceNotReadyError("wait for the current management operation to finish");
                    }
                } else {
                    lease.lock();
                }
                auto next = validated_update(parameters);
                const bool changes_polling = polling_changed(next);
                if (next.angle_echo_test) {
                    validate_echo(next, changes_polling);
                    if (update_echo && echo->enabled()) {
                        echo->renew();
                        if (parameters.size() == 1) {
                            result.successful = true;
                            return result;
                        }
                    }
                }
                // Prepare timers before changing the SDK, so allocation failures
                // leave the old plan intact.
                auto next_timers = configured ? make_timers(next) : TimerPair{};
                const bool changes_echo = update_echo && next.angle_echo_test != echo->enabled();
                if (active && device && (changes_polling || changes_echo)) {
                    apply_runtime_update(next, changes_polling, update_echo);
                }
                config = std::move(next);
                if (configured) {
                    publish_timer = std::move(next_timers.first);
                    diagnostic_timer = std::move(next_timers.second);
                }
                result.successful = true;
            } catch (const std::exception &error) {
                result.successful = false;
                result.reason = error_code(error) + ": " + error.what();
                report(error);
            }
            return result;
        }
        using TimerPair = std::pair<rclcpp::TimerBase::SharedPtr, rclcpp::TimerBase::SharedPtr>;
        TimerPair make_timers(const DriverConfig &next) {
            auto publish = node.create_wall_timer(
                std::chrono::duration_cast<std::chrono::nanoseconds>(
                    std::chrono::duration<double>(1.0 / std::max(100.0, next.publish_rate_hz))),
                [this] { publish_state(); }, state_group);
            const auto period = next.diagnostic_rate_hz == 0.0 ? 1.0 : 1.0 / next.diagnostic_rate_hz;
            auto diagnostic = node.create_wall_timer(
                std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::duration<double>(period)),
                [this] { publish_diagnostics(); }, state_group);
            if (next.diagnostic_rate_hz == 0.0) {
                diagnostic->cancel();
            }
            return {std::move(publish), std::move(diagnostic)};
        }
        void timers() {
            auto next = make_timers(config);
            publish_timer = std::move(next.first);
            diagnostic_timer = std::move(next.second);
        }
        bool wait_for_feedback(double &backoff) {
            bool reconnect = false;
            {
                std::shared_lock<std::shared_timed_mutex> const lease(gate, std::try_to_lock);
                if (lease.owns_lock() && active && device) {
                    const auto connected = device->get_health().connected();
                    if (!connected) {
                        echo->cancel();
                    }
                    reconnect = config.auto_reconnect && !echo->enabled() && !connected;
                    if (!reconnect) {
                        try {
                            if (config.device.runtime_behavior == hand::RuntimeBehavior::kPython) {
                                const auto previous = device->get_cached_snapshot();
                                (void)device->wait_for_cached_snapshot(previous, 20ms,
                                                                       config.angle_feedback != "query_only");
                            } else {
                                const auto previous = device->get_snapshot();
                                (void)device->wait_for_snapshot(previous, 20ms);
                            }
                            record_operation(counters.feedback_metrics);
                        } catch (const std::exception &error) {
                            record_operation(counters.feedback_metrics, &error);
                            report(error);
                        }
                        backoff = config.reconnect_initial_delay_s;
                    }
                }
            }
            return reconnect;
        }
        void start_worker() {
            worker_stop = false;
            cache_worker = std::thread([this] {
                auto next_recovery = std::chrono::steady_clock::now();
                double backoff = 0.1;
                while (!worker_stop) {
                    const bool reconnect = wait_for_feedback(backoff);
                    if (reconnect && std::chrono::steady_clock::now() >= next_recovery) {
                        std::unique_lock<std::shared_timed_mutex> const lease(gate, std::try_to_lock);
                        if (lease.owns_lock() && active && device && !worker_stop && !echo->enabled() &&
                            !device->get_health().connected()) {
                            try {
                                device->recover();
                                published.clear();
                                published_description.reset();
                                metadata_publish();
                                support_status();
                                backoff = config.reconnect_initial_delay_s;
                            } catch (const std::exception &error) {
                                report(error);
                            }
                            next_recovery = std::chrono::steady_clock::now() +
                                            std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                                                std::chrono::duration<double>(backoff));
                            backoff = std::min(config.reconnect_max_delay_s, backoff * 2);
                        }
                    }
                    publish_state();
                    std::this_thread::sleep_for(2ms);
                }
            });
        }

        explicit Impl(HandNode &owner, DeviceFactory make) : node(owner), factory(std::move(make)) {
            state_group = node.create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
            management_group = node.create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
            rcl_jump_threshold_t threshold{};
            threshold.on_clock_change = true;
            threshold.min_backward.nanoseconds = -1;
            jump_handler = node.get_clock()->create_jump_callback(
                nullptr,
                [weak = std::weak_ptr<AngleEchoTest>(echo)](const rcl_time_jump_t &) {
                    if (auto session = weak.lock()) {
                        session->cancel();
                    }
                },
                threshold);
            can_service = node.create_service<srv::ConfigureCAN>(
                "~/can_configuration",
                [this](const std::shared_ptr<srv::ConfigureCAN::Request> &request,
                       const std::shared_ptr<srv::ConfigureCAN::Response> &response) {
                    std::unique_lock<std::shared_timed_mutex> const lease(gate);
                    try {
                        require_active();
                        if (has_pending_commands()) {
                            throw hand::DeviceNotReadyError("wait for pending commands before CAN configuration");
                        }
                        const auto *const previous = device.get();
                        const auto generation = device->get_health().connection_generation;
                        try {
                            configure_can(device, config, factory, *request, *response);
                        } catch (...) {
                            refresh_after_can(previous, generation);
                            throw;
                        }
                        refresh_after_can(previous, generation);
                    } catch (const std::exception &error) {
                        response->success = false;
                        response->message = error_code(error) + ": " + error.what();
                        report(error);
                    }
                },
                service_qos(), management_group);
        }
        void refresh_after_can(const hand::HandDevice *previous, uint64_t generation) {
            if (!device || !device->is_open()) {
                active = false;
                subscriptions.clear();
            }
            if (device &&
                (previous != device.get() || !active || generation != device->get_health().connection_generation)) {
                published.clear();
                published_description.reset();
                published_identity_generation = 0;
                metadata_publish();
                if (active) {
                    subscriptions.clear();
                    create_command_interfaces(ros_capabilities(device->get_capabilities()));
                }
            }
        }
        template <typename T> Publisher<T> publisher(const std::string &topic, const rclcpp::QoS &qos) {
            // Plain publishers deliberately allow declared metadata in inactive state.
            // All device state and command status publications are explicitly gated.
            return rclcpp::create_publisher<T>(node, topic, qos);
        }
        void report(const std::exception &error) {
            RCLCPP_WARN(node.get_logger(), "%s: %s", error_code(error).c_str(), error.what());
        }
        void require_active() const {
            if (!active || !device) {
                throw hand::DeviceNotReadyError("lifecycle node is not active");
            }
            if (echo->enabled()) {
                throw hand::DeviceNotReadyError("stop angle_echo_test before using commands or management services");
            }
        }
        template <typename Response> void failure(Response &response, const std::exception &error) {
            response.error_code = error_code(error);
            response.message = error.what();
            report(error);
        }
        [[nodiscard]] std::chrono::milliseconds timeout(double seconds) const {
            const double shutdown = std::chrono::duration<double>(config.device.shutdown_timeout).count();
            if (!std::isfinite(seconds) || seconds <= 0 || seconds + std::max(0.05, 0.1 * seconds) >= shutdown) {
                throw hand::ValidationError(
                    "timeout_s must be positive and leave a worker margin below shutdown_timeout_s");
            }
            return std::chrono::milliseconds(static_cast<int64_t>(std::ceil(seconds * 1000.0)));
        }
        template <typename Service, typename Callback> void service(const std::string &name, Callback callback) {
            services.push_back(node.create_service<Service>(
                name,
                [this, callback](const std::shared_ptr<typename Service::Request> request,
                                 std::shared_ptr<typename Service::Response> response) {
                    try {
                        std::shared_lock<std::shared_timed_mutex> const lease(gate, std::try_to_lock);
                        if (!lease.owns_lock()) {
                            throw hand::DeviceNotReadyError("lifecycle transition in progress");
                        }
                        require_active();
                        callback(*request, *response);
                    } catch (const std::exception &error) {
                        if constexpr (std::is_same_v<Service, srv::SetRawValues> ||
                                      std::is_same_v<Service, srv::SubmitCommand>) {
                            record_operation(counters.command_metrics, &error);
                        }
                        failure(*response, error);
                    } catch (...) {
                        response->error_code = "internal";
                        response->message = "non-standard SDK exception";
                    }
                },
                service_qos(), management_group));
        }
        template <typename Submit>
        uint64_t track(Submit submit, uint64_t client_id = 0, uint64_t sequence = 0,
                       builtin_interfaces::msg::Time stamp = builtin_interfaces::msg::Time()) {
            const auto received = node.now();
            std::lock_guard<std::mutex> const lock(tracker_mutex);
            // Reserve tracking capacity BEFORE submitting: never lose an accepted
            // command merely because the ROS result tracker is full.
            if (tracked.size() >= config.max_tracked_commands) {
                throw hand::QueueFullError("ROS command tracker is full");
            }
            auto handle = submit();
            const auto id = handle.command_id();
            tracked.push_back({std::move(handle), client_id, sequence, stamp, received, 0, 0});
            record_operation(counters.command_metrics);
            return id;
        }
        void metadata_publish() {
            // The SDK only permits get_snapshot() while open. Configuration and
            // shutdown still publish the declared, unverified description.
            if (device) {
                metadata_publish(ros_capabilities(device->get_capabilities()), nullptr);
            }
        }
        void metadata_publish(const hand::DeviceCapabilities &caps, const hand::HandSnapshot *snapshot) {
            const auto identity = device->get_identity();
            const auto health = device->get_health();
            const auto *force = snapshot != nullptr ? current_force(*snapshot, health.connection_generation) : nullptr;
            auto message = device_description(caps, identity, health.connection_generation, force);
            message.verified = message.verified && health.connected() && health.identity_verified;
            // Compare all projected identity/descriptor fields, including changes
            // observed after activation, without serializing on the polling path.
            if (!published_description || message != *published_description) {
                sync_force_publishers(caps);
                description_pub->publish(message);
                published_description = std::move(message);
                support_status();
            }
            if (identity && (health.connection_generation != published_identity_generation ||
                             published_identity_timestamp != identity->timestamp)) {
                info_pub->publish(device_info(*identity));
                published_identity_generation = health.connection_generation;
                published_identity_timestamp = identity->timestamp;
            }
        }
        void reject(const std::exception &error, const CommandContext &context, const std::string &family) {
            record_operation(counters.command_metrics, &error);
            report(error);
            msg::HandCommandStatusBatch batch;
            msg::HandCommandStatus status;
            status.client_id = context.client_id;
            status.user_sequence = context.sequence;
            status.publisher_stamp = context.published;
            status.driver_received_stamp = context.received;
            status.family = family;
            status.stage = msg::HandCommandStatus::STAGE_FAILED;
            status.error_code = error_code(error);
            status.error_message = error.what();
            // Zero explicitly means rejected before SDK admission, not a fake SDK ID.
            batch.statuses.push_back(std::move(status));
            status_pub->publish(batch);
        }
        static const hand::ForceSample *current_force(const hand::HandSnapshot &snapshot, uint64_t generation) {
            if (!snapshot.force || !usable(snapshot.force->meta, generation)) {
                return nullptr;
            }
            return &*snapshot.force;
        }
        static bool has_sensor_info(const hand::DeviceCapabilities &caps) {
            const auto fields = caps.force_fields();
            return std::any_of(fields.begin(), fields.end(),
                               [](const auto &field) { return field.query_channel.has_value(); });
        }
        static bool can_read_stall(const hand::DeviceCapabilities &caps) {
            const auto *channel = caps.telemetry_channel(hand::TelemetrySemantic::kStallDetectionTimes);
            return channel != nullptr && channel->can_query && state_supported("stall_protection", caps);
        }
        [[nodiscard]] bool operation_supported(std::string_view name,
                                               const std::optional<hand::DeviceCapabilities> &caps) const {
            if (name == "recover") {
                return bool(device);
            }
            if (!caps) {
                return false;
            }
            const auto &operations = caps->operations;
            return (name == "get_device_info" && operations.read_device_info) ||
                   (name == "get_sensor_info" && has_sensor_info(*caps)) ||
                   (name == "get_stall_protection" && can_read_stall(*caps)) ||
                   (name == "can_configuration" && operations.read_can_configuration) ||
                   (name == "clear_faults" && operations.clear_faults) || (name == "enable" && operations.enable) ||
                   (name == "disable" && operations.disable) || (name == "calibrate" && operations.calibrate) ||
                   (name == "save_parameters" && operations.save_parameters);
        }
        void support_status() {
            diagnostic_msgs::msg::DiagnosticArray array;
            array.header.stamp = node.now();
            auto entry = [&](const std::string &name, bool supported, const std::string &detail) {
                diagnostic_msgs::msg::DiagnosticStatus status;
                status.name = std::string(node.get_fully_qualified_name()) + "/" + name;
                status.level = supported ? 0 : 2;
                status.message = supported ? "implemented" : "unsupported_operation: " + detail;
                array.status.push_back(std::move(status));
            };
            const auto caps =
                device ? std::optional<hand::DeviceCapabilities>(ros_capabilities(device->get_capabilities()))
                       : std::nullopt;
            for (auto semantic : kCommandInterfaces) {
                entry("command/" + semantic_name(semantic), caps && caps->supports(semantic),
                      "current SDK/model has no command implementation");
            }
            for (auto semantic : kStateInterfaces) {
                entry("state/" + semantic_name(semantic), caps && state_supported(semantic_name(semantic), *caps),
                      "current SDK/model exposes no telemetry projection");
            }
            for (auto semantic : kGetterInterfaces) {
                entry("get_" + semantic_name(semantic), caps && caps->supports(semantic),
                      "current SDK/model exposes no getter");
            }
            for (const auto *name :
                 {"get_device_info", "get_sensor_info", "can_configuration", "recover", "get_stall_protection",
                  "clear_faults", "enable", "disable", "calibrate", "save_parameters"}) {
                const bool supported = operation_supported(name, caps);
                entry(name, supported, "current SDK/model does not support this operation");
            }
            entry("state/angles", caps && state_supported("angles", *caps), "no SDK/model angle state");
            entry("state/stall_protection", caps && state_supported("stall_protection", *caps),
                  "no SDK/model stall protection");
            for (const auto *field_name : kForceInterfaces) {
                const std::string field(field_name);
                entry("state/force_" + field, caps && state_supported("force_" + field, *caps),
                      "no SDK/model force field");
            }
            for (auto semantic : kSetterInterfaces) {
                entry("set_" + semantic_name(semantic), caps && caps->supports(semantic), "no SDK/model setter");
            }
            for (const auto *name :
                 {"model/o20", "identity/extended_fields", "tactile/descriptor_window_flags",
                  "diagnostics/transport_bus_errors", "diagnostics/transport_estimated_utilization"}) {
                entry(name, false, "SDK has no corresponding public data/control interface");
            }
            support_pub->publish(array);
        }
        void create_command_interfaces(const hand::DeviceCapabilities &caps) {
            const auto session = ++command_session;
            if (caps.command(hand::CommandSemantic::kAngles) != nullptr) {
                subscriptions.push_back(node.create_subscription<msg::HandJointCommand>(
                    "~/command/angles", command_qos(), [this, session](msg::HandJointCommand::ConstSharedPtr command) {
                        std::shared_lock<std::shared_timed_mutex> const lease(gate, std::try_to_lock);
                        if (!lease.owns_lock() || session != command_session || !active) {
                            return;
                        }
                        try {
                            require_active();
                            track([&] { return submit_angles(*device, *command); }, command->client_id,
                                  command->user_sequence, command->publisher_stamp);
                        } catch (const std::exception &error) {
                            reject(error,
                                   {command->client_id, command->user_sequence, command->publisher_stamp, node.now()},
                                   "angle_target");
                        }
                    }));
            }
            for (auto semantic : kCommandInterfaces) {
                if (semantic == hand::CommandSemantic::kAngles || caps.command(semantic) == nullptr) {
                    continue;
                }
                const auto name = semantic_name(semantic);
                subscriptions.push_back(node.create_subscription<msg::HandRawCommand>(
                    "~/command/" + name, command_qos(),
                    [this, semantic, session](msg::HandRawCommand::ConstSharedPtr command) {
                        std::shared_lock<std::shared_timed_mutex> const lease(gate, std::try_to_lock);
                        if (!lease.owns_lock() || session != command_session || !active) {
                            return;
                        }
                        try {
                            require_active();
                            if (command->client_id == 0u) {
                                throw hand::ValidationError("client_id must be nonzero");
                            }
                            track([&] { return submit_raw(*device, semantic, command->raw); }, command->client_id,
                                  command->user_sequence, command->publisher_stamp);
                        } catch (const std::exception &error) {
                            reject(error,
                                   {command->client_id, command->user_sequence, command->publisher_stamp, node.now()},
                                   semantic_name(semantic));
                        }
                    }));
            }
        }
        void create_setters(const hand::DeviceCapabilities &caps) {
            for (auto semantic : kSetterInterfaces) {
                if (caps.command(semantic) == nullptr) {
                    continue;
                }
                service<srv::SetRawValues>(
                    "~/set_" + semantic_name(semantic), [this, semantic](const auto &request, auto &response) {
                        response.command_id =
                            track([&] { return submit_raw(*device, semantic, request.raw); }, 0, request.user_sequence);
                        response.accepted = true;
                        response.message = "command accepted; delivery is asynchronous";
                    });
            }
        }
        void create_raw_interfaces(const hand::DeviceCapabilities &caps) {
            angles_pub = publisher<msg::HandJointState>("~/state/angles", state_qos());
            for (auto semantic : kStateInterfaces) {
                if (caps.telemetry_channel(semantic) != nullptr) {
                    telemetry_pubs.emplace(semantic, publisher<msg::HandStateTelemetry>(
                                                         "~/state/" + semantic_name(semantic), state_qos()));
                }
            }
            for (auto semantic : kGetterInterfaces) {
                if (caps.telemetry_channel(semantic) == nullptr) {
                    continue;
                }
                service<srv::GetRawValues>(
                    "~/get_" + semantic_name(semantic), [this, semantic](const auto &request, auto &response) {
                        const auto current = ros_capabilities(device->get_capabilities());
                        const auto *capability = current.telemetry_channel(semantic);
                        if (!capability) {
                            throw hand::UnsupportedOperationError(semantic_name(semantic) +
                                                                  ": current SDK/model exposes no getter");
                        }
                        const auto sample = read_raw(*device, semantic, timeout(request.timeout_s));
                        if (!usable(sample.meta, device->get_health().connection_generation)) {
                            throw hand::DeviceNotReadyError("no valid sample for the current connection");
                        }
                        auto value = telemetry(sample, *capability, node.now());
                        response.header = value.header;
                        response.unit = std::move(value.unit);
                        response.raw = std::move(value.raw);
                        response.success = true;
                        response.message = "read completed";
                    });
            }
        }
        void sync_force_publishers(const hand::DeviceCapabilities &caps) {
            // Python learns L20 tactile support only after the device opens.
            if (caps.model == hand::Model::kL20 && !device->get_identity()) {
                field_pubs.clear();
                return;
            }
            for (const auto &field : caps.force_fields()) {
                const std::string name(field.name);
                if (!field.supported.value_or(false) || field.firmware_unsupported) {
                    field_pubs.erase(name);
                    published.erase("force/" + name);
                } else {
                    auto &pub = field_pubs[name];
                    if (!pub) {
                        pub = publisher<msg::HandForceField>("~/state/force_" + name, state_qos());
                    }
                }
            }
        }
        void read_stall(const srv::GetStallProtection::Request &request, srv::GetStallProtection::Response &response) {
            const auto caps = ros_capabilities(device->get_capabilities());
            if (!state_supported("stall_protection", caps)) {
                throw hand::UnsupportedOperationError("SDK/model does not expose stall protection");
            }
            const auto deadline = std::chrono::steady_clock::now() + timeout(request.timeout_s);
            for (auto semantic :
                 {hand::TelemetrySemantic::kStallDetectionTimes, hand::TelemetrySemantic::kStallThresholds,
                  hand::TelemetrySemantic::kStallHoldCurrents}) {
                if (!caps.supports(semantic)) {
                    continue;
                }
                const auto remaining =
                    std::chrono::duration_cast<std::chrono::milliseconds>(deadline - std::chrono::steady_clock::now());
                if (remaining <= 0ms) {
                    throw hand::TimeoutError("stall read exceeded overall timeout");
                }
                (void)read_raw(*device, semantic, remaining);
            }
            auto state = stall_message(device->get_snapshot(), caps, node.now());
            if (!state) {
                throw hand::DeviceNotReadyError("stall protection cache is incomplete");
            }
            response.header = state->header;
            response.detection_times = std::move(state->detection_times);
            response.detection_times_unit = std::move(state->detection_times_unit);
            response.thresholds = std::move(state->thresholds);
            response.thresholds_unit = std::move(state->thresholds_unit);
            response.hold_currents = std::move(state->hold_currents);
            response.hold_currents_unit = std::move(state->hold_currents_unit);
            response.success = true;
        }
        void create_sensor_interfaces(const hand::DeviceCapabilities &declared) {
            sync_force_publishers(declared);
            if (state_supported("stall_protection", declared)) {
                stall_pub = publisher<msg::HandStallProtectionState>("~/state/stall_protection", metadata_qos());
            }
            if (can_read_stall(declared)) {
                service<srv::GetStallProtection>("~/get_stall_protection", [this](const auto &request, auto &response) {
                    read_stall(request, response);
                });
            }
            if (has_sensor_info(declared)) {
                service<srv::GetSensorInfo>("~/get_sensor_info", [this](const auto &request, auto &response) {
                    const auto budget = timeout(request.timeout_s);
                    const auto generation = device->get_health().connection_generation;
                    const auto caps = ros_capabilities(device->get_capabilities());
                    if (!has_sensor_info(caps)) {
                        throw hand::UnsupportedOperationError("SDK/model has no tactile queries");
                    }
                    const auto snapshot = device->get_snapshot();
                    response.sensors = sensor_info(caps, current_force(snapshot, generation));
                    if (response.sensors.empty()) {
                        // HOP learns the sensor layout on the first descriptor read,
                        // even when periodic tactile polling is disabled.
                        const auto force = device->get_force(budget);
                        response.sensors = sensor_info(device->get_capabilities(), &force);
                    }
                    if (device->get_health().connection_generation != generation) {
                        response.sensors.clear();
                        throw hand::DeviceNotReadyError("connection changed during sensor read");
                    }
                    if (response.sensors.empty()) {
                        throw hand::DeviceNotReadyError("sensor descriptors are not available yet");
                    }
                    response.connection_generation = generation;
                    response.success = true;
                });
            }
            if (declared.operations.read_device_info) {
                service<srv::GetDeviceInfo>("~/get_device_info", [this](const auto &request, auto &response) {
                    // get_device_info() reopens SDK admission and cancels in-flight requests.
                    // v3 reads identity without interrupting the current polling session.
                    const auto identity = device->refresh_device_info(timeout(request.timeout_s));
                    response.info = device_info(identity);
                    response.success = true;
                });
            }
        }
        static std::string operation_name(hand::DeviceOperation operation) {
            switch (operation) {
            case hand::DeviceOperation::kClearFaults:
                return "clear_faults";
            case hand::DeviceOperation::kEnable:
                return "enable";
            case hand::DeviceOperation::kDisable:
                return "disable";
            case hand::DeviceOperation::kCalibrate:
                return "calibrate";
            case hand::DeviceOperation::kSaveParameters:
                return "save_parameters";
            default:
                throw hand::UnsupportedOperationError("operation has no ROS service");
            }
        }
        void create_operation_interfaces(const hand::DeviceCapabilities &caps) {
            for (auto operation :
                 {hand::DeviceOperation::kClearFaults, hand::DeviceOperation::kEnable, hand::DeviceOperation::kDisable,
                  hand::DeviceOperation::kCalibrate, hand::DeviceOperation::kSaveParameters}) {
                if (!caps.supports(operation)) {
                    continue;
                }
                const auto name = operation_name(operation);
                service<srv::SubmitCommand>("~/" + name, [this, operation](const auto &, auto &response) {
                    response.command_id = track([&] { return submit_operation(*device, operation); });
                    response.accepted = true;
                    response.message = "command accepted; delivery is asynchronous";
                });
            }
            services.push_back(node.create_service<srv::Recover>(
                "~/recover",
                [this](const std::shared_ptr<srv::Recover::Request> &request,
                       const std::shared_ptr<srv::Recover::Response> &response) {
                    try {
                        std::unique_lock<std::shared_timed_mutex> const lease(gate);
                        require_active();
                        device->recover_for(timeout(request->timeout_s));
                        published.clear();
                        published_description.reset();
                        metadata_publish();
                        support_status();
                        response->success = true;
                        response->message = "identity-verified recovery completed; targets not replayed";
                    } catch (const std::exception &error) {
                        failure(*response, error);
                    }
                },
                service_qos(), management_group));
        }
        void create_interfaces() {
            if (interfaces_created) {
                return;
            }
            const auto caps = ros_capabilities(device->get_capabilities());
            description_pub = publisher<msg::HandDeviceDescription>("~/_internal/description", metadata_qos());
            info_pub = publisher<msg::HandDeviceInfo>("~/device_info", metadata_qos());
            status_pub = publisher<msg::HandCommandStatusBatch>("~/command/status", status_qos());
            diagnostic_pub = publisher<diagnostic_msgs::msg::DiagnosticArray>("/diagnostics", rclcpp::QoS(10));
            support_pub = publisher<diagnostic_msgs::msg::DiagnosticArray>("~/interface_support", metadata_qos());
            create_setters(caps);
            create_raw_interfaces(caps);
            create_sensor_interfaces(caps);
            create_operation_interfaces(caps);
            interfaces_created = true;
            support_status();
        }
        static bool usable(const hand::SampleMeta &meta, uint64_t generation) {
            return meta.valid && meta.collected_at && meta.connection_generation == generation;
        }
        static std::optional<msg::HandStallProtectionState> stall_message(const hand::HandSnapshot &snapshot,
                                                                          const hand::DeviceCapabilities &caps,
                                                                          const rclcpp::Time &now) {
            msg::HandStallProtectionState result;
            auto oldest = std::chrono::steady_clock::time_point::max();
            auto convert = [&](const auto &sample, hand::TelemetrySemantic semantic, auto &raw, auto &unit) {
                const auto *cap = caps.telemetry_channel(semantic);
                if (!cap || !sample || !usable(sample->meta, snapshot.connection_generation)) {
                    return false;
                }
                auto state = telemetry(*sample, *cap, now);
                raw = std::move(state.raw);
                unit = std::move(state.unit);
                oldest = std::min(oldest, *sample->meta.collected_at);
                return true;
            };
            if (!convert(snapshot.stall_detection_times, hand::TelemetrySemantic::kStallDetectionTimes,
                         result.detection_times, result.detection_times_unit) ||
                !convert(snapshot.stall_hold_currents, hand::TelemetrySemantic::kStallHoldCurrents,
                         result.hold_currents, result.hold_currents_unit) ||
                (caps.supports(hand::TelemetrySemantic::kStallThresholds) &&
                 !convert(snapshot.stall_thresholds, hand::TelemetrySemantic::kStallThresholds, result.thresholds,
                          result.thresholds_unit))) {
                return std::nullopt;
            }
            result.header.stamp = project_time(oldest, now);
            return result;
        }
        bool changed(const std::string &key, const hand::SampleMeta &meta, uint64_t generation) {
            if (!usable(meta, generation)) {
                return false;
            }
            const Signature signature{generation, meta.sequence};
            const auto found = published.find(key);
            if (found != published.end() && found->second == signature) {
                return false;
            }
            published[key] = signature;
            return true;
        }
        void publish_status() {
            std::lock_guard<std::mutex> const lock(tracker_mutex);
            msg::HandCommandStatusBatch batch;
            auto flush = [&] {
                if (!batch.statuses.empty()) {
                    status_pub->publish(batch);
                    batch.statuses.clear();
                }
            };
            for (auto it = tracked.begin(); it != tracked.end();) {
                auto message = command_status(it->handle, {it->client_id, it->sequence, it->published, it->received},
                                              node.now(), config.publish_command_history);
                // Use the same history snapshot for change detection and terminality,
                // otherwise an ACK arriving between reads could be silently discarded.
                const bool done = message.stage == msg::HandCommandStatus::STAGE_FAILED ||
                                  message.stage == msg::HandCommandStatus::STAGE_SUPERSEDED ||
                                  message.stage == msg::HandCommandStatus::STAGE_ACKNOWLEDGED ||
                                  (message.stage == msg::HandCommandStatus::STAGE_DISPATCHED &&
                                   it->handle.ack_expectation() == hand::AckExpectation::kNone);
                if (message.stage != it->last_stage || message.sent_frames != it->sent_frames) {
                    it->last_stage = message.stage;
                    it->sent_frames = message.sent_frames;
                    batch.statuses.push_back(std::move(message));
                    if (batch.statuses.size() == 512) {
                        flush();
                    }
                }
                if (done) {
                    it = tracked.erase(it);
                } else {
                    ++it;
                }
            }
            flush();
        }
        void publish_joint_samples(const hand::HandSnapshot &snapshot, const hand::DeviceCapabilities &caps,
                                   const rclcpp::Time &now) {
            const auto generation = snapshot.connection_generation;
            if (snapshot.angles &&
                (config.angle_feedback != "query_only" ||
                 snapshot.angles->meta.delivery != hand::TelemetryDelivery::kCommandResponse) &&
                changed("angles", snapshot.angles->meta, generation)) {
                const auto value = angles(*snapshot.angles, caps, now);
                angles_pub->publish(value);
                state_published = true;
                if (joint_states_pub) {
                    sensor_msgs::msg::JointState joints;
                    joints.header = value.header;
                    // v3 mirrors raw positions. The driver does not infer radians.
                    joints.position = value.raw;
                    joint_states_pub->publish(joints);
                }
            }
            auto raw = [&](const auto &sample, hand::TelemetrySemantic semantic) {
                const auto *cap = caps.telemetry_channel(semantic);
                if (sample && cap && changed(semantic_name(semantic), sample->meta, generation)) {
                    telemetry_pubs.at(semantic)->publish(telemetry(*sample, *cap, now));
                    state_published = true;
                }
            };
            raw(snapshot.measured_speeds, hand::TelemetrySemantic::kMeasuredSpeeds);
            raw(snapshot.currents, hand::TelemetrySemantic::kCurrents);
            raw(snapshot.torques, hand::TelemetrySemantic::kTorques);
            raw(snapshot.temperatures, hand::TelemetrySemantic::kTemperatures);
            raw(snapshot.voltages, hand::TelemetrySemantic::kVoltages);
        }
        void publish_force_samples(const hand::HandSnapshot &snapshot, const hand::DeviceCapabilities &caps,
                                   const rclcpp::Time &now) {
            if (!snapshot.force) {
                return;
            }
            for (const auto &field : snapshot.force->fields) {
                const auto found = field_pubs.find(field.name);
                if (found != field_pubs.end() && found->second && found->second->get_subscription_count() > 0 &&
                    changed("force/" + field.name, field.meta, snapshot.connection_generation)) {
                    found->second->publish(force_field(field, caps, now));
                    state_published = true;
                }
            }
        }
        void publish_stall(const hand::HandSnapshot &snapshot, const hand::DeviceCapabilities &caps,
                           const rclcpp::Time &now) {
            const auto generation = snapshot.connection_generation;
            // Record independent signatures even if another setting has already changed.
            bool updated = snapshot.stall_detection_times &&
                           changed("stall/time", snapshot.stall_detection_times->meta, generation);
            updated |=
                snapshot.stall_thresholds && changed("stall/threshold", snapshot.stall_thresholds->meta, generation);
            updated |= snapshot.stall_hold_currents &&
                       changed("stall/current", snapshot.stall_hold_currents->meta, generation);
            if (updated && stall_pub) {
                if (const auto state = stall_message(snapshot, caps, now)) {
                    stall_pub->publish(*state);
                    state_published = true;
                }
            }
        }
        void publish_state() {
            std::shared_lock<std::shared_timed_mutex> const lease(gate, std::try_to_lock);
            if (!lease.owns_lock() || !active || !device) {
                return;
            }
            std::lock_guard<std::mutex> const publication(publication_mutex);
            try {
                publish_status();
                if (!device->is_open()) {
                    metadata_publish();
                    return;
                }
                const auto snapshot = device->get_snapshot();
                const auto caps = ros_capabilities(device->get_capabilities());
                metadata_publish(caps, &snapshot);
                if (config.publish_rate_hz == 0 || !published_description->verified ||
                    snapshot.connection_generation != published_description->connection_generation) {
                    return;
                }
                const auto now = node.now();
                state_published = false;
                publish_joint_samples(snapshot, caps, now);
                publish_force_samples(snapshot, caps, now);
                publish_stall(snapshot, caps, now);
                if (state_published) {
                    record_operation(counters.state_metrics);
                }
            } catch (const std::exception &error) {
                record_operation(counters.state_metrics, &error);
                report(error);
            }
        }
        void publish_diagnostics() {
            std::shared_lock<std::shared_timed_mutex> const lease(gate, std::try_to_lock);
            if (!lease.owns_lock() || !diagnostic_pub || config.diagnostic_rate_hz == 0) {
                return;
            }
            diagnostic_msgs::msg::DiagnosticArray array;
            array.header.stamp = node.now();
            diagnostic_msgs::msg::DiagnosticStatus status;
            status.name = std::string(node.get_fully_qualified_name()) + ": hand_driver";
            const auto health = device ? device->get_health() : hand::HandHealth{};
            const auto caps = device ? ros_capabilities(device->get_capabilities()) : hand::DeviceCapabilities{};
            status.hardware_id = device ? wire_model(caps.model) : "undiscovered";
            hand::HandSnapshot snapshot;
            if (active && device && health.connected()) {
                try {
                    snapshot = config.device.runtime_behavior == hand::RuntimeBehavior::kPython
                                   ? device->get_cached_snapshot()
                                   : device->get_snapshot();
                } catch (const hand::HandError &error) {
                    // A concurrent disconnect must not terminate the diagnostics callback.
                    report(error);
                }
            }
            DriverMetrics snapshot_metrics;
            {
                std::lock_guard<std::mutex> const lock(metrics_mutex);
                snapshot_metrics = counters;
            }
            append_diagnostics(status, config, active, snapshot_metrics, health, snapshot, caps, echo->status());
            array.status.push_back(std::move(status));
            if (active && device && caps.supports(hand::TelemetrySemantic::kFaults)) {
                array.status.push_back(fault_diagnostics(node.get_fully_qualified_name(), snapshot, caps,
                                                         device->get_identity(), node.now()));
            }
            diagnostic_pub->publish(array);
        }
        void deactivate() {
            active = false;
            subscriptions.clear();
            worker_stop = true;
            if (cache_worker.joinable()) {
                cache_worker.join();
            }
            echo->stop(config.device.shutdown_timeout);
            if (device && device->is_open()) {
                device->stop_polling();
            }
            if (status_pub && node.get_node_base_interface()->get_context()->is_valid()) {
                publish_status();
            }
        }
        void close() {
            deactivate();
            if (device) {
                device->close();
            }
            // Closing terminalizes accepted setters; publish their last results before
            // retiring handles. A failed close keeps all ownership for a later retry.
            if (interfaces_created && node.get_node_base_interface()->get_context()->is_valid()) {
                publish_status();
                metadata_publish();
            } else {
                std::lock_guard<std::mutex> const lock(tracker_mutex);
                tracked.clear();
            }
        }
        void cleanup() {
            close();
            joint_states_pub.reset();
            publish_timer.reset();
            diagnostic_timer.reset();
            published.clear();
            published_description.reset();
            published_identity_generation = 0;
            published_identity_timestamp.reset();
            services.clear();
            field_pubs.clear();
            telemetry_pubs.clear();
            angles_pub.reset();
            stall_pub.reset();
            diagnostic_pub.reset();
            description_pub.reset();
            status_pub.reset();
            info_pub.reset();
            support_pub.reset();
            interfaces_created = false;
            {
                std::lock_guard<std::mutex> const lock(metrics_mutex);
                counters = {};
            }
            device.reset();
            configured = false;
        }
    };

    HandNode::HandNode(const rclcpp::NodeOptions &options, DeviceFactory factory)
        : LifecycleNode("linkerbot_hand", options) {
        linkerbot_hand_ros_cpp::declare_parameters(*this);
        impl_ = std::make_unique<Impl>(*this, std::move(factory));
        impl_->parameter_callback = add_on_set_parameters_callback(
            [this](const auto &parameters) { return impl_->update_parameters(parameters); });
    }
    HandNode::~HandNode() {
        try {
            std::unique_lock<std::shared_timed_mutex> const lease(impl_->gate);
            impl_->cleanup();
        } catch (const std::exception &error) {
            RCLCPP_ERROR(get_logger(), "driver cleanup: %s", error.what());
        }
    }
    HandNode::CallbackReturn HandNode::on_configure(const rclcpp_lifecycle::State & /*previous_state*/) {
        std::unique_lock<std::shared_timed_mutex> const lease(impl_->gate);
        try {
            if (impl_->configured || impl_->device) {
                throw hand::LifecycleError("cleanup previous configuration first");
            }
            impl_->config = read_config(*this);
            if (impl_->config.publish_joint_states) {
                impl_->joint_states_pub = impl_->publisher<sensor_msgs::msg::JointState>("~/joint_states", state_qos());
            }
            impl_->tracked.reserve(impl_->config.max_tracked_commands);
            if (!impl_->config.discover) {
                impl_->device = impl_->factory ? impl_->factory(impl_->config.device) : make_device(impl_->config);
                if (!impl_->device) {
                    throw hand::InternalError("device factory returned null");
                }
                impl_->create_interfaces();
                impl_->metadata_publish();
                impl_->support_status();
            }
            impl_->timers();
            impl_->configured = true;
            return CallbackReturn::SUCCESS;
        } catch (const std::exception &error) {
            impl_->report(error);
            try {
                impl_->cleanup();
            } catch (const std::exception &cleanup_error) {
                impl_->report(cleanup_error);
            }
            return CallbackReturn::FAILURE;
        }
    }
    HandNode::CallbackReturn HandNode::on_activate(const rclcpp_lifecycle::State & /*previous_state*/) {
        std::unique_lock<std::shared_timed_mutex> const lease(impl_->gate);
        try {
            if (!impl_->configured) {
                throw hand::LifecycleError("driver is not configured");
            }
            if (impl_->config.angle_echo_test) {
                throw hand::LifecycleError("enable angle_echo_test manually after activation");
            }
            if (!impl_->device) {
                hand::PlatformDiscoverySource source;
                const auto report = source.scan(impl_->config.discovery);
                // Identity discovery intentionally happens only during activation.
                const auto &candidate = report.require_one();
                const auto runtime = runtime_config(impl_->config.device, candidate.model());
                impl_->config.device = candidate.make_config(runtime);
                impl_->device = candidate.create_hand_device(runtime);
            }
            if (!impl_->device->is_open()) {
                impl_->device->open();
            }
            const auto caps = ros_capabilities(impl_->device->get_capabilities());
            resolve_polling(impl_->config, caps);
            impl_->create_interfaces();
            if (!impl_->config.polling.empty()) {
                impl_->device->start_polling(impl_->config.polling);
            }
            impl_->published.clear();
            impl_->published_identity_generation = 0;
            impl_->metadata_publish();
            impl_->support_status();
            impl_->create_command_interfaces(caps);
            impl_->active = true;
            impl_->start_worker();
            return CallbackReturn::SUCCESS;
        } catch (const std::exception &error) {
            impl_->report(error);
            try {
                impl_->close();
            } catch (const std::exception &cleanup_error) {
                impl_->report(cleanup_error);
            }
            return CallbackReturn::FAILURE;
        }
    }
    HandNode::CallbackReturn HandNode::on_deactivate(const rclcpp_lifecycle::State & /*previous_state*/) {
        std::unique_lock<std::shared_timed_mutex> const lease(impl_->gate);
        try {
            impl_->deactivate();
            return CallbackReturn::SUCCESS;
        } catch (const std::exception &error) {
            impl_->report(error);
            return CallbackReturn::ERROR;
        }
    }
    HandNode::CallbackReturn HandNode::on_cleanup(const rclcpp_lifecycle::State & /*previous_state*/) {
        std::unique_lock<std::shared_timed_mutex> const lease(impl_->gate);
        try {
            impl_->cleanup();
            return CallbackReturn::SUCCESS;
        } catch (const std::exception &error) {
            impl_->report(error);
            return CallbackReturn::FAILURE;
        }
    }
    HandNode::CallbackReturn HandNode::on_shutdown(const rclcpp_lifecycle::State &state) { return on_cleanup(state); }
    HandNode::CallbackReturn HandNode::on_error(const rclcpp_lifecycle::State &state) { return on_cleanup(state); }
} // namespace linkerbot_hand_ros_cpp
