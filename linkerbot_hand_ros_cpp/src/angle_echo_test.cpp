#include "linkerbot_hand_ros_cpp/angle_echo_test.hpp"
#include "linkerbot_hand_ros_cpp/driver_config.hpp"
#if __has_include(<bits/chrono.h>)
#include <bits/chrono.h>
#endif
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <exception>
#include <functional>
#include <limits>
#include <linkerbot/hand/api/commands.hpp>
#include <linkerbot/hand/api/device.hpp>
#include <linkerbot/hand/api/events.hpp>
#include <linkerbot/hand/api/readings.hpp>
#include <linkerbot/hand/api/snapshot.hpp>
#include <linkerbot/hand/capabilities.hpp>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

namespace linkerbot_hand_ros_cpp {
    using namespace std::chrono_literals;

    namespace {
        constexpr auto kLease = 5s;
        constexpr auto kWaitSlice = 20ms;
        constexpr auto kInvalidPose = "实测角度无效、过期、未更新或连接代次变化，收发测试已停止";

        struct Pose {
            std::vector<int32_t> values;
            uint64_t sequence = 0;
        };

        // The SDK refreshes age and invalidates retained samples on disconnect.
        // Only measured device data may be used as a target, never a command cache.
        Pose checked_pose(const hand::HandSnapshot &snapshot, const hand::CommandCapability &command,
                          uint64_t generation, uint64_t previous) {
            if (snapshot.connection_generation != generation || !snapshot.angles) {
                throw std::runtime_error(kInvalidPose);
            }
            const auto &angle = *snapshot.angles;
            const auto &meta = angle.meta;
            if (!meta.valid || meta.stale || !meta.within_declared_range || meta.sequence <= previous ||
                meta.connection_generation != generation ||
                meta.origin != hand::TelemetryValueOrigin::kDeviceMeasured || angle.raw.empty() ||
                angle.raw.size() != command.channels.size()) {
                throw std::runtime_error(kInvalidPose);
            }
            std::vector<int32_t> pose;
            pose.reserve(angle.raw.size());
            for (const auto value : angle.raw) {
                const auto *range = command.range_for(pose.size());
                if (range == nullptr || !range->contains(value) || std::trunc(value) != value ||
                    value < std::numeric_limits<int32_t>::min() || value > std::numeric_limits<int32_t>::max()) {
                    throw std::runtime_error(kInvalidPose);
                }
                pose.push_back(static_cast<int32_t>(value));
            }
            return {std::move(pose), meta.sequence};
        }

        std::chrono::milliseconds wait_slice(std::chrono::steady_clock::time_point deadline, const char *error) {
            const auto remaining = deadline - std::chrono::steady_clock::now();
            if (remaining <= 0ms) {
                throw std::runtime_error(error);
            }
            return std::min(kWaitSlice, std::chrono::ceil<std::chrono::milliseconds>(remaining));
        }
    } // namespace

    struct AngleEchoTest::Session {
        std::reference_wrapper<hand::HandDevice> device;
        hand::CommandCapability command;
        uint64_t generation = 0;
        Clock::duration period{};
        std::chrono::milliseconds timeout{};
    };

    AngleEchoTest::Session AngleEchoTest::prepare(hand::HandDevice &device, const DriverConfig &config) {
        const auto caps = device.get_capabilities();
        const auto *command = caps.command(hand::CommandSemantic::kAngles);
        if (command == nullptr || !command->returns_current_state) {
            throw std::runtime_error("该设备未声明角度命令返回实测角度，不支持收发测试");
        }
        if (!std::isfinite(config.angles_hz) || config.angles_hz < 0.001 || config.angles_hz > 1000.0) {
            throw std::runtime_error("请先设置大于零的角度频率");
        }
        const bool query_only =
            std::any_of(config.polling.begin(), config.polling.end(), [](const hand::PollingChannel &channel) {
                return channel.semantic == hand::TelemetrySemantic::kAngles &&
                       channel.angle_feedback == hand::AngleFeedbackPolicy::kQueryOnly;
            });
        if (query_only || (config.angle_feedback != "adaptive" && config.angle_feedback != "command_feedback_only")) {
            throw std::runtime_error("收发测试需要 adaptive 或 command_feedback_only 反馈策略");
        }
        const auto snapshot = device.get_cached_snapshot();
        const auto generation = snapshot.connection_generation;
        checked_pose(snapshot, *command, generation, 0);
        const auto period =
            std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(1.0 / config.angles_hz));
        return {device, *command, generation, period, config.device.shutdown_timeout};
    }

    void AngleEchoTest::validate(hand::HandDevice &device, const DriverConfig &config) { prepare(device, config); }

    void AngleEchoTest::start(hand::HandDevice &device, const DriverConfig &config) {
        auto session = prepare(device, config);
        if (device.get_health().pending_commands() != 0) {
            throw std::runtime_error("仍有待发控制命令，请等待完成后开启测试");
        }
        const std::lock_guard<std::mutex> lock(mutex_);
        if (enabled_) {
            throw std::runtime_error("请先关闭当前角度收发测试");
        }
        started_ = Clock::now();
        deadline_ = started_ + kLease;
        finished_ = {};
        cancelled_ = false;
        status_ = {};
        worker_ = std::thread(&AngleEchoTest::run, this, std::move(session));
        enabled_ = true;
        status_.running = true;
    }

    AngleEchoTest::~AngleEchoTest() {
        cancel();
        if (worker_.joinable()) {
            worker_.join();
        }
    }

    void AngleEchoTest::cancel() noexcept {
        const std::lock_guard<std::mutex> lock(mutex_);
        cancelled_ = true;
        changed_.notify_all();
    }

    void AngleEchoTest::renew() {
        const std::lock_guard<std::mutex> lock(mutex_);
        const auto now = Clock::now();
        if (cancelled_ || !status_.running || now >= deadline_) {
            throw std::runtime_error(status_.error.empty() ? "收发测试已停止，请先关闭开关再重新开启" : status_.error);
        }
        deadline_ = now + kLease;
    }

    void AngleEchoTest::stop(std::chrono::milliseconds timeout) {
        const auto deadline = Clock::now() + timeout;
        cancel();
        if (worker_.joinable()) {
            std::unique_lock<std::mutex> lock(mutex_);
            if (!changed_.wait_until(lock, deadline, [this] { return !status_.running; })) {
                throw std::runtime_error("角度收发测试线程尚未停止");
            }
            lock.unlock();
            worker_.join();
        }
        if (handle_ && !handle_->done()) {
            const auto remaining = std::chrono::ceil<std::chrono::milliseconds>(deadline - Clock::now());
            if (remaining <= 0ms || !handle_->wait_for(remaining)) {
                throw std::runtime_error("角度收发测试命令尚未完成");
            }
        }
        handle_.reset();
        const std::lock_guard<std::mutex> lock(mutex_);
        enabled_ = false;
    }

    bool AngleEchoTest::enabled() const {
        const std::lock_guard<std::mutex> lock(mutex_);
        return enabled_;
    }

    AngleEchoTest::Status AngleEchoTest::status() const {
        const std::lock_guard<std::mutex> lock(mutex_);
        auto result = status_;
        if (result.completed != 0) {
            const auto elapsed = (result.running ? Clock::now() : finished_) - started_;
            result.achieved_hz =
                static_cast<double>(result.completed) / std::max(1e-9, std::chrono::duration<double>(elapsed).count());
        }
        return result;
    }

    bool AngleEchoTest::active() const {
        const std::lock_guard<std::mutex> lock(mutex_);
        return lease_valid();
    }

    bool AngleEchoTest::lease_valid() const {
        if (!cancelled_ && Clock::now() >= deadline_) {
            throw std::runtime_error("浏览器续租超时，收发测试已停止");
        }
        return !cancelled_;
    }

    bool AngleEchoTest::confirmed(const Session &session, const hand::CommandHandle &handle, uint64_t sequence) const {
        const auto deadline = Clock::now() + session.timeout;
        while (!handle.done()) {
            if (!active()) {
                return false;
            }
            (void)handle.wait_for(wait_slice(deadline, "角度命令等待超时"));
        }
        if (const auto failure = handle.error()) {
            std::rethrow_exception(failure);
        }
        if (handle.stage() == hand::CommandStage::kAcknowledged) {
            return true;
        }
        if (handle.stage() != hand::CommandStage::kDispatched ||
            handle.ack_support() != hand::AckSupport::kUnsupported) {
            throw std::runtime_error("角度命令未确认");
        }

        // DISPATCHED confirms only the write. A newer polling response cannot
        // stand in for the measured feedback from this command.
        const auto feedback_deadline = Clock::now() + session.timeout;
        auto &device = session.device.get();
        auto snapshot = device.get_cached_snapshot();
        while (active()) {
            const auto timeout = wait_slice(feedback_deadline, "角度命令已发送，但未收到新的实测角度回传");
            if (snapshot.connection_generation != session.generation) {
                throw std::runtime_error("连接代次变化，收发测试已停止");
            }
            if (!snapshot.angles || !snapshot.angles->meta.valid) {
                throw std::runtime_error(kInvalidPose);
            }
            if (snapshot.angles->meta.sequence > sequence &&
                snapshot.angles->meta.delivery == hand::TelemetryDelivery::kCommandResponse) {
                checked_pose(snapshot, session.command, session.generation, sequence);
                return true;
            }
            snapshot = device.wait_for_cached_snapshot(snapshot, timeout);
        }
        return false;
    }

    void AngleEchoTest::wait_until(Clock::time_point due) {
        std::unique_lock<std::mutex> lock(mutex_);
        ++status_.completed;
        // Renewal can move the lease beyond the current wake-up. Recheck
        // both deadlines before admitting another target, even at low rates.
        while (!cancelled_ && Clock::now() < std::min(due, deadline_)) {
            const auto wake = std::min(due, deadline_);
            changed_.wait_until(lock, wake, [this] { return cancelled_; });
        }
    }

    void AngleEchoTest::run(const Session &session) {
        auto &device = session.device.get();
        const auto slack = std::min(session.period / 2, Clock::duration(250us));
        auto due = Clock::now();
        std::string error;
        try {
            uint64_t previous = 0;
            while (active()) {
                const auto started = Clock::now();
                const auto late = started - due;
                // Correct small wake-up delays without issuing catch-up bursts.
                due = started + session.period - (late >= 0ms && late <= session.period ? std::min(late, slack) : 0ms);
                const auto snapshot = device.get_cached_snapshot();
                const auto pose = checked_pose(snapshot, session.command, session.generation, previous);
                // Serialize the final lease check and admission with cancellation.
                {
                    const std::lock_guard<std::mutex> lock(mutex_);
                    if (!lease_valid()) {
                        break;
                    }
                    handle_.emplace(device.set_angles(pose.values));
                }
                if (!confirmed(session, handle_.value(), pose.sequence)) {
                    break;
                }
                previous = pose.sequence;
                wait_until(due);
            }
            if (previous != 0 && handle_ && handle_->done()) {
                checked_pose(device.get_cached_snapshot(), session.command, session.generation, previous);
            }
        } catch (const std::exception &exception) {
            error = exception.what();
        } catch (...) {
            error = "角度收发测试异常停止";
        }
        const std::lock_guard<std::mutex> lock(mutex_);
        status_.error = std::move(error);
        status_.running = false;
        finished_ = Clock::now();
        changed_.notify_all();
    }
} // namespace linkerbot_hand_ros_cpp
