#pragma once

#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <linkerbot/hand/api/commands.hpp>
#include <mutex>
#include <optional>
#include <string>
#include <thread>

namespace linkerbot::hand {
    class HandDevice;
}

namespace linkerbot_hand_ros_cpp {
    struct DriverConfig;

    // The lifecycle owner serializes start/stop and keeps the device alive until
    // stop succeeds. Clock callbacks may cancel without joining the worker.
    class AngleEchoTest {
    public:
        struct Status {
            bool running = false;
            uint64_t completed = 0;
            std::string error;
            double achieved_hz = 0.0;
        };

        AngleEchoTest() = default;
        ~AngleEchoTest();
        AngleEchoTest(const AngleEchoTest &) = delete;
        AngleEchoTest &operator=(const AngleEchoTest &) = delete;
        AngleEchoTest(AngleEchoTest &&) = delete;
        AngleEchoTest &operator=(AngleEchoTest &&) = delete;

        static void validate(linkerbot::hand::HandDevice &device, const DriverConfig &config);
        void start(linkerbot::hand::HandDevice &device, const DriverConfig &config);
        void renew();
        void cancel() noexcept;
        void stop(std::chrono::milliseconds timeout);
        [[nodiscard]] bool enabled() const;
        [[nodiscard]] Status status() const;

    private:
        using Clock = std::chrono::steady_clock;
        struct Session;
        static Session prepare(linkerbot::hand::HandDevice &device, const DriverConfig &config);
        void run(const Session &session);
        bool active() const;
        [[nodiscard]] bool lease_valid() const; // Caller holds mutex_.
        bool confirmed(const Session &session, const linkerbot::hand::CommandHandle &handle, uint64_t sequence) const;
        void wait_until(Clock::time_point due);

        mutable std::mutex mutex_;
        std::condition_variable changed_;
        bool enabled_ = false;
        bool cancelled_ = false;
        Clock::time_point deadline_;
        Clock::time_point started_;
        Clock::time_point finished_;
        Status status_;
        // Only the worker touches the handle until stop has joined it.
        std::optional<linkerbot::hand::CommandHandle> handle_;
        std::thread worker_;
    };
} // namespace linkerbot_hand_ros_cpp
