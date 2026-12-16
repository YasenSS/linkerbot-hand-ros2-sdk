#pragma once
#include "linkerbot_hand_ros_cpp/angle_echo_test.hpp"
#include "linkerbot_hand_ros_cpp/driver_config.hpp"
#include <cstdint>
#include <diagnostic_msgs/msg/diagnostic_status.hpp>
#include <linkerbot/hand/api/snapshot.hpp>
#include <linkerbot/hand/health.hpp>
#include <string>

namespace linkerbot_hand_ros_cpp {
    struct OperationCounters {
        uint64_t successes = 0;
        uint64_t errors = 0;
        bool failed = false;
    };
    struct DriverMetrics {
        OperationCounters state_metrics, command_metrics, feedback_metrics;
        std::string last_ros_error;
    };
    void append_diagnostics(diagnostic_msgs::msg::DiagnosticStatus &status, const DriverConfig &config, bool active,
                            const DriverMetrics &metrics, const hand::HandHealth &health,
                            const hand::HandSnapshot &snapshot, const hand::DeviceCapabilities &caps,
                            const AngleEchoTest::Status &echo_state);
}
