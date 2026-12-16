#pragma once
#include "linkerbot_hand_ros_cpp/driver_config.hpp"
#include <array>

namespace linkerbot_hand_ros_cpp {
    // Only streaming targets use best-effort subscriptions. Configuration writes
    // use the reliable SetRawValues services, including accelerations and motion times.
    inline constexpr std::array kCommandInterfaces{
        hand::CommandSemantic::kAngles, hand::CommandSemantic::kSpeeds, hand::CommandSemantic::kCurrentLimits,
        hand::CommandSemantic::kTorqueLimits, hand::CommandSemantic::kTorques};
    inline constexpr std::array kSetterInterfaces{hand::CommandSemantic::kAccelerations,
                                                  hand::CommandSemantic::kMotionTimes,
                                                  hand::CommandSemantic::kStallDetectionTimes,
                                                  hand::CommandSemantic::kStallThresholds,
                                                  hand::CommandSemantic::kStallHoldCurrents,
                                                  hand::CommandSemantic::kLimitCompensations,
                                                  hand::CommandSemantic::kPositionKp,
                                                  hand::CommandSemantic::kPositionKd,
                                                  hand::CommandSemantic::kTorqueKd};
    inline constexpr std::array kGetterInterfaces{
        hand::TelemetrySemantic::kConfiguredSpeeds, hand::TelemetrySemantic::kConfiguredAccelerations,
        hand::TelemetrySemantic::kCurrentLimits,    hand::TelemetrySemantic::kTorqueLimits,
        hand::TelemetrySemantic::kMotionTimes,      hand::TelemetrySemantic::kLimitCompensations,
        hand::TelemetrySemantic::kPositionKp,       hand::TelemetrySemantic::kPositionKd,
        hand::TelemetrySemantic::kTorqueKd};
    inline constexpr std::array kStateInterfaces{
        hand::TelemetrySemantic::kMeasuredSpeeds, hand::TelemetrySemantic::kCurrents, hand::TelemetrySemantic::kTorques,
        hand::TelemetrySemantic::kTemperatures, hand::TelemetrySemantic::kVoltages};
    inline constexpr std::array kForceInterfaces{"fn", "fns", "ft", "fts", "fd", "fds", "px", "xyz",
                                                 "xs", "ys",  "zs", "t",   "x",  "y",   "z"};
} // namespace linkerbot_hand_ros_cpp
