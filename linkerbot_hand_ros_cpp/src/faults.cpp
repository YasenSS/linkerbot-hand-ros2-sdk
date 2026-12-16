#include "linkerbot/hand/api/readings.hpp"
#include "linkerbot/hand/api/snapshot.hpp"
#include "linkerbot/hand/capabilities.hpp"
#include "linkerbot/hand/fault_status.hpp"
#include "linkerbot/hand/identity.hpp"
#include "linkerbot_hand_ros_cpp/conversions.hpp"
#include "linkerbot_hand_ros_cpp/driver_config.hpp"
#include "linkerbot_hand_ros_cpp/public_contract.hpp"
#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <diagnostic_msgs/msg/diagnostic_status.hpp>
#include <diagnostic_msgs/msg/key_value.hpp>
#include <linkerbot/hand/l20/fault.hpp>
#include <linkerbot/hand/l20lite/fault.hpp>
#include <linkerbot/hand/l30/fault.hpp>
#include <linkerbot/hand/l6/fault.hpp>
#include <linkerbot/hand/o30/fault.hpp>
#include <linkerbot/hand/o6/fault.hpp>
#include <optional>
#include <rclcpp/time.hpp>
#include <string>
#include <string_view>
#include <utility>

namespace linkerbot_hand_ros_cpp {
    namespace {
        bool fault_state_supported(const hand::DeviceCapabilities &caps,
                                   const std::optional<hand::DeviceIdentity> &identity) {
            if (!caps.supports(hand::TelemetrySemantic::kFaults)) {
                return false;
            }
            if (caps.model == hand::Model::kO30) {
                // Legacy HOP exposes bytes without defined bit meanings. Never decode
                // those bytes using the modern protocol's flags.
                return identity && identity->protocol_version &&
                       (*identity->protocol_version == "0.0.4" || *identity->protocol_version == "V0.0.4");
            }
            return caps.model == hand::Model::kL6 || caps.model == hand::Model::kO6 ||
                   caps.model == hand::Model::kL20Lite || caps.model == hand::Model::kL20 ||
                   caps.model == hand::Model::kL30;
        }
    }

    bool state_supported(const std::string &name, const hand::DeviceCapabilities &caps) {
        if (name.rfind("force_", 0) == 0) {
            const auto fields = caps.force_fields();
            const auto found = std::find_if(fields.begin(), fields.end(), [&](const auto &field) {
                return name == "force_" + std::string(field.name);
            });
            if (found == fields.end() || !found->supported.value_or(false) || found->firmware_unsupported) {
                return false;
            }
            const auto &channel = found->query_channel;
            return channel && caps.supports(*channel);
        }
        if (name == "stall_protection") {
            return caps.supports(hand::TelemetrySemantic::kStallDetectionTimes) &&
                   caps.supports(hand::TelemetrySemantic::kStallHoldCurrents);
        }
        if (name == "angles") {
            return caps.supports(hand::TelemetrySemantic::kAngles);
        }
        const auto *const found = std::find_if(kStateInterfaces.begin(), kStateInterfaces.end(),
                                               [&](auto semantic) { return name == semantic_name(semantic); });
        return found != kStateInterfaces.end() && caps.supports(*found);
    }

    namespace {
        std::string decode_joint_fault(uint8_t raw, hand::Model model) {
            std::string result;
            uint8_t known = 0;
            auto append = [&](const char *code) {
                if (!result.empty()) {
                    result += "; ";
                }
                result += code;
            };
            auto flag = [&](auto bit, const char *code) {
                const auto mask = static_cast<uint8_t>(bit);
                known |= mask;
                if ((raw & mask) != 0) {
                    append(code);
                }
            };
            if (model == hand::Model::kL6) {
                using Code = hand::l6::FaultCode;
                flag(Code::kMcuOvertemp, "mcu_over_temperature: MCU 过温");
                flag(Code::kMotorOvertemp, "motor_over_temperature: 电机过温");
                flag(Code::kOverload2, "overload_2: 二级过载");
                flag(Code::kOverload1, "overload_1: 一级过载");
                flag(Code::kPhaseAOvercurrent, "phase_a_over_current: A 相过流");
                flag(Code::kPhaseCOvercurrent, "phase_c_over_current: C 相过流");
                flag(Code::kPhaseBOvercurrent, "phase_b_over_current: B 相过流");
            } else if (model == hand::Model::kL20) {
                using Code = hand::l20::L20FaultCode;
                flag(Code::kMotorOverCurrent, "over_current: 过流");
                flag(Code::kOverTemperature, "over_temperature: 过温");
                flag(Code::kVoltageAbnormal, "voltage_abnormal: 电压异常（协议可能不区分过压与欠压）");
                flag(Code::kMotorCommAbnormal, "motor_communication_abnormal: 电机通信异常");
                flag(Code::kSoftRotorLock, "soft_rotor_lock: 软件判断过流");
                flag(Code::kSelfCheckAbnormal, "motor_self_test_abnormal: 电机自检异常");
                flag(Code::kMotorStallFault, "motor_stall: 电机异常（失速）");
                flag(Code::kMotorRotorLock, "motor_rotor_lock: 电机堵转");
            } else if (model == hand::Model::kO30) {
                using Code = hand::o30::FaultCode;
                flag(Code::kHandLayerStall, "hand_layer_stall: 手层堵转");
                flag(Code::kActuatorLayerStall, "actuator_layer_stall: 执行器层堵转");
                flag(Code::kOverCurrent, "over_current: 过流");
                flag(Code::kOverTemperature, "over_temperature: 过温");
                flag(Code::kActuatorAbnormal, "actuator_abnormal: 执行器异常");
                flag(Code::kActuatorOffline, "actuator_offline: 执行器离线");
            } else {
                auto common = [&](auto voltage, auto encoder, auto temperature, auto current, auto load) {
                    flag(current, "over_current: 过流");
                    flag(temperature, "over_temperature: 过温");
                    flag(load, "load_overload: 负载过载");
                    flag(encoder, "magnetic_encoder_abnormal: 磁编码器异常");
                    flag(voltage, "voltage_abnormal: 电压异常（协议可能不区分过压与欠压）");
                };
                if (model == hand::Model::kO6) {
                    using Code = hand::o6::FaultCode;
                    common(Code::kVoltage, Code::kEncoder, Code::kOvertemp, Code::kOvercurrent, Code::kOverload);
                } else if (model == hand::Model::kL20Lite) {
                    using Code = hand::l20lite::FaultCode;
                    common(Code::kVoltage, Code::kEncoder, Code::kOvertemp, Code::kOvercurrent, Code::kOverload);
                } else {
                    common(1u << hand::l30::kFaultVoltageBit, 1u << hand::l30::kFaultMagneticEncoderBit,
                           1u << hand::l30::kFaultTemperatureBit, 1u << hand::l30::kFaultCurrentBit,
                           1u << hand::l30::kFaultLoadBit);
                }
            }
            if (hand::decode_fault_status(raw, known).reserved_bits != 0) {
                append("unknown_fault: 设备报告了协议未定义的故障位");
            }
            return result;
        }
    } // namespace

    diagnostic_msgs::msg::DiagnosticStatus fault_diagnostics(const std::string &node_name,
                                                             const hand::HandSnapshot &snapshot,
                                                             const hand::DeviceCapabilities &caps,
                                                             const std::optional<hand::DeviceIdentity> &identity,
                                                             const rclcpp::Time &now) {
        using Status = diagnostic_msgs::msg::DiagnosticStatus;
        Status result;
        result.name = node_name + ": faults";
        result.hardware_id = model_name(caps.model);
        result.level = Status::STALE;
        result.message = "故障样本未获取或已过期";
        const auto *channel = caps.telemetry_channel(hand::TelemetrySemantic::kFaults);
        if (channel == nullptr || !snapshot.faults) {
            return result;
        }
        const auto &sample = *snapshot.faults;
        if (sample.raw.size() != channel->channels.size() ||
            sample.meta.connection_generation != snapshot.connection_generation) {
            return result;
        }
        auto append = [&](std::string_view key, std::string value) {
            auto &item = result.values.emplace_back();
            item.key = key;
            item.value = std::move(value);
        };
        const bool supported = fault_state_supported(caps, identity);
        for (size_t i = 0; i < sample.raw.size(); ++i) {
            if (!supported) {
                append(channel->channels[i], "unknown_status: 该型号的故障状态尚无可靠协议解释");
            } else if (sample.raw[i] != 0) {
                append(channel->channels[i], decode_joint_fault(sample.raw[i], caps.model));
            }
        }
        const bool has_faults = !result.values.empty();
        append("sequence", std::to_string(sample.meta.sequence));
        if (sample.meta.collected_at) {
            const auto stamp = project_time(*sample.meta.collected_at, now);
            append("collected_at.sec", std::to_string(stamp.sec));
            append("collected_at.nanosec", std::to_string(stamp.nanosec));
        }
        if (!supported) {
            result.message = "故障协议未确认";
        } else if (sample.meta.valid && !sample.meta.stale) {
            result.level = has_faults ? Status::ERROR : Status::OK;
            result.message = has_faults ? "设备报告故障" : "无设备故障";
        }
        return result;
    }
} // namespace linkerbot_hand_ros_cpp
