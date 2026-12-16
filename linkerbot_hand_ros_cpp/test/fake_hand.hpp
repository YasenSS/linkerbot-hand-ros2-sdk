#pragma once

#include <cstddef>
#include <cstdint>
#include <linkerbot/can/message.hpp>
#include <string>
#include <vector>

// Exercise the actual SDK codec/runtime through an in-memory CAN endpoint.
// No fake runtime mode is exposed in the installed driver.
namespace linkerbot_hand_ros_cpp::test {
    inline std::vector<linkerbot::can::Message> reply(const linkerbot::can::Message &request) {
        if (request.data[0] == 0xC0) {
            const std::string identity = "LHL6-1-123-L";
            std::vector<linkerbot::can::Message> result;
            for (size_t part = 0; part < 4; ++part) {
                linkerbot::can::Message response{};
                response.id = request.id;
                response.dlc = 8;
                response.data[0] = 0xC0;
                response.data[1] = part;
                for (size_t i = 0; i < 6 && part * 6 + i < identity.size(); ++i) {
                    response.data[i + 2] = identity[part * 6 + i];
                }
                result.push_back(response);
            }
            return result;
        }
        auto response = request;
        response.dlc = 7;
        if (request.data[0] == 0xC1) {
            response.dlc = 5;
        } else if (request.data[0] == 0xC2 || request.data[0] == 0xC4) {
            response.dlc = 4;
        }
        for (size_t i = 1; i < response.dlc; ++i) {
            response.data[i] = request.dlc > 1 ? request.data[i] : uint8_t(64);
        }
        return {response};
    }

} // namespace linkerbot_hand_ros_cpp::test
