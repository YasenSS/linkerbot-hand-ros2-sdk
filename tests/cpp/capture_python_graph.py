"""Capture the configured Python ROS graph without activating or opening a device."""

import json

import rclpy
from linkerbot_hand_ros.node import LinkerbotHandNode
from rclpy.lifecycle import TransitionCallbackReturn
from rclpy.parameter import Parameter


def capture(parameters):
    node = LinkerbotHandNode(
        parameter_overrides=[Parameter(k, value=v) for k, v in parameters.items()]
    )
    try:
        if node.trigger_configure() != TransitionCallbackReturn.SUCCESS:
            raise ValueError(f"Python driver rejected {parameters}")
        prefix = node.get_fully_qualified_name() + "/"
        return {
            "parameters": parameters,
            "publishers": sorted(
                pub.topic_name.replace(prefix, "/")
                for pub in node.publishers
                if pub.topic_name.startswith(prefix) or pub.topic_name == "/diagnostics"
            ),
            "services": sorted(
                srv.srv_name.removeprefix("~").replace(prefix, "/")
                for srv in node.services
                if srv.srv_type.__module__.startswith("linkerbot_hand_msgs")
            ),
        }
    finally:
        node.trigger_cleanup()
        node.destroy_node()


def main():
    rclpy.init()
    try:
        profiles = {
            model: capture({"model": model, "side": "" if model == "l30" else "left"})
            for model in ("l6", "o6", "l20lite", "l20", "l30", "o30")
        }
        for model, wire in [("l6", "can_fd"), ("o6", "can_fd"), ("o6", "can")]:
            profiles[f"{model}_hop_{wire}"] = capture(
                {
                    "model": model,
                    "side": "left",
                    "protocol": "hop",
                    "hop_transport": wire,
                }
            )
        print(json.dumps(profiles, indent=2))
    finally:
        rclpy.shutdown()


if __name__ == "__main__":
    main()
