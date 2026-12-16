"""Start the C++ driver and optionally configure/activate its lifecycle."""

import json
from importlib.resources import files

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    OpaqueFunction,
    RegisterEventHandler,
)
from launch.events import Shutdown, matches_action
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import LifecycleNode, Node
from launch_ros.event_handlers import OnStateTransition
from launch_ros.events.lifecycle import ChangeState
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare
from launch_ros.utilities import make_namespace_absolute, prefix_namespace
from lifecycle_msgs.msg import Transition
from linkerbot_hand_ros_cpp.launch_support import IDENTITY_PARAMETERS


def _boolean(value, name):
    if value not in ("true", "false"):
        raise ValueError(f"{name} must be true or false")
    return value == "true"


PARAMETERS = json.loads(
    files("linkerbot_hand_ros_cpp").joinpath("public_parameters.json").read_text()
)


def _capture(context):
    context.launch_configurations["_cpp_explicit_arguments"] = json.dumps(
        list(context.launch_configurations)
    )
    return []


def _discover(context, runtime, autostart):
    namespace = make_namespace_absolute(
        prefix_namespace(
            context.launch_configurations.get("ros_namespace"),
            LaunchConfiguration("namespace").perform(context),
        )
    )
    startup = {
        "discovery_mode": "single",
        "discovery_namespace": namespace,
        "autostart": autostart,
    }
    for key in ("channels", "discovery_config"):
        if key in runtime:
            startup[key] = runtime.pop(key)
    startup["driver_parameters_json"] = ParameterValue(
        json.dumps(runtime), value_type=str
    )
    return [
        Node(
            package="linkerbot_hand_ros_cpp",
            executable="hand_container",
            name="linkerbot_hand_container",
            ros_arguments=[
                "--log-level",
                LaunchConfiguration("log_level", default="info"),
            ],
            parameters=[startup],
            output="screen",
        )
    ]


def _build(context):
    overrides = {}
    explicit = json.loads(
        context.launch_configurations.get("_cpp_explicit_arguments", "[]")
    )
    for name, spec in PARAMETERS.items():
        value = LaunchConfiguration(name).perform(context)
        if value or name in explicit:
            converters = {
                "str": str,
                "int": int,
                "float": float,
                "bool": lambda v, name=name: _boolean(v, name),
            }
            overrides[name] = converters[spec["type"]](value)
    channels = LaunchConfiguration("channels").perform(context)
    if channels:
        overrides["channels"] = [v.strip() for v in channels.split(",") if v.strip()]
    discovery_config = LaunchConfiguration("discovery_config").perform(context)
    if discovery_config:
        overrides["discovery_config"] = discovery_config
    discover = LaunchConfiguration("discover").perform(context)
    autostart = _boolean(LaunchConfiguration("autostart").perform(context), "autostart")
    if discover == "true":
        conflicts = set(explicit) & IDENTITY_PARAMETERS
        if conflicts:
            raise ValueError(f"discovery conflicts with explicit {sorted(conflicts)}")
        # A custom ROS parameters file requires LifecycleNode's native file
        # resolution. Otherwise discover the endpoint before creating the child.
        if "params_file" not in explicit:
            return _discover(context, overrides, autostart)
    elif channels or discovery_config:
        raise ValueError("channels/discovery_config require discover:=true")
    if discover:
        overrides["discover"] = _boolean(discover, "discover")
    overrides = {
        name: ParameterValue(value, value_type=str) if isinstance(value, str) else value
        for name, value in overrides.items()
    }
    node = LifecycleNode(
        package="linkerbot_hand_ros_cpp",
        executable="hand_node",
        name="linkerbot_hand",
        namespace=LaunchConfiguration("namespace"),
        ros_arguments=["--log-level", LaunchConfiguration("log_level", default="info")],
        parameters=[LaunchConfiguration("params_file"), overrides],
        output="screen",
    )
    if not autostart:
        return [node]

    def change(transition):
        return EmitEvent(
            event=ChangeState(
                lifecycle_node_matcher=matches_action(node),
                transition_id=transition,
            )
        )

    # Only configure->inactive autostarts. A later manual deactivate stays
    # inactive and does not accidentally re-open the device.
    handlers = [
        RegisterEventHandler(
            OnStateTransition(
                target_lifecycle_node=node,
                start_state="configuring",
                goal_state="inactive",
                handle_once=True,
                entities=[change(Transition.TRANSITION_ACTIVATE)],
            )
        )
    ]
    for start, goal in (("configuring", "unconfigured"), ("activating", "inactive")):
        handlers.append(
            RegisterEventHandler(
                OnStateTransition(
                    target_lifecycle_node=node,
                    start_state=start,
                    goal_state=goal,
                    entities=[
                        EmitEvent(event=Shutdown(reason="C++ driver startup failed"))
                    ],
                )
            )
        )
    return [*handlers, node, change(Transition.TRANSITION_CONFIGURE)]


def generate_launch_description():
    default_config = PathJoinSubstitution(
        [FindPackageShare("linkerbot_hand_ros_cpp"), "config", "hand.yaml"]
    )
    return LaunchDescription(
        [
            OpaqueFunction(function=_capture),
            DeclareLaunchArgument("params_file", default_value=default_config),
            DeclareLaunchArgument("namespace", default_value=""),
            DeclareLaunchArgument("log_level", default_value="info"),
            DeclareLaunchArgument("autostart", default_value="true"),
            *[
                DeclareLaunchArgument(name, default_value="")
                for name in (*PARAMETERS, "discover", "channels", "discovery_config")
            ],
            OpaqueFunction(function=_build),
        ]
    )
