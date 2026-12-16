"""Exercise configuration entry points without importing either Python SDK."""

import ast
import json
import os
import runpy
from importlib.resources import files
from pathlib import Path
from unittest.mock import patch

import pytest
import yaml
from launch import LaunchContext
from launch.substitutions import TextSubstitution

from linkerbot_hand_ros_cpp import launch_support as support

PACKAGE = Path(__file__).resolve().parents[1]


def test_launch_catalog_and_packaged_defaults_track_python():
    # Compare the public contract directly without importing the Python SDK.
    baseline = Path(
        os.environ.get(
            "LINKERBOT_PYTHON_ROS_BASELINE", str(PACKAGE.parent / "linkerbot_hand_ros")
        )
    )
    tree = ast.parse((baseline / "linkerbot_hand_ros/parameter_updates.py").read_text())
    defaults = next(
        ast.literal_eval(entry.value)
        for entry in tree.body
        if isinstance(entry, ast.Assign)
        and isinstance(entry.targets[0], ast.Name)
        and entry.targets[0].id == "PARAMETER_DEFAULTS"
    )
    parameters = json.loads(
        files("linkerbot_hand_ros_cpp").joinpath("public_parameters.json").read_text()
    )
    yaml_values = yaml.safe_load((PACKAGE / "config/hand.yaml").read_text())["/**"][
        "ros__parameters"
    ]
    for name, value in defaults.items():
        assert yaml_values[name] == value
        assert type(yaml_values[name]) is type(value)
        assert parameters[name] == {
            "type": type(value).__name__,
            "default": str(value).lower() if isinstance(value, bool) else str(value),
        }
    assert "angle_echo_test" not in parameters
    assert "angle_echo_test" not in yaml_values


def test_single_discovery_passes_runtime_overrides_and_autostart():
    launch = runpy.run_path(str(PACKAGE / "launch/hand.launch.py"))
    context = LaunchContext()
    context.launch_configurations.update(dict.fromkeys(launch["PARAMETERS"], ""))
    context.launch_configurations.update(
        {
            "discover": "true",
            "namespace": "left",
            "autostart": "false",
            "angle_feedback": "adaptive",
            "route_queue_capacity": "32",
            "transaction_timeout_s": "0.0",
            "channels": "can2,can3",
            "discovery_config": "",
        }
    )
    build = launch["_build"]
    with patch.dict(build.__globals__, Node=lambda **kwargs: kwargs):
        action = build(context)[0]
    assert action["executable"] == "hand_container"
    parameters = action["parameters"][0]
    assert parameters["discovery_mode"] == "single"
    assert parameters["discovery_namespace"] == "/left"
    assert parameters["autostart"] is False
    assert parameters["channels"] == ["can2", "can3"]
    assert json.loads(parameters["driver_parameters_json"].evaluate(context)) == {
        "angle_feedback": "adaptive",
        "route_queue_capacity": 32,
        "transaction_timeout_s": 0.0,
    }
    context.launch_configurations["_cpp_explicit_arguments"] = json.dumps(["protocol"])
    with pytest.raises(ValueError, match="protocol"):
        build(context)


def manual():
    return {
        "/linkerbot_hand_container": {
            "ros__parameters": {
                "device_namespaces": ["left", "right"],
                "autostart": False,
            }
        },
        "/**": {"ros__parameters": {"angles_hz": 25.0}},
        "/left/linkerbot_hand": {
            "ros__parameters": {
                "model": "l6",
                "transport_json": '{"backend":"socketcan","channel":"can4"}',
            }
        },
        "/right/linkerbot_hand": {
            "ros__parameters": {"model": "o6", "side": "right", "channel": "can5"}
        },
    }


def deployment():
    return {
        "schema": "linkerbot_hand_ros.discovery",
        "version": 1,
        "autostart": False,
        "discovery": {"backends": ["pcan"], "channels": ["pcan:PCAN_USBBUS1"]},
        "hands": [
            {
                "namespace": "//left/",
                "match": {
                    "backend": "pcan",
                    "channel": "pcan:PCAN_USBBUS1",
                    "model": "L6",
                    "side": "left",
                    "wire_protocol": "can",
                    "address": {
                        "scheme": "classic_can_id",
                        "request_id": 40,
                        "response_id": 40,
                        "is_extended_id": False,
                    },
                },
                "parameters": {"angles_hz": 25.0},
            }
        ],
    }


def test_packaged_and_explicit_multi_configs_have_identical_child_overrides(
    tmp_path, monkeypatch
):
    monkeypatch.setenv("ROS_LOG_DIR", str(tmp_path / "logs"))
    path = tmp_path / "hands.yaml"
    path.write_text(yaml.safe_dump(manual()))
    context = LaunchContext()
    context.launch_configurations.update(
        {
            name: ""
            for name in (
                "config",
                "channels",
                "discovery_config",
                "output",
                "autostart",
            )
        }
    )
    context.launch_configurations["discover"] = "false"
    with patch.object(support, "Node", side_effect=lambda **kwargs: kwargs):
        default = support.build_multi(context, TextSubstitution(text=str(path)))[0]
        context.launch_configurations["config"] = str(path)
        explicit = support.build_multi(context, TextSubstitution(text="unused"))[0]
        context.launch_configurations["log_level"] = "warn"
        custom = support.build_multi(context, TextSubstitution(text="unused"))[0]
    assert default == explicit
    assert default["ros_arguments"] == ["--log-level", "info"]
    assert custom["ros_arguments"] == ["--log-level", "warn"]
    values = {key: value for row in default["parameters"] for key, value in row.items()}
    devices = json.loads(values["device_parameters_json"])
    assert devices["/left"]["angles_hz"] == 25.0
    assert devices["/left"]["transport_json"].endswith('"can4"}')
    assert devices["/right"]["side"] == "right"
    assert values["autostart"] is False
    assert values["device_namespaces"] == ["/left", "/right"]


def test_manual_config_rejects_normalized_namespace_and_transport_alias_duplicates():
    value = manual()
    value["/linkerbot_hand_container"]["ros__parameters"]["device_namespaces"] = [
        "left",
        "//left/",
    ]
    with pytest.raises(ValueError, match="duplicate namespace"):
        support.manual_configuration(value)
    value = manual()
    value["/right/linkerbot_hand"]["ros__parameters"]["transport_json"] = (
        '{"backend":"python_can","interface_type":"socketcan","interface_name":"can4"}'
    )
    with pytest.raises(ValueError, match="duplicate physical channel"):
        support.manual_configuration(value)


@pytest.mark.parametrize(
    "parameters",
    [
        {"angle_feedback": "unknown"},
        {"mailbox_capacity": 0},
        {"route_queue_capacity": -1},
        {"recovery_timeout_s": 0.0},
        {"transaction_timeout_s": -1.0},
        {"recovery_max_attempts": 0},
        {"recovery_max_attempts": True},
        {"transaction_timeout_s": True},
        {"protocol": "hop"},
        {"hop_transport": "can_fd"},
        {"hop_request_id": 1},
        {"hop_brs": True},
        {"force_xyz_hz": 5.0},
        {"not_a_parameter": 1},
        {"channel": "can9"},
    ],
)
def test_deployment_rejects_unsupported_runtime_settings_before_scan(
    tmp_path, parameters
):
    value = deployment()
    value["hands"][0]["parameters"] = parameters
    path = tmp_path / "hands.yaml"
    path.write_text(yaml.safe_dump(value))
    with pytest.raises(ValueError):
        support.load_configuration(path)


def test_deployment_preserves_runtime_settings_and_normalizes_namespaces(tmp_path):
    value = deployment()
    value["hands"][0]["parameters"].update(
        angle_feedback="adaptive",
        mailbox_capacity=10,
        route_queue_capacity=20,
        recovery_timeout_s=3.0,
        transaction_timeout_s=0.0,
        recovery_retry_delay_s=0.1,
        recovery_max_attempts=4,
    )
    path = tmp_path / "hands.yaml"
    path.write_text(yaml.safe_dump(value))
    actual = support.load_configuration(path)
    assert actual["discovery"] == value["discovery"]
    assert actual["hands"][0]["namespace"] == "/left"
    assert actual["hands"][0]["parameters"] == value["hands"][0]["parameters"]


def test_deployment_accepts_omitted_parameters_and_normalizes_numeric_rates(tmp_path):
    value = deployment()
    path = tmp_path / "hands.yaml"
    hand = value["hands"][0]
    hand["namespace"] = "/"
    del hand["parameters"]
    path.write_text(yaml.safe_dump(value))
    assert support.load_configuration(path)["hands"][0]["parameters"] == {}
    hand["parameters"] = {"angles_hz": 125, "transaction_timeout_s": 0}
    path.write_text(yaml.safe_dump(value))
    rates = support.load_configuration(path)["hands"][0]["parameters"]
    assert isinstance(rates["angles_hz"], float)
    assert isinstance(rates["transaction_timeout_s"], float)
    value["hands"].append(hand.copy())
    path.write_text(yaml.safe_dump(value))
    with pytest.raises(ValueError, match="namespace"):
        support.load_configuration(path)


def test_deployment_duplicate_namespaces_and_unknown_identity_fields_reject(tmp_path):
    value = deployment()
    other = json.loads(json.dumps(value["hands"][0]))
    other["namespace"] = "/left"
    other["match"]["channel"] = "pcan:PCAN_USBBUS2"
    value["hands"].append(other)
    path = tmp_path / "hands.yaml"
    path.write_text(yaml.safe_dump(value))
    with pytest.raises(ValueError, match="duplicate namespace"):
        support.load_configuration(path)
    value = deployment()
    value["hands"][0]["match"]["build_time"] = "unavailable"
    path.write_text(yaml.safe_dump(value))
    with pytest.raises(ValueError, match="unsupported_operation"):
        support.load_configuration(path)


def _container(arguments):
    import subprocess

    from ament_index_python.packages import get_package_prefix

    executable = (
        Path(get_package_prefix("linkerbot_hand_ros_cpp"))
        / "lib/linkerbot_hand_ros_cpp/hand_container"
    )
    env = dict(
        os.environ, ROS_LOG_DIR="/tmp/linkerbot-cpp-preflight-logs", ROS_DOMAIN_ID="89"
    )
    result = subprocess.run(
        check=False,
        args=[str(executable), "--ros-args", *arguments],
        text=True,
        capture_output=True,
        timeout=8,
        env=env,
    )
    assert result.returncode != 0
    return result.stdout + result.stderr


def test_installed_container_rejects_feedback_policy_without_scanning_any_device():
    # Even a regressed preflight can only attempt a nonexistent channel.
    scan = json.dumps(
        {"backends": ["socketcan"], "channels": ["cpp_test_no_such_interface"]}
    )
    output = _container(
        [
            "-p",
            "discovery_mode:=multi",
            "-p",
            "discovery_config_json:='" + scan + "'",
            "-p",
            'driver_parameters_json:=\'{"angle_feedback":"unknown"}\'',
            "-p",
            "discovery_output:=/tmp/linkerbot-cpp-unused-preflight-output.yaml",
        ]
    )
    assert "unknown angle_feedback policy" in output


@pytest.mark.parametrize("single", [True, False])
def test_installed_container_normalizes_deployment_before_preflight(tmp_path, single):
    value = deployment()
    value["discovery"] = {
        "backends": ["socketcan"],
        "channels": ["cpp_test_no_such_interface"],
    }
    first = value["hands"][0]
    if single:
        first["namespace"] = "/"
    else:
        second = json.loads(json.dumps(first))
        second["namespace"] = "/right"
        second["match"]["channel"] = "pcan:PCAN_USBBUS2"
        del first["parameters"]
        value["hands"].append(second)
    # This final invalid policy must be reached before any discovery I/O.
    value["hands"][-1]["parameters"] = {
        "angles_hz": 50,
        "transaction_timeout_s": 0,
        "angle_feedback": "unknown",
    }
    path = tmp_path / "deployment.yaml"
    path.write_text(yaml.safe_dump(value))
    result = _container(
        ["-p", "discovery_mode:=file", "-p", f"deployment_config:={path}"]
    )
    assert "unknown angle_feedback policy" in result


def test_installed_container_refuses_existing_output_before_discovery(tmp_path):
    path = tmp_path / "hands.yaml"
    path.write_text("keep existing deployment")
    output = _container(
        ["-p", "discovery_mode:=multi", "-p", f"discovery_output:={path}"]
    )
    assert "refusing overwrite" in output
    assert path.read_text() == "keep existing deployment"


def test_installed_container_file_alias_rejects_duplicate_yaml_before_discovery(
    tmp_path,
):
    path = tmp_path / "hands.yaml"
    path.write_text("schema: first\nschema: second\n")
    output = _container(
        ["-p", "discovery_mode:=file", "-p", f"deployment_config:={path}"]
    )
    assert "duplicate YAML key" in output


@pytest.mark.parametrize(
    "content", ["&root {child: *root}", "root: " + "[" * 66 + "0" + "]" * 66]
)
def test_installed_container_rejects_cyclic_or_deep_yaml_before_discovery(
    tmp_path, content
):
    path = tmp_path / "hands.yaml"
    path.write_text(content)
    output = _container(
        ["-p", "discovery_mode:=file", "-p", f"deployment_config:={path}"]
    )
    assert "YAML nesting exceeds 64 levels" in output
