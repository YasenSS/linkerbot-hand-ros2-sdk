"""Detect client drift without importing rclpy, either driver or the hand SDK."""

import ast
import os
from pathlib import Path

import pytest

CPP = Path(__file__).resolve().parents[1]
PYTHON = Path(
    os.environ.get("LINKERBOT_PYTHON_ROS_BASELINE", CPP.parent / "linkerbot_hand_ros")
)
SOURCE = PYTHON / "linkerbot_hand_ros"
CLIENTS = ["client.py", "driver_readiness.py", "qos.py", "benchmark.py"]
CLIENTS += sorted(
    str(path.relative_to(SOURCE)) for path in SOURCE.glob("examples/*.py")
)


@pytest.mark.parametrize("module", CLIENTS)
def test_ros_only_clients_follow_python_driver(module):
    # Check command encoding, readiness, QoS, counters and CLI behavior as
    # well as signatures. Ignore formatting and rewrite only the namespace.
    expected = (
        (SOURCE / module)
        .read_text()
        .replace("linkerbot_hand_ros.", "linkerbot_hand_ros_cpp.")
    )
    actual = (CPP / "linkerbot_hand_ros_cpp" / module).read_text()
    assert ast.dump(ast.parse(actual)) == ast.dump(ast.parse(expected))


def test_client_version_and_entry_points():
    setup = ast.parse((PYTHON / "setup.py").read_text())
    metadata = {
        item.arg: ast.literal_eval(item.value)
        for item in ast.walk(setup)
        if isinstance(item, ast.keyword) and item.arg in {"version", "entry_points"}
    }
    package = ast.parse((CPP / "linkerbot_hand_ros_cpp/__init__.py").read_text())
    version = next(
        node.value
        for node in package.body
        if isinstance(node, ast.Assign)
        and any(isinstance(t, ast.Name) and t.id == "__version__" for t in node.targets)
    )
    assert ast.literal_eval(version) == metadata["version"]

    for entry in metadata["entry_points"]["console_scripts"]:
        name, target = map(str.strip, entry.split("="))
        if name in {"hand_node", "hand_container"}:
            continue  # Native executables in the C++ package.
        module, function = target.replace(
            "linkerbot_hand_ros.", "linkerbot_hand_ros_cpp."
        ).split(":")
        script = CPP / "scripts" / name
        assert os.access(script, os.X_OK)
        wrapper = ast.parse(script.read_text())
        assert any(
            isinstance(node, ast.ImportFrom)
            and node.module == module
            and any(item.name == function for item in node.names)
            for node in wrapper.body
        ), entry
