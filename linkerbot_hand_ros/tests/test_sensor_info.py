"""Static tactile metadata is separate from acquisition and dynamic publication."""

from dataclasses import replace

from linkerbot_hand import SensorInfo
from linkerbot_hand.api.sensor_info import sensor_info_from_profile
from linkerbot_hand.capabilities.registry import get_declared_capabilities
from linkerbot_hand_ros.conversion import device_description_to_message
from linkerbot_hand_ros.conversion.sensor_info import sensor_info_to_messages
from linkerbot_hand_ros.state_publisher import SnapshotPublisher
from rclpy.serialization import deserialize_message, serialize_message
from sample_data import Node, o30_force


def test_unknown_and_irregular_layouts_roundtrip_without_forcing_a_rectangle():
    values = {
        "thumb": SensorInfo(
            "TSSP_YC", ((0, 1, 0), (1, 0, 1)), ("xyz", "xs"), units=("0.01N", None)
        ),
        "index": SensorInfo(None, None, ("fn",)),
    }
    messages = sensor_info_to_messages(values)
    assert list(messages[0].layout) == [0, 1, 0, 1, 0, 1]
    assert (messages[0].rows, messages[0].columns) == (2, 3)
    assert list(messages[0].fields) == ["xyz", "xs"]
    assert list(messages[0].units) == ["0.01N", ""]
    assert list(messages[1].units) == [""]
    assert messages[1].sensor_type == ""
    assert messages[1].rows == messages[1].columns == 0
    assert not messages[1].layout
    assert all(
        deserialize_message(serialize_message(m), type(m)) == m for m in messages
    )


def test_late_discovery_creates_only_actual_publishers_and_reconnect_removes_old_fields():
    declared = get_declared_capabilities("O30", side="right")
    node = Node()
    publisher = SnapshotPublisher(node, declared).create()
    assert not publisher._force_field_publishers
    assert device_description_to_message(declared).tactile_state == "undiscovered"
    known, _ = o30_force()
    publisher.publish_description(known)
    assert set(publisher._force_field_publishers) == {"fn", "fns"}
    assert all(p.is_activated for p in publisher._force_field_publishers.values())
    old = list(publisher._force_field_publishers.values())
    publisher.publish_description(declared, connection_generation=2)
    assert not publisher._force_field_publishers
    assert all(p in node.destroyed for p in old)
    publisher.destroy()
    assert len(node.destroyed) == len(set(node.destroyed))


def test_info_and_private_description_use_the_same_occupancy_source():
    profile, _ = o30_force()
    info = sensor_info_from_profile(profile)
    description = device_description_to_message(profile)
    for sensor in description.sensors:
        expected = info[sensor.sensor_name]
        assert list(sensor.layout) == (
            [value for row in expected.layout for value in row]
            if expected.layout
            else []
        )
        assert sensor.sensor_type == (expected.sensor_type or "")
        expected_units = dict(zip(expected.fields, expected.units))
        for field in sensor.fields:
            assert field.unit == (expected_units[field.semantic] or "")
    disabled = replace(
        profile,
        firmware_unsupported_telemetry=tuple(t.semantic for t in profile.telemetry),
    )
    assert not device_description_to_message(disabled).streams
