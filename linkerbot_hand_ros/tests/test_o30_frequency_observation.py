"""Descriptor tactile frequency counts full messages, separately from FnS."""

import time
from copy import deepcopy
from dataclasses import replace

import pytest
import rclpy
from linkerbot_hand import SUPPORTED_MODELS
from linkerbot_hand_ros.benchmark import evaluate_measurements
from linkerbot_hand_ros.conversion import (
    device_description_to_message,
    force_field_to_message,
)
from linkerbot_hand_ros.examples.frequency_benchmark import FrequencyBenchmarkNode
from linkerbot_hand_ros.qos import STATE_QOS
from rclpy.node import Node
from test_frequency_benchmark import _measurements, _state_events
from test_message_conversion import _capabilities

from linkerbot_hand_msgs.msg import HandForceField


@pytest.mark.parametrize("model", SUPPORTED_MODELS)
def test_each_model_observes_its_declared_projection(model):
    rclpy.init()
    node = FrequencyBenchmarkNode("/driver")
    try:
        caps = device_description_to_message(_capabilities(model))
        node.command_client._update_description(caps)
        # A caller must not be able to mutate the client's capability cache.
        copied = node.command_client._telemetry("force")
        copied.stale_after_s = -1.0
        assert node.command_client._telemetry("force").stale_after_s >= 0
        node.start_observing()
        topics = {
            subscription.topic_name
            for subscription in node._field_subscriptions.values()
        }
        expected = {
            f"/driver/state/force_{field.semantic}"
            for sensor in caps.sensors
            for field in sensor.fields
        }
        assert topics == expected
        assert not any(
            topic.endswith(("/tactile", "/tactile_sensors", "/normal_force_resultant"))
            for topic in topics
        )
    finally:
        node.destroy_benchmark()
        node.destroy_node()
        rclpy.try_shutdown()


def test_descriptor_and_resultant_arrive_over_dds_as_separate_complete_events():
    rclpy.init()
    node = FrequencyBenchmarkNode("/driver")
    source = Node("force_source")
    try:
        from sample_data import o30_force

        caps, force = o30_force()
        node.command_client._update_description(device_description_to_message(caps))
        node.start_observing()
        caps_msg = device_description_to_message(caps)
        node.command_client._update_description(caps_msg)
        messages = {
            name: force_field_to_message(force.field(name)) for name in ("fn", "fns")
        }
        descriptor_pub = source.create_publisher(
            HandForceField, "/driver/state/force_fn", STATE_QOS
        )
        resultant_pub = source.create_publisher(
            HandForceField, "/driver/state/force_fns", STATE_QOS
        )
        deadline = time.monotonic() + 3
        while time.monotonic() < deadline:
            descriptor_pub.publish(messages["fn"])
            resultant_pub.publish(messages["fns"])
            rclpy.spin_once(node, timeout_sec=0.01)
            channels = {event.channel for event in node.state_events}
            if {"tactile", "normal_force_resultant"} <= channels:
                break
        assert {event.channel for event in node.state_events} == {
            "tactile",
            "normal_force_resultant",
        }
        assert all(event.valid for event in node.state_events)
        assert all(
            event.stale for event in node.state_events
        )  # deliberately historical timestamp
        damaged = deepcopy(messages["fn"])
        damaged.sensors[0].raw = []
        node._on_force_field("fn", damaged)
        assert not node.state_events[-1].valid
        partial = deepcopy(messages["fn"])
        partial.sensors.pop()
        node._on_force_field("fn", partial)
        assert not node.state_events[-1].valid
    finally:
        source.destroy_node()
        node.destroy_benchmark()
        node.destroy_node()
        rclpy.try_shutdown()


def test_resultant_publications_do_not_double_tactile_frequency():
    measurements = _measurements(tactile=True)
    measurements.start_diagnostic.values.update(
        {"force_fns_query_channel": "force_fns", "channel_force_fns_sequence": "0"}
    )
    measurements.measurement_end_diagnostic.values.update(
        {"force_fns_query_channel": "force_fns", "channel_force_fns_sequence": "100"}
    )
    extra = _state_events("normal_force_resultant", publications=200)
    result = evaluate_measurements(
        replace(measurements, state_events=(*measurements.state_events, *extra))
    )
    assert result.passed
    assert result.tactile_cache_update_hz == 30
    assert result.tactile_ros_publish_hz == 30
    assert result.normal_force_resultant_cache_update_hz == 10
    assert result.normal_force_resultant_ros_publish_hz == 20


def test_resultant_cache_rate_is_unknown_without_its_real_query_channel():
    result = evaluate_measurements(_measurements(tactile=True))
    assert result.normal_force_resultant_cache_update_hz is None


def test_shared_resultant_uses_force_counter_without_adding_other_fields():
    measurements = _measurements(tactile=True)
    for observation in (
        measurements.start_diagnostic,
        measurements.measurement_end_diagnostic,
    ):
        observation.values["force_fns_query_channel"] = "force"
    result = evaluate_measurements(measurements)
    assert result.passed
    assert result.normal_force_resultant_cache_update_hz == 30
    assert result.tactile_cache_update_hz == 30


def test_independent_resultant_is_fresh_without_a_matrix_stream():
    from linkerbot_hand import TelemetrySemantic
    from linkerbot_hand.capabilities.registry import get_declared_capabilities
    from sample_data import build_force

    rclpy.init()
    node = FrequencyBenchmarkNode("/independent_fns")
    try:
        caps = replace(
            get_declared_capabilities("L20Lite", side="right"),
            firmware_unsupported_telemetry=(TelemetrySemantic.FORCE,),
        )
        node.command_client._update_description(device_description_to_message(caps))
        _, force = build_force(
            caps, raw=(1, 2, 3, 4, 5), semantic=TelemetrySemantic.FORCE_FNS
        )
        message = force_field_to_message(force.fns)
        message.header.stamp = node.get_clock().now().to_msg()
        node._on_force_field("fns", message)
        assert len(node.state_events) == 1
        event = node.state_events[0]
        assert event.channel == "normal_force_resultant"
        assert event.valid and not event.stale
    finally:
        node.destroy_benchmark()
        node.destroy_node()
        rclpy.try_shutdown()


@pytest.mark.parametrize("matrix", ["fn", "xyz", None])
def test_scalar_first_sensor_does_not_represent_an_available_matrix(matrix):
    from linkerbot_hand.capabilities.registry import get_declared_capabilities
    from sample_data import build_force, sensor_sample

    rclpy.init()
    node = FrequencyBenchmarkNode("/mixed_tactile")
    try:
        sensors = [
            sensor_sample("thumb", 1, "FnS_U16_1", b"\x05\x00", rows=0, columns=0)
        ]
        if matrix is not None:
            descriptor, raw = (
                ("Fn_U8_4;FnS_U16_1", bytes([1, 2, 3, 4, 5, 0]))
                if matrix == "fn"
                else ("xyz_I16_3;FnS_U16_1", bytes(20))
            )
            sensors.append(
                sensor_sample("index", 2, descriptor, raw, rows=2, columns=2)
            )
        caps, force = build_force(
            get_declared_capabilities("O30", side="right"), sensors=tuple(sensors)
        )
        node.command_client._update_description(device_description_to_message(caps))
        scalar = force_field_to_message(force.fns)
        scalar.header.stamp = node.get_clock().now().to_msg()
        node._on_force_field("fns", scalar)
        tactile = [event for event in node.state_events if event.channel == "tactile"]
        assert len(tactile) == (1 if matrix is None else 0)
        if matrix is not None:
            message = force_field_to_message(force.field(matrix))
            message.header.stamp = node.get_clock().now().to_msg()
            node._on_force_field(matrix, message)
            assert node.state_events[-1].channel == "tactile"
            assert node.state_events[-1].valid and not node.state_events[-1].stale
    finally:
        node.destroy_benchmark()
        node.destroy_node()
        rclpy.try_shutdown()


@pytest.mark.parametrize(
    "query_channel,same_connection,stale",
    [
        ("force", True, True),
        ("force_fns", True, False),
        ("none", True, True),
        ("force", False, False),
    ],
)
def test_resultant_freshness_uses_current_session_diagnostic_mapping(
    query_channel, same_connection, stale
):
    from linkerbot_hand.capabilities.registry import get_declared_capabilities
    from linkerbot_hand_ros.benchmark import DiagnosticObservation
    from sample_data import build_force

    rclpy.init()
    node = FrequencyBenchmarkNode("/fns_policy")
    try:
        caps = get_declared_capabilities("L20Lite", side="right")
        description = device_description_to_message(caps, connection_generation=2)
        for stream in description.streams:
            if stream.semantic == "force":
                stream.stale_after_s = 0.0
            elif stream.semantic == "force_fns":
                stream.stale_after_s = 10.0
        node.command_client._update_description(description)
        node.diagnostic_observations.append(
            DiagnosticObservation(
                time.monotonic(),
                {
                    "connection_generation": "2" if same_connection else "1",
                    "force_fns_query_channel": query_channel,
                },
            )
        )
        from linkerbot_hand import TelemetrySemantic

        _, force = build_force(
            caps, raw=(1, 2, 3, 4, 5), semantic=TelemetrySemantic.FORCE_FNS
        )
        message = force_field_to_message(force.fns)
        message.header.stamp = node.get_clock().now().to_msg()
        node._on_force_field("fns", message)
        assert node.state_events[-1].valid
        assert node.state_events[-1].stale is stale
    finally:
        node.destroy_benchmark()
        node.destroy_node()
        rclpy.try_shutdown()
