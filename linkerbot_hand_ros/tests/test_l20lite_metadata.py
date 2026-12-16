from linkerbot_hand.capabilities.registry import get_declared_capabilities

"""SDK extensions must not break existing ROS capability/state publication."""

from dataclasses import replace

import linkerbot_hand as sdk
import pytest
import rclpy
from fakes_v1 import DeviceBuilder
from linkerbot_hand_ros.conversion import (
    device_description_to_message,
    stall_protection_to_message,
)
from linkerbot_hand_ros.node import LinkerbotHandNode
from rclpy.lifecycle import TransitionCallbackReturn
from rclpy.parameter import Parameter
from rclpy.serialization import deserialize_message, serialize_message
from test_force_fields import meta

from linkerbot_hand_msgs.msg import (
    HandDeviceDescription,
    HandStallProtectionState,
)


def test_l20lite_post_stall_current_has_write_only_capability():
    caps = get_declared_capabilities("L20Lite", side="left")
    if caps.stall_protection is None:
        pytest.skip("requires SDK with L20Lite stall settings")
    message = device_description_to_message(caps)
    assert (
        deserialize_message(serialize_message(message), HandDeviceDescription)
        == message
    )
    assert not hasattr(message, "stall_protection")
    # Stall limits remain in the driver's private SDK profile, not a public tree.
    assert (
        caps.stall_protection.write_supported
        and not caps.stall_protection.read_supported
    )


def test_l20lite_stall_write_echoes_preserve_raw_current_and_metadata():
    hand = sdk.HandDevice(model="L20Lite", side="left", transport=object())
    caps = hand._get_profile()
    echo_meta = meta()
    snapshot = replace(
        hand.get_snapshot(),
        stall_detection_times=sdk.StallDetectionTimeSample(
            raw=(1,) * 10, meta=echo_meta
        ),
        stall_thresholds=sdk.StallThresholdSample(raw=(2,) * 10, meta=echo_meta),
        stall_hold_currents=sdk.StallHoldCurrentSample(
            raw=tuple(range(10)), meta=echo_meta
        ),
    )
    message = stall_protection_to_message(snapshot, caps, ros_now_ns=1)
    restored = deserialize_message(serialize_message(message), HandStallProtectionState)
    assert restored == message
    assert list(restored.hold_currents) == list(range(10))
    assert restored.header.stamp.sec == echo_meta.collected_at.sec
    assert restored.header.stamp.nanosec == echo_meta.collected_at.nanosec
    assert not caps.telemetry_channel(
        sdk.TelemetrySemantic.STALL_HOLD_CURRENTS
    ).device_queried


def test_l20lite_configure_only_exposes_supported_management_commands():
    caps = get_declared_capabilities("L20Lite", side="left")
    if caps.stall_protection is None:
        pytest.skip("requires SDK with L20Lite stall settings")
    rclpy.init()
    node = LinkerbotHandNode(device_factory=DeviceBuilder())
    try:
        assert node.set_parameters_atomically(
            [Parameter("model", value="L20Lite"), Parameter("side", value="left")]
        ).successful
        assert node.trigger_configure() == TransitionCallbackReturn.SUCCESS
        services = {
            node.resolve_service_name(service.srv_name)
            for service in node._interfaces.management._services
        }
        assert node.resolve_service_name("~/set_stall_thresholds") in services
        assert node.resolve_service_name("~/set_stall_detection_times") in services
        assert node.resolve_service_name("~/set_stall_hold_currents") in services
        assert node.resolve_service_name("~/get_stall_protection") not in services
        assert node.resolve_service_name("~/clear_faults") not in services
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
