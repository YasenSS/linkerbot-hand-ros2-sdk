from dataclasses import replace
from math import prod

import pytest
from builtin_interfaces.msg import Time
from linkerbot_hand import (
    SUPPORTED_MODELS,
    AckSupport,
    AngleSample,
    CommandFamily,
    CommandHandle,
    CommandSemantic,
    CurrentSample,
    SampleMeta,
    StallDetectionTimeSample,
    StallHoldCurrentSample,
    StallThresholdSample,
    TelemetrySemantic,
    TransportError,
)
from linkerbot_hand.capabilities.registry import get_declared_capabilities
from linkerbot_hand_ros.conversion import (
    command_status_to_message,
    device_description_to_message,
    make_angle_message,
    stall_protection_to_message,
    state_telemetry_to_message,
    update_angle_message,
)
from sample_data import meta as _meta
from sample_data import o30_force

from linkerbot_hand_msgs.msg import HandCommandStatus

ROS_NOW_NS = 20_000_000_000


def _capabilities(model, side="left"):
    return get_declared_capabilities(
        model, **({} if model.lower() == "l30" else {"side": side})
    )


def _o30_force_sample(resultants=None):
    return o30_force()[1]


@pytest.mark.parametrize("model", SUPPORTED_MODELS)
def test_all_models_project_actual_private_control_constraints(model):
    profile = _capabilities(model)
    message = device_description_to_message(profile, connection_generation=7)
    assert message.model == profile.model and message.side == profile.side.value
    assert message.connection_generation == 7
    assert [joint.name for joint in message.joints] == list(profile.joint_names)
    assert (
        message.angle_command_feedback
        == profile.command(CommandSemantic.ANGLES).returns_current_state
    )
    for sdk_joint, joint in zip(profile.joints, message.joints, strict=True):
        assert joint.raw_range.minimum == sdk_joint.raw_angle_range.minimum
        assert joint.raw_range.maximum == sdk_joint.raw_angle_range.maximum
        assert joint.percent.supported is (sdk_joint.percent_mapping is not None)
        if sdk_joint.percent_mapping:
            assert joint.percent.raw_at_zero == sdk_joint.percent_mapping.raw_at_zero
            assert (
                joint.percent.raw_at_hundred == sdk_joint.percent_mapping.raw_at_hundred
            )
    commands = [
        item for item in profile.commands if item.semantic is not CommandSemantic.ANGLES
    ]
    assert [item.semantic for item in message.commands] == [
        item.semantic.value for item in commands
    ]
    for actual, declared in zip(message.commands, commands, strict=True):
        assert len(actual.raw_ranges) == len(declared.channels)
        for i, bounds in enumerate(actual.raw_ranges):
            assert bounds.minimum == declared.range_for(i).minimum
            assert bounds.maximum == declared.range_for(i).maximum
    assert [item.semantic for item in message.streams] == [
        item.semantic.value for item in profile.telemetry
    ]
    assert not hasattr(message, "identity") and not hasattr(message, "operations")


def test_internal_description_keeps_actual_feedback_and_blocked_query_policy():
    profile = _capabilities("O30")
    original = profile.command(CommandSemantic.ANGLES)
    profile = replace(
        profile,
        commands=tuple(
            replace(cmd, returns_current_state=not original.returns_current_state)
            if cmd.semantic is CommandSemantic.ANGLES
            else cmd
            for cmd in profile.commands
        ),
        firmware_unsupported_telemetry=(TelemetrySemantic.FORCE,),
    )
    message = device_description_to_message(profile)
    assert message.angle_command_feedback is not original.returns_current_state
    assert "force" not in [stream.semantic for stream in message.streams]
    assert not hasattr(message, "blocked_queries")


def test_command_status_distinguishes_dispatch_from_protocol_ack():
    handle = CommandHandle(
        11,
        CommandFamily.ANGLE_TARGET,
        ack_support=AckSupport.UNSUPPORTED,
        accepted_at=100.0,
    )
    handle._mark_dispatched(timestamp=100.25, sent_frames=1)

    message = command_status_to_message(
        handle,
        client_id=17,
        user_sequence=9,
        publisher_stamp=Time(sec=18, nanosec=250),
        driver_received_at=100.1,
        monotonic_now=101.0,
        ros_now_ns=ROS_NOW_NS,
    )

    assert message.stage == HandCommandStatus.STAGE_DISPATCHED
    assert message.client_id == 17
    assert message.publisher_stamp == Time(sec=18, nanosec=250)
    assert message.driver_received_stamp.sec == 19
    assert message.driver_received_stamp.nanosec == 100_000_000
    assert message.stage != HandCommandStatus.STAGE_ACKNOWLEDGED
    assert message.ack_support == HandCommandStatus.ACK_UNSUPPORTED
    assert message.transitions == []

    # Detailed history is generated only for an explicit diagnostic request.
    message = command_status_to_message(
        handle,
        client_id=1,
        user_sequence=2,
        publisher_stamp=Time(),
        driver_received_at=100.1,
        monotonic_now=101.0,
        ros_now_ns=20_000_000_000,
        include_history=True,
    )
    assert [item.stage for item in message.transitions] == [
        HandCommandStatus.STAGE_ACCEPTED,
        HandCommandStatus.STAGE_DISPATCHED,
    ]
    assert message.transitions[0].stamp.sec == 19


def test_command_failure_uses_stable_error_code_without_string_parsing():
    handle = CommandHandle(
        12,
        CommandFamily.DISCRETE_OPERATION,
        ack_support=AckSupport.SUPPORTED,
        accepted_at=100.0,
    )
    handle._mark_failed(
        TransportError("bus disconnected"),
        timestamp=100.1,
        sent_frames=0,
    )

    message = command_status_to_message(
        handle,
        client_id=0,
        user_sequence=0,
        publisher_stamp=Time(),
        driver_received_at=100.05,
        monotonic_now=100.2,
        ros_now_ns=ROS_NOW_NS,
    )

    assert message.stage == HandCommandStatus.STAGE_FAILED
    assert message.error_code == "transport"
    assert message.error_message == "bus disconnected"


@pytest.mark.parametrize("model", SUPPORTED_MODELS)
def test_raw_channels_use_header_unit_and_raw(model):
    caps = _capabilities(model)
    for channel in caps.telemetry:
        if (
            channel.semantic
            in (
                TelemetrySemantic.ANGLES,
                TelemetrySemantic.FAULTS,
                TelemetrySemantic.FORCE,
            )
            or channel.payload_projection.value != "raw_vector"
        ):
            continue
        sample = CurrentSample(
            tuple(1 for _ in range(prod(channel.shape))), _meta(), unit="sdk-test-unit"
        )
        msg = state_telemetry_to_message(sample, channel)
        assert list(msg.get_fields_and_field_types()) == ["header", "unit", "raw"]
        assert msg.unit == "sdk-test-unit"
        assert msg.header.stamp.sec == 1 and msg.header.stamp.nanosec == 123


@pytest.mark.parametrize("sec,nanosec", [(0, 0), (100, 123456789), (-1, 999999999)])
def test_sample_timestamp_is_copied_exactly(sec, nanosec):
    from linkerbot_hand import SampleTimestamp

    metadata = SampleMeta(7, SampleTimestamp(sec, nanosec))
    from linkerbot_hand_ros.conversion.state import sample_header

    header = sample_header(metadata)
    assert (header.stamp.sec, header.stamp.nanosec) == (sec, nanosec)


def test_reusable_angle_message_preserves_raw_unit_and_timestamp():
    caps = _capabilities("O6")
    msg = make_angle_message(caps)
    identity = id(msg.raw)
    for seq in (1, 2):
        sample = AngleSample(
            (seq,) * 6, _meta(seq), unit="sdk-angle-unit" if seq == 1 else None
        )
        update_angle_message(msg, sample, caps, connection_generation=8)
        assert id(msg.raw) == identity and list(msg.raw) == [float(seq)] * 6
        assert msg.header.stamp.sec == sample.meta.collected_at.sec
        assert msg.header.stamp.nanosec == sample.meta.collected_at.nanosec
        assert msg.unit == ("sdk-angle-unit" if seq == 1 else "")
    assert list(msg.get_fields_and_field_types()) == ["header", "unit", "raw"]


def test_stall_snapshot_uses_flat_values_and_oldest_acquisition_time():
    from linkerbot_hand import HandSnapshot

    caps = _capabilities("L6")
    count = len(caps.stall_protection.channels)
    view = HandSnapshot(
        stall_detection_times=StallDetectionTimeSample(
            (1,) * count, _meta(1), unit="sdk-time-unit"
        ),
        stall_thresholds=StallThresholdSample(
            (2,) * count, _meta(2), unit="sdk-threshold-unit"
        ),
        stall_hold_currents=StallHoldCurrentSample(
            (3,) * count, _meta(3), unit="sdk-current-unit"
        ),
    )
    msg = stall_protection_to_message(view, caps, connection_generation=4)
    assert list(msg.detection_times) == [1.0] * count
    assert list(msg.thresholds) == [2.0] * count
    assert list(msg.hold_currents) == [3.0] * count
    assert msg.detection_times_unit == "sdk-time-unit"
    assert msg.thresholds_unit == "sdk-threshold-unit"
    assert msg.hold_currents_unit == "sdk-current-unit"
    assert (msg.header.stamp.sec, msg.header.stamp.nanosec) == (1, 123)
    assert list(msg.get_fields_and_field_types()) == [
        "header",
        "detection_times",
        "detection_times_unit",
        "thresholds",
        "thresholds_unit",
        "hold_currents",
        "hold_currents_unit",
    ]
