"""Build a ROS stall-protection view from the supported SDK caches."""

from __future__ import annotations

from linkerbot_hand import (
    DeviceCapabilities,
    HandSnapshot,
    TelemetrySemantic,
    ValidationError,
)

from linkerbot_hand_msgs import msg as ros_messages

from .state import RawVectorSample, telemetry_sample_to_message


def stall_protection_to_message(
    snapshot: HandSnapshot,
    capabilities: DeviceCapabilities,
    *,
    ros_now_ns: int,
) -> ros_messages.HandStallProtectionState | None:
    """Return stall state once all supported fields have cached samples."""

    if not isinstance(snapshot, HandSnapshot):
        raise ValidationError("snapshot must be HandSnapshot")
    if not isinstance(capabilities, DeviceCapabilities):
        raise ValidationError("capabilities must be DeviceCapabilities")
    stall = capabilities.stall_protection
    if stall is None:
        return None
    detection = snapshot.stall_detection_times
    thresholds = snapshot.stall_thresholds
    hold_currents = snapshot.stall_hold_currents
    if detection is None or hold_currents is None:
        return None
    if stall.threshold is not None and thresholds is None:
        return None
    return ros_messages.HandStallProtectionState(
        channel_names=list(stall.channels),
        detection_times=_stall_field_message(
            detection,
            TelemetrySemantic.STALL_DETECTION_TIMES,
            capabilities,
            ros_now_ns=ros_now_ns,
        ),
        thresholds=_stall_field_message(
            thresholds,
            TelemetrySemantic.STALL_THRESHOLDS,
            capabilities,
            ros_now_ns=ros_now_ns,
        )
        if stall.threshold is not None and thresholds is not None
        else ros_messages.HandTelemetry(),
        hold_currents=_stall_field_message(
            hold_currents,
            TelemetrySemantic.STALL_HOLD_CURRENTS,
            capabilities,
            ros_now_ns=ros_now_ns,
        ),
    )


def _stall_field_message(
    sample: RawVectorSample,
    semantic: TelemetrySemantic,
    capabilities: DeviceCapabilities,
    *,
    ros_now_ns: int,
) -> ros_messages.HandTelemetry:
    capability = capabilities.telemetry_channel(semantic)
    if capability is None:
        raise ValidationError(f"missing {semantic.value} telemetry capability")
    return telemetry_sample_to_message(
        sample,
        capability,
        ros_now_ns=ros_now_ns,
    )


__all__ = ["stall_protection_to_message"]
