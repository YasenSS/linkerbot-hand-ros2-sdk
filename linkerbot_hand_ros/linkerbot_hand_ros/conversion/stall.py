"""Build a ROS stall-protection view from the supported SDK caches."""

from __future__ import annotations

from linkerbot_hand import HandSnapshot, TelemetrySemantic, ValidationError
from linkerbot_hand.capabilities.types import DeviceCapabilities

from linkerbot_hand_msgs import msg as ros_messages

from .state import sample_header, state_telemetry_to_message


def stall_protection_to_message(
    snapshot: HandSnapshot,
    capabilities: DeviceCapabilities,
    *,
    connection_generation: int = 0,
    ros_now_ns: int | None = None,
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
    samples = {
        "detection_times": (detection, TelemetrySemantic.STALL_DETECTION_TIMES),
        "hold_currents": (hold_currents, TelemetrySemantic.STALL_HOLD_CURRENTS),
    }
    if stall.threshold is not None and thresholds is not None:
        samples["thresholds"] = (thresholds, TelemetrySemantic.STALL_THRESHOLDS)
    values = {}
    for name, (sample, semantic) in samples.items():
        capability = capabilities.telemetry_channel(semantic)
        if capability is None:
            raise ValidationError(f"missing {semantic.value} telemetry capability")
        message = state_telemetry_to_message(sample, capability)
        values[name] = message.raw
        values[f"{name}_unit"] = message.unit
    oldest = min(
        (sample.meta for sample, _ in samples.values()),
        key=lambda meta: (meta.collected_at.sec, meta.collected_at.nanosec),
    )
    return ros_messages.HandStallProtectionState(header=sample_header(oldest), **values)


__all__ = ["stall_protection_to_message"]
