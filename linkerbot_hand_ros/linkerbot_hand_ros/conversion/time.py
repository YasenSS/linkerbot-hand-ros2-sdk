"""Preserve SDK collection time and project historical command timestamps."""

from __future__ import annotations

import math

from builtin_interfaces.msg import Time
from linkerbot_hand import ValidationError

_NANOSECONDS_PER_SECOND = 1_000_000_000


def monotonic_timestamp_to_message(
    timestamp: float,
    *,
    monotonic_now: float,
    ros_now_ns: int,
) -> Time:
    """Project one historical monotonic timestamp onto the current ROS clock."""

    for value, name in (
        (timestamp, "timestamp"),
        (monotonic_now, "monotonic_now"),
    ):
        if (
            isinstance(value, bool)
            or not isinstance(value, (int, float))
            or not math.isfinite(value)
        ):
            raise ValidationError(f"{name} must be finite numeric")
    _validate_ros_time(ros_now_ns)
    age_s = max(0.0, float(monotonic_now) - float(timestamp))
    return _time_from_nanoseconds(
        max(0, ros_now_ns - round(age_s * _NANOSECONDS_PER_SECOND))
    )


def _validate_ros_time(ros_now_ns: object) -> None:
    if type(ros_now_ns) is not int or ros_now_ns < 0:
        raise ValidationError("ros_now_ns must be a non-negative int")


def _time_from_nanoseconds(timestamp_ns: int) -> Time:
    seconds, nanoseconds = divmod(timestamp_ns, _NANOSECONDS_PER_SECOND)
    return Time(sec=seconds, nanosec=nanoseconds)


__all__ = ["monotonic_timestamp_to_message"]
