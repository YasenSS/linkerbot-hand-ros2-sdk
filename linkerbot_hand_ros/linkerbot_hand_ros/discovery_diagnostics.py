"""Readable discovery context without inspecting factories or opening devices."""

from __future__ import annotations

from collections.abc import Iterator

from linkerbot_hand import HandError
from linkerbot_hand.discovery import (
    DiscoveryCandidate,
    DiscoveryFailure,
    DiscoveryReport,
)


def _text(value: object) -> str:
    return str(value).replace("\r", "\\r").replace("\n", "\\n")


def _headline(value: object) -> str:
    message = next(
        (line.strip() for line in str(value).splitlines() if line.strip()),
        type(value).__name__,
    )
    # Configuration errors put their cause after paths and role context.
    return message if len(message) <= 180 else message[:87] + "..." + message[-90:]


def _exception_chain(error: BaseException) -> Iterator[BaseException]:
    seen = set()
    current: BaseException | None = error
    while current is not None and id(current) not in seen:
        seen.add(id(current))
        yield current
        cause = current.__cause__
        if cause is None and isinstance(current, HandError):
            cause = current.cause
        current = cause


def failure_summary(failure: DiscoveryFailure) -> str:
    """Give a short cause and location; keep native diagnostics in DEBUG."""

    backend = failure.backend or (
        failure.channel.provider if failure.channel is not None else "discovery"
    )
    if backend == "minicanfd" and failure.code == "library":
        return (
            "discovery library: MiniCANFD vendor library unavailable; "
            "check its installation, dependencies or configured library path"
        )
    channel = (
        failure.channel.name if failure.channel is not None else failure.native_channel
    )
    location = backend if channel is None else f"{backend} {channel}"
    return _text(f"discovery {failure.code}: {location}: {_headline(failure.message)}")


def no_candidates_summary(report: DiscoveryReport) -> str:
    """Distinguish unavailable adapters from an unconfirmed hand identity."""

    if not report.channels:
        down = sorted(
            {
                failure.native_channel
                for failure in report.failures
                if failure.backend == "socketcan"
                and failure.code == "interface_down"
                and failure.native_channel is not None
            }
        )
        if down:
            return (
                f"no usable CAN channels; SocketCAN interfaces are DOWN: {', '.join(down)}; "
                "bring them UP before discovery and resolve any other backend errors above"
            )
        return (
            "no usable CAN channels; check adapter connection, driver/library "
            "availability and interface state (SocketCAN must be UP)"
        )
    channels = ", ".join(sorted({channel.name for channel in report.channels}))
    return (
        f"no hand identified on {channels}; check power, wiring, CAN/CAN FD "
        "mode and bitrates, and resolve any backend errors above"
    )


def exception_summary(error: BaseException) -> str:
    """Bound the normal startup log while preserving the SDK error code."""

    message = _headline(error)
    if isinstance(error, HandError):
        message = f"[{error.code.value}] {message}"
    root = tuple(_exception_chain(error))[-1]
    reason = _headline(root)
    if root is not error and reason not in message:
        message += f"; {type(root).__name__}: {reason}"
    return _text(message)


def candidate_summary(candidate: DiscoveryCandidate) -> str:
    """Describe the hand and actionable identity problems in one line."""

    physical_side = candidate.reported_side or candidate.side
    side = "unknown" if physical_side is None else physical_side.value
    message = (
        f"{candidate.channel.name}: {candidate.model or 'unknown'}, {side}, "
        f"{candidate.channel.provider}, {candidate.wire_protocol.value} "
        f"[{candidate.status.value}]"
    )
    if candidate.problems:
        message += " " + _headline(
            ", ".join(f"{p.code}: {p.message}" for p in candidate.problems)
        )
    return _text(message)


def candidate_context(candidate: DiscoveryCandidate) -> str:
    """Identify the observed channel and endpoint, never infer native names."""

    address = candidate.address
    fields = [
        f"backend={candidate.channel.provider}",
        f"channel={candidate.channel.name!r}",
        f"protocol={candidate.wire_protocol.value}",
        f"scheme={address.scheme}",
        f"request_id={address.request_id:#x}",
        f"response_id={address.response_id:#x}",
        f"extended_id={address.is_extended_id}",
    ]
    if address.node_id is not None:
        fields.append(f"node_id={address.node_id}")
    return _text(" ".join(fields))


def failure_context(failure: DiscoveryFailure) -> str:
    """Keep SDK failure codes and all available enumeration/probe locations."""

    fields = [f"operation={failure.operation}", f"error_type={failure.error_type}"]
    backend = failure.backend
    if backend is None and failure.channel is not None:
        backend = failure.channel.provider
    if backend is not None:
        fields.append(f"backend={backend}")
    if failure.channel is not None:
        fields.append(f"channel={failure.channel.name!r}")
    if failure.native_channel is not None:
        fields.append(f"native_channel={failure.native_channel!r}")
    if failure.wire_protocol is not None:
        fields.append(f"protocol={failure.wire_protocol.value}")
    return _text(f"discovery {failure.code}: {failure.message} ({' '.join(fields)})")


def exception_details(error: BaseException) -> str:
    """Retain SDK codes and explicit causes, including cyclic cause protection."""

    parts = []
    for current in _exception_chain(error):
        message = str(current) or type(current).__name__
        if isinstance(current, HandError):
            message = f"[{current.code.value}] {message}"
            context = " ".join(
                f"{name}={getattr(current, name)!r}"
                for name in ("operation", "model", "generation")
                if getattr(current, name) is not None
            )
            if context:
                message += f" ({context})"
        if parts:
            message = f"cause={type(current).__name__}: {message}"
        parts.append(_text(message))
    return "; ".join(parts)
