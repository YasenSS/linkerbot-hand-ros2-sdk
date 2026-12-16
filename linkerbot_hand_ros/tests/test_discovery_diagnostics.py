"""Error locations and original causes survive discovery and ROS activation."""

import json
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
import rclpy
import yaml
from fakes_v1 import DeviceBuilder
from launch import LaunchContext
from launch.substitutions import TextSubstitution
from linkerbot_hand import HandSide, IdentityMismatchError, ValidationError
from linkerbot_hand.discovery import (
    DiscoveryConfig,
    DiscoveryFailure,
    MiniCANFDDiscoveryConfig,
    NoHandFoundError,
    SocketCANDiscoverySource,
    discover_hands,
)
from linkerbot_hand_ros.discovery_deployment import (
    Deployment,
    HandBinding,
    candidate_match,
    load_deployment,
    select_hands,
)
from linkerbot_hand_ros.discovery_diagnostics import (
    candidate_context,
    exception_details,
    exception_summary,
    failure_context,
)
from linkerbot_hand_ros.discovery_launch import _settings
from linkerbot_hand_ros.node import LinkerbotHandNode
from linkerbot_transport.canfd import CANFDConfigOptions
from rclpy.exceptions import InvalidNamespaceException
from rclpy.lifecycle import TransitionCallbackReturn
from test_discovery_startup import _candidate, _partial, _report, _save_one

from linkerbot_hand_ros import discovery_launch, multi_device


def test_candidate_context_retains_nondefault_fd_endpoint_and_node_id():
    o30 = _candidate("O30", HandSide.RIGHT)
    assert "request_id=0x17" in candidate_context(o30)
    assert "response_id=0x417" in candidate_context(o30)
    assert "node_id=13" in candidate_context(_candidate("L30"))


@pytest.mark.parametrize(
    "code",
    ["unavailable", "busy", "layout", "unsupported_protocol", "scan_timeout"],
)
def test_enumeration_failure_keeps_backend_native_channel_and_code(code):
    failure = DiscoveryFailure(
        "enumerate_minicanfd",
        code,
        "native library detail",
        "OSError",
        backend="minicanfd",
        native_channel="3:0",
    )
    messages, details = [], []
    select_hands(
        DiscoveryConfig(),
        scan=lambda _: _report(_candidate(), failures=(failure,)),
        emit=messages.append,
        debug=details.append,
    )
    diagnostic = next(m for m in messages if f"discovery {code}:" in m)
    assert "minicanfd 3:0" in diagnostic
    assert "native library detail" in diagnostic
    assert "operation=" not in diagnostic and "error_type=" not in diagnostic
    detail = next(m for m in details if f"discovery {code}:" in m)
    for value in (
        "backend=minicanfd",
        "native_channel='3:0'",
        "enumerate_minicanfd",
        "OSError",
        "native library detail",
    ):
        assert value in detail


def test_probe_cleanup_failure_identifies_protocol_channel_and_original_cause():
    candidate = _candidate("L30", channel="minicanfd:2:1", provider="minicanfd")
    cleanup = Mock(side_effect=OSError("USB close refused"))
    failure = DiscoveryFailure(
        "close_probe",
        "transport_error",
        "probe close failed",
        "OSError",
        channel=candidate.channel,
        wire_protocol=candidate.wire_protocol,
        cleanup=cleanup,
    )
    with pytest.raises(ValidationError) as caught:
        select_hands(
            DiscoveryConfig(),
            scan=lambda _: _report(candidate, failures=(failure,)),
            emit=lambda _: None,
        )
    for value in (
        "cleanup incomplete",
        "minicanfd:2:1",
        "backend=minicanfd",
        "protocol=can_fd",
        "USB close refused",
    ):
        assert value in str(caught.value)
    assert cleanup.call_count == 2
    assert "native_channel" not in failure_context(failure)


@pytest.mark.parametrize("single_namespace", [None, "/hand"])
def test_missing_optional_minicanfd_library_does_not_require_environment_variable(
    monkeypatch, single_namespace
):
    monkeypatch.delenv("LINKERBOT_CANFD_LIB", raising=False)
    failure = DiscoveryFailure(
        "enumerate_minicanfd_library",
        "library",
        "Unable to load CANFD vendor library; set LINKERBOT_CANFD_LIB",
        "TransportError",
        backend="minicanfd",
    )
    messages, details = [], []
    candidate = _candidate()
    selected = select_hands(
        DiscoveryConfig(),
        single_namespace=single_namespace,
        scan=lambda _: _report(candidate, failures=(failure,)),
        emit=messages.append,
        debug=details.append,
    )
    assert selected[0].candidate is candidate
    assert all("MiniCANFD" not in m for m in messages)
    assert all("LINKERBOT_CANFD_LIB" not in m for m in messages)
    diagnostic = next(m for m in details if "discovery library:" in m)
    assert "LINKERBOT_CANFD_LIB" in diagnostic
    assert "backend=minicanfd" in diagnostic


def test_saved_minicanfd_binding_does_not_hide_library_failure(monkeypatch):
    monkeypatch.delenv("LINKERBOT_CANFD_LIB", raising=False)
    required = _candidate("O30", channel="minicanfd:0:0", provider="minicanfd")
    config = DiscoveryConfig()
    deployment = Deployment(
        config, (HandBinding("/o30l", candidate_match(required), {}),), True
    )
    failure = DiscoveryFailure(
        "enumerate_minicanfd_library",
        "library",
        "library missing",
        "TransportError",
        backend="minicanfd",
    )
    messages = []
    with pytest.raises(ValidationError, match="binding /o30l matched 0"):
        select_hands(
            config,
            deployment=deployment,
            scan=lambda _: _report(_candidate(), failures=(failure,)),
            emit=messages.append,
        )
    assert any("MiniCANFD vendor library unavailable" in m for m in messages)


def test_optional_library_failure_is_visible_when_only_partial_identity_responds(
    monkeypatch,
):
    monkeypatch.delenv("LINKERBOT_CANFD_LIB", raising=False)
    failure = DiscoveryFailure(
        "enumerate_minicanfd_library",
        "library",
        "library missing",
        "TransportError",
        backend="minicanfd",
    )
    messages = []
    with pytest.raises(ValidationError, match="no verified hands"):
        select_hands(
            DiscoveryConfig(),
            scan=lambda _: _report(_partial(_candidate()), failures=(failure,)),
            emit=messages.append,
        )
    assert any("MiniCANFD skipped" in m for m in messages)


def test_long_deployment_path_summary_retains_invalid_parameter(tmp_path):
    parent = tmp_path
    for part in ("long-deployment-directory-" + "a" * 60,) * 3:
        parent /= part
    parent.mkdir(parents=True)
    path = parent / "hands.yaml"
    _save_one(parent)
    document = yaml.safe_load(path.read_text())
    document["hands"][0]["parameters"]["angles_hz"] = -1.0
    path.write_text(yaml.safe_dump(document))
    with pytest.raises(ValidationError) as caught:
        load_deployment(path)
    summary = exception_summary(caught.value)
    assert "angles_hz" in summary
    assert "hands[0]" in summary
    assert len(summary) < 400


def test_scan_error_summary_keeps_short_root_cause_and_omits_trace_details():
    error = RuntimeError("adapter enumeration failed")
    error.__cause__ = PermissionError("USB access denied\nverbose native traceback")
    summary = exception_summary(error)
    assert "adapter enumeration failed" in summary
    assert "USB access denied" in summary
    assert "verbose native traceback" not in summary


@pytest.mark.parametrize(
    "options,library_env",
    [
        ({"backends": ("minicanfd",)}, None),
        ({"backends": ("socketcan", "minicanfd")}, None),
        ({"channels": ("minicanfd:0:0",)}, None),
        (
            {"minicanfd": MiniCANFDDiscoveryConfig(library_path="/missing/library")},
            None,
        ),
        ({"minicanfd": MiniCANFDDiscoveryConfig(linux_channels={0: (0,)})}, None),
        (
            {
                "minicanfd": MiniCANFDDiscoveryConfig(
                    config=CANFDConfigOptions(dat_baud=2_000_000)
                )
            },
            None,
        ),
        ({}, "/missing/library"),
    ],
)
def test_explicit_minicanfd_configuration_keeps_actionable_library_diagnostic(
    monkeypatch, options, library_env
):
    if library_env is None:
        monkeypatch.delenv("LINKERBOT_CANFD_LIB", raising=False)
    else:
        monkeypatch.setenv("LINKERBOT_CANFD_LIB", library_env)
    failure = DiscoveryFailure(
        "enumerate_minicanfd_library",
        "library",
        "Unable to load libcanbus.so: missing dependency; set LINKERBOT_CANFD_LIB\n"
        + "Attempted: /missing/library.so\n" * 100,
        "TransportError",
        backend="minicanfd",
    )
    messages, details = [], []
    select_hands(
        DiscoveryConfig(**options),
        scan=lambda _: _report(_candidate(), failures=(failure,)),
        emit=messages.append,
        debug=details.append,
    )
    diagnostic = next(m for m in messages if "discovery library:" in m)
    assert "MiniCANFD vendor library unavailable" in diagnostic
    assert "installation, dependencies or configured library path" in diagnostic
    assert len(diagnostic) < 180
    assert all(
        "Attempted:" not in m and "/missing/library.so" not in m for m in messages
    )
    assert all("optional MiniCANFD" not in m for m in messages)
    assert any("Attempted: /missing/library.so" in m for m in details)


def test_library_failure_with_retained_cleanup_is_never_downgraded(monkeypatch):
    monkeypatch.delenv("LINKERBOT_CANFD_LIB", raising=False)
    cleanup = Mock(side_effect=OSError("USB cleanup incomplete"))
    failure = DiscoveryFailure(
        "enumerate_minicanfd_library",
        "library",
        "vendor load failed",
        "TransportError",
        backend="minicanfd",
        cleanup=cleanup,
    )
    messages = []
    with pytest.raises(ValidationError, match="cleanup incomplete"):
        select_hands(
            DiscoveryConfig(),
            scan=lambda _: _report(_candidate(), failures=(failure,)),
            emit=messages.append,
        )
    assert cleanup.call_count == 2
    assert any("discovery library:" in m for m in messages)
    assert all("optional MiniCANFD" not in m for m in messages)


def test_partial_details_and_endpoint_do_not_construct_the_device():
    factory = Mock(side_effect=AssertionError("diagnostics must not construct"))
    candidate = _candidate("L30", channel="can8", factory=factory)
    messages, details = [], []
    select_hands(
        DiscoveryConfig(),
        scan=lambda _: _report(_candidate(), _partial(candidate)),
        emit=messages.append,
        debug=details.append,
    )
    assert any("[partial] missing_side: side unavailable" in m for m in messages)
    assert all("request_id=" not in m and "node_id=" not in m for m in messages)
    detail = next(m for m in details if "channel='can8'" in m)
    for value in (
        "missing_side: side unavailable",
        "node_id=13",
        "request_id=0x17",
        "protocol=can_fd",
    ):
        assert value in detail
    factory.assert_not_called()


def test_scan_exception_preserves_type_object_cause_and_selected_scope():
    error = RuntimeError("adapter enumeration failed")
    error.__cause__ = PermissionError("access denied")
    messages, details = [], []
    with pytest.raises(RuntimeError) as caught:
        select_hands(
            DiscoveryConfig(backends=("pcan",), channels=("pcan:PCAN_USBBUS1",)),
            scan=Mock(side_effect=error),
            emit=messages.append,
            debug=details.append,
        )
    assert caught.value is error
    assert "pcan:PCAN_USBBUS1" in messages[0]
    assert "adapter enumeration failed" in messages[-1]
    assert "cause=" not in messages[-1]
    assert "cause=PermissionError: access denied" in details[-1]


@pytest.mark.parametrize("single_namespace", [None, "/hand"])
@pytest.mark.parametrize("available_channel", [False, True])
def test_no_candidates_explains_whether_a_channel_was_available(
    monkeypatch, single_namespace, available_channel
):
    monkeypatch.delenv("LINKERBOT_CANFD_LIB", raising=False)
    failure = DiscoveryFailure(
        "enumerate_minicanfd_library",
        "library",
        "Unable to load library\nAttempted: /missing/libcanbus.so",
        "TransportError",
        backend="minicanfd",
    )
    report = replace(
        _report(failures=(failure,)),
        channels=(_candidate().channel,) if available_channel else (),
    )
    messages, details = [], []
    error_type = NoHandFoundError if single_namespace is not None else ValidationError
    with pytest.raises(error_type) as caught:
        select_hands(
            DiscoveryConfig(),
            single_namespace=single_namespace,
            scan=lambda _: report,
            emit=messages.append,
            debug=details.append,
        )
    if available_channel:
        assert "no hand identified on can0" in str(caught.value)
        assert "power, wiring, CAN/CAN FD" in str(caught.value)
    else:
        assert "no usable CAN channels" in str(caught.value)
        assert "SocketCAN must be UP" in str(caught.value)
        assert "no hand responded" not in str(caught.value)
    assert any(
        "MiniCANFD skipped: optional vendor library unavailable" in m for m in messages
    )
    assert all("Attempted:" not in m for m in messages)
    assert any("Attempted:" in m for m in details)


@pytest.mark.parametrize("single_namespace", [None, "/hand"])
@pytest.mark.parametrize("selected", [None, ("can0",)])
def test_down_socketcan_interface_has_specific_startup_hint(single_namespace, selected):
    payload = json.dumps(
        [
            {
                "ifname": "can0",
                "mtu": 16,
                "flags": ["NOARP"],
                "linkinfo": {"info_kind": "can"},
            }
        ]
    )
    source = SocketCANDiscoverySource(command_runner=lambda command: payload)
    messages = []
    error_type = NoHandFoundError if single_namespace is not None else ValidationError
    with pytest.raises(error_type) as caught:
        select_hands(
            DiscoveryConfig(backends=("socketcan",), channels=selected),
            single_namespace=single_namespace,
            scan=lambda config: discover_hands(config, source=source),
            emit=messages.append,
        )
    assert "can0" in str(caught.value) and "DOWN" in str(caught.value)
    assert "UP before discovery" in str(caught.value)
    assert "no hand identified" not in str(caught.value)
    assert any("socketcan can0" in m and "DOWN" in m for m in messages)


@pytest.mark.parametrize("single_namespace", [None, "/hand"])
@pytest.mark.parametrize("channels", [None, ("can0", "can1")])
def test_down_interface_notice_does_not_block_active_hand_lifecycle(
    single_namespace, channels
):
    payload = json.dumps(
        [
            {
                "ifname": name,
                "mtu": 16,
                "flags": ["UP", "LOWER_UP"] if name == "can0" else ["NOARP"],
                "linkinfo": {"info_kind": "can"},
            }
            for name in ("can0", "can1")
        ]
    )
    config = DiscoveryConfig(backends=("socketcan",), channels=channels)
    enumeration = SocketCANDiscoverySource(
        command_runner=lambda command: payload
    ).enumerate_channels(config)
    assert tuple(channel.name for channel in enumeration.channels) == ("can0",)
    candidate = _candidate()
    messages = []
    selected = select_hands(
        config,
        single_namespace=single_namespace,
        scan=lambda _: _report(candidate, failures=enumeration.failures),
        emit=messages.append,
    )
    assert len(selected) == 1 and selected[0].candidate is candidate
    assert sum("interface_down" in m and "can1" in m for m in messages) == 1
    assert not any("no hand" in m or "no usable CAN" in m for m in messages)

    rclpy.init()
    builder = DeviceBuilder()
    node = LinkerbotHandNode(
        device_factory=builder,
        discovery_candidate=selected[0].candidate,
        namespace=selected[0].binding.namespace,
    )
    try:
        assert node.trigger_configure() == TransitionCallbackReturn.SUCCESS
        assert node.trigger_activate() == TransitionCallbackReturn.SUCCESS
    finally:
        node.trigger_deactivate()
        node.trigger_cleanup()
        node.destroy_node()
        rclpy.try_shutdown()


def test_container_startup_error_is_brief_but_debug_keeps_original_cause(monkeypatch):
    error = ValidationError("invalid discovery configuration\n" + "details " * 100)
    error.__cause__ = OSError("native USB error\ntried /vendor/library.so")
    container = Mock()
    container.get_parameter.return_value.value = ""
    container.read_configuration.side_effect = error
    monkeypatch.setattr(multi_device.rclpy, "init", Mock())
    monkeypatch.setattr(multi_device.rclpy, "try_shutdown", Mock())
    monkeypatch.setattr(multi_device, "MultiHandContainerNode", lambda: container)
    with pytest.raises(SystemExit) as caught:
        multi_device.main([])
    assert caught.value.code == 1
    logger = container.get_logger.return_value
    message = logger.error.call_args.args[0]
    assert "[validation] invalid discovery configuration" in message
    assert "enable DEBUG logging" in message
    assert "native USB error" in message
    assert "/vendor/library.so" not in message and "stage=" not in message
    diagnostic = logger.debug.call_args.args[0]
    assert "stage=container_configuration" in diagnostic
    assert "cause=OSError: native USB error" in diagnostic
    assert "/vendor/library.so" in diagnostic
    container.destroy_node.assert_called_once()


def test_cause_formatter_handles_cycles_and_multiline_native_messages():
    error = IdentityMismatchError("wrong fingerprint")
    cause = OSError("line one\nline two")
    error.__cause__ = cause
    cause.__cause__ = error
    detail = exception_details(error)
    assert detail.startswith("[identity_mismatch]")
    assert "cause=OSError: line one\\nline two" in detail
    assert detail.count("wrong fingerprint") == 1
    summary = exception_summary(error)
    assert "line one" in summary and "line two" not in summary
    assert summary.count("wrong fingerprint") == 1


def test_sdk_cause_property_and_operation_context_are_retained():
    error = IdentityMismatchError(
        "identity changed",
        operation="open",
        model="O30",
        generation=7,
        cause=OSError("native USB error"),
    )
    detail = exception_details(error)
    for value in (
        "[identity_mismatch]",
        "operation='open'",
        "model='O30'",
        "generation=7",
        "cause=OSError: native USB error",
    ):
        assert value in detail
    summary = exception_summary(error)
    assert "[identity_mismatch] identity changed" in summary
    assert "native USB error" in summary


def test_deployment_error_identifies_file_list_index_and_role(tmp_path):
    path = tmp_path / "hands.yaml"
    _save_one(tmp_path)
    document = yaml.safe_load(path.read_text())
    document["hands"][0]["parameters"]["angles_hz"] = -1.0
    path.write_text(yaml.safe_dump(document))
    with pytest.raises(ValidationError) as caught:
        load_deployment(path)
    detail = exception_details(caught.value)
    assert str(path) in detail
    assert "hands[0]" in detail and "namespace='/l6l'" in detail
    assert "angles_hz" in detail


@pytest.mark.parametrize("namespace", ["/right-hand", "/right hand"])
def test_invalid_namespace_keeps_file_role_index_and_rclpy_cause_before_launch(
    tmp_path, monkeypatch, namespace
):
    config_root = Path(__file__).parents[1] / "config"
    document = yaml.safe_load((config_root / "deployment-dual.yaml").read_text())
    document["hands"][1]["namespace"] = namespace
    path = tmp_path / "invalid-roles.yaml"
    path.write_text(yaml.safe_dump(document))
    with pytest.raises(ValidationError) as caught:
        load_deployment(path)
    detail = exception_details(caught.value)
    for value in (
        str(path),
        "hands[1]",
        f"namespace={namespace!r}",
        "cause=InvalidNamespaceException",
    ):
        assert value in detail
    assert isinstance(
        caught.value.__cause__.__cause__.__cause__, InvalidNamespaceException
    )

    node = Mock(
        side_effect=AssertionError("invalid configuration must not create nodes")
    )
    monkeypatch.setattr(discovery_launch, "Node", node)
    context = LaunchContext()
    context.launch_configurations["config"] = str(path)
    context.launch_configurations["discover"] = "false"
    with pytest.raises(ValidationError) as launch_error:
        discovery_launch.build_multi_launch(
            context, default_config=TextSubstitution(text="unused")
        )
    assert str(path) in str(launch_error.value) and "hands[1]" in str(
        launch_error.value
    )
    node.assert_not_called()


def test_advanced_config_error_identifies_input_file(tmp_path):
    path = tmp_path / "pcan.yaml"
    path.write_text("pcan:\n  unknown_option: 1\n")
    context = LaunchContext()
    context.launch_configurations["discovery_config"] = str(path)
    with pytest.raises(ValidationError) as caught:
        _settings(context)
    assert f"discovery_config={path}" in str(caught.value)
    assert "unknown_option" in str(caught.value)


def test_missing_saved_role_reports_expected_endpoint_and_identity(tmp_path):
    path = tmp_path / "hands.yaml"
    _save_one(tmp_path)
    deployment = load_deployment(path)
    replacement = _candidate()
    replacement = replace(
        replacement, identity=replace(replacement.identity, serial_number="replacement")
    )
    with pytest.raises(ValidationError) as caught:
        select_hands(
            deployment.discovery,
            deployment=deployment,
            scan=lambda _: _report(replacement),
            emit=lambda _: None,
        )
    assert "/l6l matched 0" in str(caught.value)
    assert "serial-can0" in str(caught.value)
    assert "request_id" in str(caught.value)


def test_real_lifecycle_error_names_role_endpoint_code_and_cause(monkeypatch):
    rclpy.init()
    builder = DeviceBuilder()
    error = IdentityMismatchError("wrong fingerprint")
    error.__cause__ = OSError("native device changed")
    builder.next_open_error = error
    candidate = _candidate()
    node = LinkerbotHandNode(
        device_factory=builder, discovery_candidate=candidate, namespace="/left_hand"
    )
    messages = []
    logger = node.get_logger()
    monkeypatch.setattr(
        node,
        "get_logger",
        lambda: SimpleNamespace(info=logger.info, error=messages.append),
    )
    try:
        assert node.trigger_configure() == TransitionCallbackReturn.SUCCESS
        assert node.trigger_activate() == TransitionCallbackReturn.FAILURE
        detail = next(m for m in messages if m.startswith("activate failed:"))
        for value in (
            "[identity_mismatch]",
            "node=/left_hand/linkerbot_hand",
            "channel='can0'",
            "request_id=0x17",
            "cause=OSError: native device changed",
        ):
            assert value in detail
        assert not node._active
    finally:
        node.trigger_cleanup()
        node.destroy_node()
        rclpy.try_shutdown()
