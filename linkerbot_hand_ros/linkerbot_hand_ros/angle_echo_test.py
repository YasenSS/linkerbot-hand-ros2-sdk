"""Explicit, leased current-pose test composed from public SDK operations."""

from __future__ import annotations

import threading
import time

from linkerbot_hand import (
    AngleFeedbackPolicy,
    CommandSemantic,
    CommandStage,
    DataOrigin,
)


class AngleEchoTest:
    """One command at a time; never replay an initial or queued trajectory.

    The Web owner renews a five-second lease. Failures are latched until an
    explicit stop, so a heartbeat cannot restart a failed hardware test.
    """

    LEASE_S = 5.0

    def __init__(self):
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._thread = None
        self._handle = None
        self.enabled = False
        self._running = False
        self._deadline = 0.0
        self._error = ""
        self._completed = 0
        self._started = 0.0
        self._finished = 0.0

    @staticmethod
    def validate(device, configuration):
        caps = device.get_capabilities()
        command = caps.command(CommandSemantic.ANGLES)
        if not command or not command.returns_current_state:
            raise ValueError("该设备未声明角度命令返回实测角度，不支持收发测试")
        if configuration.polling_plan.angles_hz <= 0:
            raise ValueError("请先设置大于零的角度频率")
        if configuration.polling_plan.angle_feedback is AngleFeedbackPolicy.QUERY_ONLY:
            raise ValueError("收发测试需要 adaptive 或 command_feedback_only 反馈策略")
        AngleEchoTest._pose(device)

    @staticmethod
    def _pose(device, generation=None, previous_sequence=None):
        snapshot = device.get_snapshot()
        angle = snapshot.angles
        if (
            angle is None
            or not angle.meta.valid
            or angle.meta.stale
            or not angle.meta.within_declared_range
            or angle.meta.connection_generation != snapshot.connection_generation
            or (generation is not None and snapshot.connection_generation != generation)
            or angle.meta.origin
            not in (
                DataOrigin.DEVICE_RESPONSE,
                DataOrigin.DEVICE_COMMAND_FEEDBACK,
                DataOrigin.DEVICE_REPORT,
            )
            or (
                previous_sequence is not None
                and angle.meta.sequence <= previous_sequence
            )
        ):
            raise RuntimeError(
                "实测角度无效、过期、未更新或连接代次变化，收发测试已停止"
            )
        return snapshot.connection_generation, angle

    def start(self, device, configuration):
        self.validate(device, configuration)
        if device.get_health().pending_commands:
            raise RuntimeError("仍有待发控制命令，请等待完成后开启测试")
        generation, _ = self._pose(device)
        self._stop = threading.Event()
        with self._lock:
            self.enabled = True
            self._running = True
            self._error = ""
            self._completed = 0
            self._started = time.monotonic()
            self._finished = 0.0
            self._deadline = self._started + self.LEASE_S
        self._thread = threading.Thread(
            target=self._run,
            args=(device, configuration, generation),
            name="hand-angle-echo-test",
            daemon=True,
        )
        try:
            self._thread.start()
        except BaseException:
            self.enabled = self._running = False
            raise

    def renew(self):
        with self._lock:
            if (
                not self.enabled
                or not self._running
                or time.monotonic() >= self._deadline
            ):
                raise RuntimeError(
                    self._error or "收发测试已停止，请先关闭开关再重新开启"
                )
            self._deadline = time.monotonic() + self.LEASE_S

    def stop(self, timeout=2.0):
        self._stop.set()
        deadline = time.monotonic() + timeout
        thread = self._thread
        if thread is not None:
            thread.join(max(0, deadline - time.monotonic()))
            if thread.is_alive():
                raise RuntimeError("角度收发测试线程尚未停止")
        handle = self._handle
        if handle is not None and not handle.done:
            handle.wait(max(1e-6, deadline - time.monotonic()))
        self._thread = self._handle = None
        with self._lock:
            self.enabled = self._running = False

    def status(self):
        with self._lock:
            return {
                "angle_echo_test.running": str(self._running).lower(),
                "angle_echo_test.completed": str(self._completed),
                "angle_echo_test.error": self._error,
                "angle_echo_test.achieved_hz": str(
                    self._completed
                    / max(1e-9, (self._finished or time.monotonic()) - self._started)
                )
                if self._started
                else "0",
            }

    def _run(self, device, configuration, generation):
        plan = configuration.polling_plan
        period = 1 / min(plan.angles_hz, configuration.device_config.command_rate_hz)
        sequence = None
        try:
            while not self._stop.is_set():
                with self._lock:
                    if time.monotonic() >= self._deadline:
                        raise RuntimeError("浏览器续租超时，收发测试已停止")
                _, angle = self._pose(device, generation, sequence)
                started = time.monotonic()
                self._handle = device.set_angles(angle.raw)
                stage = self._handle.wait(
                    timeout=configuration.device_config.shutdown_timeout_s
                )
                if stage is not CommandStage.ACKNOWLEDGED:
                    raise RuntimeError(f"角度命令未确认: {stage.value}")
                sequence = angle.meta.sequence
                with self._lock:
                    self._completed += 1
                # Late periods are dropped; there is no target backlog or burst.
                due = started + period
                while not self._stop.is_set():
                    now = time.monotonic()
                    with self._lock:
                        lease_remaining = self._deadline - now
                    if lease_remaining <= 0:
                        raise RuntimeError("浏览器续租超时，收发测试已停止")
                    remaining = due - now
                    if remaining <= 0:
                        break
                    self._stop.wait(min(remaining, lease_remaining))
        except Exception as error:  # noqa: BLE001 - worker reports and stops, never retries
            with self._lock:
                self._error = str(error)
        finally:
            # The next iteration checks freshness before each new command;
            # verify the final ACK as well when stopping between iterations.
            try:
                if (
                    sequence is not None
                    and self._handle is not None
                    and self._handle.done
                ):
                    self._pose(device, generation, sequence)
            except Exception as error:  # noqa: BLE001 - retain a truthful final result
                with self._lock:
                    self._error = self._error or str(error)
            with self._lock:
                self._running = False
                self._finished = time.monotonic()
