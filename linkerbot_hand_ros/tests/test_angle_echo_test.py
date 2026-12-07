import threading
import time
from types import SimpleNamespace

import linkerbot_hand_ros.angle_echo_test as angle_echo_module
import pytest
from linkerbot_hand import (
    CommandStage,
    DataOrigin,
    DeviceConfig,
    PollingPlan,
)
from linkerbot_hand_ros.angle_echo_test import AngleEchoTest


class Device:
    def __init__(self):
        self.generation = 1
        self.sequence = 1
        self.values = (123, 124)
        self.sent = []
        self.plans = []
        self.valid = True
        self.fail = False
        self.update = True
        self.supported = True
        self.stale = False
        self.release = threading.Event()
        self.release.set()

    def get_capabilities(self):
        return SimpleNamespace(
            command=lambda _: SimpleNamespace(returns_current_state=self.supported)
        )

    def get_health(self):
        return SimpleNamespace(pending_commands=0)

    def get_snapshot(self):
        return SimpleNamespace(
            connection_generation=self.generation,
            angles=SimpleNamespace(
                raw=self.values,
                meta=SimpleNamespace(
                    valid=self.valid,
                    stale=self.stale,
                    within_declared_range=True,
                    connection_generation=self.generation,
                    sequence=self.sequence,
                    origin=DataOrigin.DEVICE_COMMAND_FEEDBACK,
                ),
            ),
        )

    def start_polling(self, plan):
        self.plans.append(plan)

    def set_angles(self, values):
        self.sent.append(values)

        def wait(timeout):
            assert self.release.wait(timeout)
            if self.update:
                self.sequence += 1
                self.values = tuple(x + 1 for x in self.values)
            return CommandStage.FAILED if self.fail else CommandStage.ACKNOWLEDGED

        return SimpleNamespace(wait=wait, done=True)


def configuration():
    return SimpleNamespace(
        polling_plan=PollingPlan(angles_hz=1000, force_hz=30),
        device_config=DeviceConfig(command_rate_hz=500),
    )


def wait_until(predicate):
    deadline = time.monotonic() + 1
    while not predicate():
        assert time.monotonic() < deadline
        time.sleep(0.001)


def test_echo_uses_latest_pose_and_preserves_polling():
    device = Device()
    worker = AngleEchoTest()
    config = configuration()
    worker.start(device, config)
    try:
        wait_until(lambda: len(device.sent) >= 4)
        worker.renew()
    finally:
        worker.stop()
    assert device.sent[:3] == [(123, 124), (124, 125), (125, 126)]
    assert not device.plans  # Preserve the existing ADAPTIVE query fallback.
    count = len(device.sent)
    time.sleep(0.01)
    assert len(device.sent) == count
    assert worker.status()["angle_echo_test.running"] == "false"


@pytest.mark.parametrize("angles_hz", [100, 1000])
def test_echo_producer_period_follows_angles_hz(monkeypatch, angles_hz):
    device = Device()
    worker = AngleEchoTest()
    config = configuration()
    config.polling_plan = PollingPlan(angles_hz=angles_hz)
    config.device_config = DeviceConfig(command_rate_hz=250)
    now = 1.0
    waits = []

    def wait(timeout):
        nonlocal now
        waits.append(timeout)
        now += timeout

    monkeypatch.setattr(
        angle_echo_module, "time", SimpleNamespace(monotonic=lambda: now)
    )
    worker._deadline = now + worker.LEASE_S
    worker._stop = SimpleNamespace(is_set=lambda: len(device.sent) >= 3, wait=wait)
    worker._run(device, config, device.generation)

    assert len(device.sent) == 3
    assert waits == pytest.approx([1 / angles_hz] * 2)
    assert not worker.status()["angle_echo_test.error"]


@pytest.mark.parametrize(
    "failure", ["fail", "no_update", "generation", "stale", "lease"]
)
def test_echo_failure_stops_and_heartbeat_cannot_restart(failure):
    device = Device()
    worker = AngleEchoTest()
    worker.start(device, configuration())
    try:
        if failure == "fail":
            device.fail = True
        elif failure == "no_update":
            device.update = False
        elif failure == "generation":
            device.generation += 1
        elif failure == "stale":
            device.stale = True
        else:
            with worker._lock:
                worker._deadline = time.monotonic() - 1
        wait_until(lambda: worker.status()["angle_echo_test.running"] == "false")
        count = len(device.sent)
        time.sleep(0.01)
        assert len(device.sent) == count
        with pytest.raises(RuntimeError):
            worker.renew()
        assert worker.status()["angle_echo_test.error"]
    finally:
        worker.stop()


def test_echo_rejects_unsupported_and_invalid_pose():
    device = Device()
    worker = AngleEchoTest()
    device.supported = False
    with pytest.raises(ValueError):
        worker.start(device, configuration())
    device.supported = True
    device.valid = False
    with pytest.raises(RuntimeError):
        worker.start(device, configuration())
    assert not device.sent


def test_echo_stopping_waits_for_the_single_submitted_command():
    device = Device()
    device.release.clear()
    worker = AngleEchoTest()
    worker.start(device, configuration())
    wait_until(lambda: len(device.sent) == 1)
    stopped = threading.Event()
    errors = []

    def stop():
        try:
            worker.stop()
        except RuntimeError as error:
            errors.append(error)
        finally:
            stopped.set()

    thread = threading.Thread(target=stop)
    thread.start()
    try:
        assert not stopped.wait(0.01)
        assert len(device.sent) == 1
    finally:
        device.release.set()
        thread.join(2.0)
    assert stopped.is_set() and not errors
    assert not worker.enabled
    assert len(device.sent) == 1


def test_low_rate_test_stops_at_lease_expiry_without_waiting_a_long_period():
    worker = AngleEchoTest()
    worker.LEASE_S = 0.02
    device = Device()
    config = configuration()
    config.polling_plan = PollingPlan(angles_hz=0.1)
    started = time.monotonic()
    worker.start(device, config)
    try:
        wait_until(lambda: worker.status()["angle_echo_test.running"] == "false")
        assert time.monotonic() - started < 0.5
        assert len(device.sent) == 1
        assert "续租超时" in worker.status()["angle_echo_test.error"]
    finally:
        worker.stop()
