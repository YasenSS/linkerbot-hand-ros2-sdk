"""ROS clock jumps cancel echo while scheduler waits stay monotonic."""

import threading
import time
from types import SimpleNamespace

from linkerbot_hand.runtime._clock import SystemClock
from linkerbot_hand_ros.collection_clock import CollectionClock


def test_clock_preserves_integer_timestamp_native_waits_and_releases_callback():
    callbacks = []
    released = []
    stopped = []

    def create(threshold, *, post_callback):
        callbacks.append(post_callback)
        return SimpleNamespace(unregister=lambda: released.append(True))

    source = SimpleNamespace(
        now=lambda: SimpleNamespace(nanoseconds=0), create_jump_callback=create
    )
    clock = CollectionClock(source, lambda: stopped.append(True))
    assert clock.time_ns() == 0  # simulation time zero is valid
    assert clock.monotonic is SystemClock.monotonic
    assert clock.wait is SystemClock.wait
    assert clock.monotonic() >= time.monotonic() - 1
    assert not clock.wait(threading.Event(), 0)
    callbacks[0](None)
    assert clock.revision == 1 and stopped == [True]
    clock.close()
    assert released == [True]
