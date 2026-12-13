"""ROS acquisition timestamps with independent monotonic scheduling."""

from linkerbot_hand.runtime._clock import SystemClock
from rclpy.clock import JumpThreshold
from rclpy.duration import Duration


class CollectionClock(SystemClock):
    def __init__(self, clock, on_change=None):
        self._clock = clock
        self.revision = 0
        self._on_change = on_change
        self._jump = clock.create_jump_callback(
            JumpThreshold(
                min_forward=None,
                min_backward=Duration(nanoseconds=-1),
                on_clock_change=True,
            ),
            post_callback=self._changed,
        )

    def _changed(self, jump):
        self.revision += 1
        if self._on_change is not None:
            self._on_change()

    def time_ns(self):
        return self._clock.now().nanoseconds

    def time(self):
        return self.time_ns() / 1_000_000_000

    def close(self):
        self._jump.unregister()
