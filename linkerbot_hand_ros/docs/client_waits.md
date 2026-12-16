# Client waiting

Waits establish driver readiness and observe protocol command results. The owning node must keep spinning.

## Readiness conditions

Readiness requires verified driver metadata, a fresh `get_state` response
reporting **active** from the specified driver, and that driver's command
subscription in the ROS graph. A recorder or another observer on the command
topic cannot make the client ready. Lifecycle transitions invalidate outstanding
state queries; queries refresh every 0.2 seconds, and evidence expires one
second after the request was sent, even if an old response arrives late. A dead
or unresponsive driver therefore cannot leave readiness cached indefinitely.
This is ROS graph identity, not authentication against a node impersonating the
same name. It also does not prove device health or mechanical safety. The driver
still validates lifecycle and device state when admitting each command.

`HandCommandClient` has its own callback group for metadata, command status and
wait timeouts. The node still needs to be spinning.

## Choose by caller context

| Caller | Supported waiting pattern |
| --- | --- |
| Async ROS callback, including SingleThreadedExecutor | `await wait_until_ready_async(...)`, `await wait_for_terminal_status_async(...)` |
| Synchronous ROS callback | Prefer a state machine or Future done callback; blocking waits require a MultiThreadedExecutor with at least one spare thread |
| Application thread outside executor callbacks | Synchronous waits while a separate thread spins the node |

The async methods return **rclpy Futures**, intended for ROS executor coroutines
or `add_done_callback`, not an independently running asyncio event loop. Do not
call `spin_until_future_complete` or nest executor spinning inside a callback.
Synchronous waiting inside a SingleThreadedExecutor callback prevents message
delivery until the wait times out. Even with multiple threads, blocking all
workers has the same effect.

## Async waiting example

For an occasional command from an async callback:

```python
async def send_target(self, target):
    if not await self.hand.wait_until_ready_async(2.0):
        return  # False means readiness timeout.
    publication = self.hand.set_percent_angles(target)
    status = await self.hand.wait_for_terminal_status_async(
        publication.user_sequence, 1.0
    )
    if status is None:
        self.get_logger().warning("No terminal status before timeout")
```

Keep high-rate control loops nonblocking: use `is_ready`, publish the latest
target and inspect `get_status` on subsequent ticks. Awaiting inside a mutually
exclusive callback still occupies that callback group, although it releases
the executor thread. Client reception is isolated from that group.

## Timeouts and destruction

Timeouts use elapsed wall time, including when ROS simulation time is paused.
Cancelling a returned Future cancels only that wait. Destroy the client before
destroying its node; pending waits then fail with `RuntimeError`. Neither a
timeout nor cancellation retracts a published command. A terminal SDK status
describes protocol progress, not mechanical target arrival.

Inspect the returned stage for failure or supersession; receiving a terminal status alone does not prove success.

[Back to overview](getting_started.md) · [简体中文](zh/client_waits.md)

## Selective clients

`HandCommandClient(node, root, command_semantics=("angles",))` selects only angle commands. With the default selection, raw command publishers are created after verified driver metadata arrives, and only for supported commands. A driver metadata update removes publishers for commands the driver no longer supports. The async wait timer is created on the first wait, so clients that only publish do not run an idle wait timer. The client reuses its subscriptions for status observers; callbacks run outside the cache lock and must stay short.

## Configuration service calls

`HandCommandClient` handles only angles, speeds, current limits, torque limits and
supported torque/mode commands. Configuration methods for accelerations, motion
times, limit compensation and gains are removed; use their `set_*` ROS services.
The driver exposes only supported services. Keep a service client for repeated calls:

```python
from rclpy.callback_groups import ReentrantCallbackGroup
from linkerbot_hand_msgs.srv import SetRawValues

config_group = ReentrantCallbackGroup()  # Retain with the owning node.
setter = node.create_client(
    SetRawValues,
    f"{driver_root}/set_accelerations",
    callback_group=config_group,
)
# Call while the node is spinning; raw_values must match the model's full array.
if setter.service_is_ready():
    future = setter.call_async(SetRawValues.Request(raw=list(raw_values)))
    # In a done callback, check future.result().accepted/error_code first.
    # A successful response supplies command_id, not CommandPublication.
```

Do not block an executor callback or nest spinning. If a final result is needed,
subscribe to `command/status` before submission and retain a bounded cache of recent
statuses: completion may arrive before the service response. Match `command_id`
from the accepted response (`client_id=0`), rather than the client's own user_sequence
waits. Dispatch is terminal when ACK is unsupported; ACK does not mean mechanical
arrival. Configuration calls do not implicitly save Flash.
