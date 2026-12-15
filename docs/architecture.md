# ROSMonitoring Architecture

ROSMonitoring keeps the original framework split:

- instrumentation: a YAML-driven generator creates monitor nodes and launch files;
- monitors observe topics and proxy services and actions in ROS1 or ROS2
- oracle: an optional external WebSocket service receives JSON events and returns verdicts.

The new generator is a normal Python package. Configuration parsing, validation,
event ordering, status aggregation, and file rendering are separated so they can
be tested without ROS installed.

## Event Shape

Generated monitors write and send one legacy-compatible JSON object per event.
Topic message fields are flattened next to `topic` and `time`:

```json
{
  "topic": "battery_status",
  "time": 1782469999.9,
  "data": "critical"
}
```

For services, requests and responses are explicit top-level keys:

```json
{
  "service": "set_led",
  "time": 1782469999.9,
  "request": {"data": true}
}
```

The generator keeps monitor id, interface name, direction, ordered flag, and
observed time internally for buffering and status reporting, but those wrapper
fields are not sent to legacy oracles.

## Action proxies

The generator embeds the ROS-specific proxy in the generated Python node.
ROS2 behavior follows Giacomo Paltrinieri's
[original extension](https://github.com/GiacomoPaltrinieri/ROSMonitoring/tree/ros2)
and [Paltrinieri and Ferrando, Section 3, Tables 1–3](https://arxiv.org/pdf/2611.22407#page=5).
The port uses this repository's ordering buffer, WebSocket client, verdict
topic and status dashboard.

### ROS1 actionlib

The client uses `<name>_mon` and the server keeps `<name>`. The monitor
relays actionlib's `goal`, `cancel`, `feedback`, `status` and `result`
topics. It records the actionlib ID string, suppresses duplicate status
observations and filters only new goals. A blocked goal produces an action
result with `GoalStatus.REJECTED` and the original ID. The monitor sends
client cancellations to the server before asking for the oracle verdict.

### ROS2 endpoints

A declaration such as `type: example_interfaces.action.Fibonacci` describes
the entire [ROS2 action protocol](https://design.ros2.org/articles/actions.html).
For a complete action, the generator derives all five endpoints under
`<name>/_action/`. For a partial monitor, use the same suffixes directly
in `topics` or `services`. In this table, `A` stands for the action type
in YAML, including the package and module.

| Endpoint suffix | YAML section | Explicit YAML type | ROS2 runtime type |
|---|---|---|---|
| `feedback` | `topics` | `A_FeedbackMessage` | `A.Impl.FeedbackMessage` |
| `status` | `topics` | `action_msgs.msg.GoalStatusArray` | `action_msgs.msg.GoalStatusArray` |
| `send_goal` | `services` | `A_SendGoal` | `A.Impl.SendGoalService` |
| `get_result` | `services` | `A_GetResult` | `A.Impl.GetResultService` |
| `cancel_goal` | `services` | `action_msgs.srv.CancelGoal` | `action_msgs.srv.CancelGoal` |

With neither `clients` nor `servers`, the complete action proxy exposes all
five endpoints under `<name>_mon/_action/`. When either list is present, the
proxy uses endpoint remapping instead. A selected client sends service
calls to `<name>/_action/<service>_mon`. A selected server publishes topics
to `<name>/_action/<topic>_mon`. The monitor forwards allowed traffic on the
original endpoints. [Remapping examples](../examples/README.md#remapping-ros2-action-endpoints)
show how to wire both sides.

### ROS2 lifecycle events

The monitor sends the same event to the JSONL log and the WebSocket oracle.
`action_name` identifies the configured action. Each observed service request
and reply gets its own event. The service callbacks await the server
asynchronously so a pending result leaves the executor free to handle other
goals and cancellations. One lock serializes WebSocket exchanges within the
monitor. A slow oracle can delay unrelated events. Each action has its own
callback group for feedback and status, so waiting for a cancellation on
one action leaves other actions and the ordering timer free to run.

Feedback uses a queue depth of 1,000. Status uses the standard ROS2
action status QoS profile. Rapid state changes may replace older snapshots
before delivery. The monitor records each snapshot it receives, including
repeated and empty arrays.

| `event_kind` | Where to read the payload | Goal identifiers |
|---|---|---|
| `start_action_request` | `request.goal` | `request.goal_id` |
| `start_action_response` | `response.accepted` | ID retained from submission |
| `feedback` | `feedback` | Message's `goal_id` |
| `status` | `status_list` | All IDs in this snapshot |
| `get_result_request` | `request` | `request.goal_id` |
| `get_result_response` | `response.status`, `response.result` | ID retained from the result query |
| `cancel_action_request` | `request.goal_info` | Selector containing a UUID and timestamp |
| `cancel_action_response` | `response.return_code`, `response.goals_canceling` | Original selector and IDs accepted for cancellation |

For a single goal, `goal_id` holds the ROS UUID message and `goal_id_key`
is `json.dumps(goal_id, sort_keys=True)`. Status snapshots and cancellation
replies include parallel lists `goal_ids` and `goal_id_keys`. Each `status`
event represents the entire array, including empty snapshots. Both
cancellation events carry the original selector in `cancel_goal_info`.
The selector can include a timestamp or a wildcard UUID, so use the
reply's `goal_ids` to see which goals the server agreed to cancel.
Repeated queries for a cached result can produce multiple result events.

### Goal tracking and enforcement

The proxy tracks accepted goals by UUID within an action. It adds a goal
after the server accepts it and the monitor permits the response. A
successful cancellation reply identifies the affected goals in
`goals_canceling`. The proxy removes those entries and also retires goals
when their result responses pass through. If a client never asks for a
result, an observed terminal goal expires when it disappears from a later
status snapshot. A partial monitor with neither result nor cancel service
keeps no per-goal state after the acceptance check.

In `log` mode, verdicts do not change traffic. With an oracle and `filter`,
the monitor applies [phase-specific responses](../README.md#ros2-action-filtering).
For example, denying the request to start a goal prevents execution.
Denying the acceptance reply instead requires requesting cancellation on
the server. A partial monitor can only request cancellation if it includes
the corresponding `cancel_goal` endpoint. For feedback and status violations
the proxy targets each distinct nonzero UUID in the message. A cancellation
attempt can fail.
The event log contains intercepted messages, so use the status log to tell
whether the monitor blocked an event or replaced the server's reply.

The server can publish a status before the proxy returns its acceptance
reply. Some clients ignore updates until they have a goal handle. The
proxy replays the latest status snapshot when the client requests the
result, or on its next periodic check for clients that only track status.
This keeps Ctrl+C cancellation available in the Humble CLI. The replay
creates no additional log or oracle event.

On ROS2 each proxy checks the availability of services with pending requests
every half second. Loss of a service releases the affected request. The
proxy writes `action_error` to the status log with the hexadecimal goal ID, returns
a rejection or an unknown result to the client and omits the missing reply
from the event trace. Actions can run indefinitely while their server stays
available. ROS1 can reject a goal when the goal topic has no listeners.
A connected listener alone cannot establish that the server is working.

Clients that use the original server directly bypass the goal check. The
proxy relays the server's shared feedback and status streams, which can
include those clients' goals. A cancel-all request retains its server-wide
scope. Route all clients through the proxy for a complete trace.

## Ordered topics, services and actions

Legacy `ordered: true` is still accepted. New configurations can use:

```yaml
ordering:
  enabled: true
  source: header_stamp
  max_delay_ms: 50
```

The generated monitor uses `header.stamp` when available, then `stamp`, then the
local observation time. All ordered topics, services and actions in one monitor share a
single source-time buffer, so the oracle/log sees one merged stream rather than
one stream per interface. This also reorders stamped events on a single topic,
which is useful when several publishers publish to the same topic.

`max_delay_ms` is the reorder window used before flushing events to the
oracle/log. A monitor with multiple ordered interfaces uses the largest
configured `max_delay_ms` as its global ordered window. A value of `0` flushes
immediately in source-time order among events already buffered.

For any filtered event that controls forwarding, propagation waits until
the event has been flushed and its oracle verdict is known.
If no later source timestamp arrives, the monitor flushes buffered events
through the waiting event when the global ordering window expires. A monitor
with action proxies also checks for expired entries every 50 ms so that a
final result can reach the log even if the action stays idle.

## Browser Status

Generated monitors append status events to JSONL. The standalone and
embedded dashboards use the same reader. It retains each monitor's latest
configuration and log path while limiting the recent status and event
lists to 200 rows each. Generated monitors record absolute event log paths.
To start the dashboard with the default status log, run the command in the
monitor's working directory.

```bash
python3 -m rosmonitoring.cli status --status-log ./rosmonitoring-status.jsonl
```

Then open `http://127.0.0.1:8765`.

## ROS Verdict Topic

Generated monitors also publish verdicts back into the ROS graph. The topic name
matches the legacy ROSMonitoring contract:

```text
/<monitor_id>/monitor_verdict
```

The topic carries `std_msgs/String` and contains the raw normalized oracle
verdict, for example `currently_true`, `currently_false`, `true`, `false`, or
`unknown`. ROS1 uses a latched publisher. ROS2 uses transient-local QoS so a
subscriber can still see the latest verdict after it starts.

For ROS2 configurations containing actions or individual action endpoints,
the generator also writes a `rosmonitoring_interfaces` package alongside
`monitor`. The monitor publishes
[warnings](../README.md#ros2-action-warnings) on `/<monitor_id>/monitor_error`
for violations selected by its `warning` level. Each `MonitorError` carries
the endpoint in `m_topic` or `m_service`, the event time in `m_time`, and
the payload as text in `m_content`. The oracle's optional `spec` field
supplies `m_property`. Status JSONL and the dashboard provide a separate
record of decisions and transport errors.
