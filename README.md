# ROSMonitoring

ROSMonitoring is a runtime-verification framework for ROS applications. It
generates monitor nodes that observe the communication between ROS nodes,
serialize observed events as JSON, optionally ask an external oracle for a
verdict, and either log or filter the observed communication.

The generator supports **topics, services and actions in ROS1 and ROS2**.
You can combine them in one monitor, order events by source time and inspect
verdicts in ROS or the browser dashboard.

| Start here | What you'll do |
|---|---|
| [Installation](#installation) | Install the generator and its WebSocket dependencies |
| [ROS2 quick start](#quick-start-ros2-topic-and-service-monitor) | Generate and build a package with `colcon` |
| [ROS1 quick start](#quick-start-ros1-monitor) | Generate and build a Catkin package |
| [Action monitors](#action-monitors) | Configure an action proxy for either ROS version |
| [Fibonacci tutorial](examples/README.md#example-8-action-goal-filtering) | Run a client, server, oracle and monitor through acceptance, rejection and cancellation |
| [Clearpath action trace](examples/README.md#clearpath-nav2-and-moveit-interlock) | Replay the three properties from the paper with TL/Reelay |
| [Testing](#testing-and-experiments) | Run the regression and ROS integration suites |

The design remains formalism-agnostic. ROSMonitoring does not require a specific
logic or monitor synthesis tool. Any oracle that speaks the JSON-over-WebSocket
protocol described below can be used.

## Why Runtime Monitoring for ROS?

ROS nodes can run in different processes and on different machines.
ROSMonitoring observes their communication, records JSONL traces for offline
analysis and can ask an oracle to check a property during execution. A
monitor can block a message or service request, reject a new goal or ask
the server to cancel a running ROS2 action.

The ROS2 action support ports Giacomo Paltrinieri's
[ROSMonitoring extension](https://github.com/GiacomoPaltrinieri/ROSMonitoring/tree/ros2)
into this generator. Paltrinieri and Angelo Ferrando describe the action
endpoints, lifecycle events and filtering rules in
[ROSMonitoring in Action](https://arxiv.org/pdf/2611.22407), Section 3.

## Repository Layout

```text
.
├── src/rosmonitoring/        # importable generator/runtime support package
├── oracle/                   # trusted legacy oracle bundle: RML, TL, LamaConv
├── examples/                 # ROS1 and ROS2 YAML configurations
│   ├── README.md             # runnable tutorial catalog
│   ├── ros2_system/          # tiny ROS2 nodes used by examples
│   ├── tutorials/            # feature-focused monitor YAML files
│   ├── case_studies/         # larger reproducible ROS2 case studies
│   └── oracle_runs/          # JSONL traces for offline oracle checks
├── tests/                    # unit, regression, and ROS2 integration tests
├── docs/architecture.md      # architecture notes and event shape
├── docs/test_plan.md         # release-critical coverage matrix
├── pyproject.toml            # package metadata and dependencies
└── README.md
```

Generated ROS packages are written to the output directory selected by the user.
The ROS2 quick start produces an `ament_python` package at
`generated_ros2/src/monitor`.

For runnable examples beyond the quick-start path, see
[`examples/README.md`](examples/README.md). It includes small ROS2 application
nodes and tutorials for TL/Reelay, RML/Prolog, LamaConv, services, actions, ordering, and
the dashboard, plus a turtlesim + TL/Reelay case study.

## Main Concepts

**Instrumentation**

The generator creates monitor nodes and package files from YAML. It leaves
your original application launch files unchanged. Direct clients can use
the `_mon` proxy name. For ROS2 actions, you can also generate
[instrumented XML launch files](examples/README.md#remapping-ros2-action-endpoints)
that route individual services and topics through the monitor.

**Monitor**

A generated monitor is a ROS node. It can observe topics, proxy services and actions,
forward accepted events, and write JSONL logs. Monitors can be generated for ROS1
or ROS2.

**Oracle**

An oracle is an optional WebSocket server. The monitor sends a JSON event
per observation. With `action: filter`, the monitor uses each verdict to
decide how to handle that event. A negative verdict on a ROS2 action can
trigger a [different response at each lifecycle step](#ros2-action-filtering).

The `oracle/` directory is the trusted legacy ROSMonitoring oracle bundle and is
kept as-is. Generated monitors preserve the old event protocol so existing RML,
TL/Reelay, and LamaConv oracles can still be used.

**Offline Mode**

If a monitor has no `oracle` block, it records events without asking for
verdicts. The status log shows `verdict_raw: unknown` and the monitor allows
traffic through. Use `action: log` for offline monitoring. ROS2 actions
with `clients` or `servers` require an oracle to use `action: filter`.

**Online Mode**

Start the WebSocket oracle before starting the monitor. The monitor asks
for a verdict on each event. In `log` mode it records violations and passes
traffic through. In `filter` mode it applies the
[propagation rules](#propagation-semantics).

**If the connection fails or drops, monitoring continues in log-only mode.**
The monitor closes the connection after a communication failure or timeout
to avoid applying delayed verdicts to later events. Check the status log
for `oracle_error`. Restart the monitor after restoring the oracle to resume
filtering.

**Verdict Topic**

Every generated monitor also publishes the raw oracle verdict on the legacy ROS
topic:

```text
/<monitor_id>/monitor_verdict
```

The message type is `std_msgs/String`. This is separate from local JSONL logs
and the browser dashboard: ROS application nodes can subscribe to this topic and
react online. ROS1 uses a latched publisher, matching the old implementation.
ROS2 uses transient-local QoS so late subscribers can inspect the latest
verdict. Values are normalized strings such as `true`, `false`,
`currently_true`, `currently_false`, and `unknown`.

**Ordered Mode**

If `ordered: true` or `ordering.enabled: true` is set, the monitor buffers events
from all ordered topics, services and actions in that monitor into one source-time
stream. It uses `header.stamp` when available, then `stamp`, then the
observation time. The reorder window is the largest `max_delay_ms` among
ordered interfaces in that monitor. An event arriving after a later event
has already been logged cannot change the earlier log entries.

The monitor flushes buffered events as source time advances and on shutdown.
For an event that requires a filtering decision, the monitor flushes
through that event when the reorder window expires and waits for its own
verdict. Oracle processing and network time add to this delay.

## Installation

### Python Development Install

From the repository root, use Python 3.9 or newer. The generator and the
unit tests can run without ROS.

```bash
python3 -m pip install -e '.[dev]'
python3 -m rosmonitoring.cli --help
```

The `dev` extra installs the unit-test and WebSocket packages used by the test
harness. If you only need online monitor clients, this is enough:

```bash
python3 -m pip install -e '.[online]'
```

Generated monitors run independently of the generator. Install
`websocket-client` in the Python environment that runs the monitor for
online checks. The `dev` extra also includes `websockets` for the tutorial
oracle and tests.

### ROS2

The examples use ROS2 Humble on Ubuntu 22.04, `colcon`, `rclpy`, `std_msgs`
and the interface packages named in the YAML. The Fibonacci tutorial uses
`example_interfaces` and `action_msgs`. The integration tests also use
`geometry_msgs` and `action_tutorials_interfaces` to exercise two different
action classes with the same name.

For ROS2 actions and individual `/_action/` endpoints, the generator also
writes a `rosmonitoring_interfaces` package for [violation messages](#ros2-action-warnings).
Build both packages with `colcon build` from the generated workspace root
and run `source install/setup.bash` in each terminal using them. Building
only `monitor` skips generation of the message type.

Every terminal that builds, runs, or tests generated ROS2 monitors should source
ROS2 first:

```bash
source /opt/ros/humble/setup.bash
ros2 --help
colcon --help
```

### ROS1

Use Catkin, `rospy`, `std_msgs` and the interface packages named in the YAML.
Action proxies also require `actionlib_msgs`. You can generate the workspace
on a development machine and build it in ROS1 Noetic. The
[Docker smoke test](tests/ros1_docker_smoke.sh) exercises this runtime
without requiring a local ROS1 installation.

## Quick Start: ROS2 Topic and Service Monitor

From the repository root, validate the example configuration. It defines
the `battery_guard` monitor and expects a WebSocket oracle at
`ws://127.0.0.1:8080`. You can leave the oracle off for this first build
and run in log-only mode.

```bash
python3 -m rosmonitoring.cli validate examples/tutorials/ros2_topics_services_ordered.yaml
```

Generate a ROS2 package in a dedicated output directory. Regenerating
updates the `monitor` package and removes stale Python monitor files there.

```bash
python3 -m rosmonitoring.cli generate \
  examples/tutorials/ros2_topics_services_ordered.yaml \
  --ros-version ros2 \
  --output generated_ros2/src
```

Build it in a ROS2 workspace:

```bash
cd generated_ros2
colcon build
. install/setup.bash
ros2 launch monitor monitor.launch.py
```

To run the same monitor directly, stop the launch process first with
Ctrl+C and run the following command in that terminal.

```bash
ros2 run monitor battery_guard
```

In another ROS2 terminal, start in the repository root, publish a test
message and inspect the log.

```bash
ros2 topic pub --once /battery_status_mon std_msgs/msg/String "{data: ready}"
cat generated_ros2/logs/battery_guard.jsonl
```

For examples with an active oracle, try [topic filtering](#tutorial-1-topic-filtering),
[service filtering](#tutorial-2-service-filtering) or
[action goal filtering](examples/README.md#example-8-action-goal-filtering).

## Reproducible ROS2 Tutorials

The tutorials below use four roles:

- **oracle**: a WebSocket process that receives JSON events and returns verdicts;
- **monitor**: the generated ROSMonitoring node;
- **ROS system**: the application being monitored; in the tutorial this is
  simulated with `ros2 topic pub` or a tiny service server;
- **observer/client**: commands used to inspect what passed through the monitor.

The checked-in `oracle/` directory is the trusted legacy oracle bundle. The
tutorials use `examples/oracles/tutorial_oracle.py` so the legacy oracle files
remain unchanged.

### One-Time Setup

Clone the repository, then run this once from the repository root:

```bash
python3 -m pip install -e '.[dev]'
```

For every new terminal used in the tutorials, start from a clean ROS2
environment. Set `ROSMONITORING_HOME` to the path where you cloned this
repository:

```bash
export ROSMONITORING_HOME=/path/to/ROSMonitoring
unset COLCON_PREFIX_PATH AMENT_PREFIX_PATH CMAKE_PREFIX_PATH PYTHONPATH
source /opt/ros/humble/setup.bash
cd "$ROSMONITORING_HOME"
```

Do not build a tutorial workspace from a terminal where another generated
workspace, such as `generated_ros2/install`, is already sourced. Otherwise
`colcon` may record that overlay in the new workspace.

The `PYTHONPATH` reset is intentional. Generated tutorial workspaces all contain
a Python package named `monitor`; leaving an older generated workspace in
`PYTHONPATH` can make `ros2 run monitor <executable>` find the right executable
wrapper but load stale Python entry-point metadata.

Stop each tutorial's processes with Ctrl+C before starting the next one.
They reuse oracle port `8080` and dashboard port `8765`.

### Tutorial 1: Topic Filtering

This tutorial monitors a topic named `/chatter`.

Flow:

```text
ROS system publishes /chatter_mon
        |
        v
monitor chatter_guard asks oracle
        |
        v
accepted messages are republished on /chatter
```

The tutorial monitor is configured in
`examples/tutorials/tutorial_topic.yaml`. Because the topic has a `publishers`
entry, the monitor intercepts publisher-side traffic:

- the ROS system must publish to `/chatter_mon`;
- the monitor republishes accepted messages to `/chatter`;
- the oracle rejects messages whose `data` is `drop`.

#### Terminal A: Start the Oracle

```bash
export ROSMONITORING_HOME=/path/to/ROSMonitoring
unset COLCON_PREFIX_PATH AMENT_PREFIX_PATH CMAKE_PREFIX_PATH PYTHONPATH
source /opt/ros/humble/setup.bash
cd "$ROSMONITORING_HOME"

rm -rf tutorial_ws/logs
mkdir -p tutorial_ws/logs
python3 examples/oracles/tutorial_oracle.py --port 8080 --log ./tutorial_ws/logs/oracle.jsonl
```

Leave this terminal running.

#### Terminal B: Generate, Build, and Run the Monitor

```bash
export ROSMONITORING_HOME=/path/to/ROSMonitoring
unset COLCON_PREFIX_PATH AMENT_PREFIX_PATH CMAKE_PREFIX_PATH PYTHONPATH
source /opt/ros/humble/setup.bash
cd "$ROSMONITORING_HOME"

python3 -m rosmonitoring.cli validate examples/tutorials/tutorial_topic.yaml
python3 -m rosmonitoring.cli generate examples/tutorials/tutorial_topic.yaml --ros-version ros2 --output tutorial_ws/src

cd tutorial_ws
rm -rf build install log
colcon build
. install/setup.bash
ros2 pkg executables monitor
ros2 run monitor chatter_guard -- --dashboard
```

Expected executable list:

```text
monitor chatter_guard
```

Leave this terminal running. It now runs both the monitor and the dashboard.
Open the dashboard at:

```text
http://127.0.0.1:8765
```

If port `8765` is already in use, choose another one:

```bash
ros2 run monitor chatter_guard -- --dashboard --dashboard-port 8766
```

#### Terminal C: Observe the Final Topic

```bash
export ROSMONITORING_HOME=/path/to/ROSMonitoring
unset COLCON_PREFIX_PATH AMENT_PREFIX_PATH CMAKE_PREFIX_PATH PYTHONPATH
source /opt/ros/humble/setup.bash
cd "$ROSMONITORING_HOME/tutorial_ws"
. install/setup.bash

ros2 topic echo /chatter std_msgs/msg/String
```

Leave this terminal running. It prints only messages accepted by the monitor.

#### Terminal D: Simulate the Monitored ROS System

Publish an accepted message:

```bash
export ROSMONITORING_HOME=/path/to/ROSMonitoring
unset COLCON_PREFIX_PATH AMENT_PREFIX_PATH CMAKE_PREFIX_PATH PYTHONPATH
source /opt/ros/humble/setup.bash
cd "$ROSMONITORING_HOME/tutorial_ws"
. install/setup.bash

ros2 topic pub --once /chatter_mon std_msgs/msg/String "{data: hello}"
```

Expected result in Terminal C:

```text
data: hello
```

Publish a rejected message:

```bash
ros2 topic pub --once /chatter_mon std_msgs/msg/String "{data: drop}"
```

Expected result: Terminal C does not print `drop`.

#### Inspect Topic Logs

Stop the monitor with `Ctrl+C`, then inspect logs from the repository root:

```bash
cd "$ROSMONITORING_HOME"
cat tutorial_ws/logs/chatter_guard.jsonl
cat tutorial_ws/logs/oracle.jsonl
cat tutorial_ws/logs/status.jsonl
```

Expected behavior:

- `chatter_guard.jsonl` contains both `hello` and `drop`, because both were
  observed;
- `oracle.jsonl` contains verdict `currently_true` for `hello` and
  `currently_false` for `drop`;
- `status.jsonl` records the monitor events and the violation.

### Tutorial 2: Service Filtering

This tutorial monitors a service named `/add_two_ints`.

Flow:

```text
client calls /add_two_ints_mon
        |
        v
monitor add_two_ints_guard asks oracle
        |
        v
accepted requests are forwarded to real /add_two_ints server
```

The tutorial monitor is configured in
`examples/tutorials/tutorial_service.yaml`. The oracle rejects requests where
`a < 0`.

#### Terminal A: Start the Oracle

```bash
export ROSMONITORING_HOME=/path/to/ROSMonitoring
unset COLCON_PREFIX_PATH AMENT_PREFIX_PATH CMAKE_PREFIX_PATH PYTHONPATH
source /opt/ros/humble/setup.bash
cd "$ROSMONITORING_HOME"

rm -rf tutorial_service_ws/logs
mkdir -p tutorial_service_ws/logs
python3 examples/oracles/tutorial_oracle.py --port 8080 --log ./tutorial_service_ws/logs/oracle.jsonl
```

Leave this terminal running.

#### Terminal B: Start the Real ROS Service

This is the ROS system being monitored:

```bash
export ROSMONITORING_HOME=/path/to/ROSMonitoring
unset COLCON_PREFIX_PATH AMENT_PREFIX_PATH CMAKE_PREFIX_PATH PYTHONPATH
source /opt/ros/humble/setup.bash
cd "$ROSMONITORING_HOME"

python3 examples/ros2_system/add_two_ints_server.py
```

Leave this terminal running. It serves `/add_two_ints`.

#### Terminal C: Generate, Build, and Run the Monitor

```bash
export ROSMONITORING_HOME=/path/to/ROSMonitoring
unset COLCON_PREFIX_PATH AMENT_PREFIX_PATH CMAKE_PREFIX_PATH PYTHONPATH
source /opt/ros/humble/setup.bash
cd "$ROSMONITORING_HOME"

python3 -m rosmonitoring.cli validate examples/tutorials/tutorial_service.yaml
python3 -m rosmonitoring.cli generate examples/tutorials/tutorial_service.yaml --ros-version ros2 --output tutorial_service_ws/src

cd tutorial_service_ws
rm -rf build install log
colcon build
. install/setup.bash
ros2 pkg executables monitor
ros2 run monitor add_two_ints_guard -- --dashboard
```

Expected executable list:

```text
monitor add_two_ints_guard
```

Leave this terminal running. It now runs both the monitor and the dashboard.
Open the dashboard at:

```text
http://127.0.0.1:8765
```

#### Terminal D: Call the Monitored Service

Accepted request:

```bash
export ROSMONITORING_HOME=/path/to/ROSMonitoring
unset COLCON_PREFIX_PATH AMENT_PREFIX_PATH CMAKE_PREFIX_PATH PYTHONPATH
source /opt/ros/humble/setup.bash
cd "$ROSMONITORING_HOME/tutorial_service_ws"
. install/setup.bash

ros2 service call /add_two_ints_mon example_interfaces/srv/AddTwoInts "{a: 2, b: 3}"
```

Expected response:

```text
sum=5
```

Rejected request:

```bash
ros2 service call /add_two_ints_mon example_interfaces/srv/AddTwoInts "{a: -1, b: 7}"
```

Expected response is the default service response, typically:

```text
sum=0
```

The real service server in Terminal B should not print a served request for
`-1 + 7`.

#### Inspect Service Logs

Stop the monitor with `Ctrl+C`, then inspect logs from the repository root:

```bash
cd "$ROSMONITORING_HOME"
cat tutorial_service_ws/logs/add_two_ints_guard.jsonl
cat tutorial_service_ws/logs/oracle.jsonl
cat tutorial_service_ws/logs/status.jsonl
```

Expected behavior:

- `add_two_ints_guard.jsonl` contains both service requests;
- `oracle.jsonl` contains verdict `currently_true` for `{a: 2, b: 3}` and
  `currently_false` for `{a: -1, b: 7}`;
- the real service server only handles the accepted request.

### Tutorial 3: Ordered Topic Logging

Ordered monitoring matters when a property depends on publication/source order
rather than receive order. The first example logs one `geometry_msgs/PoseStamped`
topic by `header.stamp`.

Use one terminal for the monitor:

```bash
export ROSMONITORING_HOME=/path/to/ROSMonitoring
unset COLCON_PREFIX_PATH AMENT_PREFIX_PATH CMAKE_PREFIX_PATH PYTHONPATH
source /opt/ros/humble/setup.bash
cd "$ROSMONITORING_HOME"

python3 -m rosmonitoring.cli validate examples/tutorials/ordered_pose_log.yaml
python3 -m rosmonitoring.cli generate examples/tutorials/ordered_pose_log.yaml --ros-version ros2 --output tutorial_ordered_ws/src
cd tutorial_ordered_ws
rm -rf build install log
colcon build
. install/setup.bash
ros2 run monitor ordered_pose_log
```

In a second terminal, publish a later source timestamp first and an earlier
source timestamp second:

```bash
export ROSMONITORING_HOME=/path/to/ROSMonitoring
unset COLCON_PREFIX_PATH AMENT_PREFIX_PATH CMAKE_PREFIX_PATH PYTHONPATH
source /opt/ros/humble/setup.bash
cd "$ROSMONITORING_HOME/tutorial_ordered_ws"
. install/setup.bash

ros2 topic pub --once /ordered_pose geometry_msgs/msg/PoseStamped \
  "{header: {stamp: {sec: 20, nanosec: 0}, frame_id: later}, pose: {orientation: {w: 1.0}}}"

ros2 topic pub --once /ordered_pose geometry_msgs/msg/PoseStamped \
  "{header: {stamp: {sec: 10, nanosec: 0}, frame_id: earlier}, pose: {orientation: {w: 1.0}}}"
```

Stop the monitor with `Ctrl+C`, then inspect:

```bash
cd "$ROSMONITORING_HOME"
cat tutorial_ordered_ws/logs/ordered_pose_log.jsonl
```

The event with `sec: 10` should appear before the event with `sec: 20`.

Topics, services and actions with `ordering.enabled: true` in the same
monitor share a single source-time stream. This example publishes
`/ordered_alpha` with stamp `20`, then `/ordered_beta` with stamp `10`; the log
records `/ordered_beta` first:

```bash
export ROSMONITORING_HOME=/path/to/ROSMonitoring
unset COLCON_PREFIX_PATH AMENT_PREFIX_PATH CMAKE_PREFIX_PATH PYTHONPATH
source /opt/ros/humble/setup.bash
cd "$ROSMONITORING_HOME"

python3 -m rosmonitoring.cli validate examples/tutorials/global_ordered_topics.yaml
python3 -m rosmonitoring.cli generate examples/tutorials/global_ordered_topics.yaml --ros-version ros2 --output tutorial_global_ordered_ws/src
cd tutorial_global_ordered_ws
rm -rf build install log
colcon build
. install/setup.bash
ros2 run monitor global_ordered_pose_log
```

In a second terminal:

```bash
export ROSMONITORING_HOME=/path/to/ROSMonitoring
unset COLCON_PREFIX_PATH AMENT_PREFIX_PATH CMAKE_PREFIX_PATH PYTHONPATH
source /opt/ros/humble/setup.bash
cd "$ROSMONITORING_HOME/tutorial_global_ordered_ws"
. install/setup.bash
python3 ../examples/ros2_system/ordered_multi_publisher.py
```

Stop the monitor and inspect:

```bash
cd "$ROSMONITORING_HOME"
cat tutorial_global_ordered_ws/logs/global_ordered_pose_log.jsonl
```

The first two rows should be `ordered_beta` at time `10.0`, then
`ordered_alpha` at time `20.0`.

### Browser Dashboard

The preferred tutorial command starts the dashboard inside the monitor process:

```bash
ros2 run monitor chatter_guard -- --dashboard
```

Available dashboard flags:

```bash
--dashboard
--dashboard-host 127.0.0.1
--dashboard-port 8765
--fresh-session
--session-id demo-1
```

You can also enable it without editing the command:

```bash
ROSMONITORING_DASHBOARD=1 ros2 run monitor chatter_guard
```

For a generated package with multiple monitors, launch all monitors and enable
the dashboard on one of them:

```bash
ros2 launch monitor monitor.launch.py dashboard:=true fresh_session:=true
```

The default `dashboard_monitor:=first` starts HTTP in the first generated
monitor. To choose a specific monitor:

```bash
ros2 launch monitor monitor.launch.py dashboard:=true dashboard_monitor:=my_monitor_id
```

The dashboard reads the shared status log, so the **All monitors** view shows
events from every launched monitor. Use the monitor selector to inspect one
monitor at a time.

Use a fresh session when you do not want the dashboard to show events from a
previous run:

```bash
export ROSMONITORING_FRESH_SESSION=1
export ROSMONITORING_SESSION_ID="$(date +%Y%m%d-%H%M%S)"
ros2 run monitor chatter_guard -- --dashboard
```

`ROSMONITORING_FRESH_SESSION=1` clears the generated monitor's event log and
clears the shared status log once for the exported `ROSMONITORING_SESSION_ID`.
Use one ID across monitors in a run and a new ID for each new run.
Reusing the previous ID keeps earlier status entries, including violations,
even when the individual event log starts empty.

To inspect an existing status log without starting a monitor, use the
standalone dashboard. This example opens the topic tutorial logs.

```bash
cd "$ROSMONITORING_HOME/tutorial_ws"
python3 -m rosmonitoring.cli status --status-log logs/status.jsonl
```

The dashboard is interactive and refreshes automatically. It includes:

- overview cards for active monitors, observed events, and violations;
- an all-monitors view plus a selector for one monitor at a time;
- statistics for selected events, verdicts, interfaces, and event rates;
- browser-side plots for events by monitor, events by interface, verdict mix,
  and event timing;
- a sequence diagram tab that updates with the dashboard data. With **All
  monitors** selected it shows the observed sequence across all launched
  monitors; selecting one monitor focuses the diagram on only that monitor's
  observed events;
- configured interface details, including remapped names, action, type, and
  ordering;
- recent observed event payloads from the monitor JSONL log;
- recent status timeline entries, including oracle errors and verdicts;
- raw JSON for debugging and copying into tests;
- text filtering across interfaces, verdicts, payloads, and status entries.

The generated monitor also exposes JSON endpoints:

```text
/api/status
/api/dashboard
```

## Quick Start: ROS1 Monitor

To run a complete ROS1 check with Docker, use the following command from
the repository root. It builds a Catkin package and starts a ROS master,
monitor, service and action server in a disposable Noetic container.

```bash
tests/ros1_docker_smoke.sh
```

For a local action monitor, the example below uses the `TestAction` interface
from `actionlib`. Generate the package from the repository root using the
Python environment where you installed the generator.

```bash
mkdir -p generated_ros1/src
cat > generated_ros1/action.yaml <<'YAML'
ros_version: ros1
monitors:
  - monitor:
      id: test_action_log
      log: ./logs/test_action.jsonl
      actions:
        - name: test_action
          type: actionlib.msg.TestAction
          action: log
YAML
python3 -m rosmonitoring.cli validate generated_ros1/action.yaml
python3 -m rosmonitoring.cli generate generated_ros1/action.yaml --output generated_ros1/src
```

In a ROS1 terminal, build and launch the monitor.

```bash
source /opt/ros/noetic/setup.bash
cd generated_ros1
catkin_make
source devel/setup.bash
roslaunch monitor run_test_action_log.launch
```

Keep the action server on `/test_action` and point its clients at
`/test_action_mon`. The monitor needs a separate server and client to
produce a trace. The Docker smoke test provides both. The older
[`ros1_legacy_compatible.yaml`](examples/tutorials/ros1_legacy_compatible.yaml)
uses a project-specific `service_eg` package that you must supply separately.

## YAML Configuration

Minimal offline topic monitor:

```yaml
ros_version: ros2
monitors:
  - monitor:
      id: offline_text_log
      log: ./logs/offline_text_log.jsonl
      topics:
        - name: chatter
          type: std_msgs.msg.String
          action: log
```

Online filtering topic monitor:

```yaml
monitors:
  - monitor:
      id: chatter_guard
      log: ./logs/chatter_guard.jsonl
      oracle:
        url: 127.0.0.1
        port: 8080
        action: nothing
      topics:
        - name: chatter
          type: std_msgs.msg.String
          action: filter
          publishers:
            - talker
```

The monitor subscribes to `/chatter_mon` and republishes accepted messages to
`/chatter`. The application publisher must publish to the remapped topic.

Service monitor:

```yaml
monitors:
  - monitor:
      id: add_two_ints_guard
      log: ./logs/add_two_ints_guard.jsonl
      oracle:
        url: 127.0.0.1
        port: 8080
        action: nothing
      services:
        - name: add_two_ints
          type: example_interfaces.srv.AddTwoInts
          action: filter
```

The monitor serves `/add_two_ints_mon` and forwards accepted requests to
`/add_two_ints`.

Ordered monitor:

```yaml
monitors:
  - monitor:
      id: ordered_pose_guard
      log: ./logs/ordered_pose_guard.jsonl
      topics:
        - name: pose_a
          type: geometry_msgs.msg.PoseStamped
          action: log
          ordering:
            enabled: true
            source: header_stamp
            max_delay_ms: 100
        - name: pose_b
          type: geometry_msgs.msg.PoseStamped
          action: log
          ordering:
            enabled: true
            source: header_stamp
            max_delay_ms: 100
```

Legacy syntax remains supported:

```yaml
ordered: true
```

## Configuration Reference

Top-level fields:

- `ros_version` selects `ros1` or `ros2`. The CLI flag overrides this field.
  Generation defaults to ROS2 when both are omitted.
- `path`: optional legacy workspace path field.
- `nodes` describes application nodes for optional launch-file remapping.
- `monitors`: required list of monitor definitions.

Monitor fields:

- `id`: required Python identifier. Also used as the generated executable name.
- `log`: required JSONL event log path.
- `silent`: optional boolean; default `false`.
- `warning`: optional integer; default `1`.
- `oracle`: optional; absence means offline mode.
- `status`: optional status JSONL settings.
- `topics`: optional list of topic interfaces.
- `services`: optional list of service interfaces.
- `actions` lists the action interfaces to proxy.

Each monitor needs at least one topic, service or action. Give monitors
unique IDs and list each action name only once per monitor. The generator
treats `run` and `/run` as the same endpoint. The monitoring policy defaults to `log`.

- `name`: required ROS interface name, with or without a leading `/`.
- `type`: required Python import path such as `std_msgs.msg.String`.
- `action`: `log` or `filter`.
- `ordered`: optional legacy boolean.
- `ordering`: optional structured ordering settings.

Only topics use `publishers` or `subscribers` to select the side to
intercept. A topic with neither list is passive. To enforce a topic filter,
select a side and remap the corresponding application nodes.

### Action monitors

Use an `actions` list alone or alongside `topics` and `services`. Each
entry's `action` field selects the monitoring policy. For ROS2, use the
Python action class from the interface package.

```yaml
ros_version: ros2
monitors:
  - monitor:
      id: fibonacci_guard
      log: ./logs/fibonacci_guard.jsonl
      oracle: {url: 127.0.0.1, port: 8080}
      actions:
        - name: fibonacci
          type: example_interfaces.action.Fibonacci
          action: filter
```

With this configuration, point clients at `/fibonacci_mon` and keep the
server on `/fibonacci`.
The [runnable tutorial](examples/README.md#example-8-action-goal-filtering)
shows accepted, rejected and canceled goals.

| ROS version | YAML `type` | Server | Client target |
|---|---|---|---|
| ROS1 | `actionlib.msg.TestAction` | `/test_action` | `/test_action_mon` |
| ROS2 | `example_interfaces.action.Fibonacci` | `/fibonacci` | `/fibonacci_mon` |

**Choose one routing method per ROS2 action.**

- **Whole action proxy.** Omit both `clients` and `servers` as shown above.
  The client uses `<name>_mon` for all five endpoints. This works with
  `ros2 action send_goal` and requires no launch-file changes.
- **Endpoint remapping.** Set `clients` or `servers` to lists of node names
  declared under `nodes`. Keep the original action name in the application.
  The generated launch copy remaps the three service calls for selected
  clients and the two topic publications for selected servers. The suffix
  goes on the endpoint, e.g. `/fibonacci/_action/send_goal_mon`.

To select only part of an action, list its individual `/_action/` topics
and services instead of declaring the complete action. The monitor still
recognizes the lifecycle step. See [remapping and partial monitoring](examples/README.md#remapping-ros2-action-endpoints)
for YAML examples and the [endpoint type table](docs/architecture.md#ros2-endpoints).

Route every client through the proxy for complete goal checking. Direct
calls to the original server bypass the goal check, but shared feedback
and status messages can still include those goals. A request to cancel
all goals still applies across the original server.

### Ordering and status

Ordering fields:

- `enabled`: boolean.
- `source`: currently documented as `header_stamp`; the implementation falls
  back through `header.stamp`, `stamp`, then observation time.
- `max_delay_ms` sets the reorder window in whole milliseconds, starting at zero. Ordered interfaces in the
  same monitor share one global buffer; the monitor uses the largest configured
  `max_delay_ms` across those interfaces.

Status fields:

- `enabled`: boolean; default `true`.
- `log`: JSONL status log path; default `rosmonitoring-status.jsonl`.

## Event Format

Generated monitors write JSON Lines using the legacy ROSMonitoring event shape.
The same shape is sent to the oracle over WebSocket.

Topic event:

```json
{
  "topic": "chatter",
  "time": 1782458598.685226,
  "data": "hello"
}
```

Service request event:

```json
{
  "service": "add_two_ints",
  "time": 1782458599.132891,
  "request": {"a": 2, "b": 3}
}
```

Service response event:

```json
{
  "service": "add_two_ints",
  "time": 1782458599.144110,
  "response": {"sum": 5}
}
```

### ROS2 action events

The monitor adds `event_kind` and `action_name` to the topic or service
event. Names retain the leading slash if the YAML supplied one. The
following three rows are excerpts from a Fibonacci trace with intervening
events and the serialized `goal_id_key` omitted for readability.

```jsonl
{"time":1.0,"service":"fibonacci/_action/send_goal","event_kind":"start_action_request","action_name":"fibonacci","goal_id":{"uuid":[1,2,3,4,5,6,7,8,9,10,11,12,13,14,15,16]},"request":{"goal":{"order":4},"goal_id":{"uuid":[1,2,3,4,5,6,7,8,9,10,11,12,13,14,15,16]}}}
{"time":1.1,"topic":"fibonacci/_action/feedback","event_kind":"feedback","action_name":"fibonacci","goal_id":{"uuid":[1,2,3,4,5,6,7,8,9,10,11,12,13,14,15,16]},"feedback":{"sequence":[0,1,1]}}
{"time":1.2,"service":"fibonacci/_action/get_result","event_kind":"get_result_response","action_name":"fibonacci","goal_id":{"uuid":[1,2,3,4,5,6,7,8,9,10,11,12,13,14,15,16]},"response":{"status":4,"result":{"sequence":[0,1,1,2]}}}
```

For a single goal, `goal_id.uuid` is a list of 16 bytes. The event also
includes a serialized `goal_id_key` for lookup. A status message can report
multiple goals in `status_list`. Its event includes `goal_ids` and
`goal_id_keys`. The same lists on a cancellation response identify goals
that the server agreed to cancel. See the [event reference](docs/architecture.md#ros2-lifecycle-events)
for every phase and payload.

The event log contains observed traffic. Use the status log for the
monitor's decision and oracle verdict. A monitor allowing submission and
a server accepting a goal are separate decisions.

### ROS1 action events

ROS1 uses the configured `action` name, the actionlib `goal_id` string
and one of `goal`, `feedback`, `status`, `cancel` or `result`. A result
includes the numeric `goal_status`.

For stamped messages, `time` is the source timestamp used by ordered monitoring.
Otherwise it is the monitor observation time. Generated monitors keep additional
monitor metadata internally for status reporting, but it is not sent to legacy
oracles.

## Oracle Protocol

The oracle is a WebSocket server. The monitor sends one JSON event as a text
message. The oracle replies with either:

```json
{"verdict": true}
```

or:

```json
{"verdict": false}
```

The monitor also accepts textual verdicts such as `false`, `violation`, and
`violated` as negative verdicts. Legacy oracle verdicts such as
`currently_true`, `currently_false`, and `unknown` are also accepted; only
`false`, `currently_false`, `violation`, and `violated` are treated as negative.
The raw oracle verdict is preserved in status entries as `verdict_raw`, so
`false` and `currently_false` remain distinguishable in logs and the dashboard.
Set `warning: 1` to report both `currently_false` and
`false`, `warning: 2` to report final-style negative verdicts such as
`false`, or `warning: 0` to suppress warnings.

The legacy terminal-verdict behavior is also preserved. Verdicts `true` and
`false` are definitive. A passive monitor that only observes/logs can stop after
one of these verdicts to save resources. A monitor that sits in the communication
path, for example a remapped filtering topic, proxy service or action, records the
terminal verdict but keeps running; stopping it would break the ROS application
path it is protecting.

Example oracle:

```python
import asyncio
import json
import websockets


async def handler(websocket):
    async for message in websocket:
        event = json.loads(message)
        verdict = "currently_true"
        if event.get("topic") == "chatter" and event.get("data") == "drop":
            verdict = "currently_false"
        if (
            event.get("event_kind") == "start_action_request"
            and event.get("action_name", "").lstrip("/") == "fibonacci"
            and event["request"]["goal"]["order"] > 20
        ):
            verdict = "currently_false"
        await websocket.send(json.dumps({"verdict": verdict}))


async def main():
    async with websockets.serve(handler, "127.0.0.1", 8080):
        await asyncio.Future()


asyncio.run(main())
```

## Propagation Semantics

For topics:

- non-intercepting monitor: subscribe to the original topic and log/check;
- intercepted publisher-side topic: subscribe to `<topic>_mon`, publish accepted
  messages to `<topic>`;
- intercepted subscriber-side topic: subscribe to `<topic>`, publish accepted
  messages to `<topic>_mon`.

For ordinary services:

- serve `<service>_mon`;
- send request events to the oracle/log;
- if accepted, call the original `<service>`;
- send response events to the oracle/log;
- return the original response to the client.

**ROS1 actions** use goal filtering. A blocked goal produces a
`GoalStatus.REJECTED` result. The proxy forwards cancellations before
asking the oracle for a verdict, and passes through feedback, status and
results.

### ROS2 action filtering

In `filter` mode the monitor checks both sides of each forwarded action
service call. It also checks each feedback and status message. The table
summarizes how a negative verdict affects the server and client. These
rules follow [Paltrinieri and Ferrando, Table 3](https://arxiv.org/pdf/2611.22407#page=7).

| Violating `event_kind` | Server interaction | Client receives |
|---|---|---|
| `start_action_request` | Skip goal submission | `accepted: false` |
| `start_action_response` | Request cancellation if the server accepted the goal | `accepted: false` |
| `feedback` | Request cancellation for that goal | No violating feedback message |
| `status` | Request cancellation for the affected goals | No violating status message |
| `get_result_request` | Skip the query and leave execution unchanged | A default result with `STATUS_UNKNOWN` |
| `get_result_response` | Discard the server's reply | A default result with `STATUS_ABORTED` |
| `cancel_action_request` | Skip the cancellation | `ERROR_REJECTED` |
| `cancel_action_response` | Retry the cancellation with the original selector | `ERROR_REJECTED` |

**Cancellation is a request.** The server can decline it or finish first.
A client receiving a rejection after server acceptance cannot assume the
goal has stopped. Similarly, a filtered result describes what the monitor
returned to the client and may differ from the actual outcome. Manually
configured endpoints need the corresponding `cancel_goal` service for
monitor-initiated cancellation.

The monitor can suppress messages only on topics routed through it.
With `clients` alone it observes the original feedback and status topics
passively. A negative verdict can still trigger a cancellation request,
including for goals from other clients listed in a shared status message.

If a ROS2 action service disappears while a request is pending, the client
can receive an unknown result status or a rejection. Check the status log
for `action_error` and the affected `goal_id`. The monitor allows long
actions to run without a fixed deadline. A server that stays discoverable
but stops replying can still leave the client waiting. On ROS1, a connected
subscriber to the goal topic alone does not establish server health.

The [online mode](#main-concepts) section describes how the monitor falls
back to log-only operation when it loses contact with the oracle.

## Runtime Verdict Topic

Generated monitors preserve the old ROSMonitoring verdict publication contract.
After each handled event, the monitor publishes the raw normalized verdict to:

```text
/<monitor_id>/monitor_verdict
```

The topic type is `std_msgs/String`. For example:

```bash
ros2 topic echo --qos-durability transient_local /chatter_guard/monitor_verdict std_msgs/msg/String
```

For ROS1:

```bash
rostopic echo /chatter_guard/monitor_verdict
```

This topic is the ROS-facing integration point for application nodes that need
to react to monitor verdicts. JSONL event logs and status logs are still written
for diagnostics and dashboard inspection, but they are not the only output of a
monitor. ROS1 verdict publishers are latched. ROS2 verdict publishers use
transient-local QoS with depth `1000`.

### ROS2 action warnings

ROS2 action monitors also publish `rosmonitoring_interfaces/msg/MonitorError`
on `/<monitor_id>/monitor_error` when a verdict meets the configured
`warning` level. With the default `warning: 1`, the Fibonacci example
reports the blocked order of 21. Start the subscriber before sending the
goal, in a terminal where you have sourced the generated workspace.

```bash
ros2 topic echo --full-length /fibonacci_guard/monitor_error rosmonitoring_interfaces/msg/MonitorError
```

Running a generated Python file directly without the built message package
still supports logging, filtering and the verdict topic. The typed warning
topic requires the built and sourced `rosmonitoring_interfaces` package.

## Status Dashboard

Start the dashboard in the monitor's working directory. This example uses
the default status file. Pass the configured `status.log` path if you changed it.

```bash
python3 -m rosmonitoring.cli status --status-log ./rosmonitoring-status.jsonl
```

Open:

```text
http://127.0.0.1:8765
```

The dashboard reports monitor status, event counts, violation counts, observed
interfaces, per-monitor statistics, plots, recent payloads, verdict timelines,
and a live sequence diagram.

## Testing and Experiments

For the full release-critical coverage matrix and the recommended hardening
workflow, see [`docs/test_plan.md`](docs/test_plan.md).

From the repository root, run the regression suite without ROS integration
tests. The dashboard JavaScript test uses Node.js and the README shell
syntax check uses Bash. Pytest reports a skip when either tool is missing.

```bash
python3 -m pytest -q --ignore=tests/test_ros2_integration.py
```

To run the full suite including real ROS2 nodes, use a terminal with ROS2
and `colcon` installed. The `-rs` option lists any skipped checks.

```bash
source /opt/ros/humble/setup.bash
unset GTK_PATH GIO_EXTRA_MODULES
ROS_LOCALHOST_ONLY=1 PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 PYTHONPATH=src:$PYTHONPATH \
  python3 -m pytest -q -rs
```

`PYTEST_DISABLE_PLUGIN_AUTOLOAD=1` avoids unrelated ROS Humble pytest plugin
compatibility problems with newer pytest versions.
`PYTHONPATH=src:$PYTHONPATH` prepends this checkout while preserving the ROS2
Python paths added by `/opt/ros/humble/setup.bash`.

The [ROS2 integration tests](tests/test_ros2_integration.py) build generated
packages in temporary workspaces and check the following behavior.

- Topic messages and service requests pass or stop according to oracle verdicts.
- Concurrent action goals retain their IDs through feedback, completion and cancellation.
- Clients receive rejections from both the monitor and the original action server.
- Clients recover after a server restarts and can fetch a cached result again.
- Shutdown flushes pending ordered events and finishes with an action still in flight.
- Stamped events are ordered within a topic and across multiple topics.
- The oracle, JSONL logs, verdict topics and dashboard expose the observed events or verdicts.

Run the [ROS1 smoke test](#quick-start-ros1-monitor) separately with Docker.
The [turtlesim case study](examples/case_studies/turtlesim_reelay/README.md)
provides a manual ROS2 check with a TL/Reelay oracle.

## Known Engineering Notes

- Generated ROS2 service monitors use `ReentrantCallbackGroup` and
  `MultiThreadedExecutor` so forwarding a service request does not deadlock.
- Ordered monitors use one global source-time buffer per generated monitor. This
  preserves ordering across ordered topics, services and actions, and also reorders
  stamped events on one topic.
- Each ordered event that controls forwarding waits for its own oracle verdict.
- Generated ROS2 packages declare `ament_python` and ROS interface package
  dependencies inferred from the YAML interface types.
- The generator and most tests do not require ROS to be installed.
- Real ROS1 runtime testing is available through `tests/ros1_docker_smoke.sh`
  when Docker can run `ros:noetic-ros-base`.

## Migration From Older Branches

For ROS2 action oracles, branch on `event_kind` and read `action_name`.
If migrating from the earlier whole-action proxy, replace the flat
`goal` and `result` fields with `request.goal` and `response.result`.
Convert `goal_id.uuid` with `bytes(event["goal_id"]["uuid"]).hex()` to
compare it with a ROS2 CLI goal ID. Use `goal_ids` for status arrays.
Existing ROS1 action events keep the actionlib format.

This version accepts the legacy YAML shape used by previous branches:

- `monitors: [{monitor: ...}]`
- `nodes: [{node: ...}]`
- `topics`
- `services`
- topic `publishers` and `subscribers`
- legacy `ordered: true`
- `oracle.url`, `oracle.port`, and `oracle.action`

The recommended new additions are:

- top-level `ros_version`;
- structured `ordering`;
- structured `status`;
- explicit `--output` directory for generation.

## Citing ROSMonitoring

For ROS2 action monitoring and enforcement, please cite the
[action extension paper](https://arxiv.org/abs/2611.22407).

```bibtex
@inproceedings{PaltrinieriFerrando2026,
  author    = {Giacomo Paltrinieri and Angelo Ferrando},
  title     = {{ROSMonitoring} in Action: Runtime Monitoring and Enforcement for {ROS 2} Actions},
  booktitle = {Eighth International Workshop on Formal Methods for Autonomous Systems},
  series    = {EPTCS},
  volume    = {457},
  pages     = {136--153},
  year      = {2026},
  doi       = {10.4204/EPTCS.457.10}
}
```

If you use ROSMonitoring in academic work, please cite the original framework
paper:

```bibtex
@inproceedings{DBLP:conf/taros/FerrandoC0AFM20,
  author       = {Angelo Ferrando and
                  Rafael C. Cardoso and
                  Michael Fisher and
                  Davide Ancona and
                  Luca Franceschini and
                  Viviana Mascardi},
  editor       = {Abdelkhalick Mohammad and
                  Xin Dong and
                  Matteo Russo},
  title        = {ROSMonitoring: {A} Runtime Verification Framework for {ROS}},
  booktitle    = {Towards Autonomous Robotic Systems - 21st Annual Conference, {TAROS}
                  2020, Nottingham, UK, September 16, 2020, Proceedings},
  series       = {Lecture Notes in Computer Science},
  volume       = {12228},
  pages        = {387--399},
  publisher    = {Springer},
  year         = {2020},
  url          = {https://doi.org/10.1007/978-3-030-63486-5\_40},
  doi          = {10.1007/978-3-030-63486-5\_40},
  timestamp    = {Wed, 08 Jan 2025 15:39:09 +0100},
  biburl       = {https://dblp.org/rec/conf/taros/FerrandoC0AFM20.bib},
  bibsource    = {dblp computer science bibliography, https://dblp.org}
}
```

If you use the service-monitoring or ordered-topic features, please also cite
the extension paper:

```bibtex
@inproceedings{DBLP:journals/corr/abs-2411-14367,
  author       = {Maryam Ghaffari Saadat and
                  Angelo Ferrando and
                  Louise A. Dennis and
                  Michael Fisher},
  editor       = {Matt Luckcuck and
                  Mengwei Xu},
  title        = {ROSMonitoring 2.0: Extending {ROS} Runtime Verification to Services
                  and Ordered Topics},
  booktitle    = {Proceedings Sixth International Workshop on Formal Methods for Autonomous
                  Systems, FMAS@iFM 2024, Manchester, UK, 11th and 12th of November
                  2024},
  series       = {{EPTCS}},
  volume       = {411},
  pages        = {38--55},
  year         = {2024},
  url          = {https://doi.org/10.4204/EPTCS.411.3},
  doi          = {10.4204/EPTCS.411.3},
  timestamp    = {Sun, 21 Jun 2026 17:12:58 +0200},
  biburl       = {https://dblp.org/rec/journals/corr/abs-2411-14367.bib},
  bibsource    = {dblp computer science bibliography, https://dblp.org}
}
```

## Development Checklist

Before merging changes:

```bash
PYTHONDONTWRITEBYTECODE=1 python3 -m pytest -q -p no:cacheprovider --ignore=tests/test_ros2_integration.py

source /opt/ros/humble/setup.bash
unset GTK_PATH GIO_EXTRA_MODULES
ROS_LOCALHOST_ONLY=1 PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 PYTHONPATH=src:$PYTHONPATH \
  python3 -m pytest -q -rs tests/test_ros2_integration.py

tests/ros1_docker_smoke.sh

for yaml in examples/tutorials/*.yaml; do
  if [ "$(basename "$yaml")" = "ros1_legacy_compatible.yaml" ]; then
    python3 -m rosmonitoring.cli validate "$yaml" --ros-version ros1
  else
    python3 -m rosmonitoring.cli validate "$yaml" --ros-version ros2
  fi
done
```

To rebuild every tutorial package in isolated temporary workspaces:

```bash
source /opt/ros/humble/setup.bash
export PYTHONPATH="$PWD/src:${PYTHONPATH:-}"
base="$(mktemp -d)"
echo "$base"
for yaml in examples/tutorials/*.yaml; do
  name="$(basename "$yaml" .yaml)"
  if [ "$name" = "ros1_legacy_compatible" ]; then
    python3 -m rosmonitoring.cli generate "$yaml" --ros-version ros1 --output "$base/$name/src"
  else
    python3 -m rosmonitoring.cli generate "$yaml" --ros-version ros2 --output "$base/$name/src"
    (cd "$base/$name" && colcon build)
  fi
done
```

After the loop, check that the generated ROS2 action executable is discoverable.

```bash
source "$base/tutorial_action/install/setup.bash"
ros2 pkg executables monitor | grep 'monitor fibonacci_guard'
```

When changing dashboard code, check the embedded JavaScript:

```bash
PYTHONPATH=src python3 - <<'PY'
from pathlib import Path
from rosmonitoring.status import HTML
Path('/tmp/rosmonitoring_dashboard.js').write_text(
    HTML.split('<script>', 1)[1].split('</script>', 1)[0],
    encoding='utf-8',
)
PY
node --check /tmp/rosmonitoring_dashboard.js
```
