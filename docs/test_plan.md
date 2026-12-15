# ROSMonitoring Test Plan

This document explains what is tested, why those tests exist, and which commands
should be run before publishing a release or replacing the upstream master
branch.

The goal is not only line coverage. ROSMonitoring is a compatibility framework:
the tests must protect the old behavior that existing ROS applications and
oracles rely on.

## Compatibility Requirements Under Test

The following contracts are considered release-critical:

1. Legacy flat JSON events are preserved for old oracles.
2. Topic events contain `topic`, `time`, and flattened payload fields.
3. Service request events contain `service`, `time`, and `request`.
4. Service response events contain `service`, `time`, and `response`.
5. ROS1 and ROS2 generation both support topics, services and actions.
6. `action: log` never blocks communication.
7. `action: filter` checks topic messages, service requests, ROS1 action goals and every ROS2 action phase.
8. `currently_false` and final `false` remain distinguishable.
9. Warning levels distinguish current and final false verdicts.
10. Passive monitors may stop after terminal `true` or `false`.
11. Intercepting monitors keep running after terminal verdicts.
12. Offline monitors publish/report `unknown`, not definitive `true`.
13. Oracle failures are reported and degrade to `unknown` rather than crashing.
14. The legacy ROS verdict topic exists as `/<monitor_id>/monitor_verdict`.
15. ROS1 verdict topics are latched.
16. ROS2 verdict topics use transient-local durability.
17. Services are monitored in two steps: request then response.
18. Ordered mode uses source/publication time.
19. Ordered mode merges all ordered topics, services and actions in one monitor.
20. Ordered mode also handles stamped out-of-order events on one topic.
21. Generated packages declare required ROS dependencies.
22. Generated packages remove stale monitor files when regenerated.
23. Dashboard/status logs support multiple monitors.
24. Fresh sessions clear logs predictably.
25. Example YAML files remain valid and renderable.
26. Action events retain the client goal ID and numeric sequences serialize as arrays.
27. ROS1 relays feedback, status, cancellation and results regardless of verdict.
28. ROS2 checks cancellation before dispatch and repeats the original selector if the response fails the check.
29. Losing a ROS2 action service releases pending calls without adding a fictitious server reply to the trace.
30. The dashboard keeps interface metadata after more than 200 events.
31. All nodes in a generated launch receive the requested session ID and fresh-session setting.
32. An oracle timeout cannot apply a late response to the next goal.
33. A status that arrives before goal acceptance still reaches a client with a goal handle, so Ctrl+C can cancel a running goal through the ROS2 CLI.
34. Whole ROS2 actions and manually declared endpoints produce the same eight event kinds, UUID metadata and payloads.
35. Each of the [eight intervention points](../README.md#ros2-action-filtering) produces the specified ROS reply or topic suppression and downstream calls.
36. XML remapping selects the declared clients and servers, preserving the original launch file.
37. The generated ROS2 MonitorError type and publication thresholds match the documented warning levels.
38. The Clearpath trace exercises all three interlocks and keeps navigation active for mixed status arrays.

## Test Layers

### Pure Python Regression Tests

Run:

```bash
PYTHONDONTWRITEBYTECODE=1 python3 -m pytest -q -rs -p no:cacheprovider --ignore=tests/test_ros2_integration.py
```

These tests do not require ROS to be installed. They cover:

- configuration parsing and legacy YAML compatibility;
- all ROS/interface/action/oracle/status/ordering render combinations;
- message-to-dictionary conversion;
- source timestamp extraction;
- deterministic ordered-buffer behavior;
- ordered-buffer stress cases;
- generator output for ROS1 and ROS2;
- generated monitor Python source behavior without ROS imports;
- oracle verdict parsing;
- oracle failure fallback;
- terminal verdict behavior;
- warning-level behavior;
- verdict-topic payload normalization;
- status-disabled monitors;
- stale generated-file cleanup;
- status aggregation;
- dashboard payload aggregation, limits, and multi-monitor event ordering;
- example source compilation;
- turtlesim + TL/Reelay case-study YAML/property validation;
- trusted legacy oracle tree presence.

The documentation tests parse shell examples with Bash, check internal
links and JSON, compile the generated monitors for inline YAML examples
and send multiple messages to the sample oracle. With Node.js available,
the dashboard tests execute the JavaScript with simulated DOM elements.

### ROS2 integration tests

Run:

```bash
source /opt/ros/humble/setup.bash
ROS_LOCALHOST_ONLY=1 PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 PYTHONPATH=src:$PYTHONPATH \
  python3 -m pytest -q -rs -p no:cacheprovider tests/test_ros2_integration.py
```

These tests build and run generated packages and use real ROS2 nodes.
The tests need `example_interfaces`, `action_msgs`, `action_tutorials_interfaces`,
`std_msgs` and `geometry_msgs`. They cover the following behaviors.

- `colcon` build of generated package;
- real monitor executables;
- online WebSocket oracle connection;
- topic filter propagation for accepted verdicts;
- topic filter blocking for negative verdicts;
- offline log-only topic monitoring;
- service proxy creation;
- accepted service request forwarding;
- rejected service request blocking;
- service response event logging;
- concurrent Fibonacci goals, feedback, result retrieval and cancellation
- DDS checks for all eight enforcement cases with grouped and explicit endpoint YAML
- oracle rejection and independent rejection by the real action server
- actual ROS2 type support for every tutorial interface
- abort, refusal to cancel, server disappearance, recovery and cached result requests
- topic and action routing under a shared name
- ordered log flushing on SIGINT and shutdown while awaiting an action result
- single-topic ordered `PoseStamped` reordering;
- global ordered reordering across two topics;
- status JSONL rows;
- dashboard API payload;
- ROS2 transient-local verdict topics for online, offline, and service
  monitors.

### ROS1 Docker Smoke Test

Run:

```bash
tests/ros1_docker_smoke.sh
```

This test uses `ros:noetic-ros-base` and checks:

- ROS1 package generation;
- Catkin build;
- `roscore` startup;
- ROS1 topic monitor forwarding;
- ROS1 service monitor forwarding;
- actionlib goal, feedback, result and cancellation forwarding
- an actionlib client receiving a rejection for a blocked goal
- server abort, cancellation of all goals and cancellation up to a timestamp
- rejection when no goal listener is present
- event JSONL rows;
- status JSONL rows;
- legacy latched verdict topic `/ros1_smoke_monitor/monitor_verdict`.

### Tutorial Generation and Build Matrix

Run:

```bash
source /opt/ros/humble/setup.bash
export PYTHONPATH="$PWD/src:${PYTHONPATH:-}"
base="$(mktemp -d)"
for yaml in examples/tutorials/*.yaml; do
  name="$(basename "$yaml" .yaml)"
  if [ "$name" = "ros1_legacy_compatible" ]; then
    python3 -m rosmonitoring.cli validate "$yaml" --ros-version ros1
    python3 -m rosmonitoring.cli generate "$yaml" --ros-version ros1 --output "$base/$name/src"
  else
    python3 -m rosmonitoring.cli validate "$yaml" --ros-version ros2
    python3 -m rosmonitoring.cli generate "$yaml" --ros-version ros2 --output "$base/$name/src"
    (cd "$base/$name" && colcon build)
  fi
done
```

This verifies that every tutorial YAML can generate, and every ROS2 tutorial
package can build in an isolated workspace.

### Optional Turtlesim Case Study Build

The turtlesim case study depends on the ROS2 `turtlesim` package:

```bash
sudo apt install ros-$ROS_DISTRO-turtlesim
```

Then generate and build the monitor:

```bash
source /opt/ros/humble/setup.bash
export PYTHONPATH="$PWD/src:${PYTHONPATH:-}"
python3 -m rosmonitoring.cli validate examples/case_studies/turtlesim_reelay/monitor.yaml --ros-version ros2
python3 -m rosmonitoring.cli generate examples/case_studies/turtlesim_reelay/monitor.yaml --ros-version ros2 --output /tmp/rosmonitoring_turtlesim_case/src
(cd /tmp/rosmonitoring_turtlesim_case && colcon build)
```

The complete manual runbook is in
`examples/case_studies/turtlesim_reelay/README.md`.

When `ros-$ROS_DISTRO-turtlesim` is installed, run the complete case study
before a major release. It should verify:

- TL/Reelay oracle online connection;
- generated monitor startup with `--dashboard` and `--fresh-session`;
- dashboard `/api/dashboard` payload;
- application-facing verdict topic
  `/turtlesim_safety_monitor/monitor_verdict`;
- accepted velocity commands forwarded from `/turtle1/cmd_vel_mon` to
  `/turtle1/cmd_vel`;
- unsafe velocity commands observed by the monitor but not forwarded;
- passive `/turtle1/pose` logging;
- ordered `/turtle1/pose_stamped` logging;
- accepted `/turtle1/teleport_absolute_mon` service requests forwarded;
- unsafe teleport requests observed by the monitor but not forwarded to the
  original turtlesim service.

## Stress Tests Added During Hardening

The hardening pass added or strengthened tests for:

- large out-of-order ordered-buffer traces;
- dense delayed-flush ordered-buffer traces;
- mixed nested ROS-like payload conversion;
- all supported YAML/generator combinations across ROS1/ROS2;
- oracle exceptions;
- raw non-JSON string verdicts;
- status-disabled monitors;
- multi-monitor ROS1/ROS2 generation;
- dashboard aggregation over hundreds of events from multiple monitors;
- status aggregation over hundreds of events and multiple interfaces;
- offline and service verdict topics in real ROS2 integration.
- turtlesim case-study configuration, helper scripts, and TL/Reelay property
  abstraction.

## Interpreting results

Record the commit, ROS distribution and pytest summary for each run. Check
the list of skipped tests, particularly on a machine without ROS2. A complete
ROS2 run includes the live action tests, the ordered shutdown check and
the tutorial interface checks. The ROS1 container should finish with
`ROS1 smoke ok` and exit successfully.

Run the optional turtlesim case study separately. The pytest suite checks
its configuration and property examples. Only a live run with turtlesim
and TL/Reelay verifies that the application actually receives the allowed
commands and rejects unsafe ones.

## Manual Release Checklist

Before pushing a release branch:

```bash
source /opt/ros/humble/setup.bash
ROS_LOCALHOST_ONLY=1 PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 PYTHONPATH=src:$PYTHONPATH \
  python3 -m pytest -q -rs -p no:cacheprovider

tests/ros1_docker_smoke.sh
```

Then run the tutorial generation/build matrix above.

Finally check for generated artifacts:

```bash
find . -path ./.git -prune -o \( -name '__pycache__' -o -name '.pytest_cache' -o -name '*.pyc' -o -name '*.pyo' -o -name 'build' -o -name 'install' -o -name 'log' -o -name 'logs' -o -name '*.egg-info' \) -print
find . -maxdepth 2 -type d \( -name '*_ws' -o -name 'generated*' \) -print
```

The first command should print nothing. The second should print nothing unless a
developer intentionally recreated ignored local workspaces.

## Known Limits

No test suite can prove every possible ROS deployment, QoS configuration,
network layout, or oracle formalism. The current suite is designed to protect
the framework contracts and the highest-risk combinations:

- ROS1 and ROS2 generation;
- real ROS2 runtime behavior;
- real ROS1 runtime smoke behavior;
- topic, service and action monitoring
- log and filter actions;
- online, offline, and oracle-error cases;
- ordered single-topic and multi-interface traces;
- old oracle protocol;
- old verdict topic behavior;
- dashboard/status introspection.

Future work should add performance benchmarks for high-frequency topics and a
CI job that runs the ROS2 and ROS1 tests in containers.
