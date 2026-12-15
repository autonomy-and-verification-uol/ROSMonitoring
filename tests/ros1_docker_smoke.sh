#!/usr/bin/env bash
set -euo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
IMAGE="${ROSMONITORING_ROS1_IMAGE:-ros:noetic-ros-base}"

docker run --rm -i -v "$REPO_ROOT":/repo -w /repo "$IMAGE" bash <<'BASH'
set -euo pipefail
source /opt/ros/noetic/setup.bash
export PYTHONPATH=/repo/src:${PYTHONPATH:-}

rm -rf /tmp/ros1_ws
mkdir -p /tmp/ros1_ws/src /tmp/ros1_ws/logs

cat > /tmp/ros1_config.yaml <<'YAML'
ros_version: ros1
monitors:
  - monitor:
      id: ros1_smoke_monitor
      log: /tmp/ros1_ws/logs/ros1_smoke_monitor.jsonl
      silent: true
      warning: 1
      status:
        enabled: true
        log: /tmp/ros1_ws/logs/status.jsonl
      topics:
        - name: smoke_chatter
          type: std_msgs.msg.String
          action: filter
          publishers:
            - talker
      services:
        - name: set_bool
          type: std_srvs.srv.SetBool
          action: filter
      actions:
        - name: smoke_action
          type: actionlib.msg.TestAction
          action: log
        - name: no_server
          type: actionlib.msg.TestAction
          action: filter
YAML

python3 -m rosmonitoring.cli validate /tmp/ros1_config.yaml --ros-version ros1
python3 -m rosmonitoring.cli generate /tmp/ros1_config.yaml --ros-version ros1 --output /tmp/ros1_ws/src

cd /tmp/ros1_ws
catkin_make >/tmp/ros1_catkin_make.log
source devel/setup.bash

roscore >/tmp/ros1_core.log 2>&1 &
core_pid=$!
monitor_pid=
server_pid=
echo_pid=
verdict_echo_pid=
cleanup() {
  set +e
  kill "$monitor_pid" "$server_pid" "$echo_pid" "$verdict_echo_pid" "$core_pid" 2>/dev/null || true
  wait "$monitor_pid" "$server_pid" "$echo_pid" "$verdict_echo_pid" "$core_pid" 2>/dev/null || true
}
trap cleanup EXIT

python3 - <<'PY'
import subprocess
import time

for _ in range(60):
    result = subprocess.run(["rostopic", "list"], text=True, capture_output=True)
    if result.returncode == 0:
        raise SystemExit(0)
    time.sleep(0.25)
raise SystemExit("roscore did not start")
PY

cat > /tmp/ros1_service_server.py <<'PY'
#!/usr/bin/env python3
import json
from pathlib import Path

import rospy
from std_srvs.srv import SetBool, SetBoolResponse

log = Path("/tmp/ros1_ws/logs/service_server.jsonl")
log.parent.mkdir(parents=True, exist_ok=True)


def callback(request):
    with log.open("a", encoding="utf-8") as handle:
        handle.write(json.dumps({"data": bool(request.data)}) + "\n")
    return SetBoolResponse(success=bool(request.data), message="accepted" if request.data else "rejected")


rospy.init_node("ros1_smoke_service_server")
rospy.Service("/set_bool", SetBool, callback)
rospy.spin()
PY

python3 /tmp/ros1_service_server.py >/tmp/ros1_service_server.log 2>&1 &
server_pid=$!
rosrun monitor ros1_smoke_monitor.py >/tmp/ros1_monitor.log 2>&1 &
monitor_pid=$!

python3 - <<'PY'
import subprocess
import time

for _ in range(80):
    topics = subprocess.run(["rostopic", "list"], text=True, capture_output=True).stdout.splitlines()
    services = subprocess.run(["rosservice", "list"], text=True, capture_output=True).stdout.splitlines()
    if (
        "/smoke_chatter_mon" in topics
        and "/smoke_chatter" in topics
        and "/ros1_smoke_monitor/monitor_verdict" in topics
        and "/smoke_action_mon/status" in topics
        and "/no_server_mon/result" in topics
        and "/set_bool_mon" in services
        and "/set_bool" in services
    ):
        raise SystemExit(0)
    time.sleep(0.25)
raise SystemExit("monitor interfaces not ready")
PY

rostopic echo -n 1 /smoke_chatter >/tmp/ros1_echo.log 2>&1 &
echo_pid=$!
sleep 2
rostopic pub -1 /smoke_chatter_mon std_msgs/String "data: hello" >/tmp/ros1_pub.log
wait "$echo_pid"
echo_pid=
rostopic echo -n 1 /ros1_smoke_monitor/monitor_verdict >/tmp/ros1_verdict_echo.log 2>&1 &
verdict_echo_pid=$!
wait "$verdict_echo_pid"
verdict_echo_pid=

rosservice call /set_bool_mon "data: true" >/tmp/ros1_service_call.log

python3 - <<'PY'
import sys
from types import SimpleNamespace

import actionlib
from actionlib.msg import TestAction, TestActionGoal, TestActionResult, TestFeedback, TestGoal, TestResult
from actionlib_msgs.msg import GoalStatus
import rospy

sys.path.insert(0, "/tmp/ros1_ws/src/monitor/src")
from ros1_smoke_monitor import ActionProxy

rospy.init_node("ros1_action_smoke")
received = []

def accept():
    goal = server.accept_new_goal()
    received.append(goal.goal)
    server.publish_feedback(TestFeedback(feedback=goal.goal))
    if goal.goal == 7:
        server.set_succeeded(TestResult(result=14))
    elif goal.goal < 0:
        server.set_aborted(TestResult(result=-2))

server = actionlib.SimpleActionServer("/smoke_action", TestAction, auto_start=False)
server.register_goal_callback(accept)
server.register_preempt_callback(lambda: server.set_preempted(TestResult(result=-1)))
server.start()
client = actionlib.SimpleActionClient("/smoke_action_mon", TestAction)
assert client.wait_for_server(rospy.Duration(10)), "action server unavailable"
client.send_goal(TestGoal(goal=7))
assert client.wait_for_result(rospy.Duration(5))
assert client.get_state() == GoalStatus.SUCCEEDED and client.get_result().result == 14
client.send_goal(TestGoal(goal=-1))
assert client.wait_for_result(rospy.Duration(5))
assert client.get_state() == GoalStatus.ABORTED and client.get_result().result == -2
for value, cancel in (
    (8, client.cancel_goal),
    (10, client.cancel_all_goals),
    (11, lambda: client.cancel_goals_at_and_before_time(rospy.Time.now())),
):
    feedback = []
    client.send_goal(TestGoal(goal=value), feedback_cb=lambda msg: feedback.append(msg.feedback))
    for _ in range(100):
        if feedback:
            break
        rospy.sleep(0.05)
    assert feedback == [value], feedback
    cancel()
    assert client.wait_for_result(rospy.Duration(5))
    assert client.get_state() == GoalStatus.PREEMPTED and client.get_result().result == -1

# Exercise the rejection wire protocol with a fixed negative decision, without
# requiring a WebSocket client in the ROS1 base image.
blocked = ActionProxy(
    SimpleNamespace(_handle_or_buffer=lambda *args, **kwargs: False),
    {"name": "/smoke_action", "remapped_name": "/smoke_action_blocked"},
    TestAction,
)
client = actionlib.SimpleActionClient("/smoke_action_blocked", TestAction)
assert client.wait_for_server(rospy.Duration(10))
client.send_goal(TestGoal(goal=9))
assert client.wait_for_result(rospy.Duration(5))
assert client.get_state() == GoalStatus.REJECTED
assert received == [7, -1, 8, 10, 11], received

# No server publishes a status heartbeat here, so use the actionlib topics
# directly to verify an attempted goal still gets a rejection with its own ID.
replies = []
result_sub = rospy.Subscriber("/no_server_mon/result", TestActionResult, replies.append)
goal_pub = rospy.Publisher("/no_server_mon/goal", TestActionGoal, queue_size=1)
for _ in range(100):
    if result_sub.get_num_connections() and goal_pub.get_num_connections():
        break
    rospy.sleep(0.05)
else:
    raise SystemExit("proxy for absent action server did not start")
request = TestActionGoal()
request.goal_id.id = "client-disconnected"
request.goal_id.stamp = rospy.Time.now()
goal_pub.publish(request)
for _ in range(100):
    if replies:
        break
    rospy.sleep(0.05)
assert len(replies) == 1, replies
assert replies[0].status.goal_id == request.goal_id
assert replies[0].status.status == GoalStatus.REJECTED
PY

python3 - <<'PY'
from pathlib import Path
import json
import time
from actionlib_msgs.msg import GoalStatus

monitor_log = Path("/tmp/ros1_ws/logs/ros1_smoke_monitor.jsonl")
server_log = Path("/tmp/ros1_ws/logs/service_server.jsonl")
status_log = Path("/tmp/ros1_ws/logs/status.jsonl")
verdict_echo = Path("/tmp/ros1_verdict_echo.log")

for _ in range(40):
    if monitor_log.exists() and server_log.exists() and status_log.exists():
        rows = [json.loads(line) for line in monitor_log.read_text().splitlines() if line.strip()]
        server = [json.loads(line) for line in server_log.read_text().splitlines() if line.strip()]
        status = [json.loads(line) for line in status_log.read_text().splitlines() if line.strip()]
        if len(rows) >= 3 and server:
            assert any(row.get("topic") == "smoke_chatter" and row.get("data") == "hello" for row in rows), rows
            assert any(row.get("service") == "set_bool" and row.get("request", {}).get("data") is True for row in rows), rows
            assert any(row.get("service") == "set_bool" and row.get("response", {}).get("success") is True for row in rows), rows
            assert server == [{"data": True}], server
            action_rows = [row for row in rows if row.get("action") == "smoke_action"]
            goals = {row["goal"]["goal"]: row["goal_id"] for row in action_rows if "goal" in row}
            assert set(goals) == {7, -1, 8, 10, 11} and len(set(goals.values())) == 5
            results = {r["goal_id"]: (r["goal_status"], r["result"]["result"]) for r in action_rows if "result" in r}
            assert results[goals[7]] == (GoalStatus.SUCCEEDED, 14)
            assert results[goals[-1]] == (GoalStatus.ABORTED, -2)
            for value in (8, 10, 11):
                assert results[goals[value]] == (GoalStatus.PREEMPTED, -1)
                assert any(r["goal_id"] == goals[value] and "feedback" in r for r in action_rows)
            cancels = [(r["goal_id"], r["cancel"]["before"]) for r in action_rows if "cancel" in r]
            assert [goal_id for goal_id, stamp in cancels] == [goals[8], "", ""], cancels
            assert cancels[1][1] == {"secs": 0, "nsecs": 0}
            assert cancels[2][1]["secs"] > 0
            assert any(item.get("status") == "action_error" and item["interface"] == "/no_server"
                       and item["goal_id"] == "client-disconnected" for item in status)
            assert any(item.get("monitor") == "ros1_smoke_monitor" and item.get("status") == "event" for item in status), status
            assert "unknown" in verdict_echo.read_text(encoding="utf-8"), verdict_echo.read_text(encoding="utf-8")
            print("ROS1 smoke ok")
            raise SystemExit(0)
    time.sleep(0.25)
raise SystemExit("expected ROS1 logs were not written")
PY
BASH
