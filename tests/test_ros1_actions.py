"""Exercise a generated ROS1 monitor through its five actionlib topics."""

import json
import sys
from concurrent.futures import ThreadPoolExecutor
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from rosmonitoring.config import parse_config
from rosmonitoring.generator import render_monitor_source


class GoalID:
    def __init__(self, value="", secs=0, nsecs=0):
        self.id = value
        self.stamp = SimpleNamespace(secs=secs, nsecs=nsecs)


class GoalStatus:
    REJECTED = 5

    def __init__(self, goal_id="", status=0):
        self.goal_id = GoalID(goal_id)
        self.status = status
        self.text = ""


class StatusArray:
    def __init__(self, *entries):
        self.status_list = [GoalStatus(key, state) for key, state in entries]


class ActionGoal:
    def __init__(self, key="", count=0):
        self.goal_id = GoalID(key, 123, 456)
        self.goal = SimpleNamespace(count=count)


class ActionResult:
    def __init__(self, key="", state=0, total=0):
        self.header = SimpleNamespace(stamp=None)
        self.status = GoalStatus(key, state)
        self.result = SimpleNamespace(total=total)


class ActionFeedback:
    def __init__(self, key="", current=0):
        self.status = GoalStatus(key, 1)
        self.feedback = SimpleNamespace(current=current)


class CountAction:
    def __init__(self):
        self.action_goal = ActionGoal()
        self.action_feedback = ActionFeedback()
        self.action_result = ActionResult()


def read_rows(path):
    return [json.loads(line) for line in path.read_text().splitlines()]


@pytest.fixture
def ros1(tmp_path, monkeypatch):
    published, callbacks, connections = {}, {}, {}

    def publisher(name, data_class, **kwargs):
        assert name not in published
        published[name] = []

        def publish(message):
            assert isinstance(message, data_class)
            published[name].append(message)

        return SimpleNamespace(publish=publish, get_num_connections=lambda: connections.get(name, 1))

    def subscribe(name, data_class, callback, **kwargs):
        assert name not in callbacks

        def deliver(message):
            assert isinstance(message, data_class)
            callback(message)

        callbacks[name] = deliver

    rospy = SimpleNamespace(
        Publisher=publisher, Subscriber=subscribe, init_node=Mock(), logwarn=Mock(),
        Time=SimpleNamespace(now=lambda: 1234), signal_shutdown=Mock(),
    )
    monkeypatch.setitem(sys.modules, "rospy", rospy)
    monkeypatch.setitem(sys.modules, "actionlib_msgs.msg", SimpleNamespace(
        GoalID=GoalID, GoalStatus=GoalStatus, GoalStatusArray=StatusArray,
    ))
    monkeypatch.setitem(sys.modules, "demo.msg", SimpleNamespace(CountAction=CountAction))
    events, statuses = tmp_path / "events.jsonl", tmp_path / "status.jsonl"
    config = parse_config({"ros_version": "ros1", "monitors": [{
        "id": "counter", "log": str(events), "status": {"log": str(statuses)},
        "actions": [
            {"name": "a/count", "type": "demo.msg.CountAction", "action": "filter"},
            {"name": "/b/count", "type": "demo.msg.CountAction", "action": "log"},
        ],
    }]})
    namespace = {"__name__": "generated_monitor"}
    exec(render_monitor_source(config.monitors[0], "ros1"), namespace)
    monitor = namespace["ROSMonitor_counter"]()
    try:
        yield SimpleNamespace(
            monitor=monitor, send=callbacks, published=published, connections=connections,
            events=lambda: read_rows(events), statuses=lambda: read_rows(statuses),
        )
    finally:
        monitor.close()
        rospy.signal_shutdown.assert_not_called()


def test_log_and_filter_proxies_keep_goals_separate_after_terminal_verdicts(ros1):
    ros1.monitor.oracle = Mock()
    ros1.monitor.oracle.recv.side_effect = ['{"verdict": false}', "false", "true"]
    blocked, allowed = ActionGoal("client-1", 42), ActionGoal("client-2", 7)
    ros1.send["/a/count_mon/goal"](blocked)
    ros1.send["/b/count_mon/goal"](blocked)
    ros1.send["/a/count_mon/goal"](allowed)

    assert ros1.published["/a/count/goal"] == [allowed]
    assert ros1.published["/b/count/goal"] == [blocked]
    assert not ros1.published["/b/count_mon/result"]
    rejection, = ros1.published["/a/count_mon/result"]
    assert rejection.status.goal_id is blocked.goal_id
    assert rejection.status.status == GoalStatus.REJECTED
    assert "blocked" in rejection.status.text.lower()
    assert rejection.header.stamp == 1234
    assert [row["action"] for row in ros1.events()] == ["a/count", "/b/count", "a/count"]
    sent = ros1.monitor.oracle.send.call_args_list
    assert [json.loads(call.args[0]) for call in sent] == ros1.events()
    assert [msg.data for msg in ros1.published["counter/monitor_verdict"]] == ["false", "false", "true"]
    assert [row["blocked"] for row in ros1.statuses() if row["status"] == "event"] == [True, False, False]


def test_disconnected_server_rejects_goal_and_recovers_on_reconnect(ros1):
    ros1.connections["/a/count/goal"] = 0
    missing, retried = ActionGoal("offline"), ActionGoal("online")
    ros1.send["/a/count_mon/goal"](missing)
    ros1.connections["/a/count/goal"] = 1
    ros1.send["/a/count_mon/goal"](retried)
    assert ros1.published["/a/count/goal"] == [retried]
    rejection, = ros1.published["/a/count_mon/result"]
    assert rejection.status.goal_id is missing.goal_id
    assert rejection.status.status == GoalStatus.REJECTED
    error, = [row for row in ros1.statuses() if row["status"] == "action_error"]
    assert error["interface"] == "/a/count" and error["endpoint"] == "goal"
    assert error["goal_id"] == "offline"
    assert error["error"] == rejection.status.text


def test_late_oracle_verdict_after_timeout_cannot_block_a_different_goal(ros1):
    oracle = ros1.monitor.oracle = Mock()
    oracle.recv.side_effect = [TimeoutError("timeout"), "false"]
    first, second = ActionGoal("one"), ActionGoal("two")
    ros1.send["/a/count_mon/goal"](first)
    ros1.send["/a/count_mon/goal"](second)
    oracle.close.assert_called_once()
    oracle.recv.assert_called_once()
    assert ros1.published["/a/count/goal"] == [first, second]
    assert not ros1.published["/a/count_mon/result"]
    statuses = ros1.statuses()
    assert any(row["status"] == "oracle_error" for row in statuses)
    assert [row["verdict_raw"] for row in statuses if row["status"] == "event"] == ["unknown", "unknown"]


def test_concurrent_goal_decisions_return_to_the_correct_clients(ros1):
    # rospy runs callbacks from separate client connections in separate threads.
    oracle = ros1.monitor.oracle = Mock()

    def reply():
        event = json.loads(oracle.send.call_args.args[0])
        return json.dumps({"verdict": event["goal"]["count"] % 2 == 0})

    oracle.recv.side_effect = reply
    goals = [ActionGoal(f"client-{i}", i) for i in range(64)]
    with ThreadPoolExecutor(max_workers=8) as pool:
        list(pool.map(ros1.send["/a/count_mon/goal"], goals))
    forwarded = ros1.published["/a/count/goal"]
    rejected = ros1.published["/a/count_mon/result"]
    assert {g.goal_id.id for g in forwarded} == {g.goal_id.id for g in goals[::2]}
    assert {r.status.goal_id.id for r in rejected} == {g.goal_id.id for g in goals[1::2]}
    assert len(forwarded) + len(rejected) == len(ros1.events()) == len(goals)
    records = [row for row in ros1.statuses() if row["status"] == "event"]
    assert [row["event"] for row in records] == ros1.events()
    assert all(row["blocked"] == bool(row["payload"]["count"] % 2) for row in records)


@pytest.mark.parametrize("goal_id,secs,nsecs", [
    ("", 0, 0), ("", 15, 123), ("a", 0, 0), ("a", 0, 8),
], ids=["all", "before", "specific", "specific-and-before"])
def test_cancellation_preserves_scope_and_precedes_oracle_wait(ros1, goal_id, secs, nsecs):
    request = GoalID(goal_id, secs, nsecs)
    at_oracle = []
    ros1.monitor.oracle = Mock()
    ros1.monitor.oracle.send.side_effect = lambda _: at_oracle.extend(ros1.published["/a/count/cancel"])
    ros1.monitor.oracle.recv.return_value = "currently_false"
    ros1.send["/a/count_mon/cancel"](request)
    assert at_oracle == [request]
    assert ros1.published["/a/count/cancel"] == [request]
    assert not ros1.published["/b/count/cancel"]
    event, = ros1.events()
    assert event["goal_id"] == goal_id
    assert event["cancel"] == {"before": {"secs": secs, "nsecs": nsecs}}
    assert ros1.statuses()[-1]["blocked"] is False


def test_status_republication_and_state_changes_across_interleaved_goals(ros1):
    snapshots = [
        StatusArray(("first", 0), ("second", 1)),
        StatusArray(("second", 1), ("first", 0)),
        StatusArray(("first", 1), ("second", 3)),
        StatusArray(("first", 1)),
        StatusArray(),
        StatusArray(("first", 1)),
    ]
    for snapshot in snapshots:
        ros1.send["/a/count/status"](snapshot)
    ros1.send["/b/count/status"](snapshots[-1])
    assert ros1.published["/a/count_mon/status"] == snapshots
    assert ros1.published["/b/count_mon/status"] == [snapshots[-1]]
    assert [(e["action"], e["goal_id"], e["status"]) for e in ros1.events()] == [
        ("a/count", "first", 0), ("a/count", "second", 1),
        ("a/count", "first", 1), ("a/count", "second", 3),
        ("a/count", "first", 1), ("/b/count", "first", 1),
    ]


@pytest.mark.parametrize("status", [2, 3, 4, 5, 8], ids=[
    "preempted", "succeeded", "aborted", "rejected", "recalled",
])
def test_feedback_and_terminal_results_survive_negative_verdicts(ros1, status):
    ros1.monitor.oracle = Mock()
    ros1.monitor.oracle.recv.return_value = "false"
    feedback = ActionFeedback("task", 2)
    result = ActionResult("task", status, 5)
    result.status.text = "detail from the real server"
    ros1.send["/a/count/feedback"](feedback)
    ros1.send["/a/count/result"](result)
    assert ros1.published["/a/count_mon/feedback"] == [feedback]
    assert ros1.published["/a/count_mon/result"] == [result]
    progress, finished = ros1.events()
    assert progress["goal_id"] == finished["goal_id"] == "task"
    assert progress["feedback"] == {"current": 2}
    assert finished["result"] == {"total": 5}
    assert finished["goal_status"] == status
    assert all(not row["blocked"] for row in ros1.statuses() if row["status"] == "event")
