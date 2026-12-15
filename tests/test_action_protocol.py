"""ROS2 action protocol checks without a live ROS graph.

The generated monitor embeds this same ActionProxy class. Drive its callbacks
with ROS-shaped messages and futures so network failures and out-of-order
responses are reproducible without relying on DDS timing.
"""

from array import array
import asyncio
import sys
from types import SimpleNamespace
from unittest.mock import Mock, call, sentinel

import pytest

from rosmonitoring._ros2_action import ActionProxy


FIRST = "000102030405060708090a0b0c0d0e0f"
SECOND = "ff00ff00ff00ff00ff00ff00ff00ff00"
ALL_GOALS = "0" * 32


def goal_id(value):
    return SimpleNamespace(uuid=array("B", bytes.fromhex(value)))


def goal_info(value, seconds=0):
    return SimpleNamespace(goal_id=goal_id(value), stamp=SimpleNamespace(sec=seconds, nanosec=0))


def status_message(*entries):
    return SimpleNamespace(status_list=[
        SimpleNamespace(goal_info=goal_info(key), status=code) for key, code in entries
    ])


def cancel_reply(*ids, code=0):
    return SimpleNamespace(
        ERROR_NONE=0, ERROR_REJECTED=1, return_code=code, goals_canceling=[goal_info(key) for key in ids]
    )


class CancelGoal:
    Request = staticmethod(lambda: SimpleNamespace(goal_info=goal_info(ALL_GOALS)))
    Response = staticmethod(cancel_reply)


ACTION_TYPE = SimpleNamespace(Impl=SimpleNamespace(
    SendGoalService=sentinel.SendGoalService,
    GetResultService=sentinel.GetResultService,
    CancelGoalService=CancelGoal,
    GoalStatusMessage=sentinel.GoalStatusMessage,
    FeedbackMessage=sentinel.FeedbackMessage,
))


def observed(proxy):
    return [
        (item.args[2], item.kwargs.get("goal_id"))
        for item in proxy.monitor._handle_or_buffer.call_args_list
    ]


def cancellations(proxy):
    return [item.args[0].goal_info for item in proxy.clients["cancel_goal"].call_async.call_args_list]


def deny(proxy, *directions):
    proxy.monitor._handle_or_buffer.side_effect = lambda interface, payload, phase, **meta: phase not in directions


def start(proxy, key=FIRST, *, accepted=True):
    request = SimpleNamespace(goal_id=goal_id(key), goal=sentinel.goal)
    proxy.clients["send_goal"].call_async.side_effect = reply_with(SimpleNamespace(accepted=accepted))
    return asyncio.run(proxy.send_goal(request, SimpleNamespace(accepted=False)))


def get_result(proxy, key=FIRST):
    request = SimpleNamespace(goal_id=goal_id(key))
    proxy.clients["get_result"].call_async.side_effect = reply_with(SimpleNamespace(status=4, result=sentinel.result))
    return asyncio.run(proxy.get_result(request, SimpleNamespace(status=0, result=sentinel.empty)))


def cancel(proxy, key=FIRST, seconds=0):
    request = SimpleNamespace(goal_info=goal_info(key, seconds))
    return asyncio.run(proxy.cancel_goal(request, cancel_reply()))


def reply_with(value):
    """Make a client.call_async implementation resolving on the current loop."""

    def send(request):
        future = asyncio.get_running_loop().create_future()
        if isinstance(value, Exception):
            future.set_exception(value)
        else:
            future.set_result(value)
        return future

    return send


@pytest.fixture
def proxy(monkeypatch):
    qos = SimpleNamespace(qos_profile_action_status_default=sentinel.status_qos)
    monkeypatch.setitem(sys.modules, "rclpy.qos", qos)
    monkeypatch.setitem(sys.modules, "rclpy.callback_groups", SimpleNamespace(MutuallyExclusiveCallbackGroup=object))
    monitor = Mock()
    monitor.create_client.side_effect = lambda *args, **kwargs: Mock()
    monitor.create_publisher.side_effect = lambda *args, **kwargs: Mock()
    monitor._handle_or_buffer.return_value = True
    interface = {
        "name": "/fleet/r1/pick", "remapped_name": "/fleet/r1/pick_mon", "action": "filter",
        "kind": "action", "clients": [], "servers": [],
    }
    return ActionProxy(monitor, interface, ACTION_TYPE)


def test_ros2_action_endpoints_and_status_durability(proxy):
    node = proxy.monitor
    original = "/fleet/r1/pick/_action/"
    managed = "/fleet/r1/pick_mon/_action/"
    for endpoint, service_type in [
        ("send_goal", sentinel.SendGoalService),
        ("cancel_goal", CancelGoal),
        ("get_result", sentinel.GetResultService),
    ]:
        node.create_client.assert_any_call(service_type, original + endpoint, callback_group=node.callback_group)
        node.create_service.assert_any_call(
            service_type, managed + endpoint, getattr(proxy, endpoint), callback_group=node.callback_group
        )
    assert len({id(client) for client in proxy.clients.values()}) == 3
    node.create_subscription.assert_any_call(
        sentinel.GoalStatusMessage, original + "status", proxy.status, sentinel.status_qos, callback_group=proxy.topic_group
    )
    node.create_publisher.assert_any_call(sentinel.GoalStatusMessage, managed + "status", sentinel.status_qos)
    node.create_subscription.assert_any_call(sentinel.FeedbackMessage, original + "feedback", proxy.feedback, 1000, callback_group=proxy.topic_group)
    node.create_publisher.assert_any_call(sentinel.FeedbackMessage, managed + "feedback", 1000)


def test_instrumented_action_matches_the_five_launch_remappings(proxy):
    node = proxy.monitor
    node.reset_mock()
    interface = dict(proxy.interface, clients=["driver"], servers=["controller"])
    managed = ActionProxy(node, interface, ACTION_TYPE)
    prefix = "/fleet/r1/pick/_action/"
    for leaf, service_type in [
        ("send_goal", sentinel.SendGoalService),
        ("cancel_goal", CancelGoal),
        ("get_result", sentinel.GetResultService),
    ]:
        node.create_client.assert_any_call(service_type, prefix + leaf, callback_group=node.callback_group)
        node.create_service.assert_any_call(
            service_type, prefix + leaf + "_mon", getattr(managed, leaf), callback_group=node.callback_group
        )
    for leaf, topic_type, qos in [
        ("feedback", sentinel.FeedbackMessage, 1000),
        ("status", sentinel.GoalStatusMessage, sentinel.status_qos),
    ]:
        node.create_subscription.assert_any_call(topic_type, prefix + leaf + "_mon", getattr(managed, leaf), qos, callback_group=managed.topic_group)
        node.create_publisher.assert_any_call(topic_type, prefix + leaf, qos)


@pytest.mark.parametrize("endpoint", ["feedback", "status"])
@pytest.mark.parametrize("route", ["publishers", "subscribers", "passive"])
def test_selected_action_topic_creates_only_the_requested_route(proxy, endpoint, route):
    node = proxy.monitor
    node.reset_mock()
    topic = "/farm/pick/_action/" + endpoint
    topic_type = sentinel.GoalStatusMessage if endpoint == "status" else sentinel.FeedbackMessage
    qos = sentinel.status_qos if endpoint == "status" else 1000
    entry = {"type_fqn": "message", "name": topic}
    if route != "passive":
        entry[route] = ["worker"]
    node.ros_types = {"message": topic_type}
    relay = ActionProxy(node, {"name": "/farm/pick"}, None, {endpoint: entry})
    source = topic + "_mon" if route == "publishers" else topic
    node.create_subscription.assert_called_once_with(topic_type, source, getattr(relay, endpoint), qos, callback_group=relay.topic_group)
    node.create_client.assert_not_called()
    node.create_service.assert_not_called()
    if route == "passive":
        node.create_publisher.assert_not_called()
    else:
        target = topic if route == "publishers" else topic + "_mon"
        node.create_publisher.assert_called_once_with(topic_type, target, qos)

    message = status_message((FIRST, 2)) if endpoint == "status" else SimpleNamespace(goal_id=goal_id(FIRST))
    asyncio.run(getattr(relay, endpoint)(message))
    assert node._handle_or_buffer.call_args.args == (entry, message, endpoint)


def test_selected_services_and_feedback_share_goal_state_and_respect_per_endpoint_verdicts(proxy):
    node = proxy.monitor
    node.reset_mock()
    node.ros_types = {
        "send_goal": sentinel.SendGoalService, "cancel_goal": CancelGoal, "feedback": sentinel.FeedbackMessage,
    }
    endpoints = {key: {"type_fqn": key, "name": "/farm/pick/_action/" + key} for key in node.ros_types}
    endpoints["feedback"]["publishers"] = ["worker"]
    relay = ActionProxy(node, {"name": "/farm/pick"}, None, endpoints)
    assert set(relay.clients) == {"send_goal", "cancel_goal"}
    assert start(relay).accepted
    relay.clients["cancel_goal"].call_async.side_effect = reply_with(cancel_reply(FIRST))
    deny(relay, "feedback")
    asyncio.run(relay.feedback(SimpleNamespace(goal_id=goal_id(FIRST), feedback=sentinel.feedback)))
    assert cancellations(relay) == [goal_info(FIRST)]
    relay.feedback_pub.publish.assert_not_called()
    assert relay.action_goals[FIRST]["cancelled"]
    assert [item.args[0] for item in node._handle_or_buffer.call_args_list] == [
        endpoints["send_goal"], endpoints["send_goal"], endpoints["feedback"]
    ]


def test_blocked_goal_rejected_before_backend_lookup(proxy):
    proxy.monitor._handle_or_buffer.return_value = False
    request = SimpleNamespace(goal_id=goal_id(FIRST), goal=sentinel.goal)
    reply = asyncio.run(proxy.send_goal(request, SimpleNamespace(accepted=True)))
    assert reply.accepted is False
    proxy.clients["send_goal"].wait_for_service.assert_not_called()
    proxy.clients["send_goal"].call_async.assert_not_called()
    assert observed(proxy) == [("goal", FIRST)]
    assert not proxy.action_goals
    assert not cancellations(proxy)


@pytest.mark.parametrize("accepted", [True, False])
def test_real_goal_acceptance_and_stamp_pass_through(proxy, accepted):
    client = proxy.clients["send_goal"]
    request = SimpleNamespace(goal_id=goal_id(FIRST), goal=sentinel.goal)
    response = SimpleNamespace(accepted=accepted, stamp=sentinel.stamp)
    client.call_async.side_effect = reply_with(response)
    assert asyncio.run(proxy.send_goal(request, SimpleNamespace(accepted=False))) is response
    assert client.call_async.call_args.args[0] is request
    assert observed(proxy) == [("goal", FIRST), ("goal_response", FIRST)]
    before, after = proxy.monitor._handle_or_buffer.call_args_list
    assert before.args[1] is request and after.args[1] is response
    assert (FIRST in proxy.action_goals) == accepted


# Table 3 of ROSMonitoring in Action distinguishes each request and response,
# as well as the two topic callbacks. Exercise the returned ROS values and
# the actual calls to the downstream services for each intervention.
@pytest.mark.parametrize("accepted", [False, True])
def test_blocked_goal_response_revokes_only_an_accepted_goal(proxy, accepted):
    deny(proxy, "goal_response")
    proxy.clients["cancel_goal"].call_async.side_effect = reply_with(cancel_reply(FIRST))
    assert not start(proxy, accepted=accepted).accepted
    expected = [goal_info(FIRST)] if accepted else []
    assert cancellations(proxy) == expected
    assert observed(proxy) == [("goal", FIRST), ("goal_response", FIRST)]
    assert not proxy.action_goals


def test_revoking_an_accepted_goal_waits_for_the_cancellation_reply(proxy):
    async def run():
        deny(proxy, "goal_response")
        proxy.clients["send_goal"].call_async.side_effect = reply_with(SimpleNamespace(accepted=True))
        pending = asyncio.get_running_loop().create_future()
        proxy.clients["cancel_goal"].call_async.return_value = pending
        request = SimpleNamespace(goal_id=goal_id(SECOND), goal=sentinel.goal)
        task = asyncio.create_task(proxy.send_goal(request, SimpleNamespace(accepted=False)))
        await asyncio.sleep(0)
        assert cancellations(proxy) == [goal_info(SECOND)]
        assert not task.done()
        pending.set_result(cancel_reply(SECOND))
        assert not (await task).accepted
        assert not proxy.pending and not proxy.action_goals

    asyncio.run(asyncio.wait_for(run(), timeout=2))


@pytest.mark.parametrize("phase,synthetic_status", [("result_request", 0), ("result", 6)])
def test_blocked_get_result_preserves_goal_without_disclosing_result(proxy, phase, synthetic_status):
    assert start(proxy).accepted
    deny(proxy, phase)
    reply = get_result(proxy)
    assert reply.status == synthetic_status and reply.result is sentinel.empty
    assert FIRST in proxy.action_goals
    assert not cancellations(proxy)
    if phase == "result_request":
        proxy.clients["get_result"].call_async.assert_not_called()
        assert observed(proxy)[2:] == [("result_request", FIRST)]
    else:
        proxy.clients["get_result"].call_async.assert_called_once()
        assert observed(proxy)[2:] == [("result_request", FIRST), ("result", FIRST)]
        assert proxy.monitor._handle_or_buffer.call_args.args[1].result is sentinel.result
    deny(proxy)  # a subsequent allowed request can still obtain the cached result
    assert get_result(proxy).result is sentinel.result
    assert not proxy.action_goals


@pytest.mark.parametrize("phase", ["cancel", "cancel_response"])
@pytest.mark.parametrize("key,seconds", [(FIRST, 0), (FIRST, 42), (ALL_GOALS, 0), (ALL_GOALS, 42)])
def test_blocked_cancel_request_never_forwarded_and_blocked_response_retries_same_selector(
    proxy, phase, key, seconds
):
    assert start(proxy).accepted
    deny(proxy, phase)
    proxy.clients["cancel_goal"].call_async.side_effect = reply_with(cancel_reply(FIRST))
    reply = cancel(proxy, key, seconds)
    assert reply.return_code == reply.ERROR_REJECTED and not reply.goals_canceling
    if phase == "cancel":
        proxy.clients["cancel_goal"].wait_for_service.assert_not_called()
        assert not cancellations(proxy)
        assert observed(proxy)[2:] == [("cancel", key)]
        assert FIRST in proxy.action_goals
    else:
        assert cancellations(proxy) == [goal_info(key, seconds)] * 2
        # A retry is a monitor intervention, not another client request.
        assert observed(proxy)[2:] == [("cancel", key), ("cancel_response", key)]


def test_feedback_violation_suppresses_message_and_targets_only_the_matching_goal(proxy):
    assert start(proxy, FIRST).accepted and start(proxy, SECOND).accepted
    deny(proxy, "feedback", "status")
    proxy.clients["cancel_goal"].call_async.side_effect = reply_with(cancel_reply(SECOND))
    feedback = SimpleNamespace(goal_id=goal_id(SECOND), feedback=sentinel.feedback)
    asyncio.run(proxy.feedback(feedback))
    asyncio.run(proxy.feedback(feedback))
    asyncio.run(proxy.status(status_message((SECOND, 2))))
    proxy.feedback_pub.publish.assert_not_called()
    proxy.status_pub.publish.assert_not_called()
    assert cancellations(proxy) == [goal_info(SECOND)]
    state = proxy.action_goals[SECOND]
    assert state["cancel_requested_by_monitor"] and state["cancelled"]
    assert not state["cancel_requested_by_client"]
    assert not proxy.action_goals[FIRST]["cancel_requested_by_monitor"]
    assert observed(proxy)[4:] == [("feedback", SECOND), ("feedback", SECOND), ("status", None)]
    get_result(proxy, SECOND)
    assert set(proxy.action_goals) == {FIRST}


def test_feedback_during_goal_acceptance_does_not_lose_or_duplicate_cancellation(proxy):
    async def run():
        deny(proxy, "feedback")
        pending = asyncio.get_running_loop().create_future()
        proxy.clients["send_goal"].call_async.return_value = pending
        proxy.clients["cancel_goal"].call_async.side_effect = reply_with(cancel_reply(FIRST))
        request = SimpleNamespace(goal_id=goal_id(FIRST), goal=sentinel.goal)
        task = asyncio.create_task(proxy.send_goal(request, SimpleNamespace(accepted=False)))
        await asyncio.sleep(0)
        assert not task.done() and FIRST not in proxy.action_goals
        message = SimpleNamespace(goal_id=goal_id(FIRST), feedback=sentinel.feedback)
        await proxy.feedback(message)
        pending.set_result(SimpleNamespace(accepted=True))
        assert (await task).accepted
        assert proxy.action_goals[FIRST]["cancel_requested_by_monitor"]
        assert proxy.action_goals[FIRST]["cancelled"]
        await proxy.feedback(message)
        proxy.feedback_pub.publish.assert_not_called()
        assert cancellations(proxy) == [goal_info(FIRST)]

    asyncio.run(asyncio.wait_for(run(), timeout=2))


@pytest.mark.parametrize("event", ["result", "targeted-cancel", "cancel-all"])
def test_accepted_goal_is_not_reactivated_after_early_completion(proxy, event):
    async def run():
        pending = asyncio.get_running_loop().create_future()
        proxy.clients["send_goal"].call_async.return_value = pending
        request = SimpleNamespace(goal_id=goal_id(FIRST), goal=sentinel.goal)
        task = asyncio.create_task(proxy.send_goal(request, SimpleNamespace(accepted=False)))
        await asyncio.sleep(0)
        assert not task.done() and FIRST not in proxy.action_goals
        if event == "result":
            result = SimpleNamespace(status=4, result=sentinel.result)
            proxy.clients["get_result"].call_async.side_effect = reply_with(result)
            assert await proxy.get_result(SimpleNamespace(goal_id=goal_id(FIRST)), SimpleNamespace()) is result
        else:
            response = cancel_reply(FIRST)
            proxy.clients["cancel_goal"].call_async.side_effect = reply_with(response)
            selector = FIRST if event == "targeted-cancel" else ALL_GOALS
            cancel_request = SimpleNamespace(goal_info=goal_info(selector))
            assert await proxy.cancel_goal(cancel_request, cancel_reply()) is response
        pending.set_result(SimpleNamespace(accepted=True))
        assert (await task).accepted
        assert not proxy.action_goals and not proxy.starting and not proxy.pending

    asyncio.run(asyncio.wait_for(run(), timeout=2))


def test_unavailable_cancellation_service_never_exposes_blocked_feedback(proxy):
    assert start(proxy).accepted
    deny(proxy, "feedback")
    client = proxy.clients["cancel_goal"]
    client.wait_for_service.return_value = False
    message = SimpleNamespace(goal_id=goal_id(FIRST), feedback=sentinel.feedback)
    asyncio.run(proxy.feedback(message))
    proxy.feedback_pub.publish.assert_not_called()
    client.call_async.assert_not_called()
    assert not proxy.action_goals[FIRST]["cancelled"]
    assert observed(proxy)[-1] == ("feedback", FIRST)
    assert any(item.args[0] == "action_error" and item.args[1]["goal_id"] == FIRST
               for item in proxy.monitor._publish_status.call_args_list)


@pytest.mark.parametrize("first_reply", [
    cancel_reply(code=1), cancel_reply(), cancel_reply(SECOND)
], ids=["refused", "empty-acknowledgment", "different-goal"])
def test_unconfirmed_monitor_cancellation_retries_on_next_violation(proxy, first_reply):
    assert start(proxy).accepted
    deny(proxy, "feedback")
    client = proxy.clients["cancel_goal"]
    client.call_async.side_effect = reply_with(first_reply)
    message = SimpleNamespace(goal_id=goal_id(FIRST), feedback=sentinel.feedback)
    asyncio.run(proxy.feedback(message))
    assert not proxy.action_goals[FIRST]["cancelled"]
    assert not proxy.action_goals[FIRST]["cancel_requested_by_monitor"]
    assert proxy.monitor._publish_status.call_args.args[0] == "action_error"
    client.call_async.side_effect = reply_with(cancel_reply(FIRST))
    asyncio.run(proxy.feedback(message))
    assert proxy.action_goals[FIRST]["cancelled"]
    assert cancellations(proxy) == [goal_info(FIRST)] * 2
    proxy.feedback_pub.publish.assert_not_called()


def test_simultaneous_feedback_and_status_violations_do_not_duplicate_pending_cancel(proxy):
    assert start(proxy).accepted
    deny(proxy, "feedback", "status")

    async def run():
        pending = asyncio.get_running_loop().create_future()
        proxy.clients["cancel_goal"].call_async.return_value = pending
        message = SimpleNamespace(goal_id=goal_id(FIRST), feedback=sentinel.feedback)
        first = asyncio.create_task(proxy.feedback(message))
        second = asyncio.create_task(proxy.status(status_message((FIRST, 2))))
        await asyncio.sleep(0)
        assert cancellations(proxy) == [goal_info(FIRST)]
        assert not proxy.action_goals[FIRST]["cancelled"]
        pending.set_result(cancel_reply(FIRST))
        await asyncio.gather(first, second)
        assert proxy.action_goals[FIRST]["cancelled"]
        assert cancellations(proxy) == [goal_info(FIRST)]

    asyncio.run(asyncio.wait_for(run(), timeout=2))


def test_status_violation_cancels_distinct_goals_and_cannot_replay_suppressed_snapshot(proxy):
    assert start(proxy, FIRST).accepted and start(proxy, SECOND).accepted
    deny(proxy, "status")

    def acknowledge(request):
        key = bytes(request.goal_info.goal_id.uuid).hex()
        return reply_with(cancel_reply(key))(request)

    proxy.clients["cancel_goal"].call_async.side_effect = acknowledge
    snapshot = status_message((FIRST, 2), (SECOND, 1), (FIRST, 2), (ALL_GOALS, 1))
    asyncio.run(proxy.status(snapshot))
    proxy.check_servers()
    proxy.status_pub.publish.assert_not_called()
    assert observed(proxy)[4:] == [("status", None)]
    assert len(cancellations(proxy)) == 2
    assert goal_info(FIRST) in cancellations(proxy) and goal_info(SECOND) in cancellations(proxy)


@pytest.mark.parametrize("phase", ["feedback", "status", "goal_response"])
def test_zero_uuid_cannot_turn_a_targeted_intervention_into_cancel_all(proxy, phase):
    deny(proxy, phase)
    if phase == "feedback":
        asyncio.run(proxy.feedback(SimpleNamespace(goal_id=goal_id(ALL_GOALS), feedback=sentinel.feedback)))
        proxy.feedback_pub.publish.assert_not_called()
    elif phase == "status":
        asyncio.run(proxy.status(status_message((ALL_GOALS, 1))))
        proxy.status_pub.publish.assert_not_called()
    else:
        assert not start(proxy, ALL_GOALS).accepted
    assert not cancellations(proxy)


def test_failed_client_cancel_keeps_goal_and_success_removes_only_listed_ids(proxy):
    assert start(proxy, FIRST).accepted and start(proxy, SECOND).accepted
    client = proxy.clients["cancel_goal"]
    client.call_async.side_effect = reply_with(cancel_reply(code=1))
    assert cancel(proxy, FIRST).return_code == 1
    state = proxy.action_goals[FIRST]
    assert state["cancel_requested_by_client"]
    assert not state["cancelled"] and not state["cancel_requested_by_monitor"]
    client.call_async.side_effect = reply_with(cancel_reply(SECOND))
    assert cancel(proxy, ALL_GOALS).return_code == 0
    assert set(proxy.action_goals) == {FIRST}
    assert get_result(proxy, FIRST).status == 4
    assert not proxy.action_goals


@pytest.mark.parametrize("identifier,seconds,canceling", [
    (ALL_GOALS, 0, [SECOND, FIRST]),  # cancel all
    (ALL_GOALS, 42, [SECOND]),        # all accepted at or before a time
    (FIRST, 0, [FIRST]),              # exactly one goal
    (FIRST, 42, [FIRST, SECOND]),     # named goal plus those before a time
])
def test_cancel_scope_and_server_selected_goal_ids(proxy, identifier, seconds, canceling):
    client = proxy.clients["cancel_goal"]
    request = SimpleNamespace(goal_info=goal_info(identifier, seconds))
    response = cancel_reply(*canceling)
    client.call_async.side_effect = reply_with(response)

    def observe(interface, payload, phase, **kwargs):
        if phase == "cancel":
            client.call_async.assert_not_called()
        else:
            client.call_async.assert_called_once_with(request)
        return True

    proxy.monitor._handle_or_buffer.side_effect = observe
    assert asyncio.run(proxy.cancel_goal(request, cancel_reply())) is response
    assert client.call_async.call_args.args[0] is request
    assert observed(proxy) == [("cancel", identifier), ("cancel_response", identifier)]
    before, after = proxy.monitor._handle_or_buffer.call_args_list
    assert before.args[1] is request and after.args[1] is response
    assert after.kwargs["cancel_goal_info"] == request.goal_info


@pytest.mark.parametrize("code", [1, 2, 3], ids=["rejected", "unknown_goal", "already_terminated"])
def test_server_cancel_error_codes_are_preserved(proxy, code):
    request = SimpleNamespace(goal_info=goal_info(SECOND))
    response = cancel_reply(code=code)
    proxy.clients["cancel_goal"].call_async.side_effect = reply_with(response)
    assert asyncio.run(proxy.cancel_goal(request, cancel_reply())) is response
    assert observed(proxy) == [("cancel", SECOND), ("cancel_response", SECOND)]
    proxy.monitor._publish_status.assert_not_called()


@pytest.mark.parametrize("status", [0, 4, 5, 6], ids=["unknown", "succeeded", "canceled", "aborted"])
def test_repeated_result_requests_keep_status_and_payload(proxy, status):
    client = proxy.clients["get_result"]
    response = SimpleNamespace(status=status, result=sentinel.result)
    client.call_async.side_effect = reply_with(response)
    for _ in range(2):
        request = SimpleNamespace(goal_id=goal_id(FIRST))
        assert asyncio.run(proxy.get_result(request, SimpleNamespace())) is response
        assert client.call_async.call_args.args[0] is request
    assert observed(proxy) == [("result_request", FIRST), ("result", FIRST)] * 2
    assert proxy.monitor._handle_or_buffer.call_args.args[1] is response


def test_feedback_is_forwarded_unchanged_for_each_goal(proxy):
    for key in [FIRST, SECOND, FIRST]:
        message = SimpleNamespace(goal_id=goal_id(key), feedback=SimpleNamespace(values=array("i", [1, 2, 3])))
        asyncio.run(proxy.feedback(message))
        assert proxy.feedback_pub.publish.call_args.args[0] is message
        assert proxy.monitor._handle_or_buffer.call_args.args[1] is message
        assert observed(proxy)[-1] == ("feedback", key)
    assert proxy.feedback_pub.publish.call_count == 3


def test_status_is_one_event_per_snapshot_even_if_empty_or_unchanged(proxy):
    for snapshot in [
        [(FIRST, 1), (SECOND, 2)],
        [(FIRST, 1), (SECOND, 2)],
        [(SECOND, 2), (FIRST, 1)],
        [(FIRST, 2), (SECOND, 5)],
        [(FIRST, 2)],
        [],
        [(FIRST, 2)],
    ]:
        message = status_message(*snapshot)
        asyncio.run(proxy.status(message))
        assert proxy.status_pub.publish.call_args.args[0] is message
        assert observed(proxy)[-1] == ("status", None)
        assert proxy.monitor._handle_or_buffer.call_args.args[1] is message
    assert proxy.status_pub.publish.call_count == proxy.monitor._handle_or_buffer.call_count == 7


@pytest.mark.parametrize("request_result", [True, False], ids=["client-requests-result", "status-only-client"])
def test_early_status_replayed_after_acceptance_without_extra_oracle_event(proxy, request_result):
    snapshot = status_message((FIRST, 2))
    asyncio.run(proxy.status(snapshot))
    assert start(proxy).accepted
    if request_result:
        get_result(proxy)
    else:
        proxy.check_servers()
    assert proxy.status_pub.publish.call_args_list == [call(snapshot), call(snapshot)]
    proxy.check_servers()
    assert proxy.status_pub.publish.call_count == 2
    assert observed(proxy).count(("status", None)) == 1


def test_same_uuid_on_two_actions_keeps_distinct_state_and_result_channels(proxy):
    monitor = proxy.monitor
    interface = dict(proxy.interface, name="/fleet/r2/pick", remapped_name="/fleet/r2/pick_mon")
    other = ActionProxy(monitor, interface, ACTION_TYPE)
    assert start(proxy).accepted and start(other).accepted
    assert FIRST in proxy.action_goals and FIRST in other.action_goals
    snapshot = status_message((FIRST, 2))
    asyncio.run(proxy.status(snapshot))
    asyncio.run(other.status(snapshot))
    asyncio.run(proxy.status(snapshot))
    assert [item.args[0] for item in monitor._handle_or_buffer.call_args_list[-3:]] == [
        proxy.interface, other.interface, proxy.interface,
    ]
    proxy.status_pub.publish.assert_has_calls([call(snapshot), call(snapshot)])
    other.status_pub.publish.assert_called_once_with(snapshot)

    responses = [SimpleNamespace(status=4, result=sentinel.first), SimpleNamespace(status=6, result=sentinel.second)]
    proxy.clients["get_result"].call_async.side_effect = reply_with(responses[0])
    other.clients["get_result"].call_async.side_effect = reply_with(responses[1])

    async def get_both():
        return await asyncio.gather(*[
            relay.get_result(SimpleNamespace(goal_id=goal_id(FIRST)), SimpleNamespace())
            for relay in (proxy, other)
        ])

    assert asyncio.run(get_both()) == responses
    assert not proxy.action_goals and not other.action_goals
    results = [
        (item.args[0], item.kwargs["goal_id"], item.args[1].status)
        for item in monitor._handle_or_buffer.call_args_list if item.args[2] == "result"
    ]
    assert results == [(proxy.interface, FIRST, 4), (other.interface, FIRST, 6)]


def test_slow_result_allows_concurrent_cancellation_and_reverse_completion(proxy):
    async def run():
        pending = [asyncio.get_running_loop().create_future() for _ in range(2)]
        proxy.clients["get_result"].call_async.side_effect = pending
        tasks = [
            asyncio.create_task(proxy.get_result(SimpleNamespace(goal_id=goal_id(key)), SimpleNamespace()))
            for key in (FIRST, SECOND)
        ]
        await asyncio.sleep(0)
        assert not any(task.done() for task in tasks)
        proxy.clients["cancel_goal"].call_async.side_effect = reply_with(cancel_reply(FIRST))
        await proxy.cancel_goal(SimpleNamespace(goal_info=goal_info(FIRST)), cancel_reply())
        pending[1].set_result(SimpleNamespace(status=4, result=sentinel.second))
        assert (await tasks[1]).result is sentinel.second
        assert not tasks[0].done()
        pending[0].set_result(SimpleNamespace(status=5, result=sentinel.first))
        assert (await tasks[0]).result is sentinel.first

    asyncio.run(asyncio.wait_for(run(), timeout=2))
    assert observed(proxy) == [
        ("result_request", FIRST), ("result_request", SECOND), ("cancel", FIRST), ("cancel_response", FIRST),
        ("result", SECOND), ("result", FIRST),
    ]
    assert not proxy.pending


@pytest.mark.parametrize("reason", ["disconnected", "discovery_error"])
def test_watchdog_releases_only_calls_to_the_lost_service(proxy, reason):
    async def run():
        assert proxy.monitor.create_timer.call_args.kwargs["callback_group"] is proxy.monitor.callback_group
        check = proxy.monitor.create_timer.call_args.args[1]
        result_client = proxy.clients["get_result"]
        goal_client = proxy.clients["send_goal"]
        pending_result = asyncio.get_running_loop().create_future()
        pending_goal = asyncio.get_running_loop().create_future()
        result_client.call_async.return_value = pending_result
        goal_client.call_async.return_value = pending_goal
        result_client.service_is_ready.return_value = True
        goal_client.service_is_ready.return_value = True
        fallback = SimpleNamespace(status=0)
        result = asyncio.create_task(proxy.get_result(SimpleNamespace(goal_id=goal_id(FIRST)), fallback))
        request = SimpleNamespace(goal_id=goal_id(SECOND), goal=sentinel.goal)
        goal = asyncio.create_task(proxy.send_goal(request, SimpleNamespace(accepted=False)))
        await asyncio.sleep(0)
        for _ in range(200):
            check()
        assert not pending_result.done() and not pending_goal.done()
        if reason == "disconnected":
            result_client.service_is_ready.return_value = False
        else:
            result_client.service_is_ready.side_effect = RuntimeError("discovery error")
        check()
        assert pending_result.cancelled()
        assert await result is fallback
        proxy.monitor._publish_status.assert_called_once()
        assert proxy.monitor._publish_status.call_args.args[1]["goal_id"] == FIRST
        assert not pending_goal.done()
        pending_goal.set_result(SimpleNamespace(accepted=True))
        # The response may already be available when discovery reports loss.
        goal_client.service_is_ready.return_value = False
        check()
        assert (await goal).accepted
        assert not proxy.pending

    asyncio.run(asyncio.wait_for(run(), timeout=2))


def test_new_goal_can_be_accepted_after_server_recovery(proxy):
    client = proxy.clients["send_goal"]
    client.wait_for_service.side_effect = [False, True]
    client.call_async.side_effect = reply_with(SimpleNamespace(accepted=True))
    first = SimpleNamespace(goal_id=goal_id(FIRST), goal=sentinel.first)
    second = SimpleNamespace(goal_id=goal_id(SECOND), goal=sentinel.second)
    assert not asyncio.run(proxy.send_goal(first, SimpleNamespace(accepted=False))).accepted
    assert asyncio.run(proxy.send_goal(second, SimpleNamespace(accepted=False))).accepted
    client.call_async.assert_called_once_with(second)
    assert observed(proxy) == [("goal", FIRST), ("goal", SECOND), ("goal_response", SECOND)]
    assert not proxy.pending


@pytest.mark.parametrize("endpoint", ["send_goal", "get_result", "cancel_goal"])
@pytest.mark.parametrize("failure", ["unavailable", "lookup_error", "send_error", "reply_error", "lost_reply"])
def test_failed_calls_report_diagnostic_without_inventing_a_server_reply(proxy, endpoint, failure):
    client = proxy.clients[endpoint]
    if failure == "unavailable":
        client.wait_for_service.return_value = False
    elif failure == "lookup_error":
        client.wait_for_service.side_effect = RuntimeError("discovery failed")
    elif failure == "send_error":
        client.call_async.side_effect = RuntimeError("send failed")
    elif failure == "reply_error":
        client.call_async.side_effect = reply_with(RuntimeError("reply failed"))
    else:
        # A cancelled Humble rclpy Future can resolve to None.
        client.call_async.side_effect = reply_with(None)

    request = SimpleNamespace(goal_id=goal_id(FIRST), goal=sentinel.goal, goal_info=goal_info(FIRST))
    fallback = SimpleNamespace(
        accepted=False, status=0, result=sentinel.empty, ERROR_REJECTED=1, return_code=0, goals_canceling=[]
    )
    reply = asyncio.run(getattr(proxy, endpoint)(request, fallback))
    assert reply is fallback
    if endpoint == "cancel_goal":
        assert reply.return_code == reply.ERROR_REJECTED
    if failure in ("unavailable", "lookup_error"):
        client.call_async.assert_not_called()
    proxy.monitor._publish_status.assert_called_once()
    status, info = proxy.monitor._publish_status.call_args.args
    assert status == "action_error"
    assert info["error"] and info["endpoint"] == endpoint
    assert info["interface"] == proxy.interface["name"] and info["goal_id"] == FIRST
    direction = {"send_goal": "goal", "get_result": "result_request", "cancel_goal": "cancel"}[endpoint]
    assert observed(proxy) == [(direction, FIRST)]
    assert not proxy.pending


def test_terminal_goal_expires_without_a_result_request(proxy):
    assert start(proxy, FIRST).accepted and start(proxy, SECOND).accepted
    asyncio.run(proxy.status(status_message((FIRST, 4), (SECOND, 2))))
    assert set(proxy.action_goals) == {FIRST, SECOND}
    asyncio.run(proxy.status(status_message((SECOND, 2))))
    assert set(proxy.action_goals) == {SECOND}


def test_send_goal_only_interlock_does_not_accumulate_unreachable_state(proxy):
    node = proxy.monitor
    node.ros_types = {"send": sentinel.SendGoalService}
    other = ActionProxy(node, {"name": "/arm"}, None, {"send_goal": {"type_fqn": "send"}})
    assert other.topic_group is not proxy.topic_group
    assert start(other).accepted
    assert not other.starting and not other.action_goals
