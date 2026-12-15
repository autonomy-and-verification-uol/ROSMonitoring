"""ROS 2 action protocol and oracle events from Paltrinieri & Ferrando, §§3.1–3.3."""

import asyncio
import json
import threading
import time


# Internal dashboard direction -> ROS endpoint and student oracle event kind.
ACTION_PHASES = {
    "goal": ("send_goal", "start_action_request"),
    "goal_response": ("send_goal", "start_action_response"),
    "result_request": ("get_result", "get_result_request"),
    "result": ("get_result", "get_result_response"),
    "cancel": ("cancel_goal", "cancel_action_request"),
    "cancel_response": ("cancel_goal", "cancel_action_response"),
    "feedback": ("feedback", "feedback"),
    "status": ("status", "status"),
}


def action_event(interface, direction, payload, goal_id, cancel_goal_info):
    """Use the same envelope for a whole action and explicitly selected endpoints."""
    endpoint, kind = ACTION_PHASES[direction]
    name = interface["legacy_name"]
    if interface.get("action_endpoint"):
        name = name.rsplit("/_action/", 1)[0]
    channel = name + "/_action/" + endpoint
    event = {"action_name": name, "event_kind": kind}
    if endpoint in ("feedback", "status"):
        event.update(payload)
        event["topic"] = channel
    else:
        event["service"] = channel
        event["request" if kind.endswith("_request") else "response"] = payload
    if goal_id is not None:
        # Keep the request UUID even on replies that have no UUID field.
        event["goal_id"] = {"uuid": list(bytes.fromhex(goal_id))}
        event["goal_id_key"] = json.dumps(event["goal_id"], sort_keys=True)
    if endpoint == "cancel_goal":
        event["cancel_goal_info"] = payload.get("goal_info", cancel_goal_info)
    if kind == "status":
        event["goal_ids"] = [s["goal_info"]["goal_id"] for s in payload["status_list"]]
    elif kind == "cancel_action_response":
        event["goal_ids"] = [g["goal_id"] for g in payload["goals_canceling"]]
    if "goal_ids" in event:
        event["goal_id_keys"] = [json.dumps(uid, sort_keys=True) for uid in event["goal_ids"]]
    return event


class ActionProxy:
    """One action's endpoints share goal state, even when declared separately."""

    def __init__(self, monitor, interface, action_type, endpoints=None):
        from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
        from rclpy.qos import qos_profile_action_status_default

        self.monitor = monitor
        self.interface = interface
        self.clients = {}
        self.pending = {}
        self.pending_lock = threading.Lock()
        self.status_lock = threading.Lock()
        self.latest_status = None
        self.terminal = set()
        self.accepted = set()
        self.action_goals = {}
        self.starting = {}
        self.status_pub = self.feedback_pub = None
        self.endpoints = endpoints or {}
        if endpoints is None:
            impl = action_type.Impl
            types = {
                "send_goal": impl.SendGoalService,
                "get_result": impl.GetResultService,
                "cancel_goal": impl.CancelGoalService,
                "feedback": impl.FeedbackMessage,
                "status": impl.GoalStatusMessage,
            }
        else:
            types = {key: monitor.ros_types[item["type_fqn"]] for key, item in endpoints.items()}
        self.cancel_type = types.get("cancel_goal")
        # A topic callback can await cancellation. Preserve snapshot order
        # without occupying the timer or another action's callback group.
        self.topic_group = MutuallyExclusiveCallbackGroup()
        group = monitor.callback_group
        # The student launch files remap service clients and topic publishers
        # separately. The standalone CLI can also connect to a single /name_mon.
        split = endpoints is not None or interface.get("clients") or interface.get("servers")
        for endpoint, ros_type in types.items():
            original = interface["name"] + "/_action/" + endpoint
            proxy = original + "_mon" if split else interface["remapped_name"] + "/_action/" + endpoint
            callback = getattr(self, endpoint)
            if endpoint not in ("feedback", "status"):
                self.clients[endpoint] = monitor.create_client(ros_type, original, callback_group=group)
                monitor.create_service(ros_type, proxy, callback, callback_group=group)
                continue
            topic = self.endpoints.get(endpoint, {})
            source, target = original, proxy
            if interface.get("servers") or topic.get("publishers"):
                source, target = proxy, original
            elif split and not topic.get("subscribers"):
                target = None  # passive observation on the original topic
            qos = qos_profile_action_status_default if endpoint == "status" else 1000
            if target:
                setattr(self, endpoint + "_pub", monitor.create_publisher(ros_type, target, qos))
            monitor.create_subscription(ros_type, source, callback, qos, callback_group=self.topic_group)
        if self.clients:
            monitor.create_timer(0.5, self.check_servers, callback_group=group)

    def observe(self, goal_id, direction, payload, **metadata):
        endpoint, _ = ACTION_PHASES[direction]
        return self.monitor._handle_or_buffer(
            self.endpoints.get(endpoint, self.interface), payload, direction,
            goal_id=bytes(goal_id.uuid).hex() if goal_id is not None else None, **metadata
        )

    def check_servers(self):
        # Also serve clients which track progress without requesting a result.
        self.replay_status()
        with self.pending_lock:
            requests = list(self.pending.items())
        for future, client in requests:
            if future.done():
                continue
            try:
                available = client.service_is_ready()
            except Exception:
                available = False
            if not available:
                future.cancel()

    def report_error(self, endpoint, goal_id, error):
        self.monitor._publish_status("action_error", {
            "interface": self.interface["name"], "endpoint": endpoint, "error": error,
            "goal_id": bytes(goal_id.uuid).hex(),
        })

    async def forward(self, endpoint, request, goal_id):
        client = self.clients[endpoint]
        try:
            if not client.wait_for_service(timeout_sec=2.0):
                raise RuntimeError("server unavailable")
            future = client.call_async(request)
            with self.pending_lock:
                self.pending[future] = client
            try:
                reply = await future
            finally:
                with self.pending_lock:
                    self.pending.pop(future, None)
            if reply is not None:
                return reply
            error = "no reply from action server"
        except (Exception, asyncio.CancelledError) as exc:
            error = str(exc) or "action service call cancelled"
        self.report_error(endpoint, goal_id, error)
        return None

    async def cancel_reported_goal(self, goal_id):
        # The null UUID is a broadcast selector. Never manufacture a cancel-all
        # from a feedback/status message or a rejected acceptance.
        key = bytes(goal_id.uuid).hex()
        if not any(goal_id.uuid) or self.cancel_type is None:
            self.report_error("cancel_goal", goal_id, "no target UUID or cancel endpoint configured")
            return
        with self.status_lock:
            state = self.action_goals.get(key, self.starting.get(key))
            if state is not None:
                if state["cancel_requested_by_monitor"]:
                    return
                state["cancel_requested_by_monitor"] = True
        request = self.cancel_type.Request()
        request.goal_info.goal_id = goal_id
        reply = await self.forward("cancel_goal", request, goal_id)
        success = reply is not None and reply.return_code == 0 and any(
            bytes(g.goal_id.uuid).hex() == key for g in reply.goals_canceling
        )
        if state is not None:
            with self.status_lock:
                state["cancelled"] = success
                if not success:
                    state["cancel_requested_by_monitor"] = False  # allow a retry
        if reply is not None and not success:
            self.report_error("cancel_goal", goal_id, "server did not confirm monitor cancellation")

    async def send_goal(self, request, response):
        uid = request.goal_id
        if not self.observe(uid, "goal", request):
            response.accepted = False
            return response
        # Feedback can arrive before the send_goal response. Keep provisional
        # state separate so it cannot count as a server/oracle-approved goal.
        key = bytes(uid.uuid).hex()
        state = {
            "action_name": self.interface["name"], "time": time.time(),
            "cancel_requested_by_client": False, "cancel_requested_by_monitor": False,
            "cancelled": False, "done": False,
        }
        with self.status_lock:
            self.starting[key] = state
        try:
            reply = await self.forward("send_goal", request, uid)
            if reply is None or not self.observe(uid, "goal_response", reply):
                if reply is not None and reply.accepted:
                    await self.cancel_reported_goal(uid)
                response.accepted = False
                return response
            if reply.accepted:
                with self.status_lock:
                    # Send-goal-only interlocks have no future endpoint
                    # through which to finalize or use an accepted goal.
                    if not state["done"] and ("get_result" in self.clients or self.cancel_type is not None):
                        self.action_goals[key] = state
                    if self.status_pub is not None:
                        self.accepted.add(bytes(uid.uuid))
            return reply
        finally:
            with self.status_lock:
                if self.starting.get(key) is state:
                    self.starting.pop(key)

    def finish_goal(self, uid):
        key = bytes(uid.uuid).hex()
        with self.status_lock:
            self.action_goals.pop(key, None)
            # A second client may request a result or cancel all goals while
            # the first client's acceptance response is still in flight.
            if key in self.starting:
                self.starting[key]["done"] = True

    async def get_result(self, request, response):
        uid = request.goal_id
        # The client now has the handle. Humble ignores statuses arriving
        # before acceptance, which can otherwise prevent CLI cancellation.
        self.replay_status(bytes(uid.uuid))
        if not self.observe(uid, "result_request", request):
            response.status = 0  # GoalStatus.STATUS_UNKNOWN
            return response
        reply = await self.forward("get_result", request, uid)
        if reply is None:
            return response
        if not self.observe(uid, "result", reply):
            response.status = 6  # GoalStatus.STATUS_ABORTED, with an empty result
            return response
        self.finish_goal(uid)
        return reply

    async def cancel_goal(self, request, response):
        uid = request.goal_info.goal_id
        if not self.observe(uid, "cancel", request):
            response.return_code = response.ERROR_REJECTED
            return response
        with self.status_lock:
            state = self.action_goals.get(bytes(uid.uuid).hex())
            if state is not None:
                state["cancel_requested_by_client"] = True
        reply = await self.forward("cancel_goal", request, uid)
        if reply is None or not self.observe(uid, "cancel_response", reply, cancel_goal_info=request.goal_info):
            if reply is not None:
                # Replay the *original* selector, including timestamp and wildcards.
                await self.forward("cancel_goal", request, uid)
            response.return_code = response.ERROR_REJECTED
            return response
        if reply.return_code == 0:
            for info in reply.goals_canceling:
                self.finish_goal(info.goal_id)
        return reply

    async def feedback(self, message):
        if not self.observe(message.goal_id, "feedback", message):
            await self.cancel_reported_goal(message.goal_id)
        elif self.feedback_pub is not None:
            self.feedback_pub.publish(message)

    def replay_status(self, goal_id=None):
        with self.status_lock:
            if not self.accepted or (goal_id is not None and goal_id not in self.accepted):
                return
            if goal_id is None:
                self.accepted.clear()
            else:
                self.accepted.remove(goal_id)
            if self.latest_status is not None:
                self.status_pub.publish(self.latest_status)

    async def status(self, message):
        allowed = self.observe(None, "status", message)
        states = {bytes(s.goal_info.goal_id.uuid).hex(): s for s in message.status_list}
        with self.status_lock:
            # Clients need not request results. Once the server expires a
            # terminal goal from its snapshot, its cached result is gone.
            for key in self.terminal.difference(states):
                self.action_goals.pop(key, None)
            self.terminal = {key for key, entry in states.items() if entry.status in (4, 5, 6)}
            self.latest_status = message if allowed else None
            if allowed and self.status_pub is not None:
                self.status_pub.publish(message)
        if not allowed:
            for entry in states.values():
                await self.cancel_reported_goal(entry.goal_info.goal_id)
