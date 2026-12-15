class ActionProxy:
    """Relay the five actionlib topics, retaining the original goal IDs."""

    def __init__(self, monitor, interface, action_type):
        import rospy
        from actionlib_msgs.msg import GoalID, GoalStatusArray

        self.monitor = monitor
        self.interface = interface
        self.states = {}
        original = interface["name"] + "/"
        proxy = interface["remapped_name"] + "/"
        spec = action_type()
        goal_type = type(spec.action_goal)
        feedback_type = type(spec.action_feedback)
        self.result_type = type(spec.action_result)
        self.goal_pub = rospy.Publisher(original + "goal", goal_type, queue_size=100)
        self.cancel_pub = rospy.Publisher(original + "cancel", GoalID, queue_size=100)
        self.feedback_pub = rospy.Publisher(proxy + "feedback", feedback_type, queue_size=100)
        self.result_pub = rospy.Publisher(proxy + "result", self.result_type, queue_size=100)
        self.status_pub = rospy.Publisher(proxy + "status", GoalStatusArray, queue_size=50)
        rospy.Subscriber(original + "feedback", feedback_type, self.feedback)
        rospy.Subscriber(original + "result", self.result_type, self.result)
        rospy.Subscriber(original + "status", GoalStatusArray, self.status)
        rospy.Subscriber(proxy + "goal", goal_type, self.goal)
        rospy.Subscriber(proxy + "cancel", GoalID, self.cancel)

    def observe(self, goal_id, direction, payload, **metadata):
        return self.monitor._handle_or_buffer(
            self.interface, payload, direction, goal_id=goal_id.id, **metadata
        )

    def goal(self, message):
        import rospy
        from actionlib_msgs.msg import GoalStatus

        if not self.observe(message.goal_id, "goal", message.goal):
            reason = "Goal blocked by ROSMonitoring"
        elif not self.goal_pub.get_num_connections():
            reason = "Action server unavailable"
            self.monitor._publish_status("action_error", {
                "interface": self.interface["name"], "endpoint": "goal", "error": reason,
                "goal_id": message.goal_id.id,
            })
        else:
            self.goal_pub.publish(message)
            return
        # A dropped goal would leave an actionlib client waiting indefinitely.
        rejection = self.result_type()
        rejection.header.stamp = rospy.Time.now()
        rejection.status.goal_id = message.goal_id
        rejection.status.status = GoalStatus.REJECTED
        rejection.status.text = reason
        self.result_pub.publish(rejection)

    def cancel(self, message):
        self.cancel_pub.publish(message)
        self.observe(message, "cancel", {"before": message.stamp})

    def feedback(self, message):
        self.observe(message.status.goal_id, "feedback", message.feedback)
        self.feedback_pub.publish(message)

    def result(self, message):
        self.observe(message.status.goal_id, "result", message.result, goal_status=message.status.status)
        self.result_pub.publish(message)

    def status(self, message):
        self.status_pub.publish(message)
        states = {}
        for entry in message.status_list:
            key = entry.goal_id.id
            states[key] = entry.status
            if self.states.get(key) != entry.status:
                self.observe(entry.goal_id, "status", entry.status)
        self.states = states
