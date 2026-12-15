"""Nav2 and MoveIt interlock from Paltrinieri and Ferrando, FMAS 2026.

Adapted from the ROSMonitoring ros2 branch, examples/clearpath_nav_arm.
Copyright (c) 2020 Angelo Ferrando, MIT license (see repository LICENSE).
"""

import math


PROPERTY = (
    "(({nav_request: true} -> ({arm_stowed: true} or {arm_carry: true})) and "
    "({arm_request: true} -> {navigation_active: false}) and "
    "({gripper_open_request: true} -> {navigation_active: false}))"
)

NAV_ACTION = "/a200_0000/navigate_to_pose"
ARM_ACTION = "/a200_0000/arm_0_joint_trajectory_controller/follow_joint_trajectory"
GRIPPER_ACTION = "/a200_0000/arm_0_gripper_controller/gripper_cmd"
JOINT_STATE_TOPIC = "/a200_0000/monitor_joint_states"
ARM_JOINTS = tuple(f"arm_0_joint_{index}" for index in range(1, 7))
STOW_POSITIONS = (0.0, math.pi / 4, 5 * math.pi / 6, math.pi / 2, math.pi / 4, -math.pi / 2)
CARRY_POSITIONS = (0.0, 0.0, 1.0, math.pi / 2, 1.8, -math.pi / 2)

predicates = dict(
    time=0,
    arm_stowed=False,
    arm_carry=False,
    navigation_active=False,
    nav_request=False,
    arm_request=False,
    gripper_open_request=False,
)


def abstract_message(message):
    """Update persistent arm and navigation state and classify this request."""
    kind = message.get("event_kind")
    action = message.get("action_name")
    if message.get("topic") == JOINT_STATE_TOPIC:
        positions = dict(zip(message.get("name", []), message.get("position", [])))

        def arm_is_at(expected):
            return all(
                name in positions and abs(positions[name] - value) < 0.05
                for name, value in zip(ARM_JOINTS, expected)
            )

        predicates["arm_stowed"] = arm_is_at(STOW_POSITIONS)
        predicates["arm_carry"] = arm_is_at(CARRY_POSITIONS)

    if action == NAV_ACTION:
        if kind == "status":
            statuses = {item.get("status", 0) for item in message.get("status_list", [])}
            if statuses.intersection({1, 2, 3}):
                predicates["navigation_active"] = True
            elif statuses.intersection({4, 5, 6}):
                predicates["navigation_active"] = False
        if kind == "start_action_response" and message.get("response", {}).get("accepted", False):
            predicates["navigation_active"] = True

    starting = kind == "start_action_request"
    predicates["nav_request"] = starting and action == NAV_ACTION
    predicates["arm_request"] = starting and action == ARM_ACTION
    predicates["gripper_open_request"] = (
        starting and action == GRIPPER_ACTION
        and message.get("request", {}).get("goal", {}).get("command", {}).get("position", 1.0) < 0.1
    )
    predicates["time"] = message.get("time", predicates["time"])
    return predicates
