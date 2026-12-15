import pytest

from rosmonitoring.config import ConfigError, parse_config
from rosmonitoring.generator import render_project


def test_parse_legacy_ordered_topic_and_service():
    config = parse_config(
        {
            "monitors": [
                {
                    "monitor": {
                        "id": "monitor_0",
                        "log": "./log.jsonl",
                        "oracle": {"url": "127.0.0.1", "port": 8080, "action": "nothing"},
                        "topics": [
                            {
                                "name": "chatter",
                                "type": "std_msgs.msg.String",
                                "action": "filter",
                                "publishers": ["talker"],
                                "ordered": True,
                            }
                        ],
                        "services": [
                            {
                                "name": "add_two_ints",
                                "type": "example_interfaces.srv.AddTwoInts",
                                "action": "log",
                            }
                        ],
                    }
                }
            ]
        },
        ros_version="ros1",
    )

    monitor = config.monitors[0]
    assert config.ros_version == "ros1"
    assert monitor.oracle.websocket_url == "ws://127.0.0.1:8080"
    assert monitor.topics[0].normalized_name == "/chatter"
    assert monitor.topics[0].remapped_name == "/chatter_mon"
    assert monitor.topics[0].ordering.enabled is True
    assert monitor.services[0].kind == "service"


def test_parse_status_disabled_and_ordering_dictionary():
    config = parse_config(
        {
            "ros_version": "ros2",
            "monitors": [
                {
                    "monitor": {
                        "id": "m0",
                        "log": "./m0.jsonl",
                        "status": {"enabled": False, "log": "./status.jsonl"},
                        "topics": [
                            {
                                "name": "/robot/pose",
                                "type": "geometry_msgs.msg.PoseStamped",
                                "ordering": {"enabled": True, "max_delay_ms": 50},
                            }
                        ],
                    }
                }
            ],
        }
    )

    monitor = config.monitors[0]
    assert monitor.status.enabled is False
    assert monitor.status.log == "./status.jsonl"
    assert monitor.topics[0].ordering.enabled is True
    assert monitor.topics[0].ordering.max_delay_ms == 50
    assert monitor.topics[0].python_name == "robot_pose"


def test_invalid_action_is_rejected():
    with pytest.raises(ConfigError):
        parse_config(
            {
                "monitors": [
                    {
                        "monitor": {
                            "id": "bad",
                            "log": "./log.jsonl",
                            "topics": [{"name": "x", "type": "std_msgs.msg.String", "action": "drop"}],
                        }
                    }
                ]
            }
        )


def test_invalid_ros_version_monitor_id_and_empty_monitor_are_rejected():
    with pytest.raises(ConfigError):
        parse_config({"ros_version": "ros3", "monitors": [{"monitor": {"id": "m", "log": "./m.jsonl"}}]})

    with pytest.raises(ConfigError):
        parse_config(
            {
                "monitors": [
                    {
                        "monitor": {
                            "id": "not-valid-name",
                            "log": "./m.jsonl",
                            "topics": [{"name": "x", "type": "pkg.msg.T"}],
                        }
                    }
                ]
            }
        )

    with pytest.raises(ConfigError):
        parse_config({"monitors": [{"monitor": {"id": "empty", "log": "./m.jsonl"}}]})


def test_configuration_matrix_renders_supported_ros_interface_combinations():
    rendered = 0
    ordering_variants = [
        {},
        {"ordered": True},
        {"ordering": {"enabled": True, "max_delay_ms": 25}},
    ]

    for ros_version in ("ros1", "ros2"):
        types = {
            "topic": "std_msgs.msg.String",
            "service": "std_srvs.srv.SetBool",
            "action": "example_interfaces.action.Fibonacci" if ros_version == "ros2" else "actionlib.msg.TestAction",
        }
        for kind, ros_type in types.items():
            for action in ("log", "filter"):
                for ordering in ordering_variants:
                    for has_oracle in (False, True):
                        for status_enabled in (False, True):
                            interface = {
                                "name": f"{kind}_{action}",
                                "type": ros_type,
                                "action": action,
                                **ordering,
                            }
                            if kind == "topic" and action == "filter":
                                interface["publishers"] = ["source"]
                            monitor = {
                                "id": f"{ros_version}_{kind}_{action}_{rendered}",
                                "log": "./events.jsonl",
                                "status": {"enabled": status_enabled, "log": "./status.jsonl"},
                                f"{kind}s": [interface],
                            }
                            if has_oracle:
                                monitor["oracle"] = {"url": "127.0.0.1", "port": 8080, "action": "nothing"}
                            config = parse_config({"ros_version": ros_version, "monitors": [{"monitor": monitor}]})
                            files = render_project(config, ros_version)
                            rendered_paths = {item.path.as_posix() for item in files}
                            assert "monitor/package.xml" in rendered_paths
                            if ros_version == "ros2":
                                assert any(path.startswith("monitor/monitor/") for path in rendered_paths)
                            else:
                                assert any(path.startswith("monitor/src/") for path in rendered_paths)
                            rendered += 1

    assert rendered == 144


@pytest.mark.parametrize("version,invalid_type", [
    ("ros1", "example_interfaces.action.Fibonacci"),
    ("ros1", "actionlib.msg.TestGoal"),
    ("ros2", "actionlib.msg.TestAction"),
    ("ros2", "example_interfaces.srv.AddTwoInts"),
    ("ros2", "Fibonacci"),
])
def test_invalid_action_type(version, invalid_type):
    with pytest.raises(ConfigError, match="action"):
        parse_config({"monitors": [{
            "id": "test", "log": "test.jsonl",
            "actions": [{"name": "count", "type": invalid_type}],
        }]}, ros_version=version)


@pytest.mark.parametrize("invalid", [
    {"name": ""}, {"name": "/"}, {"name": "a//"}, {"name": "a//b"}, {"name": "/1run"},
    {"name": "bad name"}, {"name": "~/private"}, {"type": None}, {"type": "demo.action.class"},
    {"type": "demo.action.1Move"}, {"type": "demo/action/Run"}, {"action": "block"},
    {"ordering": "enabled"}, {"ordering": {"max_delay_ms": "fast"}},
    {"ordering": {"max_delay_ms": -1}}, {"ordering": {"max_delay_ms": 0.5}},
])
def test_invalid_action_entries_are_rejected(invalid):
    action = {"name": "run", "type": "demo.action.Run", **invalid}
    with pytest.raises(ConfigError):
        parse_config({"monitors": [{"id": "m", "log": "events", "actions": [action]}]})


@pytest.mark.parametrize("invalid", [
    {"id": "__init__"}, {"id": "class"}, {"warning": "yes"},
    {"actions": True}, {"actions": {}}, {"actions": [None]}, {"actions": ["run"]},
    {"oracle": {"timeout": float("inf")}}, {"oracle": {"timeout": None}},
    {"oracle": {"timeout": 0}}, {"oracle": {"timeout": -1}},
    {"oracle": {"port": "invalid"}}, {"oracle": {"port": 0}}, {"oracle": {"port": 65536}},
    {"status": "disabled"},
])
def test_bad_monitor_settings_fail_validation(invalid):
    raw = {"id": "monitor", "log": "events",
           "actions": [{"name": "run", "type": "demo.action.Run"}], **invalid}
    with pytest.raises(ConfigError):
        parse_config({"monitors": [raw]})


def test_repeated_monitor_or_action_does_not_silently_replace_a_filter():
    action = {"name": "run", "type": "demo.action.Run", "action": "filter"}
    monitor = {"id": "m", "log": "events", "actions": [action]}
    with pytest.raises(ConfigError, match="duplicate monitor"):
        parse_config({"monitors": [monitor, {**monitor, "log": "other"}]})
    monitor["actions"].append({**action, "name": "/run", "action": "log"})
    with pytest.raises(ConfigError, match="duplicate action"):
        parse_config({"monitors": [monitor]})


@pytest.mark.parametrize("bad", [
    {"clients": "driver"}, {"servers": [1]}, {"servers": [""]}, {"clients": []},
    {"servers": ["undefined"]}, {"servers": ["controller"], "action": "filter"},
])
def test_bad_ros2_action_remap_declarations(bad):
    with pytest.raises(ConfigError):
        parse_config({"ros_version": "ros2", "nodes": [{"name": "controller", "path": "app.xml"}],
                      "monitors": [{"id": "m", "log": "events",
                                    "actions": [{"name": "move", "type": "demo.action.Move", **bad}]}]})


@pytest.mark.parametrize("endpoint,ros_type,kind", [
    ("send_goal", "demo.action.Move", "services"),
    ("get_result", "demo.action.Move_SendGoal", "services"),
    ("cancel_goal", "std_srvs.srv.SetBool", "services"),
    ("status", "std_msgs.msg.String", "topics"),
    ("feedback", "demo.action.Move", "topics"),
    ("feedback", "demo.action.Move_FeedbackMessage", "services"),
    ("send_goal", "demo.action.Move_SendGoal", "topics"),
])
def test_ros2_endpoint_type_and_channel_validation(endpoint, ros_type, kind):
    with pytest.raises(ConfigError):
        parse_config({"monitors": [{"id": "m", "log": "events", kind: [
            {"name": "/move/_action/" + endpoint, "type": ros_type}]}]}, ros_version="ros2")


@pytest.mark.parametrize("other", [
    {"actions": [{"name": "/move/", "type": "demo.action.Move"}]},
    {"services": [{"name": "/move/_action/send_goal", "type": "demo.action.Pick_SendGoal"}]},
    {"topics": [{"name": "move/_action/feedback", "type": "demo.action.Move_FeedbackMessage"}]},
])
def test_duplicate_or_inconsistent_action_channel_rejected(other):
    raw = {"id": "m", "log": "events", "topics": [
        {"name": "/move/_action/feedback", "type": "demo.action.Move_FeedbackMessage"}]}
    for kind, entries in other.items():
        raw.setdefault(kind, []).extend(entries)
    with pytest.raises(ConfigError, match="duplicate|inconsistent"):
        parse_config({"monitors": [raw]}, ros_version="ros2")


def test_ros2_action_topic_cannot_remap_both_sides_around_the_filter():
    with pytest.raises(ConfigError, match="both publishers and subscribers"):
        parse_config({"monitors": [{"id": "m", "log": "events", "topics": [
            {"name": "/move/_action/status", "type": "action_msgs.msg.GoalStatusArray",
             "publishers": ["controller"], "subscribers": ["driver"], "action": "filter"}]}]})
