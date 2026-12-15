from io import StringIO
import threading
from types import SimpleNamespace
from unittest.mock import Mock
import xml.etree.ElementTree as ET

import pytest

from rosmonitoring._interfaces import error_interface_files
from rosmonitoring.config import parse_config
from rosmonitoring.generator import render_monitor_source, render_project


def test_monitor_error_matches_legacy_wire_layout_and_declares_rosidl():
    files = error_interface_files()
    assert files["rosmonitoring_interfaces/msg/MonitorError.msg"].splitlines() == [
        "string m_topic", "string m_service", "string m_content", "string m_property", "float64 m_time",
    ]
    manifest = ET.fromstring(files["rosmonitoring_interfaces/package.xml"])
    assert manifest.findtext("name") == "rosmonitoring_interfaces"
    assert manifest.findtext("member_of_group") == "rosidl_interface_packages"
    assert manifest.findtext("exec_depend") == "rosidl_default_runtime"
    assert manifest.findtext("export/build_type") == "ament_cmake"
    assert "msg/MonitorError.msg" in files["rosmonitoring_interfaces/CMakeLists.txt"]


@pytest.mark.parametrize("version,kind,name,ros_type,bundled", [
    ("ros2", "actions", "/count", "example_interfaces.action.Fibonacci", True),
    ("ros2", "topics", "/count/_action/status", "action_msgs.msg.GoalStatusArray", True),
    ("ros2", "services", "/count/_action/send_goal", "example_interfaces.action.Fibonacci_SendGoal", True),
    ("ros2", "topics", "/chatter", "std_msgs.msg.String", False),
    ("ros2", "services", "/enable", "std_srvs.srv.SetBool", False),
    ("ros1", "actions", "/count", "actionlib.msg.TestAction", False),
])
def test_generated_package_bundles_error_interface_only_for_ros2_actions(version, kind, name, ros_type, bundled):
    config = parse_config({"monitors": [
        {"id": "first", "log": "1.jsonl", kind: [{"name": name, "type": ros_type}]},
        {"id": "second", "log": "2.jsonl", kind: [{"name": "/other" + name, "type": ros_type}]},
    ]}, ros_version=version)
    rendered = render_project(config, version)
    sources = [str(f.path) for f in rendered if f.path.parts[0] == "rosmonitoring_interfaces"]
    expected = sorted(error_interface_files()) if bundled else []
    assert sorted(sources) == expected
    package = next(f.content for f in rendered if str(f.path) == "monitor/package.xml")
    dependencies = [tag.text for tag in ET.fromstring(package).findall("exec_depend")]
    assert dependencies.count("rosmonitoring_interfaces") == int(bundled)


@pytest.mark.parametrize("channel,endpoint", [("topic", "feedback"), ("service", "send_goal")])
@pytest.mark.parametrize("warning,verdict,reports", [
    (0, "false", False), (1, "currently_false", True), (2, "currently_false", False), (2, "false", True),
])
def test_error_fields_and_warning_levels_are_independent_of_enforcement(channel, endpoint, warning, verdict, reports):
    config = parse_config({"monitors": [{
        "id": "guard", "log": "guard.jsonl", "warning": warning,
        "actions": [{"name": "/count", "type": "example_interfaces.action.Fibonacci", "action": "filter"}],
    }]}, ros_version="ros2")
    module = {"__name__": "generated_monitor"}
    exec(render_monitor_source(config.monitors[0], "ros2"), module)
    cls = module["ROSMonitor_guard"]
    monitor = cls.__new__(cls)
    monitor.lock = threading.RLock()
    monitor.log_file = StringIO()
    monitor.status_file = None
    monitor._log_warning = Mock()
    monitor.error_type = SimpleNamespace
    monitor.error_publisher = Mock()
    monitor._oracle_verdict = lambda _: (False, verdict, {"spec": "bounded"})
    path = "/count/_action/" + endpoint
    event = {channel: path, "time": 123.25, "__direction": "feedback" if channel == "topic" else "goal"}
    assert not monitor._handle_event(module["INTERFACES"][0], event, "payload")
    if reports:
        monitor.error_publisher.publish.assert_called_once_with(SimpleNamespace(
            m_topic=event.get("topic", ""), m_service=event.get("service", ""),
            m_time=123.25, m_content="payload", m_property="bounded",
        ))
    else:
        monitor.error_publisher.publish.assert_not_called()
