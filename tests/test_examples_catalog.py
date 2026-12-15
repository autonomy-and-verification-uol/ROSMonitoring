from __future__ import annotations

import importlib.util
import py_compile
from pathlib import Path

from rosmonitoring.config import load_config
from rosmonitoring.generator import render_project


ROOT = Path(__file__).resolve().parents[1]
EXAMPLES = ROOT / "examples"
TURTLESIM_CASE = EXAMPLES / "case_studies" / "turtlesim_reelay"


def test_all_tutorial_yaml_files_validate_and_generate():
    for path in sorted((EXAMPLES / "tutorials").glob("*.yaml")):
        config = load_config(path)
        files = render_project(config, config.ros_version or "ros2")
        generated_paths = {item.path.as_posix() for item in files}
        assert "monitor/package.xml" in generated_paths
        assert any(item.startswith("monitor/monitor/") and item.endswith(".py") for item in generated_paths), path


def test_ros2_example_nodes_are_valid_python():
    for path in sorted((EXAMPLES / "ros2_system").glob("*.py")):
        py_compile.compile(str(path), doraise=True)


def test_case_study_python_files_are_valid_python():
    for path in sorted(TURTLESIM_CASE.glob("*.py")):
        py_compile.compile(str(path), doraise=True)


def test_turtlesim_case_study_yaml_validates_and_renders():
    config = load_config(TURTLESIM_CASE / "monitor.yaml")
    monitor = config.monitors[0]
    assert monitor.id == "turtlesim_safety_monitor"
    assert {topic.normalized_name for topic in monitor.topics} == {
        "/turtle1/cmd_vel",
        "/turtle1/pose",
        "/turtle1/pose_stamped",
    }
    assert monitor.services[0].normalized_name == "/turtle1/teleport_absolute"

    files = render_project(config, "ros2")
    package_xml = next(item.content for item in files if item.path.as_posix() == "monitor/package.xml")
    source = next(
        item.content
        for item in files
        if item.path.as_posix() == "monitor/monitor/turtlesim_safety_monitor.py"
    )

    assert "<exec_depend>turtlesim</exec_depend>" in package_xml
    assert "<exec_depend>geometry_msgs</exec_depend>" in package_xml
    assert "/turtle1/cmd_vel_mon" in source
    assert "/turtle1/teleport_absolute_mon" in source
    assert '"ordered": true' not in source
    assert "turtle1/pose_stamped" in source


def test_turtlesim_case_study_reelay_property_abstraction():
    spec = importlib.util.spec_from_file_location("turtlesim_property", TURTLESIM_CASE / "turtlesim_property.py")
    assert spec is not None
    assert spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)

    assert module.PROPERTY == "{safe}"
    assert module.abstract_message(
        {
            "topic": "turtle1/cmd_vel",
            "time": 1.0,
            "linear": {"x": 1.0},
            "angular": {"z": 0.5},
        }
    )["safe"] is True
    assert module.abstract_message(
        {
            "topic": "turtle1/cmd_vel",
            "time": 2.0,
            "linear": {"x": 4.0},
            "angular": {"z": 0.0},
        }
    )["safe"] is False
    assert module.abstract_message(
        {
            "service": "turtle1/teleport_absolute",
            "time": 3.0,
            "request": {"x": 5.5, "y": 5.5, "theta": 0.0},
        }
    )["safe"] is True
    assert module.abstract_message(
        {
            "service": "turtle1/teleport_absolute",
            "time": 4.0,
            "request": {"x": 11.0, "y": 11.0, "theta": 0.0},
        }
    )["safe"] is False
    assert module.abstract_message(
        {
            "topic": "turtle1/pose",
            "time": 5.0,
            "x": 11.0,
            "y": 11.0,
        }
    )["safe"] is True


def test_turtlesim_case_study_offline_trace_is_jsonl():
    trace = TURTLESIM_CASE / "unsafe_trace.jsonl"
    rows = [line for line in trace.read_text(encoding="utf-8").splitlines() if line.strip()]
    assert len(rows) == 4
    assert all(line.startswith("{") and line.endswith("}") for line in rows)


def test_example_oracles_are_valid_python():
    for path in sorted((EXAMPLES / "oracles").glob("*.py")):
        py_compile.compile(str(path), doraise=True)


def test_oracle_example_assets_point_to_trusted_oracles():
    readme = (EXAMPLES / "README.md").read_text(encoding="utf-8")
    assert "oracle/TLOracle/oracle.py" in readme
    assert "oracle/RMLOracle/prolog/online_monitor.sh" in readme
    assert "oracle/LamaConvOracle/oracle.py" in readme
    assert "rltlconv.jar" in readme
    assert "not included in this repository" in readme
    assert "Missing rltlconv.jar" in readme

    assert (ROOT / "oracle" / "TLOracle" / "chatter_property.py").is_file()
    assert (ROOT / "oracle" / "RMLOracle" / "rml" / "test.pl").is_file()
    assert (ROOT / "oracle" / "LamaConvOracle" / "property.py").is_file()


def test_oracle_trace_examples_are_jsonl():
    for path in sorted((EXAMPLES / "oracle_runs").glob("*.jsonl")):
        rows = [line for line in path.read_text(encoding="utf-8").splitlines() if line.strip()]
        assert rows, path
        assert all(line.startswith("{") and line.endswith("}") for line in rows), path


def test_examples_readme_points_to_turtlesim_case_study():
    readme = (EXAMPLES / "README.md").read_text(encoding="utf-8")
    case_readme = (TURTLESIM_CASE / "README.md").read_text(encoding="utf-8")

    assert "case_studies/turtlesim_reelay" in readme
    assert "TL/Reelay" in case_readme
    assert "turtlesim_safety_monitor/monitor_verdict" in case_readme
    assert "teleport_absolute_mon" in case_readme


def test_clearpath_paper_trace_matches_generated_monitor_and_all_three_interlocks():
    import json
    from rosmonitoring.generator import render_monitor_source

    case = EXAMPLES / "case_studies" / "clearpath_nav_arm"
    cfg = load_config(case / "monitor.yaml")
    monitor_spec, = cfg.monitors
    assert len(monitor_spec.services) == 3 and len(monitor_spec.topics) == 2
    scope = {"__name__": "generated_monitor"}
    exec(render_monitor_source(monitor_spec, "ros2"), scope)
    cls = scope["ROSMonitor_nav_arm_interlock_monitor"]
    monitor = cls.__new__(cls)
    channels = {i["legacy_name"]: i for i in scope["INTERFACES"]}
    spec = importlib.util.spec_from_file_location("nav_arm", case / "nav_arm_property.py")
    prop = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(prop)
    violations = []
    for line in (case / "trace.jsonl").read_text().splitlines():
        row = json.loads(line)
        interface = channels[row.get("topic") or row["service"]]
        uid = row.get("goal_id")
        kind = row.get("event_kind")
        if kind in {"start_action_request", "start_action_response"}:
            direction = "goal" if "request" in row else "goal_response"
            payload = row.get("request", row.get("response"))
        elif kind == "status":
            direction, payload = "status", {"status_list": row["status_list"]}
        else:
            direction = "message"
            payload = {"name": row["name"], "position": row["position"]}
        event = monitor._event(interface, payload, direction, goal_id=bytes(uid["uuid"]).hex() if uid else None)
        assert dict(monitor._wire_event(event), time=row["time"]) == row
        state = prop.abstract_message(row)
        if state["nav_request"] and not (state["arm_stowed"] or state["arm_carry"]):
            violations.append(("P1", row["time"]))
        if state["arm_request"] and state["navigation_active"]:
            violations.append(("P2", row["time"]))
        if state["gripper_open_request"] and state["navigation_active"]:
            violations.append(("P3", row["time"]))
    assert violations == [("P1", 1), ("P2", 5), ("P3", 7)]
    assert state["arm_carry"] and state["nav_request"] and not state["navigation_active"]
