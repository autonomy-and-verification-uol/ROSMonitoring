import array
import ast
from concurrent.futures import ThreadPoolExecutor, TimeoutError as FutureTimeout
import importlib.util
import json
from pathlib import Path
import runpy
import sys
import threading
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from rosmonitoring.config import parse_config
from rosmonitoring.generator import generate_project, render_monitor_source


def _config():
    return parse_config(
        {
            "monitors": [
                {
                    "monitor": {
                        "id": "battery_guard",
                        "log": "./logs/battery_guard.jsonl",
                        "status": {"enabled": True, "log": "./logs/status.jsonl"},
                        "oracle": {"url": "127.0.0.1", "port": 8080, "action": "nothing"},
                        "topics": [
                            {
                                "name": "battery_status",
                                "type": "std_msgs.msg.String",
                                "action": "filter",
                                "publishers": ["battery_supervisor"],
                                "ordering": {"enabled": True, "max_delay_ms": 25},
                            }
                        ],
                        "services": [
                            {
                                "name": "set_led",
                                "type": "example_interfaces.srv.SetBool",
                                "action": "filter",
                            }
                        ],
                    }
                }
            ]
        }
    )


def _passive_config():
    return parse_config(
        {
            "monitors": [
                {
                    "monitor": {
                        "id": "passive_guard",
                        "log": "./logs/passive_guard.jsonl",
                        "status": {"enabled": True, "log": "./logs/status.jsonl"},
                        "oracle": {"url": "127.0.0.1", "port": 8080, "action": "nothing"},
                        "topics": [
                            {
                                "name": "passive_text",
                                "type": "std_msgs.msg.String",
                                "action": "log",
                            }
                        ],
                    }
                }
            ]
        }
    )


def _offline_passive_config():
    return parse_config(
        {
            "monitors": [
                {
                    "monitor": {
                        "id": "offline_passive_log",
                        "log": "./logs/offline_passive_log.jsonl",
                        "status": {"enabled": True, "log": "./logs/status.jsonl"},
                        "topics": [
                            {
                                "name": "offline_text",
                                "type": "std_msgs.msg.String",
                                "action": "log",
                            }
                        ],
                    }
                }
            ]
        }
    )


def _ordered_multi_config():
    return parse_config(
        {
            "monitors": [
                {
                    "monitor": {
                        "id": "ordered_multi_guard",
                        "log": "./logs/ordered_multi_guard.jsonl",
                        "status": {"enabled": True, "log": "./logs/status.jsonl"},
                        "oracle": {"url": "127.0.0.1", "port": 8080, "action": "nothing"},
                        "topics": [
                            {
                                "name": "alpha",
                                "type": "std_msgs.msg.String",
                                "action": "log",
                                "ordering": {"enabled": True, "max_delay_ms": 10000},
                            },
                            {
                                "name": "beta",
                                "type": "std_msgs.msg.String",
                                "action": "log",
                                "ordering": {"enabled": True, "max_delay_ms": 10000},
                            },
                        ],
                        "services": [
                            {
                                "name": "set_led",
                                "type": "example_interfaces.srv.SetBool",
                                "action": "log",
                                "ordering": {"enabled": True, "max_delay_ms": 10000},
                            }
                        ],
                    }
                }
            ]
        }
    )


def _ordered_filter_config():
    return parse_config(
        {
            "monitors": [
                {
                    "monitor": {
                        "id": "ordered_filter_guard",
                        "log": "./logs/ordered_filter_guard.jsonl",
                        "status": {"enabled": True, "log": "./logs/status.jsonl"},
                        "oracle": {"url": "127.0.0.1", "port": 8080, "action": "nothing"},
                        "topics": [
                            {
                                "name": "guarded",
                                "type": "std_msgs.msg.String",
                                "action": "filter",
                                "publishers": ["guarded_pub"],
                                "ordering": {"enabled": True, "max_delay_ms": 1},
                            }
                        ],
                    }
                }
            ]
        }
    )


def _ordered_service_filter_config():
    return parse_config(
        {
            "monitors": [
                {
                    "monitor": {
                        "id": "ordered_service_filter_guard",
                        "log": "./logs/ordered_service_filter_guard.jsonl",
                        "status": {"enabled": True, "log": "./logs/status.jsonl"},
                        "oracle": {"url": "127.0.0.1", "port": 8080, "action": "nothing"},
                        "services": [
                            {
                                "name": "set_led",
                                "type": "example_interfaces.srv.SetBool",
                                "action": "filter",
                                "ordering": {"enabled": True, "max_delay_ms": 1},
                            }
                        ],
                    }
                }
            ]
        }
    )


def _same_name_topic_service_config():
    return parse_config(
        {
            "monitors": [
                {
                    "monitor": {
                        "id": "same_name_guard",
                        "log": "./logs/same_name_guard.jsonl",
                        "status": {"enabled": True, "log": "./logs/status.jsonl"},
                        "topics": [
                            {
                                "name": "shared",
                                "type": "std_msgs.msg.String",
                                "action": "log",
                                "ordering": {"enabled": True, "max_delay_ms": 10000},
                            }
                        ],
                        "services": [
                            {
                                "name": "shared",
                                "type": "example_interfaces.srv.SetBool",
                                "action": "log",
                                "ordering": {"enabled": True, "max_delay_ms": 10000},
                            }
                        ],
                    }
                }
            ]
        }
    )


def _status_disabled_config():
    return parse_config(
        {
            "monitors": [
                {
                    "monitor": {
                        "id": "status_disabled_guard",
                        "log": "./logs/status_disabled_guard.jsonl",
                        "status": {"enabled": False, "log": "./logs/status.jsonl"},
                        "topics": [
                            {
                                "name": "statusless",
                                "type": "std_msgs.msg.String",
                                "action": "log",
                            }
                        ],
                    }
                }
            ]
        }
    )


def _two_monitor_config():
    return parse_config(
        {
            "monitors": [
                {
                    "monitor": {
                        "id": "first_guard",
                        "log": "./logs/first_guard.jsonl",
                        "topics": [{"name": "first", "type": "std_msgs.msg.String", "action": "log"}],
                    }
                },
                {
                    "monitor": {
                        "id": "second_guard",
                        "log": "./logs/second_guard.jsonl",
                        "services": [{"name": "second", "type": "std_srvs.srv.SetBool", "action": "filter"}],
                    }
                },
            ]
        }
    )


def _load_rendered_monitor(tmp_path: Path, ros_version: str = "ros2", config=None):
    config = config or _config()
    source = render_monitor_source(config.monitors[0], ros_version)
    path = tmp_path / f"rendered_{ros_version}.py"
    path.write_text(source, encoding="utf-8")
    spec = importlib.util.spec_from_file_location(path.stem, path)
    assert spec is not None
    assert spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def _prepare_rendered_monitor(module, monitor, tmp_path: Path, label: str):
    monitor.lock = module.threading.RLock()
    monitor.order_lock = module.threading.RLock()
    ordered_delays = [item["max_delay_ms"] for item in module.INTERFACES if item["ordered"]]
    monitor.ordered_buffer = module.OrderedEventBuffer(max(ordered_delays) if ordered_delays else 0)
    monitor.interfaces_by_key = {item["key"]: item for item in module.INTERFACES}
    monitor._log_warning = lambda message: None
    monitor._log_info = lambda message: None
    monitor.status_file = (tmp_path / f"status_{label}.jsonl").open("w+", encoding="utf-8")
    monitor.log_file = (tmp_path / f"events_{label}.jsonl").open("w+", encoding="utf-8")
    return tmp_path / f"events_{label}.jsonl", tmp_path / f"status_{label}.jsonl"


def test_rendered_ros2_monitor_is_valid_python_and_mentions_features():
    monitor = _config().monitors[0]
    source = render_monitor_source(monitor, "ros2")
    ast.parse(source)
    assert "create_subscription" in source
    assert "create_service" in source
    assert "monitor_verdict" in source
    assert "ROSMonitoringVerdictString" in source
    assert "TRANSIENT_LOCAL" in source
    assert "OrderedEventBuffer" in source
    assert "STATUS_LOG_PATH" in source
    assert "--dashboard" in source
    assert "ThreadingHTTPServer" in source
    assert "/api/dashboard" in source
    assert "recent_events" in source
    assert "dashboard_started" in source
    assert 'event["topic"] = interface["legacy_name"]' in source
    assert 'event["service"] = interface["legacy_name"]' in source
    assert 'event[direction] = payload_dict' in source
    assert "'key':" in source
    assert 'self.interfaces_by_key' in source
    assert '"ordered": true' not in source


def test_rendered_monitor_builds_legacy_topic_service_wire_events(tmp_path: Path):
    module = _load_rendered_monitor(tmp_path)
    monitor = module.ROSMonitor_battery_guard.__new__(module.ROSMonitor_battery_guard)
    topic = next(item for item in module.INTERFACES if item["kind"] == "topic")
    service = next(item for item in module.INTERFACES if item["kind"] == "service")

    class Stamp:
        sec = 12
        nanosec = 300

    class Header:
        stamp = Stamp()

    class TopicMessage:
        __slots__ = ("header", "data")

        def __init__(self):
            self.header = Header()
            self.data = "low"

    class ServiceRequest:
        __slots__ = ("data",)

        def __init__(self):
            self.data = False

    topic_event = monitor._event(topic, TopicMessage())
    assert topic_event["topic"] == "battery_status"
    assert topic_event["data"] == "low"
    assert topic_event["time"] == 12.0000003

    service_event = monitor._event(service, ServiceRequest(), "request")
    assert service_event["service"] == "set_led"
    assert service_event["request"] == {"data": False}
    assert monitor._event_payload_for_status(monitor._wire_event(service_event)) == {"data": False}
    service_response_event = monitor._event(service, ServiceRequest(), "response")
    assert service_response_event["service"] == "set_led"
    assert service_response_event["response"] == {"data": False}
    assert monitor._event_payload_for_status(monitor._wire_event(service_response_event)) == {"data": False}

    wire_event = monitor._wire_event(topic_event)
    assert wire_event["topic"] == "battery_status"
    assert not any(key.startswith("__") for key in wire_event)


def test_rendered_monitor_oracle_verdicts_and_filtering_are_legacy_compatible(tmp_path: Path):
    module = _load_rendered_monitor(tmp_path)
    monitor = module.ROSMonitor_battery_guard.__new__(module.ROSMonitor_battery_guard)
    monitor.lock = module.threading.RLock()
    monitor._log_warning = lambda message: None
    monitor.status_file = (tmp_path / "status.jsonl").open("w+", encoding="utf-8")
    monitor.log_file = (tmp_path / "events.jsonl").open("w+", encoding="utf-8")
    published_verdicts = []

    class VerdictPublisher:
        def publish(self, message):
            published_verdicts.append(message.data)

    monitor.verdict_publisher = VerdictPublisher()

    class Oracle:
        def __init__(self):
            self.sent = []

        def send(self, message):
            self.sent.append(json.loads(message))

        def recv(self):
            return json.dumps({"verdict": "currently_false"})

    monitor.oracle = Oracle()
    interface = next(item for item in module.INTERFACES if item["kind"] == "topic")
    event = {
        "__monitor": module.MONITOR_ID,
        "__interface": interface["name"],
        "__kind": "topic",
        "__action": "filter",
        "topic": "battery_status",
        "time": 1.0,
        "data": "low",
    }

    try:
        assert monitor._handle_event(interface, event, object()) is False
    finally:
        monitor.log_file.close()
        monitor.status_file.close()

    sent = monitor.oracle.sent[-1]
    assert sent == {"topic": "battery_status", "time": 1.0, "data": "low"}
    events = [json.loads(line) for line in (tmp_path / "events.jsonl").read_text(encoding="utf-8").splitlines()]
    statuses = [json.loads(line) for line in (tmp_path / "status.jsonl").read_text(encoding="utf-8").splitlines()]
    assert events == [sent]
    assert statuses[-1]["verdict"] is False
    assert statuses[-1]["verdict_raw"] == "currently_false"
    assert statuses[-1]["action"] == "filter"
    assert statuses[-1]["blocked"] is True
    assert statuses[-1]["communication_allowed"] is False
    assert statuses[-1]["decision"] == "blocked"
    assert statuses[-1]["oracle_response"] == {"verdict": "currently_false"}
    assert statuses[-1]["interface"] == "/battery_status"
    assert statuses[-1]["direction"] == "message"
    assert statuses[-1]["payload"] == "low"
    assert statuses[-1]["event"] == sent
    assert published_verdicts == ["currently_false"]


def test_rendered_monitor_publishes_legacy_verdict_topic_payloads(tmp_path: Path):
    module = _load_rendered_monitor(tmp_path)
    monitor = module.ROSMonitor_battery_guard.__new__(module.ROSMonitor_battery_guard)
    published = []

    class Publisher:
        def publish(self, message):
            published.append(message.data)

    monitor.verdict_publisher = Publisher()

    monitor._publish_verdict("currently_true")
    monitor._publish_verdict(False)
    monitor.verdict_publisher = None
    monitor._publish_verdict("false")

    assert published == ["currently_true", "false"]


def test_rendered_monitor_allows_and_reports_unknown_when_oracle_fails(tmp_path: Path):
    module = _load_rendered_monitor(tmp_path)
    monitor = module.ROSMonitor_battery_guard.__new__(module.ROSMonitor_battery_guard)
    monitor.lock = module.threading.RLock()
    monitor._log_warning = lambda message: None
    monitor.status_file = (tmp_path / "status_oracle_error.jsonl").open("w+", encoding="utf-8")
    monitor.log_file = (tmp_path / "events_oracle_error.jsonl").open("w+", encoding="utf-8")
    published = []

    class VerdictPublisher:
        def publish(self, message):
            published.append(message.data)

    class BrokenOracle:
        def send(self, message):
            raise RuntimeError("oracle down")

    monitor.verdict_publisher = VerdictPublisher()
    monitor.oracle = BrokenOracle()
    interface = next(item for item in module.INTERFACES if item["kind"] == "topic")
    event = {
        "__monitor": module.MONITOR_ID,
        "__interface": interface["name"],
        "__kind": "topic",
        "__action": "filter",
        "topic": "battery_status",
        "time": 1.0,
        "data": "should-pass-on-unknown",
    }

    try:
        assert monitor._handle_event(interface, event, object()) is True
    finally:
        monitor.log_file.close()
        monitor.status_file.close()

    statuses = [
        json.loads(line)
        for line in (tmp_path / "status_oracle_error.jsonl").read_text(encoding="utf-8").splitlines()
    ]
    assert statuses[-2]["status"] == "oracle_error"
    assert statuses[-1]["verdict_raw"] == "unknown"
    assert statuses[-1]["verdict"] is True
    assert statuses[-1]["blocked"] is False
    assert statuses[-1]["communication_allowed"] is True
    assert statuses[-1]["decision"] == "forwarded"
    assert statuses[-1]["terminal"] is False
    assert published == ["unknown"]


def test_rendered_monitor_accepts_raw_string_oracle_responses(tmp_path: Path):
    module = _load_rendered_monitor(tmp_path)
    monitor = module.ROSMonitor_battery_guard.__new__(module.ROSMonitor_battery_guard)
    monitor.lock = module.threading.RLock()
    monitor._log_warning = lambda message: None
    monitor.status_file = (tmp_path / "status_raw_string.jsonl").open("w+", encoding="utf-8")
    monitor.log_file = (tmp_path / "events_raw_string.jsonl").open("w+", encoding="utf-8")

    class Oracle:
        def send(self, message):
            return None

        def recv(self):
            return "violated"

    monitor.verdict_publisher = type("Publisher", (), {"publish": lambda self, message: None})()
    monitor.oracle = Oracle()
    interface = next(item for item in module.INTERFACES if item["kind"] == "topic")
    event = {
        "__monitor": module.MONITOR_ID,
        "__interface": interface["name"],
        "__kind": "topic",
        "__action": "filter",
        "topic": "battery_status",
        "time": 1.0,
        "data": "bad",
    }

    try:
        assert monitor._handle_event(interface, event, object()) is False
    finally:
        monitor.log_file.close()
        monitor.status_file.close()

    statuses = [
        json.loads(line)
        for line in (tmp_path / "status_raw_string.jsonl").read_text(encoding="utf-8").splitlines()
    ]
    assert statuses[-1]["verdict_raw"] == "violated"
    assert statuses[-1]["verdict"] is False
    assert statuses[-1]["blocked"] is True
    assert statuses[-1]["communication_allowed"] is False
    assert statuses[-1]["decision"] == "blocked"
    assert statuses[-1]["terminal"] is False
    assert statuses[-1]["will_stop"] is False


def test_rendered_monitor_warning_level_distinguishes_current_and_final_false(tmp_path: Path):
    module = _load_rendered_monitor(tmp_path)
    monitor = module.ROSMonitor_battery_guard.__new__(module.ROSMonitor_battery_guard)

    warnings = []
    monitor._log_warning = warnings.append

    module.WARNING = 1
    assert monitor._should_report_violation("currently_false") is True
    assert monitor._should_report_violation("false") is True

    module.WARNING = 2
    assert monitor._should_report_violation("currently_false") is False
    assert monitor._should_report_violation("false") is True

    module.WARNING = 0
    assert monitor._should_report_violation("false") is False

    assert monitor._is_negative_verdict("currently_false") is True
    assert monitor._is_negative_verdict("false") is True
    assert monitor._is_negative_verdict("currently_true") is False
    assert monitor._is_negative_verdict("unknown") is False


def test_passive_rendered_monitor_stops_only_on_definitive_verdicts(tmp_path: Path):
    module = _load_rendered_monitor(tmp_path, config=_passive_config())
    interface = module.INTERFACES[0]

    class Oracle:
        def __init__(self, verdict):
            self.verdict = verdict

        def send(self, message):
            return None

        def recv(self):
            return json.dumps({"verdict": self.verdict})

    def run(verdict):
        monitor = module.ROSMonitor_passive_guard.__new__(module.ROSMonitor_passive_guard)
        monitor.lock = module.threading.RLock()
        monitor._log_warning = lambda message: None
        monitor._log_info = lambda message: None
        stopped = []
        monitor._shutdown_runtime = lambda: stopped.append(verdict)
        monitor.status_file = (tmp_path / f"status_{verdict}.jsonl").open("w+", encoding="utf-8")
        monitor.log_file = (tmp_path / f"events_{verdict}.jsonl").open("w+", encoding="utf-8")
        monitor.oracle = Oracle(verdict)
        event = {
            "__monitor": module.MONITOR_ID,
            "__interface": interface["name"],
            "__kind": "topic",
            "__action": "log",
            "topic": "passive_text",
            "time": 1.0,
            "data": verdict,
        }
        try:
            allowed = monitor._handle_event(interface, event, object())
        finally:
            monitor.log_file.close()
            monitor.status_file.close()
        statuses = [
            json.loads(line)
            for line in (tmp_path / f"status_{verdict}.jsonl").read_text(encoding="utf-8").splitlines()
        ]
        return allowed, stopped, statuses

    for verdict in ("currently_true", "currently_false"):
        allowed, stopped, statuses = run(verdict)
        assert allowed is True
        assert stopped == []
        assert statuses[-1]["status"] == "event"
        assert statuses[-1]["action"] == "log"
        assert statuses[-1]["blocked"] is False
        assert statuses[-1]["communication_allowed"] is True
        assert statuses[-1]["decision"] == "logged"
        assert statuses[-1]["terminal"] is False

    for verdict in ("true", "false"):
        allowed, stopped, statuses = run(verdict)
        assert allowed is True
        assert stopped == [verdict]
        assert statuses[-1]["status"] == "event"
        assert statuses[-1]["blocked"] is False
        assert statuses[-1]["communication_allowed"] is True
        assert statuses[-1]["decision"] == "logged"
        assert statuses[-1]["terminal"] is True
        assert statuses[-1]["will_stop"] is True


def test_offline_passive_rendered_monitor_does_not_treat_no_oracle_as_definitive_true(tmp_path: Path):
    module = _load_rendered_monitor(tmp_path, config=_offline_passive_config())
    monitor = module.ROSMonitor_offline_passive_log.__new__(module.ROSMonitor_offline_passive_log)
    interface = module.INTERFACES[0]

    stopped = []
    monitor.lock = module.threading.RLock()
    monitor._log_warning = lambda message: None
    monitor._log_info = lambda message: None
    monitor._shutdown_runtime = lambda: stopped.append("stopped")
    monitor.status_file = (tmp_path / "offline_status.jsonl").open("w+", encoding="utf-8")
    monitor.log_file = (tmp_path / "offline_events.jsonl").open("w+", encoding="utf-8")
    monitor.oracle = None
    event = {
        "__monitor": module.MONITOR_ID,
        "__interface": interface["name"],
        "__kind": "topic",
        "__action": "log",
        "topic": "offline_text",
        "time": 1.0,
        "data": "observed",
    }

    try:
        assert monitor._handle_event(interface, event, object()) is True
    finally:
        monitor.log_file.close()
        monitor.status_file.close()

    statuses = [
        json.loads(line)
        for line in (tmp_path / "offline_status.jsonl").read_text(encoding="utf-8").splitlines()
    ]
    assert stopped == []
    assert statuses[-1]["status"] == "event"
    assert statuses[-1]["verdict_raw"] == "unknown"
    assert statuses[-1]["terminal"] is False


def test_status_disabled_rendered_monitor_runs_without_status_file(tmp_path: Path):
    module = _load_rendered_monitor(tmp_path, config=_status_disabled_config())
    monitor = module.ROSMonitor_status_disabled_guard.__new__(module.ROSMonitor_status_disabled_guard)
    interface = module.INTERFACES[0]
    monitor.lock = module.threading.RLock()
    monitor._log_warning = lambda message: None
    monitor._log_info = lambda message: None
    monitor.status_file = None
    monitor.log_file = (tmp_path / "statusless_events.jsonl").open("w+", encoding="utf-8")
    monitor.oracle = None
    event = {
        "__monitor": module.MONITOR_ID,
        "__interface": interface["name"],
        "__kind": "topic",
        "__action": "log",
        "topic": "statusless",
        "time": 1.0,
        "data": "ok",
    }

    try:
        assert monitor._handle_event(interface, event, object()) is True
    finally:
        monitor.log_file.close()

    rows = [
        json.loads(line)
        for line in (tmp_path / "statusless_events.jsonl").read_text(encoding="utf-8").splitlines()
    ]
    assert rows == [{"data": "ok", "time": 1.0, "topic": "statusless"}]


def test_intercepting_rendered_monitor_records_terminal_verdict_without_stopping(tmp_path: Path):
    module = _load_rendered_monitor(tmp_path)
    monitor = module.ROSMonitor_battery_guard.__new__(module.ROSMonitor_battery_guard)
    interface = next(item for item in module.INTERFACES if item["kind"] == "topic")

    class Oracle:
        def send(self, message):
            return None

        def recv(self):
            return json.dumps({"verdict": "false"})

    stopped = []
    monitor.lock = module.threading.RLock()
    monitor._log_warning = lambda message: None
    monitor._log_info = lambda message: None
    monitor._shutdown_runtime = lambda: stopped.append("stopped")
    monitor.status_file = (tmp_path / "status_intercepting.jsonl").open("w+", encoding="utf-8")
    monitor.log_file = (tmp_path / "events_intercepting.jsonl").open("w+", encoding="utf-8")
    monitor.oracle = Oracle()
    event = {
        "__monitor": module.MONITOR_ID,
        "__interface": interface["name"],
        "__kind": "topic",
        "__action": "filter",
        "topic": "battery_status",
        "time": 1.0,
        "data": "bad",
    }

    try:
        assert monitor._handle_event(interface, event, object()) is False
    finally:
        monitor.log_file.close()
        monitor.status_file.close()

    statuses = [
        json.loads(line)
        for line in (tmp_path / "status_intercepting.jsonl").read_text(encoding="utf-8").splitlines()
    ]
    assert stopped == []
    assert len(statuses) == 1
    assert statuses[-1]["terminal"] is True
    assert statuses[-1]["will_stop"] is False


def test_rendered_monitor_ordered_buffer_and_dashboard_payload(tmp_path: Path):
    module = _load_rendered_monitor(tmp_path)
    module.LOG_PATH = str(tmp_path / "events.jsonl")
    module.STATUS_LOG_PATH = str(tmp_path / "status.jsonl")
    Path(module.LOG_PATH).write_text(
        "\n".join(
            [
                json.dumps({"topic": "battery_status", "time": 1.0, "data": "first"}),
                json.dumps({"topic": "battery_status", "time": 2.0, "data": "second"}),
            ]
        ),
        encoding="utf-8",
    )
    Path(module.STATUS_LOG_PATH).write_text(
        json.dumps({"monitor": module.MONITOR_ID, "status": "event", "interface": "/battery_status", "verdict": True})
        + "\n",
        encoding="utf-8",
    )

    buffer = module.OrderedEventBuffer(max_delay_ms=5000)
    later = module.OrderedDecision(False)
    earlier = module.OrderedDecision(False)
    buffer.push({"__source_time": 10.0, "value": "later"}, "later-payload", later)
    buffer.push({"__source_time": 1.0, "value": "earlier"}, "earlier-payload", earlier)
    assert buffer.flush_ready() == [({"__source_time": 1.0, "value": "earlier"}, "earlier-payload", earlier)]
    assert buffer.flush_all() == [({"__source_time": 10.0, "value": "later"}, "later-payload", later)]

    args, ros_args = module.parse_monitor_args(["--dashboard", "--dashboard-port", "9999", "--ros-args"])
    assert args.dashboard is True
    assert args.dashboard_port == 9999
    assert args.fresh_session is False
    assert ros_args == ["--ros-args"]

    payload = module.dashboard_payload()
    assert payload["monitor_config"]["id"] == "battery_guard"
    assert payload["monitor_config"]["interfaces"][0]["ordered"] is True
    assert payload["recent_events"][-1]["data"] == "second"
    assert payload["status"]["events"] == 1


def test_rendered_monitor_globally_orders_topics_and_services(tmp_path: Path):
    module = _load_rendered_monitor(tmp_path, config=_ordered_multi_config())
    monitor = module.ROSMonitor_ordered_multi_guard.__new__(module.ROSMonitor_ordered_multi_guard)
    events_path, _ = _prepare_rendered_monitor(module, monitor, tmp_path, "global")
    monitor.oracle = None

    alpha = next(item for item in module.INTERFACES if item["legacy_name"] == "alpha")
    beta = next(item for item in module.INTERFACES if item["legacy_name"] == "beta")
    service = next(item for item in module.INTERFACES if item["kind"] == "service")

    try:
        assert monitor._handle_or_buffer(alpha, {"stamp": {"sec": 20}, "data": "topic-later"}) is True
        assert monitor._handle_or_buffer(service, {"stamp": {"sec": 15}, "data": True}, "request") is True
        assert monitor._handle_or_buffer(beta, {"stamp": {"sec": 10}, "data": "topic-earlier"}) is True
        monitor.close()
    finally:
        monitor.log_file.close()
        monitor.status_file.close()

    rows = [json.loads(line) for line in events_path.read_text(encoding="utf-8").splitlines()]
    assert [(row.get("topic"), row.get("service"), row["time"]) for row in rows] == [
        ("beta", None, 10.0),
        (None, "set_led", 15.0),
        ("alpha", None, 20.0),
    ]


def test_rendered_monitor_ordered_filter_waits_for_own_verdict_before_allowing(tmp_path: Path):
    module = _load_rendered_monitor(tmp_path, config=_ordered_filter_config())
    monitor = module.ROSMonitor_ordered_filter_guard.__new__(module.ROSMonitor_ordered_filter_guard)
    events_path, status_path = _prepare_rendered_monitor(module, monitor, tmp_path, "filter")

    class Oracle:
        def send(self, message):
            return None

        def recv(self):
            return json.dumps({"verdict": "currently_false"})

    monitor.oracle = Oracle()
    guarded = next(item for item in module.INTERFACES if item["legacy_name"] == "guarded")

    try:
        assert monitor._handle_or_buffer(guarded, {"stamp": {"sec": 1}, "data": "bad"}) is False
    finally:
        monitor.log_file.close()
        monitor.status_file.close()

    rows = [json.loads(line) for line in events_path.read_text(encoding="utf-8").splitlines()]
    statuses = [json.loads(line) for line in status_path.read_text(encoding="utf-8").splitlines()]
    assert rows == [{"data": "bad", "stamp": {"sec": 1}, "time": 1.0, "topic": "guarded"}]
    assert statuses[-1]["verdict"] is False
    assert statuses[-1]["verdict_raw"] == "currently_false"


def test_rendered_monitor_ordered_service_filter_waits_for_request_verdict(tmp_path: Path):
    module = _load_rendered_monitor(tmp_path, config=_ordered_service_filter_config())
    monitor = module.ROSMonitor_ordered_service_filter_guard.__new__(module.ROSMonitor_ordered_service_filter_guard)
    events_path, status_path = _prepare_rendered_monitor(module, monitor, tmp_path, "service_filter")

    class Oracle:
        def send(self, message):
            return None

        def recv(self):
            return json.dumps({"verdict": "false"})

    monitor.oracle = Oracle()
    service = module.INTERFACES[0]

    try:
        assert monitor._handle_or_buffer(service, {"stamp": {"sec": 4}, "data": False}, "request") is False
    finally:
        monitor.log_file.close()
        monitor.status_file.close()

    rows = [json.loads(line) for line in events_path.read_text(encoding="utf-8").splitlines()]
    statuses = [json.loads(line) for line in status_path.read_text(encoding="utf-8").splitlines()]
    assert rows == [{"request": {"data": False, "stamp": {"sec": 4}}, "service": "set_led", "stamp": {"sec": 4}, "time": 4.0}]
    assert statuses[-1]["kind"] == "service"
    assert statuses[-1]["direction"] == "request"
    assert statuses[-1]["verdict"] is False
    assert statuses[-1]["terminal"] is True
    assert statuses[-1]["will_stop"] is False


def test_rendered_monitor_ordered_topic_and_service_can_share_ros_name(tmp_path: Path):
    module = _load_rendered_monitor(tmp_path, config=_same_name_topic_service_config())
    monitor = module.ROSMonitor_same_name_guard.__new__(module.ROSMonitor_same_name_guard)
    events_path, _ = _prepare_rendered_monitor(module, monitor, tmp_path, "same_name")
    monitor.oracle = None

    topic = next(item for item in module.INTERFACES if item["kind"] == "topic")
    service = next(item for item in module.INTERFACES if item["kind"] == "service")

    assert topic["name"] == service["name"] == "/shared"
    assert topic["key"] == "topic:/shared"
    assert service["key"] == "service:/shared"

    try:
        assert monitor._handle_or_buffer(topic, {"stamp": {"sec": 20}, "data": "topic"}) is True
        assert monitor._handle_or_buffer(service, {"stamp": {"sec": 10}, "data": True}, "request") is True
        monitor.close()
    finally:
        monitor.log_file.close()
        monitor.status_file.close()

    rows = [json.loads(line) for line in events_path.read_text(encoding="utf-8").splitlines()]
    assert [(row.get("topic"), row.get("service"), row["time"]) for row in rows] == [
        (None, "shared", 10.0),
        ("shared", None, 20.0),
    ]


def test_generated_ros1_action_filter_and_lifecycle(tmp_path):
    version, ros_type, dependency = "ros1", "demo_msgs.msg.CountAction", "actionlib_msgs"
    config = parse_config({"monitors": [{
        "id": "counter", "log": "counter.jsonl",
        "actions": [{
            "name": "/robot/count", "type": ros_type, "action": "filter",
            "ordering": {"enabled": True, "max_delay_ms": 1},
        }],
    }]}, ros_version=version)
    generate_project(config, tmp_path)
    manifest = (tmp_path / "monitor/package.xml").read_text()
    assert f"<exec_depend>{dependency}</exec_depend>" in manifest
    assert "<exec_depend>demo_msgs</exec_depend>" in manifest
    module = _load_rendered_monitor(tmp_path, version, config)
    monitor = module.ROSMonitor_counter.__new__(module.ROSMonitor_counter)
    events, statuses = _prepare_rendered_monitor(module, monitor, tmp_path, version)
    action, = module.INTERFACES
    assert action["intercepting"] and action["remapped_name"] == "/robot/count_mon"
    assert action["key"] == "action:/robot/count"
    monitor._oracle_verdict = lambda event: (False, "false", None)
    try:
        assert not monitor._handle_or_buffer(action, {"n": 9}, "goal", goal_id="blocked")
        for direction, payload in [
            ("goal_response", {"accepted": True}),
            ("feedback", {"sequence": array.array("i", [1, 2])}),
            ("cancel", {"before": 0}),
            ("cancel_response", {"return_code": 0}),
            ("status", 2),
            ("result", {"sequence": [1, 2]}),
        ]:
            assert monitor._handle_or_buffer(action, payload, direction, goal_id="in_progress")
    finally:
        monitor.close()
    rows = [json.loads(line) for line in events.read_text().splitlines()]
    assert all(row["action"] == "/robot/count" and "service" not in row for row in rows)
    assert rows[0]["goal_id"] == "blocked" and rows[0]["goal"] == {"n": 9}
    assert rows[2]["feedback"] == {"sequence": [1, 2]}
    assert all(row["goal_id"] == "in_progress" for row in rows[1:])
    statuses = [json.loads(line) for line in statuses.read_text().splitlines()][:-1]
    assert all(row["kind"] == "action" and not row["will_stop"] for row in statuses)
    assert [row["direction"] for row in statuses if row["blocked"]] == ["goal"]
    assert statuses[2]["payload"] == {"sequence": [1, 2]}


def test_ordered_action_logs_merge_with_topics_and_services(tmp_path):
    config = parse_config({"monitors": [{
        "id": "mixed", "log": "events.jsonl",
        "topics": [{"name": "count", "type": "demo.msg.Count", "ordered": True}],
        "services": [{"name": "count", "type": "demo.srv.Count", "ordered": True}],
        "actions": [{"name": "count", "type": "demo.action.Count",
                     "ordering": {"enabled": True, "max_delay_ms": 10000}}],
    }]})
    module = _load_rendered_monitor(tmp_path, config=config)
    monitor = module.ROSMonitor_mixed.__new__(module.ROSMonitor_mixed)
    events, statuses = _prepare_rendered_monitor(module, monitor, tmp_path, "mixed")
    topic, service, action = module.INTERFACES
    monitor._oracle_verdict = lambda event: (False, "currently_false", None)
    try:
        assert monitor._handle_or_buffer(action, {"stamp": {"sec": 9}}, "goal", goal_id="01" * 16)
        monitor._handle_or_buffer(topic, {"stamp": {"sec": 5}})
        monitor._handle_or_buffer(service, {"stamp": {"sec": 8}}, "request")
    finally:
        monitor.close()
    rows = [json.loads(line) for line in events.read_text().splitlines()]
    assert [row["time"] for row in rows] == [5, 8, 9]
    assert rows[-1]["goal_id"] == {"uuid": [1] * 16}
    status = [json.loads(line) for line in statuses.read_text().splitlines()][:-1]
    assert [row["kind"] for row in status] == ["topic", "service", "action"]
    assert not any(row["blocked"] for row in status)


def test_rendered_monitor_fresh_session_clears_logs_and_records_session(tmp_path: Path):
    module = _load_rendered_monitor(tmp_path)
    module.LOG_PATH = str(tmp_path / "events.jsonl")
    module.STATUS_LOG_PATH = str(tmp_path / "status.jsonl")
    Path(module.LOG_PATH).write_text("old-event\n", encoding="utf-8")
    Path(module.STATUS_LOG_PATH).write_text("old-status\n", encoding="utf-8")

    monitor = module.ROSMonitor_battery_guard.__new__(module.ROSMonitor_battery_guard)
    monitor.session_id = "session-a"
    monitor.lock = threading.RLock()
    monitor._open_files(fresh_session=True)
    try:
        monitor._publish_status("started")
    finally:
        monitor.log_file.close()
        monitor.status_file.close()

    assert Path(module.LOG_PATH).read_text(encoding="utf-8") == ""
    status_rows = [json.loads(line) for line in Path(module.STATUS_LOG_PATH).read_text(encoding="utf-8").splitlines()]
    assert status_rows == [
        {"monitor": "battery_guard", "ros_version": "ros2", "session_id": "session-a", "status": "started", "time": status_rows[0]["time"]}
    ]

    Path(module.STATUS_LOG_PATH).write_text("kept-status\n", encoding="utf-8")
    second = module.ROSMonitor_battery_guard.__new__(module.ROSMonitor_battery_guard)
    second.session_id = "session-a"
    second._open_files(fresh_session=True)
    second.log_file.close()
    second.status_file.close()
    assert Path(module.STATUS_LOG_PATH).read_text(encoding="utf-8") == "kept-status\n"


def test_rendered_monitor_fresh_session_args_can_come_from_env(tmp_path: Path, monkeypatch):
    module = _load_rendered_monitor(tmp_path)
    monkeypatch.setenv("ROSMONITORING_FRESH_SESSION", "1")
    monkeypatch.setenv("ROSMONITORING_SESSION_ID", "example-session")

    args, _ = module.parse_monitor_args([])

    assert args.fresh_session is True
    assert args.session_id == "example-session"


def test_rendered_ros1_monitor_is_valid_python_and_mentions_services():
    monitor = _config().monitors[0]
    source = render_monitor_source(monitor, "ros1")
    ast.parse(source)
    assert "rospy.Service" in source
    assert "rospy.Publisher" in source
    assert "--dashboard" in source
    assert "dashboard_payload" in source


def test_rendered_ros1_monitor_imports_without_rospy_for_static_regression(tmp_path: Path):
    module = _load_rendered_monitor(tmp_path, ros_version="ros1")
    monitor = module.ROSMonitor_battery_guard.__new__(module.ROSMonitor_battery_guard)
    topic = next(item for item in module.INTERFACES if item["kind"] == "topic")

    event = monitor._event(topic, {"data": "hello", "stamp": {"secs": 4, "nsecs": 5}})

    assert event["topic"] == "battery_status"
    assert event["data"] == "hello"
    assert event["time"] == 4.000000005
    assert module.parse_monitor_args(["--dashboard"])[0].dashboard is True


def test_generate_ros2_project_files(tmp_path: Path):
    written = generate_project(_config(), tmp_path, ros_version="ros2")
    rel = {path.relative_to(tmp_path).as_posix() for path in written}
    assert "monitor/package.xml" in rel
    assert "monitor/monitor/battery_guard.py" in rel
    assert "monitor/launch/monitor.launch.py" in rel
    package_xml = (tmp_path / "monitor" / "package.xml").read_text(encoding="utf-8")
    launch = (tmp_path / "monitor" / "launch" / "monitor.launch.py").read_text(encoding="utf-8")
    assert "<build_type>ament_python</build_type>" in package_xml
    assert "<exec_depend>std_msgs</exec_depend>" in package_xml
    assert "<exec_depend>example_interfaces</exec_depend>" in package_xml
    assert "dashboard_monitor" in launch
    assert "--dashboard" in launch
    assert "OpaqueFunction" in launch


def test_generate_ros2_project_removes_stale_monitor_sources(tmp_path: Path):
    generate_project(_config(), tmp_path, ros_version="ros2")
    stale = tmp_path / "monitor" / "monitor" / "old_guard.py"
    stale.write_text("stale", encoding="utf-8")

    generate_project(_config(), tmp_path, ros_version="ros2")

    assert not stale.exists()
    assert (tmp_path / "monitor" / "monitor" / "battery_guard.py").is_file()
    assert (tmp_path / "monitor" / "monitor" / "__init__.py").is_file()


def test_generate_ros2_project_updates_multi_monitor_entry_points_and_stale_sources(tmp_path: Path):
    generate_project(_two_monitor_config(), tmp_path, ros_version="ros2")
    setup = (tmp_path / "monitor" / "setup.py").read_text(encoding="utf-8")
    assert "first_guard = monitor.first_guard:main" in setup
    assert "second_guard = monitor.second_guard:main" in setup

    stale = tmp_path / "monitor" / "monitor" / "third_guard.py"
    stale.write_text("stale", encoding="utf-8")
    generate_project(_two_monitor_config(), tmp_path, ros_version="ros2")

    assert not stale.exists()
    assert (tmp_path / "monitor" / "monitor" / "first_guard.py").is_file()
    assert (tmp_path / "monitor" / "monitor" / "second_guard.py").is_file()


@pytest.mark.parametrize("dashboard,selection,expected", [
    ("false", "first", []), ("true", "first", ["first_guard"]), ("true", "second_guard", ["second_guard"]),
])
def test_launch_forwards_shared_session_to_every_monitor(tmp_path, monkeypatch, dashboard, selection, expected):
    generate_project(_two_monitor_config(), tmp_path, ros_version="ros2")
    monkeypatch.setitem(sys.modules, "launch", SimpleNamespace(LaunchDescription=list))
    monkeypatch.setitem(sys.modules, "launch.actions", SimpleNamespace(DeclareLaunchArgument=Mock(), OpaqueFunction=Mock()))
    monkeypatch.setitem(sys.modules, "launch.substitutions", SimpleNamespace(
        LaunchConfiguration=lambda key: SimpleNamespace(perform=lambda context: context[key])
    ))
    monkeypatch.setitem(sys.modules, "launch_ros.actions", SimpleNamespace(Node=SimpleNamespace))
    launch = runpy.run_path(str(tmp_path / "monitor/launch/monitor.launch.py"))
    nodes = launch["_launch_setup"]({
        "dashboard": dashboard, "dashboard_monitor": selection, "dashboard_host": "127.0.0.1",
        "dashboard_port": "9999", "fresh_session": "true", "session_id": "trial",
    })
    assert len(nodes) == 2
    assert [node.name for node in nodes if "--dashboard" in node.arguments] == expected
    assert all(node.arguments[-3:] == ["--fresh-session", "--session-id", "trial"] for node in nodes)


@pytest.mark.parametrize("version", ["ros1", "ros2"])
@pytest.mark.parametrize("side,source,target", [
    (None, "/count", None), ("publishers", "/count_mon", "/count"), ("subscribers", "/count", "/count_mon"),
])
def test_topic_proxy_never_republishes_to_its_own_input(tmp_path, version, side, source, target):
    topic = {"name": "count", "type": "demo.msg.Count", "action": "filter"}
    if side:
        topic[side] = ["node"]
    config = parse_config({"monitors": [{"id": "proxy", "log": "events", "topics": [topic]}]})
    module = _load_rendered_monitor(tmp_path, version, config)
    monitor = module.ROSMonitor_proxy.__new__(module.ROSMonitor_proxy)
    monitor.ros_types = {"demo.msg.Count": object}
    monitor.publishers_by_interface = {}
    monitor.ordered_buffer = module.OrderedEventBuffer()
    monitor._handle_or_buffer = Mock(side_effect=[False, True])
    if version == "ros1":
        module.rospy = Mock()
        subscribe, publish = module.rospy.Subscriber, module.rospy.Publisher
    else:
        module.QoSProfile = module.DurabilityPolicy = module.ReentrantCallbackGroup = Mock()
        subscribe = monitor.create_subscription = Mock()
        publish = monitor.create_publisher = Mock()
    monitor._create_ros_interfaces()
    name_index = 0 if version == "ros1" else 1
    assert subscribe.call_args.args[name_index] == source
    callback = subscribe.call_args.args[2]
    callback("rejected")
    callback("allowed")
    if target:
        assert publish.call_args.args[name_index] == target
        publish.return_value.publish.assert_called_once_with("allowed")
    else:
        assert not monitor.publishers_by_interface


def test_ordered_goal_cannot_escape_while_another_thread_flushes_its_verdict(tmp_path):
    config = parse_config({"monitors": [{
        "id": "proxy", "log": "events",
        "actions": [{"name": "run", "type": "demo.action.Run", "action": "filter",
                     "ordering": {"enabled": True, "max_delay_ms": 50}}],
    }]})
    module = _load_rendered_monitor(tmp_path, config=config)
    monitor = module.ROSMonitor_proxy.__new__(module.ROSMonitor_proxy)
    events, _ = _prepare_rendered_monitor(module, monitor, tmp_path, "ordered_goal")
    interface, = module.INTERFACES
    waiting, at_oracle, release = threading.Event(), threading.Event(), threading.Event()
    wait = monitor._wait_for_ordered_decision

    def wait_for_decision(decision):
        waiting.set()
        return wait(decision)

    def verdict(event):
        if event.get("event_kind") == "start_action_request":
            at_oracle.set()
            assert release.wait(5)
            return False, "currently_false", None
        return True, "true", None

    monitor._wait_for_ordered_decision = wait_for_decision
    monitor._oracle_verdict = verdict
    with ThreadPoolExecutor(max_workers=2) as pool:
        goal = pool.submit(monitor._handle_or_buffer, interface, {"stamp": 1}, "goal", goal_id="01" * 16)
        try:
            assert waiting.wait(2)
            feedback = pool.submit(monitor._handle_or_buffer, interface, {"stamp": 2}, "feedback", goal_id="02" * 16)
            assert at_oracle.wait(2)
            # The ordering window expires during the in-flight oracle call.
            with pytest.raises(FutureTimeout):
                goal.result(timeout=0.15)
        finally:
            release.set()
        assert goal.result(timeout=2) is False
        assert feedback.result(timeout=2) is True
    monitor.close()
    assert [json.loads(row)["goal_id"]["uuid"] for row in events.read_text().splitlines()] == [[1] * 16, [2] * 16]


def test_generate_ros1_project_files(tmp_path: Path):
    written = generate_project(_config(), tmp_path, ros_version="ros1")
    rel = {path.relative_to(tmp_path).as_posix() for path in written}
    assert "monitor/package.xml" in rel
    assert "monitor/src/battery_guard.py" in rel
    assert "monitor/run_battery_guard.launch" in rel
    assert (tmp_path / "monitor" / "src" / "battery_guard.py").stat().st_mode & 0o111
    cmake = (tmp_path / "monitor" / "CMakeLists.txt").read_text(encoding="utf-8")
    assert "catkin_install_python" in cmake
    assert "src/battery_guard.py" in cmake
    assert "rospy std_msgs" in cmake
    package_xml = (tmp_path / "monitor" / "package.xml").read_text(encoding="utf-8")
    assert "<exec_depend>std_msgs</exec_depend>" in package_xml


def test_generate_ros1_project_removes_stale_monitor_sources(tmp_path: Path):
    generate_project(_config(), tmp_path, ros_version="ros1")
    stale = tmp_path / "monitor" / "src" / "old_guard.py"
    stale.write_text("stale", encoding="utf-8")

    generate_project(_config(), tmp_path, ros_version="ros1")

    assert not stale.exists()
    assert (tmp_path / "monitor" / "src" / "battery_guard.py").is_file()


def test_generate_ros1_project_updates_multi_monitor_install_and_launch_files(tmp_path: Path):
    generate_project(_two_monitor_config(), tmp_path, ros_version="ros1")
    cmake = (tmp_path / "monitor" / "CMakeLists.txt").read_text(encoding="utf-8")
    assert "src/first_guard.py" in cmake
    assert "src/second_guard.py" in cmake
    assert (tmp_path / "monitor" / "run_first_guard.launch").is_file()
    assert (tmp_path / "monitor" / "run_second_guard.launch").is_file()

    stale = tmp_path / "monitor" / "src" / "third_guard.py"
    stale.write_text("stale", encoding="utf-8")
    generate_project(_two_monitor_config(), tmp_path, ros_version="ros1")

    assert not stale.exists()


@pytest.mark.parametrize("mode", ["log", "filter"])
@pytest.mark.parametrize("ordered", [False, True])
@pytest.mark.parametrize("source", ["actions", "endpoints"])
def test_ros2_student_action_oracle_contract(tmp_path, source, ordered, mode):
    """The paper's eight phases have one wire schema for both YAML styles."""
    name = "/robot_mon/navigate_to_pose"
    base = name + "/_action/"
    action_type = "nav2_msgs.action.NavigateToPose"
    settings = {"action": mode, "ordering": {"enabled": ordered, "max_delay_ms": 1}}
    raw = {"id": "nav", "log": "nav.jsonl"}
    if source == "actions":
        raw["actions"] = [{"name": name + "/", "type": action_type, **settings}]
    else:
        raw["topics"] = [
            {"name": base + "feedback", "type": action_type + "_FeedbackMessage", **settings},
            {"name": base + "status", "type": "action_msgs.msg.GoalStatusArray", **settings},
        ]
        raw["services"] = [
            {"name": base + "send_goal", "type": action_type + "_SendGoal", **settings},
            {"name": base + "get_result", "type": action_type + "_GetResult", **settings},
            {"name": base + "cancel_goal", "type": "action_msgs.srv.CancelGoal", **settings},
        ]
    module = _load_rendered_monitor(tmp_path, config=parse_config({"monitors": [raw]}))
    monitor = module.ROSMonitor_nav.__new__(module.ROSMonitor_nav)
    path, status = _prepare_rendered_monitor(module, monitor, tmp_path, "nav")
    socket = monitor.oracle = Mock()
    socket.recv.return_value = json.dumps({"verdict": "currently_false", "spec": "nav_safe"})
    monitor.error_publisher = Mock()
    monitor.error_type = SimpleNamespace
    uid = {"uuid": list(range(16))}
    other = {"uuid": [12] * 16}
    key = bytes(uid["uuid"]).hex()
    info = {"goal_id": uid, "stamp": {"sec": 12, "nanosec": 23}}
    info2 = dict(info, goal_id=other)
    phases = [
        ("goal", "start_action_request", "send_goal", {"goal_id": uid, "goal": {"pose": {}}}),
        ("goal_response", "start_action_response", "send_goal", {"accepted": True, "stamp": info["stamp"]}),
        ("result_request", "get_result_request", "get_result", {"goal_id": uid}),
        ("feedback", "feedback", "feedback", {"feedback": {"distance_remaining": 2.5}, "goal_id": uid}),
        ("status", "status", "status", {"status_list": [
            {"goal_info": info, "status": 4}, {"goal_info": info2, "status": 2}]}),
        ("cancel", "cancel_action_request", "cancel_goal", {"goal_info": info}),
        ("cancel_response", "cancel_action_response", "cancel_goal",
         {"return_code": 0, "goals_canceling": [info2]}),
        ("result", "get_result_response", "get_result", {"status": 5, "result": {"error_code": 0}}),
    ]
    try:
        for direction, kind, endpoint, payload in phases:
            interface = next(i for i in module.INTERFACES
                             if i["kind"] == "action" or i.get("action_endpoint") == endpoint)
            allowed = monitor._handle_or_buffer(
                interface, payload, direction, goal_id=None if direction == "status" else key,
                cancel_goal_info=info if direction == "cancel_response" else None,
            )
            assert allowed == (mode == "log")
    finally:
        monitor.close()
    oracle = [json.loads(c.args[0]) for c in socket.send.call_args_list]
    assert len(oracle) == len(phases)
    assert oracle == list(map(json.loads, path.read_text().splitlines()))
    decisions = [r for r in map(json.loads, status.read_text().splitlines()) if r["status"] == "event"]
    assert len(decisions) == len(phases)
    assert all(r["blocked"] == (mode == "filter") for r in decisions)
    errors = [c.args[0] for c in monitor.error_publisher.publish.call_args_list]
    assert len(errors) == len(phases)
    for row, error in zip(oracle, errors):
        phase = next(p for p in phases if p[1] == row["event_kind"])
        direction, kind, endpoint, payload = phase
        assert row["action_name"] == name and error.m_time == row["time"]
        assert error.m_property == "nav_safe" and error.m_content
        if endpoint in {"feedback", "status"}:
            assert row["topic"] == error.m_topic == base + endpoint
            assert row[endpoint if endpoint == "feedback" else "status_list"] == payload.get("feedback", payload.get("status_list"))
            assert "service" not in row
        else:
            assert row["service"] == error.m_service == base + endpoint
            expected = "request" if kind.endswith("_request") else "response"
            assert row[expected] == payload
            assert ("request" in row) != ("response" in row)
        if endpoint == "cancel_goal":
            assert row["cancel_goal_info"] == info
        if endpoint != "status":
            assert row["goal_id"] == uid and row["goal_id_key"] == json.dumps(uid, sort_keys=True)
        if direction == "status" or direction == "cancel_response":
            assert row["goal_ids"] == ([uid, other] if direction == "status" else [other])
            assert row["goal_id_keys"] == [json.dumps(g, sort_keys=True) for g in row["goal_ids"]]
        assert not any(key.startswith("__") for key in row)
