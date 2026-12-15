from __future__ import annotations

import json
import os
from pathlib import Path
import random
import runpy
import shutil
import signal
import socket
import subprocess
import sys
import textwrap
import time
import urllib.request

import pytest


pytestmark = pytest.mark.skipif(
    shutil.which("ros2") is None,
    reason="ROS2 is not available in PATH",
)


@pytest.mark.parametrize("tutorial", [
    path for path in sorted((Path(__file__).resolve().parents[1] / "examples/tutorials").glob("*.yaml"))
    if path.stem != "ros1_legacy_compatible"
], ids=lambda path: path.stem)
def test_tutorial_interfaces_have_real_ros2_type_support(tutorial):
    pytest.importorskip("rclpy")
    from rclpy.type_support import check_for_type_support
    from rosmonitoring.config import load_config
    from rosmonitoring.generator import render_monitor_source

    for spec in load_config(tutorial, ros_version="ros2").monitors:
        module = {"__name__": "generated_monitor"}
        exec(render_monitor_source(spec, "ros2"), module)
        types = module["_load_ros_types"]()
        for interface in spec.interfaces:
            ros_type = types[interface.type]
            check_for_type_support(ros_type)
            if interface.kind == "action":
                assert ros_type.Goal() and ros_type.Feedback() and ros_type.Result()
            elif interface.kind == "service":
                assert ros_type.Request() and ros_type.Response()
            else:
                assert hasattr(ros_type(), "get_fields_and_field_types")


def _run(command: str, *, cwd: Path, env: dict[str, str], timeout: float = 20.0) -> subprocess.CompletedProcess:
    result = subprocess.run(
        ["bash", "-lc", command],
        cwd=cwd,
        env=env,
        text=True,
        capture_output=True,
        timeout=timeout,
    )
    if result.returncode != 0:
        raise AssertionError(
            f"command failed ({result.returncode}): {command}\nSTDOUT:\n{result.stdout}\nSTDERR:\n{result.stderr}"
        )
    return result


def _start(command: str, *, cwd: Path, env: dict[str, str]) -> subprocess.Popen:
    return subprocess.Popen(
        ["bash", "-lc", command],
        cwd=cwd,
        env=env,
        text=True,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        start_new_session=True,
    )


def _stop(process: subprocess.Popen, timeout: float = 12.0) -> str:
    if process.poll() is None:
        os.killpg(process.pid, signal.SIGINT)
    try:
        output, _ = process.communicate(timeout=timeout)
    except subprocess.TimeoutExpired:
        os.killpg(process.pid, signal.SIGTERM)
        output, _ = process.communicate(timeout=timeout)
    return output or ""


def _free_port() -> int:
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as sock:
        sock.bind(("127.0.0.1", 0))
        return int(sock.getsockname()[1])


def _wait_for(predicate, *, timeout: float = 10.0, interval: float = 0.2, detail: str = "condition") -> None:
    deadline = time.time() + timeout
    last_error = None
    while time.time() < deadline:
        try:
            if predicate():
                return
        except Exception as exc:  # pragma: no cover - only used for diagnostics
            last_error = exc
        time.sleep(interval)
    raise AssertionError(f"timed out waiting for {detail}; last error: {last_error}")


def _wait_for_file_lines(path: Path, minimum: int, *, timeout: float = 10.0) -> list[dict]:
    def has_lines() -> bool:
        return path.exists() and len([line for line in path.read_text(encoding="utf-8").splitlines() if line.strip()]) >= minimum

    _wait_for(has_lines, timeout=timeout, detail=f"{path} to contain {minimum} JSONL lines")
    return [json.loads(line) for line in path.read_text(encoding="utf-8").splitlines() if line.strip()]


def _write_oracle(path: Path, log_path: Path, port: int) -> None:
    path.write_text(
        textwrap.dedent(
            f"""
            import asyncio
            import json
            from pathlib import Path
            import websockets

            LOG = Path({str(log_path)!r})
            LOG.parent.mkdir(parents=True, exist_ok=True)

            async def handler(websocket):
                async for message in websocket:
                    event = json.loads(message)
                    verdict = True
                    if event.get("topic") in {{"guarded_text", "/guarded_text"}} and event.get("data") == "drop":
                        verdict = False
                    if (
                        event.get("service") in {{"add_two_ints", "/add_two_ints"}}
                        and "request" in event
                        and (event.get("request") or {{}}).get("a") == -1
                    ):
                        verdict = False
                    with LOG.open("a", encoding="utf-8") as handle:
                        handle.write(json.dumps({{"event": event, "verdict": verdict}}, sort_keys=True) + "\\n")
                    await websocket.send(json.dumps({{"verdict": verdict}}))

            async def main():
                async with websockets.serve(handler, "127.0.0.1", {port}):
                    await asyncio.Future()

            asyncio.run(main())
            """
        ),
        encoding="utf-8",
    )


def _write_service_server(path: Path, log_path: Path) -> None:
    path.write_text(
        textwrap.dedent(
            f"""
            import json
            from pathlib import Path
            import rclpy
            from rclpy.node import Node
            from example_interfaces.srv import AddTwoInts

            LOG = Path({str(log_path)!r})
            LOG.parent.mkdir(parents=True, exist_ok=True)

            class Server(Node):
                def __init__(self):
                    super().__init__("rosmonitoring_test_add_two_ints_server")
                    self.create_service(AddTwoInts, "/add_two_ints", self.callback)

                def callback(self, request, response):
                    response.sum = request.a + request.b
                    with LOG.open("a", encoding="utf-8") as handle:
                        handle.write(json.dumps({{"a": request.a, "b": request.b, "sum": response.sum}}) + "\\n")
                    return response

            rclpy.init()
            node = Server()
            try:
                rclpy.spin(node)
            except KeyboardInterrupt:
                pass
            finally:
                node.destroy_node()
                if rclpy.ok():
                    rclpy.shutdown()
            """
        ),
        encoding="utf-8",
    )


def _echo_once(
    workspace: Path, topic: str, msg_type: str, *, env: dict[str, str], transient_local: bool = False
) -> subprocess.Popen:
    qos = "--qos-durability transient_local " if transient_local else ""
    return _start(
        f". install/setup.bash && exec ros2 topic echo --once {qos}{topic} {msg_type}",
        cwd=workspace,
        env=env,
    )


def _publish_once(workspace: Path, topic: str, msg_type: str, payload: str, *, env: dict[str, str]) -> None:
    _run(
        f". install/setup.bash && ros2 topic pub --once {topic} {msg_type} '{payload}'",
        cwd=workspace,
        env=env,
        timeout=12,
    )


def _wait_for_string_topic_value(workspace: Path, topic: str, expected: str, *, env: dict[str, str]) -> list[str]:
    result = _run(
        f"""export ROSMONITORING_TOPIC={topic!r}
export ROSMONITORING_EXPECTED={expected!r}
. install/setup.bash
python3 - <<'PY'
import os
import time

import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

topic = os.environ["ROSMONITORING_TOPIC"]
expected = os.environ["ROSMONITORING_EXPECTED"]
received = []

rclpy.init()
node = rclpy.create_node("rosmonitoring_verdict_probe")
qos = QoSProfile(depth=10)
qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
qos.reliability = ReliabilityPolicy.RELIABLE
node.create_subscription(String, topic, lambda message: received.append(message.data), qos)
deadline = time.time() + 8.0
try:
    while expected not in received and time.time() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
finally:
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()
if expected not in received:
    raise SystemExit("timed out waiting for " + expected + " on " + topic + "; received=" + repr(received))
for item in received:
    print(item)
PY""",
        cwd=workspace,
        env=env,
        timeout=12,
    )
    return [line.strip() for line in result.stdout.splitlines() if line.strip()]


def _wait_for_service(workspace: Path, service: str, *, env: dict[str, str]) -> None:
    def exists() -> bool:
        result = _run(". install/setup.bash && ros2 service list", cwd=workspace, env=env, timeout=5)
        return service in result.stdout.splitlines()

    _wait_for(exists, timeout=15, detail=f"service {service}")


def _wait_for_subscriber(workspace: Path, topic: str, *, env: dict[str, str]) -> None:
    def exists() -> bool:
        result = _run(f". install/setup.bash && ros2 topic info {topic}", cwd=workspace, env=env, timeout=5)
        return "Subscription count: 1" in result.stdout or "Subscription count: 2" in result.stdout

    _wait_for(exists, timeout=15, detail=f"subscriber on {topic}")


def _read_json_url(url: str) -> dict:
    with urllib.request.urlopen(url, timeout=2) as response:
        return json.loads(response.read().decode("utf-8"))


def test_ros2_online_offline_services_ordering_and_status(tmp_path: Path):
    try:
        import rclpy  # noqa: F401
    except Exception as exc:  # pragma: no cover - collection skip handles common case
        pytest.skip(f"rclpy is unavailable: {exc}")

    env = os.environ.copy()
    env["ROS_DOMAIN_ID"] = str(random.randint(120, 220))
    env["PYTHONUNBUFFERED"] = "1"
    env.pop("GTK_PATH", None)
    env.pop("GIO_EXTRA_MODULES", None)

    workspace = tmp_path / "ws"
    source_dir = workspace / "src"
    source_dir.mkdir(parents=True)
    logs = tmp_path / "logs"
    oracle_port = _free_port()
    dashboard_port = _free_port()

    config_path = tmp_path / "config.yaml"
    config_path.write_text(
        textwrap.dedent(
            f"""
            ros_version: ros2
            monitors:
              - monitor:
                  id: online_topic_guard
                  log: {str(logs / "online_topic_guard.jsonl")!r}
                  status: {{enabled: true, log: {str(logs / "status.jsonl")!r}}}
                  oracle: {{url: 127.0.0.1, port: {oracle_port}, action: nothing}}
                  topics:
                    - name: guarded_text
                      type: std_msgs.msg.String
                      action: filter
                      publishers: [source]
              - monitor:
                  id: offline_topic_log
                  log: {str(logs / "offline_topic_log.jsonl")!r}
                  status: {{enabled: true, log: {str(logs / "status.jsonl")!r}}}
                  topics:
                    - name: offline_text
                      type: std_msgs.msg.String
                      action: log
              - monitor:
                  id: service_guard
                  log: {str(logs / "service_guard.jsonl")!r}
                  status: {{enabled: true, log: {str(logs / "status.jsonl")!r}}}
                  oracle: {{url: 127.0.0.1, port: {oracle_port}, action: nothing}}
                  services:
                    - name: add_two_ints
                      type: example_interfaces.srv.AddTwoInts
                      action: filter
              - monitor:
                  id: ordered_pose_log
                  log: {str(logs / "ordered_pose_log.jsonl")!r}
                  status: {{enabled: true, log: {str(logs / "status.jsonl")!r}}}
                  topics:
                    - name: ordered_pose
                      type: geometry_msgs.msg.PoseStamped
                      action: log
                      ordering:
                        enabled: true
                        max_delay_ms: 10000
              - monitor:
                  id: ordered_global_log
                  log: {str(logs / "ordered_global_log.jsonl")!r}
                  status: {{enabled: true, log: {str(logs / "status.jsonl")!r}}}
                  topics:
                    - name: ordered_alpha
                      type: geometry_msgs.msg.PoseStamped
                      action: log
                      ordering:
                        enabled: true
                        max_delay_ms: 10000
                    - name: ordered_beta
                      type: geometry_msgs.msg.PoseStamped
                      action: log
                      ordering:
                        enabled: true
                        max_delay_ms: 10000
            """
        ),
        encoding="utf-8",
    )

    source_pythonpath = str(Path.cwd() / "src")
    env["PYTHONPATH"] = (
        f"{source_pythonpath}{os.pathsep}{env['PYTHONPATH']}" if env.get("PYTHONPATH") else source_pythonpath
    )
    _run(
        f"{sys.executable} -m rosmonitoring.cli generate {config_path} --ros-version ros2 --output {source_dir}",
        cwd=Path.cwd(),
        env=env,
    )
    _run("colcon build --event-handlers console_direct+", cwd=workspace, env=env, timeout=60)

    oracle_log = logs / "oracle.jsonl"
    oracle_script = tmp_path / "oracle.py"
    _write_oracle(oracle_script, oracle_log, oracle_port)

    service_log = logs / "service_server.jsonl"
    service_script = tmp_path / "service_server.py"
    _write_service_server(service_script, service_log)

    oracle = _start(f"exec {sys.executable} {oracle_script}", cwd=tmp_path, env=env)
    server = _start(f"exec {sys.executable} {service_script}", cwd=tmp_path, env=env)
    monitors = [
        _start(
            f". install/setup.bash && exec ros2 run monitor online_topic_guard -- --dashboard --dashboard-port {dashboard_port}",
            cwd=workspace,
            env=env,
        ),
        _start(". install/setup.bash && exec ros2 run monitor offline_topic_log", cwd=workspace, env=env),
        _start(". install/setup.bash && exec ros2 run monitor service_guard", cwd=workspace, env=env),
        _start(". install/setup.bash && exec ros2 run monitor ordered_pose_log", cwd=workspace, env=env),
        _start(". install/setup.bash && exec ros2 run monitor ordered_global_log", cwd=workspace, env=env),
    ]

    try:
        _wait_for_service(workspace, "/add_two_ints", env=env)
        _wait_for_service(workspace, "/add_two_ints_mon", env=env)
        _wait_for_subscriber(workspace, "/guarded_text_mon", env=env)
        _wait_for_subscriber(workspace, "/offline_text", env=env)
        _wait_for_subscriber(workspace, "/ordered_pose", env=env)
        _wait_for_subscriber(workspace, "/ordered_alpha", env=env)
        _wait_for_subscriber(workspace, "/ordered_beta", env=env)
        _wait_for(
            lambda: _read_json_url(f"http://127.0.0.1:{dashboard_port}/api/dashboard")["monitor_config"]["id"]
            == "online_topic_guard",
            timeout=10,
            detail="online monitor dashboard",
        )

        echo = _echo_once(workspace, "/guarded_text", "std_msgs/msg/String", env=env)
        _wait_for_subscriber(workspace, "/guarded_text", env=env)
        _publish_once(workspace, "/guarded_text_mon", "std_msgs/msg/String", "{data: pass}", env=env)
        delivered, _ = echo.communicate(timeout=8)
        verdict_output = _wait_for_string_topic_value(
            workspace, "/online_topic_guard/monitor_verdict", "true", env=env
        )
        assert "data: pass" in delivered
        assert "true" in verdict_output

        blocked_echo = _echo_once(workspace, "/guarded_text", "std_msgs/msg/String", env=env)
        _wait_for_subscriber(workspace, "/guarded_text", env=env)
        _publish_once(workspace, "/guarded_text_mon", "std_msgs/msg/String", "{data: drop}", env=env)
        blocked_verdict_output = _wait_for_string_topic_value(
            workspace, "/online_topic_guard/monitor_verdict", "false", env=env
        )
        assert "false" in blocked_verdict_output
        with pytest.raises(subprocess.TimeoutExpired):
            blocked_echo.communicate(timeout=3)
        _stop(blocked_echo)

        _publish_once(workspace, "/offline_text", "std_msgs/msg/String", "{data: offline}", env=env)
        assert "unknown" in _wait_for_string_topic_value(
            workspace, "/offline_topic_log/monitor_verdict", "unknown", env=env
        )
        offline_rows = _wait_for_file_lines(logs / "offline_topic_log.jsonl", 1)
        assert offline_rows[-1]["topic"] == "offline_text"
        assert offline_rows[-1]["data"] == "offline"

        direct_service = _run(
            ". install/setup.bash && ros2 service call /add_two_ints example_interfaces/srv/AddTwoInts '{a: 1, b: 1}'",
            cwd=workspace,
            env=env,
            timeout=25,
        )
        assert "sum=2" in direct_service.stdout or "sum: 2" in direct_service.stdout

        allowed_service = _run(
            ". install/setup.bash && ros2 service call /add_two_ints_mon example_interfaces/srv/AddTwoInts '{a: 2, b: 3}'",
            cwd=workspace,
            env=env,
            timeout=25,
        )
        assert "sum=5" in allowed_service.stdout or "sum: 5" in allowed_service.stdout
        assert "true" in _wait_for_string_topic_value(workspace, "/service_guard/monitor_verdict", "true", env=env)

        blocked_service = _run(
            ". install/setup.bash && ros2 service call /add_two_ints_mon example_interfaces/srv/AddTwoInts '{a: -1, b: 7}'",
            cwd=workspace,
            env=env,
            timeout=12,
        )
        assert "sum=0" in blocked_service.stdout or "sum: 0" in blocked_service.stdout
        assert "false" in _wait_for_string_topic_value(workspace, "/service_guard/monitor_verdict", "false", env=env)

        _publish_once(
            workspace,
            "/ordered_pose",
            "geometry_msgs/msg/PoseStamped",
            "{header: {stamp: {sec: 20, nanosec: 0}, frame_id: later}, pose: {orientation: {w: 1.0}}}",
            env=env,
        )
        _publish_once(
            workspace,
            "/ordered_pose",
            "geometry_msgs/msg/PoseStamped",
            "{header: {stamp: {sec: 10, nanosec: 0}, frame_id: earlier}, pose: {orientation: {w: 1.0}}}",
            env=env,
        )
        _publish_once(
            workspace,
            "/ordered_pose",
            "geometry_msgs/msg/PoseStamped",
            "{header: {stamp: {sec: 30, nanosec: 0}, frame_id: watermark}, pose: {orientation: {w: 1.0}}}",
            env=env,
        )

        ordered_rows = _wait_for_file_lines(logs / "ordered_pose_log.jsonl", 2)
        assert [row["time"] for row in ordered_rows[-2:]] == [10.0, 20.0]

        _publish_once(
            workspace,
            "/ordered_alpha",
            "geometry_msgs/msg/PoseStamped",
            "{header: {stamp: {sec: 20, nanosec: 0}, frame_id: alpha-later}, pose: {orientation: {w: 1.0}}}",
            env=env,
        )
        _publish_once(
            workspace,
            "/ordered_beta",
            "geometry_msgs/msg/PoseStamped",
            "{header: {stamp: {sec: 10, nanosec: 0}, frame_id: beta-earlier}, pose: {orientation: {w: 1.0}}}",
            env=env,
        )
        _publish_once(
            workspace,
            "/ordered_alpha",
            "geometry_msgs/msg/PoseStamped",
            "{header: {stamp: {sec: 30, nanosec: 0}, frame_id: alpha-watermark}, pose: {orientation: {w: 1.0}}}",
            env=env,
        )

        global_rows = _wait_for_file_lines(logs / "ordered_global_log.jsonl", 2)
        assert [(row["topic"], row["time"]) for row in global_rows[-2:]] == [
            ("ordered_beta", 10.0),
            ("ordered_alpha", 20.0),
        ]

        oracle_rows = _wait_for_file_lines(oracle_log, 5)
        assert any(row["event"].get("topic") == "guarded_text" and row["verdict"] is False for row in oracle_rows)
        assert any(row["event"].get("service") == "add_two_ints" and row["verdict"] is False for row in oracle_rows)

        service_rows = _wait_for_file_lines(service_log, 1)
        assert {"a": 2, "b": 3, "sum": 5} in service_rows
        assert {"a": -1, "b": 7, "sum": 6} not in service_rows

        monitor_service_rows = _wait_for_file_lines(logs / "service_guard.jsonl", 3)
        assert any(row.get("service") == "add_two_ints" and row.get("request", {}).get("a") == 2 for row in monitor_service_rows)
        assert any(row.get("service") == "add_two_ints" and row.get("response", {}).get("sum") == 5 for row in monitor_service_rows)
        assert any(row.get("service") == "add_two_ints" and row.get("request", {}).get("a") == -1 for row in monitor_service_rows)
        assert not any(row.get("service") == "add_two_ints" and row.get("response", {}).get("sum") == 6 for row in monitor_service_rows)

        status_rows = _wait_for_file_lines(logs / "status.jsonl", 8)
        assert any(row.get("monitor") == "online_topic_guard" and row.get("verdict") is False for row in status_rows)
        assert any(row.get("monitor") == "service_guard" and row.get("verdict") is False for row in status_rows)
        assert any(row.get("monitor") == "ordered_global_log" and row.get("ordered") is True for row in status_rows)
        assert not any(row.get("status") == "terminal_verdict" for row in status_rows)

        dashboard_payload = _read_json_url(f"http://127.0.0.1:{dashboard_port}/api/dashboard")
        assert dashboard_payload["monitor_config"]["id"] == "online_topic_guard"
        assert dashboard_payload["monitor_config"]["interfaces"][0]["kind"] == "topic"
        assert dashboard_payload["status"]["violations"] >= 2
        assert "online_topic_guard" in dashboard_payload["recent_events_by_monitor"]
        assert any(row.get("data") == "pass" for row in dashboard_payload["recent_events"])
        assert any(row.get("data") == "drop" for row in dashboard_payload["recent_events"])
    finally:
        for process in monitors:
            _stop(process)
        _stop(server)
        _stop(oracle)


def test_ros2_action_proxy(tmp_path: Path, monkeypatch):
    rclpy = pytest.importorskip("rclpy")
    import websocket
    import yaml
    from action_msgs.msg import GoalStatus
    from example_interfaces.action import Fibonacci
    from rclpy.action import ActionClient
    from rosmonitoring.config import parse_config
    from rosmonitoring.generator import generate_project

    monkeypatch.setenv("ROS_DOMAIN_ID", str(random.randint(120, 220)))
    monkeypatch.setenv("ROS_LOCALHOST_ONLY", "1")
    env = os.environ.copy()
    examples = Path(__file__).resolve().parents[1] / "examples"
    port = _free_port()
    config = yaml.safe_load((examples / "tutorials/tutorial_action.yaml").read_text())
    spec = config["monitors"][0]["monitor"]
    spec["oracle"]["port"] = port
    spec["actions"][0]["ordering"] = {"enabled": True, "max_delay_ms": 25}
    generate_project(parse_config(config), tmp_path / "src")
    _run("colcon build", cwd=tmp_path, env=env, timeout=120)

    def oracle_ready():
        connection = websocket.create_connection(f"ws://127.0.0.1:{port}", timeout=1)
        connection.close()
        return True

    def start(command):
        process = _start(command, cwd=tmp_path, env=env)
        processes.append(process)

    def wait(future):
        rclpy.spin_until_future_complete(node, future, timeout_sec=8)
        assert future.done(), "timed out waiting for action response"
        return future.result()

    def send(order):
        return wait(client.send_goal_async(
            Fibonacci.Goal(order=order), feedback_callback=lambda msg: feedback.append(msg)
        ))

    processes = []
    feedback = []
    rclpy.init()
    node = rclpy.create_node("action_probe")
    client = ActionClient(node, Fibonacci, "/fibonacci_mon")
    try:
        start(f"exec {sys.executable} {examples}/oracles/tutorial_oracle.py --port {port}")
        _wait_for(oracle_ready, detail="tutorial oracle")
        start(f"exec {sys.executable} {examples}/ros2_system/fibonacci_server.py")
        start(". install/setup.bash && exec ros2 run monitor fibonacci_guard")
        assert client.wait_for_server(timeout_sec=12)
        start(". install/setup.bash && exec ros2 topic echo --once --full-length "
              "/fibonacci_guard/monitor_error rosmonitoring_interfaces/msg/MonitorError")
        _wait_for(lambda: node.count_subscribers("/fibonacci_guard/monitor_error") > 0,
                  detail="typed action warning subscriber")
        assert not send(21).accepted  # blocked by oracle
        warning = processes[-1]
        _wait_for(lambda: warning.poll() is not None, detail="typed action warning")
        warning_text = _stop(processes.pop())
        assert "m_service: fibonacci/_action/send_goal" in warning_text, warning_text
        assert "order=21" in warning_text
        assert not send(1).accepted   # rejected by server
        first = send(20)
        second = send(5)
        assert first.accepted and second.accepted
        pending = first.get_result_async()
        completed = wait(second.get_result_async())
        assert completed.status == GoalStatus.STATUS_SUCCEEDED
        assert list(completed.result.sequence) == [0, 1, 1, 2, 3]
        assert any(msg.goal_id == first.goal_id for msg in feedback)
        assert any(msg.goal_id == second.goal_id for msg in feedback)
        canceled = wait(first.cancel_goal_async())
        assert canceled.goals_canceling[0].goal_id == first.goal_id
        assert wait(pending).status == GoalStatus.STATUS_CANCELED

        logs = tmp_path / "logs"
        _wait_for(lambda: (logs / "fibonacci_guard.jsonl").read_text().count('"result":') >= 2)
        rows = _wait_for_file_lines(logs / "fibonacci_guard.jsonl", 1)
        assert all(row["action_name"] == "fibonacci" for row in rows)
        by_order = {row["request"]["goal"]["order"]: row["goal_id"] for row in rows
                    if row["event_kind"] == "start_action_request"}
        assert by_order[5] == {"uuid": list(map(int, second.goal_id.uuid))}
        assert by_order[20] == {"uuid": list(map(int, first.goal_id.uuid))}

        def responses(order, kind):
            return [row["response"] for row in rows if row.get("goal_id") == by_order[order]
                    and row["event_kind"] == kind]

        assert not responses(21, "start_action_response")
        assert not responses(1, "start_action_response")[0]["accepted"]
        assert responses(20, "cancel_action_response")[0]["goals_canceling"][0]["goal_id"] == by_order[20]
        assert responses(5, "get_result_response")[0]["result"]["sequence"] == [0, 1, 1, 2, 3]
        assert responses(20, "get_result_response")[0]["status"] == GoalStatus.STATUS_CANCELED
        status = _wait_for_file_lines(logs / "status.jsonl", 1)
        assert [row["payload"]["goal"] for row in status if row.get("blocked")] == [{"order": 21}]
        oracle = _wait_for_file_lines(logs / "oracle.jsonl", len(rows))
        assert [row["event"] for row in oracle[:len(rows)]] == rows
        assert {row["event_kind"] for row in rows} == {
            "start_action_request", "start_action_response", "get_result_request", "get_result_response",
            "cancel_action_request", "cancel_action_response", "feedback", "status",
        }

        # The Humble CLI only sends cancellation on SIGINT when it has
        # already seen a status for the accepted goal. Unlike ActionClient's
        # cancel_goal_async(), this catches status arriving before acceptance.
        start("exec ros2 action send_goal /fibonacci_mon example_interfaces/action/Fibonacci '{order: 20}' --feedback")

        def cli_has_feedback():
            lines = (logs / "fibonacci_guard.jsonl").read_text().splitlines()
            return any("feedback" in row and row["goal_id"] not in by_order.values()
                       for row in map(json.loads, lines))

        _wait_for(cli_has_feedback, timeout=8, interval=0.05, detail="CLI action feedback")
        cli_output = _stop(processes.pop(), timeout=8)
        assert "Goal finished with status: CANCELED" in cli_output, cli_output

        # A pending get_result must not keep the executor alive after Ctrl+C.
        running = send(20)
        assert running.accepted
        outstanding = running.get_result_async()
        deadline = time.monotonic() + 5.0
        while not any(msg.goal_id == running.goal_id for msg in feedback):
            assert time.monotonic() < deadline
            rclpy.spin_once(node, timeout_sec=0.1)
        assert not outstanding.done()
        report = _stop(processes.pop(), timeout=8)
        assert "Traceback" not in report, report
        assert _wait_for_file_lines(logs / "status.jsonl", 1)[-1]["status"] == "stopped", report
    finally:
        client.destroy()
        node.destroy_node()
        rclpy.shutdown()
        for process in reversed(processes):
            print(_stop(process))


def test_ros2_offline_actions_server_loss_recovery_and_cached_results(tmp_path, monkeypatch):
    """Run a generated monitor, two real action types and their clients in one executor."""
    rclpy = pytest.importorskip("rclpy")
    from action_msgs.msg import GoalStatus
    from action_msgs.srv import CancelGoal
    from action_tutorials_interfaces.action import Fibonacci as OtherFibonacci
    from example_interfaces.action import Fibonacci
    from rclpy.action import ActionClient, ActionServer
    from rclpy.executors import SingleThreadedExecutor
    from std_msgs.msg import String
    from rosmonitoring.config import parse_config
    from rosmonitoring.generator import generate_project

    monkeypatch.setenv("ROS_DOMAIN_ID", str(random.randint(120, 220)))
    monkeypatch.setenv("ROS_LOCALHOST_ONLY", "1")
    events = tmp_path / "events.jsonl"
    status = tmp_path / "status.jsonl"
    config = parse_config({"monitors": [{
        "id": "offline", "log": str(events), "status": {"log": str(status)},
        "topics": [{"name": "a/count", "type": "std_msgs.msg.String", "subscribers": ["listener"]}],
        "actions": [
            {"name": "a/count", "type": "example_interfaces.action.Fibonacci"},
            {"name": "/b/count", "type": "action_tutorials_interfaces.action.Fibonacci"},
        ],
    }]})
    generate_project(config, tmp_path)
    generated = runpy.run_path(str(tmp_path / "monitor/monitor/offline.py"))
    rclpy.init()
    executor = SingleThreadedExecutor()
    monitor = generated["ROSMonitor_offline"]()
    probe = rclpy.create_node("action_probe")
    executor.add_node(monitor)
    executor.add_node(probe)
    primary = ActionClient(probe, Fibonacci, "/a/count_mon")
    other = ActionClient(probe, OtherFibonacci, "/b/count_mon")
    held = []

    def finish(handle):
        handle.succeed()
        return Fibonacci.Result(sequence=[handle.request.order])

    def abort(handle):
        handle.abort()
        return OtherFibonacci.Result(sequence=[-handle.request.order])

    def spin_until(condition):
        deadline = time.monotonic() + 10
        while not condition():
            assert time.monotonic() < deadline, "timed out waiting for ROS2 executor"
            executor.spin_once(timeout_sec=0.1)

    def wait(future):
        spin_until(future.done)
        return future.result()

    server = ActionServer(probe, Fibonacci, "/a/count", finish, handle_accepted_callback=held.append)
    other_server = ActionServer(probe, OtherFibonacci, "/b/count", abort)
    try:
        assert primary.wait_for_server(timeout_sec=5)
        assert other.wait_for_server(timeout_sec=5)
        received = []
        publisher = probe.create_publisher(String, "/a/count", 10)
        probe.create_subscription(String, "/a/count_mon", lambda msg: received.append(msg.data), 10)
        spin_until(lambda: publisher.get_subscription_count() and probe.count_publishers("/a/count_mon"))
        publisher.publish(String(data="same name, separate topic"))
        spin_until(lambda: bool(received))
        proxy = monitor.action_proxies[0]
        original = wait(primary.send_goal_async(Fibonacci.Goal(order=7)))
        assert original.accepted and held[0].goal_id == original.goal_id
        # Compare with the server directly. Some rclpy versions leave the
        # return code at zero while removing the rejected goal from the list.
        cancel_service = probe.create_client(CancelGoal, "/a/count/_action/cancel_goal")
        request = CancelGoal.Request()
        request.goal_info.goal_id = original.goal_id
        direct = wait(cancel_service.call_async(request))
        cancel = wait(original.cancel_goal_async())
        assert cancel == direct and not cancel.goals_canceling
        pending = original.get_result_async()
        spin_until(lambda: bool(proxy.pending))

        # A long action must not monopolize even a single-threaded executor.
        concurrent = wait(other.send_goal_async(OtherFibonacci.Goal(order=3)))
        aborted = wait(concurrent.get_result_async())
        assert aborted.status == GoalStatus.STATUS_ABORTED
        assert list(aborted.result.sequence) == [-3]
        assert not pending.done()

        server.destroy()
        server = None
        assert wait(pending).status == GoalStatus.STATUS_UNKNOWN
        assert not proxy.pending
        missing = wait(primary.send_goal_async(Fibonacci.Goal(order=8)))
        assert not missing.accepted

        server = ActionServer(probe, Fibonacci, "/a/count", finish)
        recovered = wait(primary.send_goal_async(Fibonacci.Goal(order=9)))
        assert recovered.accepted
        for _ in range(2):
            cached = wait(recovered.get_result_async())
            assert cached.status == GoalStatus.STATUS_SUCCEEDED
            assert list(cached.result.sequence) == [9]

        rows = _wait_for_file_lines(events, 1)
        assert received == ["same name, separate topic"]
        assert [row["topic"] for row in rows if "topic" in row and "event_kind" not in row] == ["a/count"]
        results = [(row["action_name"], row["response"]["result"]["sequence"]) for row in rows
                   if row.get("event_kind") == "get_result_response"]
        assert results == [("/b/count", [-3]), ("a/count", [9]), ("a/count", [9])]
        diagnostics = _wait_for_file_lines(status, 1)
        errors = [(r["endpoint"], r["goal_id"]) for r in diagnostics if r["status"] == "action_error"]
        assert errors == [("get_result", bytes(original.goal_id.uuid).hex()),
                          ("send_goal", bytes(missing.goal_id.uuid).hex())]
        assert {r["verdict_raw"] for r in diagnostics if r["status"] == "event"} == {"unknown"}
    finally:
        if server is not None:
            server.destroy()
        other_server.destroy()
        primary.destroy()
        other.destroy()
        executor.shutdown(timeout_sec=1.0)
        monitor.close()
        monitor.destroy_node()
        probe.destroy_node()
        rclpy.shutdown()


def test_ros2_shutdown_flushes_remaining_ordered_events(tmp_path, monkeypatch):
    """Reproduce Ctrl+C on an idle monitor with a partially filled ordering window."""
    rclpy = pytest.importorskip("rclpy")
    from geometry_msgs.msg import PoseStamped
    from rosmonitoring.config import load_config
    from rosmonitoring.generator import generate_project

    monkeypatch.setenv("ROS_DOMAIN_ID", str(random.randint(120, 220)))
    monkeypatch.setenv("ROS_LOCALHOST_ONLY", "1")
    tutorial = Path(__file__).resolve().parents[1] / "examples/tutorials/ordered_pose_log.yaml"
    generate_project(load_config(tutorial), tmp_path)
    rclpy.init()
    probe = rclpy.create_node("ordered_shutdown_probe")
    publisher = probe.create_publisher(PoseStamped, "/ordered_pose", 10)
    process = _start(
        f"exec {sys.executable} monitor/monitor/ordered_pose_log.py",
        cwd=tmp_path, env=os.environ.copy(),
    )
    try:
        _wait_for(lambda: publisher.get_subscription_count() > 0, detail="ordered monitor subscription")
        for sec in (20, 10, 15, 11):
            message = PoseStamped()
            message.header.stamp.sec = sec
            publisher.publish(message)
        log = tmp_path / "logs/ordered_pose_log.jsonl"
        _wait_for_file_lines(log, 1)
        time.sleep(0.25)
    finally:
        output = _stop(process)
        probe.destroy_node()
        rclpy.shutdown()
    assert process.returncode == 0, output
    assert [json.loads(row)["time"] for row in log.read_text().splitlines()] == [10, 11, 15, 20]
    assert json.loads((tmp_path / "logs/status.jsonl").read_text().splitlines()[-1])["status"] == "stopped"


@pytest.mark.parametrize("layout", ["grouped", "explicit"])
def test_ros2_student_endpoint_enforcement_and_remapping(tmp_path, monkeypatch, layout):
    """Drive the eight violation points over DDS with deterministic service replies."""
    rclpy = pytest.importorskip("rclpy")
    import xml.etree.ElementTree as ET
    from action_msgs.msg import GoalInfo, GoalStatus, GoalStatusArray
    from action_msgs.srv import CancelGoal
    from example_interfaces.action import Fibonacci
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import qos_profile_action_status_default
    from unique_identifier_msgs.msg import UUID
    from rosmonitoring.config import parse_config
    from rosmonitoring.generator import generate_project

    monkeypatch.setenv("ROS_DOMAIN_ID", str(random.randint(120, 220)))
    monkeypatch.setenv("ROS_LOCALHOST_ONLY", "1")
    launch = tmp_path / "demo.xml"
    launch.write_text('<launch><node name="client" pkg="bench"/><node name="server" pkg="bench"/></launch>')
    action = "/bench_action_0"
    prefix = action + "/_action/"
    fqn = "example_interfaces.action.Fibonacci"
    spec = {"id": "proxy", "log": str(tmp_path / "events"), "status": {"log": str(tmp_path / "status")},
            "oracle": {"url": "127.0.0.1", "port": _free_port()}}
    if layout == "grouped":
        spec["actions"] = [{"name": action, "type": fqn, "action": "filter",
                            "clients": ["client"], "servers": ["server"]}]
    else:
        def channel(endpoint, ros_type, node):
            return {"type": ros_type, "name": prefix + endpoint, "action": "filter", "publishers": [node]}

        spec["services"] = [channel("send_goal", fqn + "_SendGoal", "client"),
                            channel("get_result", fqn + "_GetResult", "client"),
                            channel("cancel_goal", "action_msgs.srv.CancelGoal", "client")]
        spec["topics"] = [channel("feedback", fqn + "_FeedbackMessage", "server"),
                          channel("status", "action_msgs.msg.GoalStatusArray", "server")]
    config = parse_config({"monitors": [spec], "nodes": [
        {"name": name, "package": "bench", "path": str(launch)} for name in ("client", "server")
    ]})
    generate_project(config, tmp_path)
    generated = runpy.run_path(str(tmp_path / "monitor/monitor/proxy.py"))
    cls = generated["ROSMonitor_proxy"]

    # Real rclpy publishers, subscribers and services. A local verdict function
    # targets one phase at a time without coupling the test to network timing.
    deny = set()
    observed = []

    def verdict(self, event):
        phase = event["event_kind"]
        observed.append(phase)
        return phase not in deny, "currently_false" if phase in deny else "currently_true", None

    cls._connect_oracle = lambda self: None
    cls._oracle_verdict = verdict
    rclpy.init()
    executor = SingleThreadedExecutor()
    monitor = cls()
    nodes = {}
    root = ET.parse(tmp_path / "monitor/launch/demo_instrumented.xml")
    for item in root.findall("node"):
        args = ["--ros-args"]
        for remap in item.findall("remap"):
            args.extend(["-r", remap.get("from") + ":=" + remap.get("to")])
        nodes[item.get("name")] = rclpy.create_node(item.get("name"), cli_args=args)
    client, server = nodes["client"], nodes["server"]
    for node in (monitor, client, server):
        executor.add_node(node)
    goals, results, cancels, feedback, statuses = [], [], [], [], []

    def accept(req, reply):
        goals.append(req)
        reply.accepted = True
        return reply

    def complete(req, reply):
        results.append(req)
        reply.status = GoalStatus.STATUS_SUCCEEDED
        reply.result.sequence = [1, 2, 3]
        return reply

    def cancel(req, reply):
        cancels.append(req)
        reply.goals_canceling = [req.goal_info]
        return reply

    def spin_until(condition):
        deadline = time.monotonic() + 6
        while not condition():
            assert time.monotonic() < deadline, (observed, len(goals), len(results), len(cancels))
            executor.spin_once(timeout_sec=0.05)

    def call(endpoint, request, blocked):
        deny.clear()
        deny.add(blocked)
        future = services[endpoint].call_async(request)
        spin_until(future.done)
        return future.result()

    impl = Fibonacci.Impl
    services = {}
    uid = UUID(uuid=list(range(16)))
    second = UUID(uuid=[23] * 16)
    try:
        for name, interface, handler in [
            ("send_goal", impl.SendGoalService, accept), ("get_result", impl.GetResultService, complete),
            ("cancel_goal", CancelGoal, cancel),
        ]:
            server.create_service(interface, prefix + name, handler)
            services[name] = client.create_client(interface, prefix + name)
            assert services[name].wait_for_service(timeout_sec=5)
        fb_pub = server.create_publisher(impl.FeedbackMessage, prefix + "feedback", 10)
        state_pub = server.create_publisher(GoalStatusArray, prefix + "status", qos_profile_action_status_default)
        client.create_subscription(impl.FeedbackMessage, prefix + "feedback", feedback.append, 10)
        client.create_subscription(GoalStatusArray, prefix + "status", statuses.append, qos_profile_action_status_default)
        spin_until(lambda: fb_pub.get_subscription_count() and state_pub.get_subscription_count()
                   and client.count_publishers(prefix + "feedback") and client.count_publishers(prefix + "status"))

        start = impl.SendGoalService.Request(goal_id=uid, goal=Fibonacci.Goal(order=5))
        assert not call("send_goal", start, "start_action_request").accepted and not goals
        assert not call("send_goal", start, "start_action_response").accepted
        assert goals == [start] and len(cancels) == 1 and cancels[-1].goal_info.goal_id == uid
        assert call("send_goal", start, None).accepted
        result = impl.GetResultService.Request(goal_id=uid)
        assert call("get_result", result, "get_result_request").status == GoalStatus.STATUS_UNKNOWN
        assert not results
        reply = call("get_result", result, "get_result_response")
        assert reply.status == GoalStatus.STATUS_ABORTED and not reply.result.sequence
        assert results == [result]
        req = CancelGoal.Request(goal_info=GoalInfo(goal_id=uid))
        req.goal_info.stamp.sec = 123
        assert call("cancel_goal", req, "cancel_action_request").return_code == CancelGoal.Response.ERROR_REJECTED
        assert len(cancels) == 1
        assert call("cancel_goal", req, "cancel_action_response").return_code == CancelGoal.Response.ERROR_REJECTED
        assert cancels[1:] == [req, req]
        deny.clear()
        deny.add("feedback")
        fb = impl.FeedbackMessage(goal_id=uid, feedback=Fibonacci.Feedback(sequence=[1]))
        fb_pub.publish(fb)
        spin_until(lambda: len(cancels) == 4)
        assert cancels[-1].goal_info == GoalInfo(goal_id=uid)
        deny.add("status")
        snapshot = GoalStatusArray(status_list=[
            GoalStatus(goal_info=GoalInfo(goal_id=key), status=2) for key in (uid, second)
        ])
        state_pub.publish(snapshot)
        spin_until(lambda: len(cancels) == 5)
        assert cancels[-1].goal_info == GoalInfo(goal_id=second)
        deny.clear()
        # A nonviolating publication acts as the delivery barrier for each topic.
        fb.feedback.sequence = [2]
        fb_pub.publish(fb)
        snapshot.status_list[0].status = 4
        state_pub.publish(snapshot)
        spin_until(lambda: feedback and statuses)
        assert feedback == [fb] and statuses == [snapshot]
        assert list(call("get_result", result, None).result.sequence) == [1, 2, 3]
        assert not monitor.action_proxies[0].action_goals
        assert set(observed) == {event[1] for event in generated["ACTION_PHASES"].values()}
        assert len([r for r in map(json.loads, (tmp_path / "status").read_text().splitlines())
                    if r.get("blocked")]) == 8
    finally:
        executor.shutdown()
        monitor.close()
        for node in (client, server, monitor):
            node.destroy_node()
        rclpy.shutdown()
