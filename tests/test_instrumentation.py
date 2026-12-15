import xml.etree.ElementTree as ET

import pytest

from rosmonitoring.config import ConfigError, load_config, parse_config
from rosmonitoring.generator import render_project
from rosmonitoring.instrumentation import add_ros1_remaps, render_ros2_action_launches


@pytest.mark.parametrize("endpoint", ["chatter", "set_bool", "robot/count"])
def test_ros1_remaps_only_the_selected_node_once(tmp_path, endpoint):
    launch = tmp_path / "example.launch"
    launch.write_text("""<launch>
      <group ns="robot">
        <node name="client" pkg="demo" type="client">
          <remap from="existing" to="other"/>
        </node>
        <node name="server" pkg="demo" type="server"/>
      </group>
    </launch>""")
    remaps = {endpoint: endpoint + "_mon", "existing": "other"}
    assert add_ros1_remaps(launch, "client", remaps)
    root = ET.parse(launch)
    client, server = root.findall(".//node")
    assert len(client.findall("remap")) == 2
    assert {r.get("from"): r.get("to") for r in client.findall("remap")} == remaps
    assert not server.findall("remap")
    previous = launch.read_bytes()
    assert not add_ros1_remaps(launch, "client", remaps)
    assert not add_ros1_remaps(launch, "missing", remaps)
    assert launch.read_bytes() == previous


def test_invalid_launch_file_is_left_untouched(tmp_path):
    launch = tmp_path / "broken.launch"
    launch.write_text("<launch><node")
    with pytest.raises(ET.ParseError):
        add_ros1_remaps(launch, "client", {"run": "run_mon"})
    assert launch.read_text() == "<launch><node"


def _node(name, path):
    return {"node": {"name": name, "package": "action_benchmark", "path": str(path)}}


def _action(name="/bench_action_0", **roles):
    return {"name": name, "type": "example_interfaces.action.Fibonacci", "action": "filter", **roles}


def _config(nodes=(), **interfaces):
    return parse_config({
        "ros_version": "ros2", "nodes": nodes,
        "monitors": [{"monitor": {
            "id": "action_benchmark_monitor", "log": "/dev/null",
            "oracle": {"url": "127.0.0.1", "port": 8080, "action": "nothing"},
            **interfaces,
        }}],
    })


@pytest.mark.parametrize("count", [1, 20])
def test_ros2_benchmark_instruments_both_roles_in_one_copy(tmp_path, count):
    launch = tmp_path / "run.launch"
    original = """<launch>
      <arg name="n" default="5"/>
      <node pkg="action_benchmark" exec="bench_server" name="bench_server">
        <param name="n" value="$(var n)"/>
      </node>
      <node pkg="action_benchmark" exec="bench_client" name="bench_client" on_exit="shutdown">
        <remap from="/bench_action_0/_action/send_goal" to="/bench_action_0/_action/send_goal_mon"/>
      </node>
    </launch>"""
    launch.write_text(original)
    config = _config(
        [_node("bench_client", launch), _node("bench_server", launch)],
        actions=[_action(f"/bench_action_{i}", clients=["bench_client"], servers=["bench_server"])
                 for i in range(count)],
    )
    files = render_ros2_action_launches(config)
    assert files.keys() == {"run_instrumented.launch"}
    assert list(tmp_path.iterdir()) == [launch]
    assert launch.read_text() == original
    root = ET.fromstring(files["run_instrumented.launch"])
    server, client = root.findall("node")
    assert root.find("arg").get("default") == "5"
    assert server.find("param").get("value") == "$(var n)"
    assert client.get("on_exit") == "shutdown"
    for node, leaves in ((server, ["feedback", "status"]), (client, ["send_goal", "cancel_goal", "get_result"])):
        from_names = [f"/bench_action_{i}/_action/{leaf}" for i in range(count) for leaf in leaves]
        remaps = node.findall("remap")
        assert len(remaps) == len(from_names)
        assert {tag.get("from"): tag.get("to") for tag in remaps} == {n: n + "_mon" for n in from_names}


def test_ros2_separate_launches_respect_packages_and_relative_paths(tmp_path, monkeypatch):
    monkeypatch.chdir(tmp_path)
    for name in ("client", "server"):
        (tmp_path / f"{name}.xml").write_text(f"""<launch>
          <node name="{name}" pkg="unrelated"/>
          <group><node name="{name}" pkg="action_benchmark">
            <remap from="keep" to="this"/>
          </node></group>
        </launch>""")
    config = _config(
        [_node("client", "client.xml"), _node("server", "server.xml")],
        actions=[_action("ns/counter", clients=["client"], servers=["server"])],
    )
    files = render_ros2_action_launches(config)
    assert files.keys() == {"client_instrumented.xml", "server_instrumented.xml"}
    for name, count in (("client", 3), ("server", 2)):
        root = ET.fromstring(files[f"{name}_instrumented.xml"])
        assert not root.findall("node/remap")
        remaps = root.findall("group/node/remap")
        assert remaps[0].attrib == {"from": "keep", "to": "this"}
        assert len(remaps) == count + 1
        assert all(r.get("from").startswith("/ns/counter/_action/") for r in remaps[1:])


def test_ros2_generated_package_installs_xml_resolved_relative_to_yaml(tmp_path):
    (tmp_path / "run.launch").write_text('<launch><node name="client" pkg="demo" exec="driver"/></launch>')
    yaml = tmp_path / "monitor.yaml"
    yaml.write_text("""
nodes:
  - node: {name: client, package: demo, path: run.launch}
monitors:
  - monitor:
      id: recorder
      log: /dev/null
      actions:
        - name: /fibonacci/
          type: example_interfaces.action.Fibonacci
          action: log
          clients: [client]
""")
    files = {str(f.path): f.content for f in render_project(load_config(yaml), "ros2")}
    root = ET.fromstring(files["monitor/launch/run_instrumented.launch"])
    assert {tag.get("from") for tag in root.findall("node/remap")} == {
        "/fibonacci/_action/send_goal", "/fibonacci/_action/get_result", "/fibonacci/_action/cancel_goal"
    }
    assert "launch/run_instrumented.launch" in files["monitor/setup.py"]
    assert "launch/monitor.launch.py" in files["monitor/setup.py"]


def test_ros2_explicit_endpoints_only_redirect_selected_channels(tmp_path):
    launch = tmp_path / "select.launch"
    launch.write_text('<launch><node pkg="action_benchmark" name="driver"/></launch>')
    config = _config(
        [_node("driver", launch)],
        services=[{"name": "/nav/_action/send_goal", "type": "nav2_msgs.action.NavigateToPose_SendGoal",
                   "publishers": ["driver"], "action": "filter"}],
        topics=[
            {"name": "/nav/_action/status", "type": "action_msgs.msg.GoalStatusArray", "subscribers": ["driver"]},
            {"name": "/chatter", "type": "std_msgs.msg.String", "publishers": ["manual"]},
        ],
    )
    root = ET.fromstring(render_ros2_action_launches(config)["select_instrumented.launch"])
    assert {tag.get("from"): tag.get("to") for tag in root.findall("node/remap")} == {
        "/nav/_action/send_goal": "/nav/_action/send_goal_mon",
        "/nav/_action/status": "/nav/_action/status_mon",
    }


def test_ros2_manually_instrumented_and_unrelated_paths_need_no_launch():
    explicit = _config(services=[{
        "name": "/nav/_action/send_goal", "type": "nav2_msgs.action.NavigateToPose_SendGoal",
        "publishers": ["driver"], "action": "filter",
    }])
    assert render_ros2_action_launches(explicit) == {}
    assert render_ros2_action_launches(_config([_node("unused", "missing")], actions=[_action()])) == {}


@pytest.mark.parametrize("source", [
    None,
    "<launch><node",
    "<root/>",
    '<launch><node pkg="wrong" name="client"/></launch>',
    '<launch><node pkg="action_benchmark" name="another"/></launch>',
    '<launch><node pkg="action_benchmark" name="client"/><node pkg="action_benchmark" name="client"/></launch>',
    '<launch><node pkg="action_benchmark" name="client">'
    '<remap from="/bench_action_0/_action/send_goal" to="other"/></node></launch>',
], ids=["missing", "malformed", "bad-root", "wrong-package", "unknown", "ambiguous", "conflict"])
def test_ros2_launch_errors_are_config_errors_without_writes(tmp_path, source):
    launch = tmp_path / "run.launch"
    if source is not None:
        launch.write_text(source)
    config = _config([_node("client", launch)], actions=[_action(clients=["client"])])
    with pytest.raises(ConfigError):
        render_ros2_action_launches(config)
    if source is not None:
        assert launch.read_text() == source
    assert not (tmp_path / "run_instrumented.launch").exists()


@pytest.mark.parametrize("nodes", [
    [],
    [_node("unrelated", "run.launch")],
    [{"name": "client", "package": "action_benchmark"}],
    [_node("client", "a.launch"), _node("client", "b.launch")],
])
def test_ros2_unknown_or_incomplete_action_node(nodes):
    with pytest.raises(ConfigError, match="client"):
        render_ros2_action_launches(_config(nodes, actions=[_action(clients=["client"])]))


def test_ros2_detects_generated_filename_collision(tmp_path):
    nodes = []
    for name in ("client", "server"):
        source = tmp_path / name / "run.launch"
        source.parent.mkdir()
        source.write_text(f'<launch><node pkg="action_benchmark" name="{name}"/></launch>')
        nodes.append(_node(name, source))
    config = _config(nodes, actions=[_action(clients=["client"], servers=["server"])])
    with pytest.raises(ConfigError, match="run_instrumented.launch"):
        render_ros2_action_launches(config)
