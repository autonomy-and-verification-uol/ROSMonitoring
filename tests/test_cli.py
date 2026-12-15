from pathlib import Path
import runpy

import pytest
import yaml

from rosmonitoring.cli import main


def test_cli_validate_and_generate(tmp_path: Path):
    config = tmp_path / "config.yaml"
    config.write_text(
        """
monitors:
  - monitor:
      id: m0
      log: ./m0.jsonl
      topics:
        - name: chatter
          type: std_msgs.msg.String
          action: log
""",
        encoding="utf-8",
    )
    assert main(["validate", str(config), "--ros-version", "ros2"]) == 0
    output = tmp_path / "out"
    assert main(["generate", str(config), "--ros-version", "ros2", "--output", str(output)]) == 0
    assert (output / "monitor" / "monitor" / "m0.py").exists()


@pytest.mark.parametrize("version,ros_type,location", [
    ("ros1", "demo.msg.RunAction", "src"),
    ("ros2", "demo.action.Run", "monitor"),
])
def test_cli_action_package_is_self_contained(tmp_path, version, ros_type, location):
    source = tmp_path / "input.yaml"
    source.write_text(yaml.safe_dump({"monitors": [{
        "id": "test_guard", "log": "test.jsonl",
        "actions": [{"name": "robot/run", "type": ros_type}],
    }]}))
    out = tmp_path / "out"
    assert main(["validate", str(source), "--ros-version", version]) == 0
    assert main(["generate", str(source), "--ros-version", version, "--output", str(out)]) == 0
    script = out / "monitor" / location / "test_guard.py"
    result = runpy.run_path(str(script))
    assert result["ROS_VERSION"] == version
    assert result["INTERFACES"][0]["remapped_name"] == "/robot/run_mon"
    assert result["INTERFACES"][0]["action"] == "log"
    assert result["ActionProxy"].__module__ == "<run_path>"
    assert result["dashboard_payload"]()["monitor_config"]["id"] == "test_guard"


@pytest.mark.parametrize("text", ["", "[", "- item", "monitors: 1", "monitors: [false]", None])
def test_invalid_or_missing_config_reports_error_without_writing(text, tmp_path, capsys):
    path = tmp_path / "config.yaml"
    if text is not None:
        path.write_text(text)
    target = tmp_path / "out"
    assert main(["generate", str(path), "--output", str(target)]) == 2
    assert "configuration error" in capsys.readouterr().err
    assert not target.exists()


def test_action_version_override_rejected_before_existing_package_is_changed(tmp_path, capsys):
    tutorial = Path(__file__).resolve().parents[1] / "examples/tutorials/tutorial_action.yaml"
    output = tmp_path / "output"
    args = ["generate", str(tutorial), "--output", str(output)]
    assert main(args) == 0
    previous = {p: p.read_bytes() for p in output.rglob("*") if p.is_file()}
    assert main([*args, "--ros-version", "ros1"]) == 2
    assert "fibonacci" in capsys.readouterr().err
    assert {p: p.read_bytes() for p in output.rglob("*") if p.is_file()} == previous
