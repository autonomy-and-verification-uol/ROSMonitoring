"""Keep copyable examples in the two READMEs in sync with the generator."""

import ast
import asyncio
import json
from pathlib import Path
import re
import shutil
import subprocess

import pytest
import yaml

from rosmonitoring.config import parse_config
from rosmonitoring.generator import render_project


ROOT = Path(__file__).resolve().parents[1]
GUIDES = [ROOT / "README.md", ROOT / "examples/README.md"]


def snippets(path, language):
    source = path.read_text(encoding="utf-8")
    return re.findall(r"^`{3}" + language + r"\n(.*?)^`{3}$", source, re.MULTILINE | re.DOTALL)


@pytest.mark.parametrize("guide", GUIDES, ids=["main", "examples"])
def test_local_readme_links_resolve(guide):
    for link in re.findall(r"\]\(([^)]+)\)", guide.read_text(encoding="utf-8")):
        if "://" in link:
            continue
        path, _, anchor = link.partition("#")
        target = guide.parent / path if path else guide
        assert target.exists(), link
        if anchor:
            headings = re.findall(r"^#+ (.*)$", target.read_text(encoding="utf-8"), re.MULTILINE)
            slugs = [re.sub(r"[^\w -]", "", title.lower()).replace(" ", "-") for title in headings]
            assert anchor in slugs, link


@pytest.mark.skipif(shutil.which("bash") is None, reason="README commands use Bash")
@pytest.mark.parametrize("guide", GUIDES, ids=["main", "examples"])
def test_readme_shell_examples_parse(guide):
    for command in snippets(guide, "bash"):
        result = subprocess.run(["bash", "-n"], input=command, capture_output=True, text=True, timeout=5)
        assert result.returncode == 0, f"{command}\n{result.stderr}"


def test_readme_configs_generate_importable_monitors():
    configs = snippets(GUIDES[0], "yaml")
    configs.extend(re.findall(r"<<'YAML'\n(.*?)^YAML$", GUIDES[0].read_text(), re.MULTILINE | re.DOTALL))
    actions = set()
    for snippet in configs:
        raw = yaml.safe_load(snippet)
        if "monitors" not in raw:
            continue  # shown as a fragment, e.g. ordered: true
        project = parse_config(raw)
        version = project.ros_version or "ros2"
        for file in render_project(project, version):
            if file.path.suffix == ".py":
                compile(file.content, str(file.path), "exec")
        if any(monitor.actions for monitor in project.monitors):
            actions.add(version)
    assert actions == {"ros1", "ros2"}


def test_readme_json_and_action_trace_examples():
    for snippet in snippets(GUIDES[0], "json"):
        assert isinstance(json.loads(snippet), dict)
    trace, = snippets(GUIDES[0], "jsonl")
    rows = [json.loads(line) for line in trace.splitlines()]
    assert {tuple(row["goal_id"]["uuid"]) for row in rows} == {tuple(range(1, 17))}
    assert {row["action_name"] for row in rows} == {"fibonacci"}
    assert rows[-1]["response"]["result"]["sequence"] == [0, 1, 1, 2]


def test_readme_oracle_replies_to_each_message_in_one_session():
    code = next(block for block in snippets(GUIDES[0], "python") if "async def handler(" in block)
    # Test the documented handler alone, without starting a network listener.
    handler = next(node for node in ast.parse(code).body
                   if isinstance(node, ast.AsyncFunctionDef) and node.name == "handler")
    namespace = {"json": json}
    exec(compile(ast.Module(body=[handler], type_ignores=[]), "README.md", "exec"), namespace)
    replies = []

    class Session:
        async def __aiter__(self):
            for event in [
                {"topic": "chatter", "data": "drop"},
                {"action_name": "fibonacci", "event_kind": "start_action_request", "request": {"goal": {"order": 20}}},
                {"action_name": "fibonacci", "event_kind": "start_action_request", "request": {"goal": {"order": 21}}},
                {"action_name": "fibonacci", "event_kind": "cancel_action_request", "request": {}},
            ]:
                yield json.dumps(event)

        async def send(self, message):
            replies.append(json.loads(message)["verdict"])

    asyncio.run(namespace["handler"](Session()))
    assert replies == ["currently_false", "currently_true", "currently_false", "currently_true"]
