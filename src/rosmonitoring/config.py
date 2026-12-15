from __future__ import annotations

from dataclasses import dataclass, field, replace
import keyword
import math
from pathlib import Path
import re
from typing import Any

import yaml


VALID_ACTIONS = {"log", "filter"}
VALID_ROS_VERSIONS = {"ros1", "ros2"}
VALID_ORACLE_ACTIONS = {"nothing", "modify"}

# Suffixes used in the original ROS2 YAML. These types live under the
# generated action's Impl class, not at the top level of the action module.
ACTION_IMPL_TYPES = {
    "send_goal": ("_SendGoal", "SendGoalService"),
    "get_result": ("_GetResult", "GetResultService"),
    "feedback": ("_FeedbackMessage", "FeedbackMessage"),
}
ACTION_SHARED_TYPES = {
    "status": "action_msgs.msg.GoalStatusArray",
    "cancel_goal": "action_msgs.srv.CancelGoal",
}


class ConfigError(ValueError):
    """Raised when a ROSMonitoring configuration is invalid."""


@dataclass(frozen=True)
class NodeSpec:
    name: str
    package: str | None = None
    path: str | None = None


@dataclass(frozen=True)
class OracleSpec:
    url: str = "127.0.0.1"
    port: int = 8080
    action: str = "nothing"
    timeout: float = 2.0

    @property
    def websocket_url(self) -> str:
        return f"ws://{self.url}:{self.port}"


@dataclass(frozen=True)
class OrderingSpec:
    enabled: bool = False
    source: str = "header_stamp"
    max_delay_ms: int = 0


@dataclass(frozen=True)
class StatusSpec:
    enabled: bool = True
    log: str = "rosmonitoring-status.jsonl"


@dataclass(frozen=True)
class InterfaceSpec:
    name: str
    type: str
    action: str = "log"
    kind: str = "topic"
    publishers: tuple[str, ...] = ()
    subscribers: tuple[str, ...] = ()
    ordering: OrderingSpec = field(default_factory=OrderingSpec)
    clients: tuple[str, ...] = ()
    servers: tuple[str, ...] = ()

    @property
    def action_endpoint(self) -> str | None:
        base, _, endpoint = self.normalized_name.rpartition("/_action/")
        if self.kind != "action" and base and (endpoint in ACTION_IMPL_TYPES or endpoint in ACTION_SHARED_TYPES):
            return endpoint
        return None

    @property
    def normalized_name(self) -> str:
        return self.name if self.name.startswith("/") else f"/{self.name}"

    @property
    def remapped_name(self) -> str:
        name = self.normalized_name
        return f"{name}_mon"

    @property
    def python_name(self) -> str:
        value = self.normalized_name.strip("/").replace("/", "_")
        return re.sub(r"[^0-9A-Za-z_]", "_", value) or "root"

    @property
    def is_intercepting(self) -> bool:
        return bool(self.publishers or self.subscribers or self.kind in {"service", "action"})


@dataclass(frozen=True)
class MonitorSpec:
    id: str
    log: str
    topics: tuple[InterfaceSpec, ...] = ()
    services: tuple[InterfaceSpec, ...] = ()
    oracle: OracleSpec | None = None
    silent: bool = False
    warning: int = 1
    status: StatusSpec = field(default_factory=StatusSpec)
    actions: tuple[InterfaceSpec, ...] = ()

    @property
    def interfaces(self) -> tuple[InterfaceSpec, ...]:
        return self.topics + self.services + self.actions

    @property
    def offline(self) -> bool:
        return self.oracle is None


@dataclass(frozen=True)
class ProjectConfig:
    path: str | None
    ros_version: str | None
    nodes: tuple[NodeSpec, ...]
    monitors: tuple[MonitorSpec, ...]


def load_config(path: str | Path, ros_version: str | None = None) -> ProjectConfig:
    source_path = Path(path)
    try:
        with source_path.open("r", encoding="utf-8") as handle:
            raw = yaml.safe_load(handle)
    except (OSError, yaml.YAMLError, UnicodeError) as exc:
        raise ConfigError(f"cannot read {source_path}: {exc}") from exc
    config = parse_config(raw, ros_version=ros_version)
    # Student benchmark configs use absolute paths. Relative launch paths
    # can also travel with their YAML file.
    nodes = tuple(
        replace(node, path=str(source_path.parent / node.path))
        if node.path and not Path(node.path).is_absolute() and (source_path.parent / node.path).is_file()
        else node for node in config.nodes
    )
    return replace(config, nodes=nodes)


def parse_config(raw: dict[str, Any], ros_version: str | None = None) -> ProjectConfig:
    if not isinstance(raw, dict):
        raise ConfigError("configuration must be a YAML mapping")
    selected_ros_version = ros_version or raw.get("ros_version")
    if selected_ros_version is not None:
        selected_ros_version = str(selected_ros_version).lower()
        if selected_ros_version not in VALID_ROS_VERSIONS:
            raise ConfigError(f"ros_version must be one of {sorted(VALID_ROS_VERSIONS)}")

    nodes = tuple(_parse_node(item) for item in _entries(raw, "nodes"))
    monitors = tuple(_parse_monitor(item) for item in _entries(raw, "monitors"))
    if not monitors:
        raise ConfigError("configuration must define at least one monitor")
    ids = set()
    for monitor in monitors:
        if monitor.id in ids:
            raise ConfigError(f"duplicate monitor id {monitor.id!r}")
        ids.add(monitor.id)
        validate_action_types(monitor, selected_ros_version)
        for action in monitor.actions:
            for name in action.clients + action.servers:
                if not any(node.name == name and node.path for node in nodes):
                    raise ConfigError(f"action {action.name} requires node {name!r} with a launch path")
    return ProjectConfig(
        path=raw.get("path"),
        ros_version=selected_ros_version,
        nodes=nodes,
        monitors=monitors,
    )


def validate_action_types(monitor: MonitorSpec, ros_version: str | None) -> None:
    for action in monitor.actions:
        if action.clients or action.servers:
            if ros_version == "ros1" or ".msg." in action.type:
                raise ConfigError("action clients and servers require ROS2")
            if action.action == "filter" and monitor.offline:
                raise ConfigError(f"filtering instrumented action {action.name} requires an oracle")
        if ros_version != "ros2" and re.fullmatch(r"[a-zA-Z_]\w*\.msg\.[a-zA-Z_]\w*Action", action.type):
            continue
        if ros_version != "ros1" and re.fullmatch(r"[a-zA-Z_]\w*\.action\.[a-zA-Z_]\w*", action.type):
            continue
        raise ConfigError(
            f"action {action.name} has invalid type {action.type!r} for {ros_version or 'ROS'}. "
            "Use pkg.msg.NameAction for ROS1 or pkg.action.Name for ROS2"
        )
    if ros_version == "ros1":
        return
    bases = {action.normalized_name for action in monitor.actions}
    seen = set()
    types = {}
    for interface in monitor.topics + monitor.services:
        endpoint = interface.action_endpoint
        if not endpoint:
            continue
        base = interface.normalized_name.rsplit("/_action/", 1)[0]
        if base in bases or interface.normalized_name in seen:
            raise ConfigError(f"duplicate action endpoint {interface.name}")
        seen.add(interface.normalized_name)
        expected = "topic" if endpoint in {"status", "feedback"} else "service"
        if interface.kind != expected:
            raise ConfigError(f"{interface.name} must be a {expected}")
        if expected == "topic" and interface.publishers and interface.subscribers:
            raise ConfigError(f"{interface.name} cannot remap both publishers and subscribers")
        if endpoint in ACTION_IMPL_TYPES:
            suffix, _ = ACTION_IMPL_TYPES[endpoint]
            if not re.fullmatch(r"[a-zA-Z_]\w*\.action\.[a-zA-Z_]\w*" + suffix, interface.type):
                raise ConfigError(f"{interface.name} requires pkg.action.Name{suffix}")
            action_type = interface.type[:-len(suffix)]
            if types.setdefault(base, action_type) != action_type:
                raise ConfigError(f"inconsistent action types for {base}")
        elif interface.type != ACTION_SHARED_TYPES[endpoint]:
            raise ConfigError(f"{interface.name} requires {ACTION_SHARED_TYPES[endpoint]}")


def _entries(data: dict[str, Any], key: str) -> list:
    items = data.get(key)
    if items is None:
        return []
    if not isinstance(items, (list, tuple)):
        raise ConfigError(f"{key} must be a list")
    return items


def _integer(value: Any, field: str) -> int:
    if isinstance(value, bool) or not re.fullmatch(r"[+-]?[0-9]+", str(value)):
        raise ConfigError(f"{field} must be an integer")
    return int(value)


def _unwrap(item: Any, key: str) -> dict[str, Any]:
    if not isinstance(item, dict):
        raise ConfigError(f"{key} entries must be dictionaries")
    if key in item:
        item = item[key]
    if not isinstance(item, dict):
        raise ConfigError(f"{key} entry must be a dictionary")
    return item


def _parse_node(item: Any) -> NodeSpec:
    data = _unwrap(item, "node")
    name = _required_str(data, "name", "node")
    return NodeSpec(name=name, package=_optional_str(data, "package"), path=_optional_str(data, "path"))


def _parse_monitor(item: Any) -> MonitorSpec:
    data = _unwrap(item, "monitor")
    monitor_id = _required_str(data, "id", "monitor")
    if not re.fullmatch(r"[A-Za-z_][0-9A-Za-z_]*", monitor_id) or keyword.iskeyword(monitor_id) or monitor_id == "__init__":
        raise ConfigError(f"monitor id {monitor_id!r} is not a valid Python identifier")
    log = _required_str(data, "log", f"monitor {monitor_id}")
    oracle = _parse_oracle(data.get("oracle"))
    status = _parse_status(data.get("status"))
    topics = tuple(_parse_interface(item, "topic") for item in _entries(data, "topics"))
    services = tuple(_parse_interface(item, "service") for item in _entries(data, "services"))
    actions = tuple(_parse_interface(item, "action") for item in _entries(data, "actions"))
    if len({item.normalized_name for item in actions}) != len(actions):
        raise ConfigError(f"monitor {monitor_id} has duplicate action names")
    if not topics and not services and not actions:
        raise ConfigError(f"monitor {monitor_id} must define at least one topic, service or action")
    return MonitorSpec(
        id=monitor_id,
        log=log,
        topics=topics,
        services=services,
        actions=actions,
        oracle=oracle,
        silent=bool(data.get("silent", False)),
        warning=_integer(data.get("warning", 1), "warning"),
        status=status,
    )


def _parse_oracle(raw: Any) -> OracleSpec | None:
    if raw is None:
        return None
    if not isinstance(raw, dict):
        raise ConfigError("oracle must be a dictionary")
    action = str(raw.get("action", "nothing"))
    if action not in VALID_ORACLE_ACTIONS:
        raise ConfigError(f"oracle action must be one of {sorted(VALID_ORACLE_ACTIONS)}")
    port = _integer(raw.get("port", 8080), "oracle port")
    if not 1 <= port <= 65535:
        raise ConfigError("oracle port must be between 1 and 65535")
    try:
        timeout = float(raw.get("timeout", 2.0))
    except (ValueError, TypeError, OverflowError) as exc:
        raise ConfigError("oracle timeout must be a number") from exc
    if not math.isfinite(timeout) or timeout <= 0:
        raise ConfigError("oracle timeout must be a positive finite number")
    return OracleSpec(
        url=str(raw.get("url", "127.0.0.1")),
        port=port,
        action=action,
        timeout=timeout,
    )


def _parse_status(raw: Any) -> StatusSpec:
    if raw is None:
        return StatusSpec()
    if not isinstance(raw, dict):
        raise ConfigError("status must be a dictionary")
    return StatusSpec(enabled=bool(raw.get("enabled", True)), log=str(raw.get("log", "rosmonitoring-status.jsonl")))


def _parse_interface(item: Any, kind: str) -> InterfaceSpec:
    if not isinstance(item, dict):
        raise ConfigError(f"{kind} entries must be dictionaries")
    name = _required_str(item, "name", kind)
    if kind == "action" and name.endswith("/"):
        name = name[:-1]
    msg_type = _required_str(item, "type", kind)
    parts = msg_type.split(".")
    if len(parts) < 2 or any(not part.isidentifier() or keyword.iskeyword(part) for part in parts):
        raise ConfigError(f"{kind} {name} requires a Python type path, got {msg_type!r}")
    if kind == "action" and not re.fullmatch(r"/?[A-Za-z_][A-Za-z0-9_]*(/[A-Za-z_][A-Za-z0-9_]*)*", name):
        raise ConfigError(f"invalid action name {name!r}")
    action = str(item.get("action", "log"))
    if action not in VALID_ACTIONS:
        raise ConfigError(f"{kind} {name} action must be one of {sorted(VALID_ACTIONS)}")

    ordering = _parse_ordering(item)
    for field in ("clients", "servers"):
        if kind == "action" and field in item:
            values = _entries(item, field)
            if not values or not all(isinstance(value, str) and value.strip() for value in values):
                raise ConfigError(f"{field} must list node names")
    return InterfaceSpec(
        name=name,
        type=msg_type,
        action=action,
        kind=kind,
        publishers=tuple(str(v) for v in _entries(item, "publishers")),
        subscribers=tuple(str(v) for v in _entries(item, "subscribers")),
        ordering=ordering,
        clients=tuple(item.get("clients", ())) if kind == "action" else (),
        servers=tuple(item.get("servers", ())) if kind == "action" else (),
    )


def _parse_ordering(item: dict[str, Any]) -> OrderingSpec:
    raw = item.get("ordering")
    legacy_ordered = bool(item.get("ordered", False))
    if raw is None:
        return OrderingSpec(enabled=legacy_ordered)
    if isinstance(raw, bool):
        return OrderingSpec(enabled=raw)
    if not isinstance(raw, dict):
        raise ConfigError("ordering must be a boolean or dictionary")
    delay = _integer(raw.get("max_delay_ms", 0), "max_delay_ms")
    if delay < 0:
        raise ConfigError("max_delay_ms must be non-negative")
    return OrderingSpec(
        enabled=bool(raw.get("enabled", legacy_ordered)),
        source=str(raw.get("source", raw.get("order_by", "header_stamp"))),
        max_delay_ms=delay,
    )


def _required_str(data: dict[str, Any], key: str, context: str) -> str:
    value = data.get(key)
    if value is None or str(value).strip() == "":
        raise ConfigError(f"{context} requires {key}")
    return str(value)


def _optional_str(data: dict[str, Any], key: str) -> str | None:
    value = data.get(key)
    if value is None:
        return None
    return str(value)
