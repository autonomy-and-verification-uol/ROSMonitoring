from __future__ import annotations

from collections import deque
import json
from pathlib import Path
from typing import Any


def _jsonl_rows(log_path: str | Path):
    path = Path(log_path)
    if not path.is_file():
        return
    with path.open("r", encoding="utf-8") as handle:
        for line in handle:
            try:
                item = json.loads(line)
            except json.JSONDecodeError:
                continue
            if isinstance(item, dict):
                yield item


def _scan_status(log_path, recent=None, metadata=None):
    """Count all events while retaining only the tail and latest configuration."""
    monitors = {}
    events = violations = 0
    for item in _jsonl_rows(log_path):
        monitor_id = item.get("monitor", "unknown")
        if recent is not None:
            recent.append(item)
        if metadata is not None and "monitor" in item:
            config = metadata.setdefault(monitor_id, {"monitor": monitor_id})
            for field in ("ros_version", "log_path", "interfaces"):
                if field in item:
                    config[field] = item[field]
        monitor = monitors.setdefault(
            monitor_id,
            {"status": "unknown", "last_seen": None, "events": 0, "violations": 0, "interfaces": {}},
        )
        monitor["status"] = item.get("status", monitor["status"])
        monitor["last_seen"] = item.get("time", monitor["last_seen"])
        if item.get("status") == "event":
            events += 1
            monitor["events"] += 1
            interface = item.get("interface", "unknown")
            monitor["interfaces"][interface] = monitor["interfaces"].get(interface, 0) + 1
            if item.get("verdict") is False:
                violations += 1
                monitor["violations"] += 1
    return {"monitors": monitors, "events": events, "violations": violations}


def read_status(log_path: str | Path) -> dict[str, Any]:
    return _scan_status(log_path)


def read_jsonl_tail(log_path: str | Path, limit: int = 200) -> list[dict[str, Any]]:
    return list(deque(_jsonl_rows(log_path), maxlen=max(0, limit)))


def monitor_event_log_paths(status_rows: list[dict[str, Any]]) -> dict[str, str]:
    paths: dict[str, str] = {}
    for item in status_rows:
        monitor = item.get("monitor")
        log_path = item.get("log_path")
        if monitor and log_path:
            paths[str(monitor)] = str(log_path)
    return paths


def read_monitor_events(
    status_rows: list[dict[str, Any]],
    *,
    default_monitor: str | None = None,
    default_log_path: str | Path | None = None,
) -> dict[str, list[dict[str, Any]]]:
    paths = monitor_event_log_paths(status_rows)
    if default_monitor and default_log_path:
        paths.setdefault(default_monitor, str(default_log_path))
    events: dict[str, list[dict[str, Any]]] = {}
    for monitor, path in sorted(paths.items()):
        rows = []
        for event in read_jsonl_tail(path):
            annotated = dict(event)
            annotated["_monitor"] = monitor
            rows.append(annotated)
        events[monitor] = rows
    return events


def monitor_configs_from_status_rows(
    status_rows: list[dict[str, Any]],
    current_config: dict[str, Any] | None = None,
) -> dict[str, dict[str, Any]]:
    configs: dict[str, dict[str, Any]] = {}
    if current_config and current_config.get("id"):
        configs[str(current_config["id"])] = dict(current_config)
    for item in status_rows:
        monitor = item.get("monitor")
        if not monitor:
            continue
        config = configs.setdefault(str(monitor), {"id": str(monitor)})
        if item.get("ros_version"):
            config["ros_version"] = item["ros_version"]
        if item.get("log_path"):
            config["log_path"] = item["log_path"]
        if item.get("interfaces"):
            config["interfaces"] = item["interfaces"]
    return configs


def build_dashboard_payload(
    status_log_path: str | Path,
    *,
    event_log_path: str | Path | None = None,
    monitor_config: dict[str, Any] | None = None,
) -> dict[str, Any]:
    recent_status = deque(maxlen=200)
    metadata = {}
    summary = _scan_status(status_log_path, recent_status, metadata)
    config_rows = list(metadata.values())
    default_monitor = None
    if monitor_config:
        default_monitor = monitor_config.get("id")
    events_by_monitor = read_monitor_events(
        config_rows,
        default_monitor=default_monitor,
        default_log_path=event_log_path,
    )
    recent_events = []
    for rows in events_by_monitor.values():
        recent_events.extend(rows)
    recent_events.sort(key=lambda item: item.get("time", 0))
    return {
        "status": summary,
        "status_log": str(status_log_path),
        "event_log": str(event_log_path) if event_log_path else None,
        "event_logs": monitor_event_log_paths(config_rows),
        "recent_status": list(recent_status),
        "recent_events": recent_events[-200:],
        "recent_events_by_monitor": events_by_monitor,
        "monitor_config": monitor_config or {},
        "monitor_configs": monitor_configs_from_status_rows(config_rows, monitor_config),
    }
