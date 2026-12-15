from __future__ import annotations

from pathlib import Path
import xml.etree.ElementTree as ET

from .config import ConfigError, NodeSpec, ProjectConfig


def _action_endpoints(config: ProjectConfig) -> dict[str, set[str]]:
    """Collect the endpoints to redirect for each named application node."""
    endpoints: dict[str, set[str]] = {}
    for monitor in config.monitors:
        for action in monitor.actions:
            prefix = action.normalized_name + "/_action/"
            for name in action.clients:
                endpoints.setdefault(name, set()).update(
                    prefix + leaf for leaf in ("send_goal", "get_result", "cancel_goal")
                )
            for name in action.servers:
                endpoints.setdefault(name, set()).update(prefix + leaf for leaf in ("feedback", "status"))
        # With no node declarations, publishers/subscribers are routing hints
        # for the monitor and application remapping is handled externally.
        if config.nodes:
            for interface in monitor.topics + monitor.services:
                if interface.action_endpoint:
                    for name in interface.publishers + interface.subscribers:
                        endpoints.setdefault(name, set()).add(interface.normalized_name)
    return endpoints


def _remap_action_node(root: ET.Element, node: NodeSpec, endpoints: set[str]) -> None:
    matches = [
        element for element in root.iter("node")
        if element.get("name") == node.name and (node.package is None or element.get("pkg") == node.package)
    ]
    if len(matches) != 1:
        raise ConfigError(f"expected exactly one node {node.name!r} in {node.path}, found {len(matches)}")
    target = matches[0]
    for source in sorted(endpoints):
        destination = source + "_mon"
        existing = [tag.get("to") for tag in target.findall("remap") if tag.get("from") == source]
        if not existing:
            ET.SubElement(target, "remap", {"from": source, "to": destination})
        elif any(value != destination for value in existing):
            raise ConfigError(f"conflicting remap for {source!r} on node {node.name!r} in {node.path}")


def render_ros2_action_launches(config: ProjectConfig) -> dict[str, str]:
    """Render instrumented copies of ROS2 XML launches, leaving source files untouched."""
    endpoints = _action_endpoints(config)
    launches: dict[Path, list[NodeSpec]] = {}
    for name in endpoints:
        matches = [node for node in config.nodes if node.name == name]
        if not matches:
            raise ConfigError(f"unknown action node {name!r}")
        if len(matches) > 1:
            raise ConfigError(f"duplicate action node {name!r}")
        node = matches[0]
        if not node.path:
            raise ConfigError(f"action node {name!r} requires a launch path")
        path = Path(node.path).absolute()
        launches.setdefault(path, []).append(node)

    rendered = {}
    for path, nodes in launches.items():
        filename = f"{path.stem}_instrumented{path.suffix}"
        if filename in rendered:
            raise ConfigError(f"multiple action launch files would generate {filename!r}")
        try:
            parser = ET.XMLParser(target=ET.TreeBuilder(insert_comments=True, insert_pis=True))
            root = ET.parse(path, parser=parser).getroot()
        except (OSError, ET.ParseError, LookupError, ValueError) as exc:
            raise ConfigError(f"cannot read action launch XML {path}: {exc}") from exc
        if root.tag != "launch":
            raise ConfigError(f"expected a <launch> root in {path}")
        for node in nodes:
            _remap_action_node(root, node, endpoints[node.name])
        ET.indent(root)
        rendered[filename] = ET.tostring(root, encoding="unicode") + "\n"
    return rendered


def add_ros1_remaps(launch_path: str | Path, node_name: str, remaps: dict[str, str]) -> bool:
    """Add missing remap tags to a ROS1 XML launch file.

    Returns True when the file was changed. The function is intentionally small
    and deterministic so it can be used in tests and reviewed before applying
    invasive instrumentation to application launch files.
    """
    path = Path(launch_path)
    tree = ET.parse(path)
    root = tree.getroot()
    changed = False
    for node in root.iter("node"):
        if node.attrib.get("name") != node_name:
            continue
        existing = {(child.attrib.get("from"), child.attrib.get("to")) for child in node.findall("remap")}
        for src, dst in remaps.items():
            if (src, dst) in existing:
                continue
            ET.SubElement(node, "remap", {"from": src, "to": dst})
            changed = True
    if changed:
        tree.write(path, encoding="unicode")
    return changed
