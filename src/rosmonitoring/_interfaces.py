"""ROS2 interface package bundled with generated action monitors."""

from __future__ import annotations


def error_interface_files() -> dict[str, str]:
    """Keep the original MonitorError field names, types and wire order."""
    return {
        "rosmonitoring_interfaces/msg/MonitorError.msg": """\
string m_topic
string m_service
string m_content
string m_property
float64 m_time
""",
        "rosmonitoring_interfaces/package.xml": """\
<?xml version="1.0"?>
<package format="3">
  <name>rosmonitoring_interfaces</name>
  <version>3.0.0</version>
  <description>ROSMonitoring violation messages.</description>
  <maintainer email="maintainer@example.com">ROSMonitoring</maintainer>
  <license>MIT</license>
  <buildtool_depend>ament_cmake</buildtool_depend>
  <build_depend>rosidl_default_generators</build_depend>
  <exec_depend>rosidl_default_runtime</exec_depend>
  <member_of_group>rosidl_interface_packages</member_of_group>
  <export>
    <build_type>ament_cmake</build_type>
  </export>
</package>
""",
        "rosmonitoring_interfaces/CMakeLists.txt": """\
cmake_minimum_required(VERSION 3.8)
project(rosmonitoring_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME} "msg/MonitorError.msg")
ament_export_dependencies(rosidl_default_runtime)
ament_package()
""",
    }
