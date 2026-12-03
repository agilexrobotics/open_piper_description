"""Display generated Open Piper CAD reference or articulated visualization prototype."""
import json
import math
import xml.etree.ElementTree as ET
from pathlib import Path
import re

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import xacro


def setup(context):
    package = Path(get_package_share_directory("open_piper_description"))
    configuration = LaunchConfiguration("configuration").perform(context)
    mode = LaunchConfiguration("mode").perform(context)
    use_gui = LaunchConfiguration("use_gui").perform(context).lower() in ("true", "1", "yes")
    if not re.fullmatch(r"[a-z0-9_]+", configuration):
        raise ValueError("configuration must be a generated ASCII model identifier")
    suffix = {"reference": "reference.urdf", "raw": "raw.urdf", "static": "static.urdf",
              "articulated": "articulated.urdf.xacro"}[mode]
    model = package / "urdf" / "open_piper" / f"{configuration}_{suffix}"
    if not model.exists():
        raise FileNotFoundError(f"Generated model not found: {model}. See README.md.")
    robot = ET.fromstring(xacro.process_file(str(model)).toxml())
    if LaunchConfiguration("with_world").perform(context).lower() == "true":
        xyz = LaunchConfiguration("world_xyz").perform(context)
        rpy = LaunchConfiguration("world_rpy").perform(context)
        for value in (xyz, rpy):
            numbers = [float(v) for v in value.split()]
            if len(numbers) != 3 or not all(math.isfinite(v) for v in numbers):
                raise ValueError("world_xyz and world_rpy require three finite numbers")
        ET.SubElement(robot, "link", name="world")
        mount = ET.SubElement(robot, "joint", name="world_to_base_joint", type="fixed")
        ET.SubElement(mount, "parent", link="world")
        ET.SubElement(mount, "child", link="base_link")
        ET.SubElement(mount, "origin", xyz=xyz, rpy=rpy)
    description = ET.tostring(robot, encoding="unicode")
    rviz = LaunchConfiguration("rviz_config").perform(context)
    with_rviz = LaunchConfiguration("with_rviz").perform(context).lower() in ("true", "1", "yes")
    actions = [LogInfo(msg=f"Open Piper: {mode} / {configuration}"),
               Node(package="robot_state_publisher", executable="robot_state_publisher",
                    output="screen", parameters=[{"robot_description": description}])]
    if mode == "articulated":
        defaults = package / "config" / "open_piper" / f"{configuration}_joint_defaults.yaml"
        actions.append(LogInfo(msg="VISUALIZATION PROTOTYPE: grippers locked; mounting and wrist "
                                   "attachment assumptions are NOT hardware calibration or validated dynamics."))
        actions.append(Node(package="joint_state_publisher_gui" if use_gui else "joint_state_publisher",
                            executable="joint_state_publisher_gui" if use_gui else "joint_state_publisher",
                            output="screen", parameters=[str(defaults)]))
    if mode == "raw":
        actions.append(LogInfo(msg="Raw CAD field-of-view geometry is preserved; semantic base_link axes are used."))
    if mode == "static":
        actions.append(LogInfo(msg="All-fixed model frozen at the source Piper URDF zero-joint pose."))
    if with_rviz:
        actions.append(Node(package="rviz2", executable="rviz2", output="screen", arguments=["-d", rviz]))
    return actions


def generate_launch_description():
    package = Path(get_package_share_directory("open_piper_description"))
    catalog = package / "config/open_piper/models.json"
    configurations = [m["id"] for m in json.loads(catalog.read_text())["models"]]
    return LaunchDescription([
        DeclareLaunchArgument("configuration", default_value="open_piper_x600_d435",
                              choices=configurations, description="Converted STEP assembly configuration"),
        DeclareLaunchArgument("mode", default_value="articulated",
                              choices=["reference", "articulated", "raw", "static"]),
        DeclareLaunchArgument("with_world", default_value="false", choices=["true", "false"],
                              description="Add external world frame; identity is a placeholder, not calibration"),
        DeclareLaunchArgument("world_xyz", default_value="0 0 0", description="world -> base_link translation, metres"),
        DeclareLaunchArgument("world_rpy", default_value="0 0 0", description="world -> base_link fixed-axis RPY, radians"),
        DeclareLaunchArgument("use_gui", default_value="true", choices=["true", "false"]),
        DeclareLaunchArgument("with_rviz", default_value="true", choices=["true", "false"]),
        DeclareLaunchArgument("rviz_config", default_value=str(package / "rviz" / "open_piper.rviz")),
        OpaqueFunction(function=setup),
    ])
