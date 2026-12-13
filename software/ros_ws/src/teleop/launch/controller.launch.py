import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _resolve(name, folder):
    if name.endswith(".yaml") or os.sep in name:
        path = os.path.abspath(os.path.expanduser(name))
    else:
        path = os.path.join(
            get_package_share_directory("teleop"), "config", folder, name + ".yaml"
        )
    if not os.path.isfile(path):
        raise RuntimeError(f"no {folder} config at {path}")
    return path


def _launch_nodes(context):
    config = LaunchConfiguration("config").perform(context)
    pad = _resolve(config or LaunchConfiguration("type").perform(context), "inputs")
    outputs = [
        _resolve(name.strip(), "outputs")
        for name in LaunchConfiguration("outputs").perform(context).split(",")
        if name.strip()
    ]
    if not outputs:
        raise RuntimeError(
            "outputs is empty: name at least one task, e.g. outputs:=drive"
        )
    debug = LaunchConfiguration("debug").perform(context) == "true"
    log_level = "generic_controller:=DEBUG" if debug else "generic_controller:=INFO"

    joy_node = Node(
        package="joy",
        executable="joy_node",
        name="joy_node",
        output="both",
        emulate_tty=True,
        parameters=[pad],
    )
    controller_node = Node(
        package="teleop",
        executable="generic_controller",
        name="generic_controller",
        output="both",
        emulate_tty=True,
        parameters=[pad] + outputs,
        ros_arguments=["--log-level", log_level],
    )
    return [joy_node, controller_node]


def generate_launch_description():
    arguments = [
        DeclareLaunchArgument(
            "type",
            default_value="dualsense",
            description="Controller: a pad file in config/inputs, without .yaml",
        ),
        DeclareLaunchArgument(
            "config",
            default_value="",
            description="Path to a pad file, overrides 'type'",
        ),
        DeclareLaunchArgument(
            "outputs",
            default_value="drive",
            description="Comma-separated tasks: files in config/outputs without .yaml, or paths",
        ),
        DeclareLaunchArgument(
            "debug",
            default_value="true",
            description="Boolean value for debugging the controller",
        ),
    ]

    return LaunchDescription(arguments + [OpaqueFunction(function=_launch_nodes)])
