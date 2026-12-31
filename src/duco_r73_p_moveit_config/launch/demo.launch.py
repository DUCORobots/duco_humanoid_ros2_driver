from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from moveit_configs_utils import MoveItConfigsBuilder


def launch_setup(context):
    package = "duco_r73_p_moveit_config"
    config_dir = Path(get_package_share_directory(package)) / "config"
    mounts_file = LaunchConfiguration("mounts_file").perform(context)
    offline = IfCondition(LaunchConfiguration("offline")).evaluate(context)
    rpc_endpoints = {}
    if not offline:
        for side in ("left", "right"):
            ip_arg = f"{side}_arm_ip"
            port_arg = f"{side}_arm_port"
            ip = LaunchConfiguration(ip_arg).perform(context).strip()
            if not ip:
                raise RuntimeError(f"{ip_arg} must not be empty in online mode (offline:=false).")
            port_text = LaunchConfiguration(port_arg).perform(context)
            try:
                port = int(port_text)
            except ValueError:
                port = 0
            if not 1 <= port <= 65535:
                raise RuntimeError(f"{port_arg} must be an integer in [1, 65535], got {port_text!r}.")
            rpc_endpoints[ip_arg] = ParameterValue(ip, value_type=str)
            rpc_endpoints[port_arg] = port

    config = (
        MoveItConfigsBuilder("r73_p", package_name=package)
        .robot_description(file_path="config/r73_p.urdf.xacro", mappings={"mounts_file": mounts_file})
        .robot_description_semantic(file_path="config/r73_p.srdf")
        .planning_pipelines(pipelines=["ompl"], default_planning_pipeline="ompl")
        .trajectory_execution(file_path="config/moveit_controllers.yaml")
        .to_moveit_configs()
    )
    nodes = [
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            parameters=[config.robot_description],
            output="screen",
        ),
        Node(
            package="moveit_ros_move_group",
            executable="move_group",
            parameters=[config.to_dict(), {"allow_trajectory_execution": not offline}],
            output="screen",
        ),
        Node(
            package="rviz2",
            executable="rviz2",
            condition=IfCondition(LaunchConfiguration("launch_rviz")),
            arguments=["-d", str(config_dir / "moveit.rviz")],
            parameters=[
                config.robot_description,
                config.robot_description_semantic,
                config.robot_description_kinematics,
                config.planning_pipelines,
            ],
            output="screen",
        ),
    ]
    if not offline:
        nodes.append(Node(
            package="duco_humanoid_driver",
            executable="DucoDriver",
            parameters=[
                str(config_dir / "duco_robot_control.yaml"),
                {
                    **rpc_endpoints,
                    "arm_domain": ParameterValue(LaunchConfiguration("arm_domain"), value_type=int),
                    "dump_robot_status": ParameterValue(
                        LaunchConfiguration("dump_robot_status"), value_type=bool),
                },
            ],
            output="screen",
        ))
    else:
        nodes.append(Node(
            package="joint_state_publisher",
            executable="joint_state_publisher",
            parameters=[config.robot_description],
            output="screen",
        ))
    return nodes


def generate_launch_description():
    package_share = Path(get_package_share_directory("duco_r73_p_moveit_config"))
    return LaunchDescription([
        DeclareLaunchArgument("mounts_file", default_value=str(package_share / "config/mounts.yaml")),
        DeclareLaunchArgument(
            "offline", default_value="false", choices=["true", "false"],
            description="Show the robot and allow planning without connecting to the RC or executing trajectories.",
        ),
        DeclareLaunchArgument("left_arm_ip", default_value="192.168.36.144"),
        DeclareLaunchArgument("right_arm_ip", default_value="192.168.36.144"),
        DeclareLaunchArgument("left_arm_port", default_value="7003"),
        DeclareLaunchArgument("right_arm_port", default_value="7004"),
        DeclareLaunchArgument("arm_domain", default_value="1"),
        DeclareLaunchArgument("launch_rviz", default_value="true"),
        DeclareLaunchArgument("dump_robot_status", default_value="false"),
        OpaqueFunction(function=launch_setup),
    ])
