import os
import subprocess

import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

from sura_bringup.profiles import load_bringup_description


def load_gcs_profile(robot_namespace, description_profile):
    """Return the optional gcs section of the robot's bringup description."""
    try:
        profile = load_bringup_description(robot_namespace, description_profile)
    except Exception:  # Robots without a description package keep the CIRTESUB defaults.
        return {}
    gcs = profile.get("gcs") or {}
    if not isinstance(gcs, dict):
        raise RuntimeError("gcs must be a map in bringup_description.yaml")
    return gcs


def launch_setup(context, *args, **kwargs):
    bringup_share = get_package_share_directory("sura_bringup")
    cirtesub_share = get_package_share_directory("cirtesub_description")
    teleop_share = get_package_share_directory("sura_teleop")
    robot_namespace = LaunchConfiguration("robot_namespace")
    robot_description_package = LaunchConfiguration("robot_description_package")
    robot_description_file = LaunchConfiguration("robot_description_file")
    robot_description_semantic_package = LaunchConfiguration("robot_description_semantic_package")
    robot_description_semantic_file = LaunchConfiguration("robot_description_semantic_file")
    xacro_arguments = LaunchConfiguration("xacro_arguments")
    use_sim_time = LaunchConfiguration("use_sim_time")
    teleop_enabled = LaunchConfiguration("teleop_enabled")
    teleop = LaunchConfiguration("teleop")

    namespace = robot_namespace.perform(context).strip("/")
    gcs = load_gcs_profile(namespace, LaunchConfiguration("description_profile").perform(context).strip())
    rviz_profile = gcs.get("rviz") or {}
    if rviz_profile:
        rviz_config_file = os.path.join(
            get_package_share_directory(rviz_profile["package"]), rviz_profile["config"]
        )
    else:
        rviz_config_file = os.path.join(bringup_share, "config", "cirtesub.rviz")
    teleop_launch_file = os.path.join(teleop_share, "launch", "teleop.launch.py")

    teleop_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(teleop_launch_file),
        launch_arguments={
            "robot_namespace": robot_namespace,
            "teleop": teleop,
        }.items(),
        condition=IfCondition(teleop_enabled),
    )

    if gcs.get("moveit", True) is False:
        # Visualisation only: RViz reads the URDF from robot_state_publisher's topic.
        return [teleop_launch, Node(
            package="rviz2",
            executable="rviz2",
            name="rviz2",
            output="screen",
            arguments=["-d", rviz_config_file],
            parameters=[{"use_sim_time": use_sim_time}],
        )]

    # Robots with a gcs.srdf entry bring their own MoveIt files; others use the CIRTESUB ones.
    has_moveit_profile = bool(gcs.get("srdf"))
    if has_moveit_profile:
        moveit_share = get_package_share_directory(gcs.get("moveit_package", f"{namespace}_description"))
        moveit_dir = gcs.get("moveit_dir", "moveit2")
        robot_description_semantic_package = gcs.get("moveit_package", f"{namespace}_description")
        robot_description_semantic_file = gcs["srdf"]
        default_limits = (os.path.join(moveit_dir, gcs.get("joint_limits", "joint_limits.yaml")),
                          os.path.join(moveit_dir, gcs.get("joint_limits_real", "joint_limits_real.yaml")))
    else:
        moveit_share, moveit_dir = cirtesub_share, "moveit2"
        default_limits = ("moveit2/joint_limits.yaml", "moveit2/joint_limits_real.yaml")

    planning_pipelines = os.path.join(moveit_share, moveit_dir, "planning_pipelines.yaml")
    ompl_planning = os.path.join(moveit_share, moveit_dir, "ompl_planning.yaml")
    profile = teleop.perform(context).strip().lower()
    limits_file = LaunchConfiguration("joint_limits_file").perform(context).strip()
    if not limits_file:
        limits_file = default_limits[1] if profile == "real" else default_limits[0]
    joint_limits = os.path.join(moveit_share, limits_file)
    kinematics = os.path.join(moveit_share, moveit_dir, "kinematics.yaml")

    source_node = LaunchConfiguration("robot_description_source_node").perform(context).strip()
    # The URDF of profiled robots depends on bringup's xacro arguments, so read it from
    # their running robot_state_publisher instead of rebuilding it here.
    if not source_node and (profile == "real" or has_moveit_profile):
        namespace = robot_namespace.perform(context).strip("/")
        source_node = f"/{namespace}/robot_state_publisher"
    if source_node:
        node_name = "/" + source_node.strip("/")
        timeout = float(LaunchConfiguration("robot_description_timeout").perform(context))
        document = yaml.safe_load(subprocess.check_output(
            ["ros2", "param", "dump", node_name], text=True, timeout=timeout)) or {}
        parameters = document.get(node_name, document.get(node_name.strip("/"), {}))
        urdf = parameters.get("ros__parameters", {}).get("robot_description", "")
        if not isinstance(urdf, str) or not urdf.strip():
            raise RuntimeError(f"Missing robot_description on {node_name}")
        robot_description = {"robot_description": ParameterValue(urdf, value_type=str)}
    else:
        robot_description = {
            "robot_description": ParameterValue(
                Command(
                    [
                        PathJoinSubstitution([FindExecutable(name="xacro")]),
                        " ",
                        PathJoinSubstitution(
                            [FindPackageShare(robot_description_package), robot_description_file]
                        ),
                        " ",
                        xacro_arguments,
                    ]
                ),
                value_type=str,
            )
        }

    robot_description_semantic = {
        "robot_description_semantic": ParameterValue(
            Command(
                [
                    PathJoinSubstitution([FindExecutable(name="xacro")]),
                    " ",
                    PathJoinSubstitution(
                        [
                            FindPackageShare(robot_description_semantic_package),
                            robot_description_semantic_file,
                        ]
                    ),
                    " ",
                    "robot_name:=",
                    robot_namespace,
                ]
            ),
            value_type=str,
        )
    }

    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="screen",
        arguments=["-d", rviz_config_file],
        parameters=[
            robot_description,
            robot_description_semantic,
            planning_pipelines,
            ompl_planning,
            joint_limits,
            kinematics,
            {"use_sim_time": use_sim_time},
        ],
    )

    return [teleop_launch, rviz_node]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("robot_namespace", default_value="cirtesub"),
        DeclareLaunchArgument("description_profile", default_value="",
                              description="Read bringup_description_<profile>.yaml for the gcs section."),
        DeclareLaunchArgument(
            "robot_description_package",
            default_value="cirtesub_description",
        ),
        DeclareLaunchArgument(
            "robot_description_file",
            default_value=os.path.join("urdf", "cirtesub_dual_alpha.urdf.xacro"),
        ),
        DeclareLaunchArgument(
            "robot_description_semantic_package",
            default_value="cirtesub_description",
        ),
        DeclareLaunchArgument(
            "robot_description_semantic_file",
            default_value=os.path.join("moveit2", "cirtesub_dual_alpha.srdf.xacro"),
        ),
        DeclareLaunchArgument(
            "xacro_arguments",
            default_value=(
                "robot_name:=cirtesub environment:=sim arms:=dual use_sim:=true "
                "alpha_desired_joint_states_topic:=/cirtesub/alpha/desired_joint_states "
                "alpha_joint_states_topic:=/cirtesub/stonefish/alpha/joint_states "
                "alpha_normalized_joint_states_topic:=/cirtesub/alpha/joint_states"
            ),
        ),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("teleop_enabled", default_value="true"),
        DeclareLaunchArgument("teleop", default_value="sim"),
        DeclareLaunchArgument("joint_limits_file", default_value="",
                              description="Override the limits selected by the teleop profile."),
        DeclareLaunchArgument("robot_description_source_node", default_value="",
                              description="Override the node used to read the URDF (real profile)."),
        DeclareLaunchArgument("robot_description_timeout", default_value="10.0"),
        OpaqueFunction(function=launch_setup),
    ])
