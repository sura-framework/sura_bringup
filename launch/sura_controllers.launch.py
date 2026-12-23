import os
import subprocess
import tempfile
import xml.etree.ElementTree as ET

import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, GroupAction, OpaqueFunction, RegisterEventHandler
from launch.events import matches_action
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LifecycleNode, Node, SetRemap
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.event_handlers import OnStateTransition
from launch_ros.events.lifecycle import ChangeState
from lifecycle_msgs.msg import Transition


CONTROLLER_GROUPS_BY_FAMILY = {
    "surface": ("common_controllers", "usv_controllers"),
    "underwater": ("common_controllers", "auv_controllers"),
}

# Without these sensors, the arbitrator blocks the automatic modes. Direct manual control
# (body_force) is always available.
REQUIRED_SENSORS_BY_FAMILY = {
    "surface": ["imu", "localization"],
    "underwater": ["imu", "pressure", "localization"],
}

DUAL_ALPHA_CONTROLLERS = [
    "joint_state_broadcaster",
    "alpha_joint_state_broadcaster",
    "alpha_left_forward_velocity_controller",
    "alpha_right_forward_velocity_controller",
    "alpha_left_cartesian_velocity_controller",
    "alpha_right_cartesian_velocity_controller",
    "alpha_left_joint_trajectory_controller",
    "alpha_right_joint_trajectory_controller",
    "task_priority_controller",
]

SINGLE_ALPHA_CONTROLLERS = [
    "joint_state_broadcaster",
    "alpha_joint_state_broadcaster",
    "alpha_left_forward_velocity_controller",
    "alpha_left_cartesian_velocity_controller",
    "alpha_left_joint_trajectory_controller",
]


def find_controller_manager_parameters(data):
    for node_name, node_params in data.items():
        if not isinstance(node_params, dict):
            continue
        if node_name.rstrip("/").endswith("controller_manager"):
            return node_params.get("ros__parameters", {})
    return data.get("controller_manager", {}).get("ros__parameters", {})


def controller_name_from_hardware_route(controller_route):
    return os.path.basename(controller_route.strip())


def discover_sensor_broadcasters(robot_description_root):
    broadcasters = []
    for ros2_control in robot_description_root.findall("ros2_control"):
        for sensor in ros2_control.findall("sensor"):
            for param in sensor.findall("param"):
                if param.attrib.get("name") == "broadcaster" and param.text:
                    broadcasters.append(controller_name_from_hardware_route(param.text))
    return broadcasters


def discover_joint_controllers(robot_description_root):
    controllers = []
    for ros2_control in robot_description_root.findall("ros2_control"):
        for joint in ros2_control.findall("joint"):
            for param in joint.findall("param"):
                if param.attrib.get("name") == "controller" and param.text:
                    controllers.append(controller_name_from_hardware_route(param.text))
    return controllers


def alpha_controllers_for_arms(arms):
    if arms == "dual":
        return DUAL_ALPHA_CONTROLLERS
    if arms == "single":
        return SINGLE_ALPHA_CONTROLLERS
    return []


def find_controllers(params_file, robot_family, arms, robot_description_root):
    with open(params_file, "r", encoding="utf-8") as f:
        data = yaml.safe_load(f) or {}

    controller_manager = find_controller_manager_parameters(data)
    group_names = CONTROLLER_GROUPS_BY_FAMILY.get(robot_family)

    if group_names is None:
        supported = ", ".join(sorted(CONTROLLER_GROUPS_BY_FAMILY))
        raise RuntimeError(
            f"Unsupported robot family '{robot_family}'. Supported families: {supported}."
        )

    controllers = []
    for group_name in group_names:
        controllers.extend(controller_manager.get(group_name, []) or [])

    controllers.extend(discover_joint_controllers(robot_description_root))
    controllers.extend(discover_sensor_broadcasters(robot_description_root))
    controllers.extend(alpha_controllers_for_arms(arms))

    configured_controllers = {
        name
        for name, value in controller_manager.items()
        if isinstance(value, dict) and "type" in value
    }

    return [
        controller
        for controller in dict.fromkeys(controllers)
        if controller in configured_controllers
    ]


def write_broadcaster_debug_params(robot_description_root, robot_namespace):
    """Give each broadcaster the `debug` value of its sensor in the URDF.

    Both have to agree on the state interfaces, so the value is written only once. Return the
    path of a parameter file, or None if no sensor has a debug mode.
    """
    params = {}
    for sensor in robot_description_root.findall("ros2_control/sensor"):
        values = {}
        for param in sensor.findall("param"):
            values.setdefault(param.attrib.get("name"), (param.text or "").strip())
        if "debug" in values and values.get("broadcaster"):
            broadcaster = controller_name_from_hardware_route(values["broadcaster"])
            params[f"/{robot_namespace}/controller/{broadcaster}"] = {
                "ros__parameters": {"debug": values["debug"].lower() == "true"}
            }
    if not params:
        return None

    with tempfile.NamedTemporaryFile(
        "w", prefix="sura_broadcasters_", suffix=".yaml", delete=False
    ) as params_file:
        yaml.safe_dump(params, params_file)
    return params_file.name


def is_broadcaster(controller_name):
    return (
        controller_name == "joint_state_broadcaster"
        or controller_name.endswith("_broadcaster")
    )


def launch_setup(context, *args, **kwargs):
    robot_namespace = LaunchConfiguration("robot_namespace").perform(context).strip("/")
    robot_family = LaunchConfiguration("robot_family").perform(context).strip()
    arms = LaunchConfiguration("arms").perform(context).strip()
    description_package = LaunchConfiguration("description_package").perform(context).strip()
    xacro_file = LaunchConfiguration("xacro_file").perform(context).strip()
    xacro_arguments = LaunchConfiguration("xacro_arguments").perform(context).strip()
    params_package = LaunchConfiguration("ros2_control_params_package").perform(context).strip()
    params_file = LaunchConfiguration("ros2_control_params_file").perform(context).strip()
    arbitrator_frequency_hz = LaunchConfiguration("arbitrator_frequency_hz").perform(context).strip()

    params_path = os.path.join(get_package_share_directory(params_package), params_file)

    # sura_bringup has already rendered the xacro and passes the result.
    robot_description = LaunchConfiguration("robot_description").perform(context)
    if not robot_description:
        description_path = os.path.join(
            get_package_share_directory(description_package), xacro_file
        )
        robot_description = subprocess.check_output(
            ["xacro", description_path, *xacro_arguments.split()], text=True
        )
    robot_description_root = ET.fromstring(robot_description)
    controllers_to_load = find_controllers(
        params_path,
        robot_family,
        arms,
        robot_description_root,
    )
    if not controllers_to_load:
        raise RuntimeError(f"No controllers to load for robot family '{robot_family}'.")

    controller_manager = f"/{robot_namespace}/controller/controller_manager"
    joint_states_remap = SetRemap(
        src="/joint_states",
        dst=f"/{robot_namespace}/joint_states",
    )
    controller_joint_states_remap = SetRemap(
        src=f"/{robot_namespace}/controller/joint_states",
        dst=f"/{robot_namespace}/joint_states",
    )

    broadcaster_debug_params = write_broadcaster_debug_params(
        robot_description_root, robot_namespace
    )

    ros2_control_node = Node(
        package="controller_manager",
        executable="ros2_control_node",
        namespace="controller",
        parameters=[
            params_path,
            *([broadcaster_debug_params] if broadcaster_debug_params else []),
            {"robot_description": ParameterValue(robot_description, value_type=str)},
        ],
        output="screen",
    )

    # Broadcasters first and active, then the controllers, inactive. The controllers are
    # updated in this same order. sura_bringup waits for this process to finish.
    controller_loader = Node(
        package="sura_bringup",
        executable="controller_loader",
        name="controller_loader",
        output="screen",
        arguments=[
            "--controller-manager",
            controller_manager,
            "--active",
            *[name for name in controllers_to_load if is_broadcaster(name)],
            "--inactive",
            *[name for name in controllers_to_load if not is_broadcaster(name)],
        ],
    )

    controller_arbitrator = LifecycleNode(
        package="sura_controllers",
        executable="controller_arbitrator",
        name="controller_arbitrator",
        namespace="",
        output="screen",
        parameters=[
            {
                "robot_namespace": robot_namespace,
                "arbitration_frequency_hz": float(arbitrator_frequency_hz),
                "required_sensors": REQUIRED_SENSORS_BY_FAMILY[robot_family],
                "imu_topic": LaunchConfiguration("imu_topic"),
            }
        ],
    )
    configure_controller_arbitrator = EmitEvent(
        event=ChangeState(
            lifecycle_node_matcher=matches_action(controller_arbitrator),
            transition_id=Transition.TRANSITION_CONFIGURE,
        )
    )
    activate_controller_arbitrator = RegisterEventHandler(
        OnStateTransition(
            target_lifecycle_node=controller_arbitrator,
            goal_state="inactive",
            entities=[
                EmitEvent(
                    event=ChangeState(
                        lifecycle_node_matcher=matches_action(controller_arbitrator),
                        transition_id=Transition.TRANSITION_ACTIVATE,
                    )
                )
            ],
        )
    )

    return [
        GroupAction(
            [
                joint_states_remap,
                controller_joint_states_remap,
                ros2_control_node,
                controller_arbitrator,
                configure_controller_arbitrator,
                activate_controller_arbitrator,
                controller_loader,
            ]
        )
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("robot_namespace"),
            DeclareLaunchArgument("robot_family"),
            DeclareLaunchArgument("arms", default_value="auv"),
            DeclareLaunchArgument("description_package"),
            DeclareLaunchArgument("xacro_file"),
            DeclareLaunchArgument("xacro_arguments"),
            DeclareLaunchArgument("robot_description", default_value=""),
            DeclareLaunchArgument("ros2_control_params_package"),
            DeclareLaunchArgument("ros2_control_params_file"),
            DeclareLaunchArgument("arbitrator_frequency_hz", default_value="20.0"),
            DeclareLaunchArgument("imu_topic", default_value="sensors/imu"),
            OpaqueFunction(function=launch_setup),
        ]
    )
