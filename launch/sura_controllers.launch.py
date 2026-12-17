import copy
import os
import subprocess
import tempfile
import xml.etree.ElementTree as ET

import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    OpaqueFunction,
    RegisterEventHandler,
)
from launch.event_handlers import OnProcessExit, OnShutdown
from launch.logging import get_logger
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetRemap

from sura_bringup.profiles import load_bringup_description, normalize_description_arms


CONTROLLER_GROUPS_BY_FAMILY = {
    "surface": ("common_controllers", "usv_controllers"),
    "underwater": ("common_controllers", "auv_controllers"),
}

class _Ros2SafeDumper(yaml.SafeDumper):
    """Quote strings that the ROS 2 YAML parser would read as booleans (YAML 1.1, e.g. ``y``)."""


_YAML11_BOOLEANS = {"y", "n", "yes", "no", "on", "off", "true", "false"}


def _represent_str(dumper, value):
    style = '"' if value.lower() in _YAML11_BOOLEANS else None
    return dumper.represent_scalar("tag:yaml.org,2002:str", value, style=style)


_Ros2SafeDumper.add_representer(str, _represent_str)


def disturbance_parameters(value):
    """Return the disturbance parameter overrides for an environment value."""
    if value in ("1", "true", "True", "yes"):
        return {"disturbance.enabled": True, "disturbance.kinematic": False}
    return {}


def split_robot_description(root, prefixes):
    """Give each hardware component to exactly one manager; retain all kinematic links."""
    vehicle, arms = copy.deepcopy(root), copy.deepcopy(root)
    prefixes = tuple(f"/{prefix}" for prefix in prefixes)
    for original, vehicle_component, arm_component in zip(
        root.findall("ros2_control"), vehicle.findall("ros2_control"), arms.findall("ros2_control")
    ):
        joint_names = ["/" + joint.get("name", "") for joint in original.findall("joint")]
        arm_joints = [any(prefix in name for prefix in prefixes) for name in joint_names]
        if any(arm_joints) and not all(arm_joints):
            raise RuntimeError("Cannot split a hardware component containing vehicle and arm joints.")
        if any(arm_joints):
            vehicle.remove(vehicle_component)
        else:
            arms.remove(arm_component)
    return vehicle, arms


def discover_sensor_broadcasters(robot_description_root):
    broadcasters = []
    for ros2_control in robot_description_root.findall("ros2_control"):
        for sensor in ros2_control.findall("sensor"):
            for param in sensor.findall("param"):
                if param.attrib.get("name") == "broadcaster" and param.text:
                    broadcasters.append(param.text.strip())
    return broadcasters


def discover_joint_controllers(robot_description_root):
    controllers = []
    for ros2_control in robot_description_root.findall("ros2_control"):
        for joint in ros2_control.findall("joint"):
            for param in joint.findall("param"):
                if param.attrib.get("name") == "controller" and param.text:
                    controllers.append(param.text.strip())
    return controllers


def vehicle_controllers_to_spawn(controller_manager, robot_family, robot_description_root):
    group_names = CONTROLLER_GROUPS_BY_FAMILY.get(robot_family)

    if group_names is None:
        supported = ", ".join(sorted(CONTROLLER_GROUPS_BY_FAMILY))
        raise RuntimeError(
            f"Unsupported robot family '{robot_family}'. Supported families: {supported}."
        )

    controllers = []
    for group_name in group_names:
        controllers.extend(controller_manager.get(group_name, []) or [])

    # Older robot profiles list plugin types without explicit controller groups.
    if not controllers:
        prefixes = tuple(f"sura_controllers/{group.removesuffix('_controllers')}/" for group in group_names)
        controllers.extend(
            name for name, value in controller_manager.items()
            if isinstance(value, dict) and str(value.get("type", "")).startswith(prefixes)
        )
    controllers.extend(discover_joint_controllers(robot_description_root))
    controllers.extend(discover_sensor_broadcasters(robot_description_root))
    if robot_description_root.findall("ros2_control/joint"):
        controllers.append("joint_state_broadcaster")

    return controllers


def spawner(controller_name, controller_manager, inactive=True, load_only=False):
    arguments = [controller_name, "--controller-manager", controller_manager]
    if load_only:
        arguments.append("--load-only")
    elif inactive:
        arguments.append("--inactive")

    return Node(
        package="controller_manager",
        executable="spawner",
        name=f"spawn_{controller_name}",
        namespace=controller_manager.rsplit("/", 1)[0],
        arguments=arguments,
        output="screen",
    )


def is_broadcaster(controller_name):
    return (
        controller_name == "joint_state_broadcaster"
        or controller_name.endswith("_broadcaster")
    )


def chain_spawners(spawners):
    if not spawners:
        return []

    actions = [spawners[0]]
    actions.extend(
        RegisterEventHandler(
            OnProcessExit(
                target_action=current_spawner,
                on_exit=[next_spawner],
            )
        )
        for current_spawner, next_spawner in zip(spawners, spawners[1:])
    )
    return actions


def launch_setup(context, *args, **kwargs):
    robot_namespace = LaunchConfiguration("robot_namespace").perform(context).strip("/")
    robot_family = LaunchConfiguration("robot_family").perform(context).strip()
    raw_arms = LaunchConfiguration("arms").perform(context).strip()
    description_profile = LaunchConfiguration("description_profile").perform(context).strip()
    description_package = LaunchConfiguration("description_package").perform(context).strip()
    xacro_file = LaunchConfiguration("xacro_file").perform(context).strip()
    xacro_arguments = LaunchConfiguration("xacro_arguments").perform(context).strip()
    params_package = LaunchConfiguration("ros2_control_params_package").perform(context).strip()
    params_file = LaunchConfiguration("ros2_control_params_file").perform(context).strip()

    if raw_arms:
        arm_config = yaml.safe_load(raw_arms)
    elif description_profile:
        profile = load_bringup_description(robot_namespace, description_profile)
        arm_config = profile.get("description", {}).get("arms", "")
    else:
        arm_config = "auv"
    arms = normalize_description_arms(arm_config, xacro_file)

    description_path = os.path.join(get_package_share_directory(description_package), xacro_file)
    params_path = os.path.join(get_package_share_directory(params_package), params_file)

    xacro_command = ["xacro", description_path]
    xacro_command.extend(xacro_arguments.split())
    robot_description_root = ET.fromstring(subprocess.check_output(xacro_command, text=True))
    vehicle_root, arm_root = split_robot_description(robot_description_root, arms["prefixes"])
    if arm_root.findall("ros2_control") and arms["layout"] == "auv":
        raise RuntimeError("Arm hardware requires arms.layout=single or arms.layout=dual.")
    with open(params_path, "r", encoding="utf-8") as stream:
        configured = yaml.safe_load(stream) or {}

    # Supply the complete model to task priority directly: fetching parameters
    # synchronously from a controller-manager lifecycle callback can deadlock.
    arm_manager_namespace = arms["manager_namespace"]
    task_key = f"/{robot_namespace}/{arm_manager_namespace}/task_priority_controller"
    runtime_params_path = params_path
    cleanup_actions = []
    if "task_priority_controller" in arms["controllers"] and task_key in configured:
        configured[task_key]["ros__parameters"]["robot_description"] = ET.tostring(
            robot_description_root, encoding="unicode"
        )
        disturbance = disturbance_parameters(os.environ.get("SURA_DISTURBANCE_ENABLED"))
        if disturbance:
            configured[task_key]["ros__parameters"].update(disturbance)
            get_logger(__name__).info(f"Enabled non-kinematic disturbance injection for {task_key}")
        with tempfile.NamedTemporaryFile(
            mode="w", prefix=f"sura_{arms['family']}_controllers_", suffix=".yaml", delete=False
        ) as stream:
            yaml.dump(configured, stream, Dumper=_Ros2SafeDumper)
            runtime_params_path = stream.name

        def cleanup_parameters(context, *args, **kwargs):
            if os.path.exists(runtime_params_path):
                os.unlink(runtime_params_path)
            return []

        cleanup_actions.append(RegisterEventHandler(OnShutdown(on_shutdown=[
            OpaqueFunction(function=cleanup_parameters)
        ])))

    groups = []
    has_controllers = False
    for manager_namespace, root, arm_controllers in (
        ("controller", vehicle_root, None),
        (arm_manager_namespace, arm_root, arms["controllers"]),
    ):
        if not root.findall("ros2_control"):
            continue
        manager = f"/{robot_namespace}/{manager_namespace}/controller_manager"
        if manager not in configured:
            raise RuntimeError(f"Missing controller manager configuration: {manager}")
        manager_parameters = configured[manager].get("ros__parameters", {})
        candidates = arm_controllers
        if candidates is None:
            candidates = vehicle_controllers_to_spawn(manager_parameters, robot_family, root)
        controllers = [
            name for name in dict.fromkeys(candidates)
            if isinstance(manager_parameters.get(name), dict) and "type" in manager_parameters[name]
        ]
        has_controllers |= bool(controllers)
        remappings = [
            ("/joint_states", f"/{robot_namespace}/joint_states"),
            (f"/{robot_namespace}/{manager_namespace}/joint_states", f"/{robot_namespace}/joint_states"),
            # Controllers subscribe to the full robot description for their kinematics;
            # each manager receives only its hardware partition as a parameter.
            ("~/robot_description", f"/{robot_namespace}/{manager_namespace}/hardware_description"),
        ]
        control_node = Node(
            package="controller_manager",
            executable="ros2_control_node",
            namespace=manager_namespace,
            parameters=[runtime_params_path, {"robot_description": ET.tostring(root, encoding="unicode")}],
            output="screen",
        )
        ordered = sorted(controllers, key=lambda name: not is_broadcaster(name))
        spawners = [
            spawner(name, manager, inactive=not is_broadcaster(name),
                    load_only=name == "task_priority_controller")
            for name in ordered
        ]
        groups.append(GroupAction([
            *[SetRemap(src=src, dst=dst) for src, dst in remappings],
            control_node,
            *chain_spawners(spawners),
        ]))
    if not has_controllers:
        raise RuntimeError(f"No controllers to spawn for robot family '{robot_family}'.")
    return [*cleanup_actions, *groups]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("robot_namespace"),
            DeclareLaunchArgument("robot_family"),
            DeclareLaunchArgument("arms", default_value=""),
            DeclareLaunchArgument("description_profile", default_value=""),
            DeclareLaunchArgument("description_package"),
            DeclareLaunchArgument("xacro_file"),
            DeclareLaunchArgument("xacro_arguments"),
            DeclareLaunchArgument("ros2_control_params_package"),
            DeclareLaunchArgument("ros2_control_params_file"),
            OpaqueFunction(function=launch_setup),
        ]
    )
