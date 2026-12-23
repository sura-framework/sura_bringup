import os
import subprocess
import xml.etree.ElementTree as ET

import yaml

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
    RegisterEventHandler,
    SetLaunchConfiguration,
    TimerAction,
)
from launch.conditions import IfCondition, UnlessCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node, PushRosNamespace
from launch_ros.substitutions import FindPackageShare


# Time left to the sensors and the localization before starting the last group of nodes.
LAST_STAGE_DELAY_S = 3.0

# If the controllers have not been loaded after this time, the other stages start anyway.
CONTROLLERS_MAX_WAIT_S = 90.0

PING_SONAR_PARAMETERS = (
    "port",
    "speed",
    "interval_num",
    "gain_num",
    "scan_start",
    "scan_lenght",  # Spelled like this in ping_sonar_ros.
    "mode_auto",
)


def load_bringup_description(robot_namespace):
    description_package = f"{robot_namespace}_description"
    config_path = os.path.join(
        get_package_share_directory(description_package),
        "config",
        "bringup_description.yaml",
    )
    with open(config_path, "r", encoding="utf-8") as f:
        return yaml.safe_load(f) or {}


def launch_value(value):
    return str(value).lower() if isinstance(value, bool) else str(value)


def profile_section(profile, name):
    section = profile.get(name)
    if section is None:
        return {}
    if not isinstance(section, dict):
        raise RuntimeError(f"{name} must be a map in bringup_description.yaml")
    return section


def section_enabled(profile, name, default=True):
    enabled = profile_section(profile, name).get("enabled", default)
    if not isinstance(enabled, bool):
        raise RuntimeError(f"{name}.enabled must be a boolean in bringup_description.yaml")
    return enabled


def section_launch(profile, name, package, launch_file):
    """Return the launch package and file of a section, or the SURA ones by default."""
    section = profile_section(profile, name)
    return (
        str(section.get("launch_package") or package).strip(),
        str(section.get("launch_file") or launch_file).strip(),
    )


def include_launch(package, launch_file, launch_arguments):
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare(package), "launch", launch_file])
        ),
        launch_arguments=launch_arguments,
    )


def normalize_description_arms(raw_arms, xacro_file):
    arms = str(raw_arms or "").strip().lower()
    if arms in ("dual_alpha", "dual"):
        return "dual"
    if arms in ("single_alpha", "single"):
        return "single"
    if arms in ("auv", "none", "no_alpha", "no_arms"):
        return "auv"
    if not arms:
        return "auv" if os.path.basename(xacro_file) == "cirtesub.urdf.xacro" else "dual"
    raise RuntimeError(
        "description.arms must be one of dual_alpha, dual, single_alpha, "
        f"single, auv or none; got '{raw_arms}'."
    )


def prepare_runtime_values(context, *args, **kwargs):
    robot_namespace = LaunchConfiguration("robot_namespace").perform(context).strip("/")
    if not robot_namespace:
        raise RuntimeError("Launch argument 'robot_namespace' cannot be empty.")

    robot_profile = load_bringup_description(robot_namespace)

    robot_profile_data = robot_profile.get("robot", {})
    profile_robot_name = str(robot_profile_data.get("name", "")).strip("/")
    if profile_robot_name and profile_robot_name != robot_namespace:
        raise RuntimeError(
            f"robot.name '{profile_robot_name}' from bringup_description.yaml must match "
            f"launch argument robot_namespace '{robot_namespace}'."
        )

    environment = str(robot_profile_data.get("environment", "")).strip()
    if environment not in ("sim", "real"):
        raise RuntimeError(f"robot.environment must be 'sim' or 'real', got '{environment}'.")

    localization = str(robot_profile_data.get("localization", "")).strip()
    if localization not in ("sim", "real"):
        raise RuntimeError(f"robot.localization must be 'sim' or 'real', got '{localization}'.")

    description_profile = robot_profile.get("description", {})
    description_package = str(description_profile.get("package", "")).strip()
    if not description_package:
        raise RuntimeError("description.package must be defined in bringup_description.yaml")

    xacro_file = str(description_profile.get("xacro", "")).strip()
    if not xacro_file:
        raise RuntimeError("description.xacro must be defined in bringup_description.yaml")

    arms = normalize_description_arms(description_profile.get("arms", ""), xacro_file)
    xacro_arguments = f"robot_name:={robot_namespace} environment:={environment}"
    if arms in ("dual", "single"):
        use_sim = "true" if environment == "sim" else "false"
        xacro_arguments = (
            f"{xacro_arguments} arms:={arms} use_sim:={use_sim} "
            f"alpha_desired_joint_states_topic:=/{robot_namespace}/alpha/desired_joint_states "
            f"alpha_joint_states_topic:=/{robot_namespace}/stonefish/alpha/joint_states"
        )

    # The values above come from the robot section, so they are not overridden here.
    extra_xacro_args = description_profile.get("xacro_args") or {}
    if not isinstance(extra_xacro_args, dict):
        raise RuntimeError("description.xacro_args must be a map in bringup_description.yaml")
    already_set = {argument.split(":=")[0] for argument in xacro_arguments.split()}
    for name, value in extra_xacro_args.items():
        if name not in already_set:
            xacro_arguments = f"{xacro_arguments} {name}:={launch_value(value)}"

    multibeam_profile = profile_section(profile_section(robot_profile, "sensors"), "multibeam")
    if multibeam_profile:
        # sura_controllers.launch.py reads it from the URDF for the broadcaster.
        debug = launch_value(multibeam_profile.get("debug", False))
        xacro_arguments = f"{xacro_arguments} multibeam_debug:={debug}"

    xacro_command = [
        "xacro",
        os.path.join(get_package_share_directory(description_package), xacro_file),
    ]
    xacro_command.extend(xacro_arguments.split())
    robot_description_xml = subprocess.check_output(xacro_command, text=True)
    robot_description_root = ET.fromstring(robot_description_xml)

    robot_description_name = robot_description_root.attrib.get("name", "").strip("/")
    if robot_description_name != robot_namespace:
        raise RuntimeError(
            f"The rendered robot xacro name '{robot_description_name}' must match "
            f"robot.name '{robot_namespace}' from bringup_description.yaml."
        )

    robot_family = robot_description_root.attrib.get("family", "").strip()
    if not robot_family:
        raise RuntimeError("The rendered robot xacro must define robot family.")
    if robot_family not in ("surface", "underwater"):
        raise RuntimeError(
            f"The rendered robot xacro has unsupported family '{robot_family}'. "
            "Expected 'surface' or 'underwater'."
        )

    profile_family = str(robot_profile_data.get("family", "")).strip()
    if profile_family and profile_family != robot_family:
        raise RuntimeError(
            f"robot.family '{profile_family}' from bringup_description.yaml must match the "
            f"family '{robot_family}' of the rendered robot xacro."
        )

    description_launch_file = str(
        description_profile.get("launch_file") or "robot_description.launch.py"
    ).strip()
    ros2_control_package, ros2_control_file = section_launch(
        robot_profile, "ros2_control", "sura_bringup", "sura_controllers.launch.py"
    )
    navigation_package, navigation_file = section_launch(
        robot_profile, "navigation", "sura_navigator", "navigator.launch.py"
    )
    diagnostics_package, diagnostics_file = section_launch(
        robot_profile, "diagnostics", "sura_diagnostics", "diagnostics.launch.py"
    )
    teleop_package, teleop_file = section_launch(
        robot_profile, "teleop", "sura_teleop", "teleop.launch.py"
    )
    teleop_robot = str(
        profile_section(robot_profile, "teleop").get("robot") or robot_namespace
    ).strip("/")

    ros2_control_profile = robot_profile.get("ros2_control", {})
    diagnostics_profile = robot_profile.get("diagnostics", {})
    imu_profile = robot_profile.get("imu", {})
    localization_profile = robot_profile.get("localization", {})
    localization_enabled = section_enabled(robot_profile, "localization")
    use_sim_localization = (
        localization_enabled and environment == "sim" and localization == "sim"
    )
    use_real_localization = localization_enabled and localization == "real"

    localization_launch_package = str(localization_profile.get("launch_package", "")).strip()
    if not localization_launch_package:
        raise RuntimeError("localization.launch_package must be defined in bringup_description.yaml")

    localization_launch_file = str(localization_profile.get("launch_file", "")).strip()
    if not localization_launch_file:
        raise RuntimeError("localization.launch_file must be defined in bringup_description.yaml")

    if "publish_tf" not in localization_profile:
        raise RuntimeError("localization.publish_tf must be defined in bringup_description.yaml")
    localization_publish_tf = localization_profile["publish_tf"]

    datum_profile = localization_profile.get("datum", {})
    if datum_profile is None:
        datum_profile = {}
    if not isinstance(datum_profile, dict):
        raise RuntimeError("localization.datum must be a map in bringup_description.yaml")

    datum_latitude = datum_profile.get("latitude", 0.0)
    datum_longitude = datum_profile.get("longitude", 0.0)
    datum_heading = datum_profile.get("heading", 0.0)

    raw_imu_topic = str(imu_profile.get("raw_imu_topic", "")).strip()
    if not raw_imu_topic:
        raise RuntimeError("imu.raw_imu_topic must be defined in bringup_description.yaml")

    filtered_imu_topic = str(imu_profile.get("filtered_imu_topic", "sensors/imu")).strip()
    if not filtered_imu_topic:
        raise RuntimeError("imu.filtered_imu_topic cannot be empty in bringup_description.yaml")

    mag_topic = str(imu_profile.get("mag_topic", "")).strip()
    if not mag_topic:
        raise RuntimeError("imu.mag_topic must be defined in bringup_description.yaml")

    params_package = ros2_control_profile.get("params_package", description_package)
    params_file = ros2_control_profile.get("params", "config/ros2_control_params.yaml")
    diagnostics_params_package = diagnostics_profile.get("params_package", "sura_diagnostics")
    diagnostics_params_file = diagnostics_profile.get("params", "config/diagnostics.yaml")
    bt_profile = robot_profile.get("bt")
    if bt_profile is not None and not isinstance(bt_profile, dict):
        raise RuntimeError("bt must be a map in bringup_description.yaml")
    if bt_profile is None:
        bt_enabled = False
    else:
        for key in ("safety", "mission"):
            if key in bt_profile and not isinstance(bt_profile[key], bool):
                raise RuntimeError(f"bt.{key} must be a boolean in bringup_description.yaml")
        bt_enabled = bt_profile.get("safety", True) or bt_profile.get("mission", True)

    launch_values = {
        "robot_namespace": robot_namespace,
        "environment": environment,
        "localization": localization,
        "robot_description": robot_description_xml,
        "robot_family": robot_family,
        "description_package": description_package,
        "description_launch_file": description_launch_file,
        "xacro_file": xacro_file,
        "xacro_arguments": xacro_arguments,
        "arms": arms,
        "ros2_control_enabled": section_enabled(robot_profile, "ros2_control"),
        "ros2_control_launch_package": ros2_control_package,
        "ros2_control_launch_file": ros2_control_file,
        "ros2_control_params_package": params_package,
        "ros2_control_params_file": params_file,
        "navigation_enabled": section_enabled(robot_profile, "navigation"),
        "navigation_launch_package": navigation_package,
        "navigation_launch_file": navigation_file,
        "teleop_enabled": section_enabled(robot_profile, "teleop", default=False),
        "teleop_launch_package": teleop_package,
        "teleop_launch_file": teleop_file,
        "teleop_robot": teleop_robot,
        "diagnostics_enabled": section_enabled(robot_profile, "diagnostics"),
        "diagnostics_launch_package": diagnostics_package,
        "diagnostics_launch_file": diagnostics_file,
        "diagnostics_params_package": diagnostics_params_package,
        "diagnostics_params_file": diagnostics_params_file,
        "raw_imu_topic": raw_imu_topic,
        "filtered_imu_topic": filtered_imu_topic,
        "mag_topic": mag_topic,
        "bt_enabled": bt_enabled,
        "use_sim_localization": use_sim_localization,
        "use_real_localization": use_real_localization,
        "localization_launch_package": localization_launch_package,
        "localization_launch_file": localization_launch_file,
        "localization_publish_tf": localization_publish_tf,
        "localization_aruco_map_file": str(localization_profile.get("aruco_map_file") or ""),
        "localization_datum_latitude": datum_latitude,
        "localization_datum_longitude": datum_longitude,
        "localization_datum_heading": datum_heading,
    }

    return [
        SetLaunchConfiguration(name, launch_value(value))
        for name, value in launch_values.items()
    ]


def serial_ports_in_use(robot_description_root):
    return {
        (parameter.text or "").strip()
        for parameter in robot_description_root.iter("param")
        if parameter.attrib.get("name", "").endswith("serial_port")
    }


def launch_ping_sonar(context, *args, **kwargs):
    """Start the Ping1D driver when sensors.ping_sonar asks for it."""
    profile = load_bringup_description(LaunchConfiguration("robot_namespace").perform(context))
    ping_sonar = profile_section(profile_section(profile, "sensors"), "ping_sonar")
    if not ping_sonar.get("enabled", False):
        return []

    environment = LaunchConfiguration("environment").perform(context)
    if ping_sonar.get("real_only", True) and environment != "real":
        return []

    package = str(ping_sonar.get("package") or "ping_sonar_ros")
    try:
        get_package_share_directory(package)
    except PackageNotFoundError:
        return [LogInfo(msg=f"[WARN] ping_sonar not started: package '{package}' not found.")]

    robot_description_root = ET.fromstring(
        LaunchConfiguration("robot_description").perform(context)
    )
    port = str(ping_sonar.get("port", ""))
    if port in serial_ports_in_use(robot_description_root):
        return [
            LogInfo(
                msg=f"[WARN] ping_sonar not started: ros2_control already reads {port}. "
                "Remove one of the two from the robot description."
            )
        ]

    remappings = []
    if ping_sonar.get("output_topic"):
        output_topic = str(ping_sonar["output_topic"])
        remappings.extend([("/ping1d/range", output_topic), ("ping1d/range", output_topic)])

    return [
        Node(
            package=package,
            executable=str(ping_sonar.get("executable") or "ping1d_node"),
            name="ping_sonar",
            namespace=LaunchConfiguration("robot_namespace"),
            output="screen",
            parameters=[
                {name: ping_sonar[name] for name in PING_SONAR_PARAMETERS if name in ping_sonar}
            ],
            remappings=remappings,
        )
    ]


def is_controller_loader(action):
    return isinstance(action, Node) and action.node_name.endswith("/controller_loader")


def generate_launch_description():
    robot_namespace = LaunchConfiguration("robot_namespace")
    raw_imu_topic = LaunchConfiguration("raw_imu_topic")
    filtered_imu_topic = LaunchConfiguration("filtered_imu_topic")
    mag_topic = LaunchConfiguration("mag_topic")

    runtime_values = OpaqueFunction(function=prepare_runtime_values)

    robot_description_launch = GroupAction(
        [
            PushRosNamespace(robot_namespace),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution(
                        [
                            FindPackageShare(LaunchConfiguration("description_package")),
                            "launch",
                            LaunchConfiguration("description_launch_file"),
                        ]
                    )
                ),
                launch_arguments=[
                    ("robot_description_package", LaunchConfiguration("description_package")),
                    ("xacro_file", LaunchConfiguration("xacro_file")),
                    ("xacro_arguments", LaunchConfiguration("xacro_arguments")),
                    ("robot_description", LaunchConfiguration("robot_description")),
                ],
            ),
        ]
    )

    ros2_control_launch = GroupAction(
        condition=IfCondition(LaunchConfiguration("ros2_control_enabled")),
        actions=[
            PushRosNamespace(robot_namespace),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution(
                        [
                            FindPackageShare(
                                LaunchConfiguration("ros2_control_launch_package")
                            ),
                            "launch",
                            LaunchConfiguration("ros2_control_launch_file"),
                        ]
                    )
                ),
                launch_arguments=[
                    ("robot_namespace", robot_namespace),
                    ("robot_family", LaunchConfiguration("robot_family")),
                    ("description_package", LaunchConfiguration("description_package")),
                    ("xacro_file", LaunchConfiguration("xacro_file")),
                    ("xacro_arguments", LaunchConfiguration("xacro_arguments")),
                    ("robot_description", LaunchConfiguration("robot_description")),
                    ("arms", LaunchConfiguration("arms")),
                    (
                        "ros2_control_params_package",
                        LaunchConfiguration("ros2_control_params_package"),
                    ),
                    ("ros2_control_params_file", LaunchConfiguration("ros2_control_params_file")),
                    ("imu_topic", filtered_imu_topic),
                ],
            ),
        ]
    )

    imu_launch = GroupAction(
        [
            PushRosNamespace(robot_namespace),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution([FindPackageShare("sura_imu"), "launch", "imu.launch.py"])
                ),
                launch_arguments=[
                    ("environment", LaunchConfiguration("environment")),
                    ("raw_imu_topic", raw_imu_topic),
                    ("mag_topic", mag_topic),
                    ("filtered_imu_topic", filtered_imu_topic),
                ],
            ),
        ],
    )

    sim_tf_launch = GroupAction(
        condition=IfCondition(LaunchConfiguration("use_sim_localization")),
        actions=[
            PushRosNamespace(robot_namespace),
            include_launch(
                "sura_localization",
                "world_frames.launch.py",
                [
                    ("world_frames_enu", "world_enu"),
                    ("world_frames_tank", "cirtesu_tank"),
                ],
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution(
                        [
                            FindPackageShare("sura_aruco_localization"),
                            "launch",
                            "aruco_map_localization.launch.py",
                        ]
                    )
                ),
                launch_arguments=[
                    ("robot_namespace", robot_namespace),
                    ("map_file", LaunchConfiguration("localization_aruco_map_file")),
                ],
            ),
        ],
    )

    real_localization_launch = GroupAction(
        [
            PushRosNamespace(robot_namespace),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution(
                        [
                            FindPackageShare(LaunchConfiguration("localization_launch_package")),
                            "launch",
                            LaunchConfiguration("localization_launch_file"),
                        ]
                    )
                ),
                launch_arguments=[
                    ("robot_namespace", robot_namespace),
                    ("publish_tf", "false"),
                    ("aruco_map_file", LaunchConfiguration("localization_aruco_map_file")),
                    ("datum_latitude", LaunchConfiguration("localization_datum_latitude")),
                    ("datum_longitude", LaunchConfiguration("localization_datum_longitude")),
                    ("datum_heading", LaunchConfiguration("localization_datum_heading")),
                ],
            ),
        ],
        condition=IfCondition(LaunchConfiguration("use_real_localization")),
    )

    navigator_launch = GroupAction(
        condition=IfCondition(LaunchConfiguration("navigation_enabled")),
        actions=[
            PushRosNamespace(robot_namespace),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution(
                        [
                            FindPackageShare(LaunchConfiguration("navigation_launch_package")),
                            "launch",
                            LaunchConfiguration("navigation_launch_file"),
                        ]
                    )
                ),
                launch_arguments=[
                    ("robot_namespace", robot_namespace),
                    ("environment", LaunchConfiguration("environment")),
                    ("localization", LaunchConfiguration("localization")),
                    ("publish_tf", LaunchConfiguration("localization_publish_tf")),
                ],
            ),
        ]
    )

    diagnostics_launch = GroupAction(
        condition=IfCondition(LaunchConfiguration("diagnostics_enabled")),
        actions=[
            PushRosNamespace(robot_namespace),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution(
                        [
                            FindPackageShare(LaunchConfiguration("diagnostics_launch_package")),
                            "launch",
                            LaunchConfiguration("diagnostics_launch_file"),
                        ]
                    )
                ),
                launch_arguments=[
                    ("robot_namespace", robot_namespace),
                    (
                        "diagnostics_params_package",
                        LaunchConfiguration("diagnostics_params_package"),
                    ),
                    (
                        "diagnostics_params_file",
                        LaunchConfiguration("diagnostics_params_file"),
                    ),
                ],
            ),
        ]
    )

    actions_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [FindPackageShare("sura_actions"), "launch", "actions.launch.py"]
            )
        ),
        launch_arguments=[
            ("robot_namespace", robot_namespace),
            ("robot_family", LaunchConfiguration("robot_family")),
        ],
    )

    bt_launch = Node(
        package="sura_bt",
        executable="bt_runner",
        name="sura_bt_runner",
        namespace=robot_namespace,
        output="screen",
        parameters=[{"robot_namespace": robot_namespace, "wait_for_robot_ready": True}],
        condition=IfCondition(LaunchConfiguration("bt_enabled")),
    )

    teleop_launch = GroupAction(
        condition=IfCondition(LaunchConfiguration("teleop_enabled")),
        actions=[
            include_launch(
                LaunchConfiguration("teleop_launch_package"),
                LaunchConfiguration("teleop_launch_file"),
                [
                    ("robot_namespace", LaunchConfiguration("teleop_robot")),
                    ("environment", LaunchConfiguration("environment")),
                ],
            ),
        ],
    )

    # The robot starts in stages, so that a Raspberry Pi is not saturated and the controllers
    # do not run out of time while they load:
    #   1. Robot description and ros2_control.
    #   2. IMU filter, localization and navigator, once the controllers have been loaded.
    #   3. Diagnostics, actions, behaviour trees and teleop.
    def later_stages():
        return [
            imu_launch,
            sim_tf_launch,
            real_localization_launch,
            navigator_launch,
            OpaqueFunction(function=launch_ping_sonar),
            TimerAction(
                period=LAST_STAGE_DELAY_S,
                actions=[diagnostics_launch, actions_launch, bt_launch, teleop_launch],
            ),
        ]

    later_stages_started = []

    def start_later_stages(warning=""):
        """Start stages 2 and 3 once: when the loader ends or when the wait is over."""

        def start(context, *args, **kwargs):
            if later_stages_started:
                return []
            later_stages_started.append(True)
            return ([LogInfo(msg=f"[WARN] {warning}")] if warning else []) + later_stages()

        return OpaqueFunction(function=start)

    return LaunchDescription(
        [
            DeclareLaunchArgument("robot_namespace", default_value=""),
            runtime_values,
            # Registered before ros2_control so that the end of the loader is never missed.
            RegisterEventHandler(
                OnProcessExit(
                    target_action=is_controller_loader,
                    on_exit=[start_later_stages()],
                    handle_once=True,
                )
            ),
            robot_description_launch,
            ros2_control_launch,
            TimerAction(
                period=CONTROLLERS_MAX_WAIT_S,
                actions=[
                    start_later_stages(
                        f"The controllers were not ready after {CONTROLLERS_MAX_WAIT_S:.0f} s. "
                        "Starting the rest of SURA without waiting for them."
                    )
                ],
            ),
            GroupAction(
                condition=UnlessCondition(LaunchConfiguration("ros2_control_enabled")),
                scoped=False,
                actions=[start_later_stages()],
            ),
        ]
    )
