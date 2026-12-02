"""Load bringup descriptions and resolve their arm configuration."""

import os

import yaml


DUAL_ALPHA_CONTROLLERS = [
    "joint_state_broadcaster",
    "alpha_joint_state_broadcaster",
    "alpha_left_forward_velocity_controller",
    "alpha_right_forward_velocity_controller",
    "alpha_left_gripper_velocity_controller",
    "alpha_right_gripper_velocity_controller",
    "alpha_left_forward_position_controller",
    "alpha_right_forward_position_controller",
    "alpha_left_gripper_position_controller",
    "alpha_right_gripper_position_controller",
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
    "alpha_left_gripper_velocity_controller",
    "alpha_left_forward_position_controller",
    "alpha_left_gripper_position_controller",
    "alpha_left_cartesian_velocity_controller",
    "alpha_left_joint_trajectory_controller",
]


ARM_LAYOUTS = {
    "dual_alpha": "dual",
    "dual": "dual",
    "single_alpha": "single",
    "single": "single",
    "auv": "auv",
    "none": "auv",
    "no_alpha": "auv",
    "no_arms": "auv",
}

ARM_PREFIXES = {
    "alpha": {"dual": ["alpha_left/", "alpha_right/"], "single": ["alpha_left/"]},
    "bravo": {"dual": ["bravo_left/", "bravo_right/"], "single": ["bravo/"]},
}

ALPHA_CONTROLLERS = {"dual": DUAL_ALPHA_CONTROLLERS, "single": SINGLE_ALPHA_CONTROLLERS}


def load_bringup_description(robot_namespace, description_profile=""):
    from ament_index_python.packages import get_package_share_directory

    suffix = f"_{description_profile}" if description_profile else ""
    config_path = os.path.join(
        get_package_share_directory(f"{robot_namespace}_description"),
        "config",
        f"bringup_description{suffix}.yaml",
    )
    with open(config_path, "r", encoding="utf-8") as stream:
        return yaml.safe_load(stream) or {}


def normalize_description_arms(raw_arms, xacro_file=""):
    """Resolve legacy Alpha layouts and arm mappings to the same fields."""
    if isinstance(raw_arms, dict):
        profile = raw_arms
        layout = profile.get("layout")
        if layout not in ("dual", "single", "auv"):
            raise RuntimeError("description.arms.layout must be dual, single or auv.")
    else:
        profile = {}
        default_layout = "auv" if os.path.basename(xacro_file) == "cirtesub.urdf.xacro" else "dual"
        layout = ARM_LAYOUTS.get(str(raw_arms or "").strip().lower() or default_layout)
        if layout is None:
            raise RuntimeError(f"Unknown description.arms layout '{raw_arms}'.")

    family = profile.get("family", "alpha")
    if family not in ("alpha", "bravo"):
        raise RuntimeError("description.arms.family must be alpha or bravo.")

    prefixes = profile.get("prefixes", ARM_PREFIXES[family].get(layout, []))
    default_controllers = ALPHA_CONTROLLERS.get(layout, []) if family == "alpha" else []
    controllers = profile.get("controllers", default_controllers)
    for field, names in (("prefixes", prefixes), ("controllers", controllers)):
        if not isinstance(names, list) or not all(
            isinstance(name, str) and name.strip("/") for name in names
        ):
            raise RuntimeError(f"description.arms.{field} must be a list of non-empty strings.")

    manager_namespace = profile.get("manager_namespace", f"{family}/controller")
    topic_prefix = profile.get("topic_prefix", family)
    for field, value in (("manager_namespace", manager_namespace), ("topic_prefix", topic_prefix)):
        if not isinstance(value, str) or not value.strip("/"):
            raise RuntimeError(f"description.arms.{field} must be a non-empty namespace.")

    return {
        "layout": layout,
        "family": family,
        "prefixes": [prefix.strip("/") + "/" for prefix in prefixes],
        "manager_namespace": manager_namespace.strip("/"),
        "topic_prefix": topic_prefix.strip("/"),
        "controllers": list(controllers),
    }
