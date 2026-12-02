"""Check hardware ownership and controller endpoints against the actual robot profiles."""
import importlib.util
from pathlib import Path
import subprocess
import xml.etree.ElementTree as ET

import pytest
import yaml

from ament_index_python.packages import get_package_share_directory

from sura_bringup.profiles import normalize_description_arms

ROOT = Path(__file__).resolve().parents[1]
SPEC = importlib.util.spec_from_file_location(
    "sura_controllers_launch", ROOT / "launch/sura_controllers.launch.py"
)
CONTROLLERS = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(CONTROLLERS)


@pytest.mark.parametrize("arms,count", [("none", 0), ("single", 1), ("dual", 2)])
def test_hardware_ownership_and_profiles(arms, count):
    description = Path(get_package_share_directory("cirtesub_description"))
    xacro = "cirtesub.urdf.xacro" if arms == "none" else "cirtesub_dual_alpha.urdf.xacro"
    original = ET.fromstring(subprocess.check_output([
        "xacro", str(description / "urdf" / xacro), f"arms:={arms}"
    ], text=True))
    original_xml = ET.tostring(original)
    arm_profile = normalize_description_arms(arms)
    vehicle, alpha = CONTROLLERS.split_robot_description(original, arm_profile["prefixes"])
    vehicle_names = {node.get("name") for node in vehicle.findall("ros2_control")}
    alpha_names = {node.get("name") for node in alpha.findall("ros2_control")}
    assert len(alpha_names) == count
    assert not vehicle_names & alpha_names
    assert vehicle_names | alpha_names == {
        node.get("name") for node in original.findall("ros2_control")
    }
    assert ET.tostring(original) == original_xml
    for model in (vehicle, alpha):
        assert {node.get("name") for node in model.findall("link")} == {
            node.get("name") for node in original.findall("link")
        }
    suffix = "" if arms == "none" else f"_{arms}_alpha"
    filename = description / f"config/ros2_control_params{suffix}.yaml"
    config = yaml.safe_load(filename.read_text())
    for namespace, model in (("controller", vehicle), (arm_profile["manager_namespace"], alpha)):
        if not model.findall("ros2_control"):
            continue
        parameters = config[f"/cirtesub/{namespace}/controller_manager"]["ros__parameters"]
        candidates = (
            CONTROLLERS.vehicle_controllers_to_spawn(parameters, "underwater", model)
            if namespace == "controller" else arm_profile["controllers"]
        )
        names = [name for name in candidates if isinstance(parameters.get(name), dict)]
        assert names
        if namespace == "controller":
            assert "body_velocity" in names
            assert not any(name.startswith("alpha_") for name in names)
            assert "task_priority_controller" not in names
        else:
            assert "alpha_left_forward_velocity_controller" in names
            assert ("alpha_right_forward_velocity_controller" in names) == (arms == "dual")
            assert ("task_priority_controller" in names) == (arms == "dual")


def test_mixed_hardware_is_rejected():
    root = ET.fromstring('''<robot><ros2_control name="mixed">
      <joint name="cirtesub/alpha_left/axis_b"/><joint name="cirtesub/thruster"/>
    </ros2_control></robot>''')
    with pytest.raises(RuntimeError, match="vehicle and arm joints"):
        CONTROLLERS.split_robot_description(root, ["alpha_left/"])


@pytest.mark.parametrize("profile", ["sim", "real"])
def test_teleop_endpoints_match_controller_profiles(profile):
    teleop_share = Path(get_package_share_directory("sura_teleop"))
    description = Path(get_package_share_directory("cirtesub_description"))
    teleop = yaml.safe_load((teleop_share / f"config/teleop_params_cirtesub_{profile}.yaml").read_text())
    teleop = teleop["sura_teleop"]["ros__parameters"]
    config = yaml.safe_load((description / "config/ros2_control_params_dual_alpha.yaml").read_text())
    manager = "/cirtesub/alpha/controller/controller_manager"
    parameters = config[manager]["ros__parameters"]
    assert teleop["alpha_controller_switch_service"].replace("/sura/", "/cirtesub/") == manager + "/switch_controller"
    for key, value in teleop.items():
        if key.startswith("alpha_") and isinstance(value, dict) and "name" in value:
            assert value["name"] in parameters
            node = "/cirtesub/alpha/controller/" + value["name"]
            assert node in config
            if "command_topic" in value:
                command = value["command_topic"].replace("/sura/", "/cirtesub/")
                assert command.startswith(node + "/")
                explicit = config[node]["ros__parameters"].get("command_topic")
                if explicit:
                    assert explicit == command
