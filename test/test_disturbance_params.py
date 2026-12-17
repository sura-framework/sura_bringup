"""Check disturbance overrides in the generated controller parameter file."""
import importlib.util
from pathlib import Path
import xml.etree.ElementTree as ET

import pytest
import yaml
from launch import LaunchContext


ROOT = Path(__file__).resolve().parents[1]
SPEC = importlib.util.spec_from_file_location(
    "sura_controllers_launch", ROOT / "launch/sura_controllers.launch.py"
)
CONTROLLERS = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(CONTROLLERS)


@pytest.mark.parametrize("value,enabled", [
    (None, False), ("1", True), ("true", True), ("True", True), ("yes", True),
    ("0", False), ("other", False), ("TRUE", False), ("", False),
])
def test_disturbance_runtime_params(monkeypatch, tmp_path, value, enabled):
    monkeypatch.setenv("ROS_LOG_DIR", str(tmp_path / "logs"))
    if value is None:
        monkeypatch.delenv("SURA_DISTURBANCE_ENABLED", raising=False)
    else:
        monkeypatch.setenv("SURA_DISTURBANCE_ENABLED", value)

    task_key = "/cirtesub/alpha/controller/task_priority_controller"
    manager_key = "/cirtesub/alpha/controller/controller_manager"
    configured = {
        manager_key: {"ros__parameters": {"task_priority_controller": {"type": "test/Controller"}}},
        task_key: {"ros__parameters": {"posture.joint_tolerance": 0.07}},
    }
    params_file = tmp_path / "params.yaml"
    params_file.write_text(yaml.safe_dump(configured))
    xml = '<robot><ros2_control><joint name="cirtesub/alpha_left/axis_b"/></ros2_control></robot>'
    monkeypatch.setattr(CONTROLLERS, "get_package_share_directory", lambda _: str(tmp_path))
    monkeypatch.setattr(CONTROLLERS.subprocess, "check_output", lambda *args, **kwargs: xml)
    monkeypatch.setattr(CONTROLLERS.tempfile, "tempdir", str(tmp_path))

    context = LaunchContext()
    context.launch_configurations.update({
        "robot_namespace": "cirtesub",
        "robot_family": "underwater",
        "arms": "dual",
        "description_profile": "",
        "description_package": "test_description",
        "xacro_file": "robot.xacro",
        "xacro_arguments": "",
        "ros2_control_params_package": "test_description",
        "ros2_control_params_file": params_file.name,
    })
    CONTROLLERS.launch_setup(context)

    runtime_file, = tmp_path.glob("sura_alpha_controllers_*.yaml")
    expected = configured[task_key]["ros__parameters"]
    expected["robot_description"] = ET.tostring(ET.fromstring(xml), encoding="unicode")
    if enabled:
        expected.update({"disturbance.enabled": True, "disturbance.kinematic": False})
    assert runtime_file.read_text() == yaml.dump(configured, Dumper=CONTROLLERS._Ros2SafeDumper)
    assert yaml.safe_load(runtime_file.read_text()) == configured
