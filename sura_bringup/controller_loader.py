# Copyright 2026 Universitat Jaume I - IRSLab / CIRTESU
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Load the ros2_control controllers one after another, from a single process.

Starting one spawner per controller launches many Python processes at the same time, which
saturates a Raspberry Pi during startup. This node does the same work sequentially. A
controller that fails is reported and skipped, so it does not prevent the rest from loading.
"""

import argparse
import sys

import rclpy
from controller_manager.controller_manager_services import (
    configure_controller,
    list_controllers,
    load_controller,
    switch_controllers,
)
from rclpy.node import Node
from rclpy.utilities import remove_ros_args


SERVICE_TIMEOUT_S = 60.0
SWITCH_TIMEOUT_S = 5.0


def load(node, manager, name, state, activate):
    """Bring a controller to inactive or active. Return an error message, or None."""
    if state is None:
        if not load_controller(node, manager, name).ok:
            return "could not be loaded"
        state = "unconfigured"

    if state == "unconfigured":
        if not configure_controller(node, manager, name).ok:
            return "could not be configured"
        state = "inactive"

    if activate and state == "inactive":
        result = switch_controllers(
            node, manager, [], [name], True, True, SWITCH_TIMEOUT_S
        )
        if not result.ok:
            return "could not be activated"

    return None


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--controller-manager", required=True)
    parser.add_argument("--active", nargs="*", default=[])
    parser.add_argument("--inactive", nargs="*", default=[])
    args = parser.parse_args(remove_ros_args(sys.argv)[1:])

    rclpy.init()
    node = Node("controller_loader")
    logger = node.get_logger()
    failed = []

    try:
        current = list_controllers(node, args.controller_manager, SERVICE_TIMEOUT_S)
        states = {controller.name: controller.state for controller in current.controller}

        for names, activate in ((args.active, True), (args.inactive, False)):
            for name in names:
                try:
                    error = load(
                        node, args.controller_manager, name, states.get(name), activate
                    )
                except RuntimeError as exception:
                    error = str(exception)

                if error:
                    failed.append(name)
                    logger.error(f"Controller '{name}' {error}")
                else:
                    logger.info(f"Controller '{name}' {'active' if activate else 'ready'}")
    except KeyboardInterrupt:
        return 1
    except Exception as exception:
        logger.fatal(f"Controllers could not be loaded: {exception}")
        return 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()

    if failed:
        print(f"Controllers that failed: {', '.join(failed)}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
