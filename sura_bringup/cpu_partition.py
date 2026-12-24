"""Give each process of SURA its cores, as `cpu_partition` of bringup_description.yaml says."""

import os

from launch.actions import LogInfo, RegisterEventHandler
from launch.event_handlers import OnProcessStart


def read_partition(section):
    """Return the default cores and the cores of each node, or None if there is no partition."""
    if not section or not section.get("enabled", True):
        return None

    def cores(value, where):
        if not isinstance(value, list) or not value or not all(type(v) is int for v in value):
            raise RuntimeError(f"cpu_partition: {where} must be a list of core numbers")
        return set(value)

    if "default_cores" not in section:
        raise RuntimeError("cpu_partition.default_cores must be defined")
    default_cores = cores(section["default_cores"], "default_cores")

    cores_by_node = {}
    for name, group in (section.get("groups") or {}).items():
        group_cores = cores(group.get("cores"), f"groups.{name}.cores")
        for node in group.get("nodes") or []:
            if node in cores_by_node:
                raise RuntimeError(f"cpu_partition: node '{node}' is in two groups")
            cores_by_node[node] = group_cores
    return default_cores, cores_by_node


def names_of(command):
    """Names a process can have in the groups: its node name and its executable."""
    names = [
        argument[len("__node:="):] for argument in command if argument.startswith("__node:=")
    ]
    return names + [os.path.basename(argument) for argument in command]


def assign_cores(pid, cores):
    """Move the threads of a process. The ones created later inherit the cores."""
    for thread in os.listdir(f"/proc/{pid}/task"):
        # A real-time thread chooses its own cores, like the control thread with `cpu_affinity`.
        if os.sched_getscheduler(int(thread)) == os.SCHED_OTHER:
            os.sched_setaffinity(int(thread), cores)


def cpu_partition_handler(section):
    """Return the action that gives its cores to every process started from now on."""
    partition = read_partition(section)
    if partition is None:
        return []
    default_cores, cores_by_node = partition

    missing = default_cores.union(*cores_by_node.values()) - os.sched_getaffinity(0)
    if missing:
        # A computer with fewer cores must be able to start SURA.
        return [LogInfo(msg=f"[WARN] cpu_partition ignored: no cores {sorted(missing)} here.")]

    def on_start(event, context):
        cores = next(
            (cores_by_node[name] for name in names_of(event.cmd) if name in cores_by_node),
            default_cores,
        )
        try:
            assign_cores(event.pid, cores)
        except OSError as error:  # The process has already finished, for example.
            return [LogInfo(msg=f"[WARN] No cores assigned to {event.process_name}: {error}")]
        return None

    return [RegisterEventHandler(OnProcessStart(on_start=on_start))]
