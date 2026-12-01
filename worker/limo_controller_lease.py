"""Send a short, daemon-owned local lease to the LIMO controller."""

import ctypes
import os
import stat
import tempfile
import time

LEASE_PATH = "/run/rosclaw/limo-navigation.lease"
NAVIGATION_COMMAND = "/rosclaw_limo/navigation_cmd_vel"
GATE_STATUS = "/rosclaw_limo/navigation_gate"
DRIVER_NODE = "/limo_base_node"
PLANNER_NODE = "/move_base"
MAX_STATUS_AGE_SEC = 0.25


class _Timespec(ctypes.Structure):
    _fields_ = [("seconds", ctypes.c_long), ("nanoseconds", ctypes.c_long)]


def monotonic_now():
    if hasattr(time, "monotonic"):
        return time.monotonic()
    # Melodic runs the worker on Python 2. Linux CLOCK_MONOTONIC has
    # the same origin as std::chrono::steady_clock used by limo_base.
    value = _Timespec()
    libc = ctypes.CDLL(None, use_errno=True)
    if libc.clock_gettime(1, ctypes.byref(value)) != 0:
        raise OSError(ctypes.get_errno(), "clock_gettime failed")
    return value.seconds + value.nanoseconds / 1e9


def correct_graph(state, observer=None):
    publishers, subscribers, _services = map(dict, state)
    return (
        publishers.get(NAVIGATION_COMMAND) == [PLANNER_NODE]
        and [name for name in subscribers.get(NAVIGATION_COMMAND, ()) if name != observer]
        == [DRIVER_NODE]
        and publishers.get(GATE_STATUS) == [DRIVER_NODE]
        and PLANNER_NODE not in publishers.get("/cmd_vel", ())
        and DRIVER_NODE not in subscribers.get("/cmd_vel", ())
    )


class GateStatus:
    def __init__(self):
        self.last = None

    def observe(self, message):
        if getattr(message, "_connection_header", {}).get("callerid") != DRIVER_NODE:
            return
        fields = message.data.split()
        current = None
        if len(fields) == 5 and fields[0] == "v1" and fields[2:4] == ["0", "0"]:
            try:
                current = (fields[1], float(fields[4]))
            except ValueError:
                current = None
        self.last = current

    def available_epoch(self):
        current = self.last
        if current is not None and 0 <= monotonic_now() - current[1] < MAX_STATUS_AGE_SEC:
            return current[0]
        return None


class ControllerLease:
    def __init__(self, path, boot_id):
        self.path = path
        self.directory = os.path.dirname(path)
        self.boot_id = boot_id
        self.goal_id = None
        expected = os.environ.get("ROSCLAW_LIMO_WORKER_PARENT_PID", "")
        self.owner_pid = int(expected) if expected.isdigit() else 0
        directory = os.lstat(self.directory)
        if (
            not self.owner_alive()
            or not os.environ.get("ROSCLAW_LIMO_GOAL_RECORD")
            or not stat.S_ISDIR(directory.st_mode)
            or directory.st_uid != os.geteuid()
            or directory.st_mode & 0o022
        ):
            raise RuntimeError("controller lease requires a managed daemon and goal journal")

    def owner_alive(self):
        return self.owner_pid > 1 and self.owner_pid == os.getppid()

    def advance(self, status, goal_id):
        if not self.owner_alive():
            return False
        if status == 1:
            if not goal_id or len(goal_id) > 200 or any(c.isspace() for c in goal_id):
                raise ValueError("invalid controller lease goal ID")
            if not self._write(goal_id, "run"):
                return False
            self.goal_id = goal_id
        else:
            self.stop()
        return True

    def stop(self):
        if self.goal_id is not None:
            self._write(self.goal_id, "stop")
            self.goal_id = None

    def _write(self, goal_id, phase):
        descriptor, pending = tempfile.mkstemp(prefix=".limo-navigation.", dir=self.directory)
        try:
            with os.fdopen(descriptor, "wb") as marker:
                os.fchmod(marker.fileno(), 0o640)
                marker.write(
                    ("v1 %s %s %s %.9f\n" % (self.boot_id, goal_id, phase, monotonic_now()))
                    .encode("ascii")
                )
            # The driver sees either complete snapshot. This is a tmpfs lease
            # and intentionally disappears on reboot.
            if phase == "run" and not self.owner_alive():
                return False
            os.rename(pending, self.path)
            return True
        finally:
            if os.path.exists(pending):
                os.unlink(pending)
