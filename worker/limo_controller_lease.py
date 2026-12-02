"""Send a short, daemon-owned local lease to the LIMO controller."""

import ctypes
import errno
import fcntl
import os
import stat
import struct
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
        self.last_supervision = None
        expected = os.environ.get("ROSCLAW_LIMO_WORKER_PARENT_PID", "")
        self.owner_pid = int(expected) if expected.isdigit() else 0
        progress = os.environ.get("ROSCLAW_LIMO_SUPERVISION_FD", "")
        self.progress_fd = int(progress) if progress.isdigit() else -1
        directory = os.lstat(self.directory)
        if (
            not self.owner_alive()
            or not os.environ.get("ROSCLAW_LIMO_GOAL_RECORD")
            or self.progress_fd < 3
            or not stat.S_ISFIFO(os.fstat(self.progress_fd).st_mode)
            or not fcntl.fcntl(self.progress_fd, fcntl.F_GETFL) & os.O_NONBLOCK
            or not stat.S_ISDIR(directory.st_mode)
            or directory.st_uid != os.geteuid()
            or directory.st_mode & 0o022
        ):
            raise RuntimeError("controller lease requires a managed daemon and goal journal")
        fcntl.fcntl(self.progress_fd, fcntl.F_SETFD, fcntl.FD_CLOEXEC)
        if self._fresh_supervision() is None:
            raise RuntimeError("daemon action supervision is unavailable")

    def owner_alive(self):
        return self.owner_pid > 1 and self.owner_pid == os.getppid()

    def _fresh_supervision(self):
        if not self.owner_alive():
            return None
        try:
            records = os.read(self.progress_fd, 65536)
        except OSError as error:
            if error.errno not in (errno.EAGAIN, errno.EWOULDBLOCK):
                return None
        else:
            if not records or len(records) % 8:
                return None
            self.last_supervision = struct.unpack("!d", records[-8:])[0]
        checked_at = self.last_supervision
        if checked_at is not None and 0 <= monotonic_now() - checked_at < MAX_STATUS_AGE_SEC:
            return checked_at
        return None

    def advance(self, status, goal_id):
        checked_at = self._fresh_supervision()
        if checked_at is None:
            # Leave the previous lease to expire and latch at the controller.
            self.goal_id = None
            return False
        if status == 1:
            if not goal_id or len(goal_id) > 200 or any(c.isspace() for c in goal_id):
                raise ValueError("invalid controller lease goal ID")
            if not self._write(goal_id, "run", checked_at):
                return False
            self.goal_id = goal_id
        else:
            self.stop()
        return True

    def stop(self):
        if self.goal_id is not None:
            checked_at = self._fresh_supervision()
            if checked_at is not None:
                self._write(self.goal_id, "stop", checked_at)
            self.goal_id = None

    def _write(self, goal_id, phase, checked_at):
        descriptor, pending = tempfile.mkstemp(prefix=".limo-navigation.", dir=self.directory)
        try:
            with os.fdopen(descriptor, "wb") as marker:
                os.fchmod(marker.fileno(), 0o640)
                marker.write(
                    ("v1 %s %s %s %.9f\n" % (self.boot_id, goal_id, phase, checked_at)).encode(
                        "ascii"
                    )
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
