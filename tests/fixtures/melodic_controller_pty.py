#!/usr/bin/env python2
"""Run the patched Melodic driver against a fake chassis in a disconnected container."""

import json
import os
import pty
import select
import signal
import socket
import struct
import subprocess
import sys
import tempfile
import time
import tty

import rosgraph
import rospy
from geometry_msgs.msg import Twist
from limo_controller_lease import (
    GATE_STATUS,
    LEASE_PATH,
    NAVIGATION_COMMAND,
    GateStatus,
    monotonic_now,
)
from std_msgs.msg import String

FIXTURE_HOST = "limo-controller-pty"
LEASE_WRITER = """
import os, sys, time
from limo_controller_lease import ControllerLease

lease = ControllerLease(sys.argv[1], sys.argv[2])
while lease.owner_alive():
    lease.advance(1, 'test-goal')
    time.sleep(0.05)
"""
DAEMON_FIXTURE = """
import fcntl, os, struct, subprocess, sys, time
from limo_controller_lease import monotonic_now
os.setgid(1000)
os.setuid(999)
read_fd, write_fd = os.pipe()
flags = fcntl.fcntl(read_fd, fcntl.F_GETFL)
fcntl.fcntl(read_fd, fcntl.F_SETFL, flags | os.O_NONBLOCK)
os.write(write_fd, struct.pack('!d', monotonic_now()))
environment = dict(os.environ, ROSCLAW_LIMO_WORKER_PARENT_PID=str(os.getpid()),
    ROSCLAW_LIMO_GOAL_RECORD='/run/rosclaw/test-goal-record',
    ROSCLAW_LIMO_SUPERVISION_FD=str(read_fd))
worker = subprocess.Popen([sys.executable, '-c', sys.argv[1], sys.argv[2], sys.argv[3]], env=environment)
os.close(read_fd)
sys.stdout.write('%d\\n' % worker.pid)
sys.stdout.flush()
while worker.poll() is None:
    os.write(write_fd, struct.pack('!d', monotonic_now()))
    time.sleep(0.05)
"""


def until(predicate, duration, message):
    end = monotonic_now() + duration
    while monotonic_now() < end:
        result = predicate()
        if result:
            return result
        time.sleep(0.01)
    raise AssertionError(message)


def fake_chassis_state(descriptor):
    # Linux PTY only. Healthy differential-mode status in the LIMO UART format.
    payload = b"\0" * 8
    os.write(descriptor, struct.pack(">BBH", 0x55, 14, 0x211) + payload + b"\0\0")


class FakeChassis:
    def __init__(self, descriptor):
        self.descriptor = descriptor
        self.pending = b""

    def get_commands(self):
        if select.select([self.descriptor], [], [], 0)[0]:
            self.pending += os.read(self.descriptor, 4096)
        commands = []
        while len(self.pending) >= 14:
            if not self.pending.startswith(b"\x55\x0e"):
                self.pending = self.pending[1:]
                continue
            frame, self.pending = self.pending[:14], self.pending[14:]
            if frame[2:4] == b"\x01\x11":
                commands.append(struct.unpack(">hhhh", frame[4:12]))
        return commands


def launch(*args, **kwargs):
    logfile = tempfile.TemporaryFile()  # noqa: SIM115 - closed with the process
    kwargs.setdefault("stdout", logfile)
    kwargs.setdefault("stderr", logfile)
    return subprocess.Popen(args, preexec_fn=os.setsid, **kwargs), logfile


def teardown(process, logfile):
    if process.poll() is None:
        os.killpg(process.pid, signal.SIGKILL)
        process.wait()
    logfile.close()


def run_case(planner, legacy, gate, previous_boot, fault):
    descriptor, slave = pty.openpty()
    tty.setraw(slave)
    path = os.ttyname(slave)
    assert path.startswith("/dev/pts/")
    directory = tempfile.mkdtemp(prefix="limo-controller-pty-")
    link = os.path.join(directory, "ttyFakeChassis")
    os.symlink(path, link)
    chassis = FakeChassis(descriptor)
    driver = launch(
        "roslaunch",
        "/ws/src/limo_base/launch/limo_base.launch",
        "command_watchdog_enabled:=true",
        "navigation_lease_required:=true",
        "pub_odom_tf:=false",
        "port_name:=" + os.path.relpath(link, "/dev"),
    )
    daemon = None
    try:

        def heartbeat():
            fake_chassis_state(descriptor)
            current = gate.available_epoch()
            return current if current != previous_boot else None

        boot = until(heartbeat, 8, "controller did not report a new healthy differential boot")
        until(lambda: planner.get_num_connections() == 1, 4, "planner gate not connected")
        assert legacy.get_num_connections() == 0

        command = Twist()
        command.linear.x = 0.05

        def publish_and_read():
            fake_chassis_state(descriptor)
            legacy.publish(command)
            planner.publish(command)
            return chassis.get_commands()

        for _ in range(20):
            assert all(not any(frame) for frame in publish_and_read())
            time.sleep(0.01)

        daemon = launch(
            sys.executable,
            "-c",
            DAEMON_FIXTURE,
            LEASE_WRITER,
            LEASE_PATH,
            boot,
            stdout=subprocess.PIPE,
        )
        worker_pid = int(daemon[0].stdout.readline())
        until(lambda: any(any(frame) for frame in publish_and_read()), 3, "no synthetic motion")

        if fault == "driver_pause_after_zero":
            # Pause only the fake driver's ROS process. Let the supervisor and
            # planner continue so a fresh lease is waiting when it resumes.
            command.linear.x = 0.0
            until(lambda: (0, 0, 0, 0) in publish_and_read(), 0.4, "planner zero missing")
            driver_pid = int(boot.rsplit("_", 1)[1])
            with open(os.path.join("/proc", str(driver_pid), "comm")) as process:
                assert process.read().strip() == "limo_base_node"
            os.kill(driver_pid, signal.SIGSTOP)
            try:
                time.sleep(0.32)
                assert all(not any(frame) for frame in chassis.get_commands())
                command.linear.x = 0.05
                assert all(not any(frame) for frame in publish_and_read())
            finally:
                os.kill(driver_pid, signal.SIGCONT)

            def zero_only():
                frames = publish_and_read()
                assert all(not any(frame) for frame in frames), "motion before resume zero"
                return bool(frames)

            until(zero_only, 0.4, "resume zero missing")
            for _ in range(30):
                assert all(not any(frame) for frame in publish_and_read()), "motion resumed"
                time.sleep(0.01)
            assert gate.available_epoch() is None
            print(json.dumps({"signal": fault, "latched": True, "physical_stop_observed": False}))
            return boot

        target = worker_pid if fault == "worker_sigkill" else daemon[0].pid
        os.kill(target, signal.SIGSTOP if fault == "daemon_sigstop" else signal.SIGKILL)
        killed = monotonic_now()
        until(lambda: (0, 0, 0, 0) in publish_and_read(), 0.4, "watchdog did not write zero")
        stopped_after = monotonic_now() - killed
        if fault == "daemon_sigstop":
            os.kill(target, signal.SIGCONT)
        for _ in range(30):
            assert all(not any(frame) for frame in publish_and_read()), "motion resumed"
            time.sleep(0.01)
        assert gate.available_epoch() is None  # latched
        print(
            json.dumps(
                {
                    "signal": fault,
                    "ms_to_zero_serial_frame": round(stopped_after * 1000, 1),
                    "planner_continued": True,
                    "legacy_subscribers": legacy.get_num_connections(),
                    "physical_stop_observed": False,
                }
            )
        )
        return boot
    except Exception:
        driver[1].seek(0)
        sys.stderr.write(driver[1].read())
        raise
    finally:
        if daemon is not None:
            teardown(*daemon)
        teardown(*driver)
        os.close(slave)
        os.close(descriptor)
        os.unlink(link)
        os.rmdir(directory)


def main():
    if (
        socket.gethostname() != FIXTURE_HOST
        or os.listdir("/sys/class/net") != ["lo"]
        or any(os.path.lexists(path) for path in ("/dev/ttyTHS1", "/dev/ttyUSB0", "/dev/ttyACM0"))
        or os.environ.get("ROS_MASTER_URI") != "http://127.0.0.1:11311"
    ):
        raise RuntimeError("this fixture requires its disconnected PTY test container")

    os.mkdir("/run/rosclaw", 0o750)
    os.chown("/run/rosclaw", 999, 1000)
    core = launch("roscore")
    try:
        master = rosgraph.Master("/controller_pty_fixture")
        until(master.is_online, 8, "loopback ROS master unavailable")
        rospy.init_node("move_base", disable_signals=True)
        planner = rospy.Publisher(NAVIGATION_COMMAND, Twist, queue_size=1)
        legacy = rospy.Publisher("/cmd_vel", Twist, queue_size=1)
        gate = GateStatus()
        status = rospy.Subscriber(GATE_STATUS, String, gate.observe, queue_size=1)
        boot = None
        for fault in (
            "daemon_sigkill",
            "worker_sigkill",
            "daemon_sigstop",
            "driver_pause_after_zero",
        ):
            boot = run_case(planner, legacy, gate, boot, fault)
        status.unregister()
    finally:
        teardown(*core)


if __name__ == "__main__":
    main()
