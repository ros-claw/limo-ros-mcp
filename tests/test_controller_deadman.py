"""Exercise the worker lease and the controller gate without ROS or hardware."""

from __future__ import annotations

import os
import shutil
import signal
import subprocess
import sys
import time
from pathlib import Path

import pytest

ROOT = Path(__file__).parents[1]
WORKER = ROOT / "worker"
FIXTURE = ROOT / "tests" / "fixtures" / "limo_navigation_gate_fixture.cpp"


@pytest.fixture(scope="module")
def gate_binary(tmp_path_factory: pytest.TempPathFactory) -> Path:
    compiler = shutil.which("g++")
    if not compiler:
        pytest.skip("the controller fixture requires g++")
    binary = tmp_path_factory.mktemp("limo-gate") / "fixture"
    result = subprocess.run(
        [compiler, "-std=c++11", "-Wall", "-Wextra", "-Werror", "-I", str(ROOT / "controller"),
         str(FIXTURE), "-o", str(binary)],
        capture_output=True,
        text=True,
    )
    assert result.returncode == 0, result.stderr
    return binary


@pytest.fixture
def controller(gate_binary: Path, tmp_path: Path):
    lease = tmp_path / "limo-navigation.lease"
    # The controller expects a daemon-only writer and a group-readable lease.
    tmp_path.chmod(0o750)
    with subprocess.Popen(
        [str(gate_binary), str(lease)],
        stdin=subprocess.PIPE,
        stdout=subprocess.PIPE,
        text=True,
    ) as gate:

        def send(source: str = "/move_base") -> tuple[str, float]:
            assert gate.stdin is not None and gate.stdout is not None
            gate.stdin.write(source + "\n")
            gate.stdin.flush()
            response, timestamp = gate.stdout.readline().split()
            return response, float(timestamp)

        try:
            yield lease, send
        finally:
            assert gate.stdin is not None
            gate.stdin.close()


def _lease(path: Path, *, epoch: str = "test-driver", phase: str = "run", token: str = "task",
           issued: float | None = None, mode: int = 0o640) -> None:
    staged = path.with_suffix(".temp")
    staged.write_text(f"v1 {epoch} {token} {phase} {issued if issued is not None else time.monotonic()}\n")
    staged.chmod(mode)
    staged.replace(path)


def test_controller_blocks_old_wrong_boot_and_untrusted_leases(controller) -> None:
    lease, send = controller
    assert send()[0] == "blocked"
    for params in (
        {"issued": time.monotonic() - 1},
        {"issued": time.monotonic() + 1},
        {"epoch": "previous-boot"},
        {"mode": 0o660},
    ):
        _lease(lease, **params)
        assert send()[0] == "blocked"
    _lease(lease)
    assert send()[0] == "zero"
    assert send("/legacy_teleop")[0] == "blocked"
    assert send()[0] == "motion"


def test_expired_lease_latches_while_fake_planner_keeps_sending(controller) -> None:
    lease, send = controller
    _lease(lease)
    assert send()[0] == "zero"
    outcome, last_motion = send()
    assert outcome == "motion"
    while time.monotonic() - last_motion < 0.5:
        outcome, checked = send()
        if outcome == "latched":
            break
        assert outcome == "motion"
        time.sleep(0.005)
    assert outcome == "latched"
    assert checked - last_motion < 0.35
    _lease(lease, token="replacement-action")
    assert send()[0] == "latched"


def test_explicit_stop_primes_a_new_action_only_after_zero(controller) -> None:
    lease, send = controller
    _lease(lease)
    assert send()[0] == "zero"
    assert send()[0] == "motion"
    _lease(lease, phase="stop")
    assert send()[0] == "zero"
    _lease(lease)
    assert send()[0] == "blocked"
    _lease(lease, token="second-action")
    assert send()[0] == "zero"
    assert send()[0] == "motion"


WORKER_FIXTURE = """
import os, sys, time
from limo_controller_lease import ControllerLease
lease = ControllerLease(sys.argv[1], 'test-driver')
lease.advance(1, 'owned-goal')
print(os.getpid(), flush=True)
while lease.owner_alive():
    lease.advance(1, 'owned-goal')
    time.sleep(0.02)
"""


@pytest.mark.parametrize("kill_owner", [False, True], ids=["worker-kill", "daemon-kill"])
def test_real_process_death_cuts_motion_while_planner_continues(controller, kill_owner: bool) -> None:
    path, send = controller
    daemon = (
        "import os, subprocess, sys; "
        "p=subprocess.Popen([sys.executable,'-c',sys.argv[1],sys.argv[2]], "
        "env=dict(os.environ, ROSCLAW_LIMO_WORKER_PARENT_PID=str(os.getpid()), "
        "ROSCLAW_LIMO_GOAL_RECORD=sys.argv[3])); sys.exit(p.wait())"
    )
    worker_script = WORKER_FIXTURE
    record = path.with_suffix(".journal")
    record.write_text('{"action_id":"t","ros_goal_id":"owned-goal"}')
    with subprocess.Popen(
        [sys.executable, "-c", daemon, worker_script, str(path), str(record)],
        stdout=subprocess.PIPE,
        text=True,
        env=dict(os.environ, PYTHONPATH=str(WORKER)),
    ) as owner:
        try:
            assert owner.stdout is not None
            worker_pid = int(owner.stdout.readline())
            assert send()[0] == "zero"
            assert send()[0] == "motion"
            os.kill(owner.pid if kill_owner else worker_pid, signal.SIGKILL)
            killed = time.monotonic()
            while time.monotonic() - killed < 0.5:
                outcome, checked = send()
                if outcome == "latched":
                    break
                time.sleep(0.005)
            assert outcome == "latched"
            assert checked - killed < 0.35
        finally:
            if owner.poll() is None:
                owner.kill()
            owner.wait(timeout=2)


def test_worker_refuses_legacy_or_competing_command_graph(monkeypatch) -> None:
    monkeypatch.syspath_prepend(str(WORKER))
    from limo_controller_lease import correct_graph

    published = [
        ("/rosclaw_limo/navigation_cmd_vel", ["/move_base"]),
        ("/rosclaw_limo/navigation_gate", ["/limo_base_node"]),
    ]
    subscribed = [("/rosclaw_limo/navigation_cmd_vel", ["/limo_base_node"])]
    assert correct_graph((published, subscribed, []))
    assert not correct_graph((published, subscribed + [("/cmd_vel", ["/limo_base_node"])], []))
    assert not correct_graph((published + [("/cmd_vel", ["/move_base"])], subscribed, []))
    with_teleop = [("/rosclaw_limo/navigation_cmd_vel", ["/move_base", "/teleop"])]
    assert not correct_graph((with_teleop + published[1:], subscribed, []))


def test_worker_requires_fresh_compatible_driver_status(monkeypatch) -> None:
    from types import SimpleNamespace

    monkeypatch.syspath_prepend(str(WORKER))
    from limo_controller_lease import GateStatus

    gate = GateStatus()
    issued = time.monotonic()
    frame = SimpleNamespace(
        _connection_header={"callerid": "/other"},
        data=f"v1 boot-a 0 0 {issued}",
    )
    gate.observe(frame)
    assert gate.available_epoch() is None
    frame._connection_header["callerid"] = "/limo_base_node"
    gate.observe(frame)
    assert gate.available_epoch() == "boot-a"
    frame.data = f"v1 boot-a 0 0 {issued - 1.0}"
    gate.observe(frame)
    assert gate.available_epoch() is None


def test_worker_withdraws_lease_if_exact_action_is_no_longer_active(tmp_path, monkeypatch) -> None:
    monkeypatch.syspath_prepend(str(WORKER))
    from limo_controller_lease import ControllerLease

    monkeypatch.setenv("ROSCLAW_LIMO_WORKER_PARENT_PID", str(os.getppid()))
    monkeypatch.setenv("ROSCLAW_LIMO_GOAL_RECORD", str(tmp_path / "goal-record"))
    path = tmp_path / "limo-navigation.lease"
    lease = ControllerLease(str(path), "test-driver")
    lease.advance(1, "owned-goal")  # ACTIVE
    assert path.read_text().split()[3] == "run"
    lease.advance(6, "owned-goal")  # PREEMPTING, which SimpleActionClient reports as ACTIVE
    assert path.read_text().split()[3] == "stop"
