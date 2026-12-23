# LIMO controller navigation lease candidate

The approved Python 2 navigation worker renews a short lease for the exact
journaled move_base goal after actionlib reports it active. It renews only
while the original rosclawd parent remains alive, its safety watchdog reports
progress for this action over an inherited pipe, and the patched base reports
a fresh, unlatched gate in differential mode. The worker uses the existing
`/run/rosclaw` daemon runtime directory and renews an atomically replaced
`limo-navigation.lease` about every 100 ms. The file is readable by the driver
and writable by the daemon UID. The original goal journal and exact cancellation
remain necessary to reconcile an interrupted goal.

The patched driver only subscribes to
`/rosclaw_limo/navigation_cmd_vel` in the rescue launch and only consumes
commands from `/move_base` there. The protected launch remaps move_base's
command output to that gated input. The driver checks the lease before it
writes a command and on the existing 50 ms steady watchdog tick. It primes a
new lease with zero, drops nonzero commands for absent, expired, or foreign
leases, and uses the original watchdog's repeated zero path and latch on
ownership loss. A fresh explicit stop for the same goal writes zero as part
of orderly shutdown. An expired lease latches even if the most recent
planner frame was already zero. Leases are also scoped to the driver boot ID.
A newer worker refuses to start a goal when the gated route and status
cannot be verified.

The 250 ms lease age is measured from the daemon's latest successful
action safety check in Linux `CLOCK_MONOTONIC`. With a responsive driver, the next watchdog
poll is nominally within 50 ms. The existing 300 ms command-stream watchdog
and 1.5 s mode-status freshness check remain enabled. While a goal owns the
gate, a regressing supervision timestamp or a gap past the last observed
lease deadline latches the driver, even if a newer file is present at the
next poll. This also applies after a zero command. A delayed stop record
cannot convert lost ownership into a clean release. ROS 1 connections and
action clients still require the existing trusted graph. The caller name is
connection metadata and Twists do not carry a goal ID. Keep other goal
sources and remapped motion publishers out of the protected graph.
The private supervision pipe and its monotonic source timestamp cover a
watchdog stall while the original daemon process remains alive. Loss of the serial
driver, stalled serial I/O, firmware behavior and physical stopping time
and distance are outside the software evidence here.

## Staged source and launch contract

Apply `limo-navigation-lease.patch` to an isolated copy of the **staged
watchdog source** from `~/rosclaw/jev/worktrees/limo-driver` on the LIMO,
base commit `4d7dc934d4008ba579ad79936207accb7cdcc878` with its staged local
watchdog changes. Check the source, then use `git apply --unidiff-zero` for the incremental patch.
The unmodified files read on the device had these SHA-256 digests.

| File | SHA-256 |
| --- | --- |
| `limo_base/include/limo_driver.h` | `5c66118ffff749966ff87a3c2ef94791161d70abe2460edd97d86914f8665207` |
| `limo_base/include/limo_command_watchdog.h` | `3584012a4bfe2cf9b0a58073cb0bb4b1891981da89ccfb0f190d64ab71fa71ac` |
| `limo_base/src/limo_driver.cpp` | `fdc2f1cd872f6c52a9ce52fc94695ffbc82de9419ee76d4e4286e9c55375d43b` |
| `limo_base/launch/limo_base.launch` | `a059efa437ff7779910de6e9a16ef203d61c8904569598a1ccdf396bd5da5c88` |
| `limo_bringup/launch/limo_navigation_diff.launch` | `54eda2e19adb62a867f32c3b0b1c981f597d6ea70eb4cf5b1906567faafde163` |

Copy `limo_navigation_gate.h` to `limo_base/include/` before building.
`limo_rescue_controller.launch` is the candidate substitute for the existing
hardware and differential navigation launches for a supervised field trial.
It preserves the staged hardware launch's lidar, camera, and sensor
transform configuration. Bring up the established map and localization
prerequisites for the site. Use exactly one base driver and one move_base
under the root ROS namespace. The `rosclaw-hw` service owns the existing
`/run/rosclaw` directory (observed mode `0750`, group `agilex`) and the
driver account needs read/search access through that group. There are no
additional runtime group grants. Use the installed signed adapter and
verify that the old driver path has been excluded before any operator
authorizes motion. A zero serial frame or odometry from an isolated fixture
cannot establish chassis receipt or physical stopping.

## Software verification

- `pytest -q tests/test_controller_deadman.py` exercises the actual C++ gate and
  Python lease writer against a synthetic planner. It covers daemon and worker
  SIGKILL, daemon SIGSTOP and recovery, stale, future, wrong-boot and untrusted lease files, lease withdrawal
  and legacy or competing routes.
- The staged base source plus the patch built with `catkin_make -j2` under
  ROS Melodic, Python 2.7.17 and GCC 7.5. Melodic roslaunch parsed the combined
  launch using the staged driver/navigation includes and sensor-launch stubs.
  The effective move_base remap and both required driver parameters matched
  the contract.
- `tests/fixtures/melodic_controller_pty.py` ran the compiled ROS driver
  under Docker `--network none --hostname limo-controller-pty`, a loopback
  master and a fresh PTY. It observed zero serial frames at 235.1 ms after
  daemon SIGKILL, 235.3 ms after worker SIGKILL and 235.7 ms after daemon SIGSTOP.
  The planner continued publishing and there were zero legacy subscribers.
  No subsequent nonzero frame appeared during the observation window,
  including after the paused daemon resumed. The fixture requires the built Catkin workspace
  mounted at `/ws`, the adapter's worker directory in `PYTHONPATH`, ROS
  master and ROS IP set to loopback, and a container-local `rosclaw-hw`
  account with UID 999 and GID 1000.
