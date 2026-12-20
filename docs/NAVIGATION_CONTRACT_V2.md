# Navigation Contract v2

`limo_validate_navigation_goal` and `limo_request_navigation` use
`limo.navigation.v2`. The contract replaces caller-reported readiness booleans
with evidence and operator-owned policy.

## Evidence binding

A request is accepted for validation only when:

1. `readiness_snapshot_hash` identifies an unexpired, hash-valid snapshot that
   was generated and retained by the same MCP server process;
2. that snapshot state is `READY`;
3. `body_snapshot_hash` exactly matches the body snapshot recorded in the
   readiness snapshot; and
4. the requested route policy matches the operator configuration.

The cache is intentionally process-local and bounded to 32 snapshots. Restarting
the MCP server invalidates previous references.

## Static route checks

The default operator policy is `configs/patrol_lab.example.yaml`. It pins the
`Obstacles_2_916` YAML and PGM files by SHA-256 and defines:

- the only accepted frame (`map`), dimensions, resolution, and origin;
- a geofence and optional no-go polygons;
- free/occupied thresholds and unknown-cell policy;
- minimum obstacle clearance; and
- bounded XY/yaw goal tolerances and the expected LIMO motion mode.

Any missing map, hash mismatch, unsupported rotated origin, out-of-policy goal,
occupied/unknown clearance region, or non-finite value fails closed.
The validator also checks that the pinned ROS map YAML names the pinned image
and uses the policy's origin, resolution, and thresholds with non-negated
trinary occupancy. These checks cover the static artifacts used for validation.
Verifying the map generation loaded by the running planner and localizer is a
separate dispatch requirement.

## Dispatch boundary

SHADOW requests carry the normalized goal, readiness hash, route-policy hash,
map-image hash, tolerances, and expected effect through `rosclawd.request_action`.
No MCP tool publishes a ROS topic or calls `move_base` directly.

REAL navigation uses an in-context confirmation for one exact target. After
confirmation, `rosclawd` injects an opaque one-shot permit and launches the
revision-locked `limo_navigation_worker.py`. The worker independently requires
fresh stamped lidar, odometry and a common `map -> base_link` TF time, a
zero chassis error code, and a live `/move_base` action server before
dispatch. Each source must advance beyond its initial timestamp before the
goal can be prepared. The worker checks again at publication and before each
controller lease renewal. ROS capture age limits are 3 s for odometry and TF
and 4 s for the scan. The independent local progress deadline is 500 ms for
each source while commanding. Delayed, advancing scans can meet both checks.
Repeated or reordered timestamps cannot renew freshness. A later sample cannot
erase a missed deadline. After the controller lease ends, final TF verification
uses the measured stopped odometry timestamps described below.

The fixed navigation profile requires a forward-facing `laser_link`, consistent
angular geometry, at least 40% usable returns and a usable front sector (±30°)
with at least 0.35 m clearance. A positive infinity supplies the sensor's maximum
range for clearance. NaNs and zero slots supply no coverage. A negative infinity
or positive sub-minimum range in front blocks motion. See the
[LaserScan fields](https://github.com/ros/common_msgs/blob/noetic-devel/sensor_msgs/msg/LaserScan.msg)
and [REP 117](https://github.com/ros-infrastructure/rep/blob/master/rep-0117.rst).
These checks supplement local collision avoidance and the independent stop path.
They establish no physical stopping distance. Each installation still needs
qualification of the mounting, scan delays, braking and independent stop under
its permitted operating conditions.

The worker invalidates the action's sampled ROS clock epoch on rollback, a
forward step more than 1 second beyond local elapsed time, or a 1-second stall.
It keeps ROS source ages and Linux elapsed deadlines in their respective clock
domains. A freshness failure withdraws the controller lease and cancels the
exact move_base goal. Cancellation preserves the ROS result when available.
Odometry in an invalidated epoch cannot verify stopping.

Success requires move_base `SUCCEEDED`, final TF pose within the approved
tolerance and fresh stopped odometry. AMCL is auxiliary pose evidence.
