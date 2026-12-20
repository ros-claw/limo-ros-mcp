#!/usr/bin/env python2
"""Bounded daemon-owned ROS 1 worker for one LIMO move_base goal.

The worker accepts one exact JSON request on stdin and writes one JSON result
on stdout.  It has no generic topic-publish or arbitrary action surface.
"""

import errno
import fcntl
import json
import math
import os
import re
import select
import signal
import socket
import stat
import sys
import threading
import time
from contextlib import closing

PROTOCOL = "rosclaw.limo.worker.v1"
DISPATCH_PROTOCOL = "rosclaw.limo.dispatch.v2"
DISPATCH_MAX_BYTES = 4096
DISPATCH_WAIT_SEC = 1.0
DISPATCH_MAX_GRANT_SEC = 1.0
SCHEMA = "limo.navigation.v2"
MAX_REQUEST_BYTES = 65536
MIN_OBSERVED_TRANSLATION_M = 0.02
MIN_OBSERVED_ROTATION_RAD = 0.03
MOTION_COMMAND_LINEAR_THRESHOLD_MPS = 0.03
MOTION_COMMAND_ANGULAR_THRESHOLD_RADPS = 0.08
MOTION_RESPONSE_GRACE_SEC = 3.0
# Match the odometry and lidar freshness bounds in limo_readiness_policy.yaml.
ODOMETRY_MAX_AGE_SEC = 3.0
SCAN_MAX_AGE_SEC = 4.0
MAP_TRANSFORM_MAX_AGE_SEC = 3.0
# Sensor transport liveness is separate from the age of each ROS capture.
SOURCE_PROGRESS_SEC = 0.5
LASER_MIN_USABLE_RATIO = 0.40
FRONT_CLEARANCE_M = 0.35
ROS_CLOCK_STALL_SEC = 1.0
ROS_CLOCK_FORWARD_SKEW_SEC = 1.0
RESULT_POLL_SEC = 0.1
STOP_VERIFICATION_MAX_SEC = 2.5
GOAL_TERMINAL_STATES = frozenset((2, 3, 4, 5, 8))
GOAL_CANCELLED_STATES = frozenset((2, 8))
GOAL_LOST = 9
_CANCEL_REQUESTED = False
try:
    STRING_TYPES = (basestring,)  # type: ignore[name-defined]  # noqa: F821
except NameError:
    STRING_TYPES = (str,)
SOCKET_NAME_TYPES = STRING_TYPES + (bytes,)


class RequestError(Exception):
    pass


class SensorError(RequestError):
    """Map only known sensor failures to the daemon's public preflight vocabulary."""

    def __init__(self, name, message, stale=False):
        RequestError.__init__(self, message)
        self.sensor = "map_transform" if name.endswith("map transform") else name.split(" ")[-1]
        self.code = "PREFLIGHT_EVIDENCE_STALE" if stale else "CAPABILITY_READINESS_UNAVAILABLE"


class NavigationError(RequestError):
    def __init__(self, message, stop_evidence):
        RequestError.__init__(self, message)
        self.stop_evidence = stop_evidence


class PreDispatchError(RequestError):
    def __init__(self, message, goal_id):
        RequestError.__init__(self, message)
        self.goal_id = goal_id


def _wall_now():
    # Python 2 on the LIMO uses Linux times(2) for elapsed real time.
    return os.times()[4]


def _request_cancel(_signum=None, _frame=None):
    global _CANCEL_REQUESTED
    _CANCEL_REQUESTED = True


def _owner_is_alive():
    expected = os.environ.get("ROSCLAW_LIMO_WORKER_PARENT_PID")
    return expected is None or (expected.isdigit() and int(expected) == os.getppid())


class MotionWatchdog:
    """Detect a sustained motion command with no odometry response."""

    def __init__(self, odom_pose_before, grace_sec=MOTION_RESPONSE_GRACE_SEC):
        self.odom_pose_before = dict(odom_pose_before)
        self.grace_sec = float(grace_sec)
        self.first_nonzero_command_at = None
        self.motion_observed = False

    def observe_command(self, message, observed_at=None):
        observed_at = _wall_now() if observed_at is None else float(observed_at)
        linear = math.hypot(message.linear.x, message.linear.y)
        angular = abs(message.angular.z)
        if (
            linear > MOTION_COMMAND_LINEAR_THRESHOLD_MPS
            or angular > MOTION_COMMAND_ANGULAR_THRESHOLD_RADPS
        ) and self.first_nonzero_command_at is None:
            self.first_nonzero_command_at = observed_at

    def observe_odometry(self, message):
        current = _pose_from_odometry(message)
        translation, rotation = _pose_delta(self.odom_pose_before, current)
        linear = math.hypot(message.twist.twist.linear.x, message.twist.twist.linear.y)
        angular = abs(message.twist.twist.angular.z)
        if (
            translation >= MIN_OBSERVED_TRANSLATION_M
            or rotation >= MIN_OBSERVED_ROTATION_RAD
            or linear > MOTION_COMMAND_LINEAR_THRESHOLD_MPS
            or angular > MOTION_COMMAND_ANGULAR_THRESHOLD_RADPS
        ):
            self.motion_observed = True

    def commanded_without_motion(self, observed_at=None):
        observed_at = _wall_now() if observed_at is None else float(observed_at)
        return (
            self.first_nonzero_command_at is not None
            and not self.motion_observed
            and observed_at - self.first_nonzero_command_at >= self.grace_sec
        )


def _finite(name, value):
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise RequestError("%s must be a number" % name)
    result = float(value)
    if math.isnan(result) or math.isinf(result):
        raise RequestError("%s must be finite" % name)
    return result


def validate_request(raw):
    if not isinstance(raw, dict):
        raise RequestError("request must be an object")
    allowed = set(
        [
            "protocol",
            "operation",
            "schema_version",
            "action_id",
            "body_id",
            "body_snapshot_hash",
            "target_pose",
            "goal_tolerance",
            "server_timeout_sec",
            "navigation_timeout_sec",
            "verification_timeout_sec",
        ]
    )
    unknown = sorted(set(raw) - allowed)
    if unknown:
        raise RequestError("unknown request fields: %s" % ", ".join(unknown))
    if raw.get("protocol") != PROTOCOL:
        raise RequestError("unsupported worker protocol")
    if raw.get("operation") != "NAVIGATE_TO_POSE":
        raise RequestError("unsupported operation")
    if raw.get("schema_version") != SCHEMA:
        raise RequestError("unsupported navigation schema")
    action_id = raw.get("action_id")
    body_hash = raw.get("body_snapshot_hash")
    if not isinstance(action_id, STRING_TYPES) or not action_id:
        raise RequestError("action_id is required")
    if not isinstance(body_hash, STRING_TYPES) or not body_hash:
        raise RequestError("body_snapshot_hash is required")
    pose = raw.get("target_pose")
    if not isinstance(pose, dict) or set(pose) != set(["frame_id", "x", "y", "yaw"]):
        raise RequestError("target_pose must contain exactly frame_id, x, y, yaw")
    if pose.get("frame_id") != "map":
        raise RequestError("target_pose frame_id must be map")
    normalized_pose = {
        "frame_id": "map",
        "x": _finite("x", pose.get("x")),
        "y": _finite("y", pose.get("y")),
        "yaw": _finite("yaw", pose.get("yaw")),
    }
    if not -math.pi <= normalized_pose["yaw"] <= math.pi:
        raise RequestError("yaw must be within [-pi, pi]")
    tolerance = raw.get("goal_tolerance")
    if not isinstance(tolerance, dict) or set(tolerance) != set(["xy_m", "yaw_rad"]):
        raise RequestError("goal_tolerance must contain exactly xy_m and yaw_rad")
    normalized_tolerance = {
        "xy_m": _finite("goal_tolerance.xy_m", tolerance.get("xy_m")),
        "yaw_rad": _finite("goal_tolerance.yaw_rad", tolerance.get("yaw_rad")),
    }
    if not 0.05 <= normalized_tolerance["xy_m"] <= 0.5:
        raise RequestError("goal_tolerance.xy_m must be within [0.05, 0.5]")
    if not 0.05 <= normalized_tolerance["yaw_rad"] <= 0.8:
        raise RequestError("goal_tolerance.yaw_rad must be within [0.05, 0.8]")
    timeouts = {}
    for name, lower, upper in (
        ("server_timeout_sec", 0.5, 10.0),
        ("navigation_timeout_sec", 5.0, 120.0),
        ("verification_timeout_sec", 0.5, 10.0),
    ):
        value = _finite(name, raw.get(name))
        if not lower <= value <= upper:
            raise RequestError("%s must be within [%s, %s]" % (name, lower, upper))
        timeouts[name] = value
    return {
        "protocol": PROTOCOL,
        "operation": "NAVIGATE_TO_POSE",
        "schema_version": SCHEMA,
        "action_id": action_id,
        "body_id": raw.get("body_id"),
        "body_snapshot_hash": body_hash,
        "target_pose": normalized_pose,
        "goal_tolerance": normalized_tolerance,
        "server_timeout_sec": timeouts["server_timeout_sec"],
        "navigation_timeout_sec": timeouts["navigation_timeout_sec"],
        "verification_timeout_sec": timeouts["verification_timeout_sec"],
    }


def _yaw_from_quaternion(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def _pose_from_amcl(message):
    return {
        "frame_id": message.header.frame_id,
        "x": message.pose.pose.position.x,
        "y": message.pose.pose.position.y,
        "yaw": _yaw_from_quaternion(message.pose.pose.orientation),
    }


def _pose_from_transform(translation, rotation):
    return {
        "frame_id": "map",
        "x": translation[0],
        "y": translation[1],
        "yaw": _yaw_from_quaternion(
            type(
                "Quaternion",
                (object,),
                {"x": rotation[0], "y": rotation[1], "z": rotation[2], "w": rotation[3]},
            )()
        ),
    }


def _pose_from_odometry(message):
    return {
        "frame_id": message.header.frame_id,
        "x": message.pose.pose.position.x,
        "y": message.pose.pose.position.y,
        "yaw": _yaw_from_quaternion(message.pose.pose.orientation),
    }


def _final_pose_evidence(map_to_base_after, amcl_after):
    """Use the stopped TF chain as final pose and retain AMCL as auxiliary evidence.

    AMCL is event-driven and its last post-dispatch message can precede the end
    of a turn. The live map->base_link TF incorporates the subsequent odometry
    delta and is the same global pose chain consumed by move_base.
    """

    observed = _pose_from_transform(map_to_base_after[0], map_to_base_after[1])
    auxiliary_amcl = _pose_from_amcl(amcl_after) if amcl_after is not None else None
    return observed, "tf_map_to_base", auxiliary_amcl


def _pose_error(observed, target):
    position_error = math.hypot(observed["x"] - target["x"], observed["y"] - target["y"])
    yaw_delta = observed["yaw"] - target["yaw"]
    yaw_error = abs(math.atan2(math.sin(yaw_delta), math.cos(yaw_delta)))
    return position_error, yaw_error


def _pose_delta(before, after):
    translation = math.hypot(after["x"] - before["x"], after["y"] - before["y"])
    yaw_delta = after["yaw"] - before["yaw"]
    rotation = abs(math.atan2(math.sin(yaw_delta), math.cos(yaw_delta)))
    return translation, rotation


def _active_goal_tolerance(rospy, requested):
    xy = rospy.get_param("/move_base/TrajectoryPlannerROS/xy_goal_tolerance", requested["xy_m"])
    yaw = rospy.get_param(
        "/move_base/TrajectoryPlannerROS/yaw_goal_tolerance", requested["yaw_rad"]
    )
    try:
        xy = float(xy)
        yaw = float(yaw)
    except (TypeError, ValueError):
        raise RequestError("active TrajectoryPlannerROS goal tolerance is malformed")
    if (
        math.isnan(xy)
        or math.isinf(xy)
        or math.isnan(yaw)
        or math.isinf(yaw)
        or xy <= 0.0
        or yaw <= 0.0
    ):
        raise RequestError("active TrajectoryPlannerROS goal tolerance is invalid")
    return {"xy_m": xy, "yaw_rad": yaw}


def _require_compatible_goal_tolerance(requested, active):
    """Reject contracts the active planner is not configured to satisfy."""

    if active["xy_m"] > requested["xy_m"] or active["yaw_rad"] > requested["yaw_rad"]:
        raise RequestError(
            "active TrajectoryPlannerROS goal tolerance exceeds approved verification tolerance"
        )


def _scan_quality(scan):
    """The fixed Limo profile expects a forward-facing laser_link."""
    try:
        ranges = scan.ranges
        if scan.header.frame_id != "laser_link" or not 2 <= len(ranges) <= 8192:
            raise ValueError
        low = _finite("range_min", scan.range_min)
        high = _finite("range_max", scan.range_max)
        start = _finite("angle_min", scan.angle_min)
        end = _finite("angle_max", scan.angle_max)
        step = _finite("angle_increment", scan.angle_increment)
        if (
            not 0 <= low < high
            or not 0 < step <= 2 * math.pi
            or not 0 < end - start <= 2 * math.pi + 0.01
            or abs((end - start) / step - (len(ranges) - 1)) > 1.01
        ):
            raise ValueError
        usable = 0
        front = None
        for i, value in enumerate(ranges):
            if isinstance(value, bool) or not isinstance(value, (int, float)):
                raise ValueError
            angle = (start + i * step + math.pi) % (2 * math.pi) - math.pi
            forward = abs(angle) <= math.pi / 6
            if value == float("inf"):
                value = high
            elif forward and (value == -float("inf") or 0 < value < low):
                raise ValueError
            if value > 0 and low <= value <= high:
                usable += 1
                if forward:
                    front = value if front is None else min(front, value)
    except (AttributeError, ValueError, TypeError, ArithmeticError, RequestError):
        raise SensorError("scan", "invalid scan geometry, frame or range")
    if usable < len(ranges) * LASER_MIN_USABLE_RATIO or front is None:
        raise SensorError("scan", "insufficient scan coverage")
    if front < FRONT_CLEARANCE_M:
        raise SensorError("scan", "insufficient scan front clearance")
    return {"frame_id": scan.header.frame_id, "usable_count": usable, "front_min_m": front}


def _preflight_observation(name, message, checked_ros_sec, max_age_sec):
    try:
        stamp = message.header.stamp
    except AttributeError:
        raise SensorError(name, "%s has no usable ROS source timestamp" % name)
    return _timestamp_observation(name, stamp, checked_ros_sec, max_age_sec)


def _timestamp_observation(name, stamp, checked_ros_sec, max_age_sec):
    try:
        source_ros_sec = _finite(name + " stamp", stamp.to_sec())
    except (AttributeError, TypeError, ValueError, RequestError):
        raise SensorError(name, "%s has no usable ROS source timestamp" % name)
    age_sec = checked_ros_sec - source_ros_sec
    if source_ros_sec <= 0 or age_sec < 0:
        raise SensorError(name, "%s timestamp is outside the current ROS clock" % name)
    if age_sec > max_age_sec:
        raise SensorError(name, "%s observation is stale (%.3f sec)" % (name, age_sec), stale=True)
    return {
        "clock_domain": "ros",
        "source_time_sec": source_ros_sec,
        "checked_time_sec": checked_ros_sec,
        "age_sec": age_sec,
    }


def _read_preflight_map_transforms(listener):
    # AMCL postdates map->odom by transform_tolerance. Use the complete
    # map->base_link chain's latest common time for both lookups.
    stamp = listener.getLatestCommonTime("map", "base_link")
    map_to_odom = listener.lookupTransform("map", "odom", stamp)
    map_to_base = listener.lookupTransform("map", "base_link", stamp)
    return map_to_odom, map_to_base, stamp


def _wait_for_preflight_map_transforms(listener, tf, rospy, freshness):
    """Bound the wait independently of ROS time. Never compose disjoint samples."""
    deadline = _wall_now() + 2.0
    while not rospy.is_shutdown() and _wall_now() < deadline:
        _require_dispatch_owner()
        freshness.require_clock()
        try:
            return _read_preflight_map_transforms(listener)
        except (tf.Exception, rospy.ROSException):
            time.sleep(0.02)
    _require_dispatch_owner()
    # A late map->odom stream may have no overlap with the worker's new
    # odom->base_link buffer. Inspect that edge only to explain a refusal.
    try:
        stamp = listener.getLatestCommonTime("map", "odom")
        _timestamp_observation(
            "preflight map transform", stamp, freshness.require_clock(), MAP_TRANSFORM_MAX_AGE_SEC
        )
    except (tf.Exception, rospy.ROSException):
        pass
    raise SensorError("map_transform", "map transform is unavailable")


def _navigation_source_observations(odometry, scan, transform_stamp, checked_ros_sec):
    return {
        "odometry": _preflight_observation(
            "odometry", odometry, checked_ros_sec, ODOMETRY_MAX_AGE_SEC
        ),
        "scan": _preflight_observation("scan", scan, checked_ros_sec, SCAN_MAX_AGE_SEC),
        "map_transform": _timestamp_observation(
            "preflight map transform",
            transform_stamp,
            checked_ros_sec,
            MAP_TRANSFORM_MAX_AGE_SEC,
        ),
    }


class NavigationFreshness:
    """Keep source timestamps and local progress separate for one ROS clock epoch."""

    max_ages = {
        "odometry": ODOMETRY_MAX_AGE_SEC,
        "scan": SCAN_MAX_AGE_SEC,
        "map transform": MAP_TRANSFORM_MAX_AGE_SEC,
    }

    def __init__(self, rospy):
        self.rospy = rospy
        self.lock = threading.Lock()
        self.ros_at_progress = None
        self.elapsed_at_progress = None
        self.clock_error = None
        self.source_error = None
        self.sources = {}
        self.require_clock()

    def _clock(self, elapsed):
        if self.clock_error is not None:
            raise RequestError(self.clock_error)
        try:
            now = _finite("ROS clock", self.rospy.Time.now().to_sec())
            if now <= 0:
                raise RequestError("ROS clock has no positive time")
            if self.ros_at_progress is not None:
                advanced = now - self.ros_at_progress
                waited = elapsed - self.elapsed_at_progress
                if advanced < 0:
                    raise RequestError(
                        "ROS clock moved backwards during navigation (%.3f to %.3f)"
                        % (self.ros_at_progress, now)
                    )
                if advanced > waited + ROS_CLOCK_FORWARD_SKEW_SEC:
                    raise RequestError(
                        "ROS clock jumped forwards during navigation (%.3f ROS sec in %.3f elapsed sec)"
                        % (advanced, waited)
                    )
                if advanced == 0 and waited >= ROS_CLOCK_STALL_SEC:
                    raise RequestError(
                        "ROS clock stopped advancing during navigation (%.3f elapsed sec)" % waited
                    )
            if now != self.ros_at_progress:
                self.ros_at_progress = now
                self.elapsed_at_progress = elapsed
            return now
        except RequestError as exc:
            self.clock_error = str(exc)
            raise

    def require_clock(self):
        with self.lock:
            return self._clock(_wall_now())

    def seed(self, observations):
        with self.lock:
            elapsed = _wall_now()
            self.sources = {
                name: (observations[name.replace(" ", "_")]["source_time_sec"], elapsed)
                for name in self.max_ages
            }

    def _check_progress(self, name, elapsed):
        if elapsed - self.sources[name][1] >= SOURCE_PROGRESS_SEC:
            raise SensorError(
                name,
                "active %s did not advance within %.1f sec" % (name, SOURCE_PROGRESS_SEC),
                stale=True,
            )

    def _record(self, source, stamp, elapsed, monitor=True):
        previous = self.sources.get(source)
        if previous is not None and stamp <= previous[0]:
            return False
        if previous is not None and monitor:
            # A late arrival between two renewal checks must not erase a stall.
            self._check_progress(source, elapsed)
        self.sources[source] = (stamp, elapsed)
        return True

    def observe(self, source, message):
        with self.lock:
            if self.source_error is not None:
                return False
            try:
                elapsed = _wall_now()
                now = self._clock(elapsed)
                observation = _preflight_observation(
                    "active " + source, message, now, self.max_ages[source]
                )
                if source == "scan":
                    _scan_quality(message)
                return self._record(source, observation["source_time_sec"], elapsed)
            except RequestError as exc:
                # A later good callback cannot erase an out-of-window sample
                # before the next controller-lease check.
                self.source_error = exc
                return False

    def await_progress(self, read_transform_stamp, initial):
        while not self.rospy.is_shutdown():
            _require_dispatch_owner()
            self.require_sources(read_transform_stamp)
            with self.lock:
                if all(
                    self.sources[name][0] > initial[name.replace(" ", "_")]["source_time_sec"]
                    for name in self.max_ages
                ):
                    return
            time.sleep(0.02)
        raise RequestError("ROS shut down before navigation dispatch")

    def require_sources(self, read_transform_stamp, after_stop=False):
        self.require_clock()
        try:
            stamp = read_transform_stamp()
        except Exception as exc:
            raise RequestError("active map transform is unavailable: %s" % exc)
        with self.lock:
            elapsed = _wall_now()
            now = self._clock(elapsed)
            if self.source_error is not None:
                raise self.source_error
            transform = _timestamp_observation(
                "active map transform", stamp, now, MAP_TRANSFORM_MAX_AGE_SEC
            )
            previous_transform = self.sources.get("map transform")
            if (
                previous_transform is not None
                and transform["source_time_sec"] < previous_transform[0]
            ):
                raise RequestError("active map transform timestamp moved backwards")
            # After controller.stop(), TF is sampled again at the verified stopped
            # odometry timestamp. The lease polling loop no longer runs there.
            self._record("map transform", transform["source_time_sec"], elapsed, not after_stop)
            for name, max_age in self.max_ages.items():
                source = self.sources.get(name)
                if source is None:
                    raise RequestError("active %s is unavailable" % name)
                self._check_progress(name, elapsed)
                age = now - source[0]
                if not 0 <= age <= max_age:
                    raise RequestError(
                        "active %s ROS age is outside bounds (%.3f sec)" % (name, age)
                    )


def _final_map_transform(rospy, listener, dispatched_ros_sec, stopped_ros_sec, deadline):
    """A transform from mid-trajectory can be young enough to pass an age check."""
    while _wall_now() < deadline:
        if _CANCEL_REQUESTED or not _owner_is_alive():
            raise RequestError("navigation interrupted during final pose verification")
        stamp = listener.getLatestCommonTime("map", "base_link")
        observed = _timestamp_observation(
            "final map transform", stamp, rospy.Time.now().to_sec(), MAP_TRANSFORM_MAX_AGE_SEC
        )
        if observed["source_time_sec"] <= dispatched_ros_sec:
            raise RequestError("final map transform predates navigation dispatch")
        if observed["source_time_sec"] >= stopped_ros_sec:
            return listener.lookupTransform("map", "base_link", stamp), observed
        remaining = deadline - _wall_now()
        if remaining <= 0 or rospy.is_shutdown():
            break
        time.sleep(min(0.02, remaining))
    raise RequestError("final map transform did not catch up to stopped odometry")


def _require_dispatch_owner():
    if not _owner_is_alive():
        raise RequestError("navigation worker lost its daemon owner before move_base dispatch")
    if _CANCEL_REQUESTED:
        raise RequestError("navigation worker interrupted before move_base dispatch")


def _dispatch_channel():
    expected_parent = os.environ.get("ROSCLAW_LIMO_WORKER_PARENT_PID", "")
    fd = os.environ.get("ROSCLAW_LIMO_DISPATCH_FD", "")
    generation = os.environ.get("ROSCLAW_LIMO_DISPATCH_GENERATION", "")
    if (
        not expected_parent.isdigit()
        or len(expected_parent) > 16
        or int(expected_parent) != os.getppid()
        or not fd.isdigit()
        or len(fd) > 8
        or int(fd) < 3
        or not re.match(r"^[A-Za-z0-9_.:-]{1,128}\Z", generation)
    ):
        raise RequestError("navigation worker requires an inherited dispatch channel")
    try:
        if not stat.S_ISSOCK(os.fstat(int(fd)).st_mode):
            raise RequestError("navigation dispatch channel is not a socket")
        fcntl.fcntl(int(fd), fcntl.F_SETFD, fcntl.FD_CLOEXEC)
        channel = socket.fromfd(int(fd), socket.AF_UNIX, socket.SOCK_STREAM)
        try:
            if channel.getsockopt(socket.SOL_SOCKET, socket.SO_TYPE) != socket.SOCK_STREAM:
                raise RequestError("navigation dispatch channel must be a stream")
            if not isinstance(channel.getsockname(), SOCKET_NAME_TYPES):
                raise RequestError("navigation dispatch channel must be local")
            channel.getpeername()
        except Exception:
            channel.close()
            raise
    except (OSError, socket.error):
        raise RequestError("navigation dispatch channel is unavailable")
    return channel, generation


def _without_duplicate_keys(pairs):
    result = dict(pairs)
    if len(result) != len(pairs):
        raise ValueError("duplicate dispatch fields")
    return result


def _request_dispatch_commit(channel, generation, action_id, goal_id, monotonic_now):
    identity = {
        "protocol": DISPATCH_PROTOCOL,
        "action_id": action_id,
        "ros_goal_id": goal_id,
        "daemon_generation": generation,
    }
    request = dict(identity, type="prepare")
    frame = json.dumps(request, sort_keys=True, separators=(",", ":")).encode("utf-8") + b"\n"
    if len(frame) > DISPATCH_MAX_BYTES:
        raise RequestError("navigation dispatch prepare is oversized")
    deadline = monotonic_now() + DISPATCH_WAIT_SEC
    try:
        channel.settimeout(DISPATCH_WAIT_SEC)
        channel.sendall(frame)
        response = b""
        while b"\n" not in response:
            _require_dispatch_owner()
            remaining = deadline - monotonic_now()
            if remaining <= 0:
                raise RequestError("navigation dispatch commit timed out")
            try:
                readable, _, _ = select.select([channel], [], [], min(remaining, 0.05))
            except select.error as exc:
                if exc.args and exc.args[0] == errno.EINTR:
                    continue  # Python 2 reports delivered signals as interrupted syscalls.
                raise
            if not readable:
                continue
            chunk = channel.recv(DISPATCH_MAX_BYTES + 1 - len(response))
            if not chunk:
                raise RequestError("navigation dispatch channel closed before commit")
            response += chunk
            if len(response) > DISPATCH_MAX_BYTES:
                raise RequestError("navigation dispatch reply is oversized")
    except socket.timeout:  # noqa: UP041 - Python 2 uses socket.timeout.
        raise RequestError("navigation dispatch commit timed out")
    except (OSError, select.error, socket.error):
        raise RequestError("navigation dispatch channel failed before commit")
    if not response.endswith(b"\n") or response.count(b"\n") != 1:
        raise RequestError("navigation dispatch reply contains multiple frames")
    try:
        reply = json.loads(response.decode("utf-8"), object_pairs_hook=_without_duplicate_keys)
    except ValueError:
        raise RequestError("navigation dispatch reply is malformed")
    if not isinstance(reply, dict):
        raise RequestError("navigation dispatch reply is malformed")
    if reply == dict(identity, type="reject"):
        raise RequestError("navigation dispatch was rejected by daemon")
    expiry = _finite("dispatch commit expiry", reply.pop("expires_monotonic", None))
    if reply != dict(identity, type="commit"):
        raise RequestError("navigation dispatch commit identity mismatch")
    now = monotonic_now()
    if not now < expiry <= now + DISPATCH_MAX_GRANT_SEC or now >= deadline:
        raise RequestError("navigation dispatch commit is expired or unbounded")
    return expiry


def _dispatch_goal(server, goal, action_id=None, check_freshness=None):
    from limo_controller_lease import monotonic_now

    channel, generation, record_path = _check_dispatch_config()
    with closing(channel):
        _dispatch_prepared_goal(
            server,
            goal,
            action_id,
            record_path,
            channel,
            generation,
            monotonic_now,
            check_freshness,
        )


def _check_dispatch_config():
    """Validate daemon-owned settings before initializing ROS or preparing a goal."""
    _require_dispatch_owner()
    record_path = os.environ.get("ROSCLAW_LIMO_GOAL_RECORD")
    if not record_path:
        raise RequestError("navigation worker requires a durable goal journal")
    channel, generation = _dispatch_channel()
    return channel, generation, record_path


def _dispatch_prepared_goal(
    server, goal, action_id, record_path, channel, generation, monotonic_now, check_freshness
):
    manager = server.action_client.manager
    publish_goal = manager.send_goal_fn
    prepared = []
    publishing = []

    def record_goal_and_publish(message):
        if prepared:
            raise RequestError("navigation permits one ROS goal per worker")
        goal_id = message.goal_id.id
        if (
            not isinstance(action_id, STRING_TYPES)
            or not 0 < len(action_id) <= 256
            or not isinstance(goal_id, STRING_TYPES)
            or not 0 < len(goal_id) <= 200
            or any(not 33 <= ord(value) <= 126 for value in goal_id)
        ):
            raise RequestError("navigation dispatch identity is invalid")
        prepared.append(goal_id)
        record = json.dumps({"action_id": action_id, "ros_goal_id": goal_id})
        descriptor = os.open(
            record_path, os.O_WRONLY | os.O_CREAT | os.O_EXCL | os.O_NOFOLLOW, 0o600
        )
        with os.fdopen(descriptor, "w") as record_file:
            record_file.write(record)
            record_file.flush()
            os.fsync(record_file.fileno())
        directory = os.open(os.path.dirname(record_path) or ".", os.O_RDONLY | os.O_DIRECTORY)
        try:
            os.fsync(directory)
        finally:
            os.close(directory)
        try:
            _require_dispatch_owner()
            expiry = _request_dispatch_commit(
                channel, generation, action_id, goal_id, monotonic_now
            )
            if check_freshness is not None:
                check_freshness()
            _require_dispatch_owner()
            if monotonic_now() >= expiry:
                raise RequestError("navigation dispatch commit expired during final preflight")
        except RequestError as exc:
            raise PreDispatchError(str(exc), goal_id)
        publishing.append(goal_id)
        publish_goal(message)

    manager.register_send_goal_fn(record_goal_and_publish)
    try:
        server.send_goal(goal)
        if not publishing:
            raise RequestError("actionlib returned without invoking the navigation publisher")
    except Exception as exc:
        if publishing:
            # A publisher error after commit cannot prove the goal was absent.
            # The daemon must reconcile the original durable goal ID.
            raise NavigationError(
                str(exc),
                {
                    "ros_goal_id": publishing[0],
                    "dispatch_uncertain": True,
                    "physical_stop_observed": False,
                },
            )
        raise
    finally:
        manager.register_send_goal_fn(publish_goal)


def _wait_for_navigation_result(
    rospy, server, timeout_sec, watchdog, controller=None, gate=None, freshness=None, listener=None
):
    """Poll the action client so process signals and motion faults remain observable."""

    deadline = _wall_now() + timeout_sec
    while not rospy.is_shutdown() and _wall_now() < deadline:
        if _CANCEL_REQUESTED or not _owner_is_alive():
            return "interrupted"
        if freshness is not None:
            freshness.require_sources(lambda: listener.getLatestCommonTime("map", "base_link"))
        if watchdog.commanded_without_motion():
            return "no_motion"
        state = server.get_state()
        if state in GOAL_TERMINAL_STATES and server.get_result() is not None:
            return "finished"
        if state == GOAL_LOST:
            return "lost"
        if controller is not None:
            if gate.available_epoch() != controller.boot_id:
                return "controller_unavailable"
            # SimpleActionClient.get_state() also calls PREEMPTING "ACTIVE".
            if not controller.advance(server.gh.get_goal_status(), _ros_goal_id(server)):
                return "interrupted"
        time.sleep(RESULT_POLL_SEC)
    if _CANCEL_REQUESTED or not _owner_is_alive() or rospy.is_shutdown():
        return "interrupted"
    return "timeout"


def _ros_goal_id(server):
    # Melodic SimpleActionClient retains the same handle used by cancel_goal().
    return server.gh.comm_state_machine.action_goal.goal_id.id


def _post_terminal_stopped_odometry(
    rospy, odometry_type, deadline, terminal_ros_sec, freshness=None
):
    last_source_sec = terminal_ros_sec
    first_stopped = None
    while not rospy.is_shutdown():
        remaining = deadline - _wall_now()
        if remaining <= 0:
            return None, None
        if freshness is not None:
            try:
                freshness.require_clock()
            except RequestError:
                return None, None
        try:
            message = rospy.wait_for_message("/odom", odometry_type, timeout=remaining)
        except rospy.ROSException:
            return None, None
        try:
            checked_ros_sec = (
                freshness.require_clock() if freshness is not None else rospy.Time.now().to_sec()
            )
            observation = _preflight_observation(
                "odometry", message, checked_ros_sec, ODOMETRY_MAX_AGE_SEC
            )
        except RequestError:
            continue
        source_sec = observation["source_time_sec"]
        if source_sec <= last_source_sec:
            continue
        last_source_sec = source_sec
        linear = math.hypot(message.twist.twist.linear.x, message.twist.twist.linear.y)
        angular = abs(message.twist.twist.angular.z)
        stopped = linear <= 0.03 and angular <= 0.08
        if stopped and first_stopped is not None:
            observation["linear_speed_mps"] = linear
            observation["angular_speed_radps"] = angular
            observation["terminal_ros_time_sec"] = terminal_ros_sec
            observation["first_stopped_source_time_sec"] = first_stopped
            return message, observation
        first_stopped = source_sec if stopped else None
    return None, None


def _cancel_goal_and_confirm_stop(rospy, server, odometry_type, timeout_sec, freshness=None):
    """Record the exact goal's cancel result and post-terminal odometry separately."""

    deadline = _wall_now() + min(timeout_sec, STOP_VERIFICATION_MAX_SEC)
    evidence = {
        "ros_goal_id": None,
        "cancel_requested": False,
        "ros_goal_terminal_state": None,
        "ros_goal_cancel_confirmed": False,
        "stopped_odometry": None,
        "physical_stop_observed": False,
    }
    try:
        evidence["ros_goal_id"] = _ros_goal_id(server)
    except AttributeError:
        evidence["ros_goal_id"] = None
    try:
        server.cancel_goal()
    except Exception as exc:
        evidence["cancel_error"] = str(exc)
        return evidence
    evidence["cancel_requested"] = True
    while not rospy.is_shutdown() and _wall_now() < deadline:
        state = server.get_state()
        if state in GOAL_TERMINAL_STATES and server.get_result() is not None:
            evidence["ros_goal_terminal_state"] = int(state)
            evidence["ros_goal_cancel_confirmed"] = (
                bool(evidence["ros_goal_id"]) and state in GOAL_CANCELLED_STATES
            )
            _, evidence["stopped_odometry"] = _post_terminal_stopped_odometry(
                rospy, odometry_type, deadline, rospy.Time.now().to_sec(), freshness=freshness
            )
            break
        if state == GOAL_LOST:
            break
        time.sleep(RESULT_POLL_SEC)
    return evidence


def _recover_owned_goal(record):
    """Request cancellation of one recorded goal after its original worker exited."""
    goal_id = record.get("ros_goal_id") if isinstance(record, dict) else None
    action_id = record.get("action_id") if isinstance(record, dict) else None
    if not (
        isinstance(goal_id, STRING_TYPES)
        and 0 < len(goal_id) <= 200
        and all(33 <= ord(character) < 127 for character in goal_id)
        and isinstance(action_id, STRING_TYPES)
        and action_id
    ):
        raise RequestError("recovery requires one exact recorded navigation goal")

    import actionlib
    import rospy
    from actionlib_msgs.msg import GoalID, GoalStatusArray
    from limo_controller_lease import PLANNER_NODE
    from move_base_msgs.msg import MoveBaseAction
    from nav_msgs.msg import Odometry

    rospy.init_node("rosclaw_limo_navigation_recovery", anonymous=True)
    client = actionlib.ActionClient("/move_base", MoveBaseAction)
    observed = {}

    def observe_status(message):
        if (getattr(message, "_connection_header", None) or {}).get("callerid") != PLANNER_NODE:
            return
        for status in message.status_list:
            if status.goal_id.id == goal_id:
                observed["state"] = int(status.status)
                break

    listener = rospy.Subscriber("/move_base/status", GoalStatusArray, observe_status, queue_size=1)
    evidence = {
        "action_id": action_id,
        "ros_goal_id": goal_id,
        "cancel_requested": False,
        "ros_goal_terminal_state": None,
        "ros_goal_cancel_confirmed": False,
        "stopped_odometry": None,
        "physical_stop_observed": False,
    }
    deadline = _wall_now() + STOP_VERIFICATION_MAX_SEC
    try:
        while not rospy.is_shutdown() and _wall_now() < deadline:
            # A recorder can connect first. Use the same per-caller transport
            # check as Melodic actionlib, bounded by elapsed time even if /clock stalls.
            if client.pub_cancel.impl.has_connection(PLANNER_NODE):
                client.pub_cancel.publish(GoalID(stamp=rospy.Time(0), id=goal_id))
                evidence["cancel_requested"] = True
                break
            time.sleep(RESULT_POLL_SEC)
        while evidence["cancel_requested"] and not rospy.is_shutdown() and _wall_now() < deadline:
            state = observed.get("state")
            if state in GOAL_TERMINAL_STATES:
                evidence["ros_goal_terminal_state"] = state
                evidence["ros_goal_cancel_confirmed"] = state in GOAL_CANCELLED_STATES
                _, evidence["stopped_odometry"] = _post_terminal_stopped_odometry(
                    rospy, Odometry, deadline, rospy.Time.now().to_sec()
                )
                break
            time.sleep(RESULT_POLL_SEC)
        return evidence
    finally:
        listener.unregister()


def _amcl_is_post_dispatch(message, received_wall_time, dispatched_wall_time, dispatched_ros_sec):
    if message is None or received_wall_time is None or received_wall_time < dispatched_wall_time:
        return False
    try:
        stamp_sec = float(message.header.stamp.to_sec())
    except (AttributeError, TypeError, ValueError):
        return False
    return stamp_sec >= dispatched_ros_sec


def _wait_for_post_dispatch_amcl(
    rospy, state, dispatched_wall_time, dispatched_ros_sec, timeout_sec
):
    deadline = _wall_now() + timeout_sec
    while not rospy.is_shutdown() and _wall_now() < deadline:
        message = state.get("message")
        received_wall_time = state.get("received_wall_time")
        if _amcl_is_post_dispatch(
            message,
            received_wall_time,
            dispatched_wall_time,
            dispatched_ros_sec,
        ):
            return message
        time.sleep(0.02)
    return None


def _run_ros(request):
    dispatch_channel, _, _ = _check_dispatch_config()
    dispatch_channel.close()
    import actionlib
    import rosgraph
    import rospy
    import tf
    from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
    from limo_base.msg import LimoStatus
    from limo_controller_lease import (
        GATE_STATUS,
        LEASE_PATH,
        NAVIGATION_COMMAND,
        ControllerLease,
        GateStatus,
        correct_graph,
    )
    from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import LaserScan
    from std_msgs.msg import String

    rospy.init_node("rosclaw_limo_navigation_worker", anonymous=True, disable_signals=True)
    server = actionlib.SimpleActionClient("/move_base", MoveBaseAction)
    amcl_subscriber = None
    command_subscriber = None
    gate_subscriber = None
    odom_subscriber = None
    scan_subscriber = None
    goal_dispatched = False
    goal_terminal = False
    goal_id = None
    terminal_state = None
    stopped_odometry = None
    stop_evidence = None
    try:
        if not server.wait_for_server(rospy.Duration(request["server_timeout_sec"])):
            raise RequestError("/move_base action server unavailable")

        gate = GateStatus()
        gate_subscriber = rospy.Subscriber(
            GATE_STATUS, String, gate.observe, queue_size=1, tcp_nodelay=True
        )
        amcl_state = {"message": None, "received_wall_time": None}

        def capture_amcl(message):
            amcl_state["message"] = message
            amcl_state["received_wall_time"] = time.time()

        amcl_subscriber = rospy.Subscriber(
            "/amcl_pose", PoseWithCovarianceStamped, capture_amcl, queue_size=1
        )
        preflight_started = time.time()
        freshness = NavigationFreshness(rospy)
        preflight_ros_started = freshness.require_clock()

        def sample(sensor, topic, message_type):
            try:
                return rospy.wait_for_message(topic, message_type, timeout=2.0)
            except rospy.ROSException:
                raise SensorError(sensor, "%s is unavailable" % sensor)

        scan = sample("scan", "/scan", LaserScan)
        odom_before = sample("odometry", "/odom", Odometry)
        status = sample("chassis", "/limo_status", LimoStatus)
        error_code = int(getattr(status, "error_code", -1))
        if error_code != 0:
            raise SensorError("chassis", "LIMO chassis reports non-zero error_code")
        scan_quality = _scan_quality(scan)

        listener = tf.TransformListener()
        map_to_odom, map_to_base_before, transform_stamp = _wait_for_preflight_map_transforms(
            listener, tf, rospy, freshness
        )

        pose = request["target_pose"]
        map_pose_before = _pose_from_transform(map_to_base_before[0], map_to_base_before[1])
        odom_pose_before = _pose_from_odometry(odom_before)
        initial_position_error, initial_yaw_error = _pose_error(map_pose_before, pose)
        active_tolerance = _active_goal_tolerance(rospy, request["goal_tolerance"])
        requested_tolerance = request["goal_tolerance"]
        _require_compatible_goal_tolerance(requested_tolerance, active_tolerance)
        goal_already_satisfied = (
            initial_position_error <= active_tolerance["xy_m"]
            and initial_yaw_error <= active_tolerance["yaw_rad"]
        )
        requested_goal_satisfied = (
            initial_position_error <= requested_tolerance["xy_m"]
            and initial_yaw_error <= requested_tolerance["yaw_rad"]
        )
        if goal_already_satisfied and not requested_goal_satisfied:
            raise RequestError(
                "goal is inside active planner tolerance but outside approved verification tolerance"
            )
        goal = MoveBaseGoal()
        goal.target_pose.header.stamp = rospy.Time.now()
        goal.target_pose.header.frame_id = "map"
        goal.target_pose.pose.position.x = pose["x"]
        goal.target_pose.pose.position.y = pose["y"]
        goal.target_pose.pose.orientation.z = math.sin(pose["yaw"] / 2.0)
        goal.target_pose.pose.orientation.w = math.cos(pose["yaw"] / 2.0)
        watchdog = MotionWatchdog(odom_pose_before)
        command_subscriber = rospy.Subscriber(
            NAVIGATION_COMMAND, Twist, watchdog.observe_command, queue_size=1
        )
        amcl_observed_before_dispatch = amcl_state.get("message") is not None
        graph = rosgraph.Master(rospy.get_name()).getSystemState()
        boot_id = gate.available_epoch()
        if boot_id is None or not correct_graph(graph, observer=rospy.get_name()):
            raise RequestError("LIMO controller navigation gate or command routing is unavailable")
        controller = ControllerLease(LEASE_PATH, boot_id)
        dispatched_ros_sec = freshness.require_clock()
        if dispatched_ros_sec <= preflight_ros_started:
            raise RequestError("ROS clock did not advance during navigation preflight")
        source_observations = _navigation_source_observations(
            odom_before, scan, transform_stamp, dispatched_ros_sec
        )
        freshness.seed(source_observations)

        def capture_odometry(message):
            if freshness.observe("odometry", message):
                watchdog.observe_odometry(message)

        def capture_scan(message):
            freshness.observe("scan", message)

        odom_subscriber = rospy.Subscriber("/odom", Odometry, capture_odometry, queue_size=1)
        scan_subscriber = rospy.Subscriber("/scan", LaserScan, capture_scan, queue_size=1)
        freshness.await_progress(
            lambda: listener.getLatestCommonTime("map", "base_link"), source_observations
        )
        dispatch_times = {}

        def require_current_preflight():
            freshness.require_sources(lambda: listener.getLatestCommonTime("map", "base_link"))
            if gate.available_epoch() != boot_id or controller._fresh_supervision() is None:
                raise RequestError("controller epoch or daemon supervision changed before dispatch")
            dispatch_times["ros"] = freshness.require_clock()
            dispatch_times["wall"] = time.time()

        _dispatch_goal(
            server, goal, action_id=request["action_id"], check_freshness=require_current_preflight
        )
        dispatched_wall = dispatch_times["wall"]
        dispatched_ros_sec = dispatch_times["ros"]
        goal_dispatched = True
        goal_id = _ros_goal_id(server)
        try:
            outcome = _wait_for_navigation_result(
                rospy,
                server,
                request["navigation_timeout_sec"],
                watchdog,
                controller,
                gate,
                freshness,
                listener,
            )
        finally:
            controller.stop()
        if outcome != "finished":
            stop_evidence = _cancel_goal_and_confirm_stop(
                rospy, server, Odometry, request["verification_timeout_sec"], freshness=freshness
            )
            if outcome == "no_motion":
                raise RequestError(
                    "LIMO motion command remained non-zero for %.1f sec without odometry response"
                    % MOTION_RESPONSE_GRACE_SEC
                )
            if outcome == "interrupted":
                raise RequestError("navigation worker interrupted")
            if outcome == "lost":
                raise RequestError("move_base result lost")
            if outcome == "controller_unavailable":
                raise RequestError("LIMO controller navigation gate became unavailable")
            raise RequestError("move_base timed out")
        goal_terminal = True
        terminal_state = int(server.get_state())
        terminal_text = str(server.get_goal_status_text())
        if terminal_state != 3:
            raise RequestError("move_base finished without SUCCEEDED: %s" % terminal_text)

        verification_deadline = _wall_now() + request["verification_timeout_sec"]
        odom_after, stopped_odometry = _post_terminal_stopped_odometry(
            rospy,
            Odometry,
            verification_deadline,
            freshness.require_clock(),
            freshness=freshness,
        )
        if stopped_odometry is None:
            raise RequestError("base did not report fresh stopped odometry after goal completion")
        amcl_after = _wait_for_post_dispatch_amcl(
            rospy,
            amcl_state,
            dispatched_wall,
            dispatched_ros_sec,
            min(0.5, verification_deadline - _wall_now()),
        )
        map_to_base_after, final_transform_evidence = _final_map_transform(
            rospy,
            listener,
            dispatched_ros_sec,
            stopped_odometry["source_time_sec"],
            min(verification_deadline, _wall_now() + ODOMETRY_MAX_AGE_SEC),
        )
        freshness.require_sources(
            lambda: listener.getLatestCommonTime("map", "base_link"), after_stop=True
        )
        observed, observed_source, auxiliary_amcl = _final_pose_evidence(
            map_to_base_after, amcl_after
        )
        position_error, yaw_error = _pose_error(observed, pose)
        map_translation, map_rotation = _pose_delta(
            map_pose_before, _pose_from_transform(map_to_base_after[0], map_to_base_after[1])
        )
        odom_translation, odom_rotation = _pose_delta(
            odom_pose_before, _pose_from_odometry(odom_after)
        )
        motion_observed = (
            odom_translation >= MIN_OBSERVED_TRANSLATION_M
            or odom_rotation >= MIN_OBSERVED_ROTATION_RAD
        )
        movement_expected = not goal_already_satisfied
        tolerance = request["goal_tolerance"]
        if observed["frame_id"] != "map":
            raise RequestError("post-navigation final pose is not in map frame")
        if position_error > tolerance["xy_m"] or yaw_error > tolerance["yaw_rad"]:
            raise RequestError("post-navigation final pose is outside requested tolerance")
        return {
            "protocol": PROTOCOL,
            "ok": True,
            "accepted": True,
            "action_id": request["action_id"],
            "operation": request["operation"],
            "action_server": "/move_base",
            "ros_goal_id": goal_id,
            "terminal_state": terminal_state,
            "terminal_text": terminal_text,
            "preflight_started_wall_time": preflight_started,
            "dispatched_wall_time": dispatched_wall,
            "dispatched_ros_time_sec": dispatched_ros_sec,
            "completed_wall_time": time.time(),
            "preflight": {
                "source_observations": source_observations,
                "amcl_pose_observed_before_dispatch": amcl_observed_before_dispatch,
                "odom_frame_id": odom_before.header.frame_id,
                "lidar_range_count": len(scan.ranges),
                "lidar_quality": scan_quality,
                "chassis_error_code": error_code,
                "map_to_odom": {
                    "translation": list(map_to_odom[0]),
                    "rotation": list(map_to_odom[1]),
                },
                "map_to_base": {
                    "translation": list(map_to_base_before[0]),
                    "rotation": list(map_to_base_before[1]),
                },
                "initial_goal_error": {
                    "position_m": initial_position_error,
                    "yaw_rad": initial_yaw_error,
                },
                "active_goal_tolerance": active_tolerance,
                "goal_already_satisfied": goal_already_satisfied,
                "requested_goal_satisfied": requested_goal_satisfied,
            },
            "observed_final_pose": observed,
            "observed_final_pose_source": observed_source,
            "amcl_pose_observed_after_dispatch": amcl_after is not None,
            "post_dispatch_amcl_pose": auxiliary_amcl,
            "position_error_m": position_error,
            "yaw_error_rad": yaw_error,
            "stopped_odometry": stopped_odometry,
            "final_transform_observation": final_transform_evidence,
            "map_to_base_after": {
                "translation": list(map_to_base_after[0]),
                "rotation": list(map_to_base_after[1]),
            },
            "motion_evidence": {
                "movement_expected": movement_expected,
                "motion_observed": motion_observed,
                "odom_translation_m": odom_translation,
                "odom_rotation_rad": odom_rotation,
                "map_translation_m": map_translation,
                "map_rotation_rad": map_rotation,
                "translation_threshold_m": MIN_OBSERVED_TRANSLATION_M,
                "rotation_threshold_rad": MIN_OBSERVED_ROTATION_RAD,
                "physical_motion_independently_observed": False,
            },
        }
    except Exception as exc:
        if not goal_dispatched:
            raise
        if goal_terminal:
            stop_evidence = {
                "ros_goal_id": goal_id,
                "cancel_requested": False,
                "ros_goal_terminal_state": terminal_state,
                "ros_goal_cancel_confirmed": False,
                "stopped_odometry": stopped_odometry,
                "physical_stop_observed": False,
            }
        if stop_evidence is None and not goal_terminal:
            try:
                stop_evidence = _cancel_goal_and_confirm_stop(
                    rospy,
                    server,
                    Odometry,
                    request["verification_timeout_sec"],
                    freshness=freshness,
                )
            except Exception as stop_exc:
                stop_evidence = {"cancel_error": str(stop_exc), "physical_stop_observed": False}
        raise NavigationError(str(exc), stop_evidence)
    finally:
        for subscriber in (
            odom_subscriber,
            scan_subscriber,
            command_subscriber,
            amcl_subscriber,
            gate_subscriber,
        ):
            if subscriber is not None:
                subscriber.unregister()


def main():
    raw_bytes = sys.stdin.read(MAX_REQUEST_BYTES + 1)
    if len(raw_bytes) > MAX_REQUEST_BYTES:
        raise RequestError("request exceeds byte limit")
    if sys.argv[1:] == ["--recover-goal"]:
        return {
            "protocol": PROTOCOL,
            "ok": True,
            "recovered_stop": _recover_owned_goal(json.loads(raw_bytes)),
        }
    request = validate_request(json.loads(raw_bytes))
    if os.environ.get("ROSCLAW_LIMO_VALIDATE_ONLY") == "1":
        return {"protocol": PROTOCOL, "ok": True, "validated_request": request}
    try:
        return _run_ros(request)
    except NavigationError as exc:
        return {
            "protocol": PROTOCOL,
            "ok": False,
            "accepted": True,
            "action_id": request["action_id"],
            "operation": request["operation"],
            "error_code": "LIMO_NAVIGATION_WORKER_FAILED",
            "error": str(exc),
            "stop_evidence": exc.stop_evidence,
        }
    except (RequestError, OSError, RuntimeError) as exc:
        result = {
            "protocol": PROTOCOL,
            "ok": False,
            "accepted": False,
            "dispatch_phase": "PRE_DISPATCH",
            "action_id": request["action_id"],
            "ros_goal_id": exc.goal_id if isinstance(exc, PreDispatchError) else None,
            "operation": request["operation"],
            "error_code": "LIMO_NAVIGATION_WORKER_FAILED",
            "error": str(exc),
        }
        if isinstance(exc, SensorError):
            result.update(sensor=exc.sensor, error_code=exc.code)
        return result


if __name__ == "__main__":
    signal.signal(signal.SIGTERM, _request_cancel)
    signal.signal(signal.SIGINT, _request_cancel)
    try:
        result = main()
        print(json.dumps(result, sort_keys=True, separators=(",", ":")))
        if result.get("ok") is not True:
            sys.exit(1)
    except Exception as exc:
        print(
            json.dumps(
                {
                    "protocol": PROTOCOL,
                    "ok": False,
                    "error_code": "LIMO_NAVIGATION_WORKER_FAILED",
                    "error": str(exc),
                },
                sort_keys=True,
                separators=(",", ":"),
            )
        )
        sys.exit(1)
