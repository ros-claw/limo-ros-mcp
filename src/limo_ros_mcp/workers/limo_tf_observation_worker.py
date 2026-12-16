#!/usr/bin/env python2
# mypy: ignore-errors
"""Read the LIMO map-to-base pose at its source stamp through ROS Melodic."""

import ctypes
import json
import math
import os
import sys
import time

PROTOCOL = "rosclaw.limo.robot-pose-worker.v2"
PARENT_FRAME = "map"
CHILD_FRAME = "base_link"
NANOSECONDS = 1000000000
MAX_REQUEST_BYTES = 1024
POLL_SEC = 0.02
LINUX_CLOCK_MONOTONIC = 1

try:
    INTEGER_TYPES = (int, long)  # noqa: F821
except NameError:
    INTEGER_TYPES = (int,)
NUMBER_TYPES = INTEGER_TYPES + (float,)


class ObservationError(Exception):
    pass


def _unique_fields(pairs):
    fields = dict(pairs)
    if len(fields) != len(pairs):
        raise ValueError("duplicate JSON member")
    return fields


def _read_timeout(stream):
    payload = stream.read(MAX_REQUEST_BYTES + 1)
    if len(payload) > MAX_REQUEST_BYTES:
        raise ObservationError("INVALID_REQUEST")
    try:
        request = json.loads(payload.decode("utf-8"), object_pairs_hook=_unique_fields)
    except (ValueError, RuntimeError):
        raise ObservationError("INVALID_REQUEST")  # noqa: B904
    if not isinstance(request, dict) or set(request) != {"protocol", "timeout_sec"}:
        raise ObservationError("INVALID_REQUEST")
    timeout = request["timeout_sec"]
    if (
        request["protocol"] != PROTOCOL
        or type(timeout) not in NUMBER_TYPES
        or not 0.1 <= timeout <= 5.0
    ):
        raise ObservationError("INVALID_REQUEST")
    return float(timeout)


def _monotonic_clock():
    if hasattr(time, "monotonic"):
        return time.monotonic
    if not sys.platform.startswith("linux"):
        raise ObservationError("MONOTONIC_CLOCK_UNAVAILABLE")

    class Timespec(ctypes.Structure):
        _fields_ = [("seconds", ctypes.c_long), ("nanoseconds", ctypes.c_long)]

    # Linux Melodic uses Python 2.7 without time.monotonic.
    try:
        clock_gettime = ctypes.CDLL(None, use_errno=True).clock_gettime
    except (AttributeError, OSError):
        raise ObservationError("MONOTONIC_CLOCK_UNAVAILABLE")  # noqa: B904
    clock_gettime.argtypes = [ctypes.c_int, ctypes.POINTER(Timespec)]
    clock_gettime.restype = ctypes.c_int

    def now():
        stamp = Timespec()
        if clock_gettime(LINUX_CLOCK_MONOTONIC, ctypes.byref(stamp)) != 0:
            raise ObservationError("MONOTONIC_CLOCK_UNAVAILABLE")
        return stamp.seconds + stamp.nanoseconds / float(NANOSECONDS)

    return now


def _stamp_ns(stamp, invalid_code):
    secs = getattr(stamp, "secs", None)
    nsecs = getattr(stamp, "nsecs", None)
    if (
        type(secs) not in INTEGER_TYPES
        or type(nsecs) not in INTEGER_TYPES
        or not 0 <= secs <= 0xFFFFFFFF
        or not 0 <= nsecs < NANOSECONDS
    ):
        raise ObservationError(invalid_code)
    return secs * NANOSECONDS + nsecs


def _stamp_fields(nanoseconds):
    secs, nsecs = divmod(nanoseconds, NANOSECONDS)
    return {"secs": secs, "nsecs": nsecs}


def _ros_now(rospy, previous_ns):
    if not rospy.rostime.is_wallclock():
        raise ObservationError("CLOCK_DOMAIN_MISMATCH")
    stamp = rospy.Time.now()
    if not rospy.rostime.is_wallclock():
        raise ObservationError("CLOCK_DOMAIN_MISMATCH")
    if stamp is None:
        raise ObservationError("ROS_TIME_UNAVAILABLE")
    now_ns = _stamp_ns(stamp, "ROS_TIME_INVALID")
    if now_ns == 0:
        raise ObservationError("ROS_TIME_UNAVAILABLE")
    if now_ns < previous_ns:
        raise ObservationError("ROS_TIME_REGRESSED")
    return now_ns


def _finite_vector(values, length):
    if not isinstance(values, (tuple, list)) or len(values) != length:
        raise ObservationError("TF_TRANSFORM_INVALID")
    if any(type(value) not in NUMBER_TYPES for value in values):
        raise ObservationError("TF_TRANSFORM_INVALID")
    try:
        vector = [float(value) for value in values]
    except OverflowError:
        raise ObservationError("TF_TRANSFORM_INVALID")  # noqa: B904
    if any(math.isnan(value) or math.isinf(value) for value in vector):
        raise ObservationError("TF_TRANSFORM_INVALID")
    return vector


def _pose_fields(transform):
    if not isinstance(transform, (tuple, list)) or len(transform) != 2:
        raise ObservationError("TF_TRANSFORM_INVALID")
    translation = _finite_vector(transform[0], 3)
    quaternion = _finite_vector(transform[1], 4)
    if abs(sum(value * value for value in quaternion) - 1.0) > 1e-3:
        raise ObservationError("TF_TRANSFORM_INVALID")
    x, y, z, w = quaternion
    rotation = dict(zip(("x", "y", "z", "w"), quaternion))  # noqa: B905
    rotation["yaw_rad"] = math.atan2(
        2.0 * (w * z + x * y),
        1.0 - 2.0 * (y * y + z * z),
    )
    return {
        "translation": dict(zip(("x", "y", "z"), translation)),  # noqa: B905
        "rotation": rotation,
    }


def _observe(rospy, listener, tf_error, monotonic, deadline, last_ros_ns=0):
    while monotonic() < deadline:
        last_ros_ns = _ros_now(rospy, last_ros_ns)
        try:
            source = listener.getLatestCommonTime(PARENT_FRAME, CHILD_FRAME)
            if source is None:
                raise ObservationError("TF_SOURCE_TIME_MISSING")
            source_ns = _stamp_ns(source, "TF_SOURCE_TIME_INVALID")
            if source_ns == 0:
                raise ObservationError("TF_SOURCE_TIME_ZERO")
            last_ros_ns = _ros_now(rospy, last_ros_ns)
            if source_ns > last_ros_ns:
                raise ObservationError("TF_SOURCE_TIME_FUTURE")
            # Time(0) would re-read the latest transform and lose the binding
            # to the timestamp used to calculate source_age_sec.
            transform = listener.lookupTransform(PARENT_FRAME, CHILD_FRAME, source)
        except tf_error:
            remaining = deadline - monotonic()
            if remaining > 0:
                time.sleep(min(POLL_SEC, remaining))
            continue
        received_ns = _ros_now(rospy, last_ros_ns)
        received_wall_time = time.time()
        if not 0 < received_wall_time < float("inf"):
            raise ObservationError("WALL_TIME_INVALID")
        sample = _pose_fields(transform)
        if monotonic() >= deadline:
            raise ObservationError("TF_TIMEOUT")
        sample.update(
            parent_frame=PARENT_FRAME,
            child_frame=CHILD_FRAME,
            source_clock="ros_wall",
            source_time=_stamp_fields(source_ns),
            received_ros_time=_stamp_fields(received_ns),
            received_wall_time=received_wall_time,
            source_age_sec=(received_ns - source_ns) / float(NANOSECONDS),
        )
        return sample
    raise ObservationError("TF_UNAVAILABLE")


def _connect():
    # The supervisor must bound the complete subprocess. ROS master
    # registration and EOF on stdin can block beyond the sampling loop.
    try:
        import rospy
        import tf

        rospy.init_node(
            "rosclaw_limo_tf_observation",
            argv=[],
            anonymous=True,
            disable_signals=True,
            disable_rosout=True,
        )
        listener = tf.TransformListener()
    except Exception:
        raise ObservationError("ROS_UNAVAILABLE")  # noqa: B904
    return rospy, tf.Exception, listener


def _sample(timeout):
    monotonic = _monotonic_clock()
    deadline = monotonic() + timeout
    rospy, tf_error, listener = _connect()
    if monotonic() >= deadline:
        raise ObservationError("TF_TIMEOUT")
    # In Melodic, get_latest_common_time can raise the base TransformException
    # when the frames exist but the buffer does not yet connect them.
    return _observe(rospy, listener, tf_error, monotonic, deadline)


DIAGNOSTICS = "rosclaw.limo.diagnostics.v1"


def _range(value):
    if math.isnan(value):
        return "nan"
    if math.isinf(value):
        return "inf" if value > 0 else "-inf"
    return value


def _joint_sample(rospy, tf_error, listener, monotonic, previous):
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import LaserScan

    deadline = monotonic() + 1.0
    checked = _ros_now(rospy, previous)

    def read(topic, cls, last):
        remaining = deadline - monotonic()
        if remaining <= 0:
            raise ObservationError("TOPIC_TIMEOUT")
        message = rospy.wait_for_message(topic, cls, timeout=min(remaining, 0.4))
        received = _ros_now(rospy, last)
        stamp = _stamp_ns(message.header.stamp, "INVALID_HEADER")
        if not 0 < stamp <= received:
            raise ObservationError("INVALID_HEADER")
        return message, _stamp_fields(stamp), received

    odom, origin, checked = read("/odom", Odometry, checked)
    if (odom.header.frame_id, odom.child_frame_id) != ("odom", CHILD_FRAME):
        raise ObservationError("INVALID_ODOMETRY_FRAMES")
    twist = odom.twist.twist
    scan, stamp, checked = read("/scan", LaserScan, checked)
    if not 2 <= len(scan.ranges) <= 8192 or not 0 < len(scan.header.frame_id) <= 128:
        raise ObservationError("INVALID_LASER_SCAN")
    pose = _observe(rospy, listener, tf_error, monotonic, deadline, checked)
    return {
        "pose": pose,
        "odometry": {
            "parent_frame": odom.header.frame_id,
            "child_frame": odom.child_frame_id,
            "source_time": origin,
            "linear": _finite_vector((twist.linear.x, twist.linear.y, twist.linear.z), 3),
            "angular": _finite_vector((twist.angular.x, twist.angular.y, twist.angular.z), 3),
        },
        "scan": {
            "header": {"frame_id": scan.header.frame_id, "stamp": stamp},
            "angle_min": scan.angle_min,
            "angle_max": scan.angle_max,
            "angle_increment": scan.angle_increment,
            "range_min": scan.range_min,
            "range_max": scan.range_max,
            "ranges": [_range(value) for value in scan.ranges],
        },
    }


def serve_diagnostics():
    """One fixed read per trigger. Discard the channel on any incomplete sample."""
    with os.fdopen(os.dup(sys.stdout.fileno()), "w") as reply:
        os.dup2(sys.stderr.fileno(), sys.stdout.fileno())
        channel = None
        previous = 0
        while sys.stdin.read(1) == "?":
            try:
                if channel is None:
                    channel = _connect() + (_monotonic_clock(),)
                sample = _joint_sample(*(channel + (previous,)))
                checked = sample["pose"]["received_ros_time"]
                previous = checked["secs"] * NANOSECONDS + checked["nsecs"]
                sample.update(protocol=DIAGNOSTICS, ok=True)
                data = json.dumps(sample, allow_nan=False, separators=(",", ":"))
                if len(data) > 262144:
                    raise ObservationError("SAMPLE_TOO_LARGE")
                reply.write("0" + data + "\n")
                reply.flush()
            except Exception as exc:
                error = exc.args[0] if isinstance(exc, ObservationError) else "OBSERVATION_FAILED"
                reply.write(
                    "1"
                    + json.dumps({"ok": False, "protocol": DIAGNOSTICS, "error_code": error})
                    + "\n"
                )
                return 1
    return 0


def main():
    # The byte protocol owns stdout. ROS startup and C-extension diagnostics
    # must not prefix or follow the JSON reply on that stream.
    with os.fdopen(os.dup(sys.stdout.fileno()), "w") as reply:
        os.dup2(sys.stderr.fileno(), sys.stdout.fileno())
        response = {"ok": False, "protocol": PROTOCOL}
        try:
            if len(sys.argv) != 1:
                raise ObservationError("INVALID_REQUEST")
            timeout = _read_timeout(getattr(sys.stdin, "buffer", sys.stdin))
            response.update(_sample(timeout), ok=True)
        except ObservationError as exc:
            response["error_code"] = exc.args[0]
        except Exception:
            response["error_code"] = "OBSERVATION_FAILED"
        reply.write(json.dumps(response, allow_nan=False, separators=(",", ":")) + "\n")
    return 0 if response["ok"] else 1


if __name__ == "__main__":
    sys.exit(main())
