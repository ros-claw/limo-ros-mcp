"""Drive the packaged worker over stdio with isolated ROS and TF substitutes."""

import json
import subprocess
import sys
import time
from pathlib import Path
from typing import Any

import pytest

WORKER = Path(__file__).parents[1] / "src/limo_ros_mcp/workers/limo_tf_observation_worker.py"
PROTOCOL = "rosclaw.limo.robot-pose-worker.v2"

ROSPY_STUB = """
import os

mode = os.environ["FIXTURE_MODE"]
simulated = mode == "sim"
now_ns = 250000000


class Time(object):
    def __init__(self, secs=0, nsecs=0):
        self.secs = secs
        self.nsecs = nsecs

    @staticmethod
    def now():
        return Time(1800000100, now_ns)


class RosTime(object):
    def is_wallclock(self):
        return not simulated


rostime = RosTime()
os.write(1, b"ros imports can log\\n")


def init_node(name, **kwargs):
    assert name == "rosclaw_limo_tf_observation"
    assert kwargs["anonymous"] and kwargs["disable_signals"] and kwargs["disable_rosout"]
    os.write(1, b"ros startup can log\\n")
    if mode == "ros_failed":
        raise RuntimeError("mock start failure")
"""

TF_STUB = """
import time

import rospy


class Exception(RuntimeError):
    pass


class TransformListener(object):
    def __init__(self):
        self.polls = 0
        self.stamp = rospy.Time(1800000100, 123456789)

    def getLatestCommonTime(self, parent, child):
        assert (parent, child) == ("map", "base_link")
        self.polls += 1
        if rospy.mode == "unavailable" or (rospy.mode == "retry" and self.polls == 1):
            raise Exception("not in the isolated buffer yet")
        if rospy.mode == "clock_regressed_between_polls" and self.polls == 1:
            rospy.now_ns = 100000000
            raise Exception("not in the isolated buffer yet")
        if rospy.mode == "missing_stamp":
            return None
        if rospy.mode == "zero_stamp":
            return rospy.Time()
        if rospy.mode == "bad_stamp":
            return rospy.Time(1800000100, 1000000000)
        if rospy.mode == "future":
            return rospy.Time(1800000100, 250000001)
        if rospy.mode == "stale":
            self.stamp = rospy.Time(1800000000, 123456789)
        return self.stamp

    def lookupTransform(self, parent, child, stamp):
        assert (parent, child) == ("map", "base_link")
        assert stamp is self.stamp
        if rospy.mode == "late":
            time.sleep(0.25)
        elif rospy.mode == "clock_regressed":
            rospy.now_ns = 100000000
        elif rospy.mode == "clock_switch":
            rospy.simulated = True
        if rospy.mode == "bad_pose":
            return (float("nan"), 2, 0), (0, 0, 0, 1)
        if rospy.mode == "bad_rotation":
            return (1, 2, 0), (0, 0, 0, 0)
        return (1, 2, 0), (0, 0, 0, 1)
"""


def _invoke(
    tmp_path: Path, mode: str = "success", *, payload: str | None = None, args: tuple[str, ...] = ()
) -> tuple[subprocess.CompletedProcess[str], dict[str, Any]]:
    (tmp_path / "rospy.py").write_text(ROSPY_STUB, encoding="ascii")
    (tmp_path / "tf.py").write_text(TF_STUB, encoding="ascii")
    if payload is None:
        timeout = 0.15 if mode in {"unavailable", "late"} else 1
        payload = json.dumps({"protocol": PROTOCOL, "timeout_sec": timeout})
    result = subprocess.run(
        [sys.executable, "-B", str(WORKER), *args],
        input=payload,
        capture_output=True,
        text=True,
        env={"FIXTURE_MODE": mode, "PYTHONPATH": str(tmp_path)},
        timeout=4,
        check=False,
    )
    assert len(result.stdout.splitlines()) == 1, result.stderr
    return result, json.loads(result.stdout)


@pytest.mark.parametrize("mode", ["success", "retry", "stale"])
def test_worker_reads_only_the_fixed_transform_at_its_source_stamp(
    tmp_path: Path, mode: str
) -> None:
    started = time.time()
    result, sample = _invoke(tmp_path, mode)
    received_wall_time = sample["received_wall_time"]

    assert result.returncode == 0
    assert "ros startup can log" in result.stderr
    assert sample == {
        "protocol": PROTOCOL,
        "ok": True,
        "parent_frame": "map",
        "child_frame": "base_link",
        "translation": {"x": 1, "y": 2, "z": 0},
        "rotation": {"x": 0, "y": 0, "z": 0, "w": 1, "yaw_rad": 0},
        "source_clock": "ros_wall",
        "source_time": {
            "secs": 1800000000 if mode == "stale" else 1800000100,
            "nsecs": 123456789,
        },
        "received_ros_time": {"secs": 1800000100, "nsecs": 250000000},
        "source_age_sec": pytest.approx(100.126543211 if mode == "stale" else 0.126543211),
        "received_wall_time": received_wall_time,
    }
    assert isinstance(received_wall_time, float) and started <= received_wall_time <= time.time()


@pytest.mark.parametrize(
    ("mode", "error"),
    [
        ("missing_stamp", "TF_SOURCE_TIME_MISSING"),
        ("zero_stamp", "TF_SOURCE_TIME_ZERO"),
        ("bad_stamp", "TF_SOURCE_TIME_INVALID"),
        ("future", "TF_SOURCE_TIME_FUTURE"),
        ("bad_pose", "TF_TRANSFORM_INVALID"),
        ("bad_rotation", "TF_TRANSFORM_INVALID"),
        ("sim", "CLOCK_DOMAIN_MISMATCH"),
        ("clock_switch", "CLOCK_DOMAIN_MISMATCH"),
        ("clock_regressed", "ROS_TIME_REGRESSED"),
        ("clock_regressed_between_polls", "ROS_TIME_REGRESSED"),
        ("ros_failed", "ROS_UNAVAILABLE"),
        ("unavailable", "TF_UNAVAILABLE"),
        ("late", "TF_TIMEOUT"),
    ],
)
def test_typed_failures_emit_no_observation(tmp_path: Path, mode: str, error: str) -> None:
    result, sample = _invoke(tmp_path, mode)

    assert result.returncode == 1
    assert sample == {"protocol": PROTOCOL, "ok": False, "error_code": error}


@pytest.mark.parametrize(
    "payload",
    [
        "",
        " " * 1025,
        json.dumps({"protocol": PROTOCOL, "timeout_sec": True}),
        json.dumps({"protocol": PROTOCOL, "timeout_sec": 5.1}),
        json.dumps({"protocol": PROTOCOL, "timeout_sec": float("nan")}),
        json.dumps({"protocol": PROTOCOL, "timeout_sec": 0.5, "parent_frame": "odom"}),
        f'{{"protocol":"{PROTOCOL}","timeout_sec":1,"timeout_sec":2}}',
    ],
)
def test_bad_input_is_rejected_before_importing_ros(tmp_path: Path, payload: str) -> None:
    result, sample = _invoke(tmp_path, payload=payload)

    assert result.returncode == 1
    assert sample == {"protocol": PROTOCOL, "ok": False, "error_code": "INVALID_REQUEST"}
    assert result.stderr == ""


def test_ros_remapping_arguments_are_not_accepted(tmp_path: Path) -> None:
    result, sample = _invoke(tmp_path, args=("/tf:=/different_topic",))

    assert result.returncode == 1
    assert sample == {"protocol": PROTOCOL, "ok": False, "error_code": "INVALID_REQUEST"}
    assert result.stderr == ""


TOPICS = """
class Sample(object):
    pass

def wait_for_message(topic, kind, timeout):
    assert 0 < timeout <= 1
    if mode == "missing":
        raise RuntimeError("timeout")
    assert (topic,kind) in (("/odom", Odometry), ("/scan", LaserScan))
    message = Sample()
    message.header = Sample()
    message.header.stamp = Time(1800000100, 310000000 if mode=='future_msg' else 110000001)
    if mode == 'sim_msg':
        global simulated
        simulated=True
    if topic == "/odom":
        message.header.frame_id = "odom"
        message.child_frame_id = "other" if mode=="other" else "base_link"
        message.twist = message
        message.linear = message.angular = message
        message.x, message.y, message.z = 0.2,0.,float("nan") if mode=="nan" else 0.02
    else:
        message.header.frame_id="laser_link"
        message.ranges=[0.42,float("inf"),1.,2.,3.]
        message.angle_min,message.angle_max,message.angle_increment=-1.,1.,0.5
        message.range_min,message.range_max=0.1,10.
    return message
class Odometry(object):
    pass
class LaserScan(object):
    pass
"""


@pytest.mark.parametrize(
    "mode", ["success", "missing", "future_msg", "sim_msg", "other", "nan", "sim", "unavailable"]
)
def test_fixed_diagnostics_channel(tmp_path: Path, mode: str) -> None:
    (tmp_path / "rospy.py").write_text(ROSPY_STUB + TOPICS)
    (tmp_path / "tf.py").write_text(TF_STUB)
    for package in ("nav_msgs", "sensor_msgs"):
        root = tmp_path / package
        root.mkdir()
        (root / "__init__.py").touch()
        (root / "msg.py").write_text("from rospy import Odometry, LaserScan")
    script = "__name__='worker'\n" + WORKER.read_text() + "\nserve_diagnostics()"
    proc = subprocess.run(
        [sys.executable, "-B", "-u", "-c", script],
        input="??!" if mode == "success" else "?",
        text=True,
        capture_output=True,
        timeout=5,
        env={"FIXTURE_MODE": mode, "PYTHONPATH": str(tmp_path)},
    )
    frames = proc.stdout.splitlines()
    assert len(frames) == (2 if mode == "success" else 1), proc.stderr
    assert proc.stderr.count("ros startup can log") == 1
    for frame in frames:
        data = json.loads(frame[1:])
        assert data["protocol"] == "rosclaw.limo.diagnostics.v1"
        if mode == "success":
            assert frame[0] == "0" and data["ok"]
            assert data["pose"]["source_time"]["nsecs"] == 123456789
            assert data["odometry"]["source_time"]["nsecs"] == 110000001
            assert data["odometry"]["linear"] == [0.2, 0.0, 0.02]
            assert data["scan"]["header"]["stamp"]["nsecs"] == 110000001
            assert data["scan"]["ranges"][1] == "inf"
        else:
            assert frame[0] == "1" and data["ok"] is False
            assert set(data) == {"ok", "protocol", "error_code"}
