"""Protocol tests for bounded tone and navigation daemon workers."""

from __future__ import annotations

import importlib.util
import json
import math
import os
import socket
import stat
import struct
import subprocess
import sys
import threading
import time
from io import StringIO
from pathlib import Path
from types import ModuleType, SimpleNamespace

import pytest

ROOT = Path(__file__).parents[1]


def _load(name: str) -> ModuleType:
    path = ROOT / "worker" / name
    spec = importlib.util.spec_from_file_location(name.removesuffix(".py"), path)
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


TONE = _load("limo_tone_worker.py")
NAVIGATION = _load("limo_navigation_worker.py")
sys.modules["limo_tone_worker"] = TONE
sys.modules["limo_controller_lease"] = _load("limo_controller_lease.py")
SPEECH = _load("limo_speech_worker.py")


def _tone_request() -> dict[str, object]:
    return {
        "protocol": "rosclaw.limo.worker.v1",
        "operation": "PLAY_TONE",
        "schema_version": "limo.tone.v1",
        "action_id": "action-tone-test",
        "body_id": "limo",
        "body_snapshot_hash": "sha256:test-body",
        "frequency_hz": 660,
        "duration_sec": 0.6,
        "volume_percent": 18,
    }


def _raw_tone(frequency_hz: int, duration_sec: float, amplitude: float) -> bytes:
    frames = int(TONE.SAMPLE_RATE_HZ * duration_sec)
    return b"".join(
        struct.pack(
            "<h",
            int(
                32767
                * amplitude
                * math.sin(2.0 * math.pi * frequency_hz * index / TONE.SAMPLE_RATE_HZ)
            ),
        )
        for index in range(frames)
    )


def _navigation_request() -> dict[str, object]:
    return {
        "protocol": "rosclaw.limo.worker.v1",
        "operation": "NAVIGATE_TO_POSE",
        "schema_version": "limo.navigation.v2",
        "action_id": "action-navigation-test",
        "body_id": "limo",
        "body_snapshot_hash": "sha256:test-body",
        "target_pose": {"frame_id": "map", "x": 0.4, "y": 0.0, "yaw": 0.0},
        "goal_tolerance": {"xy_m": 0.15, "yaw_rad": 0.2},
        "server_timeout_sec": 3.0,
        "navigation_timeout_sec": 30.0,
        "verification_timeout_sec": 5.0,
    }


def _speech_request() -> dict[str, object]:
    return {
        "protocol": "rosclaw.limo.worker.v1",
        "operation": "SPEAK_TEXT",
        "schema_version": "limo.speech.v1",
        "action_id": "action-speech-test",
        "body_id": "limo",
        "body_snapshot_hash": "sha256:test-body",
        "text": "你好，我是 LIMO 巡检机器人。",
        "language": "cmn",
        "volume_percent": 18,
        "rate_wpm": 160,
    }


@pytest.mark.parametrize(
    ("module", "payload"),
    [(TONE, _tone_request()), (NAVIGATION, _navigation_request()), (SPEECH, _speech_request())],
)
def test_worker_contract_accepts_exact_bounded_request(
    module: ModuleType, payload: dict[str, object]
) -> None:
    normalized = module.validate_request(payload)

    assert normalized["action_id"] == payload["action_id"]
    assert normalized["body_snapshot_hash"] == payload["body_snapshot_hash"]


@pytest.mark.parametrize(
    ("module", "payload"),
    [(TONE, _tone_request()), (NAVIGATION, _navigation_request()), (SPEECH, _speech_request())],
)
def test_worker_contract_rejects_unknown_surface(
    module: ModuleType, payload: dict[str, object]
) -> None:
    payload["command"] = "arbitrary"

    with pytest.raises(module.RequestError, match="unknown request fields"):
        module.validate_request(payload)


@pytest.mark.parametrize(
    "override",
    [
        {"frequency_hz": 1000},
        {"duration_sec": 5.0},
        {"volume_percent": 80},
    ],
)
def test_tone_worker_rejects_unbounded_parameters(override: dict[str, object]) -> None:
    request = {**_tone_request(), **override}

    with pytest.raises(TONE.RequestError):
        TONE.validate_request(request)


@pytest.mark.parametrize("card_name", ["USB PnP Audio Device", "USB PnP Sound Device"])
def test_tone_worker_accepts_known_usb_audio_card_names(monkeypatch, card_name: str) -> None:
    inventory = (
        " 0 [tegrahda       ]: tegra-hda - tegra-hda\n"
        "                      built-in audio\n"
        f" 2 [Device         ]: USB-Audio - {card_name}\n"
        f"                      {card_name} at usb-test\n"
    )
    monkeypatch.setattr("builtins.open", lambda *_args, **_kwargs: StringIO(inventory))

    assert TONE._usb_audio_card() == 2


def test_tone_worker_uses_allowlisted_pulseaudio_sink(monkeypatch) -> None:
    calls: list[tuple[list[str], bytes | None]] = []

    def fake_run(command, input_bytes=None, env=None):
        del env
        calls.append((command, input_bytes))
        if command[0] == "/usr/bin/pactl":
            return (
                0,
                (
                    b"0\talsa_output.platform-sound.analog-stereo\tmodule-alsa-card.c\n"
                    b"1\talsa_output.usb-0c76_USB_PnP_Audio_Device-00.analog-stereo"
                    b"\tmodule-alsa-card.c\n"
                ),
                b"",
            )
        return 0, b"", b""

    monkeypatch.setattr(TONE, "_pulse_server", lambda: "unix:/run/user/1000/pulse/native")
    monkeypatch.setattr(TONE, "_run", fake_run)

    backend, device = TONE._play_tone(2, b"RIFF-test")

    assert backend == "pulseaudio"
    assert device == "pulse:alsa_output.usb-0c76_USB_PnP_Audio_Device-00.analog-stereo"
    assert calls[1][0] == [
        "/usr/bin/paplay",
        "--server",
        "unix:/run/user/1000/pulse/native",
        "--device",
        "alsa_output.usb-0c76_USB_PnP_Audio_Device-00.analog-stereo",
        "--client-name",
        "rosclaw-limo-tone",
        "--stream-name",
        "bounded-tone",
    ]
    assert calls[1][1] == b"RIFF-test"


def test_tone_worker_falls_back_to_fixed_alsa_device(monkeypatch) -> None:
    calls: list[tuple[list[str], bytes | None]] = []

    def fake_run(command, input_bytes=None, env=None):
        del env
        calls.append((command, input_bytes))
        return 0, b"", b""

    monkeypatch.setattr(TONE, "_pulse_server", lambda: None)
    monkeypatch.setattr(TONE, "_run", fake_run)

    backend, device = TONE._play_tone(2, b"RIFF-test")

    assert backend == "alsa"
    assert device == "plughw:2,0"
    assert calls == [(["/usr/bin/aplay", "-q", "-D", "plughw:2,0"], b"RIFF-test")]


def test_tone_worker_retries_transient_busy_microphone(monkeypatch) -> None:
    calls = 0

    def fake_run(_command, input_bytes=None, env=None):
        nonlocal calls
        del input_bytes, env
        calls += 1
        if calls < 3:
            return 1, b"", b"audio open error: Device or resource busy"
        return 0, b"pcm", b""

    sleeps: list[float] = []
    monkeypatch.setattr(TONE, "_run", fake_run)
    monkeypatch.setattr(TONE.time, "sleep", sleeps.append)

    assert TONE._capture_pcm(2, 1) == (b"pcm", "plughw:2,0")
    assert calls == 3
    assert sleeps == [TONE.CAPTURE_BUSY_RETRY_DELAY_SEC] * 2


def test_tone_worker_does_not_retry_non_busy_microphone_error(monkeypatch) -> None:
    monkeypatch.setattr(
        TONE,
        "_run",
        lambda *_args, **_kwargs: (1, b"", b"audio open error: no such device"),
    )

    with pytest.raises(TONE.RequestError, match="no such device"):
        TONE._capture_pcm(2, 1)


def test_tone_worker_rejects_ambiguous_pulseaudio_sinks(monkeypatch) -> None:
    inventory = (
        b"1\talsa_output.usb-0c76_USB_PnP_Audio_Device-00.analog-stereo\tmodule\n"
        b"2\talsa_output.usb-0c76_USB_PnP_Sound_Device-00.analog-stereo\tmodule\n"
    )
    monkeypatch.setattr(TONE, "_run", lambda *_args, **_kwargs: (0, inventory, b""))

    with pytest.raises(TONE.RequestError, match="exactly one"):
        TONE._pulse_sink("unix:/run/user/1000/pulse/native")


def test_tone_worker_selects_allowlisted_pulseaudio_source(monkeypatch) -> None:
    inventory = (
        b"1\talsa_output.usb-0c76_USB_PnP_Audio_Device-00.analog-stereo.monitor\tmodule\n"
        b"2\talsa_input.usb-0c76_USB_PnP_Audio_Device-00.analog-stereo\tmodule\n"
        b"3\talsa_input.platform-sound.analog-stereo\tmodule\n"
    )
    monkeypatch.setattr(TONE, "_run", lambda *_args, **_kwargs: (0, inventory, b""))

    assert TONE._pulse_source(TONE.ALLOWED_PULSE_SERVER) == (
        "alsa_input.usb-0c76_USB_PnP_Audio_Device-00.analog-stereo"
    )


def test_tone_worker_rejects_unallowlisted_explicit_pulse_server(monkeypatch) -> None:
    monkeypatch.setenv("ROSCLAW_LIMO_PULSE_SERVER", "unix:/tmp/untrusted-pulse")

    with pytest.raises(TONE.RequestError, match="not allowlisted"):
        TONE._pulse_server()


def test_tone_worker_bounds_pulse_capture_chunks() -> None:
    command = TONE._pulse_capture_command(
        TONE.ALLOWED_PULSE_SERVER,
        "alsa_input.usb-0c76_USB_PnP_Audio_Device-00.analog-stereo",
    )

    assert "--latency-msec=20" in command
    assert "--process-time-msec=20" in command


def test_tone_worker_uses_reference_gain_and_restores_alsa_state(monkeypatch) -> None:
    calls: list[tuple[int, int, bool, bool]] = []
    monkeypatch.setattr(TONE, "_usb_audio_card", lambda: 2)
    monkeypatch.setattr(TONE, "_pulse_server", lambda: None)
    monkeypatch.setattr(TONE, "_speaker_state", lambda _card: (0, True))
    monkeypatch.setattr(
        TONE,
        "_set_speaker_state",
        lambda card, percent, unmuted, mapped=False: calls.append((card, percent, unmuted, mapped)),
    )
    monkeypatch.setattr(
        TONE,
        "_capture_pcm",
        lambda _card, _duration, _server=None: (
            _raw_tone(440, 1.0, 0.0001),
            "plughw:2,0",
        ),
    )
    monkeypatch.setattr(
        TONE,
        "_capture_during_playback",
        lambda _card, _wav: (
            "alsa",
            "plughw:2,0",
            "plughw:2,0",
            _raw_tone(660, 2.0, 0.1),
        ),
    )

    result = TONE._run_audio(_tone_request())

    assert calls == [(2, 100, True, True), (2, 0, True, False)]
    assert result["volume_mapping"] == "pcm_linear_percent"
    assert result["digital_peak_scale"] == pytest.approx(0.162)
    assert result["reference_output_gain_percent"] == 100
    assert result["acoustic_loopback_detected"] is True
    assert result["acoustic_loopback"]["audio_retained"] is False


def test_tone_worker_parses_and_restores_pulseaudio_sink_state(monkeypatch) -> None:
    inventory = b"""Sink #1
\tName: alsa_output.usb-0c76_USB_PnP_Audio_Device-00.analog-stereo
\tMute: no
\tVolume: front-left: 5841 / 9% / -63.00 dB, front-right: 5841 / 9% / -63.00 dB
"""
    monkeypatch.setattr(TONE, "_run", lambda *_args, **_kwargs: (0, inventory, b""))

    state = TONE._pulse_sink_state(
        "unix:/run/user/1000/pulse/native",
        "alsa_output.usb-0c76_USB_PnP_Audio_Device-00.analog-stereo",
    )

    assert state == {"channel_volumes": [5841, 5841], "unmuted": True}


def test_tone_wave_avoids_double_attenuation() -> None:
    wav_bytes, frame_count = TONE._tone_wav(660, 0.6, 18)

    assert frame_count == 9600
    assert len(wav_bytes) > frame_count * 2
    assert pytest.approx(0.9) == TONE.MAX_AMPLITUDE


def test_tone_loopback_detects_target_frequency_gain() -> None:
    baseline = _raw_tone(440, 1.0, 0.001)
    observed = _raw_tone(660, 2.0, 0.08)

    evidence = TONE._loopback_evidence(baseline, observed, 660, "plughw:2,0")

    assert evidence["detected"] is True
    assert evidence["capture_device"] == "plughw:2,0"
    assert evidence["target_gain_db"] >= 30.0
    assert evidence["during_playback"]["target_prominence_db"] >= 30.0
    assert evidence["audio_content_returned"] is False


def test_tone_loopback_rejects_unrelated_loud_audio() -> None:
    baseline = _raw_tone(440, 1.0, 0.001)
    observed = _raw_tone(880, 2.0, 0.2)

    evidence = TONE._loopback_evidence(baseline, observed, 660, "plughw:2,0")

    assert evidence["detected"] is False


def test_speech_worker_rejects_controls_and_unbounded_text() -> None:
    control = {**_speech_request(), "text": "hello\nworld"}
    too_long = {**_speech_request(), "text": "巡" * 81}

    with pytest.raises(SPEECH.RequestError, match="control"):
        SPEECH.validate_request(control)
    with pytest.raises(SPEECH.RequestError, match="text length"):
        SPEECH.validate_request(too_long)


def test_speech_worker_normalizes_pcm_to_requested_peak() -> None:
    raw = struct.pack("<4h", -1000, 0, 500, 1000)

    normalized, frame_count, peak_scale = SPEECH._normalize_pcm(raw, 18)
    values = struct.unpack("<4h", normalized)

    assert frame_count == 4
    assert peak_scale == pytest.approx(0.162, abs=0.0001)
    assert max(abs(value) for value in values) == pytest.approx(32767 * 0.162, abs=2)


def test_speech_loopback_requires_rms_gain() -> None:
    quiet = struct.pack("<16000h", *([20] * 16000))
    audible = struct.pack("<32000h", *([4000, -4000] * 16000))

    evidence = SPEECH._speech_loopback(quiet, audible, "plughw:2,0")

    assert evidence["detected"] is True
    assert evidence["content_recognition_performed"] is False


def test_navigation_worker_rejects_non_map_and_unbounded_timeout() -> None:
    wrong_frame = _navigation_request()
    wrong_frame["target_pose"] = {"frame_id": "odom", "x": 0.0, "y": 0.0, "yaw": 0.0}
    long_timeout = {**_navigation_request(), "navigation_timeout_sec": 121.0}

    with pytest.raises(NAVIGATION.RequestError, match="frame_id must be map"):
        NAVIGATION.validate_request(wrong_frame)
    with pytest.raises(NAVIGATION.RequestError, match="navigation_timeout_sec"):
        NAVIGATION.validate_request(long_timeout)


def test_navigation_worker_waits_for_post_dispatch_amcl(monkeypatch) -> None:
    def message(stamp: float):
        return type(
            "Message",
            (),
            {
                "header": type(
                    "Header", (), {"stamp": type("Stamp", (), {"to_sec": lambda self: stamp})()}
                )()
            },
        )()

    before = message(99.0)
    after = message(100.1)
    state = {"message": before, "received_wall_time": 9.0}

    class FakeRospy:
        sleeps = 0

        @staticmethod
        def is_shutdown() -> bool:
            return False

        def sleep(self, _duration: float) -> None:
            self.sleeps += 1
            state["message"] = after
            state["received_wall_time"] = 10.1

    clock = iter([10.0, 10.0, 10.2])
    rospy = FakeRospy()
    monkeypatch.setattr(NAVIGATION, "_wall_now", lambda: next(clock))
    monkeypatch.setattr(NAVIGATION.time, "sleep", rospy.sleep)

    observed = NAVIGATION._wait_for_post_dispatch_amcl(rospy, state, 10.0, 100.0, 1.0)

    assert observed is after
    assert rospy.sleeps == 1


def test_navigation_worker_returns_none_when_post_dispatch_amcl_is_event_silent(
    monkeypatch,
) -> None:
    state = {"message": object(), "received_wall_time": 9.0}

    class FakeRospy:
        @staticmethod
        def is_shutdown() -> bool:
            return False

    clock = iter([10.0, 10.0, 10.2])
    monkeypatch.setattr(NAVIGATION, "_wall_now", lambda: next(clock))
    monkeypatch.setattr(NAVIGATION.time, "sleep", lambda _: None)

    observed = NAVIGATION._wait_for_post_dispatch_amcl(FakeRospy(), state, 10.0, 100.0, 0.1)

    assert observed is None


def test_navigation_worker_rejects_late_delivery_of_stale_amcl() -> None:
    class Stamp:
        @staticmethod
        def to_sec() -> float:
            return 99.0

    message = type("Message", (), {"header": type("Header", (), {"stamp": Stamp()})()})()

    assert not NAVIGATION._amcl_is_post_dispatch(message, 10.1, 10.0, 100.0)


def test_navigation_worker_builds_map_pose_from_live_tf() -> None:
    observed = NAVIGATION._pose_from_transform(
        (0.3, -0.1, 0.0),
        (0.0, 0.0, 0.0998334166468, 0.995004165278),
    )

    assert observed["frame_id"] == "map"
    assert observed["x"] == pytest.approx(0.3)
    assert observed["y"] == pytest.approx(-0.1)
    assert observed["yaw"] == pytest.approx(0.2)


def test_navigation_final_pose_prefers_stopped_tf_over_mid_motion_amcl() -> None:
    amcl = type(
        "PoseWithCovarianceStamped",
        (),
        {
            "header": type("Header", (), {"frame_id": "map"})(),
            "pose": type(
                "PoseWithCovariance",
                (),
                {
                    "pose": type(
                        "Pose",
                        (),
                        {
                            "position": type("Position", (), {"x": 0.1, "y": -0.1})(),
                            "orientation": type(
                                "Quaternion",
                                (),
                                {"x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0},
                            )(),
                        },
                    )()
                },
            )(),
        },
    )()
    transform = (
        (0.15, -0.07, 0.0),
        (0.0, 0.0, math.sin(0.64 / 2.0), math.cos(0.64 / 2.0)),
    )

    observed, source, auxiliary_amcl = NAVIGATION._final_pose_evidence(transform, amcl)

    assert source == "tf_map_to_base"
    assert observed["yaw"] == pytest.approx(0.64)
    assert auxiliary_amcl["yaw"] == pytest.approx(0.0)


def test_navigation_worker_classifies_already_satisfied_goal_and_motion() -> None:
    before = {"frame_id": "map", "x": 0.17, "y": 0.0, "yaw": 0.0}
    after = {"frame_id": "map", "x": 0.18, "y": 0.0, "yaw": 0.01}

    translation, rotation = NAVIGATION._pose_delta(before, after)

    assert translation == pytest.approx(0.01)
    assert rotation == pytest.approx(0.01)
    assert translation < NAVIGATION.MIN_OBSERVED_TRANSLATION_M
    assert rotation < NAVIGATION.MIN_OBSERVED_ROTATION_RAD


def _navigation_message(
    x: float = 0.0, yaw: float = 0.0, linear: float = 0.0, angular: float = 0.0
):
    orientation = type(
        "Quaternion",
        (),
        {"x": 0.0, "y": 0.0, "z": math.sin(yaw / 2.0), "w": math.cos(yaw / 2.0)},
    )()
    vector = lambda x_value=0.0, y_value=0.0, z_value=0.0: type(  # noqa: E731
        "Vector", (), {"x": x_value, "y": y_value, "z": z_value}
    )()
    return type(
        "Message",
        (),
        {
            "header": type("Header", (), {"frame_id": "odom"})(),
            "linear": vector(linear),
            "angular": vector(z_value=angular),
            "pose": type(
                "PoseWithCovariance",
                (),
                {
                    "pose": type(
                        "Pose",
                        (),
                        {"position": vector(x), "orientation": orientation},
                    )()
                },
            )(),
            "twist": type(
                "TwistWithCovariance",
                (),
                {
                    "twist": type(
                        "Twist",
                        (),
                        {"linear": vector(linear), "angular": vector(z_value=angular)},
                    )()
                },
            )(),
        },
    )()


def test_navigation_watchdog_detects_command_without_odometry_response() -> None:
    before = {"frame_id": "odom", "x": 0.0, "y": 0.0, "yaw": 0.0}
    watchdog = NAVIGATION.MotionWatchdog(before, grace_sec=3.0)

    watchdog.observe_command(_navigation_message(angular=0.2), observed_at=10.0)
    watchdog.observe_odometry(_navigation_message())

    assert not watchdog.commanded_without_motion(observed_at=12.9)
    assert watchdog.commanded_without_motion(observed_at=13.0)


def test_navigation_watchdog_accepts_observed_odometry_motion() -> None:
    before = {"frame_id": "odom", "x": 0.0, "y": 0.0, "yaw": 0.0}
    watchdog = NAVIGATION.MotionWatchdog(before, grace_sec=3.0)

    watchdog.observe_command(_navigation_message(linear=0.1), observed_at=10.0)
    watchdog.observe_odometry(_navigation_message(x=0.03, linear=0.1))

    assert not watchdog.commanded_without_motion(observed_at=20.0)


def test_navigation_motion_watchdog_uses_elapsed_time_when_utc_steps(monkeypatch) -> None:
    clock = {"utc": 1_000.0, "elapsed": 10.0}
    monkeypatch.setattr(NAVIGATION.time, "time", lambda: clock["utc"])
    monkeypatch.setattr(NAVIGATION, "_wall_now", lambda: clock["elapsed"])
    before = {"frame_id": "odom", "x": 0.0, "y": 0.0, "yaw": 0.0}
    watchdog = NAVIGATION.MotionWatchdog(before, grace_sec=3.0)
    watchdog.observe_command(_navigation_message(angular=0.2))

    clock.update(utc=10_000.0, elapsed=10.1)
    assert not watchdog.commanded_without_motion()
    clock.update(utc=100.0, elapsed=13.0)
    assert watchdog.commanded_without_motion()


def test_navigation_result_wait_honors_interrupt_flag(monkeypatch) -> None:
    class FakeRospy:
        class Duration:
            def __init__(self, seconds: float) -> None:
                self.seconds = seconds

        @staticmethod
        def is_shutdown() -> bool:
            return False

    class FakeServer:
        @staticmethod
        def wait_for_result(_duration) -> bool:
            raise AssertionError("interrupt must be checked before blocking")

    watchdog = type("Watchdog", (), {"commanded_without_motion": lambda self: False})()
    monkeypatch.setattr(NAVIGATION, "_CANCEL_REQUESTED", True)

    assert (
        NAVIGATION._wait_for_navigation_result(FakeRospy(), FakeServer(), 30.0, watchdog)
        == "interrupted"
    )


def test_navigation_result_wait_reports_no_motion(monkeypatch) -> None:
    class FakeRospy:
        class Duration:
            def __init__(self, seconds: float) -> None:
                self.seconds = seconds

        @staticmethod
        def is_shutdown() -> bool:
            return False

    class FakeServer:
        @staticmethod
        def wait_for_result(_duration) -> bool:
            raise AssertionError("watchdog must be checked before blocking")

    watchdog = type("Watchdog", (), {"commanded_without_motion": lambda self: True})()
    monkeypatch.setattr(NAVIGATION, "_CANCEL_REQUESTED", False)

    assert (
        NAVIGATION._wait_for_navigation_result(FakeRospy(), FakeServer(), 30.0, watchdog)
        == "no_motion"
    )


def test_navigation_worker_reads_active_trajectory_planner_tolerance() -> None:
    class FakeRospy:
        @staticmethod
        def get_param(name: str, default: float) -> float:
            return {
                "/move_base/TrajectoryPlannerROS/xy_goal_tolerance": 0.2,
                "/move_base/TrajectoryPlannerROS/yaw_goal_tolerance": 0.15,
            }.get(name, default)

    tolerance = NAVIGATION._active_goal_tolerance(FakeRospy(), {"xy_m": 0.1, "yaw_rad": 0.1})

    assert tolerance == {"xy_m": 0.2, "yaw_rad": 0.15}


def test_navigation_worker_rejects_tighter_contract_than_active_planner() -> None:
    with pytest.raises(
        NAVIGATION.RequestError,
        match="active TrajectoryPlannerROS goal tolerance exceeds approved",
    ):
        NAVIGATION._require_compatible_goal_tolerance(
            {"xy_m": 0.15, "yaw_rad": 0.2},
            {"xy_m": 0.2, "yaw_rad": 0.15},
        )


def test_navigation_worker_accepts_compatible_contract() -> None:
    NAVIGATION._require_compatible_goal_tolerance(
        {"xy_m": 0.2, "yaw_rad": 0.2},
        {"xy_m": 0.2, "yaw_rad": 0.15},
    )


@pytest.mark.parametrize(
    ("worker", "payload"),
    [
        ("limo_tone_worker.py", _tone_request()),
        ("limo_navigation_worker.py", _navigation_request()),
        ("limo_speech_worker.py", _speech_request()),
    ],
)
def test_worker_validate_only_subprocess(worker: str, payload: dict[str, object]) -> None:
    completed = subprocess.run(
        [sys.executable, str(ROOT / "worker" / worker)],
        input=json.dumps(payload),
        text=True,
        capture_output=True,
        check=False,
        env={**os.environ, "ROSCLAW_LIMO_VALIDATE_ONLY": "1"},
    )

    assert completed.returncode == 0, completed.stderr
    result = json.loads(completed.stdout)
    assert result["ok"] is True


def test_navigation_does_not_send_goal_after_preflight_interruption(monkeypatch) -> None:
    calls = []

    class ActionServer:
        def send_goal(self, goal):
            calls.append(goal)

    monkeypatch.setattr(NAVIGATION, "_CANCEL_REQUESTED", True)
    with pytest.raises(NAVIGATION.RequestError, match="before move_base dispatch"):
        NAVIGATION._dispatch_goal(ActionServer(), object())
    assert calls == []


@pytest.fixture
def dispatch_channel(tmp_path, monkeypatch):
    journal = tmp_path / "goal.json"
    parent, child = socket.socketpair(socket.AF_UNIX, socket.SOCK_STREAM)
    monkeypatch.setenv("ROSCLAW_LIMO_GOAL_RECORD", str(journal))
    monkeypatch.setenv("ROSCLAW_LIMO_DISPATCH_FD", str(child.fileno()))
    monkeypatch.setenv("ROSCLAW_LIMO_DISPATCH_GENERATION", "fixture-guardian-1")
    monkeypatch.setenv("ROSCLAW_LIMO_WORKER_PARENT_PID", str(os.getppid()))
    monkeypatch.setattr(NAVIGATION, "_CANCEL_REQUESTED", False)
    try:
        yield parent, child, journal
    finally:
        parent.close()
        child.close()


def _fake_ros_publish(published, goal_id="goal-owned-by-this-worker"):
    manager = SimpleNamespace(send_goal_fn=lambda message: published.append(message.goal_id.id))
    manager.register_send_goal_fn = lambda callback: setattr(manager, "send_goal_fn", callback)
    server = SimpleNamespace(
        action_client=SimpleNamespace(manager=manager),
        send_goal=lambda _: manager.send_goal_fn(
            SimpleNamespace(goal_id=SimpleNamespace(id=goal_id))
        ),
    )
    return server


@pytest.mark.parametrize(
    "reply",
    [
        "commit",
        "reject",
        "wrong-action",
        "wrong-goal",
        "wrong-generation",
        "bad-json",
        "duplicate-key",
        "expired",
        "overlong-expiry",
        "eof",
        "oversize",
        "split",
        "cancel",
        "stale",
    ],
)
def test_navigation_requires_exact_live_commit_before_publication(
    dispatch_channel, monkeypatch, reply
):
    parent, _child, journal = dispatch_channel
    published = []
    prepared = []
    response_failures = []
    server = _fake_ros_publish(published)
    real_publish = server.action_client.manager.send_goal_fn

    def responder():
        try:
            parent.settimeout(2)
            request = json.loads(parent.makefile("rb").readline())
            assert json.loads(journal.read_text()) == {
                "action_id": "original-action",
                "ros_goal_id": "goal-owned-by-this-worker",
            }
            assert published == []
            prepared.append(request)
            if reply == "eof":
                parent.shutdown(socket.SHUT_WR)
                return
            response = {**request, "type": "commit", "expires_monotonic": time.monotonic() + 0.75}
            if reply == "reject":
                response["type"] = "reject"
                response.pop("expires_monotonic")
            if reply == "wrong-action":
                response["action_id"] = "another-action"
            if reply == "wrong-goal":
                response["ros_goal_id"] = "another-goal"
            if reply == "wrong-generation":
                response["daemon_generation"] = "different-generation"
            if reply == "expired":
                response["expires_monotonic"] = time.monotonic() - 0.1
            if reply == "overlong-expiry":
                response["expires_monotonic"] = time.monotonic() + 10
            if reply == "cancel":
                NAVIGATION._request_cancel()
                response["type"] = "reject"
                response.pop("expires_monotonic")
            frame = json.dumps(response).encode() + b"\n"
            if reply == "bad-json":
                frame = b"not JSON\n"
            if reply == "duplicate-key":
                frame = frame.replace(b'"type": "commit"', b'"type":"reject","type": "commit"')
            if reply == "oversize":
                frame = b" " * 4096 + frame
            if reply == "split":
                parent.sendall(frame[:9])
                parent.sendall(frame[9:])
            else:
                parent.sendall(frame)
        except Exception as exc:
            response_failures.append(exc)

    checks = []

    def require_fresh():
        checks.append(True)
        if reply == "stale":
            raise NAVIGATION.RequestError("stale source before publication")

    thread = threading.Thread(target=responder, daemon=True)
    thread.start()
    try:
        if reply in {"commit", "split"}:
            NAVIGATION._dispatch_goal(
                server,
                object(),
                action_id="original-action",
                check_freshness=require_fresh,
            )
        else:
            with pytest.raises(NAVIGATION.RequestError):
                NAVIGATION._dispatch_goal(
                    server,
                    object(),
                    action_id="original-action",
                    check_freshness=require_fresh,
                )
    finally:
        thread.join(timeout=3)
    assert not thread.is_alive()
    assert not response_failures
    assert prepared == [
        {
            "protocol": "rosclaw.limo.dispatch.v2",
            "type": "prepare",
            "action_id": "original-action",
            "ros_goal_id": "goal-owned-by-this-worker",
            "daemon_generation": "fixture-guardian-1",
        }
    ]
    assert published == (["goal-owned-by-this-worker"] if reply in {"commit", "split"} else [])
    assert checks == ([True] if reply in {"commit", "split", "stale"} else [])
    assert server.action_client.manager.send_goal_fn is real_publish
    assert stat.S_IMODE(journal.stat().st_mode) == 0o600


def test_navigation_refuses_to_publish_without_dispatch_channel(dispatch_channel, monkeypatch):
    _parent, _child, journal = dispatch_channel
    monkeypatch.delenv("ROSCLAW_LIMO_DISPATCH_FD")
    published = []
    with pytest.raises(NAVIGATION.RequestError, match="dispatch channel"):
        NAVIGATION._dispatch_goal(
            _fake_ros_publish(published), object(), action_id="original-action"
        )
    assert published == []
    assert not journal.exists()


def test_navigation_prepare_has_a_bounded_timeout(dispatch_channel, monkeypatch):
    parent, _child, journal = dispatch_channel
    monkeypatch.setattr(NAVIGATION, "DISPATCH_WAIT_SEC", 0.03, raising=False)
    published = []
    with pytest.raises(NAVIGATION.RequestError, match="timed out"):
        NAVIGATION._dispatch_goal(
            _fake_ros_publish(published), object(), action_id="original-action"
        )
    assert json.loads(parent.recv(4096))["type"] == "prepare"
    assert journal.is_file()
    assert not published


def test_navigation_preserves_exact_goal_if_actionlib_raises_after_publish(dispatch_channel):
    parent, _child, _journal = dispatch_channel
    published = []
    server = _fake_ros_publish(published)
    original = server.send_goal

    def interrupted(goal):
        original(goal)
        raise RuntimeError("actionlib lost its goal handle")

    def approve():
        with parent.makefile("rb") as source:
            request = json.loads(source.readline())
        response = {**request, "type": "commit", "expires_monotonic": time.monotonic() + 0.75}
        parent.sendall(json.dumps(response).encode() + b"\n")

    server.send_goal = interrupted
    thread = threading.Thread(target=approve, daemon=True)
    thread.start()
    try:
        with pytest.raises(NAVIGATION.NavigationError, match="lost its goal handle") as error:
            NAVIGATION._dispatch_goal(server, object(), action_id="original-action")
    finally:
        thread.join(timeout=2)
    assert not thread.is_alive()
    assert published == ["goal-owned-by-this-worker"]
    assert error.value.stop_evidence == {
        "ros_goal_id": "goal-owned-by-this-worker",
        "dispatch_uncertain": True,
        "physical_stop_observed": False,
    }


@pytest.mark.parametrize("sensor", ["scan", "odometry", "map transform"])
def test_no_admission_can_distinguish_sensor_freshness(monkeypatch, sensor):
    def stale(request):
        NAVIGATION._timestamp_observation(sensor, SimpleNamespace(to_sec=lambda: 4.0), 10.0, 3.0)

    request = _navigation_request()
    monkeypatch.setattr(NAVIGATION, "_run_ros", stale)
    monkeypatch.setattr(sys, "stdin", StringIO(json.dumps(request)))
    monkeypatch.setattr(sys, "argv", ["worker"])
    reply = NAVIGATION.main()
    assert reply["action_id"] == request["action_id"]
    assert reply["ok"] is False and reply["accepted"] is False
    assert reply["dispatch_phase"] == "PRE_DISPATCH"
    assert reply["sensor"] == sensor.replace(" ", "_")
    assert reply["error_code"] == "PREFLIGHT_EVIDENCE_STALE"


def test_navigation_preflight_rejects_stale_sensor_stamp() -> None:
    message = SimpleNamespace(header=SimpleNamespace(stamp=SimpleNamespace(to_sec=lambda: 8.0)))
    with pytest.raises(NAVIGATION.RequestError, match="odometry.*stale"):
        NAVIGATION._preflight_observation("odometry", message, 12.0, 3.0)


def test_navigation_cannot_dispatch_without_durable_goal_directory(dispatch_channel, monkeypatch):
    published = []
    original_fsync = NAVIGATION.os.fsync

    def fail_directory_sync(descriptor):
        if stat.S_ISDIR(os.fstat(descriptor).st_mode):
            raise OSError("injected directory sync failure")
        original_fsync(descriptor)

    monkeypatch.setattr(NAVIGATION.os, "fsync", fail_directory_sync)
    manager = SimpleNamespace(send_goal_fn=published.append)
    manager.register_send_goal_fn = lambda callback: setattr(manager, "send_goal_fn", callback)
    server = SimpleNamespace(
        action_client=SimpleNamespace(manager=manager),
        send_goal=lambda _: manager.send_goal_fn(
            SimpleNamespace(goal_id=SimpleNamespace(id="goal-without-journal"))
        ),
    )

    with pytest.raises(OSError, match="directory sync failure"):
        NAVIGATION._dispatch_goal(server, object(), action_id="original-action")
    assert published == []


def test_navigation_preflight_records_ros_source_age() -> None:
    message = SimpleNamespace(header=SimpleNamespace(stamp=SimpleNamespace(to_sec=lambda: 10.0)))
    assert NAVIGATION._preflight_observation("scan", message, 12.0, 4.0) == {
        "clock_domain": "ros",
        "source_time_sec": 10.0,
        "checked_time_sec": 12.0,
        "age_sec": 2.0,
    }


@pytest.mark.parametrize("tf_time", [0.0, 15.5, 21.0])
def test_navigation_preflight_refuses_invalid_map_transform_before_dispatch(tf_time: float) -> None:
    scan_stamp = SimpleNamespace(to_sec=lambda: 19.0)
    scan = SimpleNamespace(header=SimpleNamespace(stamp=scan_stamp))
    bad_stamp = SimpleNamespace(to_sec=lambda: tf_time)
    with pytest.raises(NAVIGATION.RequestError, match="preflight map transform"):
        NAVIGATION._navigation_source_observations(scan, scan, bad_stamp, 20.0)


def test_navigation_preflight_uses_the_transforms_it_timestamps() -> None:
    lookups = []
    # The AMCL map->odom edge can be postdated. The composed chain is
    # observed at the earlier odometry timestamp and both lookups use it.
    stamps = {
        "odom": SimpleNamespace(to_sec=lambda: 20.1),
        "base_link": SimpleNamespace(to_sec=lambda: 19.0),
    }
    listener = SimpleNamespace(
        getLatestCommonTime=lambda parent, child: stamps[child],
        lookupTransform=lambda *args: lookups.append(args) or (args[1],),
    )
    scan = SimpleNamespace(header=SimpleNamespace(stamp=stamps["base_link"]))

    odom, base_link, observed_stamp = NAVIGATION._read_preflight_map_transforms(listener)
    evidence = NAVIGATION._navigation_source_observations(scan, scan, observed_stamp, 20.0)

    assert (odom, base_link) == (("odom",), ("base_link",))
    assert lookups == [("map", frame, stamps["base_link"]) for frame in stamps]
    assert evidence["map_transform"]["source_time_sec"] == 19.0
    assert evidence["map_transform"]["age_sec"] == 1.0


@pytest.mark.parametrize(
    "map_stamp,code",
    [
        (15.0, "PREFLIGHT_EVIDENCE_STALE"),
        (None, "CAPABILITY_READINESS_UNAVAILABLE"),
        (0.0, "CAPABILITY_READINESS_UNAVAILABLE"),
        (20.1, "CAPABILITY_READINESS_UNAVAILABLE"),
    ],
)
def test_preflight_distinguishes_old_map_edge_from_missing_chain(
    monkeypatch, map_stamp, code
) -> None:
    def get_time(parent, child):
        if child == "base_link" or map_stamp is None:
            raise LookupError("no time overlap")
        return SimpleNamespace(to_sec=lambda: map_stamp)

    times = iter([0.0, 0.1, 2.1, 2.2, 2.3])
    monkeypatch.setattr(NAVIGATION, "_wall_now", lambda: next(times))
    listener = SimpleNamespace(getLatestCommonTime=get_time)
    rospy = SimpleNamespace(ROSException=RuntimeError, is_shutdown=lambda: False)
    freshness = SimpleNamespace(require_clock=lambda: 20.0)
    with pytest.raises(NAVIGATION.SensorError) as caught:
        NAVIGATION._wait_for_preflight_map_transforms(
            listener, SimpleNamespace(Exception=LookupError), rospy, freshness
        )
    assert caught.value.code == code
    assert caught.value.sensor == "map_transform"


def test_preflight_rechecks_owner_during_transform_wait(monkeypatch) -> None:
    failed = []

    def lookup(*args):
        failed.append(args)
        raise LookupError("not connected")

    monkeypatch.setattr(NAVIGATION, "_owner_is_alive", lambda: not failed)
    listener = SimpleNamespace(getLatestCommonTime=lookup)
    rospy = SimpleNamespace(ROSException=RuntimeError, is_shutdown=lambda: False)
    freshness = SimpleNamespace(require_clock=lambda: 20.0)
    with pytest.raises(NAVIGATION.RequestError, match="lost its daemon owner"):
        NAVIGATION._wait_for_preflight_map_transforms(
            listener, SimpleNamespace(Exception=LookupError), rospy, freshness
        )


@pytest.mark.parametrize("tf_time", [13.0, 19.0, 21.0])
def test_navigation_final_transform_requires_fresh_post_dispatch_timestamp(tf_time: float) -> None:
    calls = []
    stamp = SimpleNamespace(to_sec=lambda: tf_time)
    listener = SimpleNamespace(
        getLatestCommonTime=lambda *_: stamp,
        lookupTransform=lambda *args: calls.append(args),
    )
    rospy = SimpleNamespace(Time=SimpleNamespace(now=lambda: SimpleNamespace(to_sec=lambda: 20.0)))

    with pytest.raises(NAVIGATION.RequestError, match="final map transform"):
        NAVIGATION._final_map_transform(rospy, listener, 19.5, 19.75, NAVIGATION._wall_now() + 0.5)
    assert calls == []


def test_navigation_final_transform_reads_exact_time_recorded_in_evidence() -> None:
    calls = []
    stamp = SimpleNamespace(to_sec=lambda: 19.75)
    listener = SimpleNamespace(
        getLatestCommonTime=lambda *_: stamp,
        lookupTransform=lambda *args: calls.append(args) or "pose",
    )
    rospy = SimpleNamespace(Time=SimpleNamespace(now=lambda: SimpleNamespace(to_sec=lambda: 20.0)))

    pose, evidence = NAVIGATION._final_map_transform(
        rospy, listener, 19.5, 19.75, NAVIGATION._wall_now() + 0.5
    )

    assert pose == "pose"
    assert calls == [("map", "base_link", stamp)]
    assert evidence["source_time_sec"] == 19.75
    assert evidence["age_sec"] == 0.25


@pytest.mark.parametrize(
    ("planner", "status_peer", "status_goal", "terminal"),
    [
        (True, "/move_base", "owned", 2),
        (False, "/move_base", "owned", None),
        (True, "/monitor", "owned", None),
        (True, "/move_base", "previous", None),
    ],
)
def test_recovery_targets_a_connected_planner_and_checks_its_exact_status(
    monkeypatch, planner, status_peer, status_goal, terminal
):
    clock = [20.0]
    sent = []
    callback = []

    def sleep(dt):
        clock[0] += dt
        if sent:
            callback[0](
                SimpleNamespace(
                    _connection_header={"callerid": status_peer},
                    status_list=[
                        SimpleNamespace(goal_id=SimpleNamespace(id=status_goal), status=2)
                    ],
                )
            )

    monkeypatch.setattr(NAVIGATION, "_wall_now", lambda: clock[0])
    monkeypatch.setattr(NAVIGATION.time, "sleep", sleep)
    monkeypatch.setattr(NAVIGATION, "_post_terminal_stopped_odometry", lambda *_: (None, None))
    monkeypatch.setitem(
        sys.modules,
        "rospy",
        SimpleNamespace(
            init_node=lambda *args, **kw: None,
            Subscriber=lambda *args, **kw: (
                callback.append(args[2]) or SimpleNamespace(unregister=lambda: None)
            ),
            is_shutdown=lambda: False,
            Time=type(
                "Time",
                (),
                {
                    "__init__": lambda self, value: None,
                    "now": lambda: SimpleNamespace(to_sec=lambda: clock[0]),
                },
            ),
        ),
    )
    # A read-only listener is the first subscriber. Delivery to it alone
    # cannot cancel the goal on the action server.
    cancel = SimpleNamespace(
        get_num_connections=lambda: 1,
        impl=SimpleNamespace(
            has_connection=lambda peer: planner and peer == "/move_base" and clock[0] >= 20.3
        ),
        publish=lambda msg: sent.append((clock[0], msg.id)),
    )
    monkeypatch.setitem(
        sys.modules,
        "actionlib",
        SimpleNamespace(ActionClient=lambda *_: SimpleNamespace(pub_cancel=cancel)),
    )
    for name, types in [
        ("actionlib_msgs", {"GoalID": SimpleNamespace, "GoalStatusArray": object}),
        ("move_base_msgs", {"MoveBaseAction": object}),
        ("nav_msgs", {"Odometry": object}),
    ]:
        monkeypatch.setitem(sys.modules, name + ".msg", SimpleNamespace(**types))
    reply = NAVIGATION._recover_owned_goal({"action_id": "test-action", "ros_goal_id": "owned"})
    if planner:
        assert len(sent) == 1 and sent[0][0] >= 20.3 and sent[0][1] == "owned"
    else:
        assert not sent
    assert reply["cancel_requested"] is planner
    assert reply["ros_goal_terminal_state"] == terminal
    assert reply["ros_goal_cancel_confirmed"] is (terminal == 2)
    assert reply["physical_stop_observed"] is False
    assert clock[0] < 23.0


@pytest.mark.parametrize("catch_up", [False, True])
def test_navigation_final_transform_waits_for_stopped_odometry(monkeypatch, catch_up):
    clock = [70.0]
    monkeypatch.setattr(NAVIGATION, "_wall_now", lambda: clock[0])
    monkeypatch.setattr(
        NAVIGATION.time, "sleep", lambda delay: clock.__setitem__(0, clock[0] + delay)
    )
    monkeypatch.setattr(NAVIGATION, "_owner_is_alive", lambda: True)
    monkeypatch.setattr(NAVIGATION, "_CANCEL_REQUESTED", False)
    seen = []

    def latest(*args):
        value = 19.9 if catch_up and clock[0] > 70.02 else 19.6
        return SimpleNamespace(to_sec=lambda: value)

    listener = SimpleNamespace(
        getLatestCommonTime=latest,
        lookupTransform=lambda *args: seen.append(args[-1].to_sec()) or "pose",
    )
    rospy = SimpleNamespace(
        Time=SimpleNamespace(now=lambda: SimpleNamespace(to_sec=lambda: 20.0)),
        is_shutdown=lambda: False,
    )
    if catch_up:
        pose, measured = NAVIGATION._final_map_transform(rospy, listener, 19.5, 19.9, 70.3)
        assert pose == "pose" and measured["source_time_sec"] == 19.9 and seen == [19.9]
    else:
        with pytest.raises(NAVIGATION.RequestError, match="stopped odometry"):
            NAVIGATION._final_map_transform(rospy, listener, 19.5, 19.9, 70.3)
        assert not seen
    assert 70.0 < clock[0] <= 70.301


def test_navigation_result_is_wall_bounded_when_ros_clock_is_frozen(monkeypatch) -> None:
    clock = iter([0.0, 0.0, 0.1, 0.2])
    monkeypatch.setattr(NAVIGATION, "_wall_now", lambda: next(clock), raising=False)
    monkeypatch.setattr(NAVIGATION.time, "sleep", lambda _: None)
    monkeypatch.setattr(NAVIGATION, "_CANCEL_REQUESTED", False)
    rospy = SimpleNamespace(is_shutdown=lambda: False)
    server = SimpleNamespace(get_state=lambda: 1, get_result=lambda: None)
    watchdog = SimpleNamespace(commanded_without_motion=lambda: False)

    assert NAVIGATION._wait_for_navigation_result(rospy, server, 0.2, watchdog) == "timeout"


def test_navigation_refuses_dispatch_and_wakes_wait_when_owner_exits(monkeypatch) -> None:
    monkeypatch.setenv("ROSCLAW_LIMO_WORKER_PARENT_PID", "105")
    monkeypatch.setattr(NAVIGATION.os, "getppid", lambda: 1)
    monkeypatch.setattr(NAVIGATION, "_CANCEL_REQUESTED", False)
    server = SimpleNamespace()
    rospy = SimpleNamespace(is_shutdown=lambda: False)
    watchdog = SimpleNamespace(commanded_without_motion=lambda: False)

    with pytest.raises(NAVIGATION.RequestError, match="owner.*before.*dispatch"):
        NAVIGATION._dispatch_goal(server, object())
    assert NAVIGATION._wait_for_navigation_result(rospy, server, 10.0, watchdog) == "interrupted"


@pytest.mark.parametrize(("state", "confirmed"), [(2, True), (8, True), (3, False), (9, False)])
def test_navigation_stop_evidence_distinguishes_goal_result_from_odometry(
    monkeypatch, state: int, confirmed: bool
) -> None:
    calls = []
    goal_id = SimpleNamespace(id="ros-goal-owned-by-worker")
    server = SimpleNamespace(
        gh=SimpleNamespace(
            comm_state_machine=SimpleNamespace(action_goal=SimpleNamespace(goal_id=goal_id))
        ),
        cancel_goal=lambda: calls.append("cancel_goal"),
        get_state=lambda: state,
        get_result=lambda: object() if state != 9 else None,
    )
    rospy = SimpleNamespace(
        is_shutdown=lambda: False,
        Time=SimpleNamespace(now=lambda: SimpleNamespace(to_sec=lambda: 30.0)),
    )
    samples = []
    for source_time in (29.0, 30.1, 30.1, 30.2):
        sample = _navigation_message()
        sample.header.stamp = SimpleNamespace(to_sec=lambda value=source_time: value)
        samples.append(sample)
    messages = iter(samples)
    rospy.ROSException = type("ROSException", (Exception,), {})
    # Each polling read uses a wall clock even when ROS time is held still.
    wall_clock = iter(index / 100.0 for index in range(500))
    monkeypatch.setattr(NAVIGATION, "_wall_now", lambda: next(wall_clock), raising=False)
    rospy.Time.now = lambda: SimpleNamespace(to_sec=lambda: 30.2 if calls.count("odom") else 30.0)

    def receive(*_args, **_kwargs):
        calls.append("odom")
        return next(messages)

    rospy.wait_for_message = receive

    evidence = NAVIGATION._cancel_goal_and_confirm_stop(rospy, server, object(), 2.0)

    assert calls[0] == "cancel_goal"
    assert evidence["ros_goal_id"] == goal_id.id
    assert evidence["ros_goal_cancel_confirmed"] is confirmed
    assert evidence["ros_goal_terminal_state"] == (None if state == 9 else state)
    assert evidence["physical_stop_observed"] is False
    if state == 9:
        assert evidence["stopped_odometry"] is None
        assert calls == ["cancel_goal"]
    else:
        assert evidence["stopped_odometry"]["source_time_sec"] == 30.2
        assert evidence["stopped_odometry"]["first_stopped_source_time_sec"] == 30.1
        assert evidence["stopped_odometry"]["terminal_ros_time_sec"] == 30.0
        assert calls.count("odom") == 4


def test_active_tf_loss_blocks_next_controller_lease(monkeypatch) -> None:
    ros_sec = 20.0
    monkeypatch.setattr(NAVIGATION, "_wall_now", lambda: 100.0)
    monkeypatch.setattr(NAVIGATION, "_owner_is_alive", lambda: True)
    monkeypatch.setattr(NAVIGATION, "_CANCEL_REQUESTED", False)
    clock = SimpleNamespace(now=lambda: SimpleNamespace(to_sec=lambda: ros_sec))
    rospy = SimpleNamespace(Time=clock, is_shutdown=lambda: False)
    stamp = SimpleNamespace(to_sec=lambda: 19.9)
    message = SimpleNamespace(header=SimpleNamespace(stamp=stamp))
    freshness = NAVIGATION.NavigationFreshness(rospy)
    freshness.seed(NAVIGATION._navigation_source_observations(message, message, stamp, ros_sec))
    observed = []

    def missing_tf(_, __):
        raise RuntimeError("no map -> base_link chain")

    tf_listener = SimpleNamespace(getLatestCommonTime=missing_tf)
    server = SimpleNamespace(get_state=lambda: 1)
    watchdog = SimpleNamespace(commanded_without_motion=lambda: False)
    controller = SimpleNamespace(boot_id="boot-a", advance=lambda *args: observed.append(args))
    gate = SimpleNamespace(available_epoch=lambda: "boot-a")

    with pytest.raises(NAVIGATION.RequestError, match="active map transform is unavailable"):
        NAVIGATION._wait_for_navigation_result(
            rospy, server, 120.0, watchdog, controller, gate, freshness, tf_listener
        )

    assert observed == []


@pytest.mark.parametrize(
    ("ros_after", "local_after", "reason"),
    [
        (19.5, 100.1, "moved backwards"),
        (20.0, 101.0, "stopped advancing"),
        (25.0, 100.1, "jumped forwards"),
    ],
)
def test_active_navigation_invalidates_the_clock_epoch(monkeypatch, ros_after, local_after, reason):
    clock = {"ros": 20.0, "local": 100.0}
    monkeypatch.setattr(NAVIGATION, "_wall_now", lambda: clock["local"])
    rospy = SimpleNamespace(
        Time=SimpleNamespace(
            now=lambda: SimpleNamespace(to_sec=lambda: clock["ros"]),
        )
    )
    freshness = NAVIGATION.NavigationFreshness(rospy)
    clock.update(ros=ros_after, local=local_after)
    with pytest.raises(NAVIGATION.RequestError, match=reason):
        freshness.require_clock()

    # A later number in the old range cannot restore an invalidated action.
    clock.update(ros=20.2, local=101.1)
    with pytest.raises(NAVIGATION.RequestError, match=reason):
        freshness.require_clock()


def _laser(sec, **changes):
    fields = {
        "header": SimpleNamespace(stamp=SimpleNamespace(to_sec=lambda: sec), frame_id="laser_link"),
        "angle_min": -1.0,
        "angle_max": 1.0,
        "angle_increment": 0.5,
        "range_min": 0.05,
        "range_max": 10.0,
        "ranges": [0.0, 1.0, float("inf"), 1.0, 0.0],
    }
    return SimpleNamespace(**{**fields, **changes})


@pytest.mark.parametrize(
    "changes",
    [
        {"ranges": []},
        {"ranges": [float("nan")] * 5},
        {"ranges": [0.0] * 5},
        {"ranges": [0.0, 0.0, 1.0, 0.0, 0.0]},
        {"ranges": [1.0, 0.0, 0.0, 0.0, 1.0]},
        {"ranges": [1.0, 1.0, -float("inf"), 1.0, 1.0]},
        {"ranges": [1.0, 1.0, 0.2, 1.0, 1.0]},
        {"ranges": [1.0, 1.0, 0.02, 1.0, 1.0]},
        {"ranges": [1.0] * 8200},
        {"ranges": [1.0, False, 1.0, 1.0, 1.0]},
        {"angle_increment": 0.0},
        {"angle_max": float("nan")},
        {"angle_min": -2.0},
        {"range_min": -0.001},
        {"range_max": 0.02},
        {"header": SimpleNamespace(stamp=SimpleNamespace(to_sec=lambda: 19.9), frame_id="odom")},
    ],
)
def test_laser_quality_blocks_preflight_and_invalidates_active_sample(monkeypatch, changes):
    monkeypatch.setattr(NAVIGATION, "_wall_now", lambda: 100.0)
    rospy = SimpleNamespace(Time=SimpleNamespace(now=lambda: SimpleNamespace(to_sec=lambda: 20.0)))
    freshness = NAVIGATION.NavigationFreshness(rospy)
    bad = _laser(19.9, **changes)
    assert not freshness.observe("scan", bad)
    assert not freshness.observe("scan", _laser(19.99))
    with pytest.raises(NAVIGATION.RequestError, match="scan"):
        freshness.require_sources(lambda: _laser(19.99).header.stamp)
    with pytest.raises(NAVIGATION.SensorError) as error:
        NAVIGATION._scan_quality(bad)
    assert error.value.sensor == "scan"
    assert error.value.code == "CAPABILITY_READINESS_UNAVAILABLE"


def test_navigation_preserves_scan_latency_while_detecting_silence(monkeypatch):
    clock = [20.0]
    monkeypatch.setattr(NAVIGATION, "_wall_now", lambda: clock[0] + 50)
    rospy = SimpleNamespace(
        Time=SimpleNamespace(now=lambda: SimpleNamespace(to_sec=lambda: clock[0]))
    )
    freshness = NAVIGATION.NavigationFreshness(rospy)
    for i in range(24):
        clock[0] = 20.0 + i / 8
        assert freshness.observe("scan", _laser(clock[0] - 2.2))
        assert freshness.observe("odometry", _laser(clock[0] - 0.1))
        freshness.require_sources(lambda: _laser(clock[0] - 0.2).header.stamp)
    for _ in range(3):
        clock[0] += 0.125
        assert freshness.observe("odometry", _laser(clock[0] - 0.1))
        freshness.require_sources(lambda: _laser(clock[0] - 0.2).header.stamp)
    clock[0] += 0.125
    assert freshness.observe("odometry", _laser(clock[0] - 0.1))
    with pytest.raises(NAVIGATION.RequestError, match="active scan did not advance"):
        freshness.require_sources(lambda: _laser(clock[0] - 0.2).header.stamp)


@pytest.mark.parametrize("stale", ["scan", "odometry", "map transform"])
def test_late_resume_cannot_hide_source_stall_between_renewals(monkeypatch, stale):
    clock = [20.0]
    monkeypatch.setattr(NAVIGATION, "_wall_now", lambda: clock[0])
    rospy = SimpleNamespace(
        Time=SimpleNamespace(now=lambda: SimpleNamespace(to_sec=lambda: clock[0]))
    )
    freshness = NAVIGATION.NavigationFreshness(rospy)
    for now in (20.0, 20.22, 20.46, 20.53):
        clock[0] = now

        def sample(name, now=now):
            return _laser(19.9 if name == stale and now < 20.5 else now - 0.05)

        for name in ("odometry", "scan"):
            freshness.observe(name, sample(name))
        if now < 20.5:
            freshness.require_sources(lambda: sample("map transform").header.stamp)
    with pytest.raises(NAVIGATION.RequestError, match=f"active {stale} did not advance"):
        freshness.require_sources(lambda: sample("map transform").header.stamp)


def test_stopped_verifier_does_not_treat_its_own_wait_as_missing_tf(monkeypatch):
    clock = [20.0]
    monkeypatch.setattr(NAVIGATION, "_wall_now", lambda: clock[0])
    rospy = SimpleNamespace(
        Time=SimpleNamespace(now=lambda: SimpleNamespace(to_sec=lambda: clock[0]))
    )
    freshness = NAVIGATION.NavigationFreshness(rospy)
    first = _laser(19.9)
    freshness.seed(
        NAVIGATION._navigation_source_observations(first, first, first.header.stamp, 20.0)
    )
    for i in range(1, 7):
        clock[0] = 20.0 + i / 8
        for name in ("scan", "odometry"):
            assert freshness.observe(name, _laser(clock[0] - 0.1))
    freshness.require_sources(lambda: _laser(20.7).header.stamp, after_stop=True)
    with pytest.raises(NAVIGATION.RequestError, match="moved backwards"):
        freshness.require_sources(lambda: first.header.stamp, after_stop=True)


@pytest.mark.parametrize("silent", ["scan", "odometry", "map transform", None])
def test_first_sample_alone_cannot_launch_navigation(monkeypatch, silent):
    clock = [20.0]
    monkeypatch.setattr(NAVIGATION, "_wall_now", lambda: clock[0])
    monkeypatch.setattr(NAVIGATION, "_require_dispatch_owner", lambda: None)
    rospy = SimpleNamespace(
        Time=SimpleNamespace(now=lambda: SimpleNamespace(to_sec=lambda: clock[0])),
        is_shutdown=lambda: False,
    )
    freshness = NAVIGATION.NavigationFreshness(rospy)
    first = _laser(19.9)
    observations = NAVIGATION._navigation_source_observations(
        first, first, first.header.stamp, 20.0
    )
    freshness.seed(observations)

    def advance(dt):
        clock[0] += dt
        for name in ("scan", "odometry"):
            if name != silent and clock[0] >= 20.125:
                freshness.observe(name, _laser(clock[0] - 0.05))

    def latest():
        return (
            first.header.stamp
            if silent == "map transform"
            else _laser(clock[0] - 0.05).header.stamp
        )

    monkeypatch.setattr(NAVIGATION.time, "sleep", advance)
    if silent:
        with pytest.raises(NAVIGATION.SensorError) as exc:
            freshness.await_progress(latest, observations)
        assert exc.value.sensor == silent.replace(" ", "_")
        assert exc.value.code == "PREFLIGHT_EVIDENCE_STALE"
        assert 20.5 <= clock[0] < 20.6
    else:
        freshness.await_progress(latest, observations)
        assert 20.125 <= clock[0] < 20.25


@pytest.mark.parametrize(
    ("stale_source", "expiry"), [("odometry", 0.5), ("scan", 0.5), ("map transform", 0.5)]
)
def test_replayed_sources_do_not_extend_active_navigation(monkeypatch, stale_source, expiry):
    clock = {"ros": 20.0, "local": 100.0}
    monkeypatch.setattr(NAVIGATION, "_wall_now", lambda: clock["local"])
    rospy = SimpleNamespace(
        Time=SimpleNamespace(
            now=lambda: SimpleNamespace(to_sec=lambda: clock["ros"]),
        )
    )

    def stamp(value):
        return SimpleNamespace(to_sec=lambda: value)

    def sample(value):
        return _laser(value)

    def latest():
        return stamp(19.9 if stale_source == "map transform" else clock["ros"] - 0.01)

    initial = sample(19.9)
    freshness = NAVIGATION.NavigationFreshness(rospy)
    freshness.seed(NAVIGATION._navigation_source_observations(initial, initial, stamp(19.9), 20.0))
    for step in range(1, int(expiry * 4) + 1):
        clock.update(ros=20.0 + step / 8, local=100.0 + step / 4)
        for source in ("odometry", "scan"):
            message = (
                sample(19.8 if step % 2 else 19.9)
                if source == stale_source
                else sample(clock["ros"] - 0.02)
            )
            accepted = freshness.observe(source, message)
            assert accepted == (source != stale_source)
        if clock["local"] < 100.0 + expiry:
            freshness.require_sources(latest)

    with pytest.raises(NAVIGATION.RequestError, match=f"active {stale_source} did not advance"):
        freshness.require_sources(latest)


@pytest.mark.parametrize("source", ["odometry", "scan"])
@pytest.mark.parametrize("invalid", [None, 0, float("nan"), 10.0])
def test_active_stale_sensor_cannot_be_hidden_by_last_good_frame(monkeypatch, source, invalid):
    monkeypatch.setattr(NAVIGATION, "_wall_now", lambda: 100.0)
    rospy = SimpleNamespace(
        Time=SimpleNamespace(now=lambda: SimpleNamespace(to_sec=lambda: 20.0)),
    )

    def stamp(t):
        return SimpleNamespace(to_sec=lambda: t)

    def message(t):
        return SimpleNamespace(header=SimpleNamespace(stamp=stamp(t)))

    freshness = NAVIGATION.NavigationFreshness(rospy)
    initial = message(19.9)
    freshness.seed(NAVIGATION._navigation_source_observations(initial, initial, stamp(19.9), 20.0))
    assert not freshness.observe(source, message(invalid) if invalid is not None else object())
    freshness.observe(source, message(19.99))
    with pytest.raises(NAVIGATION.RequestError, match="active " + source):
        freshness.require_sources(lambda: stamp(19.99))


def test_future_observation_invalidates_active_navigation(monkeypatch):
    monkeypatch.setattr(NAVIGATION, "_wall_now", lambda: 100.0)
    clock = {"ros": 20.0}
    rospy = SimpleNamespace(
        Time=SimpleNamespace(
            now=lambda: SimpleNamespace(to_sec=lambda: clock["ros"]),
        )
    )
    freshness = NAVIGATION.NavigationFreshness(rospy)
    future = SimpleNamespace(header=SimpleNamespace(stamp=SimpleNamespace(to_sec=lambda: 20.1)))
    assert not freshness.observe("scan", future)
    clock["ros"] = 20.2
    with pytest.raises(NAVIGATION.RequestError, match="active scan timestamp is outside"):
        freshness.require_sources(lambda: SimpleNamespace(to_sec=lambda: 20.19))


def test_clock_rollback_retains_exact_cancel_result_without_odometry(monkeypatch):
    calls = []
    clock = {"ros": 30.0, "local": 100.0}
    monkeypatch.setattr(NAVIGATION, "_wall_now", lambda: clock["local"])
    rospy = SimpleNamespace(
        is_shutdown=lambda: False,
        Time=SimpleNamespace(now=lambda: SimpleNamespace(to_sec=lambda: clock["ros"])),
        wait_for_message=lambda *_args, **_kwargs: pytest.fail("ROS epoch was invalidated"),
    )
    freshness = NAVIGATION.NavigationFreshness(rospy)
    clock.update(ros=12.0, local=100.1)
    with pytest.raises(NAVIGATION.RequestError, match="ROS clock moved backwards"):
        freshness.require_clock()

    goal = SimpleNamespace(goal_id=SimpleNamespace(id="the-recorded-goal"))
    server = SimpleNamespace(
        gh=SimpleNamespace(comm_state_machine=SimpleNamespace(action_goal=goal)),
        cancel_goal=lambda: calls.append("cancel"),
        get_state=lambda: 2,
        get_result=object,
    )
    evidence = NAVIGATION._cancel_goal_and_confirm_stop(
        rospy, server, object(), 2.0, freshness=freshness
    )

    assert calls == ["cancel"]
    assert evidence["ros_goal_id"] == "the-recorded-goal"
    assert evidence["ros_goal_cancel_confirmed"] is True
    assert evidence["stopped_odometry"] is None
    assert evidence["physical_stop_observed"] is False
