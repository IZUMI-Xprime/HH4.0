"""Direct simulator model tests (deterministic, no HTTP server).

These tests exercise the protocol-compatible SimulatedHand used when no
hardware is connected. All data is simulated and labelled simulated=true.
"""

from __future__ import annotations

import math
import sys
from pathlib import Path

import pytest
import yaml

REPO_ROOT = Path(__file__).resolve().parents[2]
BACKEND_DIR = REPO_ROOT / "dashboard" / "backend"
if str(BACKEND_DIR) not in sys.path:
    sys.path.insert(0, str(BACKEND_DIR))

from persistence import compute_finger_health  # noqa: E402
from sim_hand import (  # noqa: E402
    ADC_FULL_SCALE,
    BUILTIN_GESTURES,
    SHUNT_OHMS,
    SimulatedHand,
)

CONFIG_PATH = REPO_ROOT / "shared" / "finger_config.yaml"


def make_hand() -> SimulatedHand:
    return SimulatedHand(CONFIG_PATH)


def setup_manual(sim: SimulatedHand, now_ms: int = 0, grip: str = "firm") -> None:
    assert sim.handle_command({"command": "SET_MODE", "mode": "MANUAL"}, now_ms)["ok"]
    assert sim.handle_command({"command": "ENABLE", "finger": 0}, now_ms)["ok"]
    assert sim.handle_command({"command": "SET_GRIP_PROFILE", "finger": 0, "profile": grip}, now_ms)["ok"]


def tick_until(sim: SimulatedHand, predicate, start_ms: int = 0, dt: float = 0.01, max_steps: int = 5000):
    now = start_ms
    for _ in range(max_steps):
        now += int(dt * 1000)
        sim.tick(dt, now)
        if predicate():
            return now
    raise AssertionError("condition not reached within step budget")


def test_simulator_configuration_and_telemetry_contract():
    sim = make_hand()
    assert len(sim.fingers) == 5
    assert [f.id for f in sim.fingers] == [1, 2, 3, 4, 5]
    assert len({f.cfg["servo_gpio"] for f in sim.fingers}) == 5
    assert len({f.cfg["current_gpio"] for f in sim.fingers}) == 5
    assert len({f.cfg["input_gpio"] for f in sim.fingers}) == 5
    assert [f.cfg["servo_gpio"] for f in sim.fingers] == [9, 15, 16, 0, 7]
    assert [f.cfg["current_gpio"] for f in sim.fingers] == [3, 4, 5, 2, 1]
    assert [f.cfg["input_gpio"] for f in sim.fingers] == [8, 6, 17, 18, 14]
    for f in sim.fingers:
        assert f.open_angle >= f.min_angle and f.open_angle <= f.max_angle
        assert f.closed_angle >= f.min_angle and f.closed_angle <= f.max_angle
        assert f.warn_current < f.max_current < 0.88  # shunt resistor power margin
    t = sim.telemetry(0)
    assert t["simulated"] is True
    assert t["mode"] == "SAFE"
    assert t["estop"] is False
    assert t["configured_fingers"] == 5
    assert t["position_feedback_available"] is False
    assert t["position_feedback_source"] == "none"
    assert len(t["fingers"]) == 5
    for f in t["fingers"]:
        assert f["position_feedback"] == "open_loop_trajectory"
        assert f["commanded_position"] == f["estimated_position"]
        assert f["estimated_force_n"] is None
        assert f["force_calibrated"] is False
        assert f["available"] is True
        assert f["enabled"] is False and f["relaxed"] is True
    # HELLO/GET_CONFIG expose the same hardware facts as the firmware.
    hello = sim.handle_command({"command": "HELLO"}, 0)
    assert hello["simulated"] is True and hello["fingers"] == 5
    cfg = sim.handle_command({"command": "GET_CONFIG"}, 0)["config"]
    assert cfg["adc"]["resolution_bits"] == 12
    assert cfg["adc"]["full_scale_volts"] == pytest.approx(1.9)
    assert cfg["wiring"]["shunt_bank_ohms"] == pytest.approx(SHUNT_OHMS)
    assert cfg["wiring"]["led_gpio"] == 23
    assert cfg["wiring"]["i2c_available"] is False
    assert cfg["wiring"]["servo_gpio"] == [9, 15, 16, 0, 7]
    assert cfg["wiring"]["current_gpio"] == [3, 4, 5, 2, 1]
    assert cfg["wiring"]["input_gpio"] == [8, 6, 17, 18, 14]


def test_motion_profiles_are_smooth_monotonic_and_independent():
    sim = make_hand()
    setup_manual(sim)
    profiles = ["linear", "trapezoid", "scurve"]
    for i, profile in enumerate(profiles):
        assert sim.handle_command({"command": "SET_PROFILE", "finger": i + 1, "profile": profile}, 0)["ok"]
    # Use the same target delta for the three profiled fingers.
    targets = [170.0, 170.0, 170.0, 172.0, 172.0]
    assert sim.handle_command({"command": "SET_POSITIONS", "positions": targets}, 0)["ok"]
    starts = [f.position for f in sim.fingers]
    first_steps = [None] * 5
    prev = list(starts)
    now = 0
    for _ in range(4000):
        now += 10
        sim.tick(0.01, now)
        for i, f in enumerate(sim.fingers):
            assert f.position <= starts[i] + 1e-6 or f.position >= starts[i] - 1e-6
            # Moving toward a lower target: never below target, never above start.
            assert f.min_angle - 1e-6 <= f.position <= f.max_angle + 1e-6
            assert f.position >= targets[i] - 1e-3
            if first_steps[i] is None:
                first_steps[i] = abs(f.position - prev[i])
            prev[i] = f.position
        if all(abs(f.position - tgt) < 1e-3 and not f.moving for f, tgt in zip(sim.fingers, targets)):
            break
    else:
        pytest.fail("simulated fingers did not reach targets")
    for f, tgt in zip(sim.fingers, targets):
        assert f.position == pytest.approx(tgt, abs=1e-3)
        assert f.profile in profiles
    # Linear starts at full speed; trapezoid/S-curve ramp up softly.
    assert first_steps[0] == pytest.approx(sim.fingers[0].speed_limit * 0.01, rel=0.05)
    assert first_steps[1] < first_steps[0]
    assert first_steps[2] < first_steps[0]
    # Finger 4/5 were not commanded to a profile change and kept trapezoid.
    assert sim.fingers[3].profile == "trapezoid" and sim.fingers[4].profile == "trapezoid"


def test_jog_clamping_and_per_finger_limits():
    sim = make_hand()
    setup_manual(sim)
    f = sim.fingers[1]
    assert sim.handle_command({"command": "SET_POSITION", "finger": 2, "position": 155.0}, 0)["ok"]
    expected = 155.0
    for inc in (0.5, 1.0, 2.0, 5.0, 10.0, -0.5, -1.0, -2.0, -5.0, -10.0):
        r = sim.handle_command({"command": "JOG", "finger": 2, "delta": inc}, 0)
        expected += inc
        assert r["ok"] and r["value"] == pytest.approx(expected)
        assert f.target == pytest.approx(expected)
    r = sim.handle_command({"command": "JOG", "finger": 2, "delta": 180}, 0)
    assert r["ok"] and r["value"] == pytest.approx(f.max_angle)
    r = sim.handle_command({"command": "JOG", "finger": 2, "delta": -180}, 0)
    assert r["ok"] and r["value"] == pytest.approx(f.min_angle)
    r = sim.handle_command({"command": "JOG", "finger": 2, "delta": 180.5}, 0)
    assert not r["ok"] and r["code"] == "OUT_OF_RANGE"
    # All fingers default to 140-180 deg limits (40 deg servo swing) with per-finger speed limits.
    assert all((fi.min_angle, fi.max_angle) == (140.0, 180.0) for fi in sim.fingers)
    assert sim.fingers[0].max_speed != sim.fingers[1].max_speed
    assert sim.fingers[4].max_speed != sim.fingers[2].max_speed
    # Disabled finger rejects motion; other fingers still work.
    assert sim.handle_command({"command": "DISABLE", "finger": 2}, 0)["ok"]
    r = sim.handle_command({"command": "SET_POSITION", "finger": 2, "position": 160.0}, 0)
    assert not r["ok"] and r["code"] == "DISABLED"
    assert sim.handle_command({"command": "SET_POSITION", "finger": 1, "position": 160.0}, 0)["ok"]


def test_current_adc_conversion_contact_and_force_calibration():
    sim = make_hand()
    setup_manual(sim)
    f = sim.fingers[0]
    assert sim.handle_command({"command": "SET_SPEED", "finger": 1, "speed": f.max_speed}, 0)["ok"]
    target = f.open_angle + 0.9 * (f.closed_angle - f.open_angle)
    assert sim.handle_command({"command": "SET_POSITION", "finger": 1, "position": target}, 0)["ok"]
    now = tick_until(sim, lambda: f.contact, max_steps=1000)
    assert f.contact is True
    assert f.position <= f.open_angle and f.position >= target - 1e-3
    # ADC conversion matches the documented low-side shunt equation.
    expected_raw = int(round(max(0.0, min(1.0, f.current * SHUNT_OHMS / ADC_FULL_SCALE)) * 4095.0))
    assert f.raw_adc == expected_raw
    assert f.shunt_voltage == pytest.approx(f.raw_adc / 4095.0 * ADC_FULL_SCALE, abs=1e-6)
    assert f.current > f.baseline
    assert f.deviation > f.contact_delta
    assert 0.0 < f.load_level <= 1.0
    # Contact is load estimation only, not Newtons, until calibrated.
    t = sim.telemetry(now)
    assert t["fingers"][0]["estimated_force_n"] is None
    assert t["fingers"][0]["force_calibrated"] is False
    assert sim.handle_command({"command": "SET_MODE", "mode": "CALIBRATION"}, now)["ok"]
    r = sim.handle_command({"command": "CALIBRATE", "finger": 1, "action": "set_force_calibration",
                            "n_per_a": 2.0, "offset_n": 0.1}, now)
    assert r["ok"]
    t = sim.telemetry(now)
    assert t["fingers"][0]["force_calibrated"] is True
    assert t["fingers"][0]["estimated_force_n"] == pytest.approx(2.0 * f.current + 0.1, abs=0.01)
    assert sim.handle_command({"command": "CALIBRATE", "finger": 1, "action": "clear_force_calibration"}, now)["ok"]
    assert sim.telemetry(now)["fingers"][0]["estimated_force_n"] is None
    # Release: opening the finger removes contact after the hold time.
    assert sim.handle_command({"command": "SET_MODE", "mode": "MANUAL"}, now)["ok"]
    assert sim.handle_command({"command": "SET_POSITION", "finger": 1, "position": f.open_angle}, now)["ok"]
    tick_until(sim, lambda: not f.contact, start_ms=now, max_steps=2000)
    assert f.contact is False
    assert f.deviation < f.contact_delta * 0.65


def test_overcurrent_fault_isolation_reset_and_grip_profiles():
    sim = make_hand()
    setup_manual(sim)
    # Drive finger 3 and finger 1; inject a severe overload on finger 3 only.
    assert sim.handle_command({"command": "SET_POSITION", "finger": 1, "position": 150.0}, 0)["ok"]
    assert sim.handle_command({"command": "SET_POSITION", "finger": 3, "position": 150.0}, 0)["ok"]
    max_before = sim.fingers[2].effective_max
    sim.inject_overload(3, 1.2)
    now = tick_until(sim, lambda: sim.fingers[2].fault, max_steps=500)
    assert sim.fingers[2].fault is True
    assert sim.fingers[2].enabled is False
    assert sim.fingers[2].effective_max == pytest.approx(max_before)
    assert sim.fingers[0].fault is False and sim.fingers[1].fault is False
    # Other fingers keep moving to their targets.
    now = tick_until(sim, lambda: abs(sim.fingers[0].position - 150.0) < 0.05, start_ms=now, max_steps=3000)
    assert abs(sim.fingers[0].position - 150.0) < 0.05
    # Faulted finger rejects motion; reset refused while overload present.
    r = sim.handle_command({"command": "SET_POSITION", "finger": 3, "position": 145.0}, now)
    assert not r["ok"] and r["code"] == "FAULT_ACTIVE"
    r = sim.handle_command({"command": "RESET_FAULT", "finger": 3}, now)
    assert not r["ok"] and r["code"] == "FAULT_ACTIVE"
    sim.inject_overload(3, None)
    sim.tick(0.01, now + 10)
    r = sim.handle_command({"command": "RESET_FAULT", "finger": 3}, now + 10)
    assert r["ok"]
    assert sim.fingers[2].fault is False and sim.fingers[2].enabled is False
    assert sim.handle_command({"command": "ENABLE", "finger": 3}, now + 20)["ok"]
    assert sim.handle_command({"command": "SET_POSITION", "finger": 3, "position": 145.0}, now + 20)["ok"]

    # Grip profiles only lower thresholds/speed; never exceed base limits.
    f = sim.fingers[0]
    base_max, base_speed = f.max_current, f.max_speed
    assert sim.handle_command({"command": "SET_GRIP_PROFILE", "finger": 1, "profile": "gentle"}, 0)["ok"]
    assert f.effective_max < base_max * 0.8
    assert f.speed_limit < base_speed * 0.8
    assert sim.handle_command({"command": "SET_GRIP_PROFILE", "finger": 1, "profile": "firm"}, 0)["ok"]
    assert f.effective_max <= base_max + 1e-9
    assert f.effective_max > base_max * 0.8
    r = sim.handle_command({"command": "SET_GRIP_PROFILE", "finger": 1, "profile": "bogus"}, 0)
    assert not r["ok"] and r["code"] == "INVALID_ARGUMENT"


def test_camera_loss_estop_and_priority_direct():
    sim = make_hand()
    assert sim.handle_command({"command": "SET_MODE", "mode": "CAMERA"}, 0)["ok"]
    assert sim.handle_command({"command": "ENABLE", "finger": 0}, 0)["ok"]
    # Manual source rejected in CAMERA mode; camera source accepted.
    r = sim.handle_command({"command": "SET_POSITION", "finger": 1, "position": 160.0, "source": "manual"}, 0)
    assert not r["ok"] and r["code"] == "WRONG_MODE"
    r = sim.handle_command({"command": "SET_POSITION", "finger": 1, "position": 160.0, "source": "camera"}, 100)
    assert r["ok"]
    # HOLD behavior: timeout marks link lost, target unchanged.
    sim.tick(0.01, 100 + 751)
    assert sim.camera_link_lost is True
    assert sim.fingers[0].target == pytest.approx(160.0)
    # New camera command restores link.
    r = sim.handle_command({"command": "SET_POSITION", "finger": 1, "position": 150.0, "source": "camera"}, 900)
    assert r["ok"] and sim.camera_link_lost is False
    # STOP behavior: timeout stops all targets at current position.
    assert sim.handle_command({"command": "SET_SAFE_BEHAVIOR", "behavior": "stop"}, 900)["ok"]
    assert sim.handle_command({"command": "SET_POSITION", "finger": 1, "position": 145.0, "source": "camera"}, 910)["ok"]
    sim.tick(0.01, 910 + 751)
    assert sim.camera_link_lost is True
    for f in sim.fingers:
        assert f.target == pytest.approx(f.position)
    # E-stop from any source latches SAFE and blocks motion with FAULT_ACTIVE.
    r = sim.handle_command({"command": "EMERGENCY_STOP", "reason": "direct test", "source": "camera"}, 2000)
    assert r["ok"]
    assert sim.estop is True and sim.mode == "SAFE"
    assert all(not f.enabled for f in sim.fingers)
    r = sim.handle_command({"command": "SET_POSITION", "finger": 1, "position": 100.0}, 2010)
    assert not r["ok"] and r["code"] == "FAULT_ACTIVE"
    r = sim.handle_command({"command": "SET_MODE", "mode": "MANUAL"}, 2020)
    assert not r["ok"] and r["code"] == "FAULT_ACTIVE"
    r = sim.handle_command({"command": "CLEAR_ESTOP", "source": "camera"}, 2030)
    assert not r["ok"] and r["code"] == "SOURCE_NOT_ALLOWED"
    assert sim.handle_command({"command": "CLEAR_ESTOP", "source": "manual"}, 2040)["ok"]
    assert sim.estop is False and sim.mode == "SAFE"
    r = sim.handle_command({"command": "SET_POSITION", "finger": 1, "position": 100.0}, 2050)
    assert not r["ok"] and r["code"] == "WRONG_MODE"
    # Mode/source arbitration in other modes.
    assert sim.handle_command({"command": "SET_MODE", "mode": "GESTURE"}, 2060)["ok"]
    r = sim.handle_command({"command": "SET_POSITION", "finger": 1, "position": 100.0, "source": "manual"}, 2070)
    assert not r["ok"] and r["code"] == "WRONG_MODE"
    r = sim.handle_command({"command": "SET_MODE", "mode": "MANUAL", "source": "camera"}, 2080)
    assert not r["ok"] and r["code"] == "SOURCE_NOT_ALLOWED"


def test_gesture_recording_playback_and_storage_limits():
    sim = make_hand()
    setup_manual(sim)
    pose = [145.0, 150.0, 155.0, 160.0, 165.0]
    assert sim.handle_command({"command": "SET_POSITIONS", "positions": pose}, 0)["ok"]
    assert sim.handle_command({"command": "SAVE_POSE", "name": "custom_pose"}, 0)["ok"]
    r = sim.handle_command({"command": "SAVE_POSE", "name": "open_hand"}, 0)
    assert not r["ok"] and r["code"] == "INVALID_ARGUMENT"
    r = sim.handle_command({"command": "SAVE_POSE", "name": "bad name"}, 0)
    assert not r["ok"] and r["code"] == "INVALID_ARGUMENT"
    gestures = sim.handle_command({"command": "LIST_GESTURES"}, 0)["gestures"]
    names = {g["name"] for g in gestures}
    assert set(BUILTIN_GESTURES) | {"custom_pose"} <= names
    custom = next(g for g in gestures if g["name"] == "custom_pose")
    for f, angle in zip(sim.fingers, pose):
        assert custom["fractions"][f.id - 1] == pytest.approx(f.fraction(angle), abs=1e-6)
    # Playback requires GESTURE mode and finishes after 700 ms.
    r = sim.handle_command({"command": "PLAY_GESTURE", "name": "peace", "source": "manual"}, 0)
    assert not r["ok"] and r["code"] == "WRONG_MODE"
    assert sim.handle_command({"command": "SET_MODE", "mode": "GESTURE"}, 0)["ok"]
    r = sim.handle_command({"command": "PLAY_GESTURE", "name": "peace", "source": "manual"}, 100)
    assert r["ok"]
    assert sim._gesture_playing is True and sim._active_gesture == "peace"
    for f, frac in zip(sim.fingers, BUILTIN_GESTURES["peace"]["fractions"]):
        assert f.target == pytest.approx(f.angle_for_fraction(frac), abs=0.01)
    sim.tick(0.01, 100 + 699)
    assert sim._gesture_playing is True
    sim.tick(0.01, 100 + 700)
    assert sim._gesture_playing is False
    # Custom pose playback.
    r = sim.handle_command({"command": "PLAY_GESTURE", "name": "custom_pose", "source": "gesture"}, 1000)
    assert r["ok"]
    sim.tick(0.01, 1700)
    assert sim._gesture_playing is False
    # LOAD_POSE works in MANUAL mode and maps fractions back to angles.
    assert sim.handle_command({"command": "SET_MODE", "mode": "MANUAL"}, 2000)["ok"]
    r = sim.handle_command({"command": "LOAD_POSE", "name": "custom_pose", "source": "manual"}, 2000)
    assert r["ok"]
    for f, angle in zip(sim.fingers, pose):
        assert f.target == pytest.approx(angle, abs=0.05)
    # Built-ins cannot be deleted; custom poses can.
    r = sim.handle_command({"command": "DELETE_POSE", "name": "peace"}, 2000)
    assert not r["ok"] and r["code"] == "INVALID_ARGUMENT"
    assert sim.handle_command({"command": "DELETE_POSE", "name": "custom_pose"}, 2000)["ok"]
    r = sim.handle_command({"command": "DELETE_POSE", "name": "custom_pose"}, 2000)
    assert not r["ok"] and r["code"] == "NOT_FOUND"
    # Storage cap: 8 custom poses.
    for i in range(8):
        assert sim.handle_command({"command": "SAVE_POSE", "name": f"pose_{i}"}, 0)["ok"]
    r = sim.handle_command({"command": "SAVE_POSE", "name": "pose_8"}, 0)
    assert not r["ok"] and r["code"] == "STORAGE_FULL"
    # Overwriting an existing custom pose is still allowed when full.
    assert sim.handle_command({"command": "SAVE_POSE", "name": "pose_0"}, 0)["ok"]


def test_invalid_commands_and_calibration_gating_direct():
    sim = make_hand()
    r = sim.handle_command({}, 0)
    assert not r["ok"] and r["code"] == "INVALID_COMMAND"
    r = sim.handle_command({"command": "SET_POSITION", "finger": True, "position": 100}, 0)
    assert not r["ok"] and r["code"] == "INVALID_ARGUMENT"
    r = sim.handle_command({"command": "SET_POSITION", "finger": 1, "position": float("nan")}, 0)
    assert not r["ok"] and r["code"] == "INVALID_ARGUMENT"
    r = sim.handle_command({"command": "SET_POSITION", "finger": 1, "position": 100, "source": "bogus"}, 0)
    assert not r["ok"] and r["code"] == "INVALID_ARGUMENT"
    r = sim.handle_command({"command": "SET_POSITIONS", "positions": [100, 100, 100, 100]}, 0)
    assert not r["ok"] and r["code"] == "INVALID_ARGUMENT"
    r = sim.handle_command({"command": "SET_POSITIONS", "positions": [100, 100, 100, 100, "x"]}, 0)
    assert not r["ok"] and r["code"] == "INVALID_ARGUMENT"
    r = sim.handle_command({"command": "SET_POSITION", "finger": 1, "position": 100}, 0)
    assert not r["ok"] and r["code"] == "WRONG_MODE"  # boot SAFE
    r = sim.handle_command({"command": "ENABLE", "finger": 0}, 0)
    assert not r["ok"] and r["code"] == "SOURCE_NOT_ALLOWED"
    r = sim.handle_command({"command": "CALIBRATE", "finger": 1, "action": "set_open"}, 0)
    assert not r["ok"] and r["code"] == "WRONG_MODE"
    assert sim.handle_command({"command": "SET_MODE", "mode": "CALIBRATION"}, 0)["ok"]
    assert sim.handle_command({"command": "ENABLE", "finger": 0}, 0)["ok"]
    # Move finger 1 to 170, then capture open/closed and limits.
    assert sim.handle_command({"command": "SET_POSITION", "finger": 1, "position": 170.0}, 0)["ok"]
    tick_until(sim, lambda: abs(sim.fingers[0].position - 170.0) < 0.05, max_steps=4000)
    assert sim.handle_command({"command": "CALIBRATE", "finger": 1, "action": "set_open"}, 0)["ok"]
    assert sim.fingers[0].open_calibrated is True and sim.fingers[0].calibrated is False
    assert sim.handle_command({"command": "SET_POSITION", "finger": 1, "position": 145.0}, 0)["ok"]
    tick_until(sim, lambda: abs(sim.fingers[0].position - 145.0) < 0.05, max_steps=4000)
    assert sim.handle_command({"command": "CALIBRATE", "finger": 1, "action": "set_closed"}, 0)["ok"]
    assert sim.fingers[0].calibrated is True
    assert sim.fingers[0].open_angle == pytest.approx(170.0, abs=0.05)
    assert sim.fingers[0].closed_angle == pytest.approx(145.0, abs=0.05)
    r = sim.handle_command({"command": "CALIBRATE", "finger": 1, "action": "set_limits", "min": 170, "max": 10}, 0)
    assert not r["ok"] and r["code"] == "LIMIT_VIOLATION"
    r = sim.handle_command({"command": "CALIBRATE", "finger": 1, "action": "set_limits", "min": -5, "max": 170}, 0)
    assert not r["ok"] and r["code"] == "LIMIT_VIOLATION"
    assert sim.handle_command({"command": "CALIBRATE", "finger": 1, "action": "set_limits", "min": 140, "max": 180}, 0)["ok"]
    assert (sim.fingers[0].min_angle, sim.fingers[0].max_angle) == (140.0, 180.0)
    # Other fingers keep their own 140-180 limits and remain uncalibrated.
    assert (sim.fingers[1].min_angle, sim.fingers[1].max_angle) == (140.0, 180.0)
    assert sim.fingers[1].calibrated is False
    # Baseline capture refused while moving, accepted when still.
    assert sim.handle_command({"command": "SET_POSITION", "finger": 1, "position": 150.0}, 0)["ok"]
    sim.tick(0.01, 10)
    r = sim.handle_command({"command": "CALIBRATE", "finger": 1, "action": "set_current_baseline"}, 10)
    assert not r["ok"] and r["code"] == "BUSY"
    tick_until(sim, lambda: not sim.fingers[0].moving, start_ms=10, max_steps=4000)
    assert sim.handle_command({"command": "CALIBRATE", "finger": 1, "action": "set_current_baseline"}, 5000)["ok"]
    assert sim.fingers[0].baseline_calibrated is True
    r = sim.handle_command({"command": "CALIBRATE", "finger": 1, "action": "set_force_calibration",
                            "n_per_a": -1, "offset_n": 0}, 5000)
    assert not r["ok"] and r["code"] == "INVALID_ARGUMENT"
    r = sim.handle_command({"command": "CALIBRATE", "finger": 1, "action": "unknown"}, 5000)
    assert not r["ok"] and r["code"] == "INVALID_ARGUMENT"


def test_finger_health_monitor_flags():
    def finger(**overrides):
        base = {
            "id": 1, "name": "Thumb", "current": 0.08, "baseline_current": 0.06,
            "max_current": 0.56, "current_deviation": 0.02, "moving": False,
            "contact_detected": False, "overcurrent_warning": False, "fault": False,
            "enabled": True,
        }
        base.update(overrides)
        return base

    t = {"estop": False, "fingers": [finger()]}
    health = compute_finger_health(t)
    assert health["fingers"][0]["flags"] == []
    assert health["summary"] == "all monitored fingers nominal"

    t = {"estop": False, "fingers": [finger(fault=True)]}
    assert "persistent_overload" in compute_finger_health(t)["fingers"][0]["flags"]
    assert compute_finger_health(t)["summary"] == "fault or overload present"

    t = {"estop": False, "fingers": [finger(current=0.50, moving=True, current_deviation=0.44)]}
    assert "high_movement_current" in compute_finger_health(t)["fingers"][0]["flags"]

    t = {"estop": False, "fingers": [finger(current=0.20, current_deviation=0.14, moving=False)]}
    assert "unusual_idle_current" in compute_finger_health(t)["fingers"][0]["flags"]

    t = {"estop": False, "fingers": [finger(current=0.005, current_deviation=0.0, moving=True)]}
    assert "possible_disconnected_actuator" in compute_finger_health(t)["fingers"][0]["flags"]

    assert compute_finger_health(None)["summary"] == "no telemetry"
    t = {"estop": True, "fingers": [finger()]}
    assert compute_finger_health(t)["summary"] == "emergency stop latched"

    # Detached channels must not raise false overload/disconnected flags.
    detached = [finger(id=i + 1, available=False, enabled=False, fault=False, current=0.0) for i in range(5)]
    dh = compute_finger_health({"estop": False, "fingers": detached})
    assert dh["summary"] == "no attached fingers"
    assert all(item["ok"] and item["flags"] == [] for item in dh["fingers"])


def test_limit_switches_and_finger_selection_direct():
    sim = make_hand()
    sim.set_aux_input(1, True, 0)
    sim.set_aux_input(3, True, 0)
    r = sim.handle_command({"command": "RESCAN_FINGERS"}, 0)
    assert r["ok"] and r["value"] == 2
    assert sim.finger_select_mode == "auto"
    assert [f.available for f in sim.fingers] == [True, False, True, False, False]

    # Detached finger does not fault and rejects control with NOT_READY (once not in SAFE mode).
    t = sim.telemetry(10)
    assert t["finger_select_mode"] == "auto"
    assert t["attached_fingers"] == 2
    assert t["fingers"][1]["available"] is False
    assert t["fingers"][1]["fault"] is False
    assert t["fingers"][1]["calibration_status"] == "detached"
    assert sim.handle_command({"command": "SET_MODE", "mode": "MANUAL"}, 20)["ok"]
    assert sim.handle_command({"command": "ENABLE", "finger": 2}, 20)["code"] == "NOT_READY"

    # Move off home switch, release to HIGH, then trip HIGH->LOW limit while moving.
    assert sim.handle_command({"command": "ENABLE", "finger": 1}, 20)["ok"]
    assert sim.handle_command({"command": "SET_POSITION", "finger": 1, "position": 140.0}, 20)["ok"]
    for step in range(40):
        sim.tick(0.01, 30 + step * 10)
    sim.set_aux_input(1, False, 450)
    assert sim.handle_command({"command": "SET_POSITION", "finger": 1, "position": 175.0}, 460)["ok"]
    for step in range(5):
        sim.tick(0.01, 470 + step * 10)
    sim.set_aux_input(1, True, 530)
    assert sim.fingers[0].limit_triggered is True
    assert sim.fingers[0].limit_hit_dir == 1
    assert not sim.fingers[0].moving

    # Further forward move blocked with LIMIT_VIOLATION; reverse backoff allowed.
    blocked = sim.handle_command({"command": "SET_POSITION", "finger": 1, "position": 179.0}, 240)
    assert not blocked["ok"] and blocked["code"] == "LIMIT_VIOLATION"
    rev = sim.handle_command({"command": "SET_POSITION", "finger": 1, "position": 145.0}, 250)
    assert rev["ok"]
    sim.set_aux_input(1, False, 260)
    assert sim.fingers[0].limit_triggered is False

    # Manual finger override & camera source blocking.
    assert sim.handle_command({"command": "SET_FINGER_SELECTION", "fingers": [False, True, False, False, False], "source": "camera"}, 270)["code"] == "SOURCE_NOT_ALLOWED"
    sel = sim.handle_command({"command": "SET_FINGER_SELECTION", "fingers": [False, True, False, False, False]}, 280)
    assert sel["ok"] and sel["value"] == 1
    assert [f.available for f in sim.fingers] == [False, True, False, False, False]


def test_finger_collision_avoidance_and_camera_ping_keepalive():
    sim = make_hand()
    setup_manual(sim, grip="firm")
    assert sim.collision_avoidance_enabled is True
    assert sim._collision_model is not None

    # Close all 5 fingers simultaneously: solver must preserve >= 1.45 mm clearance
    # across all finger pairs and flag avoided fingers instead of overlapping.
    assert sim.handle_command({"command": "CLOSE", "finger": 0}, 0)["ok"]
    now = 0
    for _ in range(300):
        now += 10
        sim.tick(0.01, now)
    t = sim.telemetry(now)
    assert t["min_finger_clearance_mm"] >= 1.45
    assert any(f["collision_avoided"] for f in t["fingers"])

    # When blocking fingers open, previously held fingers resume moving toward their targets.
    blocked_idx = next(i for i, f in enumerate(sim.fingers) if f.collision_avoided)
    before_pos = sim.fingers[blocked_idx].position
    peer_ids = list(sim.fingers[blocked_idx].colliding_with)
    assert peer_ids
    for pid in peer_ids:
        assert sim.handle_command({"command": "OPEN", "finger": pid}, now)["ok"]
    for _ in range(300):
        now += 10
        sim.tick(0.01, now)
    assert sim.fingers[blocked_idx].position < before_pos - 1.0
    assert sim.telemetry(now)["min_finger_clearance_mm"] >= 1.45

    # Opening all other fingers lets the target finger complete its move to closed_angle.
    for other in sim.fingers:
        if other.id != blocked_idx + 1:
            assert sim.handle_command({"command": "OPEN", "finger": other.id}, now)["ok"]
    for _ in range(300):
        now += 10
        sim.tick(0.01, now)
    assert sim.fingers[blocked_idx].position == pytest.approx(sim.fingers[blocked_idx].closed_angle, abs=0.05)

    # Camera PING keepalive prevents/clears camera_link_lost while missing pings still trip it.
    assert sim.handle_command({"command": "SET_MODE", "mode": "CAMERA"}, now)["ok"]
    sim.tick(0.01, now + 500)
    assert sim.handle_command({"command": "PING", "source": "camera"}, now + 500)["ok"]
    sim.tick(0.01, now + 1000)
    assert sim.camera_link_lost is False
    sim.tick(0.01, now + 1400)
    assert sim.camera_link_lost is True
    assert sim.handle_command({"command": "PING", "source": "camera"}, now + 1410)["ok"]
    assert sim.camera_link_lost is False

    # SET_COLLISION_AVOIDANCE source gating & toggle.
    assert sim.handle_command({"command": "SET_COLLISION_AVOIDANCE", "enabled": False, "source": "camera"}, now)["code"] == "SOURCE_NOT_ALLOWED"
    assert sim.handle_command({"command": "SET_COLLISION_AVOIDANCE", "enabled": False}, now)["ok"]
    assert sim.collision_avoidance_enabled is False
    assert sim.handle_command({"command": "SET_COLLISION_AVOIDANCE", "enabled": True}, now)["ok"]
