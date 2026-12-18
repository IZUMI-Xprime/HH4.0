"""Protocol, backend API/WebSocket, simulation and safety tests.

Covers required tests 1-10 and 16 at the system level with the protocol-
compatible simulator (no hardware). All telemetry in these tests is labelled
simulated=true.
"""

from __future__ import annotations

import base64
import json
import time
from pathlib import Path

import pytest
import yaml
from fastapi.testclient import TestClient

from helpers import (cmd, fingers_by_id, snapshot, telemetry, wait_finger, wait_recorded, wait_telemetry,
                     wait_until, ws_read_until)
from main import BackendSettings, make_app

REPO_ROOT = Path(__file__).resolve().parents[2]


def control_mode(client, mode: str = "MANUAL", enable: bool = True, grip: str | None = "firm") -> None:
    r = cmd(client, {"command": "SET_MODE", "mode": mode})
    assert r["ok"], r
    if enable:
        r = cmd(client, {"command": "ENABLE", "finger": 0})
        assert r["ok"], r
        if grip:
            r = cmd(client, {"command": "SET_GRIP_PROFILE", "finger": 0, "profile": grip})
            assert r["ok"], r


def test_health_five_fingers_and_independent_channels(backend):
    client, app = backend
    health = client.get("/api/health").json()
    assert health["status"] == "ok"
    assert health["simulated"] is True
    assert health["device"]["simulated"] is True
    assert health["device"]["connected"] is True

    cfg = client.get("/api/config").json()
    assert cfg["simulated"] is True
    assert len(cfg["robot"]["fingers"]) == 5
    assert len(cfg["gestures"]["gestures"]) == 6

    t = wait_telemetry(client, lambda x: x is not None)
    assert t is not None
    assert t["simulated"] is True
    assert t["mode"] == "SAFE"
    assert t["estop"] is False
    assert t["configured_fingers"] == 5
    assert t["position_feedback_available"] is False
    assert t["position_feedback_source"] == "none"
    assert len(t["fingers"]) == 5
    assert [f["id"] for f in t["fingers"]] == [1, 2, 3, 4, 5]
    role = yaml.safe_load((REPO_ROOT / "shared" / "finger_config.yaml").read_text(encoding="utf-8"))
    by_id = {int(f["id"]): f for f in role["fingers"]}
    servo_pins, current_pins, input_pins = set(), set(), set()
    for f in t["fingers"]:
        assert f["available"] is True
        assert f["enabled"] is False
        assert f["relaxed"] is True
        assert f["fault"] is False
        assert f["calibrated"] is False
        assert f["force_calibrated"] is False
        assert f["estimated_force_n"] is None  # never fake Newtons without calibration
        assert f["position_feedback"] == "open_loop_trajectory"
        assert f["commanded_position"] == pytest.approx(f["estimated_position"])
        assert f["current"] >= 0.0
        assert f["max_angle"] > f["min_angle"]
        assert f["min_angle"] == pytest.approx(140.0)
        assert f["max_angle"] == pytest.approx(180.0)
        assert f["open_angle"] >= f["min_angle"] and f["open_angle"] <= f["max_angle"]
        assert f["closed_angle"] >= f["min_angle"] and f["closed_angle"] <= f["max_angle"]
        expected = by_id[f["id"]]
        assert f["name"] == expected["name"]
        assert f["servo_gpio"] == expected["servo_gpio"]
        assert f["current_gpio"] == expected["current_gpio"]
        assert f["input_gpio"] == expected["input_gpio"]
        servo_pins.add(f["servo_gpio"])
        current_pins.add(f["current_gpio"])
        input_pins.add(f["input_gpio"])
    # Five independent servo and current-monitoring channels, no duplicates.
    assert servo_pins == {9, 15, 16, 0, 7}
    assert current_pins == {3, 4, 5, 2, 1}
    assert input_pins == {8, 6, 17, 18, 14}
    assert len(servo_pins | current_pins | input_pins | {23}) == 16  # pinsAreDistinct equivalent
    assert role["hardware"]["shunt_bank_ohms"] == pytest.approx(0.5658312356, abs=1e-9)
    assert role["hardware"]["led_gpio"] if "led_gpio" in role["hardware"] else role["hardware"]["mcu"].startswith("Espressif ESP32-C6")


def test_command_validation_and_mode_arbitration(backend):
    client, app = backend
    # Boot in SAFE: motion, enable and mode-restricted commands are refused.
    r = cmd(client, {"command": "SET_POSITION", "finger": 1, "position": 100})
    assert not r["ok"] and r["code"] == "WRONG_MODE"
    r = cmd(client, {"command": "ENABLE", "finger": 0})
    assert not r["ok"] and r["code"] == "SOURCE_NOT_ALLOWED"
    r = cmd(client, {"command": "SET_POSITION", "finger": 9, "position": 100})
    assert not r["ok"] and r["code"] == "INVALID_ARGUMENT"
    r = cmd(client, {"command": "SET_POSITION", "finger": 1, "position": "100"})
    assert not r["ok"] and r["code"] == "INVALID_ARGUMENT"
    r = cmd(client, {"command": "SET_POSITION", "finger": 1, "position": True})
    assert not r["ok"] and r["code"] == "INVALID_ARGUMENT"
    r = cmd(client, {"command": "JOG", "finger": 1, "delta": 200})
    assert not r["ok"]  # mode/delta rejected before touching targets
    r = cmd(client, {"command": "NOPE"})
    assert not r["ok"] and r["code"] == "UNKNOWN_COMMAND"
    r = cmd(client, {"command": ""})
    assert not r["ok"] and r["code"] == "INVALID_COMMAND"
    r = cmd(client, {"command": "SET_POSITION", "finger": 1, "position": 100, "source": "bogus"})
    assert not r["ok"] and r["code"] == "INVALID_ARGUMENT"
    r = cmd(client, {"command": "SET_MODE", "mode": "MANUAL", "source": "camera"})
    assert not r["ok"] and r["code"] == "SOURCE_NOT_ALLOWED"
    r = cmd(client, {"command": "SET_MODE", "mode": "NOPE"})
    assert not r["ok"] and r["code"] == "INVALID_ARGUMENT"
    r = cmd(client, {"command": "SET_SAFE_BEHAVIOR", "behavior": "bogus"})
    assert not r["ok"] and r["code"] == "INVALID_ARGUMENT"

    control_mode(client, "MANUAL", enable=True, grip=None)
    # Out-of-range angles are rejected and never bypass limits.
    before = fingers_by_id(snapshot(client))[1]["target_position"]
    r = cmd(client, {"command": "SET_POSITION", "finger": 1, "position": 999})
    assert not r["ok"] and r["code"] == "OUT_OF_RANGE"
    assert fingers_by_id(snapshot(client))[1]["target_position"] == before
    r = cmd(client, {"command": "JOG", "finger": 1, "delta": 181})
    assert not r["ok"] and r["code"] == "OUT_OF_RANGE"
    r = cmd(client, {"command": "SET_POSITIONS", "positions": [100, 100, 100, 100]})
    assert not r["ok"] and r["code"] == "INVALID_ARGUMENT"
    r = cmd(client, {"command": "SET_POSITIONS", "positions": [100, 100, 100, 100, 1000]})
    assert not r["ok"] and r["code"] == "OUT_OF_RANGE"
    # One bad element must not partially apply to the other fingers.
    assert all(f["target_position"] == f["open_angle"] for f in snapshot(client)["fingers"])

    # CAMERA mode only accepts camera source; manual is rejected; only camera
    # source in CAMERA mode is accepted.
    assert cmd(client, {"command": "SET_MODE", "mode": "CAMERA"})["ok"]
    r = cmd(client, {"command": "SET_POSITION", "finger": 1, "position": 120, "source": "manual"})
    assert not r["ok"] and r["code"] == "WRONG_MODE"
    r = cmd(client, {"command": "SET_POSITION", "finger": 1, "position": 160, "source": "camera"})
    assert r["ok"]
    # GESTURE mode only accepts gesture source; manual rejected.
    assert cmd(client, {"command": "SET_MODE", "mode": "GESTURE"})["ok"]
    r = cmd(client, {"command": "SET_POSITION", "finger": 1, "position": 120, "source": "manual"})
    assert not r["ok"] and r["code"] == "WRONG_MODE"
    assert cmd(client, {"command": "SET_MODE", "mode": "MANUAL"})["ok"]
    assert cmd(client, {"command": "SET_MODE", "mode": "DIGITAL_TWIN"})["ok"]
    r = cmd(client, {"command": "SET_POSITION", "finger": 1, "position": 120, "source": "manual"})
    assert not r["ok"] and r["code"] == "WRONG_MODE"
    r = cmd(client, {"command": "SET_POSITION", "finger": 1, "position": 120, "source": "system"})
    assert not r["ok"] and r["code"] == "WRONG_MODE"
    assert cmd(client, {"command": "SET_MODE", "mode": "CALIBRATION"})["ok"]
    r = cmd(client, {"command": "SET_POSITION", "finger": 1, "position": 160, "source": "manual"})
    assert r["ok"]  # manual/calibration are both allowed in CALIBRATION mode


def test_dashboard_and_vision_websocket_channels(backend):
    client, app = backend
    # ---- /ws/dashboard ----
    with client.websocket_connect("/ws/dashboard") as ws:
        hello = ws.receive_json()
        assert hello["type"] == "hello"
        assert hello["data"]["device"]["simulated"] is True
        assert len(hello["data"]["poses"]) == 0
        ws.send_json({"type": "ping"})
        pong = ws_read_until(ws, "pong")
        assert pong["type"] == "pong"

        ws.send_json({"type": "command", "request_id": 101, "message": {"command": "SET_MODE", "mode": "MANUAL"}})
        resp = ws_read_until(ws, "response", match=lambda m: m.get("request_id") == 101)
        assert resp["response"]["ok"] is True
        ws.send_json({"type": "command", "request_id": 102, "message": {"command": "ENABLE", "finger": 0}})
        resp = ws_read_until(ws, "response", match=lambda m: m.get("request_id") == 102)
        assert resp["response"]["ok"] is True
        ws.send_json({"type": "command", "request_id": 103, "message": {"command": "SET_POSITION", "finger": 1, "position": 160}})
        resp = ws_read_until(ws, "response", match=lambda m: m.get("request_id") == 103)
        assert resp["response"]["ok"] is True
        # Malformed frames get structured responses and do not kill the socket.
        ws.send_text("{not json")
        resp = ws_read_until(ws, "response", match=lambda m: m.get("request_id") is None)
        assert resp["response"]["code"] == "INVALID_JSON"
        ws.send_json({"type": "bogus"})
        resp = ws_read_until(ws, "response", match=lambda m: m.get("request_id") is None)
        assert resp["response"]["code"] == "INVALID_COMMAND"
        ws.send_json({"type": "command", "request_id": 104, "message": {"command": "SET_POSITION", "finger": 1, "position": 500}})
        resp = ws_read_until(ws, "response", match=lambda m: m.get("request_id") == 104)
        assert resp["response"]["ok"] is False and resp["response"]["code"] == "OUT_OF_RANGE"
        ws.send_text("x" * 70000)
        resp = ws_read_until(ws, "response", match=lambda m: m.get("request_id") is None and m["response"].get("code") == "INVALID_ARGUMENT")
        assert resp["response"]["code"] == "INVALID_ARGUMENT"
        # The socket still works after the bad frames.
        ws.send_json({"type": "command", "request_id": 105, "message": {"command": "PING"}})
        resp = ws_read_until(ws, "response", match=lambda m: m.get("request_id") == 105)
        assert resp["response"]["type"] == "pong"

    # ---- /ws/vision restriction and forced camera source ----
    with client.websocket_connect("/ws/vision") as vws:
        vws.send_json({"command": "PING"})
        # sim PING returns type pong (no "type": response wrapper).
        msg = vws.receive_json()
        assert msg["type"] == "pong" and msg["ok"] is True

        # Non-permitted commands are rejected before reaching the controller.
        vws.send_json({"command": "SET_MODE", "mode": "MANUAL", "source": "manual"})
        msg = vws.receive_json()
        assert msg["type"] == "error" and msg["code"] == "INVALID_COMMAND"
        vws.send_json({"command": "ENABLE", "finger": 0})
        msg = vws.receive_json()
        assert msg["type"] == "error" and msg["code"] == "INVALID_COMMAND"
        vws.send_json({"command": "JOG", "finger": 1, "delta": 5})
        msg = vws.receive_json()
        assert msg["type"] == "error" and msg["code"] == "INVALID_COMMAND"
        vws.send_json({"command": "SET_POSITIONS", "positions": [120, 120, 120, 120, 120], "source": "manual"})
        msg = vws.receive_json()
        # Mode is MANUAL: a manual command would succeed, so WRONG_MODE proves
        # the backend forced source="camera".
        assert msg["type"] == "error" and msg["code"] == "WRONG_MODE"

        # Switch to CAMERA and verify camera commands work with forced source.
        assert cmd(client, {"command": "SET_MODE", "mode": "CAMERA"})["ok"]
        assert cmd(client, {"command": "ENABLE", "finger": 0})["ok"]
        vws.send_json({"command": "SET_POSITIONS", "positions": [165, 165, 165, 165, 165], "source": "manual"})
        msg = vws.receive_json()
        assert msg.get("ok") is True
        assert wait_telemetry(client, wait_recorded(165.0, tolerance=1.5), timeout=5.0)
        # Vision e-stop is allowed from any source and latches SAFE.
        vws.send_json({"command": "EMERGENCY_STOP", "reason": "vision test"})
        msg = vws.receive_json()
        assert msg.get("ok") is True
        t = wait_telemetry(client, lambda x: x["estop"] is True)
        assert t["mode"] == "SAFE"
        assert all(not f["enabled"] for f in t["fingers"])


def test_vision_endpoints_gated_to_camera_mode(backend):
    client, _ = backend
    fake_jpg = b"\xff\xd8\xff\xd9"
    fake_b64 = base64.b64encode(fake_jpg).decode("ascii")

    # Wait for initial telemetry so mode is known (SAFE).
    wait_telemetry(client, lambda x: x.get("mode") == "SAFE")

    with client.websocket_connect("/ws/vision") as vws:
        # Outside CAMERA mode, vision frames are not served or reported active.
        vws.send_json({"type": "vision_frame", "jpeg": fake_b64, "pose": "OPEN", "hand": True})
        vws.send_json({"command": "PING"})
        assert vws.receive_json()["type"] == "pong"

        st = client.get("/api/vision/status").json()
        assert st["active"] is False
        assert st["camera_mode"] is False
        assert st["mode"] == "SAFE"
        assert st["pose"] == "STANDBY"
        assert client.get("/api/vision/frame").status_code == 204

        assert cmd(client, {"command": "SET_MODE", "mode": "MANUAL"})["ok"]
        st = client.get("/api/vision/status").json()
        assert st["active"] is False
        assert st["mode"] == "MANUAL"
        assert client.get("/api/vision/frame").status_code == 204

        # In CAMERA mode, vision frames are accepted and served.
        assert cmd(client, {"command": "SET_MODE", "mode": "CAMERA"})["ok"]
        vws.send_json({"type": "vision_frame", "jpeg": fake_b64, "pose": "POINTING", "hand": True})
        vws.send_json({"command": "PING"})
        pong = vws.receive_json()
        assert pong["type"] == "pong" and pong.get("mode") == "CAMERA"

        st = client.get("/api/vision/status").json()
        assert st["active"] is True
        assert st["camera_mode"] is True
        assert st["mode"] == "CAMERA"
        assert st["pose"] == "POINTING"
        fr = client.get("/api/vision/frame")
        assert fr.status_code == 200
        assert fr.content == fake_jpg

        # Switching away from CAMERA clears/hides the camera feed immediately.
        assert cmd(client, {"command": "SET_MODE", "mode": "MANUAL"})["ok"]
        st = client.get("/api/vision/status").json()
        assert st["active"] is False
        assert st["camera_mode"] is False
        assert st["pose"] == "STANDBY"
        assert client.get("/api/vision/frame").status_code == 204


def test_individual_and_simultaneous_finger_movement_and_jog(backend):
    client, app = backend
    control_mode(client, "MANUAL", enable=True, grip="firm")
    sim = app.state.device.sim

    # --- 1. independent finger movement ---
    r = cmd(client, {"command": "SET_POSITION", "finger": 2, "position": 162})
    assert r["ok"] and r["value"] == pytest.approx(162.0)
    t = snapshot(client)
    by_id = fingers_by_id(t)
    assert by_id[2]["target_position"] == 162.0
    for fid in (1, 3, 4, 5):
        assert by_id[fid]["target_position"] == by_id[fid]["open_angle"]
        assert by_id[fid]["commanded_position"] == by_id[fid]["open_angle"]
    assert wait_telemetry(
        client,
        lambda x: fingers_by_id(x)[2]["commanded_position"] == pytest.approx(162.0, abs=0.6)
        and not fingers_by_id(x)[2]["moving"],
        timeout=5.0,
    )
    t = snapshot(client)
    by_id = fingers_by_id(t)
    assert by_id[2]["commanded_position"] == pytest.approx(162.0, abs=0.6)
    for fid in (1, 3, 4, 5):
        assert by_id[fid]["commanded_position"] == by_id[fid]["open_angle"]

    # --- 2. five-finger simultaneous movement ---
    targets = [166.0, 164.0, 163.0, 166.0, 161.0]
    r = cmd(client, {"command": "SET_POSITIONS", "positions": targets})
    assert r["ok"] and r["value"] == 5
    assert wait_telemetry(
        client,
        lambda x: all(abs(f["commanded_position"] - tgt) <= 0.8 and not f["moving"]
                      for f, tgt in zip(x["fingers"], targets)),
        timeout=5.0,
    )
    t = snapshot(client)
    for f, tgt in zip(t["fingers"], targets):
        assert f["commanded_position"] == pytest.approx(tgt, abs=0.8)
        assert f["target_position"] == pytest.approx(tgt)
        assert f["min_angle"] <= f["commanded_position"] <= f["max_angle"]

    # --- 3. JOG controls with all configured increments ---
    cmd(client, {"command": "SET_POSITION", "finger": 2, "position": 155.0})
    assert wait_finger(client, 2, 155.0, tolerance=0.8, timeout=5.0)
    expected = 155.0
    for inc in (0.5, 1.0, 2.0, 5.0, 10.0, -0.5, -1.0, -2.0, -5.0, -10.0):
        r = cmd(client, {"command": "JOG", "finger": 2, "delta": inc})
        expected += inc
        assert r["ok"], r
        assert r["value"] == pytest.approx(expected, abs=1e-4)
        assert fingers_by_id(snapshot(client))[2]["target_position"] == pytest.approx(expected)
    # Jog clamps at the configured limits.
    r = cmd(client, {"command": "JOG", "finger": 5, "delta": 180})
    spec_little = fingers_by_id(snapshot(client))[5]
    assert r["ok"] and r["value"] == pytest.approx(spec_little["max_angle"])
    r = cmd(client, {"command": "JOG", "finger": 5, "delta": -180})
    assert r["ok"] and r["value"] == pytest.approx(spec_little["min_angle"])
    # Adjustable speed (SET_SPEED) and profile (SET_PROFILE).
    r = cmd(client, {"command": "SET_SPEED", "finger": 2, "speed": 130})
    assert r["ok"]
    assert fingers_by_id(snapshot(client))[2]["speed_limit"] == pytest.approx(130.0, abs=0.1)  # firm grip scale=1.0
    r = cmd(client, {"command": "SET_SPEED", "finger": 2, "speed": 9999})
    assert not r["ok"] and r["code"] == "OUT_OF_RANGE"
    r = cmd(client, {"command": "SET_SPEED", "finger": 2, "speed": 50, "accel": 200})
    assert not r["ok"] and r["code"] == "INVALID_ARGUMENT"
    r = cmd(client, {"command": "SET_PROFILE", "finger": 2, "profile": "scurve"})
    assert r["ok"]
    assert fingers_by_id(snapshot(client))[2]["motion_profile"] == "scurve"
    r = cmd(client, {"command": "SET_PROFILE", "finger": 2, "profile": "nope"})
    assert not r["ok"] and r["code"] == "INVALID_ARGUMENT"

    # --- Jog motion, stop, open/close, disable/relax ---
    cmd(client, {"command": "SET_PROFILE", "finger": 2, "profile": "linear"})
    cmd(client, {"command": "SET_SPEED", "finger": 2, "speed": 30})
    cmd(client, {"command": "SET_POSITION", "finger": 2, "position": 160.0})
    assert wait_finger(client, 2, 160.0, tolerance=0.8, timeout=5.0)
    r = cmd(client, {"command": "JOG", "finger": 2, "delta": 10})
    assert r["ok"] and r["value"] == pytest.approx(170.0)
    # Wait for some motion, then STOP: target snaps to the current trajectory.
    wait_until(lambda: fingers_by_id(telemetry(client))[2]["commanded_position"] > 161.0, timeout=2.0)
    assert cmd(client, {"command": "STOP", "finger": 2})["ok"]
    t = snapshot(client)
    f2 = fingers_by_id(t)[2]
    assert f2["target_position"] == pytest.approx(f2["commanded_position"], abs=0.2)
    assert f2["target_position"] < 170.0

    # CLOSE all / OPEN all.
    r = cmd(client, {"command": "CLOSE", "finger": 0})
    assert r["ok"] and r["value"] == 5
    assert wait_telemetry(
        client,
        lambda x: all(abs(f["target_position"] - f["closed_angle"]) <= 0.01 for f in x["fingers"]),
        timeout=2.0,
    )
    r = cmd(client, {"command": "OPEN", "finger": 0})
    assert r["ok"] and r["value"] == 5
    assert wait_telemetry(
        client,
        lambda x: all(abs(f["target_position"] - f["open_angle"]) <= 0.01 for f in x["fingers"]),
        timeout=2.0,
    )

    # Disable one finger: it stops, the others still accept commands.
    cmd(client, {"command": "SET_POSITION", "finger": 2, "position": 165.0})
    wait_until(lambda: fingers_by_id(telemetry(client))[2]["commanded_position"] < 179.0, timeout=2.0)
    assert cmd(client, {"command": "DISABLE", "finger": 2})["ok"]
    t = snapshot(client)
    f2 = fingers_by_id(t)[2]
    assert f2["enabled"] is False
    assert f2["target_position"] == pytest.approx(f2["commanded_position"], abs=0.1)
    r = cmd(client, {"command": "SET_POSITION", "finger": 2, "position": 150.0})
    assert not r["ok"] and r["code"] == "DISABLED"
    r = cmd(client, {"command": "SET_POSITION", "finger": 1, "position": 165.0})
    assert r["ok"]
    assert cmd(client, {"command": "ENABLE", "finger": 2})["ok"]
    assert cmd(client, {"command": "SET_POSITION", "finger": 2, "position": 150.0})["ok"]

    # Relax all: outputs disabled/relaxed and simulated current falls to zero.
    assert cmd(client, {"command": "RELAX", "finger": 0})["ok"]
    t = wait_telemetry(
        client,
        lambda x: all((not f["enabled"]) and f["relaxed"] and f["current"] < 0.01 for f in x["fingers"]),
        timeout=3.0,
    )
    assert t is not None
    r = cmd(client, {"command": "SET_POSITION", "finger": 1, "position": 160.0})
    assert not r["ok"] and r["code"] == "DISABLED"
    assert cmd(client, {"command": "ENABLE", "finger": 0})["ok"]

    # Grip profiles only lower thresholds, never exceed base configured values.
    base_max = fingers_by_id(snapshot(client))[1]["max_current"]
    cmd(client, {"command": "SET_GRIP_PROFILE", "finger": 1, "profile": "gentle"})
    gentle_max = fingers_by_id(snapshot(client))[1]["max_current"]
    assert gentle_max < base_max
    cmd(client, {"command": "SET_GRIP_PROFILE", "finger": 1, "profile": "normal"})
    normal_max = fingers_by_id(snapshot(client))[1]["max_current"]
    cmd(client, {"command": "SET_GRIP_PROFILE", "finger": 1, "profile": "firm"})
    firm_max = fingers_by_id(snapshot(client))[1]["max_current"]
    assert gentle_max < normal_max < firm_max
    assert firm_max <= sim.fingers[0].max_current + 1e-6


def test_calibration_force_interface_and_baseline(backend):
    client, app = backend
    control_mode(client, "MANUAL", enable=True, grip="firm")
    sim = app.state.device.sim
    # Calibration is rejected outside CALIBRATION mode.
    r = cmd(client, {"command": "CALIBRATE", "finger": 1, "action": "set_open"})
    assert not r["ok"] and r["code"] == "WRONG_MODE"
    assert cmd(client, {"command": "SET_MODE", "mode": "CALIBRATION"})["ok"]
    # Move finger 1 to 170 and record open.
    assert cmd(client, {"command": "SET_SPEED", "finger": 1, "speed": 120})["ok"]
    assert cmd(client, {"command": "SET_POSITION", "finger": 1, "position": 170.0})["ok"]
    assert wait_telemetry(
        client,
        lambda x: fingers_by_id(x)[1]["commanded_position"] == pytest.approx(170.0, abs=0.6),
        timeout=5.0,
    )
    r = cmd(client, {"command": "CALIBRATE", "finger": 1, "action": "set_open"})
    assert r["ok"] and r["value"] == pytest.approx(170.0, abs=0.6)
    assert not fingers_by_id(snapshot(client))[1]["calibrated"]
    # Move to 145 and record closed.
    assert cmd(client, {"command": "SET_POSITION", "finger": 1, "position": 145.0})["ok"]
    assert wait_telemetry(
        client,
        lambda x: fingers_by_id(x)[1]["commanded_position"] == pytest.approx(145.0, abs=0.6),
        timeout=5.0,
    )
    r = cmd(client, {"command": "CALIBRATE", "finger": 1, "action": "set_closed"})
    assert r["ok"]
    t = wait_telemetry(
        client,
        lambda x: fingers_by_id(x)[1]["calibrated"] is True,
        timeout=2.0,
    )
    assert t is not None
    f1 = fingers_by_id(t)[1]
    assert f1["open_calibrated"] and f1["closed_calibrated"]
    assert f1["open_angle"] == pytest.approx(170.0, abs=0.6)
    assert f1["closed_angle"] == pytest.approx(145.0, abs=0.6)
    # Limits: reversed or outside PWM range are refused; valid values accepted.
    r = cmd(client, {"command": "CALIBRATE", "finger": 1, "action": "set_limits", "min": 170, "max": 10})
    assert not r["ok"] and r["code"] == "LIMIT_VIOLATION"
    r = cmd(client, {"command": "CALIBRATE", "finger": 1, "action": "set_limits", "min": -10, "max": 170})
    assert not r["ok"] and r["code"] == "LIMIT_VIOLATION"
    r = cmd(client, {"command": "CALIBRATE", "finger": 1, "action": "set_limits", "min": 140, "max": 180})
    assert r["ok"]
    fresh = snapshot(client)
    f1 = fingers_by_id(fresh)[1]
    assert (f1["min_angle"], f1["max_angle"]) == (140.0, 180.0)
    # Other fingers keep their own calibration state untouched.
    assert fingers_by_id(fresh)[2]["calibrated"] is False
    # Current baseline capture requires the finger to be still.
    assert cmd(client, {"command": "CALIBRATE", "finger": 1, "action": "set_current_baseline"})["ok"]
    f1 = fingers_by_id(snapshot(client))[1]
    assert f1["baseline_calibrated"] is True
    # Force calibration interface: never Newtons before explicit calibration.
    assert f1["estimated_force_n"] is None and f1["force_calibrated"] is False
    r = cmd(client, {"command": "CALIBRATE", "finger": 1, "action": "set_force_calibration", "n_per_a": 2.5, "offset_n": 0.0})
    assert r["ok"]
    t = wait_telemetry(
        client,
        lambda x: fingers_by_id(x)[1]["force_calibrated"] is True,
        timeout=2.0,
    )
    assert t is not None
    f1 = fingers_by_id(t)[1]
    assert f1["estimated_force_n"] is not None and f1["estimated_force_n"] >= 0.0
    r = cmd(client, {"command": "CALIBRATE", "finger": 1, "action": "set_force_calibration", "n_per_a": -1, "offset_n": 0.0})
    assert not r["ok"] and r["code"] == "INVALID_ARGUMENT"
    assert cmd(client, {"command": "CALIBRATE", "finger": 1, "action": "clear_force_calibration"})["ok"]
    t = wait_telemetry(
        client,
        lambda x: fingers_by_id(x)[1]["force_calibrated"] is False,
        timeout=2.0,
    )
    assert t is not None
    f1 = fingers_by_id(t)[1]
    assert f1["estimated_force_n"] is None
    r = cmd(client, {"command": "CALIBRATE", "finger": 1, "action": "unknown"})
    assert not r["ok"] and r["code"] == "INVALID_ARGUMENT"
    # Restore firmware-equivalent limits/open/closed on the simulator so other
    # direct uses of this object are sane (fresh fixture is used per test).
    sim.fingers[0].open_angle, sim.fingers[0].closed_angle = 180.0, 140.0


def test_contact_overcurrent_fault_isolation_estop_and_reset(backend):
    client, app = backend
    control_mode(client, "MANUAL", enable=True, grip="firm")
    sim = app.state.device.sim
    # Set speed to max for the five fingers and drive all to 90% closure so the
    # simulator's soft-object load model raises current above baseline.
    for fid in range(1, 6):
        f = sim.fingers[fid - 1]
        assert cmd(client, {"command": "SET_SPEED", "finger": fid, "speed": f.max_speed})["ok"]
    targets = []
    for f in sim.fingers:
        targets.append(f.open_angle + 0.9 * (f.closed_angle - f.open_angle))
    r = cmd(client, {"command": "SET_POSITIONS", "positions": targets})
    assert r["ok"], r
    t = wait_telemetry(
        client,
        lambda x: all(f["contact_detected"] for f in x["fingers"]),
        timeout=8.0,
    )
    assert t is not None, "expected simulated contact on all fingers at 90% closure"
    for f in t["fingers"]:
        assert f["current"] > f["baseline_current"]
        assert f["load_level"] > 0.0
        assert f["estimated_force_n"] is None  # load level only, still not Newtons

    # Severe overcurrent on finger 2 only: warning -> latched fault, no power detach concept,
    # thresholds unchanged (no automatic effort increase).
    max_before = fingers_by_id(snapshot(client))[2]["max_current"]
    sim.inject_overload(2, 1.2)
    t = wait_telemetry(
        client,
        lambda x: fingers_by_id(x)[2]["fault"] is True,
        timeout=4.0,
    )
    assert t is not None
    by_id = fingers_by_id(t)
    assert by_id[2]["fault"] is True and by_id[2]["enabled"] is False
    assert by_id[2]["max_current"] == pytest.approx(max_before, abs=1e-6)
    for fid in (1, 3, 4, 5):
        assert by_id[fid]["fault"] is False
    # The other fingers remain controllable while finger 2 is faulted.
    r = cmd(client, {"command": "SET_POSITION", "finger": 1, "position": 150.0})
    assert r["ok"]
    assert wait_telemetry(
        client,
        lambda x: fingers_by_id(x)[1]["commanded_position"] == pytest.approx(150.0, abs=1.0),
        timeout=5.0,
    )
    # Faulted finger rejects motion and cannot be reset while overloaded.
    r = cmd(client, {"command": "SET_POSITION", "finger": 2, "position": 145.0})
    assert not r["ok"] and r["code"] == "FAULT_ACTIVE"
    r = cmd(client, {"command": "RESET_FAULT", "finger": 2})
    assert not r["ok"] and r["code"] == "FAULT_ACTIVE"
    sim.inject_overload(2, None)
    wait_until(lambda: fingers_by_id(telemetry(client))[2]["current"] < 0.3, timeout=2.0)
    r = cmd(client, {"command": "RESET_FAULT", "finger": 2})
    assert r["ok"]
    t = snapshot(client)
    f2 = fingers_by_id(t)[2]
    assert f2["fault"] is False and f2["enabled"] is False  # explicit re-enable required
    assert cmd(client, {"command": "SET_POSITION", "finger": 2, "position": 145.0})["code"] == "DISABLED"
    assert cmd(client, {"command": "ENABLE", "finger": 2})["ok"]
    assert cmd(client, {"command": "SET_POSITION", "finger": 2, "position": 145.0})["ok"]

    # Health monitor flags the fault as persistent overload (advisory).
    sim.inject_overload(4, 1.2)
    wait_telemetry(client, lambda x: fingers_by_id(x)[4]["fault"] is True, timeout=4.0)
    health = client.get("/api/telemetry").json()["health"]
    flagged = {item["id"]: item for item in health["fingers"]}
    assert "persistent_overload" in flagged[4]["flags"]
    assert flagged[4]["ok"] is False
    assert health["summary"] == "fault or overload present"
    sim.inject_overload(4, None)

    # E-stop has priority over everything, from any source.
    r = cmd(client, {"command": "EMERGENCY_STOP", "reason": "test e-stop", "source": "camera"})
    assert r["ok"]
    t = wait_telemetry(client, lambda x: x["estop"] is True, timeout=2.0)
    assert t["mode"] == "SAFE"
    assert all(not f["enabled"] for f in t["fingers"])
    r = cmd(client, {"command": "SET_POSITION", "finger": 1, "position": 150.0})
    assert not r["ok"] and r["code"] == "FAULT_ACTIVE"
    r = cmd(client, {"command": "SET_MODE", "mode": "MANUAL"})
    assert not r["ok"] and r["code"] == "FAULT_ACTIVE"
    r = cmd(client, {"command": "CLEAR_ESTOP", "source": "camera"})
    assert not r["ok"] and r["code"] == "SOURCE_NOT_ALLOWED"
    # Finger 4 still has a latched fault: clear it first, then clear e-stop.
    r = cmd(client, {"command": "CLEAR_ESTOP", "source": "manual"})
    assert not r["ok"] and r["code"] == "FAULT_ACTIVE"
    sim.inject_overload(4, None)
    wait_until(lambda: fingers_by_id(telemetry(client))[4]["current"] < 0.3, timeout=2.0)
    assert cmd(client, {"command": "RESET_FAULT", "finger": 4})["ok"]
    r = cmd(client, {"command": "CLEAR_ESTOP", "source": "manual"})
    assert r["ok"]
    t = snapshot(client)
    assert t["estop"] is False and t["mode"] == "SAFE"
    r = cmd(client, {"command": "SET_POSITION", "finger": 1, "position": 150.0})
    assert not r["ok"] and r["code"] == "WRONG_MODE"
    r = cmd(client, {"command": "ENABLE", "finger": 0})
    assert not r["ok"]  # still SAFE
    assert cmd(client, {"command": "SET_MODE", "mode": "MANUAL"})["ok"]
    assert cmd(client, {"command": "ENABLE", "finger": 0})["ok"]
    assert cmd(client, {"command": "SET_POSITION", "finger": 1, "position": 150.0})["ok"]


def test_camera_link_loss_hold_and_stop(backend):
    client, app = backend
    control_mode(client, "CAMERA", enable=True, grip="firm")
    sim = app.state.device.sim
    r = cmd(client, {"command": "SET_SAFE_BEHAVIOR", "behavior": "hold", "source": "camera"})
    assert not r["ok"] and r["code"] == "SOURCE_NOT_ALLOWED"
    r = cmd(client, {"command": "SET_SAFE_BEHAVIOR", "behavior": "bogus"})
    assert not r["ok"] and r["code"] == "INVALID_ARGUMENT"
    assert cmd(client, {"command": "SET_SAFE_BEHAVIOR", "behavior": "hold"})["ok"]
    assert cmd(client, {"command": "SET_POSITIONS", "positions": [165, 165, 165, 165, 165], "source": "camera"})["ok"]
    assert wait_telemetry(client, lambda x: x["camera_link_lost"] is False, timeout=1.0)

    # Force the watchdog clock past the 750 ms timeout without waiting.
    sim.last_camera_command_ms = int(time.monotonic() * 1000) - 2000
    t = wait_telemetry(client, lambda x: x["camera_link_lost"] is True, timeout=2.0)
    assert t is not None
    assert t["mode"] == "CAMERA"
    # HOLD behavior: targets stay at the last commanded target; no new target.
    for f in t["fingers"]:
        assert f["target_position"] == pytest.approx(165.0, abs=0.01)
    # A new camera command restores the link.
    r = cmd(client, {"command": "SET_POSITION", "finger": 1, "position": 160.0, "source": "camera"})
    assert r["ok"]
    t = wait_telemetry(client, lambda x: x["camera_link_lost"] is False, timeout=2.0)
    assert t is not None

    # STOP safe behavior: on timeout all targets snap to the present position.
    assert cmd(client, {"command": "SET_SAFE_BEHAVIOR", "behavior": "stop"})["ok"]
    assert cmd(client, {"command": "SET_POSITION", "finger": 1, "position": 145.0, "source": "camera"})["ok"]
    sim.last_camera_command_ms = int(time.monotonic() * 1000) - 2000
    t = wait_telemetry(client, lambda x: x["camera_link_lost"] is True, timeout=2.0)
    assert t is not None
    f1 = fingers_by_id(t)[1]
    assert f1["target_position"] == pytest.approx(f1["commanded_position"], abs=0.05)
    # Stopped at its present position, not at the requested 145 deg target.
    assert f1["target_position"] != pytest.approx(145.0, abs=0.5)
    assert f1["min_angle"] <= f1["target_position"] <= f1["max_angle"]


def test_gesture_poses_library_and_rest_persistence(backend):
    client, app = backend
    control_mode(client, "MANUAL", enable=True, grip="firm")
    sim = app.state.device.sim
    # Move to a recognizable custom pose and save it in the controller.
    pose = [159.0, 162.0, 166.0, 169.0, 163.0]
    assert cmd(client, {"command": "SET_POSITIONS", "positions": pose})["ok"]
    r = cmd(client, {"command": "SAVE_POSE", "name": "custom_pose"})
    assert r["ok"]
    r = cmd(client, {"command": "SAVE_POSE", "name": "open_hand"})
    assert not r["ok"] and r["code"] == "INVALID_ARGUMENT"
    r = cmd(client, {"command": "SAVE_POSE", "name": "bad name!"})
    assert not r["ok"] and r["code"] == "INVALID_ARGUMENT"
    gestures = cmd(client, {"command": "LIST_GESTURES"})
    assert gestures["type"] == "gestures"
    names = {g["name"] for g in gestures["gestures"]}
    assert {"open_hand", "closed_fist", "pointing", "peace", "thumbs_up", "pinch", "custom_pose"} <= names
    custom = next(g for g in gestures["gestures"] if g["name"] == "custom_pose")
    assert custom["builtin"] is False and custom["keyframes"] == 1
    peace = next(g for g in gestures["gestures"] if g["name"] == "peace")
    assert peace["fractions"] == [1.0, 0.0, 0.0, 1.0, 1.0]

    # Playback requires GESTURE mode and finishes after the keyframe duration.
    r = cmd(client, {"command": "PLAY_GESTURE", "name": "peace", "source": "manual"})
    assert not r["ok"] and r["code"] == "WRONG_MODE"
    assert cmd(client, {"command": "SET_MODE", "mode": "GESTURE"})["ok"]
    r = cmd(client, {"command": "PLAY_GESTURE", "name": "peace", "source": "manual"})
    assert r["ok"]
    t = wait_telemetry(
        client,
        lambda x: x["gesture_playing"] is True and x["active_gesture"] == "peace" and x,
        timeout=2.0,
    )
    assert t is not None
    # Target fractions map to the calibrated open/closed angles.
    by_id = fingers_by_id(t)
    for fid, frac in zip((1, 2, 3, 4, 5), (1.0, 0.0, 0.0, 1.0, 1.0)):
        f = by_id[fid]
        expected = f["open_angle"] + frac * (f["closed_angle"] - f["open_angle"])
        assert f["target_position"] == pytest.approx(expected, abs=0.01)
    t = wait_telemetry(client, lambda x: x["gesture_playing"] is False, timeout=3.0)
    assert t is not None
    # Custom gesture replay also works.
    r = cmd(client, {"command": "PLAY_GESTURE", "name": "custom_pose", "source": "gesture"})
    assert r["ok"]
    t = wait_telemetry(
        client,
        lambda x: x["active_gesture"] == "custom_pose" and x["gesture_playing"] is True and x,
        timeout=2.0,
    )
    assert t is not None
    t = wait_telemetry(client, lambda x: x["gesture_playing"] is False, timeout=3.0)
    assert t is not None
    # LOAD_POSE replays a controller-stored pose as a single target pose.
    assert cmd(client, {"command": "SET_MODE", "mode": "MANUAL"})["ok"]
    r = cmd(client, {"command": "LOAD_POSE", "name": "custom_pose", "source": "manual"})
    assert r["ok"], r
    t = snapshot(client)
    for f, angle in zip(t["fingers"], pose):
        assert f["target_position"] == pytest.approx(angle, abs=0.05)
    r = cmd(client, {"command": "LOAD_POSE", "name": "does_not_exist"})
    assert not r["ok"] and r["code"] == "NOT_FOUND"
    r = cmd(client, {"command": "DELETE_POSE", "name": "peace"})
    assert not r["ok"] and r["code"] == "INVALID_ARGUMENT"
    r = cmd(client, {"command": "DELETE_POSE", "name": "custom_pose"})
    assert r["ok"]
    r = cmd(client, {"command": "DELETE_POSE", "name": "custom_pose"})
    assert not r["ok"] and r["code"] == "NOT_FOUND"

    # REST pose store: save, list, load through the dashboard flow (it sends
    # SET_POSITIONS with the saved absolute angles), and delete.
    assert cmd(client, {"command": "SET_MODE", "mode": "MANUAL"})["ok"]
    api_angles = [170.0, 159.0, 157.0, 162.0, 166.0]
    response = client.post("/api/poses", json={"name": "api_pose", "angles": api_angles})
    assert response.status_code == 200, response.text
    saved = response.json()["pose"]
    assert saved["name"] == "api_pose"
    assert len(saved["fractions"]) == 5
    assert (app.state.settings.data_dir / "poses.json").is_file()
    listed = client.get("/api/poses").json()["poses"]
    assert any(p["name"] == "api_pose" for p in listed)
    assert client.post("/api/poses", json={"name": "open_hand", "angles": api_angles}).status_code == 400
    assert client.post("/api/poses", json={"name": "bad name", "angles": api_angles}).status_code == 400
    assert client.post("/api/poses", json={"name": "short", "angles": [1, 2, 3]}).status_code == 400
    assert client.post("/api/poses", json={"name": "letters", "angles": ["a", 2, 3, 4, 5]}).status_code == 400
    loaded = next(p for p in listed if p["name"] == "api_pose")
    r = cmd(client, {"command": "SET_POSITIONS", "positions": loaded["angles"], "source": "manual"})
    assert r["ok"], r
    t = snapshot(client)
    for f, angle in zip(t["fingers"], api_angles):
        assert f["target_position"] == pytest.approx(angle, abs=0.05)
    assert client.delete("/api/poses/api_pose").status_code == 200
    assert client.delete("/api/poses/api_pose").status_code == 404
    assert client.delete("/api/poses/open_hand").status_code == 404
    # REST command endpoint still validates payloads.
    assert client.post("/api/command", json={"command": "NOPE"}).json()["code"] == "UNKNOWN_COMMAND"


def test_twin_read_only_feed_mapping_and_static_assets(backend, tmp_path):
    import shutil
    from digital_twin.urdf_importer import reset_imported_urdf

    # Verify placeholder baseline on a clean twin directory copy.
    twin_copy = tmp_path / "digital_twin_placeholder"
    shutil.copytree(REPO_ROOT / "digital_twin", twin_copy)
    reset_imported_urdf(twin_copy)
    ph_app = make_app(BackendSettings(mode="simulate", data_dir=tmp_path / "ph_data", log_enabled=False, twin_dir=twin_copy))
    with TestClient(ph_app) as ph_client:
        info = ph_client.get("/api/twin/mapping").json()
        mapping = info["mapping"]
        assert mapping["base_frame"] == "hand_base"
        assert mapping["placeholder"] is True
        assert len(mapping["joints"]) == 5
        assert info["simulated"] is True
        assert [j["joint_name"] for j in mapping["joints"]] == [
            "thumb_joint", "index_joint", "middle_joint", "ring_joint", "little_joint"
        ]

    client, app = backend
    live_info = client.get("/api/twin/mapping").json()
    assert live_info["simulated"] is True
    assert len(live_info["mapping"]["joints"]) >= 5
    # Static browser twin assets.
    html = client.get("/twin/")
    assert html.status_code == 200 and "digital twin" in html.text.lower()
    assert 'id="twin-canvas"' in html.text and "twin.js" in html.text
    assert client.get("/twin/twin.js").status_code == 200
    assert client.get("/twin/three.min.js").status_code == 200

    # Read-only WebSocket feed.
    with client.websocket_connect("/ws/twin") as ws:
        hello = ws.receive_json()
        assert hello["type"] == "hello"
        assert hello["data"]["read_only"] is True
        first = ws_read_until(ws, "telemetry")
        assert first["data"]["simulated"] is True
        ws.send_json({"type": "ping"})
        pong = ws_read_until(ws, "pong")
        assert pong["type"] == "pong"
        # Commands are rejected; the twin cannot drive the hand.
        ws.send_json({"type": "command", "message": {"command": "SET_MODE", "mode": "MANUAL"}})
        err = ws_read_until(ws, "error")
        assert err["code"] == "INVALID_COMMAND"
        # Receive live joint updates after a manual movement.
        assert cmd(client, {"command": "SET_MODE", "mode": "MANUAL"})["ok"]
        assert cmd(client, {"command": "ENABLE", "finger": 0})["ok"]
        assert cmd(client, {"command": "SET_POSITION", "finger": 2, "position": 160.0})["ok"]

        def finger2_moved(msg):
            data = msg.get("data") or {}
            fingers = {f["id"]: f for f in data.get("fingers", [])}
            return abs(fingers.get(2, {}).get("commanded_position", 180.0) - 160.0) < 2.0

        update = ws_read_until(ws, "telemetry", limit=200, match=finger2_moved)
        fingers = {f["id"]: f for f in update["data"]["fingers"]}
        angle = fingers[2]["commanded_position"]
        # Same formula as joint_mapping.yaml/bridge: direction*(servo-zero)+offset.
        mapped = -1.0 * (angle - 90.0) * (3.141592653589793 / 180.0)
        assert -1.6 <= mapped <= 1.6
        assert mapped != pytest.approx(-90 * 3.141592653589793 / 180.0, abs=1e-3)
        # Finger 1 did not move.
        assert fingers[1]["commanded_position"] == fingers[1]["open_angle"]


def test_session_logging_records_commands_telemetry_and_events(tmp_path):
    settings = BackendSettings(mode="simulate", data_dir=tmp_path, log_enabled=True)
    app = make_app(settings)
    with TestClient(app) as client:
        log_path = Path(app.state.log_path)
        assert log_path.parent == tmp_path / "logs"
        assert cmd(client, {"command": "SET_MODE", "mode": "MANUAL"})["ok"]
        assert cmd(client, {"command": "ENABLE", "finger": 0})["ok"]
        assert cmd(client, {"command": "SET_POSITION", "finger": 1, "position": 160.0})["ok"]
        assert not cmd(client, {"command": "SET_POSITION", "finger": 1, "position": 999.0})["ok"]
        assert cmd(client, {"command": "EMERGENCY_STOP", "reason": "log test"})["ok"]
        wait_until(lambda: log_path.exists() and log_path.stat().st_size > 0, timeout=2.0)
        time.sleep(0.3)
    lines = [json.loads(line) for line in log_path.read_text(encoding="utf-8").splitlines() if line.strip()]
    assert lines, "session log must not be empty"
    assert all("logged_at" in record for record in lines)
    kinds = [record.get("kind") for record in lines]
    assert kinds.count("command") >= 4
    assert kinds.count("response") >= 4
    assert any(record.get("type") == "telemetry" for record in lines)
    telemetry_records = [r for r in lines if r.get("type") == "telemetry"]
    assert telemetry_records[0]["data"]["simulated"] is True
    assert len(telemetry_records[0]["data"]["fingers"]) == 5
    assert any(r.get("kind") == "command" and r.get("message", {}).get("command") == "EMERGENCY_STOP" for r in lines)
    assert any(r.get("type") == "event" and r.get("data", {}).get("event") == "estop" for r in lines)
    assert any(r.get("kind") == "pose_saved" for r in lines) is False  # no pose saved in this test


def test_finger_selection_limit_switch_and_workbench_assets(backend):
    client, app = backend
    sim = app.state.device.sim

    # Frontend exposes finger selector, connection bar & ?v=15 assets.
    idx = client.get("/")
    assert idx.status_code == 200
    assert "styles.css?v=15" in idx.text and "app.js?v=15" in idx.text
    assert 'id="finger-mode-segmented"' in idx.text and 'id="manual-finger-toggles"' in idx.text
    assert 'id="link-mode-segmented"' in idx.text and 'id="input-serial-port"' in idx.text and 'id="input-tcp-host"' in idx.text
    assert 'data-role="limit-pill"' in client.get("/app.js").text

    # Simulate physical I2 & I4 active-LOW and rescan in Auto mode.
    sim.set_aux_input(2, True, 0)
    sim.set_aux_input(4, True, 0)
    r = cmd(client, {"command": "RESCAN_FINGERS", "source": "manual"})
    assert r["ok"] and r["value"] == 2
    t = wait_telemetry(client, lambda x: x.get("finger_select_mode") == "auto" and x.get("attached_fingers") == 2)
    by_id = fingers_by_id(t)
    assert by_id[2]["available"] is True and by_id[4]["available"] is True
    assert by_id[1]["available"] is False and by_id[1]["fault"] is False

    # Move S2 (open=180, closed=0) off home switch then trigger HIGH->LOW limit stop.
    assert cmd(client, {"command": "SET_MODE", "mode": "MANUAL"})["ok"]
    assert cmd(client, {"command": "ENABLE", "finger": 2})["ok"]
    assert cmd(client, {"command": "SET_POSITION", "finger": 2, "position": 140.0})["ok"]
    wait_telemetry(client, lambda x: fingers_by_id(x)[2]["commanded_position"] < 170.0)
    sim.set_aux_input(2, False, 500)
    assert cmd(client, {"command": "SET_POSITION", "finger": 2, "position": 141.0})["ok"]
    wait_telemetry(client, lambda x: fingers_by_id(x)[2]["moving"] is True)
    sim.set_aux_input(2, True, 600)
    t_lim = wait_telemetry(client, lambda x: fingers_by_id(x)[2]["limit_triggered"] is True)
    assert fingers_by_id(t_lim)[2]["limit_direction"] == -1
    assert cmd(client, {"command": "SET_POSITION", "finger": 2, "position": 140.0})["code"] == "LIMIT_VIOLATION"
    assert cmd(client, {"command": "SET_POSITION", "finger": 2, "position": 175.0})["ok"]

    # Manual finger toggle overrides Auto detection.
    r_man = cmd(client, {"command": "SET_FINGER_SELECTION", "fingers": [True, False, False, False, False]})
    assert r_man["ok"] and r_man["value"] == 1
    t_man = wait_telemetry(client, lambda x: x.get("finger_select_mode") == "manual" and x.get("attached_fingers") == 1)
    by_id_man = fingers_by_id(t_man)
    assert by_id_man[1]["available"] is True and by_id_man[2]["available"] is False


def test_twin_urdf_import_and_reset_endpoints(tmp_path):
    import shutil
    from digital_twin.urdf_importer import reset_imported_urdf

    twin_copy = tmp_path / "digital_twin"
    shutil.copytree(REPO_ROOT / "digital_twin", twin_copy)
    reset_imported_urdf(twin_copy)
    settings = BackendSettings(mode="simulate", data_dir=tmp_path / "data", log_enabled=False, twin_dir=twin_copy)
    app = make_app(settings)
    with TestClient(app) as client:
        # Initial placeholder URDF endpoint.
        cur = client.get("/api/twin/urdf").json()
        assert cur["imported"] is False
        assert cur["summary"]["robot_name"] == "modular_hand"
        assert client.get(cur["urdf_url"]).status_code == 200

        # Import a custom URDF + ASCII STL mesh.
        urdf_xml = """<?xml version="1.0"?>
        <robot name="imported_hand">
          <link name="wrist_base"/>
          <link name="thumb_phalanx"><visual><geometry><mesh filename="package://hand/meshes/thumb.stl"/></geometry></visual></link>
          <joint name="thumb_curl" type="revolute">
            <parent link="wrist_base"/><child link="thumb_phalanx"/>
            <origin xyz="0 0 0" rpy="0 0 0"/><axis xyz="0 1 0"/>
            <limit lower="0.0" upper="1.5" effort="0.5" velocity="2.0"/>
          </joint>
        </robot>"""
        stl_b64 = base64.b64encode(b"solid t\nendsolid t\n").decode("ascii")
        imp = client.post("/api/twin/import", json={"urdf_xml": urdf_xml, "meshes": [{"name": "thumb.stl", "content_b64": stl_b64}]})
        assert imp.status_code == 200, imp.text
        body = imp.json()
        assert body["imported"] is True
        assert body["summary"]["robot_name"] == "imported_hand"
        assert body["summary"]["missing_meshes"] == []
        assert client.get("/twin/description/imported/meshes/thumb.stl").status_code == 200
        assert client.get("/api/twin/mapping").json()["imported"] is True

        # Reset restores placeholder URDF.
        rst = client.post("/api/twin/reset")
        assert rst.status_code == 200 and rst.json()["imported"] is False
        assert client.get("/api/twin/mapping").json()["imported"] is False


def test_device_runtime_connection_switching(backend):
    import socket
    import threading

    client, _app = backend

    info = client.get("/api/device")
    assert info.status_code == 200
    body = info.json()
    assert body["device"]["mode"] == "simulate"
    assert body["device"]["simulated"] is True
    assert body["device"]["serial_port"] == "COM5"
    assert body["device"]["tcp_host"] == "192.168.4.50"
    assert body["device"]["tcp_port"] == 8765
    assert isinstance(body["serial_ports"], list)

    # Reject invalid parameters cleanly.
    assert client.post("/api/device/connect", json={"mode": "bluetooth"}).status_code == 400
    assert client.post("/api/device/connect", json={"mode": "serial", "serial_port": "  "}).status_code == 400
    assert client.post("/api/device/connect", json={"mode": "tcp", "tcp_host": "bad host"}).status_code == 400
    assert client.post("/api/device/connect", json={"mode": "tcp", "tcp_host": "127.0.0.1", "tcp_port": 70000}).status_code == 400

    # Spin up a tiny loopback TCP device sending valid telemetry on connect.
    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.bind(("127.0.0.1", 0))
    srv.listen(1)
    tcp_port = srv.getsockname()[1]
    stop_evt = threading.Event()
    accepted = []

    def serve_once():
        srv.settimeout(2.0)
        try:
            conn, _ = srv.accept()
            accepted.append(conn)
            fake_tlm = {
                "type": "telemetry",
                "simulated": False,
                "mode": "SAFE",
                "estop": False,
                "firmware": "1.0.0-hw",
                "fingers": [{"id": i, "available": True, "enabled": False, "position": 150.0,
                             "commanded_position": 150.0, "target_position": 150.0} for i in range(1, 6)],
            }
            conn.sendall((json.dumps(fake_tlm) + "\n").encode("utf-8"))
            while not stop_evt.is_set():
                time.sleep(0.05)
        except Exception:
            pass

    t = threading.Thread(target=serve_once, daemon=True)
    t.start()
    try:
        sw = client.post(
            "/api/device/connect",
            json={"mode": "wifi", "tcp_host": "127.0.0.1", "tcp_port": tcp_port},
        )
        assert sw.status_code == 200, sw.text
        wait_until(lambda: client.get("/api/device").json()["device"]["connected"] is True, timeout=3.0)
        dev = client.get("/api/device").json()["device"]
        assert dev["mode"] == "tcp"
        assert dev["simulated"] is False
        assert dev["tcp_host"] == "127.0.0.1"
        assert dev["tcp_port"] == tcp_port
        wait_until(lambda: (client.get("/api/telemetry").json()["data"] or {}).get("firmware") == "1.0.0-hw", timeout=2.0)
    finally:
        stop_evt.set()
        for conn in accepted:
            try:
                conn.close()
            except Exception:
                pass
        srv.close()
        t.join(timeout=1.0)

    # Switching to an invalid serial port stays non-blocking and reports status safely.
    sw_ser = client.post(
        "/api/device/connect",
        json={"mode": "serial", "serial_port": "COM999", "baud": 230400},
    )
    assert sw_ser.status_code == 200
    assert sw_ser.json()["device"]["mode"] == "serial"
    assert sw_ser.json()["device"]["serial_port"] == "COM999"
    assert sw_ser.json()["device"]["baud"] == 230400

    # Switch cleanly back to simulate mode so hardware-free simulation resumes.
    sw_sim = client.post("/api/device/connect", json={"mode": "simulate"})
    assert sw_sim.status_code == 200
    assert sw_sim.json()["device"]["mode"] == "simulate"
    assert sw_sim.json()["device"]["simulated"] is True
    assert sw_sim.json()["device"]["connected"] is True
    tlm_back = wait_telemetry(client, lambda x: x is not None and x.get("simulated") is True, timeout=2.5)
    assert tlm_back["simulated"] is True
