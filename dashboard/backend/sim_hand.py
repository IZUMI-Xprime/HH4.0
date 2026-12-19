"""Software simulator of the five-finger hand controller.

The simulator implements the same newline-JSON command protocol as the
firmware so the dashboard and vision app can be developed without hardware.
Every telemetry frame it produces has ``"simulated": true``. The motion,
current, contact and safety models are deliberately simple approximations;
they are NOT evidence that the real hardware behaves this way.
"""

from __future__ import annotations

import copy
import math
import re
import sys
import time
from collections import deque
from pathlib import Path
from typing import Any, Deque, Dict, Iterable, List, Optional, Tuple

import yaml

REPO_ROOT = Path(__file__).resolve().parents[2]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

try:
    from digital_twin.collision import FingerCollisionAvoidance, load_active_collision_model
except Exception:  # pragma: no cover - optional if digital_twin absent
    FingerCollisionAvoidance = None  # type: ignore[misc, assignment]
    load_active_collision_model = None  # type: ignore[assignment]

FIRMWARE_VERSION = "1.0.0-sim"
FINGER_NAMES = ["Thumb", "Index", "Middle", "Ring", "Little"]
BUILTIN_GESTURES = {
    "open_hand": {"fractions": [0.0, 0.0, 0.0, 0.0, 0.0], "duration_ms": 700},
    "closed_fist": {"fractions": [1.0, 1.0, 1.0, 1.0, 1.0], "duration_ms": 700},
    "pointing": {"fractions": [1.0, 0.0, 1.0, 1.0, 1.0], "duration_ms": 700},
    "peace": {"fractions": [1.0, 0.0, 0.0, 1.0, 1.0], "duration_ms": 700},
    "thumbs_up": {"fractions": [0.0, 1.0, 1.0, 1.0, 1.0], "duration_ms": 700},
    "pinch": {"fractions": [0.85, 0.85, 0.10, 0.10, 0.10], "duration_ms": 700},
}
MODES = {"MANUAL", "CAMERA", "GESTURE", "DIGITAL_TWIN", "CALIBRATION", "SAFE"}
SOURCES = {"manual", "camera", "gesture", "twin", "calibration", "system"}
GRIP_SPEED = {"gentle": 0.50, "normal": 0.80, "firm": 1.00}
GRIP_CURRENT = {"gentle": 0.60, "normal": 0.80, "firm": 0.95}
PROFILES = {"linear", "trapezoid", "scurve"}
NAME_RE = re.compile(r"^[A-Za-z0-9_-]{1,23}$")
SHUNT_OHMS = 0.5658312356353288
ADC_FULL_SCALE = 1.9
CAMERA_TIMEOUT_MS = 750


def _clamp(value: float, low: float, high: float) -> float:
    return low if value < low else high if value > high else value


def _is_number(value: Any) -> bool:
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(float(value))


def _is_int(value: Any) -> bool:
    return isinstance(value, int) and not isinstance(value, bool)


class SimFinger:
    def __init__(self, cfg: Dict[str, Any]) -> None:
        self.cfg = copy.deepcopy(cfg)
        self.id = int(self.cfg["id"])
        self.name = str(self.cfg["name"])
        self.min_angle = float(self.cfg["min_angle"])
        self.max_angle = float(self.cfg["max_angle"])
        self.open_angle = float(self.cfg["open_angle"])
        self.closed_angle = float(self.cfg["closed_angle"])
        self.max_speed = float(self.cfg["max_speed"])
        self.max_accel = float(self.cfg["max_accel"])
        self.max_jerk = float(self.cfg["max_jerk"])
        self.speed_base = float(self.cfg["default_speed"])
        self.accel_base = float(self.cfg["default_accel"])
        self.jerk_base = float(self.cfg["default_jerk"])
        self.profile = str(self.cfg.get("default_profile", "trapezoid")).lower()
        if self.profile not in PROFILES:
            self.profile = "trapezoid"
        self.warn_current = float(self.cfg["warn_current_a"])
        self.max_current = float(self.cfg["max_current_a"])
        self.contact_delta = float(self.cfg["contact_delta_a"])
        self.idle_baseline = float(self.cfg.get("idle_baseline_a", 0.06))
        self.contact_hold_ms = 60.0
        self.overload_ms = 120.0
        self.grip_profile = "normal"

        self.configured = True
        self.auto_attached = True
        self.manual_selected = True
        self.available = True
        self.left_home_switch = True
        self.limit_triggered = False
        self.limit_hit_dir = 0
        self._last_motion_dir = 0

        self.position = self.open_angle
        self.target = self.open_angle
        self.velocity = 0.0
        self.acceleration = 0.0
        self.enabled = False
        self.relaxed = True
        self.fault = False
        self.calibrated = False
        self.open_calibrated = False
        self.closed_calibrated = False
        self.baseline_calibrated = False

        self.current = 0.0
        self.peak_current = 0.0
        self.raw_adc = 0
        self.filtered_adc = 0.0
        self.shunt_voltage = 0.0
        self.baseline = self.idle_baseline
        self.idle_current = self.idle_baseline
        self.movement_current = self.idle_baseline
        self.deviation = 0.0
        self.load_level = 0.0
        self.contact = False
        self.contact_timer_ms = 0.0
        self.release_timer_ms = 0.0
        self.warning = False
        self.warn_timer_ms = 0.0
        self.overload_timer_ms = 0.0
        self.force_calibrated = False
        self.force_n_per_a = 0.0
        self.force_offset_n = 0.0
        self.injected_current: Optional[float] = None
        self._sim_noise_phase = self.id * 1.7
        self._previous_contact = False
        self._previous_warning = False
        self._previous_fault = False
        self.collision_avoided = False
        self.colliding_with: List[int] = []
        self.min_clearance_mm = 999.0
        self._previous_collision_avoided = False

    # -- effective limits -------------------------------------------------
    @property
    def speed_limit(self) -> float:
        return self.speed_base * GRIP_SPEED[self.grip_profile]

    @property
    def accel_limit(self) -> float:
        return self.accel_base * GRIP_SPEED[self.grip_profile]

    @property
    def jerk_limit(self) -> float:
        return self.jerk_base * GRIP_SPEED[self.grip_profile]

    @property
    def effective_warn(self) -> float:
        return self.warn_current * GRIP_CURRENT[self.grip_profile]

    @property
    def effective_max(self) -> float:
        return self.max_current * GRIP_CURRENT[self.grip_profile]

    @property
    def moving(self) -> bool:
        if self.collision_avoided:
            return False
        return abs(self.target - self.position) > 1e-4 or abs(self.velocity) > 1e-4

    @property
    def controllable(self) -> bool:
        return self.available and self.enabled and not self.fault and not self.relaxed

    def fraction(self, angle: float) -> float:
        span = self.closed_angle - self.open_angle
        if abs(span) < 1e-6:
            return 0.0
        return _clamp((angle - self.open_angle) / span, 0.0, 1.0)

    def angle_for_fraction(self, frac: float) -> float:
        angle = self.open_angle + _clamp(frac, 0.0, 1.0) * (self.closed_angle - self.open_angle)
        return _clamp(angle, self.min_angle, self.max_angle)

    def stop(self) -> None:
        self.target = self.position
        self.velocity = 0.0
        self.acceleration = 0.0
        self.collision_avoided = False
        self.colliding_with = []

    def set_target(self, angle: float, lo: Optional[float] = None, hi: Optional[float] = None) -> None:
        lo_v = self.min_angle if lo is None else float(lo)
        hi_v = self.max_angle if hi is None else float(hi)
        self.target = _clamp(float(angle), lo_v, hi_v)

    def update_motion(self, dt: float, lo: Optional[float] = None, hi: Optional[float] = None) -> None:
        if not self.enabled or self.fault or self.relaxed:
            return
        error = self.target - self.position
        if abs(error) < 1e-5 and abs(self.velocity) < 1e-4:
            self.position = self.target
            self.velocity = 0.0
            self.acceleration = 0.0
            return
        speed = self.speed_limit
        accel = self.accel_limit
        jerk = self.jerk_limit
        sign = 1.0 if error > 0 else -1.0 if error < 0 else 0.0

        if self.profile == "linear":
            self.acceleration = 0.0
            self.velocity = sign * speed if sign != 0 else 0.0
            step = self.velocity * dt
            if abs(step) >= abs(error):
                self.position = self.target
                self.velocity = 0.0
            else:
                self.position += step
        elif self.profile == "trapezoid":
            braking = math.sqrt(2.0 * accel * abs(error))
            desired = sign * min(speed, braking)
            dv = _clamp(desired - self.velocity, -accel * dt, accel * dt)
            self.velocity += dv
            self.acceleration = 0.0
            step = self.velocity * dt
            if sign * step >= abs(error):
                self.position = self.target
                self.velocity = 0.0
            else:
                self.position += step
        else:  # scurve
            b = accel / (2.0 * jerk)
            bound = accel * (math.sqrt(b * b + 2.0 * abs(error) / accel) - b)
            cruise = min(speed, bound)
            desired_velocity = sign * cruise
            desired_accel = _clamp((desired_velocity - self.velocity) / max(dt, 1e-4), -accel, accel)
            self.acceleration += _clamp(desired_accel - self.acceleration, -jerk * dt, jerk * dt)
            next_velocity = self.velocity + self.acceleration * dt
            if sign > 0 and next_velocity > cruise:
                next_velocity, self.acceleration = cruise, 0.0
            elif sign < 0 and next_velocity < -cruise:
                next_velocity, self.acceleration = -cruise, 0.0
            elif sign == 0:
                next_velocity, self.acceleration = 0.0, 0.0
            self.velocity = next_velocity
            step = self.velocity * dt
            if sign * step >= abs(error):
                self.position = self.target
                self.velocity = 0.0
                self.acceleration = 0.0
            else:
                self.position += step
        lo_v = self.min_angle if lo is None else float(lo)
        hi_v = self.max_angle if hi is None else float(hi)
        self.position = _clamp(self.position, lo_v, hi_v)

    def update_current(self, dt_s: float, now_ms: int) -> List[Tuple[str, str]]:
        """Update simulated current/contact/protection. Returns event tuples."""
        events: List[Tuple[str, str]] = []
        dt_ms = dt_s * 1000.0
        target_frac = self.fraction(self.target)
        pos_frac = self.fraction(self.position)

        # Simulation model: closing past ~80% of travel meets a soft object.
        # The resulting load raises current by ~1.6x the contact threshold,
        # which demonstrates load estimation without ever faking Newtons.
        in_object = target_frac >= 0.80 and pos_frac >= 0.78
        speed_ratio = min(1.0, abs(self.velocity) / max(1.0, self.speed_limit))
        current = self.baseline + 0.010 + 0.045 * speed_ratio
        if in_object:
            current += self.contact_delta * 1.6 + 0.015 * max(0.0, target_frac - 0.8) / 0.2
        if self.relaxed:
            current = 0.0
        else:
            current += 0.005
        if self.injected_current is not None:
            current = float(self.injected_current)
        # Small deterministic ripple so the dashboard graph moves like real ADC data.
        current += 0.0015 * math.sin(now_ms * 0.013 + self._sim_noise_phase)
        current = max(0.0, current)
        if self.relaxed:
            current = 0.0 if self.injected_current is None else float(self.injected_current)

        self.current = current
        self.peak_current = max(self.peak_current, current)
        self.raw_adc = int(round(_clamp(current * SHUNT_OHMS / ADC_FULL_SCALE, 0.0, 1.0) * 4095.0))
        self.shunt_voltage = self.raw_adc / 4095.0 * ADC_FULL_SCALE
        self.filtered_adc = float(self.raw_adc)
        # Use the quantized reading for deviation so it resembles hardware.
        measured = self.shunt_voltage / SHUNT_OHMS
        self.deviation = measured - self.baseline

        # Contact detection with hold time and hysteresis.
        release_threshold = self.contact_delta * 0.65
        if not self.contact:
            if self.deviation > self.contact_delta:
                self.contact_timer_ms += dt_ms
                if self.contact_timer_ms >= self.contact_hold_ms:
                    self.contact = True
                    self.contact_timer_ms = 0.0
            else:
                self.contact_timer_ms = 0.0
        else:
            if self.deviation < release_threshold:
                self.release_timer_ms += dt_ms
                if self.release_timer_ms >= self.contact_hold_ms:
                    self.contact = False
                    self.release_timer_ms = 0.0
            else:
                self.release_timer_ms = 0.0

        # Warning / severe overcurrent.
        if not self.warning:
            if measured > self.effective_warn:
                self.warn_timer_ms += dt_ms
                if self.warn_timer_ms >= self.overload_ms * 0.5:
                    self.warning = True
                    self.warn_timer_ms = 0.0
            else:
                self.warn_timer_ms = 0.0
        elif measured < self.effective_warn * 0.92:
            self.warning = False

        if not self.fault:
            if measured > self.effective_max:
                self.overload_timer_ms += dt_ms
                if self.overload_timer_ms >= self.overload_ms:
                    self.fault = True
                    self.enabled = False
                    self.stop()
                    self.overload_timer_ms = 0.0
            else:
                self.overload_timer_ms = 0.0

        # Baselines: adapt at idle only; never learn a held object as baseline.
        if not self.moving and not self.contact and not self.fault:
            self.idle_current = 0.02 * measured + 0.98 * self.idle_current
            if abs(measured - self.baseline) < self.contact_delta * 0.25:
                self.baseline = 0.002 * measured + 0.998 * self.baseline
        elif self.moving and not self.contact and not self.fault:
            self.movement_current = 0.05 * measured + 0.95 * self.movement_current

        span = self.effective_max - self.baseline
        self.load_level = _clamp((measured - self.baseline) / span, 0.0, 1.0) if span > 1e-4 else 0.0
        self.deviation = measured - self.baseline

        if self.contact != self._previous_contact:
            events.append(("contact_on" if self.contact else "contact_off",
                           "contact detected" if self.contact else "contact released"))
        if self.warning != self._previous_warning:
            # Only emit on rising warning; clearing is visible in telemetry.
            if self.warning:
                events.append(("finger_warning", "overcurrent warning"))
        if self.fault and not self._previous_fault:
            events.append(("finger_fault", "overcurrent fault"))
        self._previous_contact = self.contact
        self._previous_warning = self.warning
        self._previous_fault = self.fault
        return events


class SimulatedHand:
    """Protocol-compatible simulated controller."""

    def __init__(self, robot_config_path: str | Path, twin_dir: Optional[str | Path] = None) -> None:
        data = yaml.safe_load(Path(robot_config_path).read_text(encoding="utf-8"))
        self.robot_config = data
        self.fingers: List[SimFinger] = [SimFinger(item) for item in sorted(data["fingers"], key=lambda f: f["id"])]
        self.mode = "SAFE"
        self.estop = False
        self.estop_reason = ""
        self.safe_behavior = "hold"
        self.camera_link_lost = False
        self.last_camera_command_ms: Optional[int] = None
        self._gesture_playing = False
        self._active_gesture: Optional[str] = None
        self._active_keyframes: List[Dict[str, Any]] = []
        self._gesture_keyframe = 0
        self._gesture_start_ms = 0
        self._gesture_generation = 0
        self.custom_gestures: Dict[str, Dict[str, Any]] = {}
        self.events: Deque[Dict[str, Any]] = deque(maxlen=200)
        self._inputs = [False] * 5
        self.finger_select_mode = "manual"
        self.led_ring: Dict[str, Any] = {
            "count": 16,
            "gpio": 23,
            "enabled": True,
            "pattern": "status",
            "r": 0,
            "g": 170,
            "b": 255,
            "brightness": 80,
        }
        self._last_telemetry_ms = 0
        self._last_now_ms = 0
        self.collision_avoidance_enabled = False
        self._twin_dir = Path(twin_dir) if twin_dir is not None else (REPO_ROOT / "digital_twin")
        self._collision_model: Optional[Any] = None
        self._collision_step = 0
        self.min_finger_clearance_mm = 999.0
        self.reload_collision_model()

    def reload_collision_model(self, twin_dir: Optional[str | Path] = None) -> None:
        if twin_dir is not None:
            self._twin_dir = Path(twin_dir)
        if load_active_collision_model is not None and self._twin_dir.is_dir():
            self._collision_model = load_active_collision_model(self._twin_dir)
        else:
            self._collision_model = None

    def _available_count(self) -> int:
        return sum(1 for f in self.fingers if f.available)

    def _configured_count(self) -> int:
        return sum(1 for f in self.fingers if f.configured)

    def _limit_blocks_move(self, f: SimFinger, target_deg: float) -> bool:
        if not f.limit_triggered:
            return False
        delta = float(target_deg) - f.position
        if abs(delta) <= 1e-4:
            return False
        if f.limit_hit_dir == 0:
            return True
        return (f.limit_hit_dir > 0 and delta > 1e-4) or (f.limit_hit_dir < 0 and delta < -1e-4)

    def _infer_limit_direction(self, f: SimFinger) -> int:
        if f.moving:
            delta = f.target - f.position
            if delta > 1e-4:
                return 1
            if delta < -1e-4:
                return -1
        return f._last_motion_dir

    def _recompute_availability(self, now_ms: int, emit_events: bool) -> None:
        for i, f in enumerate(self.fingers):
            prev = f.available
            want = f.auto_attached if self.finger_select_mode == "auto" else f.manual_selected
            nxt = f.configured and want
            f.available = nxt
            if prev and not nxt:
                self._disable_finger(f, hold=False)
                f.limit_triggered = False
                f.limit_hit_dir = 0
                if emit_events:
                    self._event("finger_presence", f.id, now_ms, "finger detached")
            elif not prev and nxt:
                if not self._inputs[i]:
                    f.left_home_switch = True
                if emit_events:
                    self._event("finger_presence", f.id, now_ms, "finger attached")
        if self._gesture_playing and self._available_count() == 0:
            self._gesture_playing = False
            self._active_gesture = None

    def set_aux_input(self, finger: int, high: bool, now_ms: Optional[int] = None) -> None:
        if finger < 1 or finger > 5:
            return
        ts = self._last_now_ms if now_ms is None else int(now_ms)
        idx = finger - 1
        f = self.fingers[idx]
        prev = self._inputs[idx]
        self._inputs[idx] = bool(high)
        if not f.configured:
            return
        if self.finger_select_mode == "auto" and high and not f.auto_attached:
            f.auto_attached = True
            f.left_home_switch = False
            f.limit_triggered = False
            f.limit_hit_dir = 0
            self._recompute_availability(ts, True)
            return
        if not high:
            f.left_home_switch = True
            if f.limit_triggered:
                f.limit_triggered = False
                f.limit_hit_dir = 0
                self._event("limit_cleared", f.id, ts, "limit switch released")
            return
        if not prev and high and f.left_home_switch and f.available:
            direction = self._infer_limit_direction(f)
            f.stop()
            self._gesture_playing = False
            self._active_gesture = None
            f.limit_triggered = True
            f.limit_hit_dir = direction
            self._event(
                "limit_triggered",
                f.id,
                ts,
                "limit switch triggered; motion stopped" if direction != 0 else "limit switch triggered while idle",
            )

    # -- helpers ----------------------------------------------------------
    def _finger_index(self, value: Any) -> Tuple[Optional[int], Optional[str]]:
        if not _is_int(value) or value < 1 or value > 5:
            return None, "finger must be an integer 1..5"
        return int(value) - 1, None

    def _allows(self, mode: str, source: str, cls: str) -> bool:
        if cls == "maintenance":
            return source in ("manual", "system")
        if cls == "enable":
            return source in ("manual", "system") and mode != "SAFE"
        if cls == "calibration":
            return mode == "CALIBRATION" and source in ("calibration", "manual", "system")
        if cls == "playback":
            return mode == "GESTURE" and source in ("gesture", "manual", "system")
        if cls == "motion":
            if source == "system":
                return mode not in ("SAFE", "DIGITAL_TWIN")
            if mode == "MANUAL":
                return source == "manual"
            if mode == "CAMERA":
                return source == "camera"
            if mode == "GESTURE":
                return source == "gesture"
            if mode == "CALIBRATION":
                return source in ("calibration", "manual")
            return False
        return False

    def _event(self, name: str, finger: int, now_ms: int, message: str) -> None:
        self.events.append({"type": "event", "event": name, "finger": finger,
                            "timestamp_ms": int(now_ms), "message": message})

    def drain_events(self) -> List[Dict[str, Any]]:
        out = list(self.events)
        self.events.clear()
        return out

    def _response_base(self, msg: Dict[str, Any], command: str) -> Dict[str, Any]:
        base: Dict[str, Any] = {"command": command}
        if "id" in msg:
            base["id"] = msg["id"]
        else:
            base["id"] = None
        return base

    def _ok(self, msg: Dict[str, Any], command: str, value: Any = None) -> Dict[str, Any]:
        out = self._response_base(msg, command)
        out.update({"type": "ack", "ok": True, "message": "ok"})
        if value is not None:
            out["value"] = value
        return out

    def _err(self, msg: Dict[str, Any], command: str, code: str, message: str) -> Dict[str, Any]:
        out = self._response_base(msg, command)
        out.update({"type": "error", "ok": False, "code": code, "message": message})
        return out

    def _finish_gesture(self, now_ms: int) -> None:
        if self._gesture_playing:
            name = self._active_gesture or ""
            self._gesture_playing = False
            self._event("gesture_finished", 0, now_ms, name)

    def _stop_all(self, stop_gesture: bool = True) -> None:
        for f in self.fingers:
            f.stop()
        if stop_gesture:
            self._gesture_playing = False
            self._active_gesture = None

    def _camera_ok(self, source: str, now_ms: int) -> None:
        if self.mode != "CAMERA" or source != "camera":
            return
        if self.camera_link_lost:
            self.camera_link_lost = False
            self._event("camera_link_restored", 0, now_ms, "camera control restored")
        self.last_camera_command_ms = int(now_ms)

    # -- gesture helpers --------------------------------------------------
    def _find_gesture(self, name: Any) -> Optional[Dict[str, Any]]:
        if not isinstance(name, str):
            return None
        if name in BUILTIN_GESTURES:
            return BUILTIN_GESTURES[name]
        if name in self.custom_gestures:
            return self.custom_gestures[name]
        return None

    def _apply_fractions(self, fractions: Iterable[float]) -> Tuple[int, Optional[str]]:
        applied = 0
        first_code: Optional[str] = None
        for f, frac in zip(self.fingers, fractions):
            if not f.available:
                continue
            if not f.controllable:
                if first_code is None:
                    first_code = "FAULT_ACTIVE" if f.fault else "DISABLED"
                continue
            target = f.angle_for_fraction(float(frac))
            if self._limit_blocks_move(f, target):
                if first_code is None:
                    first_code = "LIMIT_VIOLATION"
                continue
            f.set_target(target)
            applied += 1
        if applied == 0:
            return 0, first_code or "NOT_READY"
        return applied, None

    def _apply_pose_targets(self, targets: Iterable[float]) -> Tuple[int, Optional[str]]:
        applied = 0
        first_code: Optional[str] = None
        for f, angle in zip(self.fingers, targets):
            if not f.available:
                continue
            if not f.controllable:
                if first_code is None:
                    first_code = "FAULT_ACTIVE" if f.fault else "DISABLED"
                continue
            target = float(angle)
            if self._limit_blocks_move(f, target):
                if first_code is None:
                    first_code = "LIMIT_VIOLATION"
                continue
            f.set_target(target)
            applied += 1
        if applied == 0:
            return 0, first_code or "NOT_READY"
        return applied, None

    # -- command entry point ---------------------------------------------
    def handle_command(self, msg: Dict[str, Any], now_ms: Optional[int] = None) -> Dict[str, Any]:
        if now_ms is None:
            now_ms = int(time.monotonic() * 1000)
        self._last_now_ms = int(now_ms)
        if not isinstance(msg, dict):
            return self._err({}, "", "INVALID_JSON", "message must be a JSON object")
        if "id" in msg and not _is_int(msg["id"]):
            return self._err(msg, "", "INVALID_ARGUMENT", "id must be an integer")
        command = msg.get("command")
        if not isinstance(command, str) or not command:
            return self._err(msg, "", "INVALID_COMMAND", "command must be a non-empty string")
        source = msg.get("source", "manual")
        if not isinstance(source, str) or source not in SOURCES:
            return self._err(msg, command, "INVALID_ARGUMENT", "unknown source")

        if command == "PING":
            if source == "camera":
                self._camera_ok(source, now_ms)
            return {"type": "pong", "id": msg.get("id"), "ok": True,
                    "firmware": FIRMWARE_VERSION, "timestamp_ms": int(now_ms), "simulated": True}
        if command == "HELLO":
            out = self._ok(msg, command)
            out.update({"protocol": 1, "firmware": FIRMWARE_VERSION, "board": "Simulated hand",
                        "mcu": "software simulation", "simulated": True, "fingers": 5})
            return out
        if command in ("GET_STATUS", "GET_CURRENT"):
            return self._ok(msg, command)
        if command == "GET_CONFIG":
            out = self._ok(msg, command)
            out.update({"config": self._config_payload()})
            return out
        if command == "LIST_GESTURES":
            return {"type": "gestures", "id": msg.get("id"), "active": self._active_gesture or "",
                    "playing": self._gesture_playing, "gestures": self._gesture_list()}

        if command in ("EMERGENCY_STOP", "ESTOP"):
            reason = msg.get("reason", "emergency stop")
            if not isinstance(reason, str):
                return self._err(msg, command, "INVALID_ARGUMENT", "reason must be a string")
            was = self.estop
            self.estop = True
            self.estop_reason = reason or "emergency stop"
            self._stop_all()
            for f in self.fingers:
                self._disable_finger(f, hold=True)
            self.mode = "SAFE"
            self.camera_link_lost = False
            if not was:
                self._event("estop", 0, now_ms, self.estop_reason)
            return self._ok(msg, command)

        if command == "CLEAR_ESTOP":
            if source not in ("manual", "system"):
                return self._err(msg, command, "SOURCE_NOT_ALLOWED", "manual or system source required")
            if self.estop:
                if any(f.fault for f in self.fingers):
                    return self._err(msg, command, "FAULT_ACTIVE", "reset finger faults before clearing e-stop")
                self.estop = False
                self.estop_reason = ""
                self._event("estop_cleared", 0, now_ms, "emergency stop cleared")
            return self._ok(msg, command)

        if command == "SET_SAFE_BEHAVIOR":
            if source not in ("manual", "system"):
                return self._err(msg, command, "SOURCE_NOT_ALLOWED", "manual or system source required")
            behavior = msg.get("behavior")
            if behavior not in ("hold", "stop"):
                return self._err(msg, command, "INVALID_ARGUMENT", "behavior must be hold or stop")
            self.safe_behavior = behavior
            return self._ok(msg, command)

        if command == "SET_COLLISION_AVOIDANCE":
            if source not in ("manual", "system"):
                return self._err(msg, command, "SOURCE_NOT_ALLOWED", "manual or system source required")
            enabled = msg.get("enabled")
            if not isinstance(enabled, bool):
                return self._err(msg, command, "INVALID_ARGUMENT", "enabled must be a boolean")
            self.collision_avoidance_enabled = enabled
            if not enabled:
                for f in self.fingers:
                    f.collision_avoided = False
                    f.colliding_with = []
                    f._previous_collision_avoided = False
            return self._ok(msg, command, enabled)

        if command == "SET_MODE":
            if source not in ("manual", "system"):
                return self._err(msg, command, "SOURCE_NOT_ALLOWED", "manual or system source required")
            mode = msg.get("mode")
            if not isinstance(mode, str) or mode not in MODES:
                return self._err(msg, command, "INVALID_ARGUMENT", "mode is invalid")
            if self.estop and mode != "SAFE":
                return self._err(msg, command, "FAULT_ACTIVE", "emergency stop is latched")
            if mode != self.mode:
                self._stop_all()
                self.mode = mode
                if mode == "CAMERA":
                    self.camera_link_lost = False
                    self.last_camera_command_ms = int(now_ms)
                self._event("mode_change", 0, now_ms, f"mode -> {mode}")
            return self._ok(msg, command)

        if command == "SET_FINGER_MODE":
            if source not in ("manual", "system"):
                return self._err(msg, command, "SOURCE_NOT_ALLOWED", "manual or system source required")
            fmode = msg.get("mode")
            if not isinstance(fmode, str) or fmode.lower() not in ("auto", "manual"):
                return self._err(msg, command, "INVALID_ARGUMENT", "mode must be auto or manual")
            self.finger_select_mode = fmode.lower()
            self._recompute_availability(int(now_ms), True)
            return self._ok(msg, command, self._available_count())

        if command == "SET_FINGER_SELECTION":
            if source not in ("manual", "system"):
                return self._err(msg, command, "SOURCE_NOT_ALLOWED", "manual or system source required")
            selected = msg.get("fingers")
            if not isinstance(selected, list) or len(selected) != 5 or not all(isinstance(v, bool) for v in selected):
                return self._err(msg, command, "INVALID_ARGUMENT", "fingers must be an array of 5 booleans")
            for f, sel in zip(self.fingers, selected):
                f.manual_selected = bool(f.configured and sel)
            self.finger_select_mode = "manual"
            self._recompute_availability(int(now_ms), True)
            return self._ok(msg, command, self._available_count())

        if command == "RESCAN_FINGERS":
            if source not in ("manual", "system"):
                return self._err(msg, command, "SOURCE_NOT_ALLOWED", "manual or system source required")
            self.finger_select_mode = "auto"
            for i, f in enumerate(self.fingers):
                present = bool(f.configured and self._inputs[i])
                f.auto_attached = present
                f.limit_triggered = False
                f.limit_hit_dir = 0
                f.left_home_switch = not present
            self._recompute_availability(int(now_ms), False)
            self._event("finger_presence", 0, now_ms, f"auto scan attached {self._available_count()}/5")
            return self._ok(msg, command, self._available_count())

        # E-stop has priority over every motion/playback command, matching the
        # firmware's requireMotion() check (FAULT_ACTIVE, not WRONG_MODE).
        if self.estop and command in ("SET_POSITION", "SET_POSITIONS", "JOG", "OPEN", "CLOSE",
                                      "LOAD_POSE", "PLAY_GESTURE"):
            return self._err(msg, command, "FAULT_ACTIVE", "emergency stop is latched")

        if command == "SET_POSITION":
            finger, err = self._finger_index(msg.get("finger"))
            if err or not _is_number(msg.get("position")):
                return self._err(msg, command, "INVALID_ARGUMENT", "finger (int) and position (number) are required")
            if finger is None:
                return self._err(msg, command, "INVALID_ARGUMENT", "invalid finger")
            if not self._allows(self.mode, source, "motion"):
                return self._err(msg, command, "WRONG_MODE", "command source is not active in this mode")
            f = self.fingers[finger]
            if not f.available:
                return self._err(msg, command, "NOT_READY", "finger is not attached")
            if f.fault:
                return self._err(msg, command, "FAULT_ACTIVE", "finger fault active")
            if not f.controllable:
                return self._err(msg, command, "DISABLED", "finger is disabled or relaxed")
            pos = float(msg["position"])
            lo, hi = (0.0, 180.0) if self.mode == "CALIBRATION" else (f.min_angle, f.max_angle)
            if pos < lo or pos > hi:
                return self._err(msg, command, "OUT_OF_RANGE", "position outside calibrated limits")
            if self._limit_blocks_move(f, pos):
                return self._err(msg, command, "LIMIT_VIOLATION", "violates mechanical limits")
            f.set_target(pos, lo, hi)
            self._camera_ok(source, now_ms)
            return self._ok(msg, command, pos)

        if command == "SET_POSITIONS":
            positions = msg.get("positions")
            if not isinstance(positions, list) or len(positions) != 5 or not all(_is_number(p) for p in positions):
                return self._err(msg, command, "INVALID_ARGUMENT", "positions must be an array of 5 finite numbers")
            if not self._allows(self.mode, source, "motion"):
                return self._err(msg, command, "WRONG_MODE", "command source is not active in this mode")
            for f, pos in zip(self.fingers, positions):
                if not f.available:
                    continue
                lo, hi = (0.0, 180.0) if self.mode == "CALIBRATION" else (f.min_angle, f.max_angle)
                if float(pos) < lo or float(pos) > hi:
                    return self._err(msg, command, "OUT_OF_RANGE", "position outside calibrated limits")
            applied, code = self._apply_pose_targets([float(p) for p in positions])
            if applied == 0:
                return self._err(msg, command, code or "NOT_READY", "no finger accepted the command")
            self._camera_ok(source, now_ms)
            return self._ok(msg, command, applied)

        if command == "JOG":
            finger, err = self._finger_index(msg.get("finger"))
            if err or finger is None or not _is_number(msg.get("delta")):
                return self._err(msg, command, "INVALID_ARGUMENT", "finger (int) and delta (number) are required")
            if not self._allows(self.mode, source, "motion"):
                return self._err(msg, command, "WRONG_MODE", "command source is not active in this mode")
            f = self.fingers[finger]
            if not f.available:
                return self._err(msg, command, "NOT_READY", "finger is not attached")
            if f.fault:
                return self._err(msg, command, "FAULT_ACTIVE", "finger fault active")
            if not f.controllable:
                return self._err(msg, command, "DISABLED", "finger is disabled or relaxed")
            delta = float(msg["delta"])
            if abs(delta) > 180.0:
                return self._err(msg, command, "OUT_OF_RANGE", "jog delta is too large")
            lo, hi = (0.0, 180.0) if self.mode == "CALIBRATION" else (f.min_angle, f.max_angle)
            goal = _clamp(f.target + delta, lo, hi)
            if self._limit_blocks_move(f, goal):
                return self._err(msg, command, "LIMIT_VIOLATION", "violates mechanical limits")
            f.set_target(goal, lo, hi)
            self._camera_ok(source, now_ms)
            return self._ok(msg, command, goal)

        if command in ("OPEN", "CLOSE"):
            is_open = command == "OPEN"
            finger_val = msg.get("finger", 0)
            if not _is_int(finger_val) or finger_val < 0 or finger_val > 5:
                return self._err(msg, command, "INVALID_ARGUMENT", "finger must be an integer 0..5")
            if not self._allows(self.mode, source, "motion"):
                return self._err(msg, command, "WRONG_MODE", "command source is not active in this mode")
            if finger_val > 0 and not self.fingers[finger_val - 1].available:
                return self._err(msg, command, "NOT_READY", "finger is not attached")
            indices = range(5) if finger_val == 0 else [finger_val - 1]
            applied = 0
            first_code: Optional[str] = None
            for i in indices:
                f = self.fingers[i]
                if not f.available:
                    continue
                if not f.controllable:
                    if first_code is None:
                        first_code = "FAULT_ACTIVE" if f.fault else "DISABLED"
                    continue
                target = f.open_angle if is_open else f.closed_angle
                if self._limit_blocks_move(f, target):
                    if first_code is None:
                        first_code = "LIMIT_VIOLATION"
                    continue
                f.set_target(target)
                applied += 1
            if applied == 0:
                return self._err(msg, command, first_code or "NOT_READY", "no finger is enabled")
            self._camera_ok(source, now_ms)
            return self._ok(msg, command, applied)

        if command == "LOAD_POSE":
            name = msg.get("name")
            if not isinstance(name, str):
                return self._err(msg, command, "INVALID_ARGUMENT", "name is required")
            if not self._allows(self.mode, source, "motion"):
                return self._err(msg, command, "WRONG_MODE", "command source is not active in this mode")
            gesture = self._find_gesture(name)
            if gesture is None:
                return self._err(msg, command, "NOT_FOUND", "item not found")
            applied, code = self._apply_fractions(gesture["fractions"])
            if applied == 0:
                return self._err(msg, command, code or "DISABLED", "no finger is enabled")
            self._camera_ok(source, now_ms)
            return self._ok(msg, command, applied)

        if command == "PLAY_GESTURE":
            name = msg.get("name")
            if not isinstance(name, str) or not name:
                return self._err(msg, command, "INVALID_ARGUMENT", "name is required")
            if not self._allows(self.mode, source, "playback"):
                return self._err(msg, command, "WRONG_MODE", "gesture playback needs GESTURE mode")
            gesture = self._find_gesture(name)
            if gesture is None:
                return self._err(msg, command, "NOT_FOUND", "item not found")
            applied, code = self._apply_fractions(gesture["fractions"])
            if applied == 0:
                return self._err(msg, command, code or "DISABLED", "no finger is enabled")
            self._active_gesture = name
            self._gesture_playing = True
            self._active_keyframes = [{"fractions": list(gesture["fractions"]),
                                        "duration_ms": int(gesture.get("duration_ms", 700))}]
            self._gesture_keyframe = 0
            self._gesture_start_ms = int(now_ms)
            self._gesture_generation += 1
            self._event("gesture_started", 0, now_ms, name)
            return self._ok(msg, command)

        if command == "STOP":
            finger_val = msg.get("finger", 0)
            if not _is_int(finger_val) or finger_val < 0 or finger_val > 5:
                return self._err(msg, command, "INVALID_ARGUMENT", "finger must be an integer 0..5")
            if finger_val == 0:
                self._stop_all()
            else:
                self.fingers[finger_val - 1].stop()
                if self.mode == "GESTURE":
                    self._finish_gesture(now_ms)
            return self._ok(msg, command)

        if command == "ENABLE":
            if not self._allows(self.mode, source, "enable"):
                code = "WRONG_MODE" if source == "system" else "SOURCE_NOT_ALLOWED"
                return self._err(msg, command, code, "enable is not allowed in this mode")
            finger_val = msg.get("finger", 0)
            if not _is_int(finger_val) or finger_val < 0 or finger_val > 5:
                return self._err(msg, command, "INVALID_ARGUMENT", "finger must be an integer 0..5")
            if finger_val > 0 and not self.fingers[finger_val - 1].available:
                return self._err(msg, command, "NOT_READY", "finger is not attached")
            indices = range(5) if finger_val == 0 else [finger_val - 1]
            applied = 0
            first_code: Optional[str] = None
            for i in indices:
                f = self.fingers[i]
                if not f.available:
                    continue
                if f.fault:
                    if first_code is None:
                        first_code = "FAULT_ACTIVE"
                    continue
                f.enabled = True
                f.relaxed = False
                applied += 1
            if applied == 0:
                return self._err(msg, command, first_code or "NOT_READY", "no finger could be enabled")
            return self._ok(msg, command, applied)

        if command in ("DISABLE", "RELAX"):
            if source not in ("manual", "system"):
                return self._err(msg, command, "SOURCE_NOT_ALLOWED", "source may not run this command")
            finger_val = msg.get("finger", 0)
            if not _is_int(finger_val) or finger_val < 0 or finger_val > 5:
                return self._err(msg, command, "INVALID_ARGUMENT", "finger must be an integer 0..5")
            if finger_val > 0 and not self.fingers[finger_val - 1].available:
                return self._err(msg, command, "NOT_READY", "finger is not attached")
            indices = range(5) if finger_val == 0 else [finger_val - 1]
            for i in indices:
                if not self.fingers[i].available:
                    continue
                self._disable_finger(self.fingers[i], hold=(command == "DISABLE"))
            if command == "RELAX":
                self._finish_gesture(now_ms)
            return self._ok(msg, command)

        if command == "RESET_FAULT":
            if source not in ("manual", "system"):
                return self._err(msg, command, "SOURCE_NOT_ALLOWED", "source may not run this command")
            finger_val = msg.get("finger", 0)
            if not _is_int(finger_val) or finger_val < 0 or finger_val > 5:
                return self._err(msg, command, "INVALID_ARGUMENT", "finger must be an integer 0..5")
            indices = range(5) if finger_val == 0 else [finger_val - 1]
            failed = False
            for i in indices:
                f = self.fingers[i]
                if not f.fault:
                    continue
                if f.current > f.effective_warn:
                    failed = True
                    continue
                f.fault = False
                f.enabled = False
                f.stop()
                f.contact = False
                f.warning = False
                f.overload_timer_ms = 0.0
                f.injected_current = None
                f._previous_fault = False
            if failed:
                return self._err(msg, command, "FAULT_ACTIVE", "overload is still present")
            return self._ok(msg, command)

        if command == "SET_SPEED":
            finger, err = self._finger_index(msg.get("finger"))
            if err or finger is None or not _is_number(msg.get("speed")):
                return self._err(msg, command, "INVALID_ARGUMENT", "finger (int) and speed (number) are required")
            if source not in ("manual", "system"):
                return self._err(msg, command, "SOURCE_NOT_ALLOWED", "source may not run this command")
            f = self.fingers[finger]
            if not f.available:
                return self._err(msg, command, "NOT_READY", "finger is not attached")
            if f.fault or not f.controllable:
                return self._err(msg, command, "FAULT_ACTIVE" if f.fault else "DISABLED", "finger is not controllable")
            speed = float(msg["speed"])
            has_accel, has_jerk = "accel" in msg, "jerk" in msg
            if has_accel != has_jerk:
                return self._err(msg, command, "INVALID_ARGUMENT", "accel and jerk must be supplied together")
            if speed <= 0 or speed > f.max_speed:
                return self._err(msg, command, "OUT_OF_RANGE", "speed outside allowed range")
            accel_new, jerk_new = f.accel_base, f.jerk_base
            if has_accel:
                if not _is_number(msg["accel"]) or not _is_number(msg["jerk"]):
                    return self._err(msg, command, "INVALID_ARGUMENT", "accel and jerk must be numbers")
                accel_new, jerk_new = float(msg["accel"]), float(msg["jerk"])
                if accel_new <= 0 or jerk_new <= 0 or accel_new > f.max_accel or jerk_new > f.max_jerk:
                    return self._err(msg, command, "OUT_OF_RANGE", "accel or jerk outside allowed range")
            f.speed_base, f.accel_base, f.jerk_base = speed, accel_new, jerk_new
            return self._ok(msg, command, speed)

        if command == "SET_PROFILE":
            finger, err = self._finger_index(msg.get("finger"))
            profile = msg.get("profile")
            if err or finger is None or not isinstance(profile, str) or profile not in PROFILES:
                return self._err(msg, command, "INVALID_ARGUMENT", "finger and profile (linear|trapezoid|scurve) required")
            if source not in ("manual", "system"):
                return self._err(msg, command, "SOURCE_NOT_ALLOWED", "source may not run this command")
            f = self.fingers[finger]
            if not f.available:
                return self._err(msg, command, "NOT_READY", "finger is not attached")
            if f.fault or not f.controllable:
                return self._err(msg, command, "FAULT_ACTIVE" if f.fault else "DISABLED", "finger is not controllable")
            f.profile = profile
            f.acceleration = 0.0
            return self._ok(msg, command)

        if command == "SET_GRIP_PROFILE":
            if source not in ("manual", "system"):
                return self._err(msg, command, "SOURCE_NOT_ALLOWED", "source may not run this command")
            finger_val = msg.get("finger", 0)
            profile = msg.get("profile")
            if not _is_int(finger_val) or finger_val < 0 or finger_val > 5 or profile not in GRIP_CURRENT:
                return self._err(msg, command, "INVALID_ARGUMENT", "finger (0..5) and profile (gentle|normal|firm) required")
            indices = range(5) if finger_val == 0 else [finger_val - 1]
            for i in indices:
                self.fingers[i].grip_profile = profile
            return self._ok(msg, command, len(list(indices)))

        if command == "CALIBRATE":
            return self._handle_calibrate(msg, source, command)

        if command == "SAVE_POSE":
            if source not in ("manual", "system"):
                return self._err(msg, command, "SOURCE_NOT_ALLOWED", "source may not run this command")
            name = msg.get("name")
            if not isinstance(name, str) or not NAME_RE.match(name):
                return self._err(msg, command, "INVALID_ARGUMENT", "name must match [A-Za-z0-9_-]{1,23}")
            if name in BUILTIN_GESTURES:
                return self._err(msg, command, "INVALID_ARGUMENT", "built-in gesture names are reserved")
            if name not in self.custom_gestures and len(self.custom_gestures) >= 8:
                return self._err(msg, command, "STORAGE_FULL", "gesture storage is full")
            fractions = [f.fraction(f.target) for f in self.fingers]
            self.custom_gestures[name] = {"fractions": fractions, "duration_ms": 700, "builtin": False}
            return self._ok(msg, command)

        if command == "DELETE_POSE":
            if source not in ("manual", "system"):
                return self._err(msg, command, "SOURCE_NOT_ALLOWED", "source may not run this command")
            name = msg.get("name")
            if not isinstance(name, str):
                return self._err(msg, command, "INVALID_ARGUMENT", "name is required")
            if name in BUILTIN_GESTURES:
                return self._err(msg, command, "INVALID_ARGUMENT", "built-in gestures cannot be removed")
            if name not in self.custom_gestures:
                return self._err(msg, command, "NOT_FOUND", "item not found")
            del self.custom_gestures[name]
            return self._ok(msg, command)

        if command == "SET_LED":
            if source not in ("manual", "system"):
                return self._err(msg, command, "SOURCE_NOT_ALLOWED", "source may not run this command")
            nxt = dict(self.led_ring)
            if "enabled" in msg:
                if not isinstance(msg["enabled"], bool):
                    return self._err(msg, command, "INVALID_ARGUMENT", "enabled must be a boolean")
                nxt["enabled"] = msg["enabled"]
            elif "on" in msg:
                if not isinstance(msg["on"], bool):
                    return self._err(msg, command, "INVALID_ARGUMENT", "on must be a boolean")
                nxt["enabled"] = msg["on"]
            if "pattern" in msg:
                pat = str(msg["pattern"]).lower()
                if pat not in ("off", "solid", "rainbow", "chase", "pulse", "status"):
                    return self._err(msg, command, "INVALID_ARGUMENT", "unknown LED pattern")
                nxt["pattern"] = pat
                if pat == "off":
                    nxt["enabled"] = False
            if "color" in msg:
                hx = msg["color"]
                if not (isinstance(hx, str) and len(hx) == 7 and hx.startswith("#")):
                    return self._err(msg, command, "INVALID_ARGUMENT", "color must be #RRGGBB")
                try:
                    nxt["r"] = int(hx[1:3], 16)
                    nxt["g"] = int(hx[3:5], 16)
                    nxt["b"] = int(hx[5:7], 16)
                except ValueError:
                    return self._err(msg, command, "INVALID_ARGUMENT", "invalid hex color")
            for key in ("r", "g", "b", "brightness"):
                if key in msg:
                    v = msg[key]
                    if isinstance(v, bool) or not isinstance(v, (int, float)) or not (0 <= int(v) <= 255):
                        return self._err(msg, command, "INVALID_ARGUMENT", f"{key} must be 0..255")
                    nxt[key] = int(v)
            if nxt["enabled"] and nxt["pattern"] == "off":
                nxt["pattern"] = "solid"
            self.led_ring = nxt
            return self._ok(msg, command)

        return self._err(msg, command, "UNKNOWN_COMMAND", "command is not supported")

    # -- calibration ------------------------------------------------------
    def _handle_calibrate(self, msg: Dict[str, Any], source: str, command: str) -> Dict[str, Any]:
        action = msg.get("action")
        raw_finger = msg.get("finger")
        if not isinstance(action, str):
            return self._err(msg, command, "INVALID_ARGUMENT", "action (string) and finger (0..5) are required")
        if raw_finger == 0 or raw_finger == 0.0:
            if isinstance(raw_finger, bool):
                return self._err(msg, command, "INVALID_ARGUMENT", "finger must be 0..5")
            indices = [0, 1, 2, 3, 4]
            is_all = True
        else:
            finger, err = self._finger_index(raw_finger)
            if err or finger is None:
                return self._err(msg, command, "INVALID_ARGUMENT", "finger must be 0..5")
            indices = [finger]
            is_all = False
        if not self._allows(self.mode, source, "calibration"):
            return self._err(msg, command, "WRONG_MODE", "calibration needs CALIBRATION mode")
        if action == "set_endpoints":
            lo = msg.get("min", msg.get("min_angle"))
            hi = msg.get("max", msg.get("max_angle"))
            op = msg.get("open", msg.get("open_angle"))
            cl = msg.get("closed", msg.get("closed_angle"))
            if not (_is_number(lo) and _is_number(hi) and _is_number(op) and _is_number(cl)):
                return self._err(msg, command, "INVALID_ARGUMENT", "set_endpoints requires min, max, open, closed")
            lo, hi, op, cl = float(lo), float(hi), float(op), float(cl)
            if lo < 0.0 or hi > 180.0 or lo >= hi or op < lo or op > hi or cl < lo or cl > hi or abs(op - cl) < 1.0:
                return self._err(msg, command, "LIMIT_VIOLATION", "endpoints out of bounds")
            for idx in indices:
                f = self.fingers[idx]
                f.min_angle, f.max_angle, f.open_angle, f.closed_angle = lo, hi, op, cl
                f.open_calibrated = True
                f.closed_calibrated = True
                f.calibrated = True
                f.position = _clamp(f.position, lo, hi)
                f.target = _clamp(f.target, lo, hi)
                f.stop()
            return self._ok(msg, command)
        if not is_all and not self.fingers[indices[0]].available:
            return self._err(msg, command, "NOT_READY", "finger is not attached")
        if action in ("set_open", "set_closed"):
            has_val = "value" in msg and msg["value"] is not None
            if has_val and (not _is_number(msg["value"]) or not (0.0 <= float(msg["value"]) <= 180.0)):
                return self._err(msg, command, "INVALID_ARGUMENT", "value must be 0..180")
            applied = 0
            last_v = 0.0
            for idx in indices:
                f = self.fingers[idx]
                if is_all and not f.available:
                    continue
                v = float(msg["value"]) if has_val else f.position
                if v < f.min_angle:
                    f.min_angle = v
                if v > f.max_angle:
                    f.max_angle = v
                if action == "set_open":
                    f.open_angle = v
                    f.open_calibrated = True
                else:
                    f.closed_angle = v
                    f.closed_calibrated = True
                f.calibrated = f.open_calibrated and f.closed_calibrated
                last_v = v
                applied += 1
            if applied == 0:
                return self._err(msg, command, "NOT_READY", "no available fingers")
            return self._ok(msg, command, last_v)
        if action == "set_limits":
            lo = msg.get("min", msg.get("min_angle"))
            hi = msg.get("max", msg.get("max_angle"))
            if not _is_number(lo) or not _is_number(hi):
                return self._err(msg, command, "INVALID_ARGUMENT", "set_limits requires numeric min and max")
            lo, hi = float(lo), float(hi)
            if lo >= hi or lo < 0.0 or hi > 180.0:
                return self._err(msg, command, "LIMIT_VIOLATION", "violates mechanical limits")
            for idx in indices:
                f = self.fingers[idx]
                f.min_angle, f.max_angle = lo, hi
                f.open_angle = _clamp(f.open_angle, lo, hi)
                f.closed_angle = _clamp(f.closed_angle, lo, hi)
                f.position = _clamp(f.position, lo, hi)
                f.target = _clamp(f.target, lo, hi)
            return self._ok(msg, command)
        if action == "set_current_baseline":
            applied = 0
            last_base = 0.0
            for idx in indices:
                f = self.fingers[idx]
                if is_all and not f.available:
                    continue
                if f.moving:
                    if not is_all:
                        return self._err(msg, command, "BUSY", "finger is moving")
                    continue
                f.baseline = f.current
                f.idle_current = f.current
                f.movement_current = f.current
                f.deviation = 0.0
                f.contact = False
                f.peak_current = f.current
                f.baseline_calibrated = True
                last_base = f.baseline
                applied += 1
            if applied == 0:
                return self._err(msg, command, "NOT_READY", "no available stationary fingers")
            return self._ok(msg, command, last_base)
        if not is_all and action == "set_force_calibration":
            f = self.fingers[indices[0]]
            slope = msg.get("n_per_a", msg.get("slope"))
            offset = msg.get("offset_n")
            if not _is_number(slope) or not _is_number(offset) or float(slope) <= 0:
                return self._err(msg, command, "INVALID_ARGUMENT", "set_force_calibration requires n_per_a and offset_n")
            f.force_calibrated = True
            f.force_n_per_a = float(slope)
            f.force_offset_n = float(offset)
            return self._ok(msg, command, float(slope))
        if not is_all and action == "clear_force_calibration":
            f = self.fingers[indices[0]]
            f.force_calibrated = False
            return self._ok(msg, command)
        return self._err(msg, command, "INVALID_ARGUMENT", "unknown calibration action")

    # -- helpers used by commands ----------------------------------------
    def _disable_finger(self, f: SimFinger, hold: bool) -> None:
        f.stop()
        f.enabled = False
        if not hold:
            f.relaxed = True

    def _gesture_list(self) -> List[Dict[str, Any]]:
        out = []
        for name, g in BUILTIN_GESTURES.items():
            out.append({"name": name, "builtin": True, "keyframes": 1, "fractions": list(g["fractions"])})
        for name, g in self.custom_gestures.items():
            out.append({"name": name, "builtin": False, "keyframes": 1, "fractions": list(g["fractions"])})
        return out

    def _config_payload(self) -> Dict[str, Any]:
        cfg = self.robot_config
        return {
            "simulated": True,
            "firmware": FIRMWARE_VERSION,
            "mcu": "software simulation",
            "board": "Simulated five-finger hand",
            "finger_count": 5,
            "finger_select_mode": self.finger_select_mode,
            "attached_fingers": self._available_count(),
            "adc": {"resolution_bits": 12, "full_scale_volts": ADC_FULL_SCALE,
                    "attenuation_db": 6.0, "max_count": 4095},
            "wiring": {"shunt_bank_ohms": SHUNT_OHMS, "cs_series_ohms": 1000.0,
                       "led_gpio": 23, "i2c_available": False,
                       "servo_gpio": [f["servo_gpio"] for f in cfg["fingers"]],
                       "current_gpio": [f["current_gpio"] for f in cfg["fingers"]],
                       "input_gpio": [f["input_gpio"] for f in cfg["fingers"]]},
            "hardware": cfg.get("hardware", {}),
            "grip_profiles": cfg.get("grip_profiles", {}),
            "fingers": cfg["fingers"],
        }

    # -- periodic update --------------------------------------------------
    def tick(self, dt_s: float, now_ms: int) -> None:
        if dt_s <= 0:
            return
        dt_s = min(dt_s, 0.1)
        prev_positions = [f.position for f in self.fingers]
        for f in self.fingers:
            if not f.available:
                f._last_motion_dir = 0
                f.collision_avoided = False
                f.colliding_with = []
                continue
            lo, hi = (0.0, 180.0) if self.mode == "CALIBRATION" else (f.min_angle, f.max_angle)
            f.update_motion(dt_s, lo, hi)

        if self.collision_avoidance_enabled and self._collision_model is not None:
            cand_positions = [f.position for f in self.fingers]
            avail = [f.available for f in self.fingers]
            resolved, blocked, blockers, mins_mm = self._collision_model.resolve_step(
                prev_positions, cand_positions, avail, step_offset=self._collision_step
            )
            self._collision_step = (self._collision_step + 1) % len(self.fingers)
            active_mins = [mins_mm[i] for i, f in enumerate(self.fingers) if f.available and mins_mm[i] < 999.0]
            self.min_finger_clearance_mm = round(min(active_mins), 2) if active_mins else 999.0
            for i, f in enumerate(self.fingers):
                if not f.available:
                    f.min_clearance_mm = 999.0
                    continue
                f.position = resolved[i]
                f.collision_avoided = bool(blocked[i])
                f.colliding_with = list(blockers[i])
                f.min_clearance_mm = float(mins_mm[i])
                if f.collision_avoided and abs(resolved[i] - prev_positions[i]) < 1e-5:
                    f.velocity = 0.0
                    f.acceleration = 0.0
                if f.collision_avoided and not f._previous_collision_avoided:
                    peers = ", ".join(f"S{fid}" for fid in f.colliding_with) or "neighbor"
                    self._event("collision_avoidance", f.id, now_ms, f"holding safe clearance from {peers}")
                f._previous_collision_avoided = f.collision_avoided
        else:
            self.min_finger_clearance_mm = 999.0
            for f in self.fingers:
                f.collision_avoided = False
                f.colliding_with = []
                f.min_clearance_mm = 999.0
                f._previous_collision_avoided = False

        for i, f in enumerate(self.fingers):
            if not f.available:
                continue
            moved = f.position - prev_positions[i]
            if moved > 1e-4:
                f._last_motion_dir = 1
            elif moved < -1e-4:
                f._last_motion_dir = -1
            elif not f.moving:
                f._last_motion_dir = 0
            for event_name, message in f.update_current(dt_s, now_ms):
                self._event(event_name, f.id, now_ms, message)

        if self.mode == "CAMERA" and not self.estop:
            if self.last_camera_command_ms is None:
                self.last_camera_command_ms = int(now_ms)
            if int(now_ms) - self.last_camera_command_ms > CAMERA_TIMEOUT_MS:
                if not self.camera_link_lost:
                    self.camera_link_lost = True
                    if self.safe_behavior == "stop":
                        self._stop_all()
                    self._event("camera_link_lost", 0, now_ms, "camera command timeout")

        if self._gesture_playing and self._active_gesture:
            if int(now_ms) - self._gesture_start_ms >= 700:
                self._finish_gesture(now_ms)

    def inject_overload(self, finger: int, current_a: float) -> None:
        """Test hook: force a simulated current for finger 1..5 (None clears)."""
        if 1 <= finger <= 5:
            self.fingers[finger - 1].injected_current = current_a if current_a is not None else None

    # -- telemetry --------------------------------------------------------
    def telemetry(self, now_ms: int) -> Dict[str, Any]:
        fingers = []
        for f in self.fingers:
            if not f.available:
                fingers.append({
                    "id": f.id,
                    "name": f.name,
                    "configured": f.configured,
                    "attached": f.auto_attached,
                    "selected": f.manual_selected,
                    "available": False,
                    "enabled": False,
                    "relaxed": True,
                    "fault": not f.configured,
                    "fault_code": "NONE" if f.configured else "NOT_READY",
                    "calibrated": False,
                    "calibration_status": "detached" if f.configured else "unavailable",
                    "contact_detected": False,
                    "overcurrent_warning": False,
                    "limit_switch": bool(self._inputs[f.id - 1]),
                    "limit_triggered": False,
                    "limit_direction": 0,
                    "commanded_position": 0.0,
                    "estimated_position": 0.0,
                    "target_position": 0.0,
                    "current": 0.0,
                    "estimated_force_n": None,
                    "servo_gpio": f.cfg["servo_gpio"],
                    "current_gpio": f.cfg["current_gpio"],
                    "input_gpio": f.cfg["input_gpio"],
                })
                continue
            force = None
            if f.force_calibrated:
                force = max(0.0, f.force_n_per_a * f.current + f.force_offset_n)
            fingers.append({
                "id": f.id,
                "name": f.name,
                "configured": f.configured,
                "attached": f.auto_attached,
                "selected": f.manual_selected,
                "available": True,
                "enabled": f.enabled,
                "relaxed": f.relaxed,
                "fault": f.fault,
                "fault_code": "OVERCURRENT" if f.fault else "NONE",
                "calibrated": f.calibrated,
                "calibration_status": "calibrated" if f.calibrated else "uncalibrated",
                "open_calibrated": f.open_calibrated,
                "closed_calibrated": f.closed_calibrated,
                "baseline_calibrated": f.baseline_calibrated,
                "contact_detected": f.contact,
                "overcurrent_warning": f.warning,
                "limit_switch": bool(self._inputs[f.id - 1]),
                "limit_triggered": f.limit_triggered,
                "limit_direction": f.limit_hit_dir,
                "moving": f.moving,
                "collision_avoided": f.collision_avoided,
                "colliding_with": list(f.colliding_with),
                "min_clearance_mm": round(f.min_clearance_mm, 2),
                "commanded_position": round(f.position, 4),
                "estimated_position": round(f.position, 4),
                "target_position": round(f.target, 4),
                "position_feedback": "open_loop_trajectory",
                "current": round(f.current, 5),
                "peak_current": round(f.peak_current, 5),
                "raw_adc": int(f.raw_adc),
                "filtered_adc": round(f.filtered_adc, 2),
                "shunt_voltage": round(f.shunt_voltage, 5),
                "baseline_current": round(f.baseline, 5),
                "idle_current": round(f.idle_current, 5),
                "movement_current": round(f.movement_current, 5),
                "current_deviation": round(f.deviation, 5),
                "load_level": round(f.load_level, 4),
                "estimated_force_n": round(force, 3) if force is not None else None,
                "force_calibrated": f.force_calibrated,
                "speed_limit": round(f.speed_limit, 3),
                "max_current": round(f.effective_max, 4),
                "motion_profile": f.profile,
                "grip_profile": f.grip_profile,
                "min_angle": f.min_angle,
                "max_angle": f.max_angle,
                "open_angle": f.open_angle,
                "closed_angle": f.closed_angle,
                "servo_gpio": f.cfg["servo_gpio"],
                "current_gpio": f.cfg["current_gpio"],
                "input_gpio": f.cfg["input_gpio"],
            })
        return {
            "type": "telemetry",
            "protocol": 1,
            "firmware": FIRMWARE_VERSION,
            "board": "Simulated five-finger hand",
            "mcu": "software simulation",
            "simulated": True,
            "timestamp_ms": int(now_ms),
            "mode": self.mode,
            "estop": self.estop,
            "estop_reason": self.estop_reason,
            "camera_link_lost": self.camera_link_lost,
            "camera_loss_behavior": self.safe_behavior,
            "collision_avoidance_enabled": self.collision_avoidance_enabled,
            "min_finger_clearance_mm": round(self.min_finger_clearance_mm, 2),
            "gesture_playing": self._gesture_playing,
            "active_gesture": self._active_gesture or "",
            "finger_select_mode": self.finger_select_mode,
            "attached_fingers": self._available_count(),
            "configured_fingers": self._configured_count(),
            "position_feedback_available": False,
            "position_feedback_source": "none",
            "inputs": list(self._inputs),
            "led_ring": dict(self.led_ring),
            "fingers": fingers,
        }
