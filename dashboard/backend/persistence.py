"""Backend persistence, session logging and finger health diagnostics."""

from __future__ import annotations

import json
import math
import re
import threading
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Dict, List, Optional

POSE_NAME_RE = re.compile(r"^[A-Za-z0-9_-]{1,23}$")
BUILTIN_NAMES = {"open_hand", "closed_fist", "pointing", "peace", "thumbs_up", "pinch"}


def utc_now() -> str:
    return datetime.now(timezone.utc).isoformat(timespec="milliseconds")


class PoseStore:
    """Persistent custom poses as absolute angles (plus fractions for display)."""

    def __init__(self, path: str | Path) -> None:
        self.path = Path(path)
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self._lock = threading.Lock()
        self._poses: Dict[str, Dict[str, Any]] = {}
        self._load()

    def _load(self) -> None:
        if not self.path.exists():
            return
        try:
            data = json.loads(self.path.read_text(encoding="utf-8"))
            poses = data.get("poses", {}) if isinstance(data, dict) else {}
            if isinstance(poses, dict):
                self._poses = poses
        except Exception:
            self._poses = {}

    def _write(self) -> None:
        tmp = self.path.with_suffix(self.path.suffix + ".tmp")
        tmp.write_text(json.dumps({"poses": self._poses}, indent=2), encoding="utf-8")
        tmp.replace(self.path)

    def list(self) -> List[Dict[str, Any]]:
        with self._lock:
            return [
                {"name": name, **payload}
                for name, payload in sorted(self._poses.items(), key=lambda item: item[0].lower())
            ]

    def get(self, name: str) -> Optional[Dict[str, Any]]:
        with self._lock:
            item = self._poses.get(name)
            return {"name": name, **item} if item is not None else None

    def save(
        self,
        name: str,
        angles: List[float],
        fractions: Optional[List[float]] = None,
        source: str = "manual",
    ) -> Dict[str, Any]:
        if not isinstance(name, str) or not POSE_NAME_RE.match(name):
            raise ValueError("name must match [A-Za-z0-9_-]{1,23}")
        if name in BUILTIN_NAMES:
            raise ValueError("built-in gesture names are reserved")
        if len(angles) != 5 or not all(isinstance(a, (int, float)) and not isinstance(a, bool) and math.isfinite(float(a)) for a in angles):
            raise ValueError("angles must be five finite numbers")
        if fractions is None:
            fractions = [0.0] * 5
        if len(fractions) != 5 or not all(isinstance(f, (int, float)) and not isinstance(f, bool) and math.isfinite(float(f)) for f in fractions):
            raise ValueError("fractions must be five finite numbers")
        payload = {
            "angles": [round(float(a), 4) for a in angles],
            "fractions": [round(float(f), 6) for f in fractions],
            "saved_at": utc_now(),
            "source": source,
        }
        with self._lock:
            self._poses[name] = payload
            self._write()
        return {"name": name, **payload}

    def delete(self, name: str) -> bool:
        with self._lock:
            if name not in self._poses:
                return False
            del self._poses[name]
            self._write()
            return True


class SessionLogger:
    """JSONL session log: commands, telemetry samples, events and responses."""

    def __init__(self, path: Optional[str | Path]) -> None:
        self.path: Optional[Path] = None
        self._handle = None
        self._lock = threading.Lock()
        if path is None:
            return
        self.path = Path(path)
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self._handle = self.path.open("a", encoding="utf-8", buffering=1)

    def log(self, record: Dict[str, Any]) -> None:
        if self._handle is None:
            return
        try:
            line = json.dumps({"logged_at": utc_now(), **record}, separators=(",", ":"))
            with self._lock:
                self._handle.write(line + "\n")
        except Exception:
            # Logging must never break control traffic.
            pass

    def close(self) -> None:
        if self._handle is not None:
            try:
                self._handle.close()
            finally:
                self._handle = None


def compute_finger_health(telemetry: Optional[Dict[str, Any]]) -> Dict[str, Any]:
    """Advisory health flags derived from firmware/simulator telemetry.

    These are heuristic indicators, not a replacement for a physical check.
    In particular, the hobby servos have no position feedback, so a
    'possible disconnected actuator' flag only means that current stays near
    zero while the controller is moving the output.
    """
    if not telemetry or not isinstance(telemetry.get("fingers"), list):
        return {"fingers": [], "summary": "no telemetry"}
    out = []
    any_alert = False
    attached_count = 0
    for f in telemetry["fingers"]:
        fid = f.get("id")
        if not bool(f.get("available", True)):
            out.append({"id": fid, "name": f.get("name"), "available": False, "flags": [], "ok": True})
            continue
        attached_count += 1
        current = float(f.get("current") or 0.0)
        baseline = float(f.get("baseline_current") or 0.0)
        max_current = float(f.get("max_current") or 0.0)
        deviation = float(f.get("current_deviation") or 0.0)
        moving = bool(f.get("moving"))
        contact = bool(f.get("contact_detected"))
        warning = bool(f.get("overcurrent_warning"))
        fault = bool(f.get("fault"))
        enabled = bool(f.get("enabled"))
        flags: List[str] = []
        if fault or warning:
            flags.append("persistent_overload")
        if enabled and not moving and not contact and deviation > max(0.03, 0.12 * max_current):
            flags.append("unusual_idle_current")
        if moving and max_current > 0 and current > 0.8 * max_current:
            flags.append("high_movement_current")
        if enabled and moving and abs(deviation) < 0.008 and current < 0.03:
            flags.append("possible_disconnected_actuator")
        if flags:
            any_alert = True
        out.append({"id": fid, "name": f.get("name"), "available": True, "flags": flags, "ok": not flags})
    summary = "no telemetry"
    if out:
        if any(f["flags"] and any(flag in ("persistent_overload",) for flag in f["flags"]) for f in out):
            summary = "fault or overload present"
        elif any_alert:
            summary = "advisory items"
        elif telemetry.get("estop"):
            summary = "emergency stop latched"
        elif attached_count == 0:
            summary = "no attached fingers"
        else:
            summary = "all monitored fingers nominal"
    return {"fingers": out, "summary": summary}
