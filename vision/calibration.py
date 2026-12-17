"""Two-point visual calibration and raw-to-normalized flexion mapping."""

from __future__ import annotations

import json
from dataclasses import dataclass, field
from pathlib import Path
from typing import Dict, List, Optional, Sequence

import numpy as np

from finger_angle import FINGER_NAMES


class CalibrationError(ValueError):
    """Raised when open/closed samples cannot produce usable parameters."""


@dataclass
class CalibrationParams:
    """Per-finger raw flexion values for a fully open and a fully closed hand."""

    open_raw: np.ndarray
    closed_raw: np.ndarray
    min_span: float = 0.15

    def __post_init__(self) -> None:
        self.open_raw = np.asarray(self.open_raw, dtype=float).reshape(-1)
        self.closed_raw = np.asarray(self.closed_raw, dtype=float).reshape(-1)
        if self.open_raw.size != 5 or self.closed_raw.size != 5:
            raise CalibrationError("calibration needs exactly five finger values")

    def validate(self) -> None:
        spans = np.abs(self.closed_raw - self.open_raw)
        bad = [FINGER_NAMES[i] for i, s in enumerate(spans) if s < self.min_span]
        if bad:
            raise CalibrationError(
                "open/closed separation is too small for: " + ", ".join(bad)
            )

    def normalize(self, raw_flexions: Sequence[float]) -> np.ndarray:
        """Map raw flexion to 0.0 (calibrated open) .. 1.0 (calibrated closed)."""
        raw = np.asarray(raw_flexions, dtype=float).reshape(-1)
        if raw.size != 5:
            raise ValueError("expected five raw flexion values")
        # The sign of the denominator handles an inverted raw metric.
        norm = (raw - self.open_raw) / (self.closed_raw - self.open_raw)
        return np.clip(norm, 0.0, 1.0)

    def to_dict(self) -> Dict[str, object]:
        return {
            "version": 1,
            "finger_order": list(FINGER_NAMES),
            "open_raw": [float(v) for v in self.open_raw],
            "closed_raw": [float(v) for v in self.closed_raw],
            "min_span": float(self.min_span),
        }

    @classmethod
    def from_dict(cls, data: Dict[str, object]) -> "CalibrationParams":
        params = cls(
            open_raw=np.asarray(data["open_raw"], dtype=float),
            closed_raw=np.asarray(data["closed_raw"], dtype=float),
            min_span=float(data.get("min_span", 0.15)),
        )
        params.validate()
        return params

    def save(self, path: str | Path) -> None:
        self.validate()
        Path(path).write_text(json.dumps(self.to_dict(), indent=2), encoding="utf-8")

    @classmethod
    def load(cls, path: str | Path) -> "CalibrationParams":
        data = json.loads(Path(path).read_text(encoding="utf-8"))
        return cls.from_dict(data)


@dataclass
class CalibrationSession:
    """Interactive open-hand then closed-hand capture state machine.

    States: ``idle`` -> ``open`` -> ``closed`` -> ``done`` (or back to ``idle``
    on failure). The caller feeds a raw flexion vector for each tracked frame;
    progress pauses automatically while the hand is not visible.
    """

    samples_per_pose: int = 20
    min_span: float = 0.15
    stage: str = "idle"
    open_samples: List[np.ndarray] = field(default_factory=list)
    closed_samples: List[np.ndarray] = field(default_factory=list)
    params: Optional[CalibrationParams] = None
    last_error: str = ""

    def begin(self) -> None:
        self.stage = "open"
        self.open_samples = []
        self.closed_samples = []
        self.params = None
        self.last_error = ""

    def add_sample(self, raw_flexions: Sequence[float]) -> str:
        raw = np.asarray(raw_flexions, dtype=float).reshape(-1)
        if raw.size != 5:
            raise ValueError("expected five raw flexion values")
        if self.stage == "open":
            self.open_samples.append(raw.copy())
            if len(self.open_samples) >= self.samples_per_pose:
                self.stage = "closed"
        elif self.stage == "closed":
            self.closed_samples.append(raw.copy())
            if len(self.closed_samples) >= self.samples_per_pose:
                self._finish()
        return self.stage

    def progress(self) -> float:
        if self.stage == "open":
            return len(self.open_samples) / max(1, self.samples_per_pose)
        if self.stage == "closed":
            return len(self.closed_samples) / max(1, self.samples_per_pose)
        return 1.0 if self.stage == "done" else 0.0

    def _finish(self) -> None:
        try:
            open_raw = np.median(np.vstack(self.open_samples), axis=0)
            closed_raw = np.median(np.vstack(self.closed_samples), axis=0)
            params = CalibrationParams(open_raw, closed_raw, self.min_span)
            params.validate()
        except CalibrationError as exc:
            self.last_error = str(exc)
            self.stage = "idle"
            return
        self.params = params
        self.stage = "done"

    def instruction(self) -> str:
        if self.stage == "open":
            return "CALIBRATION 1/2: open your hand fully and hold it in view"
        if self.stage == "closed":
            return "CALIBRATION 2/2: close your hand into a fist and hold it in view"
        if self.stage == "done":
            return "Calibration complete"
        if self.last_error:
            return f"Calibration failed: {self.last_error}"
        return "Press C to start visual calibration"


def default_params(config: Dict[str, object]) -> CalibrationParams:
    """Build fallback parameters from the ``calibration`` config section."""
    return CalibrationParams(
        open_raw=np.asarray(config["default_open"], dtype=float),
        closed_raw=np.asarray(config["default_closed"], dtype=float),
        min_span=float(config.get("min_span", 0.15)),
    )
