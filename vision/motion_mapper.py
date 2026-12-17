"""Convert noisy human-hand flexion into safe, rate-limited servo targets."""

from __future__ import annotations

from dataclasses import dataclass
from typing import List, Optional, Sequence

import numpy as np

from calibration import CalibrationParams


@dataclass
class RobotFingerSpec:
    id: int
    name: str
    open_angle: float
    closed_angle: float
    min_angle: float
    max_angle: float


@dataclass
class MappingResult:
    active: bool                  # tracking is controlling the hand again
    lost: bool                    # hand currently absent or below confidence
    just_lost: bool               # transition valid -> lost on this update
    just_recovered: bool          # transition lost -> valid on this update
    stop_issued: bool             # send STOP once (safe_behavior == "stop")
    positions: Optional[List[float]]  # robot finger order 1..5, or None
    normalized: Optional[List[float]]  # robot order 0..1 (closed), for display
    raw: Optional[List[float]]


class MotionMapper:
    """Normalize, remap, filter and rate-limit five finger commands.

    Ordering:
        human vector [thumb, index, middle, ring, little]
        -> normalize with open/closed calibration
        -> remap human_to_servo and apply per-servo inversion
        -> sensitivity around 0.5
        -> per-servo deadband
        -> EMA smoothing
        -> angle conversion using each robot finger's open/closed angles
        -> slew-rate limit in degrees per second
    """

    SENSORS = 5

    def __init__(
        self,
        calibration: CalibrationParams,
        robot_fingers: Sequence[RobotFingerSpec],
        human_to_servo: Sequence[int] = (1, 2, 3, 4, 5),
        invert: Sequence[bool] = (False, False, False, False, False),
        sensitivity: float = 1.0,
        deadband: float = 0.02,
        smoothing_alpha: float = 0.35,
        max_rate_deg_s: float = 170.0,
        loss_timeout_s: float = 0.15,
        recovery_frames: int = 5,
        safe_behavior: str = "hold",
    ) -> None:
        if len(robot_fingers) != self.SENSORS:
            raise ValueError("robot_fingers must contain five fingers")
        if len(human_to_servo) != self.SENSORS or sorted(human_to_servo) != [1, 2, 3, 4, 5]:
            raise ValueError("human_to_servo must be a permutation of 1..5")
        if len(invert) != self.SENSORS:
            raise ValueError("invert must contain five boolean values")
        if safe_behavior not in ("hold", "stop"):
            raise ValueError("safe_behavior must be 'hold' or 'stop'")
        if not (0.0 < smoothing_alpha <= 1.0):
            raise ValueError("smoothing_alpha must be in (0, 1]")
        if sensitivity <= 0.0:
            raise ValueError("sensitivity must be positive")

        self.calibration = calibration
        self.robot_fingers = list(robot_fingers)
        self.human_to_servo = [int(v) - 1 for v in human_to_servo]
        self.invert = [bool(v) for v in invert]
        self.sensitivity = float(sensitivity)
        self.deadband = float(deadband)
        self.smoothing_alpha = float(smoothing_alpha)
        self.max_rate_deg_s = float(max_rate_deg_s)
        self.loss_timeout_s = float(loss_timeout_s)
        self.recovery_frames = max(1, int(recovery_frames))
        self.safe_behavior = safe_behavior
        self.reset()

    def reset(self) -> None:
        """Reset filters to the open pose and clear loss/recovery state."""
        self._filtered = np.zeros(self.SENSORS, dtype=float)
        self._last_sent = np.zeros(self.SENSORS, dtype=float)
        self._angles = np.asarray(
            [self._fraction_to_angle(i, 0.0) for i in range(self.SENSORS)], dtype=float
        )
        self._lost_for = 0.0
        self._was_active = False
        self._lost = False
        self._recovery_count = 0

    # -- public properties -------------------------------------------------
    @property
    def tracking_active(self) -> bool:
        return self._was_active and not self._lost

    @property
    def last_positions(self) -> List[float]:
        return [float(v) for v in self._angles]

    def update(
        self,
        raw_flexions: Optional[Sequence[float]],
        dt_s: float,
        confidence: float = 1.0,
        min_confidence: float = 0.5,
        hold: bool = False,
    ) -> MappingResult:
        if not np.isfinite(dt_s) or dt_s <= 0.0:
            dt_s = 0.0
        valid = (
            not hold
            and raw_flexions is not None
            and confidence >= min_confidence
            and len(raw_flexions) == self.SENSORS
            and bool(np.all(np.isfinite(raw_flexions)))
        )
        if not valid:
            return self._handle_invalid(dt_s)

        raw = np.asarray(raw_flexions, dtype=float)
        normalized_human = self.calibration.normalize(raw)

        # Remap into robot order and optionally invert each robot finger.
        normalized_robot = np.zeros(self.SENSORS, dtype=float)
        for human_index, robot_index in enumerate(self.human_to_servo):
            value = float(normalized_human[human_index])
            if self.invert[robot_index]:
                value = 1.0 - value
            normalized_robot[robot_index] = value

        # Sensitivity scales around the middle of the calibrated range.
        normalized_robot = 0.5 + (normalized_robot - 0.5) * self.sensitivity
        normalized_robot = np.clip(normalized_robot, 0.0, 1.0)

        # Recovery: require several consecutive valid frames, then slew from the
        # previous safe pose so the robot does not snap to a new target.
        just_recovered = False
        if not self._was_active:
            self._recovery_count += 1
            if self._recovery_count < self.recovery_frames:
                self._lost_for = 0.0
                return MappingResult(
                    active=False,
                    lost=self._lost,
                    just_lost=False,
                    just_recovered=False,
                    stop_issued=False,
                    positions=None,
                    normalized=None,
                    raw=[float(v) for v in raw],
                )
            self._was_active = True
            just_recovered = self._lost
            self._lost = False
            self._recovery_count = 0

        just_lost = False
        self._lost_for = 0.0
        self._lost = False
        self._apply_filtered(normalized_robot, dt_s)
        return MappingResult(
            active=True,
            lost=False,
            just_lost=just_lost,
            just_recovered=just_recovered,
            stop_issued=False,
            positions=self.last_positions,
            normalized=[float(v) for v in self._filtered],
            raw=[float(v) for v in raw],
        )

    # -- internals ---------------------------------------------------------
    def _handle_invalid(self, dt_s: float) -> MappingResult:
        self._recovery_count = 0
        self._lost_for += dt_s
        if self._lost_for < self.loss_timeout_s:
            # Short dropouts are bridged: hold the last filtered command and do
            # not emit a new position, so raw noise cannot reach the servos.
            return MappingResult(
                active=False,
                lost=False,
                just_lost=False,
                just_recovered=False,
                stop_issued=False,
                positions=None,
                normalized=None,
                raw=None,
            )

        just_lost = not self._lost
        self._lost = True
        self._was_active = False
        self._recovery_count = 0
        # Write nothing new on loss. The controller holds its last target; in
        # "stop" mode a single STOP is requested instead.
        return MappingResult(
            active=False,
            lost=True,
            just_lost=just_lost,
            just_recovered=False,
            stop_issued=bool(just_lost and self.safe_behavior == "stop"),
            positions=None,
            normalized=None,
            raw=None,
        )

    def _apply_filtered(self, target_norm: np.ndarray, dt_s: float) -> None:
        dt = max(dt_s, 1.0e-4)
        new_filtered = self._filtered.copy()
        new_angles = self._angles.copy()
        for i in range(self.SENSORS):
            desired = float(target_norm[i])
            # Deadband: ignore small changes relative to the last filtered value.
            if abs(desired - self._filtered[i]) < self.deadband:
                desired = float(self._filtered[i])

            # Rate-limit in normalized units using the finger's own angle span,
            # so a 180-degree thumb and a 120-degree finger both obey deg/s.
            span_deg = abs(self.robot_fingers[i].closed_angle - self.robot_fingers[i].open_angle)
            prev_angle = self._angles[i]
            goal_angle = self._fraction_to_angle(i, desired)
            max_delta_deg = self.max_rate_deg_s * dt
            # Slew limit applies to the combination of smoothing and target.
            candidate = self._filtered[i] + self.smoothing_alpha * (desired - self._filtered[i])
            candidate = float(np.clip(candidate, 0.0, 1.0))
            candidate_angle = self._fraction_to_angle(i, candidate)
            delta_angle = candidate_angle - prev_angle
            if abs(delta_angle) > max_delta_deg:
                delta_angle = float(np.sign(delta_angle) * max_delta_deg)
            limited_angle = prev_angle + delta_angle
            # Keep the internal normalized filter consistent with the limited
            # angle so repeated ticks do not accumulate hidden error.
            if span_deg > 1.0e-6:
                clipped_angle = float(np.clip(limited_angle, self.robot_fingers[i].min_angle, self.robot_fingers[i].max_angle))
                new_filtered[i] = float(np.clip(self._angle_to_fraction(i, clipped_angle), 0.0, 1.0))
                new_angles[i] = clipped_angle
            else:
                new_filtered[i] = candidate
                new_angles[i] = goal_angle
        self._filtered = new_filtered
        self._angles = new_angles
        self._last_sent = new_filtered.copy()

    def _fraction_to_angle(self, robot_index: int, fraction: float) -> float:
        spec = self.robot_fingers[robot_index]
        angle = spec.open_angle + float(fraction) * (spec.closed_angle - spec.open_angle)
        return float(np.clip(angle, spec.min_angle, spec.max_angle))

    def _angle_to_fraction(self, robot_index: int, angle: float) -> float:
        spec = self.robot_fingers[robot_index]
        span = spec.closed_angle - spec.open_angle
        if abs(span) < 1.0e-9:
            return 0.0
        return float((angle - spec.open_angle) / span)
