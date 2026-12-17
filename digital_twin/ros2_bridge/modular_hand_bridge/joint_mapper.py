"""Convert controller servo telemetry into URDF joint angles.

This module is pure Python (no ROS dependencies) so it can be unit-tested
anywhere. The bridge node and the backend import/duplicate the same formula:

    joint_angle_rad = direction * (servo_angle_deg - zero_offset_deg)
                      * (pi / 180) + offset_rad

The servo angle is the open-loop commanded/trajectory position reported by
the controller. It is NOT a measured physical joint angle.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Dict, Iterable, List, Mapping, Optional, Tuple

import yaml

DEG_TO_RAD = math.pi / 180.0


class JointMappingError(ValueError):
    """Raised when joint_mapping.yaml is malformed."""


@dataclass(frozen=True)
class JointMapping:
    finger_id: int
    finger_name: str
    joint_name: str
    direction: float
    zero_offset_deg: float
    offset_rad: float
    lower_rad: Optional[float]
    upper_rad: Optional[float]

    def map_servo_angle(self, servo_angle_deg: float) -> float:
        angle = self.direction * (float(servo_angle_deg) - self.zero_offset_deg) * DEG_TO_RAD + self.offset_rad
        return angle

    def clamp(self, angle_rad: float) -> float:
        if self.lower_rad is not None and angle_rad < self.lower_rad:
            return self.lower_rad
        if self.upper_rad is not None and angle_rad > self.upper_rad:
            return self.upper_rad
        return angle_rad


class JointMapper:
    """Maps five-finger telemetry to URDF joint positions."""

    def __init__(self, mapping_file: str | Path, clamp_to_limits: Optional[bool] = None):
        self.mapping_file = Path(mapping_file)
        if not self.mapping_file.is_file():
            raise JointMappingError(f"joint mapping file not found: {self.mapping_file}")
        data = yaml.safe_load(self.mapping_file.read_text(encoding="utf-8")) or {}
        if not isinstance(data, dict):
            raise JointMappingError("joint mapping root must be a mapping")
        self.base_frame: str = str(data.get("base_frame", "hand_base"))
        self.robot_description: str = str(data.get("robot_description", ""))
        self.state_source_field: str = str(data.get("state_source_field", "commanded_position"))
        self.angle_unit: str = str(data.get("angle_unit", "rad"))
        if self.angle_unit != "rad":
            raise JointMappingError(f"unsupported angle_unit '{self.angle_unit}' (only 'rad' is supported)")
        if clamp_to_limits is None:
            clamp_to_limits = bool(data.get("clamp_to_limits", True))
        self.clamp_to_limits = bool(clamp_to_limits)
        self.placeholder = bool(data.get("placeholder", False))
        raw_joints = data.get("joints")
        if not isinstance(raw_joints, list) or not raw_joints:
            raise JointMappingError("joint mapping must contain a non-empty 'joints' list")
        self.joints: List[JointMapping] = [self._parse_joint(entry, idx) for idx, entry in enumerate(raw_joints)]
        names = [j.joint_name for j in self.joints]
        if len(names) != len(set(names)):
            raise JointMappingError("duplicate joint_name entries in joint mapping")

    @staticmethod
    def _parse_joint(entry: Any, idx: int) -> JointMapping:
        if not isinstance(entry, dict):
            raise JointMappingError(f"joints[{idx}] must be a mapping")
        try:
            finger_id = int(entry["finger_id"])
            joint_name = str(entry["joint_name"])
            direction = float(entry.get("direction", 1.0))
            zero_offset_deg = float(entry.get("zero_offset_deg", 0.0))
            offset_rad = float(entry.get("offset_rad", 0.0))
        except KeyError as exc:
            raise JointMappingError(f"joints[{idx}] missing required field {exc}") from exc
        except (TypeError, ValueError) as exc:
            raise JointMappingError(f"joints[{idx}] has a non-numeric field: {exc}") from exc
        if finger_id < 1:
            raise JointMappingError(f"joints[{idx}] finger_id must be >= 1")
        lower = entry.get("lower_rad")
        upper = entry.get("upper_rad")
        lower_f = None if lower is None else float(lower)
        upper_f = None if upper is None else float(upper)
        if lower_f is not None and upper_f is not None and lower_f >= upper_f:
            raise JointMappingError(f"joints[{idx}] lower_rad must be < upper_rad")
        return JointMapping(
            finger_id=finger_id,
            finger_name=str(entry.get("finger_name", f"finger_{finger_id}")),
            joint_name=joint_name,
            direction=direction,
            zero_offset_deg=zero_offset_deg,
            offset_rad=offset_rad,
            lower_rad=lower_f,
            upper_rad=upper_f,
        )

    @property
    def joint_names(self) -> List[str]:
        return [j.joint_name for j in self.joints]

    def finger_servo_angles(self, telemetry: Mapping[str, Any]) -> Dict[int, float]:
        """Read open-loop servo angles from a firmware-style telemetry payload."""
        field = self.state_source_field
        result: Dict[int, float] = {}
        fingers = telemetry.get("fingers")
        if isinstance(fingers, list):
            for finger in fingers:
                if not isinstance(finger, dict):
                    continue
                try:
                    fid = int(finger.get("finger_id", finger.get("id")))
                except (TypeError, ValueError):
                    continue
                value = finger.get(field)
                if value is None:
                    value = finger.get("estimated_position")
                if value is not None:
                    try:
                        result[fid] = float(value)
                    except (TypeError, ValueError):
                        pass
        elif isinstance(fingers, dict):
            # Alternate shape: {"1": {...}, ...}
            for key, finger in fingers.items():
                if not isinstance(finger, dict):
                    continue
                try:
                    fid = int(finger.get("finger_id", key))
                except (TypeError, ValueError):
                    continue
                value = finger.get(field, finger.get("estimated_position"))
                if value is not None:
                    try:
                        result[fid] = float(value)
                    except (TypeError, ValueError):
                        pass
        return result

    def map_telemetry(self, telemetry: Mapping[str, Any], telemetry_stale: bool = False) -> Tuple[List[str], List[float], List[bool]]:
        """Return (joint_names, positions_rad, clamped_flags) from telemetry.

        Entries whose finger telemetry is missing keep their zero/default mapping
        and are flagged clamped=False only if present. Callers that need hold-last
        behavior should check the returned completeness separately (see
        map_telemetry_dict).
        """
        names: List[str] = []
        positions: List[float] = []
        clamped: List[bool] = []
        angles = self.finger_servo_angles(telemetry)
        for joint in self.joints:
            names.append(joint.joint_name)
            if joint.finger_id not in angles:
                positions.append(0.0)
                clamped.append(False)
                continue
            raw = joint.map_servo_angle(angles[joint.finger_id])
            limited = self.clamp_to_limits and (raw != joint.clamp(raw))
            positions.append(joint.clamp(raw) if self.clamp_to_limits else raw)
            clamped.append(limited)
        return names, positions, clamped

    def map_telemetry_dict(self, telemetry: Mapping[str, Any]) -> Dict[str, float]:
        names, positions, _ = self.map_telemetry(telemetry)
        return dict(zip(names, positions))

    def map_finger_angle(self, finger_id: int, servo_angle_deg: float) -> float:
        """Map one finger angle using the first mapping entry for that finger."""
        for joint in self.joints:
            if joint.finger_id == int(finger_id):
                raw = joint.map_servo_angle(servo_angle_deg)
                return joint.clamp(raw) if self.clamp_to_limits else raw
        raise JointMappingError(f"no joint mapping for finger_id {finger_id}")


def load_mapper(mapping_file: str | Path) -> JointMapper:
    return JointMapper(mapping_file)


def iter_joint_names(mapper: JointMapper) -> Iterable[str]:
    return iter(mapper.joint_names)
