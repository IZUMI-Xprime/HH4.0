"""3D finger joint angles, wrist/palm reference frame, and normalized flexion.

Landmark indices follow the MediaPipe 21-point hand model:
    0     wrist
    1-4   thumb  (CMC, MCP, IP, TIP)
    5-8   index  (MCP, PIP, DIP, TIP)
    9-12  middle (MCP, PIP, DIP, TIP)
    13-16 ring   (MCP, PIP, DIP, TIP)
    17-20 little (MCP, PIP, DIP, TIP)

Flexion is computed from 3D joint geometry using either metric
``hand_world_landmarks`` (preferred, distance-invariant) or normalized
``hand_landmarks``:
  * Index, Middle, Ring, Little: weighted 3D bend at MCP, PIP, and DIP joints.
  * Thumb: 3D CMC/MCP/IP bend combined with thumb-tip (4) opposition projected
    onto the local palm plane toward landmarks 5 and 17.
  * Wrist/palm frame: local 3D orthonormal frame from wrist (0) and knuckles
    (5, 9, 13, 17) yielding pitch, roll, yaw, palm scale, and an occlusion /
    edge-on tilt confidence check.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Dict, Optional, Sequence

import numpy as np

FINGER_NAMES = ("thumb", "index", "middle", "ring", "little")

LANDMARK_INDICES = {
    "wrist": (0,),
    "thumb": (1, 2, 3, 4),
    "index": (5, 6, 7, 8),
    "middle": (9, 10, 11, 12),
    "ring": (13, 14, 15, 16),
    "little": (17, 18, 19, 20),
}

# (base/reference point used for the MCP/CMC bend, joint1, joint2, joint3, tip)
_FINGER_CHAINS = {
    "thumb": (0, 1, 2, 3, 4),
    "index": (0, 5, 6, 7, 8),
    "middle": (0, 9, 10, 11, 12),
    "ring": (0, 13, 14, 15, 16),
    "little": (0, 17, 18, 19, 20),
}

# Weights for the three bends of each finger: base, middle, tip.
_WEIGHTS = {
    "thumb": (0.30, 0.35, 0.35),
    "index": (0.25, 0.40, 0.35),
    "middle": (0.25, 0.40, 0.35),
    "ring": (0.25, 0.40, 0.35),
    "little": (0.25, 0.40, 0.35),
}

DEFAULT_THUMB_OPPOSITION_WEIGHT = 0.55

# Anatomical flexion spans (degrees from straight 180 deg) for realistic 0..1 scaling.
_MCP_FLEX_SPAN_DEG = 90.0
_PIP_FLEX_SPAN_DEG = 100.0
_DIP_FLEX_SPAN_DEG = 85.0
_THUMB_CMC_BASE_DEG = 168.0
_THUMB_CMC_SPAN_DEG = 50.0
_THUMB_MCP_BASE_DEG = 175.0
_THUMB_MCP_SPAN_DEG = 55.0
_THUMB_IP_BASE_DEG = 175.0
_THUMB_IP_SPAN_DEG = 65.0


@dataclass
class WristFrame:
    """Local 3D wrist/palm coordinate frame and orientation/occlusion metrics."""

    origin: np.ndarray        # wrist landmark 0 (3,)
    x_axis: np.ndarray        # lateral axis: 5 -> 17 (sign-adjusted for handedness)
    y_axis: np.ndarray        # forward axis: 0 -> 9
    z_axis: np.ndarray        # palm normal: X x Y
    palm_center: np.ndarray   # centroid of wrist (0) and knuckles (5, 9, 13, 17)
    palm_scale: float         # |9 - 0|
    knuckle_span: float       # |17 - 5|
    pitch_deg: float          # forward/back tilt around lateral axis X
    roll_deg: float           # in-plane tilt around palm normal Z
    yaw_deg: float            # edge-on turn around forward axis Y
    facing: float             # |Z . camera_axis|, 1.0 = flat to camera, 0.0 = edge-on
    confidence: float         # geometric/tilt/visibility quality factor in [0, 1]
    occluded: bool            # True when edge-on, degenerate, or low visibility
    reason: str               # "ok", "edge_on_tilt", "low_visibility", or "degenerate_palm"
    valid: bool               # True if 3D palm basis is non-degenerate


def _as_points(landmarks: Sequence) -> np.ndarray:
    """Accepts an (N, 3+) array or objects with x, y, z attributes."""
    if isinstance(landmarks, np.ndarray):
        arr = landmarks
    else:
        rows = []
        for lm in landmarks:
            rows.append((float(lm.x), float(lm.y), float(getattr(lm, "z", 0.0))))
        arr = np.asarray(rows, dtype=float)
    if arr.ndim != 2 or arr.shape[0] < 21 or arr.shape[1] < 2:
        raise ValueError("expected at least 21 landmarks with x and y coordinates")
    if arr.shape[1] == 2:
        arr = np.column_stack([arr, np.zeros(arr.shape[0])])
    return arr[:, :3].astype(float)


def _extract_visibilities(landmarks: Sequence) -> np.ndarray:
    """Extract per-landmark visibility scores in [0, 1] (default 1.0)."""
    if isinstance(landmarks, np.ndarray):
        return np.ones(landmarks.shape[0], dtype=float)
    return np.asarray([float(getattr(lm, "visibility", 1.0) or 1.0) for lm in landmarks], dtype=float)


def angle_between(v1: np.ndarray, v2: np.ndarray) -> float:
    """Angle between two vectors in degrees, in [0, 180]."""
    n1 = float(np.linalg.norm(v1))
    n2 = float(np.linalg.norm(v2))
    if n1 < 1e-9 or n2 < 1e-9:
        return 180.0
    cos_value = float(np.dot(v1, v2) / (n1 * n2))
    cos_value = max(-1.0, min(1.0, cos_value))
    return float(np.degrees(np.arccos(cos_value)))


def joint_angle_deg(a: np.ndarray, b: np.ndarray, c: np.ndarray) -> float:
    """Interior angle A-B-C at joint b. 180 deg means the bones are straight."""
    return angle_between(a - b, c - b)


def compute_wrist_frame(
    landmarks: Sequence,
    handedness: str = "Right",
    max_tilt_deg: float = 65.0,
    min_palm_facing: float = 0.35,
    min_palm_scale: float = 0.025,
    min_landmark_visibility: float = 0.40,
    mirrored: bool = False,
) -> WristFrame:
    """Build local 3D wrist/palm reference frame from wrist 0 and knuckles 5, 9, 13, 17.

    Axes:
      * Forward axis (Y): 0 -> 9
      * Lateral axis (X): 5 -> 17 (adjusted for handedness + selfie mirror, orthogonalized to Y)
      * Palm normal  (Z): X x Y
    """
    pts = _as_points(landmarks)
    vis = _extract_visibilities(landmarks)
    origin = pts[0].copy()
    palm_center = np.mean(pts[[0, 5, 9, 13, 17]], axis=0)

    y_vec = pts[9] - pts[0]
    palm_scale = float(np.linalg.norm(y_vec))

    # Raw radial -> ulnar vector (Index 5 -> Pinky 17) is geometrically invariant across hands.
    ulnar_raw = pts[17] - pts[5]
    knuckle_span = float(np.linalg.norm(ulnar_raw))

    if palm_scale < 1e-6 or knuckle_span < 1e-6:
        return WristFrame(
            origin=origin,
            x_axis=np.array([1.0, 0.0, 0.0]),
            y_axis=np.array([0.0, -1.0, 0.0]),
            z_axis=np.array([0.0, 0.0, -1.0]),
            palm_center=palm_center,
            palm_scale=palm_scale,
            knuckle_span=knuckle_span,
            pitch_deg=0.0,
            roll_deg=0.0,
            yaw_deg=0.0,
            facing=0.0,
            confidence=0.0,
            occluded=True,
            reason="degenerate_palm",
            valid=False,
        )

    y_axis = y_vec / palm_scale
    ulnar_ortho = ulnar_raw - float(np.dot(ulnar_raw, y_axis)) * y_axis
    u_norm = float(np.linalg.norm(ulnar_ortho))
    if u_norm < 1e-6:
        return WristFrame(
            origin=origin,
            x_axis=np.array([1.0, 0.0, 0.0]),
            y_axis=y_axis,
            z_axis=np.array([0.0, 0.0, -1.0]),
            palm_center=palm_center,
            palm_scale=palm_scale,
            knuckle_span=knuckle_span,
            pitch_deg=0.0,
            roll_deg=0.0,
            yaw_deg=0.0,
            facing=0.0,
            confidence=0.0,
            occluded=True,
            reason="degenerate_palm",
            valid=False,
        )

    u_ulnar = ulnar_ortho / u_norm
    # Mirror reflection swaps optical chirality relative to un-mirrored camera frames.
    hand_sign = -1.0 if str(handedness).strip().lower() == "left" else 1.0
    if mirrored:
        hand_sign = -hand_sign
    x_axis = u_ulnar * hand_sign
    z_raw = np.cross(x_axis, y_axis)
    z_norm = float(np.linalg.norm(z_raw))
    if z_norm < 1e-6:
        return WristFrame(
            origin=origin,
            x_axis=x_axis,
            y_axis=y_axis,
            z_axis=np.array([0.0, 0.0, -1.0]),
            palm_center=palm_center,
            palm_scale=palm_scale,
            knuckle_span=knuckle_span,
            pitch_deg=0.0,
            roll_deg=0.0,
            yaw_deg=0.0,
            facing=0.0,
            confidence=0.0,
            occluded=True,
            reason="degenerate_palm",
            valid=False,
        )
    z_axis = z_raw / z_norm

    # Neutral camera-facing upright palm frame: X=[1,0,0], Y=[0,-1,0], Z=[0,0,-1].
    # Relative rotation R_rel = N^T @ R gives (0, 0, 0) degrees at neutral pose.
    neutral = np.array([[1.0, 0.0, 0.0], [0.0, -1.0, 0.0], [0.0, 0.0, -1.0]], dtype=float)
    r_mat = np.column_stack([x_axis, y_axis, z_axis])
    r_rel = neutral.T @ r_mat

    # Extract intrinsic-like orientation angles from R_rel.
    sy = math.hypot(float(r_rel[0, 0]), float(r_rel[1, 0]))
    if sy > 1e-6:
        pitch_rad = math.atan2(float(r_rel[2, 1]), float(r_rel[2, 2]))
        yaw_rad = math.atan2(-float(r_rel[2, 0]), sy)
        roll_rad = math.atan2(float(r_rel[1, 0]), float(r_rel[0, 0]))
    else:
        pitch_rad = math.atan2(-float(r_rel[1, 2]), float(r_rel[1, 1]))
        yaw_rad = math.atan2(-float(r_rel[2, 0]), sy)
        roll_rad = 0.0

    pitch_deg = float(np.degrees(pitch_rad))
    roll_deg = float(np.degrees(roll_rad))
    yaw_deg = float(np.degrees(yaw_rad))

    # Facing measures alignment between palm normal Z and camera Z axis [0, 0, -1].
    # Use tilt_from_plane = acos(facing) in [0, 90] deg so palm-vs-back Z sign
    # never triggers a false 180-deg occlusion spike.
    facing = float(abs(z_axis[2]))
    tilt_deg = float(np.degrees(math.acos(max(0.0, min(1.0, facing)))))
    key_vis = float(np.min(vis[[0, 5, 9, 13, 17]]))

    # Tilt / occlusion confidence check.
    occluded = False
    reason = "ok"
    if palm_scale < float(min_palm_scale):
        occluded = True
        reason = "degenerate_palm"
    elif key_vis < float(min_landmark_visibility):
        occluded = True
        reason = "low_visibility"
    elif facing < float(min_palm_facing) or tilt_deg > float(max_tilt_deg):
        occluded = True
        reason = "edge_on_tilt"

    tilt_score = float(np.clip((facing - float(min_palm_facing)) / max(1e-6, 1.0 - float(min_palm_facing)), 0.0, 1.0))
    scale_score = float(np.clip(palm_scale / max(1e-6, float(min_palm_scale) * 2.0), 0.0, 1.0))
    vis_score = float(np.clip(key_vis, 0.0, 1.0))
    confidence = 0.0 if occluded else float(np.clip(min(1.0, 0.5 + 0.5 * tilt_score) * scale_score * vis_score, 0.0, 1.0))
    # When facing is well within threshold and scale/vis are healthy, keep confidence near 1.0.
    if not occluded and facing >= float(min_palm_facing) + 0.15 and palm_scale >= float(min_palm_scale) * 1.5 and key_vis >= 0.7:
        confidence = float(np.clip(vis_score, 0.0, 1.0))

    return WristFrame(
        origin=origin,
        x_axis=x_axis,
        y_axis=y_axis,
        z_axis=z_axis,
        palm_center=palm_center,
        palm_scale=palm_scale,
        knuckle_span=knuckle_span,
        pitch_deg=pitch_deg,
        roll_deg=roll_deg,
        yaw_deg=yaw_deg,
        facing=facing,
        confidence=confidence,
        occluded=occluded,
        reason=reason,
        valid=True,
    )


def _radial_to_ulnar_axis(pts: np.ndarray, y_axis: np.ndarray) -> Optional[np.ndarray]:
    """Return unit vector from Index MCP (5) toward Pinky MCP (17) orthogonalized to y_axis."""
    raw = pts[17] - pts[5]
    ortho = raw - float(np.dot(raw, y_axis)) * y_axis
    norm = float(np.linalg.norm(ortho))
    if norm < 1e-6:
        return None
    return ortho / norm


def _thumb_opposition(pts: np.ndarray, frame: WristFrame) -> float:
    """Compute chirality-invariant thumb-tip (4) opposition projected onto palm plane toward 5/17."""
    if not frame.valid or frame.knuckle_span < 1e-6:
        return 0.0

    # Use direct Index(5) -> Pinky(17) direction so Left/Right or mirror flips never invert sign.
    u_ulnar = _radial_to_ulnar_axis(pts, frame.y_axis)
    if u_ulnar is None:
        return 0.0
    ulnar_span = max(float(np.linalg.norm(pts[17] - pts[5])), 1e-6)

    rel_5_4 = pts[4] - pts[5]
    x_proj = float(np.dot(rel_5_4, u_ulnar))
    y_proj = float(np.dot(rel_5_4, frame.y_axis))

    # Lateral traversal from open thumb outside Index (-0.75 * span) across toward Pinky (+0.60 * span).
    lat_norm = x_proj / ulnar_span
    lat_opp = float(np.clip((lat_norm + 0.75) / 1.35, 0.0, 1.0))

    # Palm-plane distance from thumb tip (4) to Pinky MCP (17), normalized by knuckle span.
    p4_plane = np.array([float(np.dot(pts[4] - frame.origin, u_ulnar)),
                         float(np.dot(pts[4] - frame.origin, frame.y_axis))])
    p17_plane = np.array([float(np.dot(pts[17] - frame.origin, u_ulnar)),
                          float(np.dot(pts[17] - frame.origin, frame.y_axis))])
    dist_to_17 = float(np.linalg.norm(p4_plane - p17_plane)) / ulnar_span
    prox_opp = float(np.clip((1.75 - dist_to_17) / 1.25, 0.0, 1.0))

    palm_inward = float(np.clip(1.0 - max(0.0, y_proj / max(frame.palm_scale, 1e-6) - 0.15), 0.3, 1.0))
    return float(np.clip((0.58 * lat_opp + 0.42 * prox_opp) * palm_inward, 0.0, 1.0))


def calculate_joint_angles(
    landmarks: Sequence,
    handedness: str = "Right",
    thumb_opposition_weight: float = DEFAULT_THUMB_OPPOSITION_WEIGHT,
    wrist_frame: Optional[WristFrame] = None,
) -> Dict[str, Dict[str, float]]:
    """Return per-finger 3D joint angles in degrees and total flexion in [0, 1].

    Key names are ``base_deg``, ``middle_deg``, ``tip_deg`` (MCP/PIP/DIP-like
    joints; for the thumb these are CMC, MCP, and IP), ``flexion``, and
    ``opposition`` (for the thumb, 0..1 palm-plane opposition toward 5/17).
    """
    pts = _as_points(landmarks)
    frame = wrist_frame if wrist_frame is not None else compute_wrist_frame(pts, handedness=handedness)

    result: Dict[str, Dict[str, float]] = {}
    for finger in FINGER_NAMES:
        ref, j1, j2, j3, tip = _FINGER_CHAINS[finger]
        middle = joint_angle_deg(pts[j1], pts[j2], pts[j3])
        tip_angle = joint_angle_deg(pts[j2], pts[j3], pts[tip])

        if finger != "thumb" and frame.valid:
            # Project proximal phalanx onto the sagittal flexion plane (palm forward Y, palm normal Z)
            # so finger spreading (abduction/splay) does not read as finger closing.
            prox = pts[j2] - pts[j1]
            p_len = float(np.linalg.norm(prox))
            if p_len > 1e-6:
                v_prox = prox / p_len
                y_p = float(np.dot(v_prox, frame.y_axis))
                z_p = abs(float(np.dot(v_prox, frame.z_axis)))
                mcp_flex_deg = math.degrees(math.atan2(z_p, y_p)) if (y_p * y_p + z_p * z_p) > 1e-8 else 0.0
                base = float(np.clip(180.0 - mcp_flex_deg, 0.0, 180.0))
            else:
                base = 180.0
        else:
            base = joint_angle_deg(pts[ref], pts[j1], pts[j2])

        if finger == "thumb":
            cmc_bend = float(np.clip((_THUMB_CMC_BASE_DEG - base) / _THUMB_CMC_SPAN_DEG, 0.0, 1.0))
            mcp_bend = float(np.clip((_THUMB_MCP_BASE_DEG - middle) / _THUMB_MCP_SPAN_DEG, 0.0, 1.0))
            ip_bend = float(np.clip((_THUMB_IP_BASE_DEG - tip_angle) / _THUMB_IP_SPAN_DEG, 0.0, 1.0))
            joint_bend = 0.25 * cmc_bend + 0.35 * mcp_bend + 0.40 * ip_bend

            opposition = _thumb_opposition(pts, frame) if frame.valid else 0.0
            w_opp = float(np.clip(thumb_opposition_weight, 0.0, 0.85))
            flexion = (1.0 - w_opp) * joint_bend + w_opp * opposition
        else:
            mcp_bend = float(np.clip((180.0 - base) / _MCP_FLEX_SPAN_DEG, 0.0, 1.0))
            pip_bend = float(np.clip((180.0 - middle) / _PIP_FLEX_SPAN_DEG, 0.0, 1.0))
            dip_bend = float(np.clip((180.0 - tip_angle) / _DIP_FLEX_SPAN_DEG, 0.0, 1.0))
            flexion = 0.30 * mcp_bend + 0.45 * pip_bend + 0.25 * dip_bend
            opposition = 0.0

        entry: Dict[str, float] = {
            "base_deg": float(base),
            "middle_deg": float(middle),
            "tip_deg": float(tip_angle),
            "flexion": float(np.clip(flexion, 0.0, 1.0)),
        }
        if finger == "thumb":
            entry["opposition"] = float(opposition)
        result[finger] = entry
    return result


def finger_flexions(
    landmarks: Sequence,
    handedness: str = "Right",
    thumb_opposition_weight: float = DEFAULT_THUMB_OPPOSITION_WEIGHT,
    wrist_frame: Optional[WristFrame] = None,
) -> np.ndarray:
    """Return raw flexion for [thumb, index, middle, ring, little] in [0, 1]."""
    angles = calculate_joint_angles(
        landmarks,
        handedness=handedness,
        thumb_opposition_weight=thumb_opposition_weight,
        wrist_frame=wrist_frame,
    )
    return np.asarray([angles[name]["flexion"] for name in FINGER_NAMES], dtype=float)


def _rotate_xyz(pts: np.ndarray, pitch_deg: float, roll_deg: float, yaw_deg: float) -> np.ndarray:
    """Rotate (N, 3) points around their origin (wrist 0) in camera-like axes."""
    p = math.radians(pitch_deg)
    r = math.radians(roll_deg)
    y = math.radians(yaw_deg)

    rx = np.array([[1.0, 0.0, 0.0],
                   [0.0, math.cos(p), -math.sin(p)],
                   [0.0, math.sin(p), math.cos(p)]], dtype=float)
    ry = np.array([[math.cos(y), 0.0, math.sin(y)],
                   [0.0, 1.0, 0.0],
                   [-math.sin(y), 0.0, math.cos(y)]], dtype=float)
    rz = np.array([[math.cos(r), -math.sin(r), 0.0],
                   [math.sin(r), math.cos(r), 0.0],
                   [0.0, 0.0, 1.0]], dtype=float)
    rot = rz @ ry @ rx
    return pts @ rot.T


def synthetic_hand_from_flexions(
    amounts: Sequence[float],
    pitch_deg: float = 0.0,
    roll_deg: float = 0.0,
    yaw_deg: float = 0.0,
    handedness: str = "Right",
    wrist_xy: Sequence[float] = (0.50, 0.78),
    scale: float = 2.6,
) -> tuple[np.ndarray, np.ndarray]:
    """Generate 21x3 normalized image landmarks and 3D world landmarks from 5 finger flexions.

    ``amounts`` gives [thumb, index, middle, ring, little] curl in [0, 1].
    """
    if len(amounts) != 5:
        raise ValueError("expected five finger flexion values")
    f_vals = [float(np.clip(v, 0.0, 1.0)) for v in amounts]

    world = np.zeros((21, 3), dtype=float)
    world[0] = np.array([0.0, 0.0, 0.0])

    # Thumb: CMC(1), MCP(2), IP(3), TIP(4).
    t_amt = f_vals[0]
    cmc = np.array([-0.028, -0.022, -0.004])
    world[1] = cmc
    thumb_lengths = (0.032, 0.026, 0.022)
    thumb_open_dir = np.array([-0.68, -0.73, -0.05])
    thumb_open_dir /= np.linalg.norm(thumb_open_dir)
    thumb_bends = (
        np.array([0.35, -0.80, -0.48]),
        np.array([0.78, -0.25, -0.57]),
        np.array([0.65, 0.55, -0.52]),
    )
    p = cmc.copy()
    for k in range(3):
        closed_d = thumb_bends[k] / np.linalg.norm(thumb_bends[k])
        dot_ab = max(-1.0, min(1.0, float(np.dot(thumb_open_dir, closed_d))))
        omega = math.acos(dot_ab)
        if omega > 1e-4:
            sin_o = math.sin(omega)
            d = (math.sin((1.0 - t_amt) * omega) / sin_o) * thumb_open_dir + (math.sin(t_amt * omega) / sin_o) * closed_d
        else:
            d = thumb_open_dir
        d /= max(float(np.linalg.norm(d)), 1e-9)
        p = p + d * thumb_lengths[k]
        world[2 + k] = p

    # Four fingers: MCP(5,9,13,17) -> PIP -> DIP -> TIP using exact angular articulation.
    finger_specs = [
        (np.array([-0.026, -0.085, 0.000]), -0.10, (0.036, 0.026, 0.020)),  # index
        (np.array([-0.004, -0.090, 0.002]),  0.00, (0.040, 0.029, 0.022)),  # middle
        (np.array([ 0.018, -0.086, 0.001]),  0.08, (0.036, 0.026, 0.020)),  # ring
        (np.array([ 0.038, -0.078, -0.001]), 0.16, (0.028, 0.021, 0.017)),  # little
    ]
    segment_bends_deg = (90.0, 95.0, 80.0)
    for idx, (mcp, spread, lengths) in enumerate(finger_specs):
        f_amt = f_vals[1 + idx]
        start = 5 + idx * 4
        world[start] = mcp
        p = mcp.copy()
        splay = spread * (1.0 - 0.7 * f_amt)
        pitch_cum = 0.0
        for k in range(3):
            pitch_cum += math.radians(segment_bends_deg[k]) * f_amt
            d = np.array([
                splay * max(0.0, math.cos(pitch_cum)),
                -math.cos(pitch_cum),
                -math.sin(pitch_cum),
            ], dtype=float)
            d /= max(float(np.linalg.norm(d)), 1e-9)
            p = p + d * lengths[k]
            world[start + 1 + k] = p

    if str(handedness).strip().lower() == "left":
        world[:, 0] *= -1.0

    world_rot = _rotate_xyz(world, pitch_deg=pitch_deg, roll_deg=roll_deg, yaw_deg=yaw_deg)

    wrist_img = np.array([float(wrist_xy[0]), float(wrist_xy[1]), 0.0])
    image = wrist_img + world_rot * float(scale)
    image[:, 0] = np.clip(image[:, 0], 0.02, 0.98)
    image[:, 1] = np.clip(image[:, 1], 0.02, 0.98)
    return image, world_rot


def synthetic_hand_3d(
    amount: float,
    pitch_deg: float = 0.0,
    roll_deg: float = 0.0,
    yaw_deg: float = 0.0,
    handedness: str = "Right",
) -> tuple[np.ndarray, np.ndarray]:
    """Generate realistic 21x3 normalized image landmarks and 3D metric world landmarks.

    Returns ``(image_landmarks_norm, world_landmarks_m)``.
      * ``amount`` in [0, 1] curls all five fingers in 3D (toward -z / palm side)
        and sweeps the thumb into opposition across the palm.
      * ``pitch_deg``, ``roll_deg``, ``yaw_deg`` orient the wrist/palm frame.
    """
    amt = float(np.clip(amount, 0.0, 1.0))
    return synthetic_hand_from_flexions(
        [amt, amt, amt, amt, amt],
        pitch_deg=pitch_deg,
        roll_deg=roll_deg,
        yaw_deg=yaw_deg,
        handedness=handedness,
    )


def synthetic_hand(amount: float) -> np.ndarray:
    """Generate a 21x3 synthetic hand for simulation and tests.

    ``amount`` = 0 gives an open hand, 1 gives a curled/closed hand. Coordinates
    are normalized image-like values (x right, y down, z depth). This is
    simulation data, never a substitute for camera validation.
    """
    image, _world = synthetic_hand_3d(amount)
    return image
