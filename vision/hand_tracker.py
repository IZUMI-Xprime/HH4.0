"""Camera capture, MediaPipe 21-landmark 3D detection, PC camera selection, and overlay drawing.

The tracker is split into three pieces so the same code works with a built-in
PC webcam, a video file, an MJPEG URL, or a synthetic 3D test source:
  * frame sources implement open/read/close (defaulting to the PC's built-in cam)
  * detectors implement detect(frame_bgr, timestamp_ms) -> HandObservation list
  * HandTracker selects the best hand, filters handedness/confidence and draws
"""

from __future__ import annotations

import json
import math
import subprocess
import sys
import time
import urllib.request
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, List, Optional, Protocol, Sequence, Tuple

import cv2
import numpy as np

from finger_angle import (
    FINGER_NAMES,
    WristFrame,
    calculate_joint_angles,
    finger_flexions,
    synthetic_hand,
    synthetic_hand_3d,
    synthetic_hand_from_flexions,
)

# Standard 21-point hand skeleton connections for drawing.
HAND_CONNECTIONS: Tuple[Tuple[int, int], ...] = (
    (0, 1), (1, 2), (2, 3), (3, 4),
    (0, 5), (5, 6), (6, 7), (7, 8),
    (5, 9), (9, 10), (10, 11), (11, 12),
    (9, 13), (13, 14), (14, 15), (15, 16),
    (13, 17), (17, 18), (18, 19), (19, 20),
    (0, 17),
)

FINGER_TIPS = {"thumb": 4, "index": 8, "middle": 12, "ring": 16, "little": 20}
FINGER_COLORS = {
    "thumb": (60, 180, 255),
    "index": (80, 220, 80),
    "middle": (255, 190, 60),
    "ring": (220, 90, 220),
    "little": (70, 200, 240),
}

_BUILTIN_CAM_KEYWORDS = (
    "integrated",
    "internal",
    "built-in",
    "builtin",
    "laptop",
    "notebook",
    "front",
    "user facing",
    "truevision",
    "easycamera",
    "facetime",
    "chicony",
    "realtek",
    "sunplus",
    "bison",
    "ir camera",
    "surface camera",
    "pc camera",
)

_EXTERNAL_CAM_KEYWORDS = (
    "external",
    "logitech",
    "brio",
    "c920",
    "c922",
    "c270",
    "c310",
    "lifecam",
    "razer",
    "kiyo",
    "elgato",
    "cam link",
    "obs",
    "virtual",
    "droidcam",
    "iriun",
    "epoccam",
    "ndi",
    "snap camera",
    "esp32",
    "capture",
    "hdmi",
    "usb camera",
    "usb video",
)

_EXTERNAL_USB_VIDS = ("VID_046D", "VID_045E", "VID_0FD9", "VID_1532")


@dataclass
class Landmark:
    x: float
    y: float
    z: float = 0.0
    visibility: float = 1.0


@dataclass
class HandObservation:
    landmarks: List[Landmark]
    handedness: str = "Unknown"
    confidence: float = 0.0
    world_landmarks: Optional[List[Landmark]] = None

    @property
    def geometry_landmarks(self) -> List[Landmark]:
        """Prefer 3D metric world landmarks when available; fall back to image landmarks."""
        return self.world_landmarks if self.world_landmarks else self.landmarks


class FrameSource(Protocol):
    def open(self) -> bool: ...
    def read(self) -> Optional[np.ndarray]: ...
    def close(self) -> None: ...
    def describe(self) -> str: ...


class LandmarkDetector(Protocol):
    def detect(self, frame_bgr: np.ndarray, timestamp_ms: int) -> List[HandObservation]: ...
    def close(self) -> None: ...


def score_camera_device(name: str, pnp_id: str = "") -> int:
    """Heuristic score: positive = built-in PC webcam, negative = external/virtual."""
    lower = f"{name} {pnp_id}".lower()
    score = 0
    for kw in _BUILTIN_CAM_KEYWORDS:
        if kw in lower:
            score += 10
    for kw in _EXTERNAL_CAM_KEYWORDS:
        if kw in lower:
            score -= 10
    pnp_upper = pnp_id.upper()
    if any(vid in pnp_upper for vid in _EXTERNAL_USB_VIDS):
        score -= 8
    if pnp_upper.startswith("ACPI\\") or pnp_upper.startswith("DISPLAY\\"):
        score += 6
    return score


def list_windows_camera_devices() -> List[Dict[str, str]]:
    """Query Windows PnP camera device names without requiring third-party deps."""
    if sys.platform != "win32":
        return []
    ps_cmd = (
        "Get-CimInstance Win32_PnPEntity | "
        "Where-Object { $_.PNPClass -in 'Camera','Image' -and $_.Status -eq 'OK' } | "
        "Select-Object Name, PNPDeviceID | ConvertTo-Json -Compress"
    )
    try:
        proc = subprocess.run(
            ["powershell", "-NoProfile", "-Command", ps_cmd],
            capture_output=True,
            text=True,
            timeout=2.5,
            check=False,
        )
        raw = proc.stdout.strip()
        if not raw:
            return []
        parsed = json.loads(raw)
        if isinstance(parsed, dict):
            parsed = [parsed]
        if not isinstance(parsed, list):
            return []
        return [
            {"name": str(d.get("Name", "")), "pnp_id": str(d.get("PNPDeviceID", ""))}
            for d in parsed
            if isinstance(d, dict) and d.get("Name")
        ]
    except Exception:
        return []


def _opencv_backend_flag(backend: str) -> int:
    b = str(backend or "auto").strip().lower()
    if b == "dshow" and hasattr(cv2, "CAP_DSHOW"):
        return int(cv2.CAP_DSHOW)
    if b == "msmf" and hasattr(cv2, "CAP_MSMF"):
        return int(cv2.CAP_MSMF)
    if b == "v4l2" and hasattr(cv2, "CAP_V4L2"):
        return int(cv2.CAP_V4L2)
    if b == "auto" and sys.platform == "win32" and hasattr(cv2, "CAP_DSHOW"):
        return int(cv2.CAP_DSHOW)
    return int(cv2.CAP_ANY)


def _open_capture(source: object, backend: str = "auto") -> Optional[cv2.VideoCapture]:
    if isinstance(source, int):
        flag = _opencv_backend_flag(backend)
        for attempt in range(2):
            cap = cv2.VideoCapture(source, flag)
            if cap.isOpened():
                return cap
            cap.release()
            if flag != int(cv2.CAP_ANY):
                cap_any = cv2.VideoCapture(source, int(cv2.CAP_ANY))
                if cap_any.isOpened():
                    return cap_any
                cap_any.release()
            if attempt == 0:
                time.sleep(0.25)
        return None
    cap = cv2.VideoCapture(source)
    if cap.isOpened():
        return cap
    cap.release()
    return None


def select_pc_camera(
    max_index: int = 5,
    prefer_builtin: bool = True,
    exclude_external: bool = True,
    backend: str = "auto",
    return_capture: bool = False,
) -> Tuple[int, str] | Tuple[int, str, Optional[cv2.VideoCapture]]:
    """Choose the PC's built-in camera index rather than an external/virtual camera."""
    devices = list_windows_camera_devices()
    scored_devices = [
        (i, d["name"], score_camera_device(d["name"], d.get("pnp_id", "")))
        for i, d in enumerate(devices)
    ]

    if scored_devices and prefer_builtin:
        ordered = sorted(scored_devices, key=lambda item: (-item[2], item[0]))
        if exclude_external:
            non_ext = [item for item in ordered if item[2] >= 0]
            if non_ext:
                ordered = non_ext
        candidate_indices = [item[0] for item in ordered] + [
            idx for idx in range(max_index) if idx not in [item[0] for item in ordered]
        ]
    else:
        candidate_indices = list(range(max_index))

    for idx in candidate_indices:
        if idx >= max_index:
            continue
        cap = _open_capture(idx, backend=backend)
        if cap is not None:
            name = devices[idx]["name"] if idx < len(devices) else f"camera:{idx}"
            if return_capture:
                return idx, name, cap
            cap.release()
            return idx, name

    if return_capture:
        return 0, (devices[0]["name"] if devices else "camera:0"), None
    return 0, (devices[0]["name"] if devices else "camera:0")


class OpenCVFrameSource:
    """Built-in PC camera, explicit camera index, video file, or HTTP MJPEG stream."""

    def __init__(
        self,
        source: object = "pc",
        width: int = 640,
        height: int = 480,
        prefer_builtin: bool = True,
        exclude_external: bool = True,
        backend: str = "auto",
    ) -> None:
        self.source = source
        self.width = int(width)
        self.height = int(height)
        self.prefer_builtin = bool(prefer_builtin)
        self.exclude_external = bool(exclude_external)
        self.backend = str(backend or "auto")
        self.resolved_source: object = source
        self.device_name: str = ""
        self._cap: Optional[cv2.VideoCapture] = None
        self._read_failures: int = 0

    def open(self) -> bool:
        raw = self.source
        pre_opened: Optional[cv2.VideoCapture] = None
        if isinstance(raw, str):
            stripped = raw.strip()
            if stripped.lower() in ("pc", "builtin", "auto", ""):
                idx, dev_name, pre_opened = select_pc_camera(
                    prefer_builtin=self.prefer_builtin,
                    exclude_external=self.exclude_external,
                    backend=self.backend,
                    return_capture=True,
                )
                source: object = idx
                self.device_name = dev_name
            elif stripped.isdigit():
                source = int(stripped)
            else:
                source = raw
        elif raw is None:
            idx, dev_name, pre_opened = select_pc_camera(
                prefer_builtin=self.prefer_builtin,
                exclude_external=self.exclude_external,
                backend=self.backend,
                return_capture=True,
            )
            source = idx
            self.device_name = dev_name
        else:
            source = raw

        self.resolved_source = source
        self._cap = pre_opened if pre_opened is not None else _open_capture(source, backend=self.backend)
        if self._cap is None or not self._cap.isOpened():
            if self._cap is not None:
                self._cap.release()
            self._cap = None
            return False
        if isinstance(source, int):
            self._cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.width)
            self._cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.height)
            try:
                self._cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
            except Exception:
                pass
        return True

    def read(self) -> Optional[np.ndarray]:
        if self._cap is None:
            return None
        ok, frame = self._cap.read()
        if ok and frame is not None:
            self._read_failures = 0
            return frame
        self._read_failures += 1
        if self._read_failures >= 20 and isinstance(self.resolved_source, int):
            self._read_failures = 0
            self.close()
            self.open()
        return None

    def close(self) -> None:
        if self._cap is not None:
            self._cap.release()
            self._cap = None

    def describe(self) -> str:
        if self.device_name:
            return f"pc-cam:{self.resolved_source} ({self.device_name})"
        return f"opencv:{self.resolved_source}"


class BlankFrameSource:
    """Black preview frames used with SyntheticHandDetector in simulation mode."""

    def __init__(self, width: int = 640, height: int = 480) -> None:
        self.width = width
        self.height = height

    def open(self) -> bool:
        return True

    def read(self) -> Optional[np.ndarray]:
        return np.zeros((self.height, self.width, 3), dtype=np.uint8)

    def close(self) -> None:
        return None

    def describe(self) -> str:
        return "simulated synthetic hand"


class SyntheticHandDetector:
    """Simulated 21-landmark 3D hand cycling curls + wrist pitch/roll/yaw.

    This exists for software development and tests only. Its output is marked
    as simulated in the preview and must never be described as camera data.
    """

    def __init__(self, period_s: float = 6.0, animate_wrist: bool = True) -> None:
        self.period_s = float(period_s)
        self.animate_wrist = bool(animate_wrist)
        self._start = time.monotonic()

    def detect(self, frame_bgr: np.ndarray, timestamp_ms: int) -> List[HandObservation]:
        elapsed = time.monotonic() - self._start
        phase = 0.5 - 0.5 * np.cos(2.0 * np.pi * elapsed / self.period_s)
        if self.animate_wrist:
            pitch_deg = 12.0 * np.sin(2.0 * np.pi * elapsed / (self.period_s * 1.4))
            roll_deg = 14.0 * np.sin(2.0 * np.pi * elapsed / (self.period_s * 1.9))
            yaw_deg = 18.0 * np.cos(2.0 * np.pi * elapsed / (self.period_s * 1.7))
        else:
            pitch_deg = roll_deg = yaw_deg = 0.0

        img_pts, world_pts = synthetic_hand_3d(
            float(phase),
            pitch_deg=float(pitch_deg),
            roll_deg=float(roll_deg),
            yaw_deg=float(yaw_deg),
            handedness="Right",
        )
        landmarks = [Landmark(float(p[0]), float(p[1]), float(p[2]), 1.0) for p in img_pts]
        world_landmarks = [Landmark(float(p[0]), float(p[1]), float(p[2]), 1.0) for p in world_pts]
        return [
            HandObservation(
                landmarks=landmarks,
                handedness="Right",
                confidence=0.99,
                world_landmarks=world_landmarks,
            )
        ]

    def close(self) -> None:
        return None


def ensure_model(model_path: str | Path, model_url: str) -> Path:
    """Download the MediaPipe hand_landmarker.task model once if it is absent."""
    path = Path(model_path)
    if path.exists() and path.stat().st_size > 100_000:
        return path
    path.parent.mkdir(parents=True, exist_ok=True)
    print(f"[vision] downloading hand landmarker model to {path} ...")
    urllib.request.urlretrieve(model_url, path)
    if not path.exists() or path.stat().st_size < 100_000:
        raise RuntimeError("hand landmarker model download failed or produced an empty file")
    print("[vision] model download complete")
    return path


class OpenCVHandDetector:
    """Pure-OpenCV + NumPy hand contour/palm fallback detector (no external DLLs).

    Segments the hand in YCrCb + HSV skin space (with optional background
    subtraction and HAND ZONE ROI), finds the inscribed palm center/radius via
    distance transform, measures per-finger extension across five angular
    sectors, and reconstructs 21 2D+3D landmarks compatible with the rest of
    the vision pipeline.
    """

    def __init__(
        self,
        handedness: str = "Right",
        min_area: int = 2200,
        use_roi: bool = True,
        roi_box: Tuple[float, float, float, float] = (0.04, 0.06, 0.62, 0.95),
        smoothing_alpha: float = 0.45,
    ) -> None:
        self.handedness = handedness if handedness in ("Left", "Right") else "Right"
        self.min_area = max(400, int(min_area))
        self.use_roi = bool(use_roi)
        self.roi_box = tuple(float(v) for v in roi_box)
        self.smoothing_alpha = float(np.clip(smoothing_alpha, 0.1, 1.0))

        self._bg_gray: Optional[np.ndarray] = None
        self._ema_flex: Optional[np.ndarray] = None
        self._ema_center: Optional[np.ndarray] = None
        self._ema_radius: Optional[float] = None
        self._last_contour: Optional[np.ndarray] = None
        self._last_palm: Optional[Tuple[int, int, float]] = None
        self._last_frame_shape: Optional[Tuple[int, int]] = None

    def toggle_roi(self) -> bool:
        self.use_roi = not self.use_roi
        return self.use_roi

    def capture_background(self, frame_bgr: np.ndarray) -> None:
        gray = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2GRAY)
        self._bg_gray = cv2.GaussianBlur(gray, (9, 9), 0)

    def clear_background(self) -> None:
        self._bg_gray = None

    @property
    def has_background(self) -> bool:
        return self._bg_gray is not None

    def _segment_hand(self, frame_bgr: np.ndarray) -> np.ndarray:
        h, w = frame_bgr.shape[:2]
        blurred = cv2.GaussianBlur(frame_bgr, (5, 5), 0)
        ycrcb = cv2.cvtColor(blurred, cv2.COLOR_BGR2YCrCb)
        hsv = cv2.cvtColor(blurred, cv2.COLOR_BGR2HSV)

        mask_ycrcb = cv2.inRange(ycrcb, np.array([35, 131, 75]), np.array([255, 175, 130]))
        mask_hsv1 = cv2.inRange(hsv, np.array([0, 22, 35]), np.array([25, 235, 255]))
        mask_hsv2 = cv2.inRange(hsv, np.array([165, 22, 35]), np.array([180, 235, 255]))
        mask = cv2.bitwise_and(mask_ycrcb, cv2.bitwise_or(mask_hsv1, mask_hsv2))

        if self._bg_gray is not None and self._bg_gray.shape == (h, w):
            gray = cv2.GaussianBlur(cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2GRAY), (9, 9), 0)
            diff = cv2.absdiff(gray, self._bg_gray)
            _, fg = cv2.threshold(diff, 18, 255, cv2.THRESH_BINARY)
            mask = cv2.bitwise_and(mask, fg)

        if self.use_roi:
            x0 = max(0, int(self.roi_box[0] * w))
            y0 = max(0, int(self.roi_box[1] * h))
            x1 = min(w, int(self.roi_box[2] * w))
            y1 = min(h, int(self.roi_box[3] * h))
            roi_mask = np.zeros_like(mask)
            if x1 > x0 and y1 > y0:
                roi_mask[y0:y1, x0:x1] = 255
            mask = cv2.bitwise_and(mask, roi_mask)

        k_open = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (3, 3))
        k_close = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (7, 7))
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, k_open)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, k_close)
        return mask

    def detect(self, frame_bgr: np.ndarray, timestamp_ms: int) -> List[HandObservation]:
        del timestamp_ms
        if frame_bgr is None or frame_bgr.size == 0:
            self._last_contour = None
            self._last_palm = None
            return []

        h, w = frame_bgr.shape[:2]
        self._last_frame_shape = (h, w)
        mask = self._segment_hand(frame_bgr)
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        if not contours:
            self._last_contour = None
            self._last_palm = None
            return []

        best = max(contours, key=cv2.contourArea)
        area = float(cv2.contourArea(best))
        if area < float(self.min_area):
            self._last_contour = None
            self._last_palm = None
            return []

        # Compute distance transform inside bounding box for inscribed palm circle.
        bx, by, bw, bh = cv2.boundingRect(best)
        pad = 2
        x0 = max(0, bx - pad)
        y0 = max(0, by - pad)
        x1 = min(w, bx + bw + pad)
        y1 = min(h, by + bh + pad)
        sub_mask = np.zeros((y1 - y0, x1 - x0), dtype=np.uint8)
        shifted = best - np.array([[[x0, y0]]])
        cv2.drawContours(sub_mask, [shifted], -1, 255, -1)
        dist = cv2.distanceTransform(sub_mask, cv2.DIST_L2, 5)
        _, max_val, _, max_loc = cv2.minMaxLoc(dist)
        palm_r = float(max_val)
        if palm_r < 14.0:
            self._last_contour = None
            self._last_palm = None
            return []

        cx = float(x0 + max_loc[0])
        cy = float(y0 + max_loc[1])

        if self._ema_center is None:
            self._ema_center = np.array([cx, cy], dtype=float)
            self._ema_radius = palm_r
        else:
            a = 0.55
            self._ema_center = a * np.array([cx, cy], dtype=float) + (1.0 - a) * self._ema_center
            self._ema_radius = a * palm_r + (1.0 - a) * float(self._ema_radius or palm_r)
        cx, cy = float(self._ema_center[0]), float(self._ema_center[1])
        palm_r = float(self._ema_radius)

        self._last_contour = best
        self._last_palm = (int(cx), int(cy), palm_r)

        # Estimate gentle palm roll from upper-contour centroid offset relative to palm center.
        pts = best.reshape(-1, 2).astype(float)
        dx = pts[:, 0] - cx
        dy = pts[:, 1] - cy
        upper = pts[dy < 0.25 * palm_r]
        roll_deg = 0.0
        if len(upper) >= 5:
            ux = float(np.mean(upper[:, 0]) - cx)
            uy = float(np.mean(upper[:, 1]) - cy)
            if math.hypot(ux, uy) > 4.0:
                roll_deg = float(np.clip(math.degrees(math.atan2(ux, -uy)) * 0.65, -30.0, 30.0))

        # Angular sectors around up-direction (-90 deg + roll_deg) in raw webcam coords.
        # For a Right hand facing the camera, thumb is on +x (positive angle); Left on -x.
        angles = np.degrees(np.arctan2(dy, dx)) - (-90.0 + roll_deg)
        angles = (angles + 180.0) % 360.0 - 180.0
        dists_norm = np.hypot(dx, dy) / max(palm_r, 1.0)

        if self.handedness == "Right":
            # (min_deg, max_deg, r_closed, r_open) for thumb..little
            sectors = (
                (32.0, 118.0, 1.32, 2.15),   # thumb
                (9.0, 32.0, 1.32, 2.35),     # index
                (-9.0, 9.0, 1.32, 2.45),     # middle
                (-28.0, -9.0, 1.30, 2.30),   # ring
                (-65.0, -28.0, 1.24, 1.98),  # little
            )
        else:
            sectors = (
                (-118.0, -32.0, 1.32, 2.15),
                (-32.0, -9.0, 1.32, 2.35),
                (-9.0, 9.0, 1.32, 2.45),
                (9.0, 28.0, 1.30, 2.30),
                (28.0, 65.0, 1.24, 1.98),
            )

        raw_curls = np.zeros(5, dtype=float)
        for idx, (a_lo, a_hi, r_closed, r_open) in enumerate(sectors):
            in_sec = dists_norm[(angles >= a_lo) & (angles <= a_hi)]
            if in_sec.size > 0:
                r_peak = float(np.percentile(in_sec, 96))
                ext = float(np.clip((r_peak - r_closed) / max(0.25, r_open - r_closed), 0.0, 1.0))
                raw_curls[idx] = 1.0 - ext
            else:
                raw_curls[idx] = 0.85

        if self._ema_flex is None:
            self._ema_flex = raw_curls
        else:
            self._ema_flex = self.smoothing_alpha * raw_curls + (1.0 - self.smoothing_alpha) * self._ema_flex

        # Reconstruct 21 3D landmarks anchored at detected wrist below palm center.
        wrist_x = float(np.clip((cx - 0.1 * palm_r * math.sin(math.radians(roll_deg))) / w, 0.05, 0.95))
        wrist_y = float(np.clip((cy + 1.35 * palm_r) / h, 0.10, 0.96))
        img_scale = float(np.clip((palm_r * 1.48) / (0.09 * h), 0.8, 4.5))

        # World landmarks stay in canonical user handedness; image overlay flips X for raw frame
        # so mirrored display aligns with the real webcam hand.
        img_hand = "Left" if self.handedness == "Right" else "Right"
        img_pts, _ = synthetic_hand_from_flexions(
            self._ema_flex,
            pitch_deg=0.0,
            roll_deg=roll_deg,
            yaw_deg=0.0,
            handedness=img_hand,
            wrist_xy=(wrist_x, wrist_y),
            scale=img_scale,
        )
        _, world_pts = synthetic_hand_from_flexions(
            self._ema_flex,
            pitch_deg=0.0,
            roll_deg=roll_deg,
            yaw_deg=0.0,
            handedness=self.handedness,
        )
        landmarks = [Landmark(float(p[0]), float(p[1]), float(p[2]), 1.0) for p in img_pts]
        world_landmarks = [Landmark(float(p[0]), float(p[1]), float(p[2]), 1.0) for p in world_pts]
        conf = float(np.clip(0.55 + 0.35 * min(1.0, area / 18000.0), 0.55, 0.92))
        return [
            HandObservation(
                landmarks=landmarks,
                handedness=self.handedness,
                confidence=conf,
                world_landmarks=world_landmarks,
            )
        ]

    def close(self) -> None:
        self._last_contour = None
        self._last_palm = None


class MediaPipeHandDetector:
    """MediaPipe Tasks HandLandmarker (VIDEO mode) wrapper extracting 2D + 3D landmarks."""

    def __init__(
        self,
        model_path: str | Path,
        max_hands: int = 2,
        min_detection_confidence: float = 0.55,
        min_presence_confidence: float = 0.55,
        min_tracking_confidence: float = 0.50,
    ) -> None:
        try:
            import mediapipe as mp
            from mediapipe.tasks import python as mp_python
            from mediapipe.tasks.python import vision
        except ImportError as exc:  # pragma: no cover - depends on local install
            raise RuntimeError(
                "MediaPipe is not installed. Run: pip install -r vision/requirements.txt"
            ) from exc

        self._mp = mp
        self._vision = vision
        self._last_timestamp_ms = 0
        base_options = mp_python.BaseOptions(model_asset_path=str(model_path))
        options = vision.HandLandmarkerOptions(
            base_options=base_options,
            running_mode=vision.RunningMode.VIDEO,
            num_hands=int(max_hands),
            min_hand_detection_confidence=float(min_detection_confidence),
            min_hand_presence_confidence=float(min_presence_confidence),
            min_tracking_confidence=float(min_tracking_confidence),
        )
        self._landmarker = vision.HandLandmarker.create_from_options(options)

    def detect(self, frame_bgr: np.ndarray, timestamp_ms: int) -> List[HandObservation]:
        rgb = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2RGB)
        rgb = np.ascontiguousarray(rgb)
        image = self._mp.Image(image_format=self._mp.ImageFormat.SRGB, data=rgb)
        # VIDEO mode requires strictly increasing timestamps.
        ts = max(int(timestamp_ms), self._last_timestamp_ms + 1)
        self._last_timestamp_ms = ts
        result = self._landmarker.detect_for_video(image, ts)

        hands: List[HandObservation] = []
        hand_landmarks = result.hand_landmarks or []
        world_landmarks_list = getattr(result, "hand_world_landmarks", None) or []
        handedness = result.handedness or []
        for i, landmark_list in enumerate(hand_landmarks):
            landmarks: List[Landmark] = []
            for p in landmark_list:
                landmarks.append(
                    Landmark(
                        x=float(p.x),
                        y=float(p.y),
                        z=float(p.z),
                        visibility=float(getattr(p, "visibility", 1.0) or 1.0),
                    )
                )

            world_lms: Optional[List[Landmark]] = None
            if i < len(world_landmarks_list) and world_landmarks_list[i]:
                world_lms = [
                    Landmark(
                        x=float(p.x),
                        y=float(p.y),
                        z=float(p.z),
                        visibility=float(getattr(p, "visibility", 1.0) or 1.0),
                    )
                    for p in world_landmarks_list[i]
                ]

            label = "Unknown"
            score = 0.0
            if i < len(handedness) and handedness[i]:
                category = handedness[i][0]
                label = str(getattr(category, "category_name", "") or getattr(category, "display_name", "") or "Unknown")
                score = float(getattr(category, "score", 0.0) or 0.0)
            hands.append(
                HandObservation(
                    landmarks=landmarks,
                    handedness=label,
                    confidence=score,
                    world_landmarks=world_lms,
                )
            )
        return hands

    def close(self) -> None:
        try:
            self._landmarker.close()
        except Exception:
            pass


class HandTracker:
    def __init__(
        self,
        detector: LandmarkDetector,
        handedness: str = "any",
        min_confidence: float = 0.5,
    ) -> None:
        self.detector = detector
        self.handedness = handedness if handedness in ("any", "Left", "Right") else "any"
        self.min_confidence = float(min_confidence)

    def detect(self, frame_bgr: np.ndarray, timestamp_ms: int) -> Optional[HandObservation]:
        if frame_bgr is None or frame_bgr.size == 0:
            return None
        hands = self.detector.detect(frame_bgr, timestamp_ms)
        candidates = hands
        if self.handedness != "any":
            candidates = [h for h in hands if h.handedness.lower() == self.handedness.lower()]
        candidates = [h for h in candidates if h.confidence >= self.min_confidence]
        if not candidates:
            return None
        return max(candidates, key=lambda h: h.confidence)

    def draw_overlay(
        self,
        frame_bgr: np.ndarray,
        observation: Optional[HandObservation],
        flexions: Optional[Sequence[float]] = None,
        status_lines: Sequence[str] = (),
        wrist_frame: Optional[WristFrame] = None,
        simulated: bool = False,
        mirror: bool = False,
    ) -> np.ndarray:
        canvas = frame_bgr.copy()
        h, w = canvas.shape[:2]

        # Clear SIMULATED banner when running synthetic mode.
        if simulated:
            cv2.rectangle(canvas, (0, 0), (w, 26), (18, 92, 168), -1)
            cv2.putText(
                canvas,
                "SIMULATED: 3D SYNTHETIC LANDMARKS (NOT CAMERA DATA)",
                (10, 18),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.52,
                (255, 255, 255),
                1,
                cv2.LINE_AA,
            )

        # Draw OpenCV fallback ROI box and detected hand contour/palm circle if present.
        if isinstance(self.detector, OpenCVHandDetector):
            if self.detector.use_roi:
                rx0, ry0, rx1, ry1 = self.detector.roi_box
                px0 = int((1.0 - rx1 if mirror else rx0) * w)
                px1 = int((1.0 - rx0 if mirror else rx1) * w)
                py0 = int(ry0 * h)
                py1 = int(ry1 * h)
                cv2.rectangle(canvas, (px0, py0), (px1, py1), (80, 190, 120), 1, cv2.LINE_AA)
                cv2.putText(canvas, "HAND ZONE (R: toggle)", (px0 + 6, py0 + 16),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.40, (80, 220, 120), 1, cv2.LINE_AA)
            if self.detector._last_contour is not None:
                cnt = self.detector._last_contour.copy()
                if mirror:
                    cnt[:, 0, 0] = (w - 1) - cnt[:, 0, 0]
                cv2.drawContours(canvas, [cnt], -1, (90, 180, 90), 1, cv2.LINE_AA)
            if self.detector._last_palm is not None:
                pcx, pcy, pr = self.detector._last_palm
                if mirror:
                    pcx = (w - 1) - pcx
                cv2.circle(canvas, (pcx, pcy), max(4, int(pr)), (60, 210, 210), 1, cv2.LINE_AA)

        # Skeleton first, then finger-group colors, tips, and wrist 3D axes at landmark 0.
        if observation is not None:
            pts = [
                (int((1.0 - lm.x if mirror else lm.x) * w), int(lm.y * h))
                for lm in observation.landmarks
            ]
            for a, b in HAND_CONNECTIONS:
                if a < len(pts) and b < len(pts):
                    cv2.line(canvas, pts[a], pts[b], (235, 235, 235), 2, cv2.LINE_AA)
            group_of = {i: "thumb" for i in range(1, 5)}
            for name, start in (("index", 5), ("middle", 9), ("ring", 13), ("little", 17)):
                for i in range(start, start + 4):
                    group_of[i] = name
            for i, (x, y) in enumerate(pts):
                color = FINGER_COLORS.get(group_of.get(i, ""), (230, 230, 230))
                is_tip = i in FINGER_TIPS.values()
                radius = 7 if is_tip else 4
                cv2.circle(canvas, (x, y), radius, color, -1, cv2.LINE_AA)
                cv2.circle(canvas, (x, y), radius + 1, (20, 20, 20), 1, cv2.LINE_AA)

            # Highlight fingertips with outer ring + short label (T, I, M, R, L).
            tip_tags = ((4, "T", "thumb"), (8, "I", "index"), (12, "M", "middle"), (16, "R", "ring"), (20, "L", "little"))
            for tip_idx, tag, fname in tip_tags:
                if tip_idx < len(pts):
                    tx, ty = pts[tip_idx]
                    tcol = FINGER_COLORS[fname]
                    cv2.circle(canvas, (tx, ty), 10, tcol, 1, cv2.LINE_AA)
                    cv2.putText(canvas, tag, (tx + 9, ty - 6), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (0, 0, 0), 3, cv2.LINE_AA)
                    cv2.putText(canvas, tag, (tx + 9, ty - 6), cv2.FONT_HERSHEY_SIMPLEX, 0.42, tcol, 1, cv2.LINE_AA)

            # Draw pointing reticle and ray when index finger is pointing.
            if flexions is not None and len(flexions) == 5 and len(pts) >= 9:
                idx_open = float(flexions[1]) < 0.35
                others_closed = float(flexions[2]) > 0.45 and float(flexions[3]) > 0.45 and float(flexions[4]) > 0.45
                if idx_open and others_closed:
                    bx, by = pts[5]
                    tx, ty = pts[8]
                    vx, vy = tx - bx, ty - by
                    norm = max(1.0, math.hypot(vx, vy))
                    rx = int(tx + (vx / norm) * 42)
                    ry = int(ty + (vy / norm) * 42)
                    cv2.arrowedLine(canvas, (tx, ty), (rx, ry), (80, 240, 80), 2, cv2.LINE_AA, tipLength=0.3)
                    cv2.circle(canvas, (tx, ty), 14, (80, 240, 80), 2, cv2.LINE_AA)
                    cv2.putText(canvas, "POINTING", (tx + 14, ty + 14), cv2.FONT_HERSHEY_SIMPLEX, 0.48, (0, 0, 0), 3, cv2.LINE_AA)
                    cv2.putText(canvas, "POINTING", (tx + 14, ty + 14), cv2.FONT_HERSHEY_SIMPLEX, 0.48, (80, 240, 80), 1, cv2.LINE_AA)

            # Draw local 3D wrist axes (X=red, Y=green, Z=blue) at landmark 0.
            if wrist_frame is not None and wrist_frame.valid and pts:
                wx, wy = pts[0]
                axis_len = max(28, int(min(w, h) * 0.11))
                x_sign = -1.0 if mirror else 1.0
                axes = (
                    ("X", wrist_frame.x_axis, (60, 60, 240)),
                    ("Y", wrist_frame.y_axis, (60, 220, 80)),
                    ("Z", wrist_frame.z_axis, (240, 150, 50)),
                )
                for label, vec, color in axes:
                    ex = int(wx + x_sign * float(vec[0]) * axis_len)
                    ey = int(wy + float(vec[1]) * axis_len)
                    cv2.arrowedLine(canvas, (wx, wy), (ex, ey), color, 2, cv2.LINE_AA, tipLength=0.22)
                    cv2.putText(canvas, label, (ex + 3, ey - 3), cv2.FONT_HERSHEY_SIMPLEX, 0.38, color, 1, cv2.LINE_AA)

        # Header status lines.
        y = 46 if simulated else 24
        for line in status_lines:
            cv2.putText(canvas, line, (10, y), cv2.FONT_HERSHEY_SIMPLEX, 0.50, (0, 0, 0), 3, cv2.LINE_AA)
            cv2.putText(canvas, line, (10, y), cv2.FONT_HERSHEY_SIMPLEX, 0.50, (245, 245, 245), 1, cv2.LINE_AA)
            y += 20

        # Wrist pitch/roll/yaw + occlusion readout.
        if wrist_frame is not None and wrist_frame.valid:
            wrist_text = (
                f"Wrist P:{wrist_frame.pitch_deg:+5.1f} R:{wrist_frame.roll_deg:+5.1f} "
                f"Y:{wrist_frame.yaw_deg:+5.1f} deg  scale:{wrist_frame.palm_scale:.3f}"
            )
            if wrist_frame.occluded:
                wrist_text += f"  [HOLD: {wrist_frame.reason}]"
            w_color = (70, 170, 255) if wrist_frame.occluded else (220, 255, 220)
            cv2.putText(canvas, wrist_text, (10, y), cv2.FONT_HERSHEY_SIMPLEX, 0.44, (0, 0, 0), 3, cv2.LINE_AA)
            cv2.putText(canvas, wrist_text, (10, y), cv2.FONT_HERSHEY_SIMPLEX, 0.44, w_color, 1, cv2.LINE_AA)

        # Per-finger raw flexion bars (human hand order).
        if flexions is not None:
            base_y = h - 18
            for i, name in enumerate(FINGER_NAMES):
                x0 = 12 + i * 112
                cv2.putText(canvas, f"{name}:{float(flexions[i]):.2f}", (x0, base_y - 8),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.42, (240, 240, 240), 1, cv2.LINE_AA)
                cv2.rectangle(canvas, (x0, base_y), (x0 + 96, base_y + 6), (70, 70, 70), -1)
                fill = int(96 * float(np.clip(flexions[i], 0.0, 1.0)))
                cv2.rectangle(canvas, (x0, base_y), (x0 + fill, base_y + 6),
                              FINGER_COLORS[name], -1)
        return canvas
