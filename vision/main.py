#!/usr/bin/env python3
"""Real-time human hand 3D tracking -> five-finger robotic hand commands.

Controls (preview window focused):
    SPACE  start/stop tracking (start switches this app to camera commands)
    C      start two-step visual calibration (open hand, then closed hand)
    E      emergency stop
    Q/ESC  quit

Example headless smoke test without a camera:
    python main.py --source synthetic --start-tracking --max-frames 90 --no-display
"""

from __future__ import annotations

import argparse
import sys
import time
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence

import cv2
import numpy as np
import yaml

# Allow "python vision/main.py" from the repository root as well as running
# from inside vision/.
SCRIPT_DIR = Path(__file__).resolve().parent
if str(SCRIPT_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPT_DIR))

from calibration import CalibrationParams, CalibrationSession, default_params  # noqa: E402
from communication import VisionLink, make_link  # noqa: E402
from finger_angle import (  # noqa: E402
    DEFAULT_THUMB_OPPOSITION_WEIGHT,
    FINGER_NAMES,
    WristFrame,
    calculate_joint_angles,
    compute_wrist_frame,
    finger_flexions,
    synthetic_hand_3d,
)
from hand_tracker import (  # noqa: E402
    BlankFrameSource,
    HandObservation,
    HandTracker,
    MediaPipeHandDetector,
    OpenCVFrameSource,
    OpenCVHandDetector,
    SyntheticHandDetector,
    ensure_model,
)
from motion_mapper import MotionMapper, RobotFingerSpec  # noqa: E402


def load_yaml(path: Path) -> Dict[str, Any]:
    with path.open("r", encoding="utf-8") as handle:
        data = yaml.safe_load(handle)
    if not isinstance(data, dict):
        raise ValueError(f"{path} did not contain a YAML mapping")
    return data


def load_robot_fingers(path: Path) -> List[RobotFingerSpec]:
    data = load_yaml(path)
    fingers = []
    for item in sorted(data["fingers"], key=lambda f: int(f["id"])):
        fingers.append(
            RobotFingerSpec(
                id=int(item["id"]),
                name=str(item["name"]),
                open_angle=float(item["open_angle"]),
                closed_angle=float(item["closed_angle"]),
                min_angle=float(item["min_angle"]),
                max_angle=float(item["max_angle"]),
            )
        )
    if len(fingers) != 5:
        raise ValueError("shared/finger_config.yaml must define exactly five fingers")
    fingers.sort(key=lambda f: f.id)
    return fingers


def draw_robot_bars(
    frame: np.ndarray,
    fingers: Sequence[RobotFingerSpec],
    positions: Sequence[float],
    normalized: Optional[Sequence[float]],
    linked: bool,
    top_offset: int = 0,
) -> None:
    """Vertical target indicator for the five robot fingers (top-right)."""
    h, w = frame.shape[:2]
    x_right = w - 132
    y0 = 70 + top_offset
    cv2.rectangle(frame, (x_right - 12, y0 - 28), (w - 8, y0 + 5 * 56 + 8), (25, 25, 25), -1)
    title = "ROBOT TARGETS" if linked else "ROBOT (offline)"
    cv2.putText(frame, title, (x_right - 4, y0 - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.4,
                (230, 230, 230), 1, cv2.LINE_AA)
    for i, spec in enumerate(fingers):
        y = y0 + i * 56
        frac = float(normalized[i]) if normalized is not None and i < len(normalized) else None
        angle = float(positions[i]) if positions is not None and i < len(positions) else None
        label = f"{spec.id} {spec.name[:7]}"
        cv2.putText(frame, label, (x_right - 4, y + 10), cv2.FONT_HERSHEY_SIMPLEX, 0.38,
                    (235, 235, 235), 1, cv2.LINE_AA)
        if angle is not None and frac is not None:
            cv2.putText(frame, f"{angle:5.1f} deg", (x_right - 2, y + 46),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.35, (180, 220, 255), 1, cv2.LINE_AA)
            bar_x = x_right - 4
            bar_w = 8
            cv2.rectangle(frame, (bar_x, y + 15), (bar_x + bar_w, y + 38), (70, 70, 70), -1)
            fill = int(23 * max(0.0, min(1.0, frac)))
            cv2.rectangle(frame, (bar_x, y + 38 - fill), (bar_x + bar_w, y + 38), (80, 200, 255), -1)
        else:
            cv2.putText(frame, "--", (x_right - 2, y + 46), cv2.FONT_HERSHEY_SIMPLEX, 0.35,
                        (140, 140, 140), 1, cv2.LINE_AA)


class VisionApp:
    def __init__(self, args: argparse.Namespace) -> None:
        self.args = args
        self.config_path = Path(args.config).resolve()
        self.base_dir = self.config_path.parent
        self.config = load_yaml(self.config_path)
        self.synthetic = False

        tracking_cfg = self.config.get("tracking", {})
        mapping_cfg = self.config.get("mapping", {})
        calibration_cfg = self.config.get("calibration", {})
        camera_cfg = self.config.get("camera", {})

        robot_path = (self.base_dir / str(mapping_cfg.get("robot_config", "../shared/finger_config.yaml"))).resolve()
        self.robot_fingers = load_robot_fingers(robot_path)

        self.calibration_path = (self.base_dir / str(calibration_cfg.get("file", "calibration.json"))).resolve()
        self.calibration_source = "default"
        try:
            if self.calibration_path.exists():
                self.calibration = CalibrationParams.load(self.calibration_path)
                self.calibration_source = "file"
            else:
                self.calibration = default_params(calibration_cfg)
        except Exception as exc:
            print(f"[vision] could not load {self.calibration_path}: {exc}; using config defaults")
            self.calibration = default_params(calibration_cfg)

        self.session = CalibrationSession(
            samples_per_pose=int(calibration_cfg.get("samples", 20)),
            min_span=float(calibration_cfg.get("min_span", 0.15)),
        )

        self.mapper = MotionMapper(
            calibration=self.calibration,
            robot_fingers=self.robot_fingers,
            human_to_servo=mapping_cfg.get("human_to_servo", [1, 2, 3, 4, 5]),
            invert=mapping_cfg.get("invert", [False, False, False, False, False]),
            sensitivity=float(tracking_cfg.get("sensitivity", 1.0)),
            deadband=float(tracking_cfg.get("deadband", 0.02)),
            smoothing_alpha=float(tracking_cfg.get("smoothing_alpha", 0.35)),
            max_rate_deg_s=float(tracking_cfg.get("max_rate_deg_s", 170.0)),
            loss_timeout_s=float(tracking_cfg.get("loss_timeout_s", 0.15)),
            recovery_frames=int(tracking_cfg.get("recovery_frames", 5)),
            safe_behavior=str(tracking_cfg.get("safe_behavior", "hold")),
        )

        self.command_period = 1.0 / max(1.0, float(tracking_cfg.get("command_rate_hz", 30)))
        self.min_confidence = float(tracking_cfg.get("min_confidence", 0.5))
        self.use_world_landmarks = bool(tracking_cfg.get("use_world_landmarks", True))
        self.thumb_opposition_weight = float(
            tracking_cfg.get("thumb_opposition_weight", DEFAULT_THUMB_OPPOSITION_WEIGHT)
        )
        self.max_wrist_tilt_deg = float(tracking_cfg.get("max_wrist_tilt_deg", 65.0))
        self.min_palm_facing = float(tracking_cfg.get("min_palm_facing", 0.35))
        self.min_palm_scale = float(tracking_cfg.get("min_palm_scale", 0.025))
        self.min_landmark_visibility = float(tracking_cfg.get("min_landmark_visibility", 0.40))
        self.opencv_fallback = bool(tracking_cfg.get("opencv_fallback", True))
        self.opencv_use_roi = bool(tracking_cfg.get("opencv_use_roi", True))
        self.opencv_min_area = int(tracking_cfg.get("opencv_min_area", 2200))
        self.detector_kind = "synthetic"

        self.only_in_camera_mode = (
            bool(camera_cfg.get("only_in_camera_mode", tracking_cfg.get("only_in_camera_mode", True)))
            and not bool(getattr(args, "always_on", False))
        )
        self.show_preview = bool(tracking_cfg.get("show_preview", True)) and not args.no_display
        self.mirror_preview = bool(camera_cfg.get("mirror_preview", False))
        self.window_name = str(tracking_cfg.get("window_name", "Robotic Hand - Vision Control"))

        # Source selection: CLI overrides config. Default "pc" selects the PC's
        # built-in webcam instead of external cameras. "synthetic" enables the
        # no-camera 3D simulation path and is clearly labelled in the preview.
        cam_width = int(camera_cfg.get("width", 640))
        cam_height = int(camera_cfg.get("height", 480))
        prefer_builtin = bool(camera_cfg.get("prefer_builtin", True))
        exclude_external = bool(camera_cfg.get("exclude_external", True))
        cam_backend = str(camera_cfg.get("backend", "auto"))

        source_setting: Any = args.source if args.source is not None else camera_cfg.get("source", "pc")
        if isinstance(source_setting, str):
            stripped = source_setting.strip()
            if stripped.lower() == "synthetic":
                self.synthetic = True
                self.source = BlankFrameSource(cam_width, cam_height)
                self.detector = SyntheticHandDetector(period_s=3.0, animate_wrist=True)
                self.source_label = "simulation:synthetic"
            else:
                if stripped.isdigit():
                    stripped_val: Any = int(stripped)
                else:
                    stripped_val = stripped
                self.source = OpenCVFrameSource(
                    stripped_val,
                    cam_width,
                    cam_height,
                    prefer_builtin=prefer_builtin,
                    exclude_external=exclude_external,
                    backend=cam_backend,
                )
                self.detector = None
                self.source_label = str(source_setting)
        else:
            self.source = OpenCVFrameSource(
                source_setting,
                cam_width,
                cam_height,
                prefer_builtin=prefer_builtin,
                exclude_external=exclude_external,
                backend=cam_backend,
            )
            self.detector = None
            self.source_label = f"camera:{source_setting}"

        # In synthetic mode, align default calibration with the 3D synthetic
        # generator unless a saved calibration file exists.
        if self.synthetic and self.calibration_source == "default":
            _, world_open = synthetic_hand_3d(0.0)
            _, world_closed = synthetic_hand_3d(1.0)
            self.calibration = CalibrationParams(
                open_raw=finger_flexions(
                    world_open,
                    thumb_opposition_weight=self.thumb_opposition_weight,
                ),
                closed_raw=finger_flexions(
                    world_closed,
                    thumb_opposition_weight=self.thumb_opposition_weight,
                ),
                min_span=float(calibration_cfg.get("min_span", 0.15)),
            )
            self.calibration_source = "synthetic"
            self.mapper.calibration = self.calibration

        self.tracker: Optional[HandTracker] = None
        self.link: Optional[VisionLink] = None
        self.link_mode = args.transport or str(self.config.get("transport", {}).get("mode", "backend"))

        self.tracking_enabled = bool(args.start_tracking)
        self.running = True
        self._source_open = False
        self._preview_open = False
        self._last_standby_reason = ""
        self._last_standby_log = 0.0
        self._last_open_fail_log = 0.0
        self.status_message = "Press SPACE to start tracking, C to calibrate, E for emergency stop"
        self.status_until = time.monotonic() + 5.0
        self.last_frame_time = time.monotonic()
        self.last_command_time = 0.0
        self.last_heartbeat_time = 0.0
        self.last_preview_time = 0.0
        self.last_stdout_time = 0.0
        self.last_result = None
        self.calibration_banner = ""

    def set_status(self, message: str, seconds: float = 2.5) -> None:
        self.status_message = message
        self.status_until = time.monotonic() + seconds

    def setup(self) -> bool:
        tracking_cfg = self.config.get("tracking", {})
        calibration_cfg = self.config.get("calibration", {})
        if not self.synthetic:
            model_path = (self.base_dir / str(tracking_cfg.get("model_path", "models/hand_landmarker.task"))).resolve()
            model_url = str(tracking_cfg.get("model_url", ""))
            try:
                ensure_model(model_path, model_url)
                self.detector = MediaPipeHandDetector(
                    model_path=model_path,
                    max_hands=int(tracking_cfg.get("max_hands", 2)),
                    min_detection_confidence=float(tracking_cfg.get("min_hand_detection_confidence", 0.55)),
                    min_presence_confidence=float(tracking_cfg.get("min_hand_presence_confidence", 0.55)),
                    min_tracking_confidence=float(tracking_cfg.get("min_tracking_confidence", 0.50)),
                )
                self.detector_kind = "mediapipe"
            except Exception as exc:
                if not self.opencv_fallback:
                    print(f"[vision] detector error: {exc}")
                    return False
                print(f"[vision] MediaPipe unavailable ({exc}); using pure-OpenCV contour fallback detector")
                handed = str(tracking_cfg.get("handedness", "Right"))
                self.detector = OpenCVHandDetector(
                    handedness=handed if handed in ("Left", "Right") else "Right",
                    min_area=self.opencv_min_area,
                    use_roi=self.opencv_use_roi,
                )
                self.detector_kind = "opencv-fallback"
                if self.calibration_source == "default":
                    _, world_open = synthetic_hand_3d(0.0)
                    _, world_closed = synthetic_hand_3d(1.0)
                    self.calibration = CalibrationParams(
                        open_raw=finger_flexions(
                            world_open,
                            thumb_opposition_weight=self.thumb_opposition_weight,
                        ),
                        closed_raw=finger_flexions(
                            world_closed,
                            thumb_opposition_weight=self.thumb_opposition_weight,
                        ),
                        min_span=float(calibration_cfg.get("min_span", 0.15)),
                    )
                    self.calibration_source = "opencv-default"
                    self.mapper.calibration = self.calibration

        self.tracker = HandTracker(
            detector=self.detector,
            handedness=str(tracking_cfg.get("handedness", "any")),
            min_confidence=self.min_confidence,
        )

        transport_cfg = dict(self.config.get("transport", {}))
        transport_cfg["mode"] = self.link_mode
        if getattr(self.args, "backend_url", None):
            transport_cfg["backend_url"] = self.args.backend_url
        if getattr(self.args, "managed", False):
            transport_cfg["managed"] = True
        try:
            self.link = make_link(transport_cfg, simulated=self.synthetic)
            self.link.start()
        except Exception as exc:
            print(f"[vision] could not start link: {exc}")
            return False

        self.last_heartbeat_time = 0.0
        if not self.only_in_camera_mode:
            if not self._open_camera():
                print(f"[vision] could not open frame source: {self.source.describe()}")
                return False
            print(f"[vision] source={self.source_label} detector={self.detector_kind} calibration={self.calibration_source} mapping="
                  f"{self.robot_fingers[0].name}..{self.robot_fingers[-1].name} simulated={self.synthetic} (always-on)")
        else:
            print(f"[vision] standby detector={self.detector_kind} calibration={self.calibration_source} "
                  f"simulated={self.synthetic} (camera will open only in CAMERA mode)")

        if self.tracking_enabled:
            self.mapper.reset()
        return True

    def _camera_allowed(self) -> tuple[bool, str]:
        fw_connected = bool(self.link is not None and self.link.connected)
        fw_mode = self.link.telemetry().get("mode") if self.link is not None else None
        if not self.only_in_camera_mode:
            return True, "always-on"
        if self.synthetic and not fw_connected:
            return True, "synthetic standalone"
        if not fw_connected:
            return False, "waiting for controller link"
        if fw_mode != "CAMERA":
            return False, f"mode={fw_mode or '--'}"
        return True, "CAMERA"

    def _open_camera(self) -> bool:
        if self._source_open:
            return True
        if not self.source.open():
            now = time.monotonic()
            if now - self._last_open_fail_log >= 3.0:
                self._last_open_fail_log = now
                print(f"[vision] could not open frame source: {self.source.describe()}")
            return False
        self._source_open = True
        self.source_label = self.source.describe()
        self.mapper.reset()
        self.last_frame_time = time.monotonic()
        self.last_command_time = 0.0
        self.last_preview_time = 0.0
        self.last_result = None
        print(f"[vision] camera ON ({self.source_label}, detector={self.detector_kind})")
        return True

    def _close_camera(self, reason: str) -> None:
        was_open = self._source_open
        if self._source_open:
            self.mapper.reset()
            if self.session.stage in ("open", "closed"):
                self.session.stage = "idle"
            self.last_result = None
            try:
                self.source.close()
            except Exception:
                pass
            self._source_open = False
        if self._preview_open:
            try:
                cv2.destroyWindow(self.window_name)
            except Exception:
                try:
                    cv2.destroyAllWindows()
                except Exception:
                    pass
            self._preview_open = False
        if was_open:
            print(f"[vision] camera OFF ({reason})")

    def _pump_heartbeat(self, now_mono: float) -> Optional[Dict[str, Any]]:
        assert self.link is not None
        if not self.link.connected:
            self.last_heartbeat_time = 0.0
        elif self.last_heartbeat_time == 0.0 or now_mono - self.last_heartbeat_time >= self.link.heartbeat_s:
            self.link.send_heartbeat()
            self.last_heartbeat_time = now_mono

        err = self.link.pop_new_error()
        if err is not None:
            if err.get("code") == "WRONG_MODE":
                # Mode likely changed away from CAMERA; refresh mode immediately.
                self.last_heartbeat_time = 0.0
            else:
                self.set_status(f"Link error: {err.get('code')} {err.get('message')}", 3.0)
                print(f"[vision] link error: {err.get('code')}: {err.get('message')}")
        return err

    def toggle_tracking(self) -> None:
        self.tracking_enabled = not self.tracking_enabled
        if self.tracking_enabled:
            if self.session.stage in ("open", "closed"):
                self.session.stage = "idle"
            self.mapper.reset()
            self.last_command_time = 0.0
            self.set_status("Tracking ON - human hand now commands the robot")
            print("[vision] tracking ON")
        else:
            self.mapper.reset()
            if self.link is not None:
                self.link.send_stop("tracking stopped by operator")
            self.set_status("Tracking OFF - STOP sent")
            print("[vision] tracking OFF")

    def start_calibration(self) -> None:
        self.tracking_enabled = False
        self.mapper.reset()
        if self.link is not None:
            self.link.send_stop("calibration started")
        self.session.begin()
        self.calibration_banner = ""
        self.set_status("Calibration started: open hand, then closed hand", 4.0)
        print("[vision] calibration started (open hand, then closed hand)")

    def emergency_stop(self) -> None:
        self.tracking_enabled = False
        self.mapper.reset()
        if self.link is not None:
            self.link.send_emergency_stop("vision application emergency stop")
        self.set_status("EMERGENCY STOP sent", 4.0)
        print("[vision] EMERGENCY STOP sent")

    def process_calibration(self, raw: Optional[np.ndarray]) -> None:
        if self.session.stage not in ("open", "closed"):
            if self.session.stage == "done":
                params = self.session.params
                if params is not None:
                    self.calibration = params
                    self.mapper.calibration = params
                    try:
                        params.save(self.calibration_path)
                        self.calibration_source = "file"
                        print(f"[vision] calibration saved to {self.calibration_path}")
                    except Exception as exc:
                        print(f"[vision] calibration save failed: {exc}")
                    self.calibration_banner = "Calibration complete and saved"
                    self.set_status("Calibration complete", 4.0)
                    self.session.stage = "idle"
            return
        if raw is None:
            return
        stage = self.session.add_sample(raw)
        if stage == "done":
            self.process_calibration(None)
        elif stage == "idle" and self.session.last_error:
            self.set_status("Calibration failed: " + self.session.last_error, 5.0)
            print("[vision] calibration failed:", self.session.last_error)
            self.session.last_error = ""

    def step(self) -> bool:
        """Process one frame. Returns False when the loop should exit."""
        assert self.tracker is not None and self.link is not None and self.detector is not None
        now_mono = time.monotonic()
        self._pump_heartbeat(now_mono)

        allowed, reason = self._camera_allowed()
        if not allowed:
            self._close_camera(reason)
            if reason != self._last_standby_reason or now_mono - self._last_standby_log >= 5.0:
                self._last_standby_reason = reason
                self._last_standby_log = now_mono
                print(f"[vision] standby ({reason}, camera=OFF)")
            time.sleep(0.05)
            return True

        self._last_standby_reason = ""
        if not self._open_camera():
            time.sleep(0.25)
            return True

        frame = self.source.read()
        if frame is None:
            self.set_status("Camera frame read failed")
            return True

        now_mono = time.monotonic()
        dt = max(1.0e-4, now_mono - self.last_frame_time)
        self.last_frame_time = now_mono
        timestamp_ms = int(now_mono * 1000.0)

        # Mirror webcam input before detection so MediaPipe receives selfie view
        # (matching its Left/Right classifier training orientation).
        mirror = self.mirror_preview and not self.synthetic
        proc_frame = cv2.flip(frame, 1) if mirror else frame

        observation: Optional[HandObservation] = self.tracker.detect(proc_frame, timestamp_ms)
        raw: Optional[np.ndarray] = None
        calib_human: Optional[np.ndarray] = None
        joint_angles: Optional[Dict[str, Dict[str, float]]] = None
        wrist_frame: Optional[WristFrame] = None

        if observation is not None:
            geom_lms = observation.geometry_landmarks if self.use_world_landmarks else observation.landmarks
            geom_mirrored = mirror and not isinstance(self.detector, OpenCVHandDetector)
            wrist_frame = compute_wrist_frame(
                geom_lms,
                handedness=observation.handedness,
                max_tilt_deg=self.max_wrist_tilt_deg,
                min_palm_facing=self.min_palm_facing,
                min_palm_scale=self.min_palm_scale,
                min_landmark_visibility=self.min_landmark_visibility,
                mirrored=geom_mirrored,
            )
            joint_angles = calculate_joint_angles(
                geom_lms,
                handedness=observation.handedness,
                thumb_opposition_weight=self.thumb_opposition_weight,
                wrist_frame=wrist_frame,
            )
            raw = np.asarray([joint_angles[name]["flexion"] for name in FINGER_NAMES], dtype=float)
            calib_human = self.calibration.normalize(raw)

        self.process_calibration(None if (wrist_frame is not None and wrist_frame.occluded) else raw)

        # Calibration pauses command output; otherwise tracking drives the mapper.
        if self.tracking_enabled and self.session.stage == "idle":
            if observation is not None and wrist_frame is not None:
                confidence = min(observation.confidence, wrist_frame.confidence)
                hold_occluded = wrist_frame.occluded
            else:
                confidence = 0.0
                hold_occluded = False

            result = self.mapper.update(
                raw,
                dt,
                confidence=confidence,
                min_confidence=self.min_confidence,
                hold=hold_occluded,
            )
            self.last_result = result
            if result.stop_issued:
                self.link.send_stop("hand tracking lost")
                self.set_status("Hand lost - STOP sent (safe stop behavior)")
                print("[vision] hand lost -> STOP sent")
            elif result.positions is not None and now_mono - self.last_command_time >= self.command_period:
                self.link.send_positions(result.positions, confidence)
                self.last_command_time = now_mono
            if result.just_lost and not result.stop_issued:
                self.set_status("Hand lost / occluded - holding last safe position")
                print("[vision] hand lost/occluded -> holding last safe position")
            if result.just_recovered:
                self.set_status("Hand tracking recovered")
                print("[vision] hand tracking recovered")

        # ----- overlay -----------------------------------------------------
        now_for_status = time.monotonic()
        telemetry = self.link.telemetry()
        fw_mode = telemetry.get("mode", "--")
        fw_connected = self.link.connected

        status_lines: List[str] = []
        if not self.synthetic:
            status_lines.append(f"Source: {self.source_label} [{self.detector_kind}]")
        status_lines.append(
            f"Link[{self.link_mode}]: {'CONNECTED' if fw_connected else 'reconnecting'}  FW mode: {fw_mode}"
        )
        conf_text = f"{observation.confidence:.2f}" if observation is not None else "0.00"
        hand_text = observation.handedness if observation is not None else "--"
        geom_tag = "3D" if (observation is not None and observation.world_landmarks and self.use_world_landmarks) else "2D"
        status_lines.append(
            f"Tracking: {'ON' if self.tracking_enabled else 'OFF'}  conf: {conf_text}  "
            f"hand: {hand_text} ({geom_tag})  calib: {self.calibration_source}"
        )

        if self.session.stage in ("open", "closed"):
            self.calibration_banner = self.session.instruction()
            status_lines.append(
                f"CALIBRATION {self.session.stage.upper()} "
                f"({int(self.session.progress() * 100)}%) - hold pose"
            )
        elif now_for_status < self.status_until:
            status_lines.append(self.status_message)
        elif self.calibration_banner:
            status_lines.append(self.calibration_banner)
        else:
            status_lines.append(self.session.instruction())

        display_flex = calib_human if calib_human is not None else raw
        annotated = self.tracker.draw_overlay(
            proc_frame,
            observation,
            flexions=display_flex,
            status_lines=status_lines,
            wrist_frame=wrist_frame,
            simulated=self.synthetic,
            mirror=False,
        )

        # Compact per-finger joint angle readout (degrees + thumb opposition).
        if joint_angles is not None:
            y_ang = 152 if self.synthetic else 130
            for idx, name in enumerate(FINGER_NAMES):
                row = joint_angles[name]
                extra = f" opp {row['opposition']:.2f}" if "opposition" in row else ""
                text = (
                    f"{name[:1].upper()}: base {row['base_deg']:3.0f}  mid {row['middle_deg']:3.0f}  "
                    f"tip {row['tip_deg']:3.0f}  flex {row['flexion']:.2f}{extra}"
                )
                cv2.putText(annotated, text, (10, y_ang + idx * 17), cv2.FONT_HERSHEY_SIMPLEX, 0.37,
                            (0, 0, 0), 3, cv2.LINE_AA)
                cv2.putText(annotated, text, (10, y_ang + idx * 17), cv2.FONT_HERSHEY_SIMPLEX, 0.37,
                            (235, 235, 235), 1, cv2.LINE_AA)

        # Bottom guidance line.
        if isinstance(self.detector, OpenCVHandDetector):
            guide = "SPACE track | C calib | R ROI | B bg | E e-stop | Q quit"
        else:
            guide = "SPACE start/stop | C calibrate | E e-stop | Q quit"
        cv2.putText(annotated, guide, (10, annotated.shape[0] - 38), cv2.FONT_HERSHEY_SIMPLEX, 0.45,
                    (0, 0, 0), 3, cv2.LINE_AA)
        cv2.putText(annotated, guide, (10, annotated.shape[0] - 38), cv2.FONT_HERSHEY_SIMPLEX, 0.45,
                    (255, 255, 255), 1, cv2.LINE_AA)

        target_positions = (
            self.last_result.positions if self.last_result is not None and self.last_result.positions is not None
            else (self.mapper.last_positions if self.tracking_enabled else None)
        )
        target_norm = self.last_result.normalized if self.last_result is not None else None
        draw_robot_bars(
            annotated,
            self.robot_fingers,
            target_positions or [],
            target_norm,
            fw_connected,
            top_offset=20 if self.synthetic else 0,
        )

        # Stream annotated CV frame + fingertip/pointing metadata to backend GUI at ~15 Hz.
        if self.link.connected and now_mono - self.last_preview_time >= (1.0 / 15.0):
            self.last_preview_time = now_mono
            h_ann, w_ann = annotated.shape[:2]
            if w_ann > 640:
                stream_img = cv2.resize(annotated, (640, int(round(h_ann * (640.0 / w_ann)))), interpolation=cv2.INTER_AREA)
            else:
                stream_img = annotated
            ok_jpg, enc = cv2.imencode(".jpg", stream_img, [int(cv2.IMWRITE_JPEG_QUALITY), 72])
            if ok_jpg:
                pose = "NO_HAND"
                tips = []
                if observation is not None and display_flex is not None:
                    idx_open = float(display_flex[1]) < 0.30
                    others_closed = (
                        float(display_flex[2]) > 0.50
                        and float(display_flex[3]) > 0.50
                        and float(display_flex[4]) > 0.50
                    )
                    if idx_open and others_closed:
                        pose = "POINTING"
                    elif all(float(v) < 0.25 for v in display_flex):
                        pose = "OPEN"
                    elif all(float(v) > 0.65 for v in display_flex):
                        pose = "FIST"
                    else:
                        pose = "ACTIVE"
                    for tidx in (4, 8, 12, 16, 20):
                        if tidx < len(observation.landmarks):
                            lm = observation.landmarks[tidx]
                            tips.append([round(lm.x, 3), round(lm.y, 3)])
                meta = {
                    "detector": self.detector_kind,
                    "hand": observation is not None,
                    "handedness": observation.handedness if observation is not None else "--",
                    "confidence": round(float(observation.confidence), 2) if observation is not None else 0.0,
                    "tracking": self.tracking_enabled,
                    "pose": pose,
                    "occluded": bool(wrist_frame is not None and wrist_frame.occluded),
                    "wrist": {
                        "pitch": round(wrist_frame.pitch_deg, 1),
                        "roll": round(wrist_frame.roll_deg, 1),
                        "yaw": round(wrist_frame.yaw_deg, 1),
                    } if wrist_frame is not None and wrist_frame.valid else None,
                    "flexions": [round(float(v), 3) for v in display_flex] if display_flex is not None else None,
                    "tips": tips,
                    "simulated": self.synthetic,
                }
                self.link.send_preview_frame(enc.tobytes(), meta)

        if self.show_preview:
            try:
                cv2.imshow(self.window_name, annotated)
                self._preview_open = True
                key = cv2.waitKey(1) & 0xFF
            except cv2.error as exc:
                print(f"[vision] preview disabled (OpenCV GUI error: {exc})")
                self.show_preview = False
                self._preview_open = False
                key = 255
        else:
            key = 255

        if key in (ord("q"), ord("Q"), 27):
            self.running = False
        elif key == ord(" "):
            self.toggle_tracking()
        elif key in (ord("c"), ord("C")):
            self.start_calibration()
        elif key in (ord("e"), ord("E")):
            self.emergency_stop()
        elif key in (ord("r"), ord("R")) and isinstance(self.detector, OpenCVHandDetector):
            use_roi = self.detector.toggle_roi()
            self.set_status(f"Hand zone ROI: {'ON' if use_roi else 'FULL FRAME'}")
        elif key in (ord("b"), ord("B")) and isinstance(self.detector, OpenCVHandDetector):
            if self.detector.has_background:
                self.detector.clear_background()
                self.set_status("Background mask cleared")
            else:
                self.detector.capture_background(proc_frame)
                self.set_status("Background captured (hold hand inside zone)")

        # One-line stdout status at 2 Hz for headless use and logs.
        if now_mono - self.last_stdout_time >= 0.5:
            self.last_stdout_time = now_mono
            pos_text = "none"
            if self.last_result is not None and self.last_result.positions is not None:
                pos_text = "[" + ", ".join(f"{p:.1f}" for p in self.last_result.positions) + "]"
            wrist_info = ""
            if wrist_frame is not None and wrist_frame.valid:
                wrist_info = (
                    f" wrist=({wrist_frame.pitch_deg:+.0f},{wrist_frame.roll_deg:+.0f},"
                    f"{wrist_frame.yaw_deg:+.0f}) occ={wrist_frame.occluded}"
                )
            print(
                f"[vision] sim={self.synthetic} link={'up' if fw_connected else 'down'} mode={fw_mode} "
                f"tracking={'ON' if self.tracking_enabled else 'OFF'} hand={'yes' if observation else 'no'}"
                f"{wrist_info} targets={pos_text}"
            )
        return True

    def run(self) -> int:
        if not self.setup():
            self.shutdown()
            return 2

        print("[vision] controls: SPACE=start/stop tracking, C=calibrate, E=e-stop, Q=quit")
        frames = 0
        start = time.monotonic()
        max_frames = int(self.args.max_frames or 0)
        max_seconds = float(self.args.max_seconds or 0)

        try:
            while self.running:
                frame_start = time.monotonic()
                self.step()
                frames += 1
                if max_frames and frames >= max_frames:
                    break
                if max_seconds and time.monotonic() - start >= max_seconds:
                    break
                # Synthetic/headless runs are paced to ~30 fps so calibration and
                # filtering see realistic frame spacing without a camera block.
                if self.synthetic:
                    remaining = (1.0 / 30.0) - (time.monotonic() - frame_start)
                    if remaining > 0:
                        time.sleep(remaining)
        except KeyboardInterrupt:
            print("\n[vision] interrupted")
        finally:
            self.shutdown()
        return 0

    def shutdown(self) -> None:
        if self.link is not None:
            try:
                if self.tracking_enabled and self._source_open:
                    self.link.send_stop("vision application closing")
            except Exception:
                pass
            self.link.stop()
        if self.source is not None:
            try:
                self.source.close()
            except Exception:
                pass
            self._source_open = False
        if self.detector is not None:
            try:
                self.detector.close()
            except Exception:
                pass
        if self.show_preview or self._preview_open:
            try:
                cv2.destroyAllWindows()
            except Exception:
                pass
            self._preview_open = False


def parse_args(argv: Optional[Sequence[str]] = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Human hand 3D tracking for the modular robotic hand")
    parser.add_argument("--config", default=str(SCRIPT_DIR / "config.yaml"),
                        help="path to config.yaml (default: vision/config.yaml)")
    parser.add_argument("--source", default=None,
                        help="override camera.source: 'pc', index (0..), video path, MJPEG URL, or 'synthetic'")
    parser.add_argument("--transport", default=None, choices=["backend", "serial", "tcp"],
                        help="override transport.mode")
    parser.add_argument("--backend-url", default=None,
                        help="override transport.backend_url (e.g. ws://127.0.0.1:8000/ws/vision)")
    parser.add_argument("--managed", action="store_true",
                        help="internal flag indicating launch by dashboard backend")
    parser.add_argument("--start-tracking", action="store_true", help="begin with camera control enabled")
    parser.add_argument("--no-display", action="store_true", help="run without an OpenCV preview window")
    parser.add_argument("--always-on", action="store_true", help="keep camera active even when controller is not in CAMERA mode")
    parser.add_argument("--max-frames", type=int, default=0, help="stop after N frames (0 = unlimited)")
    parser.add_argument("--max-seconds", type=float, default=0.0, help="stop after N seconds (0 = unlimited)")
    return parser.parse_args(argv)


def main(argv: Optional[Sequence[str]] = None) -> int:
    args = parse_args(argv)
    return VisionApp(args).run()


if __name__ == "__main__":
    raise SystemExit(main())
