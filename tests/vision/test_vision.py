"""Vision pipeline tests: geometry, detection, calibration, mapping and loss.

These tests use the synthetic landmark generator and mock detectors. No webcam
is required. A separate optional test exercises MediaPipe if it is installed
and the model file is present.
"""

from __future__ import annotations

import json
import math
from pathlib import Path

import numpy as np
import pytest
import yaml

import calibration as calib
import finger_angle as fa
import hand_tracker as ht
import motion_mapper as mm
from calibration import CalibrationError, CalibrationParams, CalibrationSession, default_params
from finger_angle import (
    FINGER_NAMES,
    LANDMARK_INDICES,
    calculate_joint_angles,
    compute_wrist_frame,
    finger_flexions,
    synthetic_hand,
    synthetic_hand_3d,
)
from hand_tracker import (
    HandObservation,
    HandTracker,
    Landmark,
    MediaPipeHandDetector,
    OpenCVFrameSource,
    OpenCVHandDetector,
    SyntheticHandDetector,
    score_camera_device,
    select_pc_camera,
)
from motion_mapper import MotionMapper, RobotFingerSpec

REPO_ROOT = Path(__file__).resolve().parents[2]


def load_robot_specs() -> list[RobotFingerSpec]:
    data = yaml.safe_load((REPO_ROOT / "shared" / "finger_config.yaml").read_text(encoding="utf-8"))
    specs = []
    for item in sorted(data["fingers"], key=lambda f: int(f["id"])):
        specs.append(
            RobotFingerSpec(
                id=int(item["id"]),
                name=str(item["name"]),
                open_angle=float(item["open_angle"]),
                closed_angle=float(item["closed_angle"]),
                min_angle=float(item["min_angle"]),
                max_angle=float(item["max_angle"]),
            )
        )
    return specs


def make_calibration() -> CalibrationParams:
    """Calibration aligned with the synthetic hand generator."""
    return CalibrationParams(
        open_raw=finger_flexions(synthetic_hand(0.0)),
        closed_raw=finger_flexions(synthetic_hand(1.0)),
        min_span=0.15,
    )


def make_mapper(**kwargs):
    defaults = dict(
        calibration=make_calibration(),
        robot_fingers=load_robot_specs(),
        human_to_servo=[1, 2, 3, 4, 5],
        invert=[False, False, False, False, False],
        sensitivity=1.0,
        deadband=0.0,
        smoothing_alpha=1.0,
        max_rate_deg_s=100000.0,
        loss_timeout_s=0.15,
        recovery_frames=3,
        safe_behavior="hold",
    )
    defaults.update(kwargs)
    return MotionMapper(**defaults)


def prime(mapper: MotionMapper, raw: np.ndarray, frames: int | None = None) -> mm.MappingResult:
    last = None
    count = frames if frames is not None else mapper.recovery_frames
    for _ in range(count):
        last = mapper.update(raw, 0.01)
    assert last is not None
    return last


# --------------------------------------------------------------------------
# 11. Camera hand detection (synthetic detector + tracker selection)
# --------------------------------------------------------------------------
def test_synthetic_detector_returns_21_landmarks():
    det = SyntheticHandDetector(period_s=3.0)
    obs = det.detect(np.zeros((480, 640, 3), dtype=np.uint8), 0)
    assert len(obs) == 1
    assert len(obs[0].landmarks) == 21
    assert obs[0].handedness == "Right"
    assert obs[0].confidence > 0.9
    for lm in obs[0].landmarks:
        assert 0.0 <= lm.x <= 1.0
        assert 0.0 <= lm.y <= 1.0
    det.close()


class MockDetector:
    def __init__(self, observations):
        self.observations = observations
        self.calls = 0

    def detect(self, frame_bgr, timestamp_ms):
        self.calls += 1
        return list(self.observations)

    def close(self):
        return None


def make_obs(handedness="Right", confidence=0.9, offset=0.0):
    pts = synthetic_hand(0.2)
    lms = [Landmark(float(x + offset), float(y), float(z), 1.0) for x, y, z in pts]
    return HandObservation(landmarks=lms, handedness=handedness, confidence=confidence)


def test_hand_tracker_selects_confidence_and_handedness():
    weak = make_obs("Left", 0.60, offset=-0.02)
    strong = make_obs("Right", 0.95, offset=0.03)
    detector = MockDetector([weak, strong])
    tracker = HandTracker(detector, handedness="any", min_confidence=0.5)
    chosen = tracker.detect(np.zeros((240, 320, 3), dtype=np.uint8), 100)
    assert chosen is not None and chosen.confidence == 0.95 and chosen.handedness == "Right"

    tracker_right = HandTracker(detector, handedness="Right", min_confidence=0.5)
    assert tracker_right.detect(np.zeros((240, 320, 3), dtype=np.uint8), 110).handedness == "Right"
    tracker_left = HandTracker(detector, handedness="Left", min_confidence=0.5)
    assert tracker_left.detect(np.zeros((240, 320, 3), dtype=np.uint8), 120).handedness == "Left"
    tracker_none = HandTracker(detector, handedness="Right", min_confidence=0.99)
    assert tracker_none.detect(np.zeros((240, 320, 3), dtype=np.uint8), 130) is None
    assert tracker.detect(None, 140) is None
    assert HandTracker(MockDetector([]), "any").detect(np.zeros((240, 320, 3), dtype=np.uint8), 150) is None

    overlay = tracker.draw_overlay(
        np.zeros((480, 640, 3), dtype=np.uint8), strong, flexions=finger_flexions(strong.landmarks),
        status_lines=["unit test", "confidence 0.95"],
    )
    assert overlay.shape == (480, 640, 3)
    assert int(overlay.sum()) > 0  # skeleton/status drawn
    blank = tracker.draw_overlay(np.zeros((480, 640, 3), dtype=np.uint8), None)
    assert blank.shape == (480, 640, 3)


def test_synthetic_detector_through_tracker_on_frames():
    tracker = HandTracker(SyntheticHandDetector(period_s=2.0), handedness="any", min_confidence=0.5)
    frame = np.zeros((480, 640, 3), dtype=np.uint8)
    for t in range(5):
        obs = tracker.detect(frame, t * 40)
        assert obs is not None
        assert len(obs.landmarks) == 21
        angles = calculate_joint_angles(obs.landmarks)
        assert set(angles.keys()) == set(FINGER_NAMES)
        for name in FINGER_NAMES:
            assert 0.0 <= angles[name]["flexion"] <= 1.0


# --------------------------------------------------------------------------
# 12. Finger angle calculation
# --------------------------------------------------------------------------
def test_straight_finger_has_180_degree_joints_and_zero_flexion():
    pts = np.zeros((21, 3))
    pts[0] = [0.5, 0.9, 0.0]  # wrist
    # Index chain straight along -y: wrist(0), MCP(5), PIP(6), DIP(7), TIP(8)
    pts[5] = [0.5, 0.7, 0.0]
    pts[6] = [0.5, 0.6, 0.0]
    pts[7] = [0.5, 0.5, 0.0]
    pts[8] = [0.5, 0.4, 0.0]
    angles = calculate_joint_angles(pts)["index"]
    assert angles["base_deg"] == pytest.approx(180.0, abs=1e-6)
    assert angles["middle_deg"] == pytest.approx(180.0, abs=1e-6)
    assert angles["tip_deg"] == pytest.approx(180.0, abs=1e-6)
    assert angles["flexion"] == pytest.approx(0.0, abs=1e-9)


def test_folded_finger_has_zero_joint_angles_and_full_flexion():
    pts = np.zeros((21, 3))
    # Index folds back on itself at each joint.
    pts[0] = [0.5, 0.9, 0.0]
    pts[5] = [0.5, 0.7, 0.0]
    pts[6] = [0.5, 0.8, 0.0]
    pts[7] = [0.5, 0.7, 0.0]
    pts[8] = [0.5, 0.8, 0.0]
    angles = calculate_joint_angles(pts)["index"]
    assert angles["base_deg"] == pytest.approx(0.0, abs=1e-4) or angles["base_deg"] == pytest.approx(180.0, abs=1e-4)
    # Fold at PIP and DIP is a full U-turn: middle/tip angles are 0 deg.
    assert angles["middle_deg"] == pytest.approx(0.0, abs=1e-4)
    assert angles["tip_deg"] == pytest.approx(0.0, abs=1e-4)
    assert angles["flexion"] > 0.65


def test_synthetic_hand_open_to_closed_increases_flexion_for_all_fingers():
    open_pts = synthetic_hand(0.0)
    mid_pts = synthetic_hand(0.5)
    closed_pts = synthetic_hand(1.0)
    open_flex = finger_flexions(open_pts)
    mid_flex = finger_flexions(mid_pts)
    closed_flex = finger_flexions(closed_pts)
    assert open_flex.shape == (5,)
    for i, name in enumerate(FINGER_NAMES):
        assert 0.0 <= open_flex[i] < mid_flex[i] < closed_flex[i] <= 1.0, name
    # Geometry is not just fingertip distance: joint angles change as well.
    open_angles = calculate_joint_angles(open_pts)
    closed_angles = calculate_joint_angles(closed_pts)
    for name in FINGER_NAMES:
        assert closed_angles[name]["middle_deg"] < open_angles[name]["middle_deg"]


def test_geometry_helpers_and_invalid_inputs():
    assert fa.angle_between(np.array([1.0, 0.0]), np.array([0.0, 1.0])) == pytest.approx(90.0)
    assert fa.angle_between(np.array([0.0, 0.0]), np.array([1.0, 0.0])) == pytest.approx(180.0)
    with pytest.raises(ValueError):
        calculate_joint_angles(np.zeros((20, 3)))
    with pytest.raises(ValueError):
        calculate_joint_angles(np.zeros((21, 1)))
    # 2D landmarks are promoted to 3D.
    pts2d = synthetic_hand(0.3)[:, :2]
    assert set(calculate_joint_angles(pts2d).keys()) == set(FINGER_NAMES)
    # Landmark objects with x/y/z also work.
    lms = [Landmark(float(x), float(y), float(z)) for x, y, z in synthetic_hand(0.3)]
    assert np.allclose(finger_flexions(lms), finger_flexions(synthetic_hand(0.3)))


# --------------------------------------------------------------------------
# Visual calibration
# --------------------------------------------------------------------------
def test_calibration_session_open_closed_and_normalization(tmp_path):
    session = CalibrationSession(samples_per_pose=5, min_span=0.15)
    assert session.stage == "idle"
    assert "Press C" in session.instruction()
    session.begin()
    assert session.stage == "open"
    samples = yaml.safe_load((REPO_ROOT / "vision" / "config.yaml").read_text(encoding="utf-8"))["calibration"]
    open_raw = np.array(samples["default_open"])
    closed_raw = np.array(samples["default_closed"])
    assert "open" in session.instruction().lower()
    for _ in range(5):
        session.add_sample(open_raw + 0.002)
    assert session.stage == "closed"
    assert "close" in session.instruction().lower()
    for _ in range(5):
        session.add_sample(closed_raw - 0.002)
    assert session.stage == "done"
    assert session.params is not None
    params = session.params
    assert np.allclose(params.normalize(open_raw), 0.0, atol=0.02)
    assert np.allclose(params.normalize(closed_raw), 1.0, atol=0.02)
    assert np.allclose(params.normalize((open_raw + closed_raw) / 2), 0.5, atol=0.06)
    # Clipping outside the calibrated span.
    assert np.all(params.normalize(open_raw - 1.0) == 0.0)
    assert np.all(params.normalize(closed_raw + 1.0) == 1.0)
    with pytest.raises(ValueError):
        params.normalize([0.1, 0.2])

    path = tmp_path / "calibration.json"
    params.save(path)
    loaded = CalibrationParams.load(path)
    assert np.allclose(loaded.open_raw, params.open_raw)
    assert np.allclose(loaded.closed_raw, params.closed_raw)
    with pytest.raises(ValueError):
        CalibrationParams([0.1] * 5, [0.2] * 4)
    with pytest.raises(ValueError):
        CalibrationParams([0.1] * 5, [0.5] * 4 + [0.2]).validate()  # one finger span too small


def test_calibration_rejects_insufficient_separation():
    session = CalibrationSession(samples_per_pose=3, min_span=0.15)
    session.begin()
    for _ in range(3):
        session.add_sample([0.2, 0.2, 0.2, 0.2, 0.2])
    for _ in range(3):
        session.add_sample([0.25, 0.25, 0.25, 0.25, 0.25])
    assert session.stage == "idle"
    assert session.params is None
    assert "too small" in session.last_error
    assert "failed" in session.instruction().lower()
    params = default_params(
        {"default_open": [0.18, 0.1, 0.1, 0.1, 0.12], "default_closed": [0.62, 0.72, 0.72, 0.72, 0.66], "min_span": 0.15}
    )
    assert params.normalize([0.18, 0.10, 0.10, 0.10, 0.12]) == pytest.approx(np.zeros(5), abs=1e-6)
    params.validate()


# --------------------------------------------------------------------------
# 13. Vision-to-servo mapping, filtering, deadband, slew limit
# --------------------------------------------------------------------------
def test_mapping_open_closed_matches_robot_fingers():
    mapper = make_mapper()
    specs = load_robot_specs()
    closed = make_calibration().closed_raw
    result = prime(mapper, closed)
    assert result.active and result.positions is not None
    for i, spec in enumerate(specs):
        assert result.positions[i] == pytest.approx(spec.closed_angle, abs=1e-4)
        assert result.normalized[i] == pytest.approx(1.0, abs=1e-4)
    result_open = mapper.update(make_calibration().open_raw, 0.01)
    assert result_open.positions is not None
    for i, spec in enumerate(specs):
        # Slew-limited (default max_rate=100000 => immediately reaches open).
        assert result_open.positions[i] == pytest.approx(spec.open_angle, abs=1e-3)


def test_mapping_permutation_invert_sensitivity_and_deadband():
    specs = load_robot_specs()
    cal = make_calibration()
    # Swap human index (2nd) and middle (3rd) -> servo order.
    mapper = make_mapper(human_to_servo=[1, 3, 2, 4, 5])
    raw = cal.open_raw.copy()
    raw[1] = cal.closed_raw[1]  # human index fully closed
    raw[2] = cal.open_raw[2]    # human middle open
    result = prime(mapper, raw)
    # human_to_servo maps human index (index 1) -> servo 3 (zero-based 2), so
    # robot finger 3 (zero-based 2) should be closed; robot finger 2 open.
    assert result.positions[2] == pytest.approx(specs[2].closed_angle, abs=1e-3)
    assert result.normalized[2] == pytest.approx(1.0, abs=1e-3)
    assert result.normalized[1] == pytest.approx(0.0, abs=1e-3)

    # Invert follows robot finger order. Invert robot finger 2 (zero-based 1).
    mapper_inv = make_mapper(invert=[False, True, False, False, False])
    res_closed = prime(mapper_inv, cal.closed_raw)
    assert res_closed.normalized[1] == pytest.approx(0.0, abs=1e-3)  # inverted -> open
    assert res_closed.positions[1] == pytest.approx(specs[1].open_angle, abs=1e-3)
    assert res_closed.normalized[0] == pytest.approx(1.0, abs=1e-3)  # not inverted

    # Sensitivity scales the normalized distance around 0.5.
    mapper_sens = make_mapper(sensitivity=0.5)
    raw_half = (cal.open_raw + cal.closed_raw) / 2
    res_half = prime(mapper_sens, raw_half)
    assert res_half.normalized[0] == pytest.approx(0.5, abs=1e-3)  # midpoint unchanged
    raw_3q = cal.open_raw + 0.75 * (cal.closed_raw - cal.open_raw)
    res_high = prime(mapper_sens, raw_3q)
    assert res_high.normalized[0] == pytest.approx(0.625, abs=1e-3)  # 0.5 + 0.25*0.5
    # Full sensitivity hits 0.75 on the same input.
    res_full = prime(make_mapper(), raw_3q)
    assert res_full.normalized[0] == pytest.approx(0.75, abs=1e-3)

    # Deadband ignores small changes, but accepts a large change.
    mapper_db = make_mapper(deadband=0.08, smoothing_alpha=1.0)
    r0 = prime(mapper_db, cal.open_raw)
    base_target = r0.positions[0]
    small = cal.open_raw.copy()
    small[0] += 0.03 * (cal.closed_raw[0] - cal.open_raw[0])
    r_small = mapper_db.update(small, 0.01)
    assert r_small.positions[0] == pytest.approx(base_target, abs=1e-4)
    large = cal.open_raw.copy()
    large[0] += 0.3 * (cal.closed_raw[0] - cal.open_raw[0])
    r_large = mapper_db.update(large, 0.01)
    assert r_large.positions[0] != pytest.approx(base_target, abs=1e-2)


def test_smoothing_and_slew_rate_limiting():
    specs = load_robot_specs()
    cal = make_calibration()
    # Strong smoothing: a step change moves only partway in one tick.
    mapper = make_mapper(smoothing_alpha=0.25, max_rate_deg_s=100000.0)
    r0 = prime(mapper, cal.open_raw)
    r1 = mapper.update(cal.closed_raw, 0.01)
    assert 0.0 < r1.normalized[0] < 1.0
    assert r1.normalized[0] == pytest.approx(0.25, abs=0.02)
    # The finger starts at open (larger angle) and moves toward closed (smaller).
    assert r1.positions[0] < specs[0].open_angle
    assert r1.positions[0] > specs[0].closed_angle

    # Slew limit: 60 deg/s for dt=0.01 s allows at most 0.6 deg on finger 2.
    mapper_slew = make_mapper(smoothing_alpha=1.0, max_rate_deg_s=60.0)
    prime(mapper_slew, cal.open_raw)
    before = mapper_slew.last_positions[1]
    after = mapper_slew.update(cal.closed_raw, 0.01).positions[1]
    assert abs(after - before) <= 60.0 * 0.01 + 1e-4
    # Over multiple ticks it keeps converging without exceeding the rate.
    prev = after
    for _ in range(50):
        current = mapper_slew.update(cal.closed_raw, 0.01).positions[1]
        assert abs(current - prev) <= 0.6 + 1e-4
        assert specs[1].min_angle <= current <= specs[1].max_angle
        prev = current
    # Still far from the closed target after 0.5 s at 60 deg/s.
    assert prev > specs[1].closed_angle + 10.0


def test_mapper_rejects_bad_configuration():
    cal = make_calibration()
    specs = load_robot_specs()
    with pytest.raises(ValueError):
        make_mapper(human_to_servo=[1, 1, 2, 3, 4])
    with pytest.raises(ValueError):
        make_mapper(invert=[False] * 4)
    with pytest.raises(ValueError):
        make_mapper(safe_behavior="explode")
    with pytest.raises(ValueError):
        make_mapper(smoothing_alpha=0.0)
    with pytest.raises(ValueError):
        make_mapper(sensitivity=0.0)
    with pytest.raises(ValueError):
        MotionMapper(cal, specs[:4])


# --------------------------------------------------------------------------
# 14. Hand tracking loss, safe behavior, and recovery
# --------------------------------------------------------------------------
def test_tracking_loss_hold_behavior_and_recovery():
    cal = make_calibration()
    mapper = make_mapper(recovery_frames=3, loss_timeout_s=0.10, safe_behavior="hold")
    # Startup requires recovery_frames valid frames before control is active.
    r1 = mapper.update(cal.closed_raw, 0.02)
    r2 = mapper.update(cal.closed_raw, 0.02)
    assert not r1.active and not r2.active and r2.positions is None
    r3 = mapper.update(cal.closed_raw, 0.02)
    assert r3.active and r3.positions is not None
    assert not r3.just_recovered  # never lost before

    # Short dropout (< loss_timeout_s): bridge it, emit no new position.
    short = mapper.update(None, 0.05)
    assert not short.lost and not short.just_lost and short.positions is None
    assert mapper.update(cal.closed_raw, 0.01).positions is not None  # valid frame resets timer
    # Confidence below threshold is treated as invalid too.
    low_conf = mapper.update(cal.closed_raw, 0.05, confidence=0.2, min_confidence=0.5)
    assert not low_conf.lost and low_conf.positions is None
    assert mapper.update(cal.closed_raw, 0.01).positions is not None
    # NaN raw values are treated as invalid.
    nan_raw = cal.closed_raw.copy()
    nan_raw[2] = math.nan
    nan_update = mapper.update(nan_raw, 0.05)
    assert not nan_update.lost and nan_update.positions is None
    assert mapper.update(cal.closed_raw, 0.01).positions is not None
    # Now exceed the timeout -> lost; HOLD behavior issues no STOP.
    lost = mapper.update(None, 0.12)
    assert lost.lost and lost.just_lost
    assert lost.stop_issued is False
    assert lost.positions is None
    assert not mapper.tracking_active
    # Repeated loss does not re-issue just_lost.
    repeat = mapper.update(None, 0.2)
    assert repeat.lost and not repeat.just_lost and not repeat.stop_issued
    # Recovery needs recovery_frames valid frames and then reports just_recovered.
    rec = [mapper.update(cal.closed_raw, 0.01) for _ in range(3)]
    assert not rec[0].active and not rec[1].active
    assert rec[2].active and rec[2].just_recovered
    assert rec[2].positions is not None


def test_tracking_loss_stop_behavior_issues_single_stop():
    cal = make_calibration()
    mapper = make_mapper(loss_timeout_s=0.05, safe_behavior="stop", max_rate_deg_s=50.0)
    prime(mapper, cal.closed_raw)
    long_gap = mapper.update(None, 0.06)
    assert long_gap.lost and long_gap.stop_issued
    again = mapper.update(None, 0.1)
    assert again.lost and not again.stop_issued
    # After recovery, a second loss issues STOP again.
    for _ in range(mapper.recovery_frames):
        mapper.update(cal.open_raw, 0.01)
    second = mapper.update(None, 0.06)
    assert second.just_lost and second.stop_issued


def test_recovery_slew_does_not_snap_to_new_target():
    cal = make_calibration()
    mapper = make_mapper(recovery_frames=2, loss_timeout_s=0.05, max_rate_deg_s=30.0)
    prime(mapper, cal.open_raw)
    open_angle = mapper.last_positions[0]
    mapper.update(None, 0.1)  # lost while open
    first = mapper.update(cal.closed_raw, 0.01)
    second = mapper.update(cal.closed_raw, 0.01)  # recovery completes
    assert not first.active
    assert second.active and second.just_recovered
    assert abs(second.positions[0] - open_angle) <= 30.0 * 0.01 + 0.2
    # Still close to open (larger angle), far from the closed target.
    assert second.positions[0] > load_robot_specs()[0].closed_angle + 10.0


# --------------------------------------------------------------------------
# Optional MediaPipe smoke test (real detector, no webcam)
# --------------------------------------------------------------------------
def test_mediapipe_detector_optional_on_blank_frame():
    pytest.importorskip("mediapipe")
    model_path = REPO_ROOT / "vision" / "models" / "hand_landmarker.task"
    if not model_path.is_file() or model_path.stat().st_size < 100_000:
        pytest.skip("MediaPipe model not downloaded (run vision app once with a camera to fetch it)")
    try:
        detector = MediaPipeHandDetector(model_path, max_hands=2)
    except OSError as exc:
        # Windows Application Control on some machines blocks the native
        # MediaPipe DLL (WinError 4551). The camera pipeline is still covered
        # by the synthetic detector/tracker tests above.
        pytest.skip(f"MediaPipe native library cannot load on this machine: {exc}")
    except Exception as exc:  # API/version/platform incompatibility is a real failure
        pytest.fail(f"MediaPipeHandDetector failed to initialise: {exc}")
    try:
        frame = np.zeros((480, 640, 3), dtype=np.uint8)
        hands = detector.detect(frame, 0)
        assert isinstance(hands, list)
        # Strictly increasing timestamps are enforced by the wrapper.
        hands2 = detector.detect(frame, 0)
        assert isinstance(hands2, list)
    finally:
        detector.close()


# --------------------------------------------------------------------------
# 15. Full 21-landmark 3D tracking, wrist/palm frame, occlusion & PC cam
# --------------------------------------------------------------------------
def test_all_21_landmark_indices_and_synthetic_3d_world_landmarks():
    covered = sorted(idx for group in LANDMARK_INDICES.values() for idx in group)
    assert covered == list(range(21))

    det = SyntheticHandDetector(period_s=3.0, animate_wrist=True)
    obs_list = det.detect(np.zeros((480, 640, 3), dtype=np.uint8), 0)
    assert len(obs_list) == 1
    obs = obs_list[0]
    assert len(obs.landmarks) == 21
    assert obs.world_landmarks is not None
    assert len(obs.world_landmarks) == 21
    assert obs.geometry_landmarks == obs.world_landmarks
    det.close()


def test_wrist_palm_frame_axes_orientation_and_handedness():
    _, world_right = synthetic_hand_3d(0.2, pitch_deg=0.0, roll_deg=0.0, yaw_deg=0.0, handedness="Right")
    frame = compute_wrist_frame(world_right, handedness="Right")
    assert frame.valid
    assert not frame.occluded
    assert frame.reason == "ok"
    assert frame.palm_scale == pytest.approx(float(np.linalg.norm(world_right[9] - world_right[0])), abs=1e-6)
    # Orthonormal right-handed basis: Z = X x Y
    assert np.linalg.norm(frame.x_axis) == pytest.approx(1.0, abs=1e-6)
    assert np.linalg.norm(frame.y_axis) == pytest.approx(1.0, abs=1e-6)
    assert np.linalg.norm(frame.z_axis) == pytest.approx(1.0, abs=1e-6)
    assert np.dot(frame.x_axis, frame.y_axis) == pytest.approx(0.0, abs=1e-6)
    assert np.allclose(np.cross(frame.x_axis, frame.y_axis), frame.z_axis, atol=1e-5)
    assert abs(frame.pitch_deg) < 5.0
    assert abs(frame.roll_deg) < 5.0
    assert abs(frame.yaw_deg) < 5.0

    # Left hand sign adjustment preserves palm normal direction toward camera (-z).
    _, world_left = synthetic_hand_3d(0.2, pitch_deg=0.0, roll_deg=0.0, yaw_deg=0.0, handedness="Left")
    frame_left = compute_wrist_frame(world_left, handedness="Left")
    assert frame_left.valid and not frame_left.occluded
    assert np.dot(frame.z_axis, frame_left.z_axis) > 0.9

    # Tilted wrist reports non-zero orientation angles accurately.
    _, world_tilted = synthetic_hand_3d(0.3, pitch_deg=25.0, roll_deg=-15.0, yaw_deg=20.0, handedness="Right")
    tilted = compute_wrist_frame(world_tilted, handedness="Right")
    assert tilted.valid and not tilted.occluded
    assert abs(tilted.pitch_deg) > 10.0
    assert abs(tilted.roll_deg) > 5.0
    assert abs(tilted.yaw_deg) > 10.0


def test_thumb_3d_opposition_and_curl_across_all_fingers():
    _, world_open = synthetic_hand_3d(0.0)
    _, world_mid = synthetic_hand_3d(0.5)
    _, world_closed = synthetic_hand_3d(1.0)

    a_open = calculate_joint_angles(world_open)
    a_mid = calculate_joint_angles(world_mid)
    a_closed = calculate_joint_angles(world_closed)

    assert a_open["thumb"]["opposition"] < a_mid["thumb"]["opposition"] < a_closed["thumb"]["opposition"]
    for name in FINGER_NAMES:
        assert 0.0 <= a_open[name]["flexion"] < a_mid[name]["flexion"] < a_closed[name]["flexion"] <= 1.0


def test_tilt_and_occlusion_holds_last_safe_command_without_spiking():
    cal = make_calibration()
    mapper = make_mapper(recovery_frames=2, loss_timeout_s=0.15, safe_behavior="hold")
    mid_raw = (cal.open_raw + cal.closed_raw) / 2.0
    r_init = prime(mapper, mid_raw)
    assert r_init.active and r_init.positions is not None
    safe_positions = list(r_init.positions)

    # Edge-on yaw (85 deg) triggers tilt/occlusion detection.
    _, edge_world = synthetic_hand_3d(1.0, yaw_deg=85.0)
    edge_frame = compute_wrist_frame(edge_world, handedness="Right", max_tilt_deg=65.0, min_palm_facing=0.35)
    assert edge_frame.occluded
    assert edge_frame.reason == "edge_on_tilt"
    assert edge_frame.confidence == 0.0

    # Passing occluded spike (closed_raw) with hold=True must not spike last_positions.
    r_hold = mapper.update(cal.closed_raw, 0.02, confidence=edge_frame.confidence, min_confidence=0.5, hold=edge_frame.occluded)
    assert not r_hold.active and r_hold.positions is None
    assert mapper.last_positions == pytest.approx(safe_positions, abs=1e-6)

    # Low visibility on a knuckle (landmark 9) also marks hand occluded.
    _, normal_world = synthetic_hand_3d(0.4)
    lms_vis = [Landmark(float(p[0]), float(p[1]), float(p[2]), 0.1 if idx == 9 else 1.0)
               for idx, p in enumerate(normal_world)]
    vis_frame = compute_wrist_frame(lms_vis, handedness="Right", min_landmark_visibility=0.40)
    assert vis_frame.occluded
    assert vis_frame.reason == "low_visibility"


def test_overlay_draws_wrist_axes_and_simulated_banner():
    det = SyntheticHandDetector(period_s=3.0, animate_wrist=True)
    obs = det.detect(np.zeros((480, 640, 3), dtype=np.uint8), 0)[0]
    wf = compute_wrist_frame(obs.geometry_landmarks, handedness=obs.handedness)
    flex = finger_flexions(obs.geometry_landmarks, wrist_frame=wf)
    tracker = HandTracker(det)
    out = tracker.draw_overlay(
        np.zeros((480, 640, 3), dtype=np.uint8),
        obs,
        flexions=flex,
        status_lines=["3D test"],
        wrist_frame=wf,
        simulated=True,
        mirror=True,
    )
    assert out.shape == (480, 640, 3)
    assert int(out[:26, :, :].sum()) > 0  # SIMULATED banner rendered
    det.close()


def test_pc_camera_selection_prefers_builtin_over_external(monkeypatch):
    assert score_camera_device("Integrated Camera", "USB\\VID_13D3&PID_56A2") > 0
    assert score_camera_device("USB2.0 HD UVC WebCam", "USB\\VID_322E&PID_202C") >= 0
    assert score_camera_device("Logitech BRIO", "USB\\VID_046D&PID_085E") < 0
    assert score_camera_device("OBS Virtual Camera", "ROOT\\OBS") < 0

    fake_devices = [
        {"name": "Logitech C920 HD Pro", "pnp_id": "USB\\VID_046D&PID_082D"},
        {"name": "Integrated Webcam", "pnp_id": "USB\\VID_0C45&PID_671E"},
    ]

    class FakeCap:
        def isOpened(self):
            return True
        def release(self):
            return None

    monkeypatch.setattr(ht, "list_windows_camera_devices", lambda: fake_devices)
    monkeypatch.setattr(ht, "_open_capture", lambda source, backend="auto": FakeCap())
    idx, name = select_pc_camera(prefer_builtin=True, exclude_external=True)
    assert idx == 1
    assert "Integrated" in name


def _draw_skin_hand(open_fingers: bool) -> np.ndarray:
    import cv2

    frame = np.zeros((480, 640, 3), dtype=np.uint8)
    skin_bgr = (120, 160, 215)  # valid skin tone in both YCrCb and HSV
    cx, cy = 220, 310
    cv2.circle(frame, (cx, cy), 44, skin_bgr, -1)
    cv2.rectangle(frame, (cx - 28, cy + 20), (cx + 28, cy + 120), skin_bgr, -1)
    if open_fingers:
        tips = [(cx + 85, cy - 35), (cx + 42, cy - 115), (cx + 0, cy - 125), (cx - 38, cy - 112), (cx - 72, cy - 82)]
        for tx, ty in tips:
            cv2.line(frame, (cx, cy - 10), (tx, ty), skin_bgr, 16)
    return frame


def test_opencv_fallback_detector_tracks_open_vs_closed_hand():
    det = OpenCVHandDetector(handedness="Right", min_area=1500, use_roi=True, smoothing_alpha=1.0)
    open_img = _draw_skin_hand(open_fingers=True)
    closed_img = _draw_skin_hand(open_fingers=False)

    obs_open = det.detect(open_img, 0)
    assert len(obs_open) == 1
    assert len(obs_open[0].landmarks) == 21
    assert obs_open[0].world_landmarks is not None and len(obs_open[0].world_landmarks) == 21
    flex_open = finger_flexions(obs_open[0].geometry_landmarks, handedness=obs_open[0].handedness)

    obs_closed = det.detect(closed_img, 33)
    assert len(obs_closed) == 1
    flex_closed = finger_flexions(obs_closed[0].geometry_landmarks, handedness=obs_closed[0].handedness)

    assert np.all(flex_closed > flex_open)
    assert det.toggle_roi() is False
    det.capture_background(np.zeros((480, 640, 3), dtype=np.uint8))
    assert det.has_background is True
    det.clear_background()
    assert det.has_background is False
    det.close()


def test_vision_app_opens_camera_only_in_camera_mode(monkeypatch):
    import importlib.util

    spec = importlib.util.spec_from_file_location("vision_app_module", REPO_ROOT / "vision" / "main.py")
    assert spec is not None and spec.loader is not None
    vision_main = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(vision_main)

    class FakeLink:
        heartbeat_s = 0.3

        def __init__(self):
            self.connected = True
            self.mode = "SAFE"
            self.heartbeats = 0
            self.stops = 0

        def start(self):
            return None

        def stop(self):
            return None

        def telemetry(self):
            return {"mode": self.mode} if self.connected and self.mode else {}

        def send_heartbeat(self):
            self.heartbeats += 1

        def pop_new_error(self):
            return None

        def send_positions(self, positions, confidence=1.0):
            return None

        def send_stop(self, reason=""):
            self.stops += 1

        def send_preview_frame(self, jpeg_bytes, meta=None):
            return None

    class FakeSource:
        def __init__(self):
            self.open_count = 0
            self.close_count = 0
            self.read_count = 0

        def open(self):
            self.open_count += 1
            return True

        def read(self):
            self.read_count += 1
            return np.zeros((240, 320, 3), dtype=np.uint8)

        def close(self):
            self.close_count += 1

        def describe(self):
            return "fake-cam:0"

    fake_link = FakeLink()
    fake_source = FakeSource()
    monkeypatch.setattr(vision_main, "ensure_model", lambda path, url: path)
    monkeypatch.setattr(
        vision_main,
        "MediaPipeHandDetector",
        lambda **kwargs: (_ for _ in ()).throw(RuntimeError("no mediapipe in unit test")),
    )
    monkeypatch.setattr(vision_main, "make_link", lambda cfg, simulated=False: fake_link)
    monkeypatch.setattr(vision_main.time, "sleep", lambda s: None)

    app = vision_main.VisionApp(
        vision_main.parse_args(["--source", "0", "--no-display", "--start-tracking"])
    )
    app.source = fake_source
    assert app.setup() is True
    assert fake_source.open_count == 0
    assert app._source_open is False

    # SAFE / MANUAL / GESTURE modes keep camera closed.
    for non_cam in ("SAFE", "MANUAL", "GESTURE"):
        fake_link.mode = non_cam
        assert app.step() is True
        assert fake_source.open_count == 0
        assert fake_source.read_count == 0

    # Entering CAMERA opens source and reads frames.
    fake_link.mode = "CAMERA"
    assert app.step() is True
    assert fake_source.open_count == 1
    assert fake_source.read_count == 1
    assert app._source_open is True

    # Leaving CAMERA closes camera immediately.
    fake_link.mode = "MANUAL"
    assert app.step() is True
    assert fake_source.close_count == 1
    assert app._source_open is False

    # Re-entering CAMERA re-opens source.
    fake_link.mode = "CAMERA"
    assert app.step() is True
    assert fake_source.open_count == 2
    assert fake_source.read_count == 2

    app.shutdown()
    assert fake_source.close_count == 2


def test_3d_flexion_accuracy_left_right_mirrored_and_splay_invariance():
    from finger_angle import synthetic_hand_from_flexions

    # 1. Monotonic linear response across 0%, 50%, 100% for both Right and Left hands.
    for hand in ("Right", "Left"):
        _, w0 = synthetic_hand_3d(0.0, handedness=hand)
        _, w50 = synthetic_hand_3d(0.5, handedness=hand)
        _, w100 = synthetic_hand_3d(1.0, handedness=hand)

        a0 = calculate_joint_angles(w0, handedness=hand)
        a50 = calculate_joint_angles(w50, handedness=hand)
        a100 = calculate_joint_angles(w100, handedness=hand)
        assert a0["thumb"]["opposition"] < a50["thumb"]["opposition"] < a100["thumb"]["opposition"]
        for name in FINGER_NAMES:
            assert a0[name]["flexion"] < 0.08
            assert 0.35 <= a50[name]["flexion"] <= 0.65
            assert a100[name]["flexion"] > 0.80

    # 2. Selfie mirror reflection preserves wrist RPY (~0 deg) and thumb opposition when mirrored=True.
    _, world_r = synthetic_hand_3d(0.6, handedness="Right")
    mirrored_r = world_r.copy()
    mirrored_r[:, 0] *= -1.0
    wf_m = compute_wrist_frame(mirrored_r, handedness="Right", mirrored=True)
    assert wf_m.valid and not wf_m.occluded
    assert abs(wf_m.pitch_deg) < 5.0 and abs(wf_m.roll_deg) < 5.0 and abs(wf_m.yaw_deg) < 5.0
    assert np.allclose(
        finger_flexions(mirrored_r, handedness="Right", wrist_frame=wf_m),
        finger_flexions(world_r, handedness="Right"),
        atol=1e-4,
    )

    # 3. 3D wrist rotation invariance: rotating the hand (+/-25 deg) preserves flexions.
    _, world_base = synthetic_hand_from_flexions([0.9, 0.0, 0.9, 0.9, 0.9])  # POINTING
    _, world_rot = synthetic_hand_from_flexions(
        [0.9, 0.0, 0.9, 0.9, 0.9], pitch_deg=22.0, roll_deg=-18.0, yaw_deg=25.0
    )
    f_base = finger_flexions(world_base)
    f_rot = finger_flexions(world_rot)
    assert np.allclose(f_base, f_rot, atol=0.02)
    assert f_rot[1] < 0.15 and all(f_rot[k] > 0.75 for k in (0, 2, 3, 4))

    # 4. Lateral finger splay (abduction in palm plane) does NOT falsely register as closing.
    _, splayed = synthetic_hand_3d(0.0, handedness="Right")
    # Splay Little phalanges radially/ulnarly in palm plane without out-of-plane curl.
    for k in range(1, 4):
        splayed[17 + k, 0] += 0.015 * k
    flex_splayed = calculate_joint_angles(splayed, handedness="Right")
    assert flex_splayed["little"]["flexion"] < 0.08




