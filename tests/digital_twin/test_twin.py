"""Digital twin tests: joint mapping, URDF consistency and read-only assets.

The ROS 2 bridge itself is not executed here (ROS 2 is not installed on the
development machine). The pure-Python mapping module it uses is tested
directly, and the read-only /ws/twin feed is tested in tests/protocol.
"""

from __future__ import annotations

import math
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest
import yaml

REPO_ROOT = Path(__file__).resolve().parents[2]
TWIN_DIR = REPO_ROOT / "digital_twin"
BRIDGE_ROOT = TWIN_DIR / "ros2_bridge"
if str(BRIDGE_ROOT) not in sys.path:
    sys.path.insert(0, str(BRIDGE_ROOT))

from modular_hand_bridge.joint_mapper import JointMapper, JointMappingError  # noqa: E402

MAPPING_FILE = TWIN_DIR / "joint_mapping.yaml"
URDF_FILE = TWIN_DIR / "robot_description" / "urdf" / "modular_hand.urdf"
DEG = math.pi / 180.0


def telemetry_with(angles, simulated=True):
    return {
        "simulated": simulated,
        "mode": "MANUAL",
        "fingers": [
            {
                "id": i + 1,
                "commanded_position": float(a),
                "estimated_position": float(a),
                "target_position": float(a),
            }
            for i, a in enumerate(angles)
        ],
    }


def test_mapping_file_and_placeholder_urdf_are_consistent():
    mapper = JointMapper(MAPPING_FILE)
    assert mapper.base_frame == "hand_base"
    assert mapper.state_source_field == "commanded_position"
    assert mapper.placeholder is True
    assert len(mapper.joints) == 5
    assert mapper.joint_names == ["thumb_joint", "index_joint", "middle_joint", "ring_joint", "little_joint"]
    assert [j.finger_id for j in mapper.joints] == [1, 2, 3, 4, 5]
    role = yaml.safe_load((REPO_ROOT / "shared" / "finger_config.yaml").read_text(encoding="utf-8"))
    assert len(role["fingers"]) == 5

    tree = ET.parse(URDF_FILE)
    root = tree.getroot()
    assert root.tag == "robot"
    assert root.attrib["name"] == "modular_hand"
    links = {link.attrib["name"] for link in root.findall("link")}
    assert "hand_base" in links
    revolute = {j.attrib["name"]: j for j in root.findall("joint") if j.attrib.get("type") == "revolute"}
    assert set(revolute.keys()) == set(mapper.joint_names)
    for joint in mapper.joints:
        urdf_joint = revolute[joint.joint_name]
        assert urdf_joint.find("parent").attrib["link"] in links
        assert urdf_joint.find("child").attrib["link"] in links
        limit = urdf_joint.find("limit")
        assert limit is not None
        assert float(limit.attrib["lower"]) == pytest.approx(joint.lower_rad)
        assert float(limit.attrib["upper"]) == pytest.approx(joint.upper_rad)
        axis = urdf_joint.find("axis").attrib["xyz"].split()
        assert [float(v) for v in axis] == [0.0, 1.0, 0.0]
    # Every non-root link has exactly one parent joint.
    children = [j.find("child").attrib["link"] for j in root.findall("joint")]
    assert len(children) == len(set(children)) == 5
    # The placeholder uses primitive geometry, not meshes.
    assert root.find(".//mesh") is None
    assert "PLACEHOLDER ROBOT DESCRIPTION" in URDF_FILE.read_text(encoding="utf-8")
    # All materials referenced by visuals resolve to a top-level color definition.
    colors = {m.attrib["name"]: m.find("color") for m in root.findall("material")}
    for mat in root.findall(".//visual/material"):
        assert mat.attrib["name"] in colors
        assert colors[mat.attrib["name"]] is not None
    # Inertial blocks exist for each link (valid for robot_state_publisher / KDL).
    for link in root.findall("link"):
        assert link.find("inertial") is not None
        assert link.find("inertial/mass") is not None
    assert mapper.robot_description == "robot_description/urdf/modular_hand.urdf"
    assert (TWIN_DIR / mapper.robot_description).is_file()


def test_formula_is_direction_times_servo_plus_offset_with_clamp():
    mapper = JointMapper(MAPPING_FILE)
    # Thumb: direction -1, zero 90 deg, offset 0.
    for joint in mapper.joints:
        assert joint.direction == -1.0
        assert joint.zero_offset_deg == 90.0
        assert joint.offset_rad == 0.0
    # open 150 -> -(150-90)*deg = -1.047 rad
    names, positions, clamped = mapper.map_telemetry(telemetry_with([150, 160, 160, 155, 150]))
    assert names == mapper.joint_names
    assert positions[0] == pytest.approx(-60 * DEG, abs=1e-9)
    assert positions[1] == pytest.approx(-70 * DEG, abs=1e-9)
    assert positions[4] == pytest.approx(-60 * DEG, abs=1e-9)
    assert not any(clamped)
    # closed 35 -> +55*deg; still inside [-1.6, 1.6]
    names, positions, clamped = mapper.map_telemetry(telemetry_with([35, 25, 20, 30, 35]))
    assert positions[0] == pytest.approx(55 * DEG, abs=1e-9)
    assert positions[2] == pytest.approx(70 * DEG, abs=1e-9)
    assert not any(clamped)
    # Out-of-limits servo telemetry is clamped to URDF joint limits, with a flag.
    names, positions, clamped = mapper.map_telemetry(telemetry_with([-80, 0, 0, 0, 0]))
    # -( -80 - 90 ) = +170 deg = 2.967 rad > 1.6 -> clamp to 1.6
    assert positions[0] == pytest.approx(1.6, abs=1e-9)
    assert clamped[0] is True
    assert clamped[1] is False
    # clamp_to_limits False disables clamping.
    mapper_noclamp = JointMapper(MAPPING_FILE, clamp_to_limits=False)
    names, positions, clamped = mapper_noclamp.map_telemetry(telemetry_with([-80, 0, 0, 0, 0]))
    assert positions[0] == pytest.approx(170 * DEG, abs=1e-9)
    assert not any(clamped)
    # map_finger_angle convenience.
    assert mapper.map_finger_angle(2, 90.0) == pytest.approx(0.0, abs=1e-9)
    with pytest.raises(JointMappingError):
        mapper.map_finger_angle(9, 90.0)


def test_custom_mapping_multiple_joints_per_finger_and_alternate_telemetry_shape(tmp_path):
    data = {
        "version": 1,
        "state_source_field": "commanded_position",
        "base_frame": "palm",
        "angle_unit": "rad",
        "clamp_to_limits": True,
        "placeholder": False,
        "joints": [
            {"finger_id": 2, "finger_name": "index", "joint_name": "index_mcp", "direction": 1.0,
             "zero_offset_deg": 90.0, "offset_rad": 0.1, "lower_rad": -1.0, "upper_rad": 1.0},
            {"finger_id": 2, "finger_name": "index", "joint_name": "index_pip", "direction": 0.5,
             "zero_offset_deg": 90.0, "offset_rad": -0.2, "lower_rad": -0.02, "upper_rad": 2.0},
            {"finger_id": 1, "finger_name": "thumb", "joint_name": "thumb_joint", "direction": -1.0,
             "zero_offset_deg": 90.0, "offset_rad": 0.0},
        ],
    }
    path = tmp_path / "mapping.yaml"
    path.write_text(yaml.safe_dump(data), encoding="utf-8")
    mapper = JointMapper(path)
    assert not mapper.placeholder
    assert mapper.base_frame == "palm"
    assert mapper.joint_names == ["index_mcp", "index_pip", "thumb_joint"]
    # Finger 2 at 120 deg: (120-90)*deg = 0.5236; mcp = +0.1 + 0.5236 = 0.6236;
    # pip = 0.5*0.5236 - 0.2 = 0.0618.
    positions = mapper.map_telemetry_dict(telemetry_with([0, 120, 0, 0, 0]))
    assert positions["index_mcp"] == pytest.approx(30 * DEG + 0.1, abs=1e-9)
    assert positions["index_pip"] == pytest.approx(0.5 * 30 * DEG - 0.2, abs=1e-9)
    assert positions["thumb_joint"] == pytest.approx(90 * DEG, abs=1e-9)  # clamped to 1.5708
    # Alternate dict-shaped telemetry and missing-finger default.
    alt = {"fingers": {"2": {"commanded_position": 90.0}}}
    mapped = mapper.map_telemetry_dict(alt)
    assert mapped["index_mcp"] == pytest.approx(0.1, abs=1e-9)
    # Raw index_pip would be -0.2 but lower_rad = -0.02 clamps it.
    assert mapped["index_pip"] == pytest.approx(-0.02, abs=1e-9)
    assert mapped["thumb_joint"] == pytest.approx(0.0, abs=1e-9)  # missing -> default 0
    # Reading "estimated_position" fallback when commanded is absent.
    alt2 = {"fingers": [{"id": 2, "estimated_position": 90.0}]}
    assert mapper.map_telemetry_dict(alt2)["index_mcp"] == pytest.approx(0.1, abs=1e-9)


def test_independent_finger_motion_updates_only_its_joint():
    mapper = JointMapper(MAPPING_FILE)
    a = mapper.map_telemetry_dict(telemetry_with([150, 160, 160, 155, 150]))
    b = mapper.map_telemetry_dict(telemetry_with([150, 160, 160, 100, 150]))
    changed = [name for name in mapper.joint_names if abs(a[name] - b[name]) > 1e-9]
    assert changed == ["ring_joint"]  # finger 4 only
    assert b["ring_joint"] - a["ring_joint"] == pytest.approx((100 - 155) * -DEG, abs=1e-9)


def test_joint_mapper_error_handling(tmp_path):
    with pytest.raises(JointMappingError):
        JointMapper(tmp_path / "does_not_exist.yaml")
    bad_yaml = tmp_path / "bad.yaml"
    bad_yaml.write_text("joints: not-a-list\n", encoding="utf-8")
    with pytest.raises(JointMappingError):
        JointMapper(bad_yaml)
    minimal = tmp_path / "minimal.yaml"
    minimal.write_text("joints: []\n", encoding="utf-8")
    with pytest.raises(JointMappingError):
        JointMapper(minimal)
    dup = {
        "joints": [
            {"finger_id": 1, "joint_name": "same"},
            {"finger_id": 2, "joint_name": "same"},
        ]
    }
    minimal.write_text(yaml.safe_dump(dup), encoding="utf-8")
    with pytest.raises(JointMappingError):
        JointMapper(minimal)
    bad_unit = {"angle_unit": "deg", "joints": [{"finger_id": 1, "joint_name": "j"}]}
    minimal.write_text(yaml.safe_dump(bad_unit), encoding="utf-8")
    with pytest.raises(JointMappingError):
        JointMapper(minimal)
    bad_limits = {"joints": [{"finger_id": 1, "joint_name": "j", "lower_rad": 1.0, "upper_rad": 0.0}]}
    minimal.write_text(yaml.safe_dump(bad_limits), encoding="utf-8")
    with pytest.raises(JointMappingError):
        JointMapper(minimal)
    missing_field = {"joints": [{"finger_id": 1}]}
    minimal.write_text(yaml.safe_dump(missing_field), encoding="utf-8")
    with pytest.raises(JointMappingError):
        JointMapper(minimal)
    bad_number = {"joints": [{"finger_id": 1, "joint_name": "j", "direction": "left"}]}
    minimal.write_text(yaml.safe_dump(bad_number), encoding="utf-8")
    with pytest.raises(JointMappingError):
        JointMapper(minimal)


def test_ros_bridge_package_and_browser_assets_exist():
    pkg_xml = ET.parse(BRIDGE_ROOT / "package.xml").getroot()
    assert pkg_xml.findtext("name") == "modular_hand_bridge"
    assert pkg_xml.findtext("export/build_type") == "ament_python"
    setup_py = (BRIDGE_ROOT / "setup.py").read_text(encoding="utf-8")
    assert "joint_state_bridge = modular_hand_bridge.joint_state_bridge:main" in setup_py
    assert (BRIDGE_ROOT / "resource" / "modular_hand_bridge").is_file()
    node_src = (BRIDGE_ROOT / "modular_hand_bridge" / "joint_state_bridge.py").read_text(encoding="utf-8")
    assert "JointState" in node_src
    assert "/ws/twin" in node_src
    assert "HOLD" not in node_src or "hold" in node_src.lower()
    launch_src = (BRIDGE_ROOT / "launch" / "twin.launch.py").read_text(encoding="utf-8")
    assert "robot_state_publisher" in launch_src
    assert "rviz2" in launch_src
    assert (TWIN_DIR / "robot_description" / "config" / "twin.rviz").is_file()

    visual = TWIN_DIR / "visualization"
    for name in ("index.html", "styles.css", "twin.js", "three.min.js"):
        assert (visual / name).is_file(), name
    html = (visual / "index.html").read_text(encoding="utf-8")
    assert "three.min.js" in html and "twin.js" in html
    twin_js = (visual / "twin.js").read_text(encoding="utf-8")
    assert "/ws/twin" in twin_js
    assert "/api/twin/mapping" in twin_js
    assert "/api/twin/urdf" in twin_js
    assert "finger_id ?? f.id" in twin_js
    assert "SIMULATED DATA" in twin_js


def test_urdf_importer_parses_chains_meshes_and_rejects_bad_inputs(tmp_path):
    from digital_twin.urdf_importer import (
        UrdfImportError,
        build_joint_mapping_from_urdf,
        import_urdf_bundle,
        parse_urdf_summary,
        reset_imported_urdf,
    )

    sample_urdf = """<?xml version="1.0"?>
    <robot name="cad_hand">
      <link name="palm_base"><visual><geometry><mesh filename="package://cad_hand/meshes/palm.stl"/></geometry></visual></link>
      <link name="index_prox"><visual><geometry><box size="0.04 0.015 0.015"/></geometry></visual></link>
      <link name="index_dist"><visual><geometry><mesh filename="../meshes/distal.obj"/></geometry></visual></link>
      <link name="thumb_link"><visual><geometry><cylinder radius="0.008" length="0.04"/></geometry></visual></link>
      <joint name="index_mcp" type="revolute">
        <parent link="palm_base"/><child link="index_prox"/>
        <origin xyz="0.04 0.02 0" rpy="0 0 0"/><axis xyz="0 1 0"/>
        <limit lower="0.0" upper="1.4" effort="0.5" velocity="2.0"/>
      </joint>
      <joint name="distal_curl" type="revolute">
        <parent link="index_prox"/><child link="index_dist"/>
        <origin xyz="0.04 0 0" rpy="0 0 0"/><axis xyz="0 1 0"/>
        <limit lower="0.0" upper="1.2" effort="0.5" velocity="2.0"/>
      </joint>
      <joint name="thumb_flex" type="revolute">
        <parent link="palm_base"/><child link="thumb_link"/>
        <origin xyz="0.01 0.04 0" rpy="0 0 0.4"/><axis xyz="0 1 0"/>
        <limit lower="-0.5" upper="1.1" effort="0.5" velocity="2.0"/>
      </joint>
    </robot>"""

    summary = parse_urdf_summary(sample_urdf, available_meshes=["palm.stl"])
    assert summary["robot_name"] == "cad_hand"
    assert summary["base_frame"] == "palm_base"
    assert summary["link_count"] == 4
    assert summary["movable_joint_count"] == 3
    assert summary["resolved_meshes"] == ["palm.stl"]
    assert summary["missing_meshes"] == ["distal.obj"]

    mapping, _ = build_joint_mapping_from_urdf(sample_urdf, "robot_description/imported/active.urdf")
    by_j = {j["joint_name"]: j for j in mapping["joints"]}
    assert by_j["index_mcp"]["finger_id"] == 2
    # Inherited parent chain index_prox -> index_dist classifies distal_curl under finger 2.
    assert by_j["distal_curl"]["finger_id"] == 2
    assert by_j["thumb_flex"]["finger_id"] == 1

    # Stage full bundle in isolated tmp twin directory.
    (tmp_path / "robot_description" / "urdf").mkdir(parents=True)
    (tmp_path / "robot_description" / "urdf" / "modular_hand.urdf").write_text(URDF_FILE.read_text(encoding="utf-8"), encoding="utf-8")
    (tmp_path / "joint_mapping.yaml").write_text(MAPPING_FILE.read_text(encoding="utf-8"), encoding="utf-8")

    staged = import_urdf_bundle(
        sample_urdf,
        meshes=[("palm.stl", b"solid empty\nendsolid empty\n"), ("distal.obj", b"v 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 3\n")],
        twin_dir=tmp_path,
    )
    assert staged["imported"] is True
    assert staged["summary"]["missing_meshes"] == []
    assert (tmp_path / "robot_description" / "imported" / "active.urdf").is_file()
    assert (tmp_path / "robot_description" / "imported" / "meshes" / "palm.stl").is_file()

    mapper = JointMapper(staged["mapping_path"])
    assert not mapper.placeholder and mapper.base_frame == "palm_base"

    restored = reset_imported_urdf(twin_dir=tmp_path)
    assert restored["imported"] is False
    assert not (tmp_path / "imported_joint_mapping.yaml").exists()

    with pytest.raises(UrdfImportError):
        parse_urdf_summary('<robot xmlns:xacro="http://www.ros.org/wiki/xacro" name="x"><link name="a"/></robot>')
    with pytest.raises(UrdfImportError):
        import_urdf_bundle(sample_urdf, meshes=[("../../evil.stl", b"data")], twin_dir=tmp_path)


def test_imported_hand_urdf_bundle_and_coupled_mapping():
    from digital_twin.urdf_importer import parse_urdf_summary

    hand_dir = TWIN_DIR / "robot_description" / "hand_urdf"
    source_urdf = hand_dir / "hand_urdf.urdf"
    source_map = hand_dir / "joint_mapping.yaml"
    active_urdf = TWIN_DIR / "robot_description" / "imported" / "active.urdf"
    active_map = TWIN_DIR / "imported_joint_mapping.yaml"
    meshes_dir = TWIN_DIR / "robot_description" / "imported" / "meshes"

    assert source_urdf.is_file()
    assert source_map.is_file()
    assert active_urdf.is_file()
    assert active_map.is_file()

    avail_meshes = [p.name for p in meshes_dir.iterdir() if p.is_file()]
    summary = parse_urdf_summary(
        active_urdf.read_text(encoding="utf-8"),
        available_meshes=avail_meshes,
        url_prefix="/twin/description/imported/meshes",
    )
    assert summary["robot_name"] == "hand_urdf"
    assert summary["base_frame"] == "base_link"
    assert summary["link_count"] == 21
    assert summary["movable_joint_count"] == 15
    assert summary["fixed_joint_count"] == 5
    assert len(summary["resolved_meshes"]) == 21
    assert summary["missing_meshes"] == []

    mapper = JointMapper(active_map)
    assert mapper.placeholder is False
    assert mapper.base_frame == "base_link"
    assert len(mapper.joints) == 15
    by_j = {j.joint_name: j for j in mapper.joints}
    assert by_j["link22"].finger_id == 1 and by_j["link32"].finger_id == 1 and by_j["end_link5"].finger_id == 1
    assert by_j["link21"].finger_id == 2 and by_j["link31"].finger_id == 2 and by_j["end_link4"].finger_id == 2
    assert by_j["link23"].finger_id == 3 and by_j["link35"].finger_id == 3 and by_j["end_link1"].finger_id == 3
    assert by_j["link24"].finger_id == 4 and by_j["link34"].finger_id == 4 and by_j["end_link2"].finger_id == 4
    assert by_j["link25"].finger_id == 5 and by_j["link33"].finger_id == 5 and by_j["end_link3"].finger_id == 5

    # Open angles map to straight pose (0.0 rad) on all 15 joints.
    open_pos = mapper.map_telemetry_dict(telemetry_with([180, 180, 180, 180, 180]))
    for jname, angle in open_pos.items():
        assert angle == pytest.approx(0.0, abs=1e-5), jname

    # Closed angles hit each joint's exact URDF bend limit (link32/33/34/35 bend positive, others negative).
    closed_pos = mapper.map_telemetry_dict(telemetry_with([140, 140, 140, 140, 140]))
    expected_closed = {
        "link21": -0.872665, "link31": -0.785398, "end_link4": -1.570796,
        "link22": -0.872665, "link32": 0.785398, "end_link5": -1.570796,
        "link23": -0.872665, "link35": 0.785398, "end_link1": -1.570796,
        "link24": -0.872665, "link34": 0.785398, "end_link2": -1.570796,
        "link25": -0.872665, "link33": 0.785398, "end_link3": -1.570796,
    }
    for jname, exp in expected_closed.items():
        assert closed_pos[jname] == pytest.approx(exp, abs=1e-4), jname

    # Verify 3D collision model loads active hand_urdf and prevents finger overlap on CLOSE.
    from digital_twin.collision import load_active_collision_model

    model = load_active_collision_model(TWIN_DIR)
    assert model is not None
    open_clr = model.pairwise_clearances([180, 180, 180, 180, 180])
    assert min(open_clr.values()) > 0.04
    closed_clr = model.pairwise_clearances([140, 140, 140, 140, 140])
    assert min(closed_clr.values()) < 0.0  # unconstrained full close would overlap
    pos = [180.0, 180.0, 180.0, 180.0, 180.0]
    tgt = [140.0, 140.0, 140.0, 140.0, 140.0]
    for step in range(180):
        cand = [pos[i] + max(-1.2, min(1.2, tgt[i] - pos[i])) for i in range(5)]
        pos, _, _, mins_mm = model.resolve_step(pos, cand, [True] * 5, step_offset=step)
    assert min(mins_mm) >= 1.49
