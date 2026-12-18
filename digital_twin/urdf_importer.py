"""URDF inspector, joint-mapping generator, and importer for the digital twin.

Allows importing any standard URDF (.urdf) and optional CAD meshes (.stl, .obj,
.dae, .mtl) without modifying the firmware, dashboard controller protocol, or
default placeholder baseline used by unit tests.

Usage (CLI):
    python digital_twin/urdf_importer.py path/to/hand.urdf --meshes path/to/meshes
    python digital_twin/urdf_importer.py --reset
"""

from __future__ import annotations

import argparse
import base64
import math
import os
import re
import shutil
import sys
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Any, Dict, Iterable, List, Optional, Sequence, Tuple

import yaml

REPO_ROOT = Path(__file__).resolve().parents[1]
TWIN_DIR = REPO_ROOT / "digital_twin"
BRIDGE_ROOT = TWIN_DIR / "ros2_bridge"
if str(BRIDGE_ROOT) not in sys.path:
    sys.path.insert(0, str(BRIDGE_ROOT))

from modular_hand_bridge.joint_mapper import JointMapper, JointMappingError  # noqa: E402

MOVABLE_JOINT_TYPES = {"revolute", "continuous", "prismatic"}
ALLOWED_MESH_EXTS = {".stl", ".obj", ".dae", ".mtl"}
FINGER_KEYWORDS: List[Tuple[int, str, Tuple[str, ...]]] = [
    (1, "thumb", ("thumb", "pollex", "f1", "finger1", "finger_1", "s1")),
    (2, "index", ("index", "forefinger", "f2", "finger2", "finger_2", "s2")),
    (3, "middle", ("middle", "midfinger", "f3", "finger3", "finger_3", "s3")),
    (4, "ring", ("ring", "f4", "finger4", "finger_4", "s4")),
    (5, "little", ("little", "pinky", "small", "f5", "finger5", "finger_5", "s5")),
]
FINGER_NAME_BY_ID = {fid: name for fid, name, _ in FINGER_KEYWORDS}


class UrdfImportError(ValueError):
    """Raised when an uploaded/imported URDF or mapping fails validation."""


def active_mapping_path(twin_dir: Path = TWIN_DIR) -> Path:
    imported = twin_dir / "imported_joint_mapping.yaml"
    if imported.is_file():
        return imported
    return twin_dir / "joint_mapping.yaml"


def active_urdf_path(twin_dir: Path = TWIN_DIR) -> Tuple[Path, bool]:
    imported = twin_dir / "robot_description" / "imported" / "active.urdf"
    if imported.is_file():
        return imported, True
    return twin_dir / "robot_description" / "urdf" / "modular_hand.urdf", False


def _parse_vec(text: Optional[str], default: Sequence[float]) -> List[float]:
    if not text:
        return list(default)
    parts = [p for p in re.split(r"[\s,]+", text.strip()) if p]
    if len(parts) != len(default):
        return list(default)
    try:
        vals = [float(p) for p in parts]
    except ValueError:
        return list(default)
    return vals if all(math.isfinite(v) for v in vals) else list(default)


def _mesh_basename(filename: str) -> str:
    clean = str(filename or "").strip().replace("\\", "/")
    if not clean:
        return ""
    return clean.split("/")[-1]


def _sanitize_mesh_filename(name: str) -> str:
    raw = str(name or "").replace("\\", "/").strip()
    if not raw or ".." in raw.split("/") or raw.startswith("/") or ":" in raw:
        raise UrdfImportError(f"invalid mesh filename: {name!r}")
    base = raw.split("/")[-1].strip()
    if not base or base in (".", ".."):
        raise UrdfImportError(f"invalid mesh filename: {name!r}")
    ext = Path(base).suffix.lower()
    if ext not in ALLOWED_MESH_EXTS:
        raise UrdfImportError(f"unsupported mesh extension for {base!r}; allowed: {sorted(ALLOWED_MESH_EXTS)}")
    return base


def _validate_urdf_xml(urdf_xml: str) -> ET.Element:
    text = (urdf_xml or "").strip()
    if not text:
        raise UrdfImportError("URDF XML is empty")
    if "xmlns:xacro" in text or "<xacro:" in text:
        raise UrdfImportError(
            "Unexpanded Xacro detected. Expand it to plain URDF first (e.g. `xacro hand.xacro > hand.urdf`)."
        )
    try:
        root = ET.fromstring(text)
    except ET.ParseError as exc:
        raise UrdfImportError(f"Invalid URDF XML: {exc}") from exc
    if root.tag != "robot":
        raise UrdfImportError(f"Expected <robot> root tag, got <{root.tag}>")
    if not root.findall("link"):
        raise UrdfImportError("URDF defines no <link> elements")
    return root


def _build_chain_index(
    links: Sequence[str],
    joints: Sequence[Dict[str, Any]],
) -> Tuple[str, Dict[str, List[str]]]:
    children = {j["child"] for j in joints if j["child"]}
    roots = [name for name in links if name not in children]
    base_frame = roots[0] if roots else (links[0] if links else "hand_base")
    parent_map: Dict[str, Tuple[str, str]] = {j["child"]: (j["parent"], j["name"]) for j in joints if j["child"]}
    ancestors: Dict[str, List[str]] = {}
    for link in links:
        trail: List[str] = [link]
        cur = link
        seen = {cur}
        while cur in parent_map:
            par, jname = parent_map[cur]
            trail.append(jname)
            trail.append(par)
            if par in seen:
                break
            seen.add(par)
            cur = par
        ancestors[link] = trail
    return base_frame, ancestors


def _classify_joint_finger(
    joint_info: Dict[str, Any],
    ancestors: Sequence[str],
    branch_map: Dict[str, int],
) -> int:
    tokens = [joint_info["name"], joint_info["child"], *ancestors]
    for tok in tokens:
        low = str(tok).lower()
        for fid, _fname, kws in FINGER_KEYWORDS:
            for kw in kws:
                if re.search(rf"(^|[^a-z0-9]){re.escape(kw)}([^a-z0-9]|$)", low) or kw in low:
                    return fid
    # Fallback by top-level kinematic branch below base frame (assign 1..5 in order).
    top = ancestors[-2] if len(ancestors) >= 2 else joint_info["child"]
    if top not in branch_map:
        branch_map[top] = min(5, len(branch_map) + 1)
    return branch_map[top]


def parse_urdf_summary(
    urdf_xml: str,
    available_meshes: Optional[Iterable[str]] = None,
    url_prefix: str = "/twin/description/meshes",
    fallback_mesh_dir: Optional[Path] = None,
) -> Dict[str, Any]:
    """Inspect a URDF and return links, joints, kinematic chains, and mesh status."""
    root = _validate_urdf_xml(urdf_xml)
    robot_name = root.attrib.get("name", "robot").strip() or "robot"

    avail_lookup: Dict[str, str] = {}
    if available_meshes is not None:
        for m in available_meshes:
            b = _mesh_basename(m)
            if b:
                avail_lookup[b.lower()] = b
    fallback_lookup: Dict[str, str] = {}
    if fallback_mesh_dir and fallback_mesh_dir.is_dir():
        for p in fallback_mesh_dir.iterdir():
            if p.is_file() and p.suffix.lower() in ALLOWED_MESH_EXTS:
                fallback_lookup[p.name.lower()] = p.name

    links: List[Dict[str, Any]] = []
    link_names: List[str] = []
    mesh_refs: Dict[str, Dict[str, Any]] = {}
    primitive_count = 0

    for link_el in root.findall("link"):
        lname = link_el.attrib.get("name", "").strip()
        if not lname:
            continue
        link_names.append(lname)
        visuals: List[Dict[str, Any]] = []
        for vis in link_el.findall("visual"):
            geom = vis.find("geometry")
            if geom is None:
                continue
            mesh_el = geom.find("mesh")
            if mesh_el is not None:
                raw_file = mesh_el.attrib.get("filename", "")
                base = _mesh_basename(raw_file)
                scale = _parse_vec(mesh_el.attrib.get("scale"), [1.0, 1.0, 1.0])
                resolved_url = None
                found = False
                if base.lower() in avail_lookup:
                    found = True
                    resolved_url = f"{url_prefix.rstrip('/')}/{avail_lookup[base.lower()]}"
                elif base.lower() in fallback_lookup:
                    found = True
                    resolved_url = f"/twin/description/meshes/{fallback_lookup[base.lower()]}"
                if base and base not in mesh_refs:
                    mesh_refs[base] = {
                        "filename": base,
                        "raw_path": raw_file,
                        "ext": Path(base).suffix.lower(),
                        "resolved": found,
                        "url": resolved_url,
                    }
                visuals.append({"kind": "mesh", "filename": base, "url": resolved_url, "scale": scale})
                continue
            for prim in ("box", "cylinder", "sphere"):
                pel = geom.find(prim)
                if pel is not None:
                    primitive_count += 1
                    visuals.append({"kind": prim, **pel.attrib})
                    break
        links.append(
            {
                "name": lname,
                "visual_count": len(visuals),
                "has_inertial": link_el.find("inertial") is not None,
                "has_collision": link_el.find("collision") is not None,
                "visuals": visuals,
            }
        )

    joints: List[Dict[str, Any]] = []
    for j_el in root.findall("joint"):
        jname = j_el.attrib.get("name", "").strip()
        jtype = j_el.attrib.get("type", "fixed").strip().lower()
        parent_el = j_el.find("parent")
        child_el = j_el.find("child")
        parent = parent_el.attrib.get("link", "").strip() if parent_el is not None else ""
        child = child_el.attrib.get("link", "").strip() if child_el is not None else ""
        origin_el = j_el.find("origin")
        xyz = _parse_vec(origin_el.attrib.get("xyz") if origin_el is not None else None, [0.0, 0.0, 0.0])
        rpy = _parse_vec(origin_el.attrib.get("rpy") if origin_el is not None else None, [0.0, 0.0, 0.0])
        axis_el = j_el.find("axis")
        axis = _parse_vec(axis_el.attrib.get("xyz") if axis_el is not None else None, [1.0, 0.0, 0.0])
        limit_el = j_el.find("limit")
        lower: Optional[float] = None
        upper: Optional[float] = None
        effort: Optional[float] = None
        velocity: Optional[float] = None
        if limit_el is not None:
            for attr, target in (("lower", "lower"), ("upper", "upper"), ("effort", "effort"), ("velocity", "velocity")):
                raw = limit_el.attrib.get(attr)
                if raw is not None:
                    try:
                        val = float(raw)
                        if math.isfinite(val):
                            if target == "lower":
                                lower = val
                            elif target == "upper":
                                upper = val
                            elif target == "effort":
                                effort = val
                            else:
                                velocity = val
                    except ValueError:
                        pass
        mimic_el = j_el.find("mimic")
        mimic = None
        if mimic_el is not None and mimic_el.attrib.get("joint"):
            mimic = {
                "joint": mimic_el.attrib["joint"],
                "multiplier": float(mimic_el.attrib.get("multiplier", 1.0)),
                "offset": float(mimic_el.attrib.get("offset", 0.0)),
            }
        joints.append(
            {
                "name": jname,
                "type": jtype,
                "movable": jtype in MOVABLE_JOINT_TYPES,
                "parent": parent,
                "child": child,
                "xyz": xyz,
                "rpy": rpy,
                "axis": axis,
                "lower_rad": lower,
                "upper_rad": upper,
                "effort": effort,
                "velocity": velocity,
                "mimic": mimic,
            }
        )

    base_frame, ancestors = _build_chain_index(link_names, joints)
    branch_map: Dict[str, int] = {}
    for j in joints:
        if j["movable"]:
            j["finger_id"] = _classify_joint_finger(j, ancestors.get(j["child"], []), branch_map)
            j["finger_name"] = FINGER_NAME_BY_ID.get(j["finger_id"], f"finger_{j['finger_id']}")
        else:
            j["finger_id"] = None
            j["finger_name"] = None

    movable_joints = [j for j in joints if j["movable"]]
    fixed_joints = [j for j in joints if not j["movable"]]
    missing_meshes = [m["filename"] for m in mesh_refs.values() if not m["resolved"]]
    resolved_meshes = [m["filename"] for m in mesh_refs.values() if m["resolved"]]

    return {
        "robot_name": robot_name,
        "base_frame": base_frame,
        "link_count": len(links),
        "joint_count": len(joints),
        "movable_joint_count": len(movable_joints),
        "fixed_joint_count": len(fixed_joints),
        "primitive_visual_count": primitive_count,
        "uses_meshes": bool(mesh_refs),
        "meshes": list(mesh_refs.values()),
        "resolved_meshes": resolved_meshes,
        "missing_meshes": missing_meshes,
        "links": links,
        "joints": joints,
    }


def build_joint_mapping_from_urdf(
    urdf_xml: str,
    urdf_rel_path: str,
    placeholder: bool = False,
) -> Tuple[Dict[str, Any], Dict[str, Any]]:
    """Build a valid joint_mapping dictionary + parsed URDF summary."""
    summary = parse_urdf_summary(urdf_xml)
    movable = [j for j in summary["joints"] if j["movable"]]
    if not movable:
        raise UrdfImportError(
            "URDF contains no movable joints (expected at least one revolute, continuous, or prismatic joint)"
        )

    mapped_joints: List[Dict[str, Any]] = []
    for j in movable:
        lo = j["lower_rad"]
        hi = j["upper_rad"]
        if j["type"] == "continuous" and (lo is None or hi is None):
            lo, hi = -math.pi, math.pi
        elif lo is None or hi is None:
            lo = -1.6 if lo is None else lo
            hi = 1.6 if hi is None else hi
        if lo >= hi:
            hi = lo + 0.01
        mid = 0.5 * (lo + hi)
        span = hi - lo
        # Map servo range [0..180 deg] around 90 deg linearly onto [upper..lower].
        direction = round(-(span / math.pi), 4) if span > 1e-4 else -1.0
        mapped_joints.append(
            {
                "finger_id": int(j["finger_id"]),
                "finger_name": j["finger_name"] or f"finger_{j['finger_id']}",
                "joint_name": j["name"],
                "direction": direction,
                "zero_offset_deg": 90.0,
                "offset_rad": round(mid, 6),
                "lower_rad": round(lo, 6),
                "upper_rad": round(hi, 6),
            }
        )

    mapping = {
        "version": 1,
        "state_source_field": "commanded_position",
        "robot_description": urdf_rel_path,
        "base_frame": summary["base_frame"],
        "joint_state_topic": "/joint_states",
        "angle_unit": "rad",
        "clamp_to_limits": True,
        "placeholder": bool(placeholder),
        "joints": mapped_joints,
    }
    return mapping, summary


def import_urdf_bundle(
    urdf_xml: str,
    meshes: Optional[Sequence[Tuple[str, bytes]]] = None,
    mapping_yaml_text: Optional[str] = None,
    twin_dir: Path = TWIN_DIR,
) -> Dict[str, Any]:
    """Validate and stage an imported URDF + optional meshes for browser & ROS 2."""
    imported_dir = twin_dir / "robot_description" / "imported"
    meshes_dir = imported_dir / "meshes"
    active_urdf = imported_dir / "active.urdf"
    mapping_file = twin_dir / "imported_joint_mapping.yaml"

    # Validate XML and mesh filenames before mutating disk.
    _validate_urdf_xml(urdf_xml)
    clean_meshes: List[Tuple[str, bytes]] = []
    for raw_name, payload in meshes or ():
        clean_name = _sanitize_mesh_filename(raw_name)
        clean_meshes.append((clean_name, payload))

    if mapping_yaml_text is not None and mapping_yaml_text.strip():
        try:
            custom_map = yaml.safe_load(mapping_yaml_text)
        except yaml.YAMLError as exc:
            raise UrdfImportError(f"Invalid mapping YAML: {exc}") from exc
        if not isinstance(custom_map, dict):
            raise UrdfImportError("Mapping YAML root must be a mapping")
        custom_map["robot_description"] = "robot_description/imported/active.urdf"
        custom_map["placeholder"] = False
        mapping = custom_map
        summary = parse_urdf_summary(
            urdf_xml,
            available_meshes=[m[0] for m in clean_meshes],
            url_prefix="/twin/description/imported/meshes",
            fallback_mesh_dir=twin_dir / "robot_description" / "meshes",
        )
    else:
        mapping, _ = build_joint_mapping_from_urdf(
            urdf_xml, "robot_description/imported/active.urdf", placeholder=False
        )
        summary = parse_urdf_summary(
            urdf_xml,
            available_meshes=[m[0] for m in clean_meshes],
            url_prefix="/twin/description/imported/meshes",
            fallback_mesh_dir=twin_dir / "robot_description" / "meshes",
        )

    # Validate resulting mapping against JointMapper rules before replacing disk files.
    tmp_map = twin_dir / ".imported_joint_mapping.tmp.yaml"
    tmp_map.write_text(yaml.safe_dump(mapping, sort_keys=False), encoding="utf-8")
    try:
        JointMapper(tmp_map)
    except JointMappingError as exc:
        tmp_map.unlink(missing_ok=True)
        raise UrdfImportError(str(exc)) from exc

    imported_dir.mkdir(parents=True, exist_ok=True)
    if meshes_dir.exists():
        shutil.rmtree(meshes_dir)
    meshes_dir.mkdir(parents=True, exist_ok=True)

    for cname, payload in clean_meshes:
        (meshes_dir / cname).write_bytes(payload)
    active_urdf.write_text(urdf_xml.strip() + "\n", encoding="utf-8")
    tmp_map.replace(mapping_file)

    return {
        "ok": True,
        "imported": True,
        "urdf_url": "/twin/description/imported/active.urdf",
        "urdf_path": str(active_urdf),
        "mapping_path": str(mapping_file),
        "mapping": mapping,
        "summary": summary,
    }


def reset_imported_urdf(twin_dir: Path = TWIN_DIR) -> Dict[str, Any]:
    """Remove imported URDF/meshes and restore the placeholder description."""
    imported_dir = twin_dir / "robot_description" / "imported"
    mapping_file = twin_dir / "imported_joint_mapping.yaml"
    if imported_dir.exists():
        shutil.rmtree(imported_dir)
    mapping_file.unlink(missing_ok=True)
    default_urdf = twin_dir / "robot_description" / "urdf" / "modular_hand.urdf"
    default_map = yaml.safe_load((twin_dir / "joint_mapping.yaml").read_text(encoding="utf-8"))
    summary = parse_urdf_summary(
        default_urdf.read_text(encoding="utf-8"),
        fallback_mesh_dir=twin_dir / "robot_description" / "meshes",
    )
    return {
        "ok": True,
        "imported": False,
        "urdf_url": "/twin/description/urdf/modular_hand.urdf",
        "mapping": default_map,
        "summary": summary,
    }


def decode_meshes_payload(items: Any) -> List[Tuple[str, bytes]]:
    if not items:
        return []
    if not isinstance(items, list):
        raise UrdfImportError("meshes must be a list of {name, content_b64}")
    out: List[Tuple[str, bytes]] = []
    for item in items:
        if not isinstance(item, dict) or not item.get("name") or not item.get("content_b64"):
            raise UrdfImportError("each mesh item requires 'name' and 'content_b64'")
        try:
            raw = base64.b64decode(str(item["content_b64"]), validate=True)
        except Exception as exc:
            raise UrdfImportError(f"invalid base64 data for mesh {item.get('name')!r}") from exc
        out.append((str(item["name"]), raw))
    return out


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = argparse.ArgumentParser(description="Import and inspect a URDF model for the digital twin.")
    parser.add_argument("urdf", nargs="?", help="Path to .urdf file")
    parser.add_argument("--meshes", help="Directory containing .stl/.obj/.dae mesh files")
    parser.add_argument("--mapping", help="Optional custom joint_mapping.yaml")
    parser.add_argument("--reset", action="store_true", help="Reset to built-in placeholder URDF")
    args = parser.parse_args(argv)

    if args.reset:
        res = reset_imported_urdf()
        print(f"Reset to placeholder URDF ({res['summary']['robot_name']}, {res['summary']['movable_joint_count']} movable joints).")
        return 0

    if not args.urdf:
        parser.error("provide a URDF file path or --reset")

    urdf_path = Path(args.urdf)
    if not urdf_path.is_file():
        raise SystemExit(f"URDF not found: {urdf_path}")

    mesh_dir = Path(args.meshes) if args.meshes else urdf_path.parent
    mesh_blobs: List[Tuple[str, bytes]] = []
    if mesh_dir.is_dir():
        for root_dir, _, files in os.walk(mesh_dir):
            for fname in files:
                p = Path(root_dir) / fname
                if p.suffix.lower() in ALLOWED_MESH_EXTS:
                    mesh_blobs.append((p.name, p.read_bytes()))

    mapping_text = Path(args.mapping).read_text(encoding="utf-8") if args.mapping else None
    result = import_urdf_bundle(
        urdf_path.read_text(encoding="utf-8"),
        meshes=mesh_blobs,
        mapping_yaml_text=mapping_text,
    )
    s = result["summary"]
    print(f"Imported robot '{s['robot_name']}' -> {result['urdf_path']}")
    print(f"  Base link : {s['base_frame']}")
    print(f"  Links     : {s['link_count']} | Joints: {s['joint_count']} ({s['movable_joint_count']} movable, {s['fixed_joint_count']} fixed)")
    print(f"  Meshes    : {len(s['resolved_meshes'])} resolved, {len(s['missing_meshes'])} missing")
    if s["missing_meshes"]:
        print(f"  Missing   : {', '.join(s['missing_meshes'])}")
    print("  Mapped joints:")
    for j in result["mapping"]["joints"]:
        print(f"    - {j['joint_name']} -> finger {j['finger_id']} ({j['finger_name']}) [{j['lower_rad']}..{j['upper_rad']} rad]")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
