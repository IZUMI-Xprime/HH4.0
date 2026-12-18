"""Real-time 3D kinematic finger collision avoidance derived from the active URDF.

Loads the active URDF (imported CAD model or placeholder) and its JointMapper,
approximates each movable finger link by a 3D capsule built from its STL/OBJ/
primitive visual geometry, and constrains multi-finger servo trajectories so
available fingers maintain a configurable minimum surface clearance without
interpenetrating.
"""

from __future__ import annotations

import math
import re
import struct
import sys
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, Iterable, List, Optional, Sequence, Tuple

TWIN_DIR = Path(__file__).resolve().parent
BRIDGE_ROOT = TWIN_DIR / "ros2_bridge"
if str(BRIDGE_ROOT) not in sys.path:
    sys.path.insert(0, str(BRIDGE_ROOT))

from digital_twin.urdf_importer import active_mapping_path, active_urdf_path  # noqa: E402
from modular_hand_bridge.joint_mapper import JointMapper, JointMapping  # noqa: E402

Vec3 = Tuple[float, float, float]
Mat3 = Tuple[Vec3, Vec3, Vec3]

DEFAULT_MIN_CLEARANCE_M = 0.0015  # 1.5 mm surface-to-surface safety margin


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


def _rpy_matrix(roll: float, pitch: float, yaw: float) -> Mat3:
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return (
        (cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr),
        (sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr),
        (-sp, cp * sr, cp * cr),
    )


def _axis_angle_matrix(axis: Vec3, angle: float) -> Mat3:
    if abs(angle) < 1e-12:
        return ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))
    x, y, z = axis
    norm = math.sqrt(x * x + y * y + z * z)
    if norm < 1e-12:
        return ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))
    x, y, z = x / norm, y / norm, z / norm
    c, s = math.cos(angle), math.sin(angle)
    t = 1.0 - c
    return (
        (t * x * x + c, t * x * y - s * z, t * x * z + s * y),
        (t * x * y + s * z, t * y * y + c, t * y * z - s * x),
        (t * x * z - s * y, t * y * z + s * x, t * z * z + c),
    )


def _mat_mul(a: Mat3, b: Mat3) -> Mat3:
    return (
        (
            a[0][0] * b[0][0] + a[0][1] * b[1][0] + a[0][2] * b[2][0],
            a[0][0] * b[0][1] + a[0][1] * b[1][1] + a[0][2] * b[2][1],
            a[0][0] * b[0][2] + a[0][1] * b[1][2] + a[0][2] * b[2][2],
        ),
        (
            a[1][0] * b[0][0] + a[1][1] * b[1][0] + a[1][2] * b[2][0],
            a[1][0] * b[0][1] + a[1][1] * b[1][1] + a[1][2] * b[2][1],
            a[1][0] * b[0][2] + a[1][1] * b[1][2] + a[1][2] * b[2][2],
        ),
        (
            a[2][0] * b[0][0] + a[2][1] * b[1][0] + a[2][2] * b[2][0],
            a[2][0] * b[0][1] + a[2][1] * b[1][1] + a[2][2] * b[2][1],
            a[2][0] * b[0][2] + a[2][1] * b[1][2] + a[2][2] * b[2][2],
        ),
    )


def _xform_point(pos: Vec3, mat: Mat3, pt: Vec3) -> Vec3:
    return (
        pos[0] + mat[0][0] * pt[0] + mat[0][1] * pt[1] + mat[0][2] * pt[2],
        pos[1] + mat[1][0] * pt[0] + mat[1][1] * pt[1] + mat[1][2] * pt[2],
        pos[2] + mat[2][0] * pt[0] + mat[2][1] * pt[1] + mat[2][2] * pt[2],
    )


def _point_segment_dist(pt: Vec3, a: Vec3, b: Vec3) -> float:
    abx, aby, abz = b[0] - a[0], b[1] - a[1], b[2] - a[2]
    apx, apy, apz = pt[0] - a[0], pt[1] - a[1], pt[2] - a[2]
    denom = abx * abx + aby * aby + abz * abz
    if denom <= 1e-14:
        return math.sqrt(apx * apx + apy * apy + apz * apz)
    t = max(0.0, min(1.0, (apx * abx + apy * aby + apz * abz) / denom))
    dx, dy, dz = pt[0] - (a[0] + t * abx), pt[1] - (a[1] + t * aby), pt[2] - (a[2] + t * abz)
    return math.sqrt(dx * dx + dy * dy + dz * dz)


def _segment_segment_dist(a1: Vec3, b1: Vec3, a2: Vec3, b2: Vec3) -> float:
    ux, uy, uz = b1[0] - a1[0], b1[1] - a1[1], b1[2] - a1[2]
    vx, vy, vz = b2[0] - a2[0], b2[1] - a2[1], b2[2] - a2[2]
    wx, wy, wz = a1[0] - a2[0], a1[1] - a2[1], a1[2] - a2[2]
    a = ux * ux + uy * uy + uz * uz
    b = ux * vx + uy * vy + uz * vz
    c = vx * vx + vy * vy + vz * vz
    d = ux * wx + uy * wy + uz * wz
    e = vx * wx + vy * wy + vz * wz
    denom = a * c - b * b

    if denom < 1e-12:
        sn, sd, tn, td = 0.0, 1.0, e, c
    else:
        sn = b * e - c * d
        tn = a * e - b * d
        sd = denom
        td = denom
        if sn < 0.0:
            sn, tn, td = 0.0, e, c
        elif sn > sd:
            sn, tn, td = sd, e + b, c

    if tn < 0.0:
        tn = 0.0
        if -d < 0.0:
            sn = 0.0
        elif -d > a:
            sn = sd
        else:
            sn, sd = -d, a
    elif tn > td:
        tn = td
        if (-d + b) < 0.0:
            sn = 0.0
        elif (-d + b) > a:
            sn = sd
        else:
            sn, sd = (-d + b), a

    sc = 0.0 if abs(sn) < 1e-12 else sn / sd
    tc = 0.0 if abs(tn) < 1e-12 else tn / td
    dx = wx + sc * ux - tc * vx
    dy = wy + sc * uy - tc * vy
    dz = wz + sc * uz - tc * vz
    return math.sqrt(dx * dx + dy * dy + dz * dz)


def _load_stl_points(path: Path) -> List[Vec3]:
    data = path.read_bytes()
    if len(data) < 15:
        return []
    pts: List[Vec3] = []
    if len(data) >= 84:
        tri_count = struct.unpack("<I", data[80:84])[0]
        if 84 + tri_count * 50 == len(data):
            stride = max(1, tri_count // 400)
            for i in range(0, tri_count, stride):
                off = 84 + i * 50 + 12
                v = struct.unpack("<9f", data[off : off + 36])
                pts.append((v[0], v[1], v[2]))
                pts.append((v[3], v[4], v[5]))
                pts.append((v[6], v[7], v[8]))
            return pts
    text = data.decode("utf-8", errors="ignore")
    for m in re.finditer(
        r"vertex\s+([-+]?\d*\.?\d+(?:[eE][-+]?\d+)?)\s+([-+]?\d*\.?\d+(?:[eE][-+]?\d+)?)\s+([-+]?\d*\.?\d+(?:[eE][-+]?\d+)?)",
        text,
    ):
        pts.append((float(m.group(1)), float(m.group(2)), float(m.group(3))))
    return pts


def _load_obj_points(path: Path) -> List[Vec3]:
    pts: List[Vec3] = []
    for raw in path.read_text(encoding="utf-8", errors="ignore").splitlines():
        parts = raw.strip().split()
        if len(parts) >= 4 and parts[0] == "v":
            try:
                pts.append((float(parts[1]), float(parts[2]), float(parts[3])))
            except ValueError:
                pass
    return pts


def _capsule_from_points(pts: Sequence[Vec3]) -> Optional[Tuple[Vec3, Vec3, float]]:
    if not pts:
        return None
    xs = [p[0] for p in pts]
    ys = [p[1] for p in pts]
    zs = [p[2] for p in pts]
    spans = (max(xs) - min(xs), max(ys) - min(ys), max(zs) - min(zs))
    major = max(range(3), key=lambda k: spans[k])
    coords = sorted(p[major] for p in pts)
    lo = coords[int(0.05 * (len(coords) - 1))]
    hi = coords[int(0.95 * (len(coords) - 1))]
    span = hi - lo
    if span < 1e-5:
        cx = 0.5 * (min(xs) + max(xs))
        cy = 0.5 * (min(ys) + max(ys))
        cz = 0.5 * (min(zs) + max(zs))
        rad = max(0.003, 0.5 * max(spans))
        return ((cx, cy, cz), (cx, cy, cz), rad)

    bot = [p for p in pts if p[major] <= lo + 0.35 * span]
    top = [p for p in pts if p[major] >= lo + 0.65 * span]
    if not bot:
        bot = list(pts)
    if not top:
        top = list(pts)
    inset = min(0.005, 0.2 * span)
    c_bot = [sum(p[k] for p in bot) / len(bot) for k in range(3)]
    c_top = [sum(p[k] for p in top) / len(top) for k in range(3)]
    c_bot[major] = lo + inset
    c_top[major] = hi - inset
    p0: Vec3 = (c_bot[0], c_bot[1], c_bot[2])
    p1: Vec3 = (c_top[0], c_top[1], c_top[2])
    dists = sorted(_point_segment_dist(p, p0, p1) for p in pts)
    rad = max(0.002, dists[int(0.90 * (len(dists) - 1))])
    return (p0, p1, rad)


@dataclass(frozen=True)
class _JointNode:
    name: str
    joint_type: str
    parent: str
    child: str
    xyz: Vec3
    origin_mat: Mat3
    axis: Vec3
    mapping: Optional[JointMapping]


class FingerCollisionAvoidance:
    """Pairwise 3D capsule collision checker and step solver for 5-finger hands."""

    def __init__(
        self,
        urdf_path: Path,
        mapping_path: Path,
        mesh_dirs: Sequence[Path] = (),
        min_clearance_m: float = DEFAULT_MIN_CLEARANCE_M,
    ) -> None:
        self.urdf_path = Path(urdf_path)
        self.mapping_path = Path(mapping_path)
        self.min_clearance_m = max(0.0, float(min_clearance_m))
        self.mapper = JointMapper(self.mapping_path)
        self._mesh_dirs = [Path(d) for d in mesh_dirs if Path(d).is_dir()]

        root = ET.fromstring(self.urdf_path.read_text(encoding="utf-8"))
        self._link_capsules: Dict[str, List[Tuple[Vec3, Vec3, float]]] = {}
        for link_el in root.findall("link"):
            lname = link_el.attrib.get("name", "").strip()
            if not lname:
                continue
            caps: List[Tuple[Vec3, Vec3, float]] = []
            for vis in link_el.findall("visual"):
                geom = vis.find("geometry")
                if geom is None:
                    continue
                origin_el = vis.find("origin")
                vxyz = tuple(_parse_vec(origin_el.attrib.get("xyz") if origin_el is not None else None, [0.0, 0.0, 0.0]))
                vrpy = _parse_vec(origin_el.attrib.get("rpy") if origin_el is not None else None, [0.0, 0.0, 0.0])
                vmat = _rpy_matrix(vrpy[0], vrpy[1], vrpy[2])
                cap = self._capsule_from_visual(geom, vxyz, vmat)  # type: ignore[arg-type]
                if cap is not None:
                    caps.append(cap)
            if caps:
                self._link_capsules[lname] = caps

        map_by_joint: Dict[str, JointMapping] = {j.joint_name: j for j in self.mapper.joints}
        self._children: Dict[str, List[_JointNode]] = {}
        child_links = set()
        link_names = [el.attrib.get("name", "").strip() for el in root.findall("link") if el.attrib.get("name", "").strip()]
        for j_el in root.findall("joint"):
            jname = j_el.attrib.get("name", "").strip()
            jtype = j_el.attrib.get("type", "fixed").strip().lower()
            p_el = j_el.find("parent")
            c_el = j_el.find("child")
            if not jname or p_el is None or c_el is None:
                continue
            parent = p_el.attrib.get("link", "").strip()
            child = c_el.attrib.get("link", "").strip()
            child_links.add(child)
            o_el = j_el.find("origin")
            xyz = tuple(_parse_vec(o_el.attrib.get("xyz") if o_el is not None else None, [0.0, 0.0, 0.0]))
            rpy = _parse_vec(o_el.attrib.get("rpy") if o_el is not None else None, [0.0, 0.0, 0.0])
            ax_el = j_el.find("axis")
            axis = tuple(_parse_vec(ax_el.attrib.get("xyz") if ax_el is not None else None, [1.0, 0.0, 0.0]))
            node = _JointNode(
                name=jname,
                joint_type=jtype,
                parent=parent,
                child=child,
                xyz=xyz,  # type: ignore[arg-type]
                origin_mat=_rpy_matrix(rpy[0], rpy[1], rpy[2]),
                axis=axis,  # type: ignore[arg-type]
                mapping=map_by_joint.get(jname),
            )
            self._children.setdefault(parent, []).append(node)

        roots = [n for n in link_names if n not in child_links]
        self.base_frame = roots[0] if roots else self.mapper.base_frame

        # Build independent per-finger subtrees from base_frame so updating one
        # finger only evaluates that finger's kinematic branch.
        self._finger_roots: Dict[int, Tuple[Vec3, Mat3, List[_JointNode]]] = {}
        self._build_finger_branches()

    def _resolve_mesh_file(self, raw_filename: str) -> Optional[Path]:
        base = str(raw_filename or "").strip().replace("\\", "/").split("/")[-1]
        if not base:
            return None
        for d in self._mesh_dirs:
            cand = d / base
            if cand.is_file():
                return cand
            for p in d.iterdir():
                if p.is_file() and p.name.lower() == base.lower():
                    return p
        return None

    def _capsule_from_visual(
        self, geom: ET.Element, vxyz: Vec3, vmat: Mat3
    ) -> Optional[Tuple[Vec3, Vec3, float]]:
        mesh_el = geom.find("mesh")
        if mesh_el is not None:
            mpath = self._resolve_mesh_file(mesh_el.attrib.get("filename", ""))
            if mpath is None:
                return None
            scale = _parse_vec(mesh_el.attrib.get("scale"), [1.0, 1.0, 1.0])
            ext = mpath.suffix.lower()
            raw_pts = _load_stl_points(mpath) if ext == ".stl" else (_load_obj_points(mpath) if ext == ".obj" else [])
            if not raw_pts:
                return None
            xformed = [
                _xform_point(vxyz, vmat, (p[0] * scale[0], p[1] * scale[1], p[2] * scale[2]))
                for p in raw_pts
            ]
            return _capsule_from_points(xformed)

        box_el = geom.find("box")
        if box_el is not None:
            sz = _parse_vec(box_el.attrib.get("size"), [0.02, 0.02, 0.02])
            major = max(range(3), key=lambda k: sz[k])
            other = [sz[k] for k in range(3) if k != major]
            rad = max(0.002, 0.5 * max(other))
            half = max(0.0, 0.5 * sz[major] - rad)
            p0 = [0.0, 0.0, 0.0]
            p1 = [0.0, 0.0, 0.0]
            p0[major] = -half
            p1[major] = half
            return (_xform_point(vxyz, vmat, tuple(p0)), _xform_point(vxyz, vmat, tuple(p1)), rad)  # type: ignore[arg-type]

        cyl_el = geom.find("cylinder")
        if cyl_el is not None:
            r = float(cyl_el.attrib.get("radius", 0.008))
            length = float(cyl_el.attrib.get("length", 0.02))
            half = 0.5 * length
            return (_xform_point(vxyz, vmat, (0.0, 0.0, -half)), _xform_point(vxyz, vmat, (0.0, 0.0, half)), r)

        sph_el = geom.find("sphere")
        if sph_el is not None:
            r = float(sph_el.attrib.get("radius", 0.01))
            return (vxyz, vxyz, r)
        return None

    def _subtree_finger_ids(self, link: str) -> set[int]:
        fids: set[int] = set()
        for node in self._children.get(link, []):
            if node.mapping is not None:
                fids.add(node.mapping.finger_id)
            fids |= self._subtree_finger_ids(node.child)
        return fids

    def _build_finger_branches(self) -> None:
        id_mat: Mat3 = ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))

        def walk(link: str, pos: Vec3, mat: Mat3) -> None:
            for node in self._children.get(link, []):
                fids = self._subtree_finger_ids(node.child)
                if node.mapping is not None:
                    fids.add(node.mapping.finger_id)
                if len(fids) == 1 and node.joint_type == "fixed":
                    next_pos = _xform_point(pos, mat, node.xyz)
                    next_mat = _mat_mul(mat, node.origin_mat)
                    # Record root once fixed chain enters the single-finger branch.
                    fid = next(iter(fids))
                    if fid not in self._finger_roots:
                        self._finger_roots[fid] = (next_pos, next_mat, self._children.get(node.child, []))
                        continue
                    walk(node.child, next_pos, next_mat)
                elif len(fids) == 1 and node.mapping is not None:
                    fid = node.mapping.finger_id
                    if fid not in self._finger_roots:
                        self._finger_roots[fid] = (pos, mat, [node])
                elif fids:
                    next_pos = _xform_point(pos, mat, node.xyz)
                    next_mat = _mat_mul(mat, node.origin_mat)
                    walk(node.child, next_pos, next_mat)

        walk(self.base_frame, (0.0, 0.0, 0.0), id_mat)

    def finger_capsules(self, finger_id: int, servo_angle_deg: float) -> List[Tuple[Vec3, Vec3, float]]:
        root_info = self._finger_roots.get(int(finger_id))
        if root_info is None:
            return []
        root_pos, root_mat, start_nodes = root_info
        out: List[Tuple[Vec3, Vec3, float]] = []

        def eval_nodes(nodes: Iterable[_JointNode], p_pos: Vec3, p_mat: Mat3) -> None:
            for node in nodes:
                j_pos = _xform_point(p_pos, p_mat, node.xyz)
                j_mat = _mat_mul(p_mat, node.origin_mat)
                if node.mapping is not None and node.joint_type in ("revolute", "continuous"):
                    ang = node.mapping.map_servo_angle(servo_angle_deg)
                    if self.mapper.clamp_to_limits:
                        ang = node.mapping.clamp(ang)
                    j_mat = _mat_mul(j_mat, _axis_angle_matrix(node.axis, ang))
                for p0, p1, rad in self._link_capsules.get(node.child, ()):
                    out.append((_xform_point(j_pos, j_mat, p0), _xform_point(j_pos, j_mat, p1), rad))
                eval_nodes(self._children.get(node.child, ()), j_pos, j_mat)

        eval_nodes(start_nodes, root_pos, root_mat)
        return out

    @staticmethod
    def _pair_clearance(
        caps_a: Sequence[Tuple[Vec3, Vec3, float]],
        caps_b: Sequence[Tuple[Vec3, Vec3, float]],
    ) -> float:
        best = float("inf")
        for a1, b1, r1 in caps_a:
            for a2, b2, r2 in caps_b:
                clr = _segment_segment_dist(a1, b1, a2, b2) - (r1 + r2)
                if clr < best:
                    best = clr
        return best

    def pairwise_clearances(
        self,
        angles: Sequence[float],
        available: Optional[Sequence[bool]] = None,
    ) -> Dict[Tuple[int, int], float]:
        avail = list(available) if available is not None else [True] * len(angles)
        caps: Dict[int, List[Tuple[Vec3, Vec3, float]]] = {}
        for idx, ang in enumerate(angles):
            fid = idx + 1
            if avail[idx]:
                c = self.finger_capsules(fid, float(ang))
                if c:
                    caps[fid] = c
        clearances: Dict[Tuple[int, int], float] = {}
        fids = sorted(caps.keys())
        for i_idx, fi in enumerate(fids):
            for fj in fids[i_idx + 1 :]:
                clearances[(fi, fj)] = self._pair_clearance(caps[fi], caps[fj])
        return clearances

    def _finger_clearance(
        self,
        finger_idx: int,
        angle: float,
        all_caps: Sequence[List[Tuple[Vec3, Vec3, float]]],
        available: Sequence[bool],
    ) -> Tuple[float, List[int]]:
        caps_i = self.finger_capsules(finger_idx + 1, angle)
        if not caps_i:
            return float("inf"), []
        best = float("inf")
        blockers: List[int] = []
        for j in range(len(all_caps)):
            if j == finger_idx or not available[j] or not all_caps[j]:
                continue
            clr = self._pair_clearance(caps_i, all_caps[j])
            if clr < best:
                best = clr
            if clr < self.min_clearance_m:
                blockers.append(j + 1)
        return best, blockers

    def resolve_step(
        self,
        current_angles: Sequence[float],
        candidate_angles: Sequence[float],
        available: Sequence[bool],
        step_offset: int = 0,
    ) -> Tuple[List[float], List[bool], List[List[int]], List[float]]:
        """Clamp candidate motion steps to keep pairwise clearance >= min_clearance_m.

        Returns (resolved_angles, blocked_flags, colliding_with_ids, min_clearances_mm).
        """
        n = len(current_angles)
        working = [float(a) for a in current_angles]
        blocked = [False] * n
        blockers: List[List[int]] = [[] for _ in range(n)]
        caps = [
            self.finger_capsules(i + 1, working[i]) if available[i] else []
            for i in range(n)
        ]

        open_targets = [
            next((float(j.zero_offset_deg) for j in self.mapper.joints if j.finger_id == i + 1), 160.0)
            for i in range(n)
        ]

        def bisect_max_fraction(finger_idx, start_ang, step_delta, cur_caps, avail_mask, thresh):
            lo_f, hi_f = 0.0, 1.0
            for _ in range(10):
                mid_f = 0.5 * (lo_f + hi_f)
                mid_c, _ = self._finger_clearance(
                    finger_idx, start_ang + mid_f * step_delta, cur_caps, avail_mask
                )
                if mid_c >= thresh:
                    lo_f = mid_f
                else:
                    hi_f = mid_f
            return lo_f

        for k in range(n):
            idx = (step_offset + k) % n
            if not available[idx]:
                continue
            cand_angle = float(candidate_angles[idx])
            delta = cand_angle - working[idx]
            if abs(delta) < 1e-6:
                continue
            before_clr, _ = self._finger_clearance(idx, working[idx], caps, available)
            after_clr, hit_ids = self._finger_clearance(idx, cand_angle, caps, available)
            threshold = self.min_clearance_m if before_clr >= self.min_clearance_m else before_clr

            if after_clr >= threshold:
                working[idx] = cand_angle
                caps[idx] = self.finger_capsules(idx + 1, cand_angle)
                continue

            # Moving deeper into collision: advance only up to safe clearance.
            lo = bisect_max_fraction(idx, working[idx], delta, caps, available, threshold)
            safe_angle = working[idx] + lo * delta
            working[idx] = safe_angle
            caps[idx] = self.finger_capsules(idx + 1, safe_angle)
            if lo < 0.999:
                blocked[idx] = True
                blockers[idx] = hit_ids

        # Pass 2: cooperatively yield closed blockers outward when a finger is opening
        # so fingers disengage safely instead of deadlocking inside a crossed cluster.
        for k in range(n):
            idx = (step_offset + k) % n
            if not available[idx] or not blocked[idx]:
                continue
            cand_angle = float(candidate_angles[idx])
            rem_delta = cand_angle - working[idx]
            if (open_targets[idx] - working[idx]) * rem_delta <= 0 or abs(rem_delta) < 1e-6:
                continue

            before_clr, _ = self._finger_clearance(idx, working[idx], caps, available)
            threshold_idx = self.min_clearance_m if before_clr >= self.min_clearance_m else before_clr
            _, hit_ids = self._finger_clearance(idx, cand_angle, caps, available)
            hit_ids = hit_ids or blockers[idx]

            max_yield = max(3.0, abs(rem_delta) * 2.5)
            yield_targets = {}
            thresh_map = {}
            avail_no_idx = [bool(available[m]) and m != idx for m in range(n)]
            caps_max = list(caps)
            for fid in hit_ids:
                j = fid - 1
                if j == idx or j < 0 or j >= n or not available[j]:
                    continue
                to_open = open_targets[j] - working[j]
                if abs(to_open) < 1e-3:
                    continue
                step = min(abs(to_open), max_yield)
                y_delta = step if to_open > 0 else -step
                b_j, _ = self._finger_clearance(j, working[j], caps_max, avail_no_idx)
                thresh_j = self.min_clearance_m if b_j >= self.min_clearance_m else b_j
                a_j, _ = self._finger_clearance(j, working[j] + y_delta, caps_max, avail_no_idx)
                frac_j = 1.0 if a_j >= thresh_j else bisect_max_fraction(
                    j, working[j], y_delta, caps_max, avail_no_idx, thresh_j
                )
                y_ang = working[j] + frac_j * y_delta
                if abs(y_ang - working[j]) > 1e-4:
                    yield_targets[j] = y_ang
                    thresh_map[j] = thresh_j
                    caps_max[j] = self.finger_capsules(j + 1, y_ang)

            if not yield_targets:
                continue

            clr_full, _ = self._finger_clearance(idx, cand_angle, caps_max, available)
            f_idx = 1.0 if clr_full >= threshold_idx else bisect_max_fraction(
                idx, working[idx], rem_delta, caps_max, available, threshold_idx
            )
            if f_idx <= 1e-4:
                continue
            new_idx_angle = working[idx] + f_idx * rem_delta

            # Find minimum yield fraction keeping idx and every yielded blocker safe.
            lo_y, hi_y = 0.0, 1.0
            for _ in range(10):
                mid_y = 0.5 * (lo_y + hi_y)
                test_caps = list(caps)
                test_caps[idx] = self.finger_capsules(idx + 1, new_idx_angle)
                for j, y_ang in yield_targets.items():
                    test_caps[j] = self.finger_capsules(
                        j + 1, working[j] + mid_y * (y_ang - working[j])
                    )
                c_idx, _ = self._finger_clearance(idx, new_idx_angle, test_caps, available)
                safe_mid = c_idx >= threshold_idx
                if safe_mid:
                    for j, y_ang in yield_targets.items():
                        test_y = working[j] + mid_y * (y_ang - working[j])
                        c_j_other, _ = self._finger_clearance(j, test_y, test_caps, avail_no_idx)
                        if c_j_other < thresh_map[j]:
                            safe_mid = False
                            break
                if safe_mid:
                    hi_y = mid_y
                else:
                    lo_y = mid_y

            working[idx] = new_idx_angle
            caps[idx] = self.finger_capsules(idx + 1, new_idx_angle)
            for j, y_ang in yield_targets.items():
                final_y = working[j] + hi_y * (y_ang - working[j])
                if abs(final_y - working[j]) > 1e-4:
                    working[j] = final_y
                    caps[j] = self.finger_capsules(j + 1, final_y)
                    blocked[j] = True
                    if (idx + 1) not in blockers[j]:
                        blockers[j] = sorted(blockers[j] + [idx + 1])

            if f_idx >= 0.999:
                blocked[idx] = False
                blockers[idx] = []

        # Report final per-finger clearance and active neighbor contacts.
        min_clrs_mm: List[float] = []
        for i in range(n):
            if not available[i] or not caps[i]:
                min_clrs_mm.append(999.0)
                continue
            best = float("inf")
            near: List[int] = []
            for j in range(n):
                if j == i or not available[j] or not caps[j]:
                    continue
                clr = self._pair_clearance(caps[i], caps[j])
                if clr < best:
                    best = clr
                if clr <= self.min_clearance_m + 1e-4:
                    near.append(j + 1)
            min_clrs_mm.append(round(best * 1000.0, 2) if math.isfinite(best) else 999.0)
            if blocked[i] and not blockers[i]:
                blockers[i] = near

        return working, blocked, blockers, min_clrs_mm


def load_active_collision_model(
    twin_dir: Path = TWIN_DIR,
    min_clearance_m: float = DEFAULT_MIN_CLEARANCE_M,
) -> Optional[FingerCollisionAvoidance]:
    """Load FingerCollisionAvoidance from active URDF/mapping if available."""
    try:
        urdf_path, imported = active_urdf_path(twin_dir)
        mapping_path = active_mapping_path(twin_dir)
        if not urdf_path.is_file() or not mapping_path.is_file():
            return None
        mesh_dirs = [
            twin_dir / "robot_description" / ("imported" if imported else "") / "meshes",
            twin_dir / "robot_description" / "meshes",
            twin_dir / "robot_description" / "hand_urdf" / "meshes",
        ]
        return FingerCollisionAvoidance(
            urdf_path=urdf_path,
            mapping_path=mapping_path,
            mesh_dirs=mesh_dirs,
            min_clearance_m=min_clearance_m,
        )
    except Exception:
        return None
