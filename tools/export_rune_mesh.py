#!/usr/bin/env python3
"""Extract the Power Rune (能量机关) visual meshes from the Rust simulator's POWER.glb.

Source model : /home/twy/at_vision_simulator/src/assets/POWER.glb (40 MB)
               ROOT -> BASE (pedestal/backboard), FACE_1 (red/small, 49 nodes),
               FACE_2 (blue/large, 49 nodes; unused here -- FACE_1 geometry is reused
               for our single configurable rune and recoloured in MuJoCo).
Output       : src/rm_auto_aim_sim/scenes/rune_mesh/*.obj  (single material per file,
               `v` + `f` only, right-hand winding preserved from the glTF, normals are
               recomputed by MuJoCo from the winding).

Frames (see docs/RUNE_实现记录.md):
  * glTF is Y-up.  node world = parent * node, node = T * R * S.  All rotations are
    honoured (the state meshes of each target carry distinct node rotations).
  * Face-local frame: origin = rune centre (fit of the 5 target centres), +X = viewer
    right, +Y = up (world +Y projected into the face plane), +Z = front normal (from
    target centre towards the R mark, which protrudes ~0.17 m in front).
    Measured: +X=(-0.707,0,0.707), +Y=(0,1,0), +Z=(-0.707,0,-0.707); target centres at
    r = 0.6986 m, 72 deg apart; R mark centred at face-local (0.001, 0.001, 0.169).
  * Arm-local frame (all T1 overlay meshes): target centre at origin, +X = radial
    outward from the rune centre, +Y = CCW tangential, +Z = front.  T1 is recentred on
    its target centre and rotated by -theta1 about Z; the same mesh is instanced for
    all 5 arms in rune.xml (arms are congruent within ~1 mm in POWER.glb).
  * The rotor frame FACE_1_BASE is rotated about Z by -theta1 as well, so its T1 arm
    sits at arm angle 0 and lines up with the 5 arm bodies placed at 72 deg * i.
  * The pedestal BASE is kept in face-local; its local +Y (height) is stretched so the
    floor base sits at y = -2.6 m (default rune centre height is 2.6 m), i.e. it touches
    world z = 0 when rune_center z = 2.6.

Material mapping (glTF): mat 0 = BASE_MATERIAL (dark, always visible -> `rune_dark`),
mat 1 = RED_EMISSION (glow, toggled per geom by RuneTarget).  Only the glow material
of ACTIVE / ACTIVATED / COMPLETED / LEGGING_PROGRESSING is exported: their dark parts
are already provided by the always-visible `target_disabled` plate / rotor frame.

Deliberate deviations from the raw glTF coordinates (all small, documented in docs/RUNE_实现记录.md):
  * R_POWERED / R_UNPOWERED are shifted +1.0 mm along face-local +Z.  In POWER.glb the
    R glyph is coplanar with the R_PADDING relief (z 0.17062..0.17067 vs 0.17062..0.17077)
    which z-fights at any finite depth precision; +1 mm keeps the glyph at z~0.1716,
    still 4.8 mm behind the rotor collar front (0.1764).
  * Everything else (except the frame changes above) keeps the authored coordinates.

Usage:
  /home/twy/mujoco_env/bin/python tools/export_rune_mesh.py [--src POWER.glb] [--out DIR]
"""

from __future__ import annotations

import argparse
import json
import os
import struct
import sys

import numpy as np

SRC_DEFAULT = "/home/twy/at_vision_simulator/src/assets/POWER.glb"
OUT_DEFAULT = os.path.join(
    os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
    "src",
    "rm_auto_aim_sim",
    "scenes",
    "rune_mesh",
)

# Power Rune rune-centre height: pedestal floor base is placed at y = -2.6 in face-local.
RUNE_HEIGHT = 2.6
# Anti z-fighting offset for the R glyph over the R_PADDING relief (metres, face-local z).
R_GLYPH_Z_OFFSET = 0.0010

TARGET_NAMES = [f"FACE_1_TARGET_{i}" for i in range(1, 6)]

# ---------------------------------------------------------------------------
# glTF loading
# ---------------------------------------------------------------------------
_COMPONENT = {
    5120: ("b", 1),
    5121: ("B", 1),
    5122: ("h", 2),
    5123: ("H", 2),
    5125: ("I", 4),
    5126: ("f", 4),
}
_TYPE_COUNT = {"SCALAR": 1, "VEC2": 2, "VEC3": 3, "VEC4": 4, "MAT4": 16}


class Glb:
    def __init__(self, path: str):
        with open(path, "rb") as f:
            magic, version, _length = struct.unpack("<4sII", f.read(12))
            if magic != b"glTF" or version != 2:
                raise ValueError(f"{path}: not a glTF 2.0 binary")
            json_len, json_type = struct.unpack("<II", f.read(8))
            if json_type != 0x4E4F534A:  # 'JSON'
                raise ValueError(f"{path}: first chunk is not JSON")
            self.json = json.loads(f.read(json_len))
            bin_len, bin_type = struct.unpack("<II", f.read(8))
            if bin_type != 0x004E4942:  # 'BIN\0'
                raise ValueError(f"{path}: second chunk is not BIN")
            self.bin = f.read(bin_len)
        self.nodes = self.json["nodes"]
        self.meshes = self.json["meshes"]
        self.node_index = {n.get("name"): i for i, n in enumerate(self.nodes) if n.get("name")}
        self.world = {}
        self._build_world()

    # -- transforms ---------------------------------------------------------
    @staticmethod
    def _quat_to_mat(q):
        x, y, z, w = q
        return np.array(
            [
                [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
            ]
        )

    @classmethod
    def _trs(cls, node):
        if "matrix" in node:
            return np.array(node["matrix"], dtype=float).reshape(4, 4).T
        m = np.eye(4)
        rot = cls._quat_to_mat(node["rotation"]) if "rotation" in node else np.eye(3)
        scale = np.diag(node["scale"]) if "scale" in node else np.eye(3)
        m[:3, :3] = rot @ scale
        m[:3, 3] = node.get("translation", [0.0, 0.0, 0.0])
        return m

    def _build_world(self):
        def walk(index, parent):
            world = parent @ self._trs(self.nodes[index])
            self.world[index] = world
            for child in self.nodes[index].get("children", []):
                walk(child, world)

        for root in self.json["scenes"][self.json.get("scene", 0)]["nodes"]:
            walk(root, np.eye(4))

    # -- accessors / primitives --------------------------------------------
    def _read_accessor(self, index):
        acc = self.json["accessors"][index]
        view = self.json["bufferViews"][acc["bufferView"]]
        offset = view.get("byteOffset", 0) + acc.get("byteOffset", 0)
        fmt, size = _COMPONENT[acc["componentType"]]
        count = _TYPE_COUNT[acc["type"]]
        stride = view.get("byteStride") or size * count
        dtype = np.dtype("<" + fmt)
        total = acc["count"]
        if stride == size * count:
            data = np.frombuffer(self.bin, dtype=dtype, count=total * count, offset=offset)
            data = data.reshape(total, count)
        else:
            data = np.empty((total, count), dtype=dtype)
            for i in range(total):
                data[i] = np.frombuffer(self.bin, dtype=dtype, count=count, offset=offset + i * stride)
        return data.astype(np.float64 if fmt == "f" else np.int64)

    def node_mesh(self, name, materials=None):
        """Return (vertices in world space, triangles, material ids) for a node.

        `materials` filters glTF primitives by material index (None = all).
        """
        index = self.node_index[name]
        node = self.nodes[index]
        if "mesh" not in node:
            raise KeyError(f"node {name} has no mesh")
        verts, tris, used = [], [], []
        base = 0
        for prim in self.meshes[node["mesh"]]["primitives"]:
            material = prim.get("material", 0)
            if materials is not None and material not in materials:
                continue
            pos = self._read_accessor(prim["attributes"]["POSITION"])
            if "indices" in prim:
                idx = self._read_accessor(prim["indices"]).reshape(-1).astype(np.int64)
            else:
                idx = np.arange(len(pos), dtype=np.int64)
            verts.append(pos)
            tris.append(idx.reshape(-1, 3) + base)
            used.append(material)
            base += len(pos)
        if not verts:
            return np.zeros((0, 3)), np.zeros((0, 3), dtype=np.int64), used
        local = np.vstack(verts)
        m = self.world[index]
        world = local @ m[:3, :3].T + m[:3, 3]
        return world, np.vstack(tris), used

    def node_world_verts(self, name, materials=None):
        world, tris, used = self.node_mesh(name, materials)
        return world, tris, used


# ---------------------------------------------------------------------------
# Frame construction
# ---------------------------------------------------------------------------
def bbox_center(verts):
    return 0.5 * (verts.min(axis=0) + verts.max(axis=0))


def fit_circle_2d(points):
    """Least-squares circle fit: returns (cx, cy, radius)."""
    a = np.column_stack([2 * points[:, 0], 2 * points[:, 1], np.ones(len(points))])
    b = (points ** 2).sum(axis=1)
    sol, *_ = np.linalg.lstsq(a, b, rcond=None)
    cx, cy = sol[0], sol[1]
    radius = float(np.sqrt(sol[2] + cx * cx + cy * cy))
    return float(cx), float(cy), radius


def build_frames(glb: Glb, verbose: bool = True):
    """Compute the face-local frame from the 5 target centres and the R mark."""
    centers_world = []
    for name in TARGET_NAMES:
        world, _tris, _used = glb.node_mesh(name + "_DISABLED")
        centers_world.append(bbox_center(world))
    centers_world = np.array(centers_world)
    centroid = centers_world.mean(axis=0)

    r_world, _tris, _used = glb.node_mesh("FACE_1_R_PADDING")
    r_center = bbox_center(r_world)

    # Plane normal from the target pentagon (SVD), oriented towards the R mark.
    _u, _s, vt = np.linalg.svd(centers_world - centroid)
    front = vt[2]
    if np.dot(front, r_center - centroid) < 0:
        front = -front
    front = front / np.linalg.norm(front)
    up = np.array([0.0, 1.0, 0.0])  # glTF / MuJoCo world is Z-up after rune quat
    up = up - np.dot(up, front) * front
    up = up / np.linalg.norm(up)
    right = np.cross(up, front)
    frame = np.column_stack([right, up, front])  # world = origin + F @ p_face

    # Origin: target pentagon centre, refined with a circle fit in the face plane.
    rel = (centers_world - centroid) @ frame
    cx, cy, radius = fit_circle_2d(rel[:, :2])
    origin = centroid + cx * right + cy * up
    # Keep the origin on the target plane (mean target z).
    origin = origin + rel[:, 2].mean() * front

    def to_face(world_verts):
        return (world_verts - origin) @ frame

    centers = np.array([to_face(c[None, :])[0] for c in centers_world])
    r_pad_face = to_face(r_world)

    if verbose:
        print("FACE_1 frame (world):")
        print("  origin =", np.round(origin, 5))
        print("  +X right =", np.round(right, 5))
        print("  +Y up    =", np.round(up, 5))
        print("  +Z front =", np.round(front, 5))
        print("  target centre radii (m):", np.round(np.hypot(centers[:, 0], centers[:, 1]), 5))
        print("  target centre angles (deg):", np.round(np.degrees(np.arctan2(centers[:, 1], centers[:, 0])), 3))
        print("  R padding centre (face-local):", np.round(bbox_center(r_pad_face), 5))
    return frame, origin, to_face, centers, r_pad_face


def arm_transform(centers, t1_index=0):
    """T1 arm-local frame: translate target centre to origin, rotate -theta1 about Z."""
    c1 = centers[t1_index]
    theta = float(np.arctan2(c1[1], c1[0]))
    c, s = np.cos(-theta), np.sin(-theta)
    rz = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])
    return c1, theta, rz


def wrap_deg(a):
    return (a + 180.0) % 360.0 - 180.0


def best_rotor_phase(centers):
    """Rotation about Z that best aligns the rotor's 5 arm mounts with bodies at 72 deg * i.

    POWER.glb has one arm (T1) mounted ~0.24 deg off the otherwise regular 72 deg
    pentagon (T2..T5).  Rotating the rotor by -phi with phi = angle of the best target
    leaves four arms aligned within 0.05 deg (~0.6 mm at r = 0.7 m) and the odd arm
    within 0.23 deg (~2.8 mm), instead of four arms being off by ~0.24 deg.
    """
    angles = np.degrees(np.arctan2(centers[:, 1], centers[:, 0]))
    best = None
    for k in range(len(angles)):
        phi = angles[k]
        errors = []
        for a in angles:
            rel = a - phi
            errors.append(min(abs(wrap_deg(rel - 72.0 * i)) for i in range(5)))
        score = float(np.sum(np.square(errors)))
        if best is None or score < best[0] - 1e-9:
            best = (score, float(phi), k, errors)
    return best, angles


def rz_matrix(angle_rad):
    c, s = np.cos(angle_rad), np.sin(angle_rad)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


# ---------------------------------------------------------------------------
# OBJ output
# ---------------------------------------------------------------------------
def write_obj(path, verts, tris, header_lines):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w") as f:
        for line in header_lines:
            f.write(f"# {line}\n")
        for x, y, z in verts:
            f.write(f"v {x:.5f} {y:.5f} {z:.5f}\n")
        for a, b, c in tris:
            f.write(f"f {a + 1} {b + 1} {c + 1}\n")
    return os.path.getsize(path)


def tri_area(verts, tris):
    tri = verts[tris]
    return 0.5 * np.linalg.norm(np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0]), axis=1)


def signed_volume(verts, tris):
    tri = verts[tris]
    return float((tri[:, 0] * np.cross(tri[:, 1], tri[:, 2])).sum(axis=1).sum() / 6.0)


# ---------------------------------------------------------------------------
# Main export
# ---------------------------------------------------------------------------
def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--src", default=SRC_DEFAULT, help="POWER.glb path")
    parser.add_argument("--out", default=OUT_DEFAULT, help="output rune_mesh directory")
    args = parser.parse_args(argv)

    if not os.path.isfile(args.src):
        sys.exit(f"missing source model: {args.src}")
    glb = Glb(args.src)
    frame, origin, to_face, centers, r_pad_face = build_frames(glb)
    c1, theta1, rz_arm = arm_transform(centers)
    (rotor_score, phi, phi_k, rotor_errs), target_angles = best_rotor_phase(centers)
    rz_rotor = rz_matrix(np.radians(-phi))

    def face(name, materials=None):
        world, tris, used = glb.node_mesh(name, materials)
        return to_face(world), tris, used

    def arm(name, materials=None):
        v, tris, used = face(name, materials)
        return (v - c1) @ rz_arm.T, tris, used

    stats = []

    def emit(filename, verts, tris, note, checks=None):
        header = [
            f"Power Rune mesh from POWER.glb: {note}",
            "generated by tools/export_rune_mesh.py -- do not edit by hand",
        ]
        path = os.path.join(args.out, filename)
        size = write_obj(path, verts, tris, header)
        entry = {
            "file": filename,
            "verts": len(verts),
            "tris": len(tris),
            "bytes": size,
            "min": verts.min(axis=0) if len(verts) else np.zeros(3),
            "max": verts.max(axis=0) if len(verts) else np.zeros(3),
        }
        if checks is not None:
            checks(verts, tris, filename)
        stats.append(entry)

    # --- 1. pedestal (root BASE, face-local, floor base at y = -2.6) ---------
    ped_face, ped_tris, ped_mats = face("BASE", [0])
    ymin, ymax = float(ped_face[:, 1].min()), float(ped_face[:, 1].max())
    stretch = RUNE_HEIGHT / (-ymin)
    ped = ped_face.copy()
    ped[:, 1] = (ped[:, 1] - ymin) * stretch - RUNE_HEIGHT
    ped_y_max = float(ped[:, 1].max())

    def check_pedestal(v, t, name):
        assert abs(v[:, 1].min() + RUNE_HEIGHT) < 1e-4, "pedestal bottom must be at -2.6"
        assert signed_volume(v, t) > 0, "pedestal winding must be outward"
    emit("pedestal.obj", ped, ped_tris,
         "root BASE (pedestal + backboard), face-local, y stretched so floor base sits at y=-2.6",
         check_pedestal)

    # --- 2. rotor frame (FACE_1_BASE, face-local rotated so T1 arm is at 0 deg)
    rotor_face, rotor_tris, _ = face("FACE_1_BASE", [0])
    rotor = rotor_face @ rz_rotor.T

    def check_rotor(v, t, name):
        assert signed_volume(v, t) > 0, "rotor winding must be outward"
    emit("rotor_frame.obj", rotor, rotor_tris,
         "FACE_1_BASE (rotating 5-arm windmill frame), face-local rotated by -phi about Z "
         f"(phi={phi:.3f} deg, target {phi_k + 1} arm) so the 5 arm mounts line up with "
         "the arm bodies placed at 72 deg * i", check_rotor)

    # --- 3. target states (T1, arm-local) -----------------------------------
    target_specs = [
        ("target_disabled.obj", "FACE_1_TARGET_1_DISABLED", [0], "T1 DISABLED dark base plate (mat0)"),
        ("target_active.obj", "FACE_1_TARGET_1_ACTIVE", [1], "T1 ACTIVE glow rings/spokes/centre (mat1)"),
        ("target_activated.obj", "FACE_1_TARGET_1_ACTIVATED", [1], "T1 ACTIVATED outer ring (mat1)"),
        ("target_completed.obj", "FACE_1_TARGET_1_COMPLETED", [1], "T1 COMPLETED centre ring (mat1)"),
        ("padding.obj", "FACE_1_TARGET_1_PADDING", [1], "T1 arm board 372x382 mm (mat1)"),
        ("legging_1.obj", "FACE_1_TARGET_1_LEGGING_1", [1], "T1 V frame + solid bar near hub (mat1)"),
        ("legging_2.obj", "FACE_1_TARGET_1_LEGGING_2", [1], "T1 mid arm rails V continuation (mat1)"),
        ("legging_3.obj", "FACE_1_TARGET_1_LEGGING_3", [1], "T1 outer arm rails beside board (mat1)"),
        ("arrows.obj", "FACE_1_TARGET_1_LEGGING_PROGRESSING", [1], "T1 flowing-arrow chevrons (mat1)"),
    ]
    arm_meshes = {}
    for filename, node, mats, note in target_specs:
        v, t, used = arm(node, mats)
        arm_meshes[filename] = (v, t)
        emit(filename, v, t, f"{node} material(s) {used} ({note}), arm-local frame: target centre at origin, "
                             "+X radial outward, +Y tangential, +Z front", None)

    # --- 4. R centre mark (face-local, fixed on the hub) --------------------
    r_pad, r_pad_tris, _ = face("FACE_1_R_PADDING", [0])
    emit("r_padding.obj", r_pad, r_pad_tris,
         "FACE_1_R_PADDING dark R plaque (mat0), face-local, always visible", None)

    for filename, node, mat, note in [
        ("r_powered.obj", "FACE_1_R_POWERED", 1, "R_POWERED glyph (mat1)"),
        ("r_unpowered.obj", "FACE_1_R_UNPOWERED", 0, "R_UNPOWERED glyph (mat0)"),
    ]:
        v, t, used = face(node, [mat])
        v = v.copy()
        v[:, 2] += R_GLYPH_Z_OFFSET
        emit(filename, v, t,
             f"{node} material {used} ({note}), face-local; z shifted +{R_GLYPH_Z_OFFSET * 1000:.1f} mm "
             "to sit in front of the coplanar R_PADDING relief", None)

    # ------------------------------------------------------------------------
    # Report + geometry self-checks
    # ------------------------------------------------------------------------
    print(f"\nWrote {len(stats)} OBJ files to {args.out}\n")
    print(f"{'file':26s} {'verts':>8s} {'tris':>7s} {'size':>9s}  bounds (local frame)")
    total_v = total_t = total_b = 0
    for e in stats:
        total_v += e["verts"]
        total_t += e["tris"]
        total_b += e["bytes"]
        print(f"{e['file']:26s} {e['verts']:8d} {e['tris']:7d} {e['bytes'] / 1024:8.1f}K  "
              f"min={np.round(e['min'], 4)} max={np.round(e['max'], 4)}")
    print(f"{'TOTAL':26s} {total_v:8d} {total_t:7d} {total_b / 1e6:8.2f}M")

    # Geometry checks used by the MuJoCo scene contract.
    print("\nGeometry checks:")
    print(f"  pedestal: native face-local y [{ymin:+.4f}, {ymax:+.4f}] -> stretched y "
          f"[-{RUNE_HEIGHT:.2f}, {ped_y_max:+.4f}] (factor {stretch:.5f})")
    print(f"  T1 arm angle theta1 = {np.degrees(theta1):.3f} deg at r = "
          f"{np.hypot(c1[0], c1[1]):.5f} m (arm bodies sit at r = 0.700, 72 deg spacing)")
    order = np.argsort([wrap_deg(a - phi) % 360.0 for a in target_angles])
    mapping = [f"body{body}<-T{int(k) + 1}" for body, k in enumerate(order)]
    print(f"  rotor alignment: rotated by -phi, phi={phi:.3f} deg; target angle errors vs 72 deg grid "
          f"(deg) {np.round(rotor_errs, 3)}; mapping {', '.join(mapping)}")

    td, td_t = arm_meshes["target_disabled.obj"]
    print(f"  target_disabled: x[{td[:, 0].min():+.4f},{td[:, 0].max():+.4f}] "
          f"y[{td[:, 1].min():+.4f},{td[:, 1].max():+.4f}] -> diameter "
          f"{td[:, 0].max() - td[:, 0].min():.4f} x {td[:, 1].max() - td[:, 1].min():.4f} m")
    for key in ["target_active.obj", "target_activated.obj", "target_completed.obj"]:
        v, _t = arm_meshes[key]
        r = np.hypot(v[:, 0], v[:, 1])
        print(f"  {key[:-4]:16s}: radial {r.min():.4f}..{r.max():.4f} m, z[{v[:, 2].min():+.4f},{v[:, 2].max():+.4f}]")
    pv, _pt = arm_meshes["padding.obj"]
    print(f"  padding: radial span {pv[:, 0].max() - pv[:, 0].min():.4f} m, tangential span "
          f"{pv[:, 1].max() - pv[:, 1].min():.4f} m, z[{pv[:, 2].min():+.4f},{pv[:, 2].max():+.4f}]")
    av, _at = arm_meshes["arrows.obj"]
    print(f"  arrows: x[{av[:, 0].min():+.4f},{av[:, 0].max():+.4f}] y[{av[:, 1].min():+.4f},{av[:, 1].max():+.4f}] "
          f"z[{av[:, 2].min():+.4f},{av[:, 2].max():+.4f}]")
    # solid bar of legging_1 (centre strip |y| < 0.04): used for progress segments in rune.xml
    l1, l1t = arm_meshes["legging_1.obj"]
    tri = l1[l1t]
    bar = tri[np.abs(tri[:, :, 1]).max(axis=1) < 0.04]
    bx0, bx1 = float(bar[:, :, 0].min()), float(bar[:, :, 0].max())
    by0, by1 = float(bar[:, :, 1].min()), float(bar[:, :, 1].max())
    print(f"  legging_1 solid bar: x[{bx0:+.4f},{bx1:+.4f}] y[{by0:+.4f},{by1:+.4f}] "
          f"z~{bar[:, :, 2].mean():+.4f}; 5 progress segments (pitch {(bx1 - bx0) / 5:.5f}):")
    pitch = (bx1 - bx0) / 5.0
    for k in range(5):
        print(f"    progress_{k}: x = {bx0 + (k + 0.5) * pitch:+.4f}")
    print(f"  rotor_frame: x[{rotor[:, 0].min():+.4f},{rotor[:, 0].max():+.4f}] y[{rotor[:, 1].min():+.4f},{rotor[:, 1].max():+.4f}] "
          f"z[{rotor[:, 2].min():+.4f},{rotor[:, 2].max():+.4f}]")
    rpad = r_pad
    print(f"  r_padding: x[{rpad[:, 0].min():+.4f},{rpad[:, 0].max():+.4f}] "
          f"y[{rpad[:, 1].min():+.4f},{rpad[:, 1].max():+.4f}] z[{rpad[:, 2].min():+.4f},{rpad[:, 2].max():+.4f}]")
    print(f"  r glyphs: shifted +{R_GLYPH_Z_OFFSET * 1000:.1f} mm -> z ~ {0.17062 + R_GLYPH_Z_OFFSET:.4f}"
          f"..{0.17067 + R_GLYPH_Z_OFFSET:.4f} (rotor collar front at +0.1764)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
