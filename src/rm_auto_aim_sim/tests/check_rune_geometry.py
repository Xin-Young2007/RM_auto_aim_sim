"""Independent geometry / compile-time checks for the Power Rune scene (run after build).

Checks (from lab.xml, compiled by MuJoCo): rune_center pose, five arm bodies at r=0.7 m and
72 deg spacing in the face plane with normals -X, hitbox cylinders r=0.150 / half-height
0.010 with contype=1 conaffinity=2, pedestal bottom at world z=0, 67 toggle geoms with
unique materials, target plate dia 0.300 m from the exported OBJ, model compile time.
Usage: /home/twy/mujoco_env/bin/python src/rm_auto_aim_sim/tests/check_rune_geometry.py
"""
import os, sys, time, math
from pathlib import Path
os.environ.setdefault("MUJOCO_GL", "egl")
import mujoco
import numpy as np

REPO = Path(__file__).resolve().parents[3]
SCENE = str(REPO / "src/rm_auto_aim_sim/scenes/lab.xml")
RUNE_MESH = REPO / "src/rm_auto_aim_sim/scenes/rune_mesh"
times = []
for _ in range(5):
    t0 = time.perf_counter()
    m = mujoco.MjModel.from_xml_path(SCENE)
    times.append(time.perf_counter() - t0)
print(f"MjModel.from_xml_path(lab.xml with rune): min={min(times):.3f}s median={sorted(times)[2]:.3f}s max={max(times):.3f}s (5 runs)")
d = mujoco.MjData(m)
mujoco.mj_forward(m, d)

def bid(name): return mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, name)
def gid(name): return mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, name)

center = d.xpos[bid("rune_center")].copy()
print("rune_center world:", np.round(center, 4))
print("rune_center body quat:", np.round(d.xquat[bid("rune_center")], 4))
# arm positions / normals
ok = True
angles = []
for i in range(5):
    arm = bid(f"rune_arm_{i}")
    p = d.xpos[arm]
    rel = p - center
    r = np.linalg.norm(rel)
    ang = math.degrees(math.atan2(rel[2], -rel[1]))  # face frame: +X = world -Y, +Y = world +Z
    angles.append(ang)
    n = d.xmat[arm].reshape(3, 3)[:, 2]
    hb = gid(f"rune_hitbox_{i}")
    hbp = d.geom_xpos[hb]
    size = m.geom_size[hb]
    contype, conaff = m.geom_contype[hb], m.geom_conaffinity[hb]
    print(f"arm{i}: body=({p[0]:+.4f},{p[1]:+.4f},{p[2]:+.4f}) r={r:.4f} m face_angle={ang:+7.2f} deg normal=({n[0]:+.3f},{n[1]:+.3f},{n[2]:+.3f}) hitbox_r={size[0]:.3f} half_h={size[1]:.3f} contype={contype} conaff={conaff}")
    ok &= abs(r - 0.700) < 5e-3 and abs(abs(n[0]) - 1.0) < 1e-6 and abs(n[1]) < 1e-6 and abs(size[0] - 0.150) < 1e-6
    ok &= np.linalg.norm(hbp - p) < 1e-6 and contype == 1 and conaff == 2
order = sorted(a % 360 for a in angles)
gaps = [(order[(i + 1) % 5] - order[i]) % 360 for i in range(5)]
print("arm face angles (sorted):", [round(a, 2) for a in order], "gaps:", [round(g, 2) for g in gaps])
ok &= all(abs(g - 72.0) < 0.5 for g in gaps)
# pedestal grounding: world z bounds of pedestal mesh from mesh vertices transformed by geom xpos/xmat/scale
def geom_world_z_bounds(geom_name):
    g = gid(geom_name)
    mid = m.geom_dataid[g]
    adr, n = m.mesh_vertadr[mid], m.mesh_vertnum[mid]
    v = m.mesh_vert[adr:adr + n]
    R = d.geom_xmat[g].reshape(3, 3)
    p = d.geom_xpos[g]
    w = v @ R.T + p
    return w.min(axis=0), w.max(axis=0)
lo, hi = geom_world_z_bounds("rune_pedestal_mesh")
print("pedestal world bounds: min", np.round(lo, 4), "max", np.round(hi, 4))
ok &= abs(lo[2]) < 0.005 and abs(hi[2] - 2.888) < 0.01
# rotor frame, R, target plate radii, arrows/track
for name in ["rune_frame_mesh", "rune_r_powered", "rune_r_unpowered", "rune_r_padding", "rune_t0_target_disabled", "rune_t0_target_active", "rune_t0_padding", "rune_t0_arrows"]:
    lo, hi = geom_world_z_bounds(name)
    g = gid(name)
    print(f"{name:26s} world z[{lo[2]:+.3f},{hi[2]:+.3f}] x[{lo[0]:+.3f},{hi[0]:+.3f}] y[{lo[1]:+.3f},{hi[1]:+.3f}] mat_alpha={m.mat_rgba[m.geom_matid[g]][3] if m.geom_matid[g]>=0 else None}")
# Target plate diameter from the exported OBJ (MuJoCo stores mesh vertices in the auto
# inertial frame, so raw model.mesh_vert is rotated -- the OBJ is the source of truth).
def obj_bounds(path):
    v = np.array([[float(t) for t in line.split()[1:4]] for line in open(path) if line.startswith("v ")])
    return v.min(axis=0), v.max(axis=0)
lo, hi = obj_bounds(RUNE_MESH / "target_disabled.obj")
print("target_disabled.obj bounds: x[%.4f,%.4f] y[%.4f,%.4f] z[%.4f,%.4f] -> plate diameter %.4f m" % (
    lo[0], hi[0], lo[1], hi[1], lo[2], hi[2], hi[0] - lo[0]))
ok &= abs((hi[0] - lo[0]) - 0.300) < 2e-3 and abs((hi[1] - lo[1]) - 0.300) < 2e-3
for name in ["target_active", "target_activated", "target_completed", "padding", "legging_1", "legging_2", "legging_3", "arrows"]:
    lo, hi = obj_bounds(RUNE_MESH / (name + ".obj"))
    radial = np.sqrt(lo[0] ** 2 + lo[1] ** 2), np.sqrt(hi[0] ** 2 + hi[1] ** 2)
    print(f"  {name:18s} arm-local x[{lo[0]:+.3f},{hi[0]:+.3f}] y[{lo[1]:+.3f},{hi[1]:+.3f}] z[{lo[2]:+.3f},{hi[2]:+.3f}]")
# material uniqueness of toggle geoms
mats = {}
dups = []
for arm in range(5):
    for suffix in ["target_active", "target_activated", "target_completed", "padding", "legging_1", "legging_2", "legging_3", "arrows"] + [f"progress_{k}" for k in range(5)]:
        g = gid(f"rune_t{arm}_{suffix}")
        mat = int(m.geom_matid[g])
        if mat in mats:
            dups.append((f"rune_t{arm}_{suffix}", mats[mat]))
        mats[mat] = f"rune_t{arm}_{suffix}"
for name in ["rune_r_powered", "rune_r_unpowered"]:
    g = gid(name); mat = int(m.geom_matid[g])
    if mat in mats: dups.append((name, mats[mat]))
    mats[mat] = name
print("toggle geoms:", len(mats), "duplicate material assignments:", dups)
ok &= not dups and len(mats) == 5 * 13 + 2
# toggle geoms must be hidden at raw load except R unpowered (alpha 0) - RuneTarget drives them
print("raw-load alpha of rune_t0_target_active:", m.mat_rgba[m.geom_matid[gid('rune_t0_target_active')]][3],
      "r_powered:", m.mat_rgba[m.geom_matid[gid('rune_r_powered')]][3])
print("ngeom=%d nmat=%d nbody=%d nlight=%d" % (m.ngeom, m.nmat, m.nbody, m.nlight))
print("GEOMETRY:", "PASS" if ok else "FAIL")
