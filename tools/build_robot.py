#!/usr/bin/env python3
"""Builds the Microduck robot assets for the Godot simulator from the official MJCF.

Source of truth: pollen-robotics/microduck_rl (src/mjlab_microduck/robot/microduck/)
  - robot_walk.xml          kinematic tree, inertials, visual geoms, sensor sites
  - robot_allcollisions.xml collision geoms
  - assets/*.stl            meshes (CC BY-NC-SA 4.0, Pollen Robotics)

Outputs (relative to the package root):
  Assets/robot/<link>.glb          decimated visual meshes, Godot axes, link frame
  Scenes/robot/microduck.tscn      RigidBody3D per link, Generic6DOFJoint3D per joint, sensors
  Scenes/robot/microduck_model.gd  joint table, HOME pose and spawn height
  urdf/microduck.urdf              URDF for RViz (published on /robot_description)
  urdf/meshes/*.stl                original meshes referenced by the URDF

The upstream model has no beak joint (the jaw is merged into the head). The jaw meshes are
split into their own link, hinged like adityakamath/microduck_description (0..0.5 rad).

Usage: build_robot.py [--source DIR]   (DIR = a microduck_rl checkout; cloned if omitted)
Needs numpy and scipy only.
"""
import argparse
import json
import math
import shutil
import struct
import subprocess
import tempfile
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
from scipy.spatial import ConvexHull

PKG = Path(__file__).resolve().parent.parent
UPSTREAM = "https://github.com/pollen-robotics/microduck_rl"
MJCF_DIR = "src/mjlab_microduck/robot/microduck"

# MJCF body -> link name (URDF / TF / Godot node)
LINK_NAMES = {
    "trunk_base": "trunk_base",
    "yaw2roll": "yaw2roll_left", "hip_l": "hip_left", "upper_leg_left": "upper_leg_left",
    "leg": "leg_left", "ankle_left": "ankle_left",
    "bearing_roll": "yaw2roll_right", "hip_l_2": "hip_right", "upper_leg_right": "upper_leg_right",
    "leg_2": "leg_right", "ankle_right": "ankle_right",
    "neck": "neck", "neck_pitch": "neck_pitch", "yaw_roll_motion": "yaw_roll_motion",
    "jaw_soft": "head",
}
# Bus order of the real robot (actuator order of the MJCF), beak last
JOINT_ORDER = [
    "left_hip_yaw", "left_hip_roll", "left_hip_pitch", "left_knee", "left_ankle",
    "neck_pitch", "head_pitch", "head_yaw", "head_roll",
    "right_hip_yaw", "right_hip_roll", "right_hip_pitch", "right_knee", "right_ankle",
    "jaw",
]
# HOME pose from microduck_constants.py (HOME_FRAME)
HOME = {
    "left_hip_roll": -0.0873, "right_hip_roll": 0.0873,
    "left_hip_pitch": -0.4579, "right_hip_pitch": 0.4579,
    "left_knee": -0.0049, "right_knee": 0.0049,
    "left_ankle": 0.4530, "right_ankle": -0.4530,
    "neck_pitch": 0.3491, "head_pitch": 0.3491,
}
# Beak: meshes moved from the head, hinge 2 cm behind the head frame about its Y axis
JAW_MESHES = ("jaw", "jaw_soft")
JAW_MASS = 0.015
JAW_PIVOT = (0.0, 0.0, -0.02)
JAW_RANGE = (0.0, 0.5)
# Parts too small or too internal to be worth a collision hull
COLLISION_SKIP = ("seeed_bearing", "speaker", "lens", "m12_lens_holder", "pcb", "elec_",
                  "noenoeil", "banana_pcb_locker")
SOLE_MESHES = ("sole_left", "sole_right")
MAX_HULL_POINTS = 48
# Sole friction. The MJCF says 1.0, but MuJoCo's soft contacts slip more than Jolt's rigid
# contact patches: 0.5 matches the upstream MuJoCo model best with the official velstand policy
# (turn rate 0.99 vs 1.03 rad/s for a 0.8 command, tools/policy_eval.py vs mujoco_reference.py),
# and velstand still gets up from falls on it (tools/getup_eval.py).
SOLE_FRICTION = 0.5
DECIMATE_CELL = 0.0005  # m, vertex clustering grid for visual meshes

# Floor on the simulated principal moments (kg·m²). Links of a few grams between heavy ones
# leave Jolt's iterative solver with spurious spin; this keeps them solvable while adding
# little to the whole-body inertia (trunk ~1.4e-4).
SIM_MIN_INERTIA = 2e-5

# XL330 as identified in joints_properties.xml (class "chosen_actuator")
ACTUATOR = {"kp": 0.55, "max_torque": 0.96, "damping": 0.053, "frictionloss": 0.0048,
            "armature": 0.0018, "max_velocity": 10.0}

# ROS axes (x fwd, y left, z up) -> Godot axes (x right, y up, -z fwd)
M = np.array([[0.0, -1.0, 0.0], [0.0, 0.0, 1.0], [-1.0, 0.0, 0.0]])
MH = np.eye(4)
MH[:3, :3] = M


# --- math -----------------------------------------------------------------------------------

def quat_to_R(q):
    w, x, y, z = q / np.linalg.norm(q)
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def tf(R=None, p=None):
    T = np.eye(4)
    if R is not None:
        T[:3, :3] = R
    if p is not None:
        T[:3, 3] = p
    return T


def elem_tf(e):
    p = [float(v) for v in e.get("pos", "0 0 0").split()]
    q = np.array([float(v) for v in e.get("quat", "1 0 0 0").split()])
    return tf(quat_to_R(q), p)


def rot(axis, angle):
    c, s = math.cos(angle), math.sin(angle)
    if axis == "x":
        return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])
    if axis == "z":
        return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
    raise ValueError(axis)


def to_godot(T):
    """A ROS-axes transform, expressed in Godot axes."""
    return MH @ T @ MH.T


def rpy(R):
    cp = math.hypot(R[2, 1], R[2, 2])
    if cp < 1e-9:  # pitch ±90°: roll and yaw are coupled, fold it all into roll
        return math.atan2(-R[1, 2], R[1, 1]), math.atan2(-R[2, 0], cp), 0.0
    return (math.atan2(R[2, 1], R[2, 2]),
            math.atan2(-R[2, 0], cp),
            math.atan2(R[1, 0], R[0, 0]))


def fmt(x):
    return f"{x:.9g}" if abs(x) > 1e-12 else "0"


def tscn_tf(T):
    R, p = T[:3, :3], T[:3, 3]
    vals = list(R.reshape(-1)) + list(p)  # Godot serializes the basis row by row
    return "Transform3D(" + ", ".join(fmt(v) for v in vals) + ")"


# --- meshes ---------------------------------------------------------------------------------

_stl_cache = {}


def load_stl(path):
    if path not in _stl_cache:
        data = path.read_bytes()
        n = struct.unpack("<I", data[80:84])[0]
        rec = np.frombuffer(data[84:84 + n * 50],
                            dtype=np.dtype([("n", "<3f4"), ("v", "<9f4"), ("a", "<u2")]))
        _stl_cache[path] = rec["v"].reshape(-1, 3, 3).astype(np.float64)
    return _stl_cache[path]


def transform_points(T, pts):
    return pts @ T[:3, :3].T + T[:3, 3]


def simplify(tris, cell):
    """Vertex-clustering decimation. tris (T,3,3) -> positions, normals, indices.
    Vertices are split where faces meet at a sharp angle so edges stay crisp."""
    v = tris.reshape(-1, 3)
    keys = np.floor(v / cell).astype(np.int64)
    _, cid, counts = np.unique(keys, axis=0, return_inverse=True, return_counts=True)
    cid = cid.reshape(-1)
    centers = np.zeros((counts.size, 3))
    np.add.at(centers, cid, v)
    centers /= counts[:, None]
    t = cid.reshape(-1, 3)
    keep = (t[:, 0] != t[:, 1]) & (t[:, 1] != t[:, 2]) & (t[:, 0] != t[:, 2])
    t = t[keep]
    _, first = np.unique(np.sort(t, axis=1), axis=0, return_index=True)
    t = t[np.sort(first)]
    p = centers[t]
    fn = np.cross(p[:, 1] - p[:, 0], p[:, 2] - p[:, 0])
    area = np.linalg.norm(fn, axis=1)
    ok = area > 1e-14
    t, fn, area = t[ok], fn[ok], area[ok]
    un = fn / area[:, None]
    # One output vertex per (cluster, coarse normal direction)
    qn = np.round(un * 1.5).astype(np.int64)
    corner_keys = np.concatenate([t.reshape(-1, 1), np.repeat(qn, 3, axis=0)], axis=1)
    _, vid = np.unique(corner_keys, axis=0, return_inverse=True)
    vid = vid.reshape(-1)
    nv = vid.max() + 1
    normals = np.zeros((nv, 3))
    np.add.at(normals, vid, np.repeat(fn, 3, axis=0))
    normals /= np.maximum(np.linalg.norm(normals, axis=1), 1e-12)[:, None]
    positions = np.zeros((nv, 3))
    positions[vid] = centers[t.reshape(-1)]
    return positions.astype(np.float32), normals.astype(np.float32), vid.astype(np.uint32)


def write_glb(path, name, primitives):
    """primitives: list of (rgba, positions, normals, indices)."""
    blob = bytearray()
    views, accessors, prims, materials = [], [], [], []

    def add_view(data, target):
        while len(blob) % 4:
            blob.append(0)
        views.append({"buffer": 0, "byteOffset": len(blob), "byteLength": len(data), "target": target})
        blob.extend(data)
        return len(views) - 1

    for i, (rgba, pos, nrm, idx) in enumerate(primitives):
        pv = add_view(pos.tobytes(), 34962)
        accessors.append({"bufferView": pv, "componentType": 5126, "count": len(pos), "type": "VEC3",
                          "min": pos.min(0).tolist(), "max": pos.max(0).tolist()})
        nv = add_view(nrm.tobytes(), 34962)
        accessors.append({"bufferView": nv, "componentType": 5126, "count": len(nrm), "type": "VEC3"})
        iv = add_view(idx.tobytes(), 34963)
        accessors.append({"bufferView": iv, "componentType": 5125, "count": len(idx), "type": "SCALAR"})
        materials.append({"name": f"{name}_{i}", "pbrMetallicRoughness": {
            "baseColorFactor": list(rgba), "metallicFactor": 0.0, "roughnessFactor": 0.65}})
        prims.append({"attributes": {"POSITION": len(accessors) - 3, "NORMAL": len(accessors) - 2},
                      "indices": len(accessors) - 1, "material": i})
    while len(blob) % 4:
        blob.append(0)
    gltf = {"asset": {"version": "2.0", "generator": "microduck_rclgd build_robot.py"},
            "scene": 0, "scenes": [{"nodes": [0]}], "nodes": [{"name": name, "mesh": 0}],
            "meshes": [{"name": name, "primitives": prims}], "materials": materials,
            "buffers": [{"byteLength": len(blob)}], "bufferViews": views, "accessors": accessors}
    js = json.dumps(gltf, separators=(",", ":")).encode()
    js += b" " * (-len(js) % 4)
    out = struct.pack("<III", 0x46546C67, 2, 12 + 8 + len(js) + 8 + len(blob))
    out += struct.pack("<II", len(js), 0x4E4F534A) + js
    out += struct.pack("<II", len(blob), 0x004E4942) + bytes(blob)
    path.write_bytes(out)


def write_stl(path, tris):
    n = np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0])
    n /= np.maximum(np.linalg.norm(n, axis=1), 1e-12)[:, None]
    rec = np.zeros(len(tris), dtype=np.dtype([("n", "<3f4"), ("v", "<9f4"), ("a", "<u2")]))
    rec["n"] = n
    rec["v"] = tris.reshape(-1, 9)
    path.write_bytes(b"microduck_rclgd decimated mesh".ljust(80, b" ") + struct.pack("<I", len(tris)) + rec.tobytes())


def hull_points(pts):
    """Convex hull vertices, reduced to at most MAX_HULL_POINTS."""
    pts = pts[ConvexHull(pts).vertices]
    if len(pts) <= MAX_HULL_POINTS:
        return pts
    # Farthest point sampling keeps the extremes, so the reduced hull stays close to the original
    chosen = [int(np.argmax(np.linalg.norm(pts - pts.mean(0), axis=1)))]
    dist = np.linalg.norm(pts - pts[chosen[0]], axis=1)
    for _ in range(MAX_HULL_POINTS - 1):
        i = int(np.argmax(dist))
        chosen.append(i)
        dist = np.minimum(dist, np.linalg.norm(pts - pts[i], axis=1))
    return pts[chosen]


def inside(pts, hull_pts, tol=1e-4):
    eq = ConvexHull(hull_pts).equations
    return bool(np.all(pts @ eq[:, :3].T + eq[:, 3] <= tol))


# --- model ----------------------------------------------------------------------------------

class Link:
    def __init__(self, name):
        self.name = name
        self.parent = None       # Link
        self.joint = None        # (name, lower, upper)
        self.world = np.eye(4)   # link frame at zero joint angles (ROS world)
        self.mass = 0.0
        self.com = np.zeros(3)
        self.inertia = np.eye(3) * 1e-6
        self.visuals = []        # (mesh, T link-local, rgba)
        self.collisions = []     # (mesh, T link-local)
        self.sites = {}          # name -> T link-local


def parse(source):
    walk = ET.parse(source / MJCF_DIR / "robot_walk.xml").getroot()
    coll = ET.parse(source / MJCF_DIR / "robot_allcollisions.xml").getroot()
    colors = {m.get("name"): [float(v) for v in m.get("rgba").split()] for m in walk.iter("material")}
    collision_geoms = {}
    for b in coll.iter("body"):
        collision_geoms[b.get("name")] = [(g.get("mesh"), elem_tf(g)) for g in b.findall("geom")
                                          if g.get("class") == "collision" and g.get("mesh")]
    links = []

    def walk_body(b, parent, W_parent):
        link = Link(LINK_NAMES[b.get("name")])
        link.parent = parent
        link.world = W_parent @ elem_tf(b)
        j = b.find("joint")
        if j is not None and j.get("type", "hinge") == "hinge":
            assert j.get("axis", "0 0 1").split() == ["0", "0", "1"] and "pos" not in j.attrib
            lo, hi = (float(v) for v in j.get("range").split())
            link.joint = (j.get("name"), lo, hi)
        inertial = b.find("inertial")
        link.mass = float(inertial.get("mass"))
        link.com = np.array([float(v) for v in inertial.get("pos").split()])
        ixx, iyy, izz, ixy, ixz, iyz = (float(v) for v in inertial.get("fullinertia").split())
        link.inertia = np.array([[ixx, ixy, ixz], [ixy, iyy, iyz], [ixz, iyz, izz]])
        for g in b.findall("geom"):
            if g.get("class") == "visual":
                link.visuals.append((g.get("mesh"), elem_tf(g), colors[g.get("material")]))
        link.collisions = list(collision_geoms.get(b.get("name"), []))
        for s in b.findall("site"):
            link.sites[s.get("name")] = elem_tf(s)
        links.append(link)
        for c in b.findall("body"):
            walk_body(c, link, link.world)

    walk_body(walk.find("worldbody").find("body"), None, np.eye(4))
    return links


def split_jaw(links, source):
    head = next(l for l in links if l.name == "head")
    jaw = Link("jaw")
    jaw.parent = head
    jaw.joint = ("jaw",) + JAW_RANGE
    J = tf(rot("x", -math.pi / 2), JAW_PIVOT)  # hinge Z = head Y
    jaw.world = head.world @ J
    Jinv = np.linalg.inv(J)
    jaw.visuals = [(m, Jinv @ T, c) for m, T, c in head.visuals if m in JAW_MESHES]
    head.visuals = [v for v in head.visuals if v[0] not in JAW_MESHES]
    jaw.collisions = [(m, Jinv @ T) for m, T in head.collisions if m in JAW_MESHES]
    head.collisions = [c for c in head.collisions if c[0] not in JAW_MESHES]
    if not jaw.collisions:
        jaw.collisions = [(m, T) for m, T, _ in jaw.visuals if m == "jaw"]
    # Inertia of a solid box spanning the jaw meshes; its mass comes out of the head
    pts = np.concatenate([transform_points(T, load_stl(source / MJCF_DIR / "assets" / f"{m}.stl").reshape(-1, 3))
                          for m, T, _ in jaw.visuals])
    lo, hi = pts.min(0), pts.max(0)
    d = hi - lo
    jaw.mass = JAW_MASS
    jaw.com = (lo + hi) / 2
    jaw.inertia = np.diag([d[1] ** 2 + d[2] ** 2, d[0] ** 2 + d[2] ** 2, d[0] ** 2 + d[1] ** 2]) * JAW_MASS / 12
    head.mass -= JAW_MASS
    links.insert(links.index(head) + 1, jaw)


def principal_frame(link, simulated=False):
    """Principal moments and the body frame (COM, principal axes) in the link frame.
    simulated=True floors the moments at SIM_MIN_INERTIA. The rotor armature is NOT added
    here: it is joint-space in MuJoCo, and attached to a body it would also resist whole-body
    rotation (tens of times the trunk's own inertia)."""
    inertia = link.inertia.copy()
    vals, vecs = np.linalg.eigh(inertia)
    if simulated:
        vals = np.maximum(vals, SIM_MIN_INERTIA)
    if np.linalg.det(vecs) < 0:
        vecs[:, 2] *= -1
    return vals, tf(vecs, link.com)  # body (COM, principal axes) in the link frame


def fk(links, q):
    """Link world transforms (ROS) for joint angles q (by name)."""
    out = {}
    for l in links:
        if l.parent is None:
            out[l.name] = l.world
            continue
        rel = np.linalg.inv(l.parent.world) @ l.world
        angle = q.get(l.joint[0], 0.0) if l.joint else 0.0
        out[l.name] = out[l.parent.name] @ rel @ tf(rot("z", angle))
    return out


# --- writers --------------------------------------------------------------------------------

def build_visuals(links, source):
    out_dir = PKG / "Assets/robot"
    out_dir.mkdir(parents=True, exist_ok=True)
    stats = []
    for l in links:
        groups = {}
        for mesh, T, rgba in l.visuals:
            tris = load_stl(source / MJCF_DIR / "assets" / f"{mesh}.stl")
            pts = transform_points(T, tris.reshape(-1, 3)) @ M.T  # link frame, Godot axes
            groups.setdefault(tuple(round(c, 4) for c in rgba), []).append(pts.reshape(-1, 3, 3))
        prims, n_in, n_out = [], 0, 0
        for rgba, parts in groups.items():
            tris = np.concatenate(parts)
            pos, nrm, idx = simplify(tris, DECIMATE_CELL)
            n_in += len(tris)
            n_out += len(idx) // 3
            prims.append((rgba, pos, nrm, idx))
        write_glb(out_dir / f"{l.name}.glb", l.name, prims)
        stats.append((l.name, n_in, n_out))
    return stats


def build_collisions(links, source):
    """Per link: list of (hull points in the link frame, is_sole)."""
    shapes = {}
    for l in links:
        hulls = []
        for mesh, T in l.collisions:
            if any(mesh.startswith(s) for s in COLLISION_SKIP):
                continue
            pts = transform_points(T, load_stl(source / MJCF_DIR / "assets" / f"{mesh}.stl").reshape(-1, 3))
            hulls.append((hull_points(np.unique(pts.round(6), axis=0)), mesh in SOLE_MESHES))
        kept = [h for i, h in enumerate(hulls)
                if h[1] or not any(j != i and inside(h[0], o[0]) for j, o in enumerate(hulls))]
        shapes[l.name] = kept
    return shapes


def write_scene(links, shapes, home_height):
    lines_ext, lines_sub, lines_nodes = [], [], []
    ext_id = {}

    def ext(kind, path):
        if path not in ext_id:
            ext_id[path] = f"{len(ext_id) + 1}"
            lines_ext.append(f'[ext_resource type="{kind}" path="{path}" id="{ext_id[path]}"]')
        return ext_id[path]

    sub_n = [0]

    def sub(kind, body):
        sub_n[0] += 1
        sid = f"{kind}_{sub_n[0]}"
        lines_sub.append(f'[sub_resource type="{kind}" id="{sid}"]\n{body}\n')
        return sid

    robot_script = ext("Script", "res://Scenes/robot/microduck.gd")
    hub_script = ext("Script", "res://addons/microduck_sensors/sensor_hub.gd")
    imu_script = ext("Script", "res://addons/microduck_sensors/microduck_imu.gd")
    cam_script = ext("Script", "res://addons/microduck_sensors/microduck_camera.gd")
    tof_script = ext("Script", "res://addons/microduck_sensors/microduck_tof_8x8.gd")
    foot_script = ext("Script", "res://addons/microduck_sensors/microduck_foot_contact.gd")
    body_mat = sub("PhysicsMaterial", "friction = 0.6")
    sole_mat = sub("PhysicsMaterial", f"friction = {SOLE_FRICTION}")

    lines_nodes.append(f'[node name="Microduck" type="Node3D"]\nscript = ExtResource("{robot_script}")\n')
    lines_nodes.append(f'[node name="SensorHub" type="Node" parent="."]\nscript = ExtResource("{hub_script}")\n')
    lines_nodes.append('[node name="Links" type="Node3D" parent="."]\n')
    lines_nodes.append('[node name="Joints" type="Node3D" parent="."]\n')

    for l in links:
        vals, P = principal_frame(l, simulated=True)
        body_world = to_godot(l.world @ P)
        frame_in_body = to_godot(np.linalg.inv(P))
        inertia = (vals[1], vals[2], vals[0])  # principal axes (x, y, z) ROS -> Godot (-y, z, -x)
        has_sole = any(s for _, s in shapes[l.name])
        lines_nodes.append(
            f'[node name="{l.name}" type="RigidBody3D" parent="Links"]\n'
            f'transform = {tscn_tf(body_world)}\n'
            f'collision_layer = 2\ncollision_mask = 1\n'
            f'physics_material_override = SubResource("{sole_mat if has_sole else body_mat}")\n'
            f'mass = {fmt(l.mass)}\n'
            f'center_of_mass_mode = 1\n'
            f'inertia = Vector3({", ".join(fmt(v) for v in inertia)})\n'
            f'can_sleep = false\n'
            + ('contact_monitor = true\nmax_contacts_reported = 8\n' if has_sole else ''))
        lines_nodes.append(f'[node name="Frame" type="Node3D" parent="Links/{l.name}"]\n'
                           f'transform = {tscn_tf(frame_in_body)}\n')
        glb = ext("PackedScene", f"res://Assets/robot/{l.name}.glb")
        lines_nodes.append(f'[node name="Visual" parent="Links/{l.name}/Frame" instance=ExtResource("{glb}")]\n')
        for i, (pts, _) in enumerate(shapes[l.name]):
            pts_body = transform_points(np.linalg.inv(P), pts) @ M.T
            shape = sub("ConvexPolygonShape3D",
                        "points = PackedVector3Array(" + ", ".join(fmt(v) for v in pts_body.reshape(-1)) + ")")
            lines_nodes.append(f'[node name="Collision{i}" type="CollisionShape3D" parent="Links/{l.name}"]\n'
                               f'shape = SubResource("{shape}")\n')

    # Joints: at the child link frame, free about local Z = the link's ROS z (Godot local +Y).
    # Generic6DOFJoint3D rather than HingeJoint3D for its implicit angular spring (the servo).
    hinge_q = tf(rot("x", -math.pi / 2))
    for l in links:
        if not l.joint:
            continue
        lines_nodes.append(
            f'[node name="{l.joint[0]}" type="Generic6DOFJoint3D" parent="Joints"]\n'
            f'transform = {tscn_tf(to_godot(l.world) @ hinge_q)}\n'
            f'node_a = NodePath("../../Links/{l.parent.name}")\n'
            f'node_b = NodePath("../../Links/{l.name}")\n')

    # Sensors, mounted at the MJCF sites. Site frames are x forward, z up (ROS axes).
    head = next(l for l in links if l.name == "head")
    trunk = links[0]

    def sensor(name, link, site, script, props):
        body = "\n".join(f"{k} = {v}" for k, v in props.items())
        lines_nodes.append(f'[node name="{name}" type="Node3D" parent="Links/{link.name}/Frame"]\n'
                           f'transform = {tscn_tf(to_godot(link.sites[site]))}\n'
                           f'script = ExtResource("{script}")\n{body}\n')

    sensor("Imu", trunk, "imu", imu_script,
           {"frame_id": '"imu_link"', "parent_frame_id": '"trunk_base"', "topic": '"/imu/data"', "rate": 100.0})
    sensor("HeadImu", head, "head_imu", imu_script,
           {"frame_id": '"head_imu_link"', "parent_frame_id": '"head"', "topic": '"/head_imu/data"', "rate": 60.0})
    sensor("HeadCamera", head, "head_camera", cam_script,
           {"frame_id": '"head_camera_link"', "parent_frame_id": '"head"', "topic_prefix": '"/head_camera"'})
    sensor("Tof", head, "tof", tof_script,
           {"frame_id": '"tof_link"', "parent_frame_id": '"head"', "topic_prefix": '"/tof"'})
    lines_nodes.append(f'[node name="FootContact" type="Node3D" parent="." node_paths=PackedStringArray("left_foot", "right_foot")]\nscript = ExtResource("{foot_script}")\n'
                       'left_foot = NodePath("../Links/ankle_left")\nright_foot = NodePath("../Links/ankle_right")\n')

    text = (f"[gd_scene load_steps={len(ext_id) + sub_n[0] + 1} format=3]\n\n" + "\n".join(lines_ext)
            + "\n\n" + "\n".join(lines_sub) + "\n" + "\n".join(lines_nodes))
    (PKG / "Scenes/robot/microduck.tscn").write_text(text)


def write_model(links, home_height):
    by_name = {l.joint[0]: l for l in links if l.joint}
    rows = []
    for l in links:  # topological order: parents first
        if not l.joint:
            continue
        name, lo, hi = l.joint
        rows.append(f'\t{{"name": "{name}", "parent": "{l.parent.name}", "child": "{l.name}", '
                    f'"lower": {fmt(lo)}, "upper": {fmt(hi)}, "home": {fmt(HOME.get(name, 0.0))}}},')
    assert sorted(by_name) == sorted(JOINT_ORDER)
    act = "\n".join(f'\t"{k}": {fmt(v)},' for k, v in ACTUATOR.items())
    text = f'''class_name MicroduckModel
extends RefCounted
## Generated by tools/build_robot.py from pollen-robotics/microduck_rl. Do not edit.

## Root link (free floating)
const ROOT_LINK := "{links[0].name}"
## Height of the root link frame above the ground in the HOME pose (m)
const HOME_HEIGHT := {fmt(home_height)}
## Joints in kinematic order (parents first). Angles in rad, URDF sign convention.
const JOINTS: Array[Dictionary] = [
{chr(10).join(rows)}
]
## Order of the joints in /joint_states (the robot's bus order, beak last)
const JOINT_ORDER: PackedStringArray = [{", ".join(f'"{n}"' for n in JOINT_ORDER)}]
## XL330 position actuator identified upstream (MJCF class "chosen_actuator")
const ACTUATOR := {{
{act}
}}
'''
    (PKG / "Scenes/robot/microduck_model.gd").write_text(text)


def write_urdf(links, source):
    mesh_dir = PKG / "urdf/meshes"
    mesh_dir.mkdir(parents=True, exist_ok=True)
    (mesh_dir / ".gdignore").write_text("")
    for old in mesh_dir.glob("*.stl"):
        old.unlink()
    used = sorted({m for l in links for m, _, _ in l.visuals})
    for m in used:  # Decimated like the Godot meshes, so RViz stays light too
        pos, _, idx = simplify(load_stl(source / MJCF_DIR / "assets" / f"{m}.stl"), DECIMATE_CELL)
        write_stl(mesh_dir / f"{m}.stl", pos[idx].reshape(-1, 3, 3))

    def origin(T):
        r = rpy(T[:3, :3])
        return (f'<origin xyz="{" ".join(fmt(v) for v in T[:3, 3])}" '
                f'rpy="{" ".join(fmt(v) for v in r)}"/>')

    out = ['<?xml version="1.0"?>',
           '<!-- Generated by microduck_rclgd tools/build_robot.py from pollen-robotics/microduck_rl.',
           '     Meshes: CC BY-NC-SA 4.0, Pollen Robotics (see LICENSE-MODELS.md). -->',
           '<robot name="microduck">',
           '  <link name="base_link"/>',
           '  <joint name="base_joint" type="fixed"><parent link="base_link"/><child link="trunk_base"/>'
           '<origin xyz="0 0 0" rpy="0 0 0"/></joint>']
    for l in links:
        vals, P = principal_frame(l)
        out.append(f'  <link name="{l.name}">')
        out.append(f'    <inertial>{origin(P)}<mass value="{fmt(l.mass)}"/>'
                   f'<inertia ixx="{fmt(vals[0])}" iyy="{fmt(vals[1])}" izz="{fmt(vals[2])}" '
                   'ixy="0" ixz="0" iyz="0"/></inertial>')
        for mesh, T, rgba in l.visuals:
            out.append(f'    <visual>{origin(T)}<geometry><mesh filename="package://microduck_rclgd/urdf/meshes/'
                       f'{mesh}.stl"/></geometry><material name="{mesh}"><color rgba="'
                       f'{" ".join(fmt(c) for c in rgba)}"/></material></visual>')
        out.append('  </link>')
        if l.joint:
            name, lo, hi = l.joint
            rel = np.linalg.inv(l.parent.world) @ l.world
            out.append(f'  <joint name="{name}" type="revolute"><parent link="{l.parent.name}"/>'
                       f'<child link="{l.name}"/>{origin(rel)}<axis xyz="0 0 1"/>'
                       f'<limit lower="{fmt(lo)}" upper="{fmt(hi)}" effort="{ACTUATOR["max_torque"]}" '
                       f'velocity="{ACTUATOR["max_velocity"]}"/>'
                       f'<dynamics damping="{ACTUATOR["damping"]}" friction="{ACTUATOR["frictionloss"]}"/></joint>')
    head = next(l for l in links if l.name == "head")
    for frame, link, site in (("imu_link", links[0], "imu"), ("head_imu_link", head, "head_imu"),
                              ("head_camera_link", head, "head_camera"), ("tof_link", head, "tof")):
        out.append(f'  <link name="{frame}"/>')
        out.append(f'  <joint name="{frame}_joint" type="fixed"><parent link="{link.name}"/>'
                   f'<child link="{frame}"/>{origin(link.sites[site])}</joint>')
    out.append('</robot>\n')
    (PKG / "urdf/microduck.urdf").write_text("\n".join(out))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--source", type=Path, help="microduck_rl checkout (cloned when omitted)")
    args = ap.parse_args()
    tmp = None
    source = args.source
    if source is None:
        tmp = tempfile.mkdtemp(prefix="microduck_rl_")
        source = Path(tmp)
        subprocess.run(["git", "clone", "-q", "--depth", "1", "--filter=blob:none", "--sparse", UPSTREAM, tmp], check=True)
        subprocess.run(["git", "-C", tmp, "sparse-checkout", "set", "--no-cone", f"/{MJCF_DIR}/*.xml",
                        f"/{MJCF_DIR}/assets/*.stl", "/LICENSE-MODELS.md"], check=True)
    rev = subprocess.run(["git", "-C", str(source), "rev-parse", "HEAD"], capture_output=True, text=True).stdout.strip()

    links = parse(source)
    split_jaw(links, source)

    shapes = build_collisions(links, source)
    # Spawn height: the lowest sole hull point touches the ground in the HOME pose
    home = fk(links, HOME)
    lowest = min(transform_points(home[l.name], pts)[:, 2].min()
                 for l in links for pts, sole in shapes[l.name] if sole)
    home_height = home[links[0].name][2, 3] - lowest + 0.0005

    stats = build_visuals(links, source)
    write_scene(links, shapes, home_height)
    write_model(links, home_height)
    write_urdf(links, source)

    total_in = sum(s[1] for s in stats)
    total_out = sum(s[2] for s in stats)
    print(f"microduck_rl @ {rev or 'unknown'}")
    print(f"{len(links)} links, {sum(1 for l in links if l.joint)} joints, "
          f"{sum(len(s) for s in shapes.values())} collision hulls, "
          f"mass {sum(l.mass for l in links):.4f} kg, HOME height {home_height:.4f} m")
    print(f"visual triangles {total_in} -> {total_out}")
    if tmp:
        shutil.rmtree(tmp, ignore_errors=True)


if __name__ == "__main__":
    main()
