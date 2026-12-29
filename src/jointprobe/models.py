"""Independent URDF kinematics and MuJoCo's compiled joint and body frames."""

from __future__ import annotations

import math
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from pathlib import Path

import mujoco as mj
import numpy as np
from defusedxml.ElementTree import parse


@dataclass(frozen=True)
class Joint:
    name: str
    unit: str
    low: float
    high: float
    qpos: int = -1
    qvel: int = -1
    ctrl: tuple[int, ...] = ()

    def __post_init__(self):
        if not self.name or not self.low < self.high:
            raise ValueError(
                f"Expected a named, movable joint with valid limits, got {self.name!r}"
            )


def limit_difference(a, b, tol, *, sign=1, offset=0.0):
    """Report bounds in the reference coordinate, including unbounded endpoints."""
    lo, hi = sorted([sign * (b.low - offset), sign * (b.high - offset)])
    changed = [
        k
        for k, x, y in (("low", a.low, lo), ("high", a.high, hi))
        if not math.isclose(x, y, rel_tol=0, abs_tol=tol)
    ]
    shared = max(a.low, lo) < min(a.high, hi)
    if changed or not shared:
        return {
            "joint": a.name,
            "candidate_joint": b.name,
            "unit": a.unit,
            "reference": [v if math.isfinite(v) else None for v in (a.low, a.high)],
            "candidate": [v if math.isfinite(v) else None for v in (lo, hi)],
            "changed": changed,
            "shared_motion": shared,
        }


@dataclass
class Pose:
    points: list
    rotation: np.ndarray


def _vector(text):
    v = np.array([float(x) for x in text.split()])
    if v.shape != (3,) or not np.isfinite(v).all():
        raise ValueError(f"Expected three finite numbers, got {text!r}")
    return v


def _rot(axis, angle):
    c, s = math.cos(angle), math.sin(angle)
    x, y, z = axis
    return (
        c * np.eye(3)
        + (1 - c) * np.outer(axis, axis)
        + s * np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    )


def _origin(node):
    if node is None:
        return np.zeros(3), np.eye(3)
    if {"quat_xyzw", "quat", "wxyz", "xyzw", "rpy_deg"}.intersection(node.attrib):
        raise ValueError("URDF origin needs xyz/rpy")
    r, p, y = _vector(node.get("rpy", "0 0 0"))
    rot = _rot([0, 0, 1], y) @ _rot([0, 1, 0], p) @ _rot([1, 0, 0], r)
    return _vector(node.get("xyz", "0 0 0")), rot


def _urdf_tree(path):
    root = parse(path, forbid_dtd=True).getroot()
    if root.tag != "robot":
        raise ValueError("Reference must be an expanded URDF")
    links = [el.get("name") for el in root.findall("link")]
    if not links or any(not link for link in links) or len(set(links)) != len(links):
        raise ValueError("Expected unique, nonempty URDF link names")
    edges = {}
    names = set()
    for edge in root.findall("joint"):
        name = edge.get("name")
        parent, child = edge.find("parent"), edge.find("child")
        if parent is None or child is None or not name or name in names:
            raise ValueError(f"Invalid or duplicate URDF joint {name}")
        a, b = parent.get("link"), child.get("link")
        if a not in links or b not in links or b in edges:
            raise ValueError(f"Ambiguous or missing URDF link at {name}")
        names.add(name)
        edges[b] = (a, edge)
    return set(links), edges


def _urdf_step(edge, *, allow_mimic=False):
    kind = edge.get("type")
    origin = _origin(edge.find("origin"))
    if kind == "fixed":
        return (*origin, None, None)
    name = edge.get("name")
    if kind not in ("revolute", "continuous", "prismatic") or (
        not allow_mimic and edge.find("mimic") is not None
    ):
        raise ValueError(f"Need independent revolute or prismatic joints on this path ({name})")
    limits = edge.find("limit")
    low, high = -math.inf, math.inf
    if kind != "continuous":
        if limits is None or not {"lower", "upper"} <= set(limits.attrib):
            raise ValueError(f"Missing URDF limits for {name}")
        low, high = float(limits.get("lower")), float(limits.get("upper"))
        if not (math.isfinite(low) and math.isfinite(high)):
            raise ValueError(f"Expected finite limits for {name}")
    joint = Joint(name, "m" if kind == "prismatic" else "rad", low, high)
    axis_el = edge.find("axis")
    axis = _vector(axis_el.get("xyz", "1 0 0") if axis_el is not None else "1 0 0")
    norm = np.linalg.norm(axis)
    if not math.isfinite(norm) or norm < 1e-12:
        raise ValueError(f"Invalid axis for {name}")
    return (*origin, joint, axis / norm)


class Urdf:
    """Rigid serial path extracted from a URDF tree. No mesh files needed."""

    def __init__(self, path, base, tip):
        links, edges = _urdf_tree(path)
        if base == tip or not {base, tip} <= links:
            raise ValueError(f"Expected distinct URDF links {base!r} and {tip!r}")
        chain = []
        seen = set()
        while tip != base:
            if tip not in edges or tip in seen:
                raise ValueError("Base must be an ancestor of the URDF tip")
            seen.add(tip)
            tip, edge = edges[tip]
            chain.append(edge)
        self.joints = {}
        self.steps = []
        for edge in reversed(chain):
            step = _urdf_step(edge)
            self.steps.append(step)
            if joint := step[2]:
                self.joints[joint.name] = joint

    def pose(self, values):
        p, r = np.zeros(3), np.eye(3)
        points = [p.tolist()]
        for delta, rot, joint, axis in self.steps:
            p, r = p + r @ delta, r @ rot
            if joint:
                q = values.get(joint.name, 0.0)
                if joint.unit == "rad":
                    r = r @ _rot(axis, q)
                else:
                    p = p + r @ (axis * q)
            points.append(p.tolist())
        return Pose(points, r)


def _compile(path, full):
    if full:
        return mj.MjModel.from_xml_path(str(Path(path).resolve()))
    # Keep actual compiler, body transforms, joint defaults and joint
    # transmissions. No physics is stepped on this stripped model.
    root = parse(path, forbid_dtd=True).getroot()
    if root.tag != "mujoco":
        raise ValueError("Candidate must be MJCF")
    forbidden = {"plugin", "include", "replicate", "flexcomp", "composite", "attach"}
    remove = {
        "asset",
        "geom",
        "site",
        "camera",
        "light",
        "inertial",
        "sensor",
        "contact",
        "keyframe",
        "visual",
        "custom",
        "statistic",
    }
    for node in root.iter():
        if node.tag in forbidden or "file" in node.attrib:
            raise ValueError(
                f"Expand {node.tag} first or load a trusted full model with --full"
            )
        for child in list(node):
            if child.tag in remove:
                node.remove(child)
    if root.find("tendon") is not None:
        raise ValueError("Tendons require a complete model. Use --full")
    compiler = root.find("compiler")
    if compiler is None:
        compiler = ET.SubElement(root, "compiler")
    compiler.attrib.update(boundmass="0.001", boundinertia="0.000001", inertiafromgeom="false")
    if compiler.get("fusestatic") == "true":
        raise ValueError("Static fusion requires a full model")
    return mj.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))


class Mjcf:
    def __init__(self, path, *, full=False):
        model = self.model = _compile(path, full)
        self.data = mj.MjData(model)
        self.joints = {}
        self.by_qpos = {}
        self.joint_ids = {}
        self.unsupported = set()
        for i in range(model.njnt):
            j = model.joint(i)
            if (
                model.jnt_type[i]
                not in (int(mj.mjtJoint.mjJNT_SLIDE), int(mj.mjtJoint.mjJNT_HINGE))
                or not j.name
            ):
                self.unsupported.add(i)
                continue
            low, high = model.jnt_range[i] if model.jnt_limited[i] else (-math.inf, math.inf)
            ctrl = tuple(
                k
                for k in range(model.nu)
                if model.actuator_trntype[k]
                in (int(mj.mjtTrn.mjTRN_JOINT), int(mj.mjtTrn.mjTRN_JOINTINPARENT))
                and model.actuator_trnid[k, 0] == i
            )
            joint = Joint(
                j.name,
                "rad" if model.jnt_type[i] == int(mj.mjtJoint.mjJNT_HINGE) else "m",
                float(low),
                float(high),
                int(model.jnt_qposadr[i]),
                int(model.jnt_dofadr[i]),
                ctrl,
            )
            self.joints[j.name] = joint
            self.joint_ids[j.name] = i
            self.by_qpos[joint.qpos] = joint

    def path(self, base, tip):
        m = self.model
        start = mj.mj_name2id(m, mj.mjtObj.mjOBJ_BODY, base)
        cursor = mj.mj_name2id(m, mj.mjtObj.mjOBJ_BODY, tip)
        if min(start, cursor) < 0 or start == cursor:
            raise ValueError(f"Need distinct MJCF base {base!r} and tip {tip!r}")
        chain = []
        while cursor != start:
            if cursor == 0:
                raise ValueError("Base must be an ancestor of the MJCF tip")
            chain.append(cursor)
            cursor = int(m.body_parentid[cursor])
        ids = [
            i
            for body in reversed(chain)
            for i in range(
                int(m.body_jntadr[body]), int(m.body_jntadr[body] + m.body_jntnum[body])
            )
        ]
        if self.unsupported.intersection(ids):
            raise ValueError("Only named scalar joints may occur between base and tip")
        for i in range(m.neq):
            if m.eq_type[i] in (int(mj.mjtEq.mjEQ_WELD), int(mj.mjtEq.mjEQ_CONNECT)):
                bodies = [int(m.eq_obj1id[i]), int(m.eq_obj2id[i])]
                if hasattr(m, "eq_objtype") and m.eq_objtype[i] == int(mj.mjtObj.mjOBJ_SITE):
                    bodies = [int(m.site_bodyid[k]) for k in bodies if k >= 0]
                if set(bodies).intersection(chain):
                    raise ValueError("Constrained body on the selected path")
            if m.eq_type[i] == int(mj.mjtEq.mjEQ_JOINT) and {
                m.eq_obj1id[i],
                m.eq_obj2id[i],
            }.intersection(ids):
                raise ValueError("Joint equality coupling on the selected path")
        self.bodies = [start, *reversed(chain)]
        self.path_joints = [m.joint(i).name for i in ids]
        return self.path_joints

    def forward(self, values):
        m, d = self.model, self.data
        d.qpos[:] = m.qpos0
        for name, q in values.items():
            d.qpos[self.joints[name].qpos] = q
        mj.mj_kinematics(m, d)
        return d

    def pose(self, values):
        d = self.forward(values)
        a, b = self.bodies[0], self.bodies[-1]
        r = d.xmat[a].reshape(3, 3)
        points = (d.xpos[self.bodies] - d.xpos[a]) @ r
        return Pose(points.tolist(), r.T @ d.xmat[b].reshape(3, 3))
