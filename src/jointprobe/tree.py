"""Whole-model kinematics. Matrices act on homogeneous column vectors."""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

import mujoco as mj
import numpy as np
from defusedxml.ElementTree import parse

from .models import Joint, Mjcf, _rot, _urdf_step, _urdf_tree


def transform(position, rotation):
    result = np.eye(4)
    result[:3, :3] = rotation
    result[:3, 3] = position
    return result


@dataclass
class Edge:
    parent: str
    before: np.ndarray
    joint: Joint | None
    axis: np.ndarray | None
    after: np.ndarray | None = None

    def pose(self, values):
        pose = self.before
        if self.joint:
            q = values[self.joint.name]
            if self.joint.unit == "rad":
                pose = pose @ transform(0, _rot(self.axis, q))
            else:
                pose = pose @ transform(q * self.axis, np.eye(3))
        return pose if self.after is None else pose @ self.after


class Tree:
    def __init__(self, kind, links, edges):
        roots = links - set(edges)
        if len(roots) != 1:
            raise ValueError(f"Need one {kind} tree, found roots {sorted(roots)}")
        self.kind = kind
        self.root = roots.pop()
        self.paths = {self.root: ()}
        self.coupled = set()
        self.joints = {}
        self.single_child = {}
        self.edges = {}
        todo = set(edges)
        while todo:
            ready = sorted(child for child in todo if edges[child].parent in self.paths)
            if not ready:
                raise ValueError(f"Cycle or unreachable {kind} bodies {sorted(todo)}")
            for child in ready:
                edge = self.edges[child] = edges[child]
                path = self.paths[edge.parent]
                if joint := edge.joint:
                    if joint.name in self.joints:
                        raise ValueError(f"Ambiguous {kind} joint name {joint.name}")
                    self.joints[joint.name] = joint
                    self.single_child[child] = joint.name
                    path = (*path, joint.name)
                self.paths[child] = path
                todo.remove(child)

    def forward(self, values):
        poses = {self.root: np.eye(4)}
        for child, edge in self.edges.items():
            poses[child] = poses[edge.parent] @ edge.pose(values)
        return poses


class CompiledTree:
    """Use MuJoCo's kinematics, retaining qpos0 on the floating root."""

    kind = "MJCF"

    def __init__(self, path, *, full):
        self.source = Mjcf(path, full=full)
        m = self.source.model
        self.coupled = set()
        if m.ntendon or any(t != int(mj.mjtEq.mjEQ_JOINT) for t in m.eq_type):
            raise ValueError("Whole-model audit cannot compare MJCF tendons or closed loops")
        for ids in zip(m.eq_obj1id, m.eq_obj2id):
            self.coupled.update(m.joint(i).name for i in ids if i >= 0)
        names = [m.body(i).name for i in range(m.nbody)]
        if not all(names) or len(set(names)) != len(names):
            raise ValueError("Need unique MJCF body names")
        root_ids = [i for i in range(1, m.nbody) if m.body_parentid[i] == 0]
        self.root_id = root_ids[0] if len(root_ids) == 1 else 0
        self.root = names[self.root_id]
        self.names = names
        self.joints = self.source.joints
        self.single_child = {}
        self.paths = {self.root: ()}
        for body in range(1, m.nbody):
            start = int(m.body_jntadr[body])
            ids = range(start, start + int(m.body_jntnum[body]))
            if body == self.root_id:
                if any(m.jnt_type[i] != int(mj.mjtJoint.mjJNT_FREE) for i in ids):
                    raise ValueError("Need a fixed or floating MJCF base")
                continue
            if self.source.unsupported.intersection(ids):
                raise ValueError(f"Need named scalar joints on {names[body]}")
            if len(ids) == 1:
                self.single_child[names[body]] = m.joint(start).name
            parent = self.paths[names[m.body_parentid[body]]]
            self.paths[names[body]] = (*parent, *(m.joint(i).name for i in ids))

    def forward(self, values):
        data = self.source.forward(values)
        r = data.xmat[self.root_id].reshape(3, 3)
        p = data.xpos[self.root_id]
        return {
            name: transform(r.T @ (data.xpos[i] - p), r.T @ data.xmat[i].reshape(3, 3))
            for i, name in enumerate(self.names)
            if name in self.paths
        }


def load_tree(path, *, full=False):
    if Path(path).suffix.lower() in {".usd", ".usda", ".usdc", ".usdz"}:
        from .usd import load_usd

        return load_usd(path)
    if parse(path, forbid_dtd=True).getroot().tag == "mujoco":
        return CompiledTree(path, full=full)
    links, raw = _urdf_tree(path)
    edges = {}
    coupled = set()
    for child, (parent, node) in raw.items():
        p, r, joint, axis = _urdf_step(node, allow_mimic=True)
        if (mimic := node.find("mimic")) is not None:
            coupled.update([node.get("name"), mimic.get("joint")])
        edges[child] = Edge(parent, transform(p, r), joint, axis)
    result = Tree("URDF", links, edges)
    if not coupled <= result.joints.keys():
        raise ValueError("Invalid URDF mimic target")
    result.coupled = coupled
    return result
