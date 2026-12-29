"""Read joint frames from a composed OpenUSD physics stage, without running a simulator."""

from __future__ import annotations

import math
from itertools import pairwise
from pathlib import Path

import numpy as np

from .models import Joint
from .tree import Edge, Tree, transform


def _static(attr):
    if attr.GetNumTimeSamples() or (value := attr.Get()) is None:
        raise ValueError(f"Need a static USD value for {attr.GetPath()}")
    return value


def _check_transform(prim, cache):
    matrix = np.asarray(cache.GetLocalToWorldTransform(prim))
    r = matrix[:3, :3]
    if not (
        np.isfinite(matrix).all()
        and np.allclose(matrix[:, 3], [0, 0, 0, 1], atol=1e-9, rtol=0)
        and np.allclose(r.T @ r, np.eye(3), atol=1e-6, rtol=0)
        and np.linalg.det(r) > 0
    ):
        raise ValueError(
            f"Scaled, mirrored or invalid USD body {prim.GetPath()} at time {cache.GetTime()}"
        )


def _check_body(prim, default_cache):
    """Check composed rigid transforms, including animated ancestor operations."""
    from pxr import UsdGeom

    _check_transform(prim, default_cache)
    times = set()
    node = prim
    while not node.IsPseudoRoot():
        xform = UsdGeom.Xformable(node)
        if xform:
            if xform.GetXformOpOrderAttr().GetNumTimeSamples():
                raise ValueError(f"Animated USD transform order at {node.GetPath()}")
            times.update(xform.GetTimeSamples())
            if xform.GetResetXformStack():
                break
        node = node.GetParent()
    if not times:
        return

    # Default time ignores time samples. Matrix interpolation and cancelling
    # scales can also give non-rigid transforms between two rigid keys.
    cache = UsdGeom.XformCache()
    ordered = sorted(times)
    for time in ordered:
        cache.SetTime(time)
        _check_transform(prim, cache)
    for left, right in pairwise(ordered):
        cache.SetTime(left * 0.5 + right * 0.5)
        _check_transform(prim, cache)


def _frame(pos_attr, rot_attr, scale):
    from pxr import Gf

    p = np.array(_static(pos_attr), dtype=float) * scale
    q = Gf.Quatd(_static(rot_attr))
    if not np.isfinite(p).all() or not math.isclose(q.GetLength(), 1.0, abs_tol=1e-4):
        raise ValueError(f"Invalid joint frame at {pos_attr.GetPath()}")
    # Gf matrices transform row vectors. The common tree uses column vectors.
    r = np.array(Gf.Matrix3d(q.GetNormalized())).T
    return transform(p, r)


def _body(rel, bodies, anchor):
    targets = rel.GetForwardedTargets()
    if not targets or (anchor is not None and targets == [anchor]):
        return None
    if len(targets) != 1 or targets[0] not in bodies:
        raise ValueError(f"Need one direct rigid body target at {rel.GetPath()}")
    return bodies[targets[0]]


def _motion(prim, scale):
    from pxr import UsdPhysics as physics

    if prim.IsA(physics.FixedJoint):
        return None, None
    if prim.IsA(physics.RevoluteJoint):
        typed = physics.RevoluteJoint(prim)
        unit, factor = "rad", math.pi / 180
    elif prim.IsA(physics.PrismaticJoint):
        typed = physics.PrismaticJoint(prim)
        unit, factor = "m", scale
    else:
        raise ValueError(f"Unsupported USD joint {prim.GetTypeName()} at {prim.GetPath()}")
    axis = _static(typed.GetAxisAttr())
    if axis not in ("X", "Y", "Z"):
        raise ValueError(f"Invalid USD axis {axis!r} at {prim.GetPath()}")
    lo = _static(typed.GetLowerLimitAttr()) * factor
    hi = _static(typed.GetUpperLimitAttr()) * factor
    return Joint(prim.GetName(), unit, lo, hi), np.eye(3)["XYZ".index(axis)]


def load_usd(path):
    try:
        from pxr import Usd, UsdGeom
        from pxr import UsdPhysics as physics
    except ImportError as e:
        raise ValueError("USD input needs OpenUSD. Install the 'jointprobe[usd]' extra.") from e

    stage = Usd.Stage.Open(str(Path(path).resolve()))
    if errors := stage.GetCompositionErrors():
        raise ValueError(f"USD composition failed. {errors[0]}")
    scale = UsdGeom.GetStageMetersPerUnit(stage)
    if not math.isfinite(scale) or scale <= 0:
        raise ValueError("Invalid USD metersPerUnit")
    cache = UsdGeom.XformCache()
    bodies, joints = {}, []
    for prim in stage.Traverse(Usd.TraverseInstanceProxies()):
        if prim.HasAPI(physics.RigidBodyAPI):
            if not _static(physics.RigidBodyAPI(prim).GetRigidBodyEnabledAttr()):
                raise ValueError(f"Disabled USD body {prim.GetPath()}")
            if prim.GetName() in bodies.values():
                raise ValueError(f"Duplicate USD body name {prim.GetName()}")
            _check_body(prim, cache)
            bodies[prim.GetPath()] = prim.GetName()
        if prim.IsA(physics.Joint):
            joints.append(prim)
        elif "Joint" in prim.GetTypeName():
            raise ValueError(f"Unsupported USD joint schema at {prim.GetPath()}")
    edges, anchors, coupled = {}, [], set()
    default = stage.GetDefaultPrim()
    anchor = default.GetPath() if default and default.GetPath() not in bodies else None
    for prim in joints:
        raw = physics.Joint(prim)
        if not _static(raw.GetJointEnabledAttr()):
            raise ValueError(f"Disabled USD joint {prim.GetPath()}")
        schemas = str(prim.GetMetadata("apiSchemas")).lower()
        if "tendon" in schemas:
            raise ValueError(f"Tendon on USD joint {prim.GetPath()}")
        if "mimic" in schemas or "equality" in schemas:
            coupled.add(prim.GetName())
            for rel in prim.GetRelationships():
                if "mimic" in rel.GetName().lower():
                    coupled.update(target.name for target in rel.GetForwardedTargets())
        parent = _body(raw.GetBody0Rel(), bodies, anchor)
        child = _body(raw.GetBody1Rel(), bodies, anchor)
        joint, axis = _motion(prim, scale)
        if parent is None or child is None:
            if joint or parent == child:
                raise ValueError(f"Expected a fixed USD world anchor at {prim.GetPath()}")
            anchors.append(parent or child)
            continue
        if child in edges:
            raise ValueError(f"USD body {child} has multiple incoming joints")
        before = _frame(raw.GetLocalPos0Attr(), raw.GetLocalRot0Attr(), scale)
        after = _frame(raw.GetLocalPos1Attr(), raw.GetLocalRot1Attr(), scale)
        edges[child] = Edge(parent, before, joint, axis, np.linalg.inv(after))
    result = Tree("USD", set(bodies.values()), edges)
    if anchors and anchors != [result.root]:
        raise ValueError("Only a single fixed world anchor on the USD root is supported")
    result.coupled = coupled
    return result
