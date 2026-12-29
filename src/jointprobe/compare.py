"""Probe observable link motion under one scalar change at a time."""

from __future__ import annotations

import math
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from .models import Joint, Mjcf, Urdf, limit_difference


def _names(names):
    if (
        not isinstance(names, list)
        or not names
        or not all(isinstance(k, str) and k for k in names)
        or len(set(names)) != len(names)
    ):
        raise ValueError("Expected a nonempty ordered list of unique joint names")
    return names


def _joints(model, names):
    missing = [n for n in _names(names) if n not in model.joints]
    if missing:
        raise ValueError(f"No named scalar MJCF joint for {missing}")
    return [model.joints[n] for n in names]


def layout(mjcf, names, *, full=False):
    """Index names from the actual training runtime. No traversal convention is assumed."""
    model = Mjcf(mjcf, full=full)
    joints = _joints(model, names)
    return {
        "names": names,
        "qpos": [j.qpos for j in joints],
        "qvel": [j.qvel for j in joints],
        "actuators": [list(j.ctrl) for j in joints],
    }


@dataclass(frozen=True)
class Binding:
    ref: Joint
    actual: Joint
    sign: int
    offset: float
    start: float
    low: float
    high: float

    def mapped(self, value):
        return self.sign * value + self.offset


def _bind(ref, cand, wiring):
    if wiring is None:
        wiring = {"names": list(ref.joints)}
    if not isinstance(wiring, dict):
        raise TypeError("Wiring must be a JSON object")
    if extra := set(wiring) - {
        "names",
        "qpos",
        "qvel",
        "actuators",
        "sign",
        "offset",
        "target_names",
    }:
        raise ValueError(f"Unknown wiring fields {sorted(extra)}")
    names = _names(wiring.get("names"))
    for key, vector in wiring.items():
        if not isinstance(vector, list) or len(vector) != len(names):
            raise ValueError(f"{key} must match names in length")
    if missing := set(ref.joints) - set(names):
        raise ValueError(f"Wiring omits URDF path joints {sorted(missing)}")
    expected = _joints(cand, wiring.get("target_names", names))
    addresses = wiring.get("qpos", [j.qpos for j in expected])
    if any(type(i) is not int or i not in cand.by_qpos for i in addresses):
        raise ValueError("qpos must refer to named scalar joint addresses in the compiled MJCF")
    if len(set(addresses)) != len(addresses):
        raise ValueError("Repeated qpos destinations")
    if "qvel" in wiring and not all(
        type(i) is int and 0 <= i < cand.model.nv for i in wiring["qvel"]
    ):
        raise ValueError("Expected integer qvel addresses within the model")
    if "actuators" in wiring and any(
        not isinstance(group, list)
        or any(type(i) is not int or i < 0 or i >= cand.model.nu for i in group)
        for group in wiring["actuators"]
    ):
        raise ValueError("Each actuators entry must be a list of direct actuator indices")
    problems = []
    bindings = {}
    for i, (source, joint, pos) in enumerate(zip(names, expected, addresses)):
        actual = cand.by_qpos[pos]
        if pos != joint.qpos:
            problems.append(
                f"{source}: qpos[{pos}] moves {actual.name}, expected qpos[{joint.qpos}]"
            )
        if "qvel" in wiring and wiring["qvel"][i] != joint.qvel:
            problems.append(
                f"{source}: got qvel[{wiring['qvel'][i]}], expected qvel[{joint.qvel}]"
            )
        if "actuators" in wiring and wiring["actuators"][i] != list(joint.ctrl):
            problems.append(
                f"{source}: got direct actuator slots {wiring['actuators'][i]}, expected {list(joint.ctrl)}"
            )
        sign = wiring["sign"][i] if "sign" in wiring else 1
        offset = wiring["offset"][i] if "offset" in wiring else 0
        if (
            type(sign) not in (float, int)
            or sign not in (-1, 1)
            or type(offset) not in (int, float)
            or not math.isfinite(offset)
        ):
            raise ValueError(f"Expected a sign of ±1 and a finite offset for {source}")
        if source not in ref.joints:
            continue
        j = ref.joints[source]
        if j.unit != actual.unit:
            raise ValueError(f"Cannot compare a slide to a hinge at {source}")
        lo, hi = sorted([sign * (actual.low - offset), sign * (actual.high - offset)])
        lo, hi = max(lo, j.low), min(hi, j.high)
        if not lo < hi:
            raise ValueError(f"No shared motion interval for {source}")
        start = max(lo, min(0.0, hi))
        bindings[source] = Binding(j, actual, sign, offset, start, lo, hi)
    expected_by_source = dict(zip(names, expected))
    path = [expected_by_source[n].name for n in ref.joints]
    extra = set(cand.path_joints) - set(path)
    if path != cand.path_joints:
        problems.append(
            f"Different kinematic path. Expected {path}, MJCF has {cand.path_joints}"
        )
    if extra:
        problems.append(
            f"Unmapped candidate path joints at MJCF reference values: {sorted(extra)}"
        )
    if len(cand.path_joints) != len(ref.joints):
        problems.append("Different numbers of moving joints on the two paths")
    return bindings, problems


def _frame(ref, cand, rhome, chome, b, delta):
    # The delta was validated against the same bounds used in the search.
    # Reconstructing the endpoint may round one representable value past it.
    q = max(b.low, min(b.high, b.start + delta))
    target = b.mapped(q)
    x = ref.pose({**rhome, b.ref.name: q})
    y = cand.pose({**chome, b.actual.name: target})
    diff = x.rotation.T @ y.rotation
    skew = np.array([diff[2, 1] - diff[1, 2], diff[0, 2] - diff[2, 0], diff[1, 0] - diff[0, 1]])
    angle = math.atan2(float(np.linalg.norm(skew)), float(np.trace(diff) - 1))
    mm = float(1000 * np.linalg.norm(np.subtract(x.points[-1], y.points[-1])))
    if not math.isfinite(angle) or not math.isfinite(mm):
        raise ValueError("Invalid forward kinematics")
    return {
        "q": float(delta),
        "q_ref": q,
        "q_cand": target,
        "mm": mm,
        "deg": math.degrees(angle),
        "ref": x.points,
        "cand": y.points,
    }


def compare(
    urdf,
    mjcf,
    *,
    base,
    tip,
    candidate_base=None,
    candidate_tip=None,
    wiring=None,
    move=None,
    angle=0.5,
    distance=0.05,
    steps=41,
    tol_mm=1.0,
    tol_deg=0.1,
    full=False,
    label=None,
    check_limits=False,
    tol_limit=1e-5,
):
    """Search both directions per joint or reproduce a single named signed delta.

    All positions are expressed relative to the named base on that side.
    Zero is projected into the common scalar range to form the reference posture.
    """
    if type(steps) is not int or not 3 <= steps <= 1001:
        raise ValueError("steps must be between 3 and 1001")
    if not all(math.isfinite(d) and d > 0 for d in (angle, distance, tol_mm, tol_deg)):
        raise ValueError("Expected positive finite probe sizes and tolerances")
    if not math.isfinite(tol_limit) or tol_limit < 0:
        raise ValueError("Expected a nonnegative finite limit tolerance")
    ref = Urdf(urdf, base, tip)
    cand = Mjcf(mjcf, full=full)
    cb, ct = candidate_base or base, candidate_tip or tip
    cand.path(cb, ct)
    if not ref.joints:
        raise ValueError("Need at least one movable URDF joint along the path")
    bound, problems = _bind(ref, cand, wiring)
    limits = []
    for b in bound.values():
        if issue := limit_difference(b.ref, b.actual, tol_limit, sign=b.sign, offset=b.offset):
            limits.append(issue)
    rhome = {n: b.start for n, b in bound.items()}
    chome = {b.actual.name: b.mapped(b.start) for b in bound.values()}
    if move is not None and (
        len(move) != 2 or move[0] not in bound or not math.isfinite(move[1]) or move[1] == 0
    ):
        raise ValueError("Choose a movable URDF path joint and a nonzero signed delta")
    probes = []
    for name, b in bound.items():
        if move is not None and move[0] != name:
            continue
        limit = angle if b.ref.unit == "rad" else distance
        if move is None:
            motions = [
                d for d in (min(limit, b.high - b.start), max(-limit, b.low - b.start)) if d
            ]
        else:
            motions = [move[1]]
        best = None
        for d in motions:
            if not b.low - b.start <= d <= b.high - b.start:
                raise ValueError(
                    f"Move for {name} is outside the shared range [{b.low}, {b.high}]"
                )
            if b.ref.unit == "rad" and abs(d) / (steps - 1) > math.pi / 2:
                raise ValueError("Increase steps to sample at most pi/2 radians apart")
            frames = [
                _frame(ref, cand, rhome, chome, b, float(x)) for x in np.linspace(0, d, steps)
            ]
            peak = max(f["mm"] for f in frames)
            deg = max(f["deg"] for f in frames)
            score = max(peak / tol_mm, deg / tol_deg)
            peak_index = max(
                range(steps),
                key=lambda i: (max(frames[i]["mm"] / tol_mm, frames[i]["deg"] / tol_deg), i),
            )
            trial = {
                "peak_index": peak_index,
                "joint": name,
                "unit": b.ref.unit,
                "reference_joint": name,
                "candidate_joint": b.actual.name,
                "delta": d,
                "peak_mm": peak,
                "peak_deg": deg,
                "score": score,
                "frames": frames,
            }
            if best is None or score > best["score"]:
                best = trial
        probes.append(best)
    probes.sort(key=lambda p: -p["score"])
    return {
        "reference": Path(urdf).name,
        "candidate": Path(mjcf).name,
        "base": base,
        "tip": tip,
        "candidate_base": cb,
        "candidate_tip": ct,
        "label": label or f"{Path(urdf).name} → {Path(mjcf).name}",
        "description": "One scalar changes at a time. Each chain is expressed in its own base frame.",
        "reference_home": rhome,
        "candidate_home": chome,
        "wiring_errors": problems,
        "wiring_checked": sorted(set(wiring or {}) & {"qpos", "qvel", "actuators"}),
        "wiring": wiring,
        "search": "prescribed" if move else "both directions within limits",
        "full_model": full,
        "tolerance_mm": tol_mm,
        "tolerance_deg": tol_deg,
        "limit_differences": limits,
        "limits_required": check_limits,
        "limit_tolerance": tol_limit,
        "passed": not problems and not (check_limits and limits) and probes[0]["score"] <= 1,
        "probes": probes,
    }
