"""Two-file audit of joint intervals, topology and observable link motion."""

from __future__ import annotations

import math
from itertools import combinations
from pathlib import Path

import numpy as np

from .models import limit_difference
from .tree import load_tree


def _ranges(reference, candidate, mapping, tol):
    limits, shared = [], {}
    for name, other in mapping.items():
        a, b = reference.joints[name], candidate.joints[other]
        if a.unit != b.unit:
            raise ValueError(f"Different joint types for {name} and {other}")
        if change := limit_difference(a, b, tol):
            limits.append(change)
        lo, hi = max(a.low, b.low), min(a.high, b.high)
        if lo < hi:
            shared[name] = (lo, hi)
    return limits, shared


def _mapping(ref, cand):
    """Suggest aliases only for uniquely identified scalar children. Report every rename."""
    mapping = {name: name for name in sorted(ref.joints.keys() & cand.joints.keys())}
    for link in sorted(ref.single_child.keys() & cand.single_child.keys()):
        a, b = ref.single_child[link], cand.single_child[link]
        if a not in cand.joints and b not in ref.joints:
            mapping[a] = b
    return mapping


def _samples(home, steps, at):
    if at is not None:
        yield "replay", {**home, **at}
        return
    yield "home", home
    for name, pair in steps.items():
        for v in pair:
            if v != home[name]:
                yield "single", {**home, name: v}
    if len(steps) > 1:
        for i in (0, 1):
            yield "mixed", {**home, **{name: pair[i] for name, pair in steps.items()}}
        rng = np.random.default_rng(0)
        for _ in range(30):
            yield "mixed", {**home, **{k: rng.uniform(*v) for k, v in steps.items()}}


def _errors(x, y):
    r = x[:, :3, :3].transpose(0, 2, 1) @ y[:, :3, :3]
    skew = r - r.transpose(0, 2, 1)
    sine = np.linalg.norm(skew[:, (2, 0, 1), (1, 2, 0)], axis=1)
    deg = np.degrees(np.arctan2(sine, r.trace(axis1=1, axis2=2) - 1))
    mm = 1000 * np.linalg.norm(x[:, :3, 3] - y[:, :3, 3], axis=1)
    if not np.isfinite(mm).all() or not np.isfinite(deg).all():
        raise ValueError("Nonfinite result in forward kinematics")
    return mm, deg


def audit(reference, candidate, **kwargs):
    """Check a pair of robot descriptions. See audit_many for sampling options."""
    return audit_many(reference, candidate, **kwargs)[0]


def audit_many(*files, full=False, **kwargs):
    """Audit every pair, loading each model once. File order sets reference names.

    Tolerances default to tol_mm=1, tol_deg=0.1 and tol_limit=1e-5 (rad or m).
    Use angle and distance to set sample sizes. Passing at={name: value, ...}
    replays one absolute pose. Use shared=True to allow unmatched links when
    all moving joints remain covered. Use full=True for trusted full MJCFs.
    """
    if len(files) < 2:
        raise ValueError("Expected at least two robot models")
    models = [load_tree(path, full=full) for path in files]
    reports = []
    for i, j in combinations(range(len(files)), 2):
        report = _audit(models[i], models[j], **kwargs)
        reports.append(
            {
                "reference": Path(files[i]).name,
                "candidate": Path(files[j]).name,
                "pair": [i, j],
                **report,
            }
        )
    return reports


def _audit(
    ref,
    cand,
    *,
    shared=False,
    at=None,
    tol_mm=1.0,
    tol_deg=0.1,
    tol_limit=1e-5,
    angle=0.5,
    distance=0.05,
):
    """Compare two complete models at named joint values in metres and radians.

    By default a missing link makes coverage incomplete. The shared option permits
    missing frames only when every moving joint still influences a tested link.
    """
    if not all(math.isfinite(v) and v > 0 for v in (tol_mm, tol_deg, angle, distance)):
        raise ValueError("Expected positive finite probe sizes and tolerances")
    if not math.isfinite(tol_limit) or tol_limit < 0:
        raise ValueError("Expected a nonnegative finite limit tolerance")
    if ref.root != cand.root:
        raise ValueError(f"Different base names {ref.root!r} and {cand.root!r}")
    if not ref.joints or not cand.joints:
        raise ValueError("Need moving joints on both sides")

    mapping = _mapping(ref, cand)
    aliases = {k: v for k, v in mapping.items() if k != v}
    only_ref = sorted(ref.paths.keys() - cand.paths.keys())
    only_cand = sorted(cand.paths.keys() - ref.paths.keys())
    missing = sorted(ref.joints.keys() - mapping.keys())
    extra = sorted(cand.joints.keys() - set(mapping.values()))
    limits, intervals = _ranges(ref, cand, mapping, tol_limit)
    coupled = ref.coupled | {k for k, v in mapping.items() if v in cand.coupled}
    links, path_errors, skipped = [], [], []
    for name in sorted((ref.paths.keys() & cand.paths.keys()) - {ref.root}):
        path = ref.paths[name]
        if tuple(mapping.get(j) for j in path) != cand.paths[name]:
            path_errors.append(name)
        elif coupled.intersection(path) or not set(path) <= intervals.keys():
            skipped.append(name)
        else:
            links.append(name)

    active = sorted({j for name in links for j in ref.paths[name]})
    untested = sorted(ref.joints.keys() - set(active))
    home, steps = {}, {}
    for name in active:
        lo, hi = intervals[name]
        q = home[name] = max(lo, min(0.0, hi))
        size = angle if ref.joints[name].unit == "rad" else distance
        steps[name] = (max(lo, q - size), min(hi, q + size))
    if at is not None:
        if not isinstance(at, dict):
            raise ValueError("Expected named joint values for replay")
        for name, v in at.items():
            if (
                name not in home
                or type(v) not in (float, int)
                or not math.isfinite(v)
                or not intervals[name][0] <= v <= intervals[name][1]
            ):
                raise ValueError(
                    f"Unsupported joint or value outside the common limits for {name}"
                )

    # An unmoving frame can reveal an installation offset. Estimate one
    # transform from that frame alone, then test it on every other frame
    # across all samples. It cannot change the raw verdict.
    anchor = next((i for i, name in enumerate(links) if not ref.paths[name]), None)
    correction = None
    aligned = None
    counts = {}
    peaks, simple = {}, {}
    scores = np.full(len(links), -1.0)
    if active:
        for mode, q in _samples(home, steps, at):
            counts[mode] = counts.get(mode, 0) + 1
            # Values for excluded branches do not affect any retained link.
            a = ref.forward({**dict.fromkeys(ref.joints, 0.0), **q})
            b = cand.forward(
                {**dict.fromkeys(cand.joints, 0.0), **{mapping[k]: v for k, v in q.items()}}
            )
            x, y = np.array([a[k] for k in links]), np.array([b[k] for k in links])
            mm, deg = _errors(x, y)
            score = np.maximum(mm / tol_mm, deg / tol_deg)
            if mode == "home" and anchor is not None and score[anchor] > 1:
                correction = x[anchor] @ np.linalg.inv(y[anchor])
                aligned = {
                    "anchor": links[anchor],
                    "candidate_to_reference": correction.tolist(),
                    "translation_mm": (correction[:3, 3] * 1000).tolist(),
                    "rotation_deg": float(deg[anchor]),
                    "max_residual_mm": 0.0,
                    "max_residual_deg": 0.0,
                    "remaining_links": [],
                }
            if correction is not None:
                dm, da = _errors(x, correction @ y)
                aligned["max_residual_mm"] = max(aligned["max_residual_mm"], float(dm.max()))
                aligned["max_residual_deg"] = max(aligned["max_residual_deg"], float(da.max()))
                bad = np.flatnonzero((dm > tol_mm) | (da > tol_deg))
                aligned["remaining_links"] = sorted(
                    set(aligned["remaining_links"]) | {links[i] for i in bad}
                )
            for i in np.flatnonzero((score > scores) | (score > 1)):
                link = links[i]
                observation = {
                    "link": link,
                    "sample": mode,
                    "mm": float(mm[i]),
                    "deg": float(deg[i]),
                    "at": {k: q[k] for k in ref.paths[link] if q[k] != home[k]},
                    "reference_xyz_m": x[i, :3, 3].tolist(),
                    "candidate_xyz_m": y[i, :3, 3].tolist(),
                }
                if score[i] > scores[i]:
                    peaks[link] = observation
                if score[i] > 1:
                    # Prefer a shorter reproducer, breaking ties by severity.
                    key = (len(observation["at"]), -float(score[i]))
                    if link not in simple or key < simple[link][0]:
                        simple[link] = key, observation
            scores = np.maximum(scores, score)

    failures = [
        simple[links[i]][1] for i in np.argsort(-scores, kind="stable") if scores[i] > 1
    ]
    incomplete = bool(
        untested
        or extra
        or skipped
        or path_errors
        or not active
        or ((only_ref or only_cand) and not shared)
    )
    different = bool(limits or failures or aliases or missing or extra or path_errors)
    status = "different" if different else "incomplete" if incomplete else "pass"
    return {
        "status": status,
        "passed": status == "pass",
        "formats": [ref.kind, cand.kind],
        "base": ref.root,
        "shared_only": shared,
        "incomplete": incomplete,
        "tolerances": {"mm": tol_mm, "deg": tol_deg, "limit": tol_limit},
        "samples": counts,
        "requested_pose": at,
        "angle": angle,
        "distance": distance,
        "home": home,
        "joint_units": {k: ref.joints[k].unit for k in home},
        "renamed_joints": aliases,
        "reference_only_joints": missing,
        "candidate_only_joints": extra,
        "reference_only_links": only_ref,
        "candidate_only_links": only_cand,
        "untested_joints": untested,
        "coupled_joints": sorted(coupled),
        "skipped_links": skipped,
        "different_paths": path_errors,
        "limit_differences": limits,
        "motion_differences": failures,
        "fixed_frame_alignment": aligned,
        "peak_by_link": peaks,
    }
