"""Inspect names first, then compare motion with explicit frames and units."""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

from . import audit_many, compare, layout, render, render_audit


def _json(file):
    def unique(values):
        result = {}
        for key, value in values:
            if key in result:
                raise ValueError(f"Repeated wiring key {key}")
            result[key] = value
        return result

    return json.loads(Path(file).read_text(encoding="utf-8"), object_pairs_hook=unique)


def _move(value):
    try:
        joint, raw = value.rsplit("=", 1)
        return joint, float(raw)
    except ValueError as e:
        raise argparse.ArgumentTypeError("Use joint_name=delta, in radians or metres") from e


def _dump(value):
    return json.dumps(value, indent=2, ensure_ascii=False, allow_nan=False)


def _write(file, data):
    with Path(file).open("x", encoding="utf-8") as f:
        f.write(data)


def _bounds(pair):
    a, b = pair
    left = "-inf" if a is None else f"{a:.8g}"
    right = "inf" if b is None else f"{b:.8g}"
    return f"[{left}, {right}]"


def _limits(result):
    for issue in result["limit_differences"]:
        print(
            f"  limit {issue['joint']} [{issue['unit']}] · "
            f"{_bounds(issue['reference'])} vs {_bounds(issue['candidate'])}"
        )


def _summary(c):
    print("Within sampled tolerances" if c["passed"] else "Discrepancy found")
    print(
        "Checked " + ", ".join(c["wiring_checked"])
        if c["wiring_checked"]
        else "No external index map checked"
    )
    for e in c["wiring_errors"]:
        print("  " + e)
    if c["limit_differences"] and not c["limits_required"]:
        print("Position ranges differ. Add --check-limits to fail the motion check on these.")
    _limits(c)
    nt = len(c["probes"])
    print(
        f"{c['base']} → {c['tip']} · {nt} joint probes · {c['tolerance_mm']} mm / {c['tolerance_deg']} deg"
    )
    home = c["probes"][0]["frames"][0]
    print(f"At reference posture: {home['mm']:.6f} mm, {home['deg']:.6f} deg")
    p = c["probes"][0]
    prescribed = c["search"] == "prescribed"
    f = p["frames"][-1 if prescribed else p["peak_index"]]
    label = "Requested endpoint" if prescribed else "Highest normalized error"
    print(f"{label}: {p['joint']} at delta {f['q']:+.8g} {p['unit']}")
    print(f"  {c['reference']}: {p['joint']} = {f['q_ref']:.8g}")
    print(f"  {c['candidate']}: {p['candidate_joint']} = {f['q_cand']:.8g}")
    print(f"  {f['mm']:.6f} mm, {f['deg']:.6f} deg")
    if prescribed:
        print(f"Peak errors across the move: {p['peak_mm']:.6f} mm, {p['peak_deg']:.6f} deg")


def _audit_summary(result):
    ref, cand = result["reference"], result["candidate"]
    prefix = f"[{result['pair'][0] + 1},{result['pair'][1] + 1}]"
    print(f"{prefix} {ref} ↔ {cand} · {result['status'].upper()}")
    frames = "shared frames" if result["shared_only"] else "frames"
    print(
        f"  {result['base']} · {len(result['home'])} tested joints · "
        f"{len(result['peak_by_link'])} {frames} · {sum(result['samples'].values())} poses"
    )
    for key in (
        "renamed_joints",
        "reference_only_joints",
        "candidate_only_joints",
        "untested_joints",
        "coupled_joints",
        "different_paths",
        "skipped_links",
        "reference_only_links",
        "candidate_only_links",
    ):
        if items := result[key]:
            names = list(items)
            preview = ", ".join(names[:4]) + (" …" if len(items) > 4 else "")
            print(f"  {key.replace('_', ' ')} ({len(items)}) · {preview}")
    if result["incomplete"]:
        print("  Coverage incomplete. Review skipped or missing frames and joints.")
    if fit := result["fixed_frame_alignment"]:
        xyz = ", ".join(f"{v:.6g}" for v in fit["translation_mm"])
        print(
            f"  Align candidate at {fit['anchor']} · [{xyz}] mm · {fit['rotation_deg']:.6g} deg"
        )
        print(
            f"  Residual up to {fit['max_residual_mm']:.6g} mm, "
            f"{fit['max_residual_deg']:.6g} deg · "
            f"{len(fit['remaining_links'])} frames outside tolerances · raw verdict unchanged"
        )
    _limits(result)
    for item in result["motion_differences"]:
        replay = " ".join(f"--at {k}={v}" for k, v in item["at"].items()) or "--home"
        print(f"  {item['link']} · {item['mm']:.6g} mm, {item['deg']:.6g} deg · {replay}")


def _audit_cli(args):
    files, machine, values = args.pop("files"), args.pop("json"), args.pop("at")
    if len(files) < 2:
        raise ValueError("Give at least two models")
    if values and len(dict(values)) != len(values):
        raise ValueError("Duplicate --at joint")
    html = args.pop("html")
    pose = {} if args.pop("home") else dict(values) if values else None
    reports = audit_many(*files, at=pose, **args)
    if html:
        _write(html, render_audit(*reports))
    if machine:
        print(_dump(reports))
    else:
        for result in reports:
            _audit_summary(result)
    if any(report["status"] == "different" for report in reports):
        return 1
    return 0 if all(report["passed"] for report in reports) else 2


def main(argv=None):
    p = argparse.ArgumentParser(
        prog="jointprobe",
        description="Reproduce differences in the motion of a named robot link.",
    )
    subs = p.add_subparsers(required=True, dest="task")
    a = subs.add_parser("audit", help="Audit all pairs of URDF, MJCF and OpenUSD models")
    a.add_argument("files", nargs="+", metavar="MODEL")
    a.add_argument(
        "--shared",
        action="store_true",
        help="Allow absent frames if every moving joint still reaches a tested frame",
    )
    replay = a.add_mutually_exclusive_group()
    replay.add_argument("--home", action="store_true", help="Only check the reference posture")
    replay.add_argument(
        "--at",
        type=_move,
        action="append",
        metavar="JOINT=VALUE",
        help="Only replay this absolute position in radians or metres. Repeat for more joints",
    )
    a.add_argument(
        "--tol-limit",
        type=float,
        default=1e-5,
        help="Absolute joint bound tolerance in radians or metres",
    )
    a.add_argument("--tol-mm", type=float, default=1.0)
    a.add_argument("--tol-deg", type=float, default=0.1)
    a.add_argument("--angle", type=float, default=0.5, help="Hinge displacement in radians")
    a.add_argument("--distance", type=float, default=0.05, help="Slide displacement in metres")
    a.add_argument("--html", metavar="NEW_FILE", help="Write a standalone audit report")
    a.add_argument("--json", action="store_true", help="Write an array of pair reports")
    d = subs.add_parser("compare", help="Compare a URDF path with compiled MuJoCo kinematics")
    d.add_argument("urdf")
    d.add_argument("mjcf")
    d.add_argument("--base", required=True, help="Shared base frame, e.g. pelvis")
    d.add_argument("--tip", required=True, help="Shared tool frame or link name")
    d.add_argument("--candidate-base")
    d.add_argument("--candidate-tip")
    d.add_argument(
        "--wiring",
        metavar="FILE",
        help="JSON mapping with names and optional qpos, qvel, actuators, sign and offset",
    )
    d.add_argument(
        "--move",
        type=_move,
        metavar="JOINT=DELTA",
        help="Reproduce a single movement, in radians or metres",
    )
    d.add_argument(
        "--angle",
        type=float,
        default=0.5,
        help="Maximum automatic hinge displacement in radians",
    )
    d.add_argument(
        "--distance",
        type=float,
        default=0.05,
        help="Maximum automatic slide displacement in metres",
    )
    d.add_argument(
        "--check-limits", action="store_true", help="Fail on differing position limits"
    )
    d.add_argument("--tol-limit", type=float, default=1e-5)
    d.add_argument("--tol-mm", type=float, default=1.0)
    d.add_argument("--tol-deg", type=float, default=0.1)
    d.add_argument("--steps", type=int, default=41)
    d.add_argument(
        "--html",
        metavar="NEW_FILE",
        help="Standalone viewer, embeds model names and sampled link positions",
    )
    d.add_argument(
        "--json", action="store_true", help="Write machine-readable result to stdout"
    )
    l = subs.add_parser(
        "layout", help="Get qpos, qvel and direct actuator slots in your recorded order"
    )
    l.add_argument("mjcf")
    l.add_argument("order", help="JSON array of actual joint names, in runtime order")
    l.add_argument("-o", "--output")
    for sub in (l, d, a):
        sub.add_argument(
            "--full",
            action="store_true",
            help="Compile the complete trusted MJCF including local assets",
        )
    args = vars(p.parse_args(argv))
    task = args.pop("task")
    try:
        if task == "audit":
            return _audit_cli(args)
        if task == "layout":
            output = args.pop("output")
            result = layout(args["mjcf"], _json(args["order"]), full=args["full"])
            if output:
                _write(output, _dump(result) + "\n")
            else:
                print(_dump(result))
            return 0
        html, machine = args.pop("html"), args.pop("json")
        if args["wiring"] is not None:
            args["wiring"] = _json(args["wiring"])
            if not isinstance(args["wiring"], dict):
                raise ValueError("--wiring needs a JSON object with an explicit joint order")
        result = compare(**args)
        if html:
            _write(html, render(result))
        if machine:
            print(_dump(result))
        else:
            _summary(result)
        return 0 if result["passed"] else 1
    except Exception as e:  # noqa: BLE001 - surface XML and native compiler errors at the CLI
        print(f"jointprobe: {e}", file=sys.stderr)
        return 2
