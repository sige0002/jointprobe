"""Inspect names first, then compare motion with explicit frames and units."""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

from . import compare, layout, render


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


def _summary(c):
    print("Within sampled tolerances" if c["passed"] else "Discrepancy found")
    print(
        "Checked " + ", ".join(c["wiring_checked"])
        if c["wiring_checked"]
        else "No external index map checked"
    )
    for e in c["wiring_errors"]:
        print("  " + e)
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


def main(argv=None):
    p = argparse.ArgumentParser(
        prog="jointprobe",
        description="Reproduce differences in the motion of a named robot link.",
    )
    subs = p.add_subparsers(required=True, dest="task")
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
    for sub in (l, d):
        sub.add_argument(
            "--full",
            action="store_true",
            help="Compile the complete trusted MJCF including local assets",
        )
    args = vars(p.parse_args(argv))
    task = args.pop("task")
    try:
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
