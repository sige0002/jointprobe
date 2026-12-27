"""Rebuild the comparison table, example layouts and published viewer."""

import argparse
import csv
import json
from pathlib import Path

from jointprobe import compare, layout, render

HERE = Path(__file__).resolve().parent


def verify(urdf, xml, case):
    """Cross-check every retained tip sample with Pinocchio and the full MJCF."""
    import mujoco as mj
    import numpy as np
    import pinocchio as pin

    model = pin.buildModelFromUrdf(str(urdf))
    data = model.createData()
    base = model.getFrameId(case["base"])
    tip = model.getFrameId(case["tip"])
    candidate = mj.MjModel.from_xml_path(str(xml))
    mc = mj.MjData(candidate)
    start = candidate.body(case["candidate_base"]).id
    end = candidate.body(case["candidate_tip"]).id

    checked = 0
    errs = [0.0, 0.0, 0.0]
    for probe in case["probes"]:
        for f in probe["frames"]:
            q = pin.neutral(model)
            ref = {**case["reference_home"], probe["reference_joint"]: f["q_ref"]}
            for name, val in ref.items():
                joint = model.joints[model.getJointId(name)]
                assert joint.nq == 1
                q[joint.idx_q] = val
            pin.framesForwardKinematics(model, data, q)
            pose = data.oMf[base].actInv(data.oMf[tip])
            mc.qpos[:] = candidate.qpos0
            cand = {**case["candidate_home"], probe["candidate_joint"]: f["q_cand"]}
            for name, val in cand.items():
                mc.joint(name).qpos[0] = val
            mj.mj_forward(candidate, mc)
            r = mc.xmat[start].reshape(3, 3).T
            pos = r @ (mc.xpos[end] - mc.xpos[start])
            delta = pose.rotation.T @ r @ mc.xmat[end].reshape(3, 3)
            deg = float(np.degrees(np.linalg.norm(pin.log3(delta))))
            diffs = [
                1000 * np.linalg.norm(pose.translation - f["ref"][-1]),
                1000 * np.linalg.norm(pos - f["cand"][-1]),
                abs(deg - f["deg"]),
            ]
            if not all(x < 1e-6 for x in diffs):
                raise AssertionError((case["label"], probe["joint"], f["q"], diffs))
            errs = [max(x, y) for x, y in zip(diffs, errs)]
            checked += 1
    return checked, *errs


def save_json(name, data):
    (HERE / name).write_text(json.dumps(data, indent=2) + "\n")


def run(src, full, oracle):
    records = []
    cases = []
    stats = []

    def trial(name, u, m, base, tip, expected, *, show=False, **opts):
        c = compare(src / u, src / m, base=base, tip=tip, label=name, **opts)
        if c["passed"] != expected:
            raise AssertionError(name)
        p = c["probes"][0]
        f = p["frames"][-1 if c["search"] == "prescribed" else p["peak_index"]]
        records.append(
            {
                "case": name,
                "mode": c["search"],
                "tip": tip,
                "tested": len(c["probes"]),
                "passed": c["passed"],
                "map_errors": len(c["wiring_errors"]),
                "home_mm": f"{p['frames'][0]['mm']:.6f}",
                "reference_joint": p["joint"],
                "candidate_joint": p["candidate_joint"],
                "delta": f"{f['q']:.5f}",
                "unit": p["unit"],
                "mm": f"{f['mm']:.6f}",
                "deg": f"{f['deg']:.6f}",
            }
        )
        if show:
            cases.append(c)
        if oracle and not name.startswith("G1"):
            stats.append(verify(src / u, src / m, c))
        return c

    for side in ("left", "right"):
        tip = side + "_wrist_yaw_link"
        args = ("pelvis", tip)
        u = "ref/H2.urdf"
        old = trial(
            f"H2 · {side} wrist before PR 136",
            u,
            "before.xml",
            *args,
            False,
            show=side == "left",
        )
        joint = side + "_wrist_pitch_joint"
        assert old["probes"][0]["joint"] == joint
        trial(
            f"H2 · {side} wrist with proposed change",
            u,
            "proposed.xml",
            *args,
            True,
            move=(joint, old["probes"][0]["delta"]),
            show=side == "left",
        )
        trial(f"H2 · {side} full path retest", u, "proposed.xml", *args, True)

    if full:
        u = "openarm.urdf"
        m = "oa/v2/bimanual/bimanual.xml"
        order = [f"openarm_{side}_joint{i}" for side in ("left", "right") for i in range(1, 8)]
        correct = layout(src / m, order, full=True)
        save_json("openarm-order.json", order)
        save_json("openarm-layout.json", correct)
        wrong = dict(correct, qpos=[i for (i,) in correct["actuators"]])
        save_json("openarm-injected.json", wrong)

        def arm(label, side, w, expected, **kw):
            return trial(
                label,
                u,
                m,
                f"openarm_{side}_base_link",
                f"openarm_{side}_ee_base_link",
                expected,
                full=True,
                wiring=w,
                **kw,
            )

        bad = arm("OpenArm · injected slot error", "right", wrong, False, show=True)
        p = bad["probes"][0]
        bad["description"] = (
            "Injected mistake. Actuator indices were used as qpos addresses. Inspect the right arm."
        )
        good = arm(
            "OpenArm · corrected slots",
            "right",
            correct,
            True,
            move=(p["joint"], p["delta"]),
            show=True,
        )
        good["description"] = "Same command with qpos addresses taken from the compiled model."
        for side in ("left", "right"):
            arm(f"OpenArm · {side} path retest", side, correct, True)
        arm(
            "OpenArm · injected dense order",
            "right",
            dict(correct, qpos=list(range(14))),
            False,
        )

    g1 = "g1_29dof"
    rev = g1 + "_rev_1_0"
    for left, right in [(g1, rev), (g1, g1), (rev, rev), (rev, g1)]:
        c = trial(
            f"G1 · {'v1.0' if left == rev else 'base'} URDF × {'v1.0' if right == rev else 'base'} MJCF",
            left + ".urdf",
            right + ".xml",
            "pelvis",
            "left_shoulder_pitch_link",
            left == right,
            move=("waist_pitch_joint", 0.5),
            show=left == g1,
        )
        c["description"] = (
            "G1 model revision check. The two revisions have different waist geometry."
        )
    for r in records:
        print(r["case"], r["tested"], r["reference_joint"], r["delta"], r["mm"], r["deg"])
    if stats:
        samples, *maxima = zip(*stats)
        print(
            f"Verified {sum(samples)} retained samples. Max differences in reference mm, candidate mm, rotation deg",
            *[f"{max(x):.5g}" for x in maxima],
        )
    if full:
        with (HERE / "results.csv").open("w", newline="") as out:
            writer = csv.DictWriter(out, fieldnames=list(records[0]), lineterminator="\n")
            writer.writeheader()
            writer.writerows(records)
        page = render(*cases).replace(
            "Motion comparison</small>",
            '<a style="color:inherit" href="https://github.com/sige0002/jointprobe">View on GitHub ↗</a></small>',
        )
        (HERE.parent / "web").mkdir(exist_ok=True)
        (HERE.parent / "web" / "index.html").write_text(page, encoding="utf-8")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--src", type=Path, default=HERE / "input")
    parser.add_argument(
        "--full", action="store_true", help="Include OpenArm and regenerate demo and CSV"
    )
    parser.add_argument(
        "--verify",
        action="store_true",
        help="Requires --full and pin. Cross-check retained H2 and OpenArm samples.",
    )
    opts = parser.parse_args()
    if opts.verify and not opts.full:
        parser.error("Verification requires --full")
    run(opts.src, opts.full, opts.verify)
