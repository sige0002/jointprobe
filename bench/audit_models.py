"""Reproduce the model-pair audit and the home and all-positive FK baselines."""

import csv
import math
from itertools import combinations, product
from pathlib import Path

from jointprobe.audit import _audit
from jointprobe.tree import load_tree

HERE = Path(__file__).resolve().parent
INPUT = HERE / "input"
H2 = [
    "ref/H2.urdf",
    "assets/unitree_h2/H2_dae.usd",
    "before.xml",
    "proposed.xml",
]
G1 = ["g1_29dof", "g1_29dof_rev_1_0"]
USD = {
    "anymal": "anybotics_anymal_c/usd/anymal_c.usda",
    "seeed": "seeed_rebot_devarm/usd_structured/seeed_rebot_devarm.usda",
    "g1": "unitree_g1/usd_structured/g1_29dof_with_hand_rev_1_0.usda",
    "h1": "unitree_h1/usd_structured/h1.usda",
    "allegro": "wonik_allegro/usd_structured/allegro_left.usda",
    "d03": "HU_D03_description/usd/HU_D03_03.usd",
    "d04": "HU_D04_description/usd/HU_D04_01.usd",
}
USD_PAIRS = {
    "g1": "unitree_g1/usd/g1_29dof_with_hand_rev_1_0.usd",
    "h1": "unitree_h1/usd/h1_minimal.usda",
}
PARTNERS = [
    "anymal",
    "seeed_rebot_devarm",
    "g1_29dof_with_hand_rev_1_0",
    "h1",
    "allegro_hand_description_left",
    "HU_D03_03",
    "HU_D04_01",
]
UNSUPPORTED = {
    "allegro": "Different base names",
    "d03": "USD composition failed",
    "d04": "Invalid USD axis",
}


def cases():
    for a, b in combinations(H2, 2):
        yield "H2", a, b
    for u, m in product(G1, repeat=2):
        yield "G1", u + ".urdf", m + ".xml"
    for (key, stage), name in zip(USD.items(), PARTNERS, strict=True):
        root = stage.split("/")[0]
        yield key, f"assets/{root}/urdf/{name}.urdf", f"assets/{stage}"
    for key, flat in USD_PAIRS.items():
        yield key + "-USD", "assets/" + flat, "assets/" + USD[key]
    yield "OpenArm", "openarm.urdf", "oa/v2/bimanual/bimanual.xml"


def observations(a, b):
    ref, cand = (load_tree(INPUT / name, full=name.startswith("oa/")) for name in (a, b))
    strict = _audit(ref, cand)
    report = _audit(ref, cand, shared=True)
    failures = report["motion_differences"]

    # Match the audit's names, FK, feasible interval and thresholds. Change only sampling.
    pos = {}
    for name, q in report["home"].items():
        target = report["renamed_joints"].get(name, name)
        step = 0.5 if ref.joints[name].unit == "rad" else 0.05
        pos[name] = min(ref.joints[name].high, cand.joints[target].high, q + step)
    baseline = _audit(ref, cand, shared=True, at=pos)
    home = _audit(ref, cand, shared=True, at={})
    observed = {f["link"] for f in failures}
    positive = {f["link"] for f in baseline["motion_differences"]}
    for failure in failures:
        # Replay only joint coordinates retained in the report, even after pruning.
        check = _audit(ref, cand, shared=True, at=failure["at"])
        sample = check["peak_by_link"][failure["link"]]
        for key in ("mm", "deg"):
            assert math.isclose(sample[key], failure[key], abs_tol=1e-9)

    fit = report["fixed_frame_alignment"]
    return {
        "strict": strict["status"],
        "shared": report["status"],
        "partial": report["incomplete"],
        "joints_tested": len(pos),
        "poses": sum(report["samples"].values()),
        "frames": len(report["peak_by_link"]),
        "home_fail": len(home["motion_differences"]),
        "positive_fail": len(positive),
        "audit_fail": len(observed),
        "additional_frames": len(observed - positive),
        "mixed_only": sum(len(f["at"]) > 1 for f in failures),
        "range_differences": len(report["limit_differences"]),
        "renames": len(report["renamed_joints"]),
        "skipped_joints": len(report["untested_joints"]),
        "largest_witness_mm": f"{max((f['mm'] for f in failures), default=0):.6f}",
        "alignment": fit["anchor"] if fit else "",
        "residual_mm": f"{fit['max_residual_mm']:.6g}" if fit else "",
        "residual_deg": f"{fit['max_residual_deg']:.6g}" if fit else "",
        "remaining_frames": len(fit["remaining_links"]) if fit else "",
        "error": "",
    }


if __name__ == "__main__":
    rows = []
    for label, a, b in cases():
        row = {"model": label, "reference": Path(a).name, "candidate": Path(b).name}
        try:
            row.update(observations(a, b))
        except ValueError as e:
            if label not in UNSUPPORTED or not str(e).startswith(UNSUPPORTED[label]):
                raise
            row.update(strict="error", shared="error", error=UNSUPPORTED[label])
        rows.append(row)
    with (HERE / "audit.csv").open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=rows[0].keys(), lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)
