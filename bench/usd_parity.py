"""Run urdf2any's USD comparator unchanged against upstream assets and controlled edits."""

import argparse
import csv
import hashlib
import re
import subprocess
import sys
from pathlib import Path
from tempfile import TemporaryDirectory

from audit_models import H2, HERE, INPUT, USD, USD_PAIRS
from pxr import Gf, Usd, UsdGeom

from jointprobe import audit

SHA = "44d39bae738dff6f00140db4bebaf66db6ab5a31217e16ea36e74c872d2381f7"


def difference_count(script, a, b, *options):
    proc = subprocess.run(
        [sys.executable, script, "compare", a, b, *options],
        check=False,
        capture_output=True,
        text=True,
    )
    if proc.returncode == 0 and "MATCH:" in proc.stdout:
        return 0
    match = re.search(r"([0-9]+) difference\(s\)", proc.stdout)
    if proc.returncode == 1 and match:
        return int(match.group(1))
    raise RuntimeError(proc.stderr or proc.stdout)


def overlay(path, edit):
    """A new root layer, leaving the downloaded binary and its references untouched."""
    stage = Usd.Stage.CreateNew(str(path))
    stage.GetRootLayer().subLayerPaths = [str(INPUT / H2[1])]
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    pitch = stage.GetPrimAtPath("/H2/joints/left_wrist_pitch_joint")
    yaw = stage.GetPrimAtPath("/H2/joints/left_wrist_yaw_joint")
    assert pitch.GetAttribute("physics:axis").Get() == "Y"
    if edit in {"along_axis", "across_axis"}:
        # Shifting both frames equally preserves the zero pose. Only the
        # perpendicular translation changes the revolute axis line.
        d = Gf.Vec3f(0, 0.04, 0) if edit == "along_axis" else Gf.Vec3f(0.04, 0, 0)
        for key in ("physics:localPos0", "physics:localPos1"):
            attr = pitch.GetAttribute(key)
            attr.Set(attr.Get() + d)
    elif edit == "rotate_frames":
        q = Gf.Quatf(Gf.Rotation(Gf.Vec3d(0, 0, 1), 90.0).GetQuat())
        for key in ("physics:localRot0", "physics:localRot1"):
            pitch.GetAttribute(key).Set(q)
    elif edit == "pitch_yaw_offsets":
        d = Gf.Vec3f(0.041013, 0, 0.001)
        for joint, shift in ((pitch, d), (yaw, -d)):
            attr = joint.GetAttribute("physics:localPos0")
            attr.Set(attr.Get() + shift)
    elif edit == "stage_scale":
        UsdGeom.SetStageMetersPerUnit(stage, 0.01)
    elif edit == "limit":
        pitch.GetAttribute("physics:upperLimit").Set(15.0)
    elif edit == "axis":
        pitch.GetAttribute("physics:axis").Set("X")
    elif edit == "mass":
        mass = stage.GetPrimAtPath("/H2/pelvis").GetAttribute("physics:mass")
        mass.Set(mass.Get() + 1)
    elif edit == "drive":
        pitch.GetAttribute("drive:angular:physics:stiffness").Set(456.0)
    else:
        assert edit == "unchanged"
    stage.GetRootLayer().Save()


def signature(path):
    """Strict, simple joint metadata baseline. Include both anchors and scale."""
    stage = Usd.Stage.Open(str(path))
    fields = (
        "axis",
        "lowerLimit",
        "upperLimit",
        "localPos0",
        "localPos1",
        "localRot0",
        "localRot1",
    )
    joints = {}
    for prim in stage.Traverse():
        if prim.GetTypeName().endswith("Joint"):
            key = prim.GetName()
            joints[key] = (
                prim.GetTypeName(),
                tuple(prim.GetAttribute("physics:" + k).Get() for k in fields),
            )
    return UsdGeom.GetStageMetersPerUnit(stage), joints


def compare(script, label, a, b):
    result = audit(a, b, shared=True)
    return (
        label,
        difference_count(script, a, b),
        difference_count(script, a, b, "--rtol", "0"),
        signature(a) != signature(b),
        result["status"],
        len(result["reference_only_links"]),
        len(result["renamed_joints"]),
        len(result["limit_differences"]),
        len(audit(a, b, shared=True, at={})["motion_differences"]),
        len(result["motion_differences"]),
        f"{max(f['mm'] for f in result['peak_by_link'].values()):.6f}",
    )


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("compare_usd", type=Path)
    script = p.parse_args().compare_usd
    if hashlib.sha256(script.read_bytes()).hexdigest() != SHA:
        raise ValueError("Unexpected comparison tool checksum")
    rows = []
    for key, flat in USD_PAIRS.items():
        rows.append(compare(script, key, INPUT / "assets" / flat, INPUT / "assets" / USD[key]))
    with TemporaryDirectory() as folder:
        for edit in (
            "unchanged",
            "along_axis",
            "across_axis",
            "rotate_frames",
            "pitch_yaw_offsets",
            "stage_scale",
            "axis",
            "limit",
            "mass",
            "drive",
        ):
            path = Path(folder) / (edit + ".usda")
            overlay(path, edit)
            rows.append(compare(script, "injected_" + edit, INPUT / H2[1], path))
    with (HERE / "usd_parity.csv").open("w", newline="") as f:
        writer = csv.writer(f, lineterminator="\n")
        writer.writerow(
            (
                "case",
                "urdf2any",
                "urdf2any_rtol0",
                "raw_joint_edit",
                "audit_shared",
                "reference_only",
                "renames",
                "ranges",
                "home_fail",
                "motion_fail",
                "mm_at_peak_max",
            )
        )
        writer.writerows(rows)
