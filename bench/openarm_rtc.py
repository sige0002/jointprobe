"""Run RTC on OpenArm both as supplied and after exporting compiled MuJoCo XML."""

import argparse
import hashlib
import subprocess
import sys
from pathlib import Path
from tempfile import NamedTemporaryFile

import mujoco as mj

HERE = Path(__file__).resolve().parent
SHA = "7f9c70ca24364cfc71873711dea9373d1e1d8a8b2a8d16833bd426b3c6d8d13e"


def run(script, ref, xml, frame):
    tip = "openarm_right_ee_base_link"
    cmd = [
        sys.executable,
        script,
        "--urdf",
        ref,
        "--mjcf",
        xml,
        "--align-frames",
        frame,
        frame,
        "--tip-frames",
        tip,
        tip,
        "--fail-on-unverified",
    ]
    proc = subprocess.run(cmd, check=False, capture_output=True, text=True)
    print(proc.stdout, proc.stderr)
    if proc.returncode != 1:
        raise RuntimeError("Unexpected RTC exit status")
    return proc.stdout + proc.stderr


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("rtc", type=Path)
    p.add_argument("inputs", type=Path, nargs="?", default=HERE / "input")
    args = p.parse_args()
    if hashlib.sha256(args.rtc.read_bytes()).hexdigest() != SHA:
        raise ValueError("Unexpected RTC script checksum")
    u = args.inputs / "openarm.urdf"
    m = args.inputs / "oa/v2/bimanual/bimanual.xml"
    anchor = "openarm_left_base_link"
    assert "no shared inertial links" in run(args.rtc, u, m, anchor)
    # Keep relative mesh paths valid in the temporary export.
    with NamedTemporaryFile(suffix=".xml", dir=m.parent) as output:
        model = mj.MjModel.from_xml_path(str(m.resolve()))
        mj.mj_saveLastXML(output.name, model)
        assert "|delta|=0.697" in run(args.rtc, u, output.name, "world")
        aligned = run(args.rtc, u, output.name, anchor)
        assert "TIP POSITION MISMATCH" not in aligned and "Mismatches: 3\n" in aligned
