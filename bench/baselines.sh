#!/usr/bin/env bash
# Run the upstream tools unchanged in the active Python environment.
set -eu
bench="$(cd "$(dirname "$0")" && pwd)"
inputs="$(cd "${1:-bench/input}" && pwd)"
work=$(mktemp -d)
trap 'rm -rf -- "$work"' EXIT
cd "$work"
get() {
    curl -fsSL "https://raw.githubusercontent.com/$1" -o "$2"
    printf '%s  %s\n' "$3" "$2" | sha256sum --check
}
mkdir -p rtc_tools/utils
get syundo0730/urdf2any/b103edd8ca6d3fa7ae0caabaff6aaee154e0b28e/tools/compare_mjcf.py u2a.py \
    61cffd86f4878cf8c4341c56bea281ca82be253faa1af6f065e868228a2b8099
auditor=zbrteamo/unitree-urdf-mjcf-drift-auditor/0fb82705b5635e9a50ac6e7ef4c3b7b633c5f1da
get "$auditor/scripts/audit_urdf_mjcf_drift.py" drift.py \
    487110da8c7509892e44da0e9037b431cc67d2f1e5af63c42b90f53acad81c8d
rtc=hyujun/rtc-framework/934ac9b6b91ef08c940a66345e8c2b6e42fcb1f0/rtc_tools/rtc_tools
get "$rtc/validation/compare_mjcf_urdf.py" rtc.py \
    7f9c70ca24364cfc71873711dea9373d1e1d8a8b2a8d16833bd426b3c6d8d13e
get "$rtc/utils/rotations.py" rtc_tools/utils/rotations.py \
    1a352583e018a2ccfdbb03083843cdbd9b3b9ecf9160bef2c9febe5f88052e0d
for version in before proposed; do
    echo "=== $version ==="
    u="$inputs/ref/H2.urdf"
    m="$inputs/$version.xml"
    status=0
    python u2a.py "$m" "$u" > u2a.txt || status=$?
    cat u2a.txt
    test "$status" = 1 && grep -q '2 difference(s)' u2a.txt || exit 2
    status=0
    python drift.py --urdf "$u" --mjcf "$m" > "$version.json" || status=$?
    grep "origin drift on 'left_wrist_pitch_joint'" "$version.json"
    test "$status" = 1
    status=0
    python rtc.py --mjcf "$m" --urdf "$u" --align-frames pelvis pelvis \
        --tip-frames left_wrist_yaw_link left_wrist_yaw_link --fail-on-unverified > rtc.txt || status=$?
    cat rtc.txt
    expected=11
    if [ "$version" = proposed ]; then expected=9; fi
    test "$status" = 1 && grep -q "Mismatches: $expected$" rtc.txt || exit 2
done
python - <<'PYTHON'
import json
def result(version):
    with open(version + ".json") as f:
        data = json.load(f)
    del data["mjcf_file"]
    return data
assert result("before") == result("proposed")
PYTHON

if [ -f "$inputs/oa/v2/bimanual/bimanual.xml" ]; then
    python "$bench/openarm_rtc.py" "$work/rtc.py" "$inputs"
fi
