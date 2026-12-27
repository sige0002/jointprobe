"""Analytic tests with tiny, asset-free robot descriptions."""

import json
import math

import numpy as np
import pytest

from jointprobe import compare, layout, render
from jointprobe.cli import main

URDF = """<robot name="test">
<link name="base"/><link name="arm"/><link name="hand"/><link name="tip"/>
<joint name="turn" type="revolute">
<parent link="base"/><child link="arm"/><axis xyz="0 0 1"/><limit lower="-1" upper="1"/>
</joint><joint name="push" type="prismatic">
<parent link="arm"/><child link="hand"/><origin xyz="0.8 0 0"/><limit lower="-0.1" upper="0.1"/>
</joint><joint name="tcp" type="fixed">
<parent link="hand"/><child link="tip"/><origin xyz="0.2 0 0"/>
</joint></robot>"""
XML = """<mujoco>
<compiler angle="radian"/>
<default><joint axis="0 0 1"/><geom type="sphere" size=".02" mass="0.1"/></default>
<worldbody><body name="base" pos="5 -2 0" euler="0.5 1.2 0.4">
<freejoint/><geom/>
<body name="arm"><joint name="turn" range="-1 1"/><geom/>
<body name="hand" pos="0.8 0 0"><joint type="slide" axis="1 0 0" name="push"/><geom/>
<body name="tip" pos="0.2 0 0"/></body></body></body></worldbody>
<actuator><motor joint="push"/><motor joint="turn"/><motor joint="push"/></actuator>
</mujoco>"""


@pytest.fixture
def robot(tmp_path):
    u, m = tmp_path / "example.urdf", tmp_path / "arm.xml"
    u.write_text(URDF)
    m.write_text(XML)
    return u, m


def run(paths, **kwargs):
    return compare(*paths, base="base", tip="tip", **kwargs)


@pytest.mark.parametrize("full", [False, True])
def test_compiled_slots_free_base_and_multiple_actuators(robot, full):
    order = layout(robot[1], ["push", "turn"], full=full)
    assert order == {
        "names": ["push", "turn"],
        "qpos": [8, 7],
        "qvel": [7, 6],
        "actuators": [[0, 2], [1]],
    }
    case = run(robot, wiring=order, full=full)
    assert case["passed"] and not case["wiring_errors"]
    assert len(case["probes"]) == 2
    for p in case["probes"]:
        assert len(p["frames"]) == 41
        for f in p["frames"]:
            v = f["q"]
            xyz = [math.cos(v), math.sin(v), 0] if p["joint"] == "turn" else [1 + v, 0, 0]
            for key in ("ref", "cand"):
                np.testing.assert_allclose(f[key][-1], xyz, atol=1e-11)


def test_shifted_pivot_home_matches_only(robot):
    robot[1].write_text(XML.replace('name="turn"', 'name="turn" pos=".04 0 0"'))
    case = run(robot)
    p = case["probes"][0]
    assert not case["passed"] and p["joint"] == "turn"
    assert p["frames"][0]["mm"] < 1e-10 and p["peak_deg"] < 1e-9
    assert p["peak_mm"] == pytest.approx(80 * math.sin(0.25))
    assert run(robot, tol_mm=20)["passed"]


def test_orientation_only_and_rotation_wrap(robot):
    _u, m = robot
    m.write_text(XML.replace('name="tip"', 'name="tip" euler="0 0 3.141592653589793"'))
    case = run(robot)
    assert not case["passed"]
    assert case["probes"][0]["peak_mm"] < 1e-10
    assert case["probes"][0]["peak_deg"] == pytest.approx(180)


def test_reversed_axis_and_alias(robot):
    _u, m = robot
    m.write_text(
        XML.replace("0 0 1", "0 0 -1")
        .replace("turn", "spin")
        .replace('name="tip"', 'name="tool"')
    )
    w = {"names": ["turn", "push"], "target_names": ["spin", "push"]}
    assert not run(robot, candidate_tip="tool", wiring=w)["passed"]
    w["sign"] = [-1, 1]
    c = run(robot, candidate_tip="tool", wiring=w, move=("turn", 0.4))
    assert c["passed"]
    f = c["probes"][0]["frames"][-1]
    assert f["q_ref"] == 0.4 and f["q_cand"] == -0.4


def test_offset_maps_reference_pose_and_clamps_limits(robot):
    _u, m = robot
    m.write_text(XML.replace('range="-1 1"', 'ref="0.4" range=".6 .8"'))
    w = {"names": ["turn", "push"], "offset": [0.4, 0]}
    c = run(robot, wiring=w)
    assert c["passed"] and c["reference_home"]["turn"] == pytest.approx(0.2)
    assert c["candidate_home"]["turn"] == pytest.approx(0.6)
    p = next(p for p in c["probes"] if p["joint"] == "turn")
    assert p["delta"] == pytest.approx(0.2)
    with pytest.raises(ValueError, match="outside"):
        run(robot, wiring=w, move=("turn", -0.1))


def test_continuous_and_rpy_origin(robot):
    u, m = robot
    u.write_text(
        URDF.replace('type="revolute"', 'type="continuous"').replace(
            '<parent link="base"/>', '<origin rpy=".2 -.3 .4"/><parent link="base"/>'
        )
    )
    m.write_text(
        XML.replace('name="arm"', 'name="arm" euler=".2 -.3 .4"').replace(
            'angle="radian"', 'angle="radian" eulerseq="XYZ"'
        )
    )
    assert run(robot)["passed"]


def test_wrong_named_slot_on_another_branch(robot):
    _u, m = robot
    m.write_text(
        XML.replace(
            "<freejoint/>",
            '<freejoint/><body name="sibling"><joint name="other"/><geom/></body>',
        )
    )
    c = run(robot, wiring={"names": ["turn", "push"], "qpos": [7, 9]})
    p = c["probes"][0]
    assert not c["passed"] and len(c["wiring_errors"]) == 1
    assert p["candidate_joint"] == "other"
    assert p["peak_mm"] == pytest.approx(2000 * math.sin(0.25))


@pytest.mark.parametrize("change", [{"qvel": [7, 6]}, {"actuators": [[0], [1]]}])
def test_report_slot_mismatch_even_if_poses_match(robot, change):
    c = run(robot, wiring=dict(names=["turn", "push"], **change))
    assert c["probes"][0]["score"] < 1e-8
    assert not c["passed"] and len(c["wiring_errors"]) == 2


@pytest.mark.parametrize(
    "kwargs",
    [
        {"angle": math.nan},
        {"steps": True},
        {"steps": 2},
        {"steps": 1002},
        {"distance": 0},
        {"tol_deg": -1},
        {"tol_mm": math.inf},
        {"move": ("turn", 1.1)},
        {"move": ("turn", 0)},
        {"move": ("invalid", 0.1)},
    ],
)
def test_bad_input(robot, kwargs):
    with pytest.raises(ValueError):
        run(robot, **kwargs)


@pytest.mark.parametrize(
    "w",
    [
        {"qpos": [7, 7]},
        {"qpos": [True, 8]},
        {"qpos": [8, 7]},
        {"qpos": [0, 8]},
        {"unknown": []},
        {"qvel": [6, 8]},
        {"names": ["turn"]},
        {"names": ["push", "push"]},
        {"target_names": ["none", "push"]},
        {"sign": [1, -2]},
        {"sign": [0, 1]},
        {"offset": [1, math.nan]},
        {"offset": [20, 0]},
        {"actuators": [1, 2]},
    ],
)
def test_invalid_wiring(robot, w):
    with pytest.raises(ValueError):
        run(robot, wiring={"names": ["turn", "push"], **w})


@pytest.mark.parametrize(
    "extra",
    [
        '<include file="part.xml"/>',
        '<equality><joint joint1="turn"/></equality>',
        '<equality><weld body1="hand"/></equality>',
    ],
)
def test_reject_unsupported(robot, extra):
    robot[1].write_text(XML.replace("</mujoco>", extra + "</mujoco>"))
    with pytest.raises(ValueError):
        run(robot)


def test_assets_optional_and_no_silent_mimic(robot):
    u, m = robot
    m.write_text(
        XML.replace("<worldbody>", '<asset><mesh file="missing.obj"/></asset><worldbody>')
    )
    assert run(robot)["passed"]
    u.write_text(
        URDF.replace('<parent link="arm"/>', '<mimic joint="turn"/><parent link="arm"/>')
    )
    with pytest.raises(ValueError, match="independent"):
        run(robot)


def test_nested_model_paths_differ(robot):
    _u, m = robot
    m.write_text(
        XML.replace(
            'name="hand" pos="0.8 0 0">',
            'name="hand" pos="0.8 0 0"><joint name="extra" axis="0 1 0"/>',
        )
    )
    c = run(robot)
    assert not c["passed"] and "extra" in str(c["wiring_errors"])


def test_cli_and_embedding(robot, tmp_path, capsys):
    u, m = robot
    args = ["compare", str(u), str(m), "--base", "base", "--tip", "tip"]
    assert main(args + ["--json"]) == 0
    c = json.loads(capsys.readouterr().out)
    assert c["wiring_checked"] == []
    value = '</script><h1>&"'
    html = render(c, {**c, "label": value})
    assert value not in html
    assert "__JOINTPROBE_DATA__" not in html
    assert html.count("</script>") == 2
    assert (
        json.loads(html.split('id="jointprobe-data">')[1].split("</script>")[0])["cases"][1][
            "label"
        ]
        == value
    )
    report = tmp_path / "case.html"
    m.write_text(XML.replace('name="turn"', 'name="turn" pos=".04 0 0"'))
    assert main(args + ["--move", "turn=-.5", "--html", str(report)]) == 1
    assert "Discrepancy" in capsys.readouterr().out
    assert report.is_file()
    assert main(args + ["--html", str(report)]) == 2
    assert main(args + ["--move", "turn=2"]) == 2


def test_layout_cli_and_duplicate_json_keys(robot, tmp_path):
    u, m = robot
    names = tmp_path / "order.json"
    names.write_text('["turn","push"]')
    out = tmp_path / "order-out.json"
    assert main(["layout", str(m), str(names), "-o", str(out)]) == 0
    assert json.loads(out.read_text())["qpos"] == [7, 8]
    args = ["compare", str(u), str(m), "--base", "base", "--tip", "tip", "--wiring", str(out)]
    assert main(args) == 0
    out.write_text('{"names":["turn","push"],"names":["turn"]}')
    assert main(args) == 2


def test_null_wiring_cannot_disable_check(robot, tmp_path, capsys):
    u, m = robot
    path = tmp_path / "layout.json"
    path.write_text("null")
    args = ["compare", str(u), str(m), "--base", "base", "--tip", "tip", "--wiring", str(path)]
    assert main(args) == 2
    assert "--wiring" in capsys.readouterr().err


@pytest.mark.parametrize("lo,hi", [("0.03", "0.29"), ("-0.29", "-0.03")])
def test_replay_exact_range_endpoint_in_delta_coordinates(robot, lo, hi):
    u, _m = robot
    u.write_text(URDF.replace('lower="-1" upper="1"', f'lower="{lo}" upper="{hi}"'))
    found = run(robot)["probes"]
    case = next(x for x in found if x["joint"] == "turn")
    delta = case["delta"]
    assert abs(delta) == 0.26
    assert run(robot, move=("turn", delta))["probes"][0] == case
    assert float(lo) <= case["frames"][-1]["q_ref"] <= float(hi)
    with pytest.raises(ValueError, match="outside"):
        run(robot, move=("turn", math.nextafter(delta, math.copysign(math.inf, delta))))
