"""Whole-model audits on synthetic, asset-free descriptions."""

import json
import math

import pytest

from jointprobe import audit, audit_many, compare, render_audit
from jointprobe.cli import main

ARM = """<robot name="arm">
<link name="base"/><link name="arm"/><link name="tip"/>
<joint name="turn" type="revolute">
 <parent link="base"/><child link="arm"/><axis xyz="0 0 1"/>
 <limit lower="-1" upper="1"/>
</joint>
<joint name="extend" type="prismatic">
 <parent link="arm"/><child link="tip"/><origin xyz="0.4 0 0"/>
 <axis xyz="1 0 0"/><limit lower="0" upper=".2"/>
</joint></robot>"""
XML = """<mujoco><compiler angle="radian"/>
<worldbody><body name="base" pos="3 -1 .5" euler=".1 .2 .3">
<freejoint/><body name="arm">
<joint name="turn" axis="0 0 1" range="-1 1"/>
<body name="tip" pos=".4 0 0">
<joint type="slide" name="extend" axis="1 0 0" range="0 .2"/>
</body></body></body></worldbody></mujoco>"""


@pytest.fixture
def models(tmp_path):
    u, m = tmp_path / "arm.urdf", tmp_path / "arm.xml"
    u.write_text(ARM)
    m.write_text(XML)
    return u, m


def test_symmetric_comparison_and_replay(models):
    u, m = models
    case = audit(u, m)
    assert case["passed"] and case["samples"] == {"home": 1, "single": 3, "mixed": 32}
    assert case["home"] == {"turn": 0, "extend": 0}
    assert set(case["peak_by_link"]) == {"arm", "tip"}
    assert audit(m, u)["passed"]
    pose = audit(m, u, at={"turn": 1, "extend": 0.2})
    assert pose["samples"] == {"replay": 1}
    assert pose["peak_by_link"]["tip"]["reference_xyz_m"] == pytest.approx(
        [0.6 * math.cos(1), 0.6 * math.sin(1), 0.0]
    )


def test_limit_only_regression_and_advisory_motion_check(models):
    u, m = models
    m.write_text(XML.replace('range="-1 1"', 'range="-.1 .1"'))
    case = audit(u, m)
    assert case["status"] == "different" and not case["motion_differences"]
    (issue,) = case["limit_differences"]
    assert issue["candidate"] == [-0.1, 0.1] and issue["changed"] == ["low", "high"]
    old = compare(u, m, base="base", tip="tip")
    assert old["passed"] and old["limit_differences"] == [issue]
    assert not compare(u, m, base="base", tip="tip", check_limits=True)["passed"]
    assert (
        main(["compare", str(u), str(m), "--base", "base", "--tip", "tip", "--check-limits"])
        == 1
    )


def test_limit_mapping_and_unbounded(models):
    u, m = models
    m.write_text(
        XML.replace('range="-1 1"', 'ref=".25" range="-.75 1.25"').replace(
            'axis="0 0 1"', 'axis="0 0 -1"'
        )
    )
    w = {"names": ["turn", "extend"], "sign": [-1, 1], "offset": [0.25, 0.0]}
    assert compare(u, m, base="base", tip="tip", wiring=w, check_limits=True)["passed"]
    m.write_text(XML.replace('range="-1 1"', ""))
    result = audit(u, m)
    assert result["limit_differences"][0]["candidate"] == [None, None]
    json.dumps(result, allow_nan=False)
    u.write_text(ARM.replace("revolute", "continuous"))
    assert audit(u, m)["passed"]


def test_disjoint_range_does_not_make_a_false_motion_claim(models):
    u, m = models
    m.write_text(XML.replace('range="-1 1"', 'range="2 3"'))
    result = audit(u, m)
    assert not result["passed"] and result["incomplete"]
    assert not result["limit_differences"][0]["shared_motion"]
    assert result["samples"] == {} and result["untested_joints"] == ["extend", "turn"]


def test_single_joint_jitter_can_expose_shifted_pivot(models):
    u, m = models
    m.write_text(XML.replace('name="turn"', 'name="turn" pos=".04 0 0"'))
    assert audit(u, m, at={})["passed"]
    result = audit(u, m)
    assert len(result["motion_differences"]) == 2
    for f in result["motion_differences"]:
        assert list(f["at"]) == ["turn"]
        assert f["mm"] == pytest.approx(80 * math.sin(0.25))
        again = audit(u, m, at=f["at"])
        assert again["peak_by_link"][f["link"]]["mm"] == pytest.approx(f["mm"])


def test_two_slides_cancel_at_all_positive_and_fail_when_mixed(tmp_path):
    """Each slide contributes <1 mm. Their worst combined error is about 1.5 mm."""
    u, v = tmp_path / "a.urdf", tmp_path / "b.urdf"
    src = ARM.replace("revolute", "prismatic").replace("0 0 1", "1 0 0")
    src = src.replace('lower="0"', 'lower="-.2"')
    u.write_text(src)
    v.write_text(
        src.replace('axis xyz="1 0 0"', 'axis xyz="1 .015 0"', 1).replace(
            'axis xyz="1 0 0"', 'axis xyz="1 -.015 0"', 1
        )
    )
    for at in ({}, {"turn": 0.05}, {"extend": 0.05}, {"turn": 0.05, "extend": 0.05}):
        assert audit(u, v, at=at)["passed"]
    (failure,) = audit(u, v)["motion_differences"]
    assert failure["link"] == "tip" and failure["sample"] == "mixed"
    assert len(failure["at"]) == 2 and failure["mm"] > 1.0
    assert not audit(u, v, at=failure["at"])["passed"]


def test_absent_fixed_frame_is_explicit(models):
    u, m = models
    u.write_text(
        ARM.replace(
            "</robot>",
            """<link name="camera"/><joint name="c" type="fixed">
    <parent link="tip"/><child link="camera"/></joint></robot>""",
        )
    )
    assert audit(u, m)["status"] == "incomplete"
    result = audit(u, m, shared=True)
    assert result["passed"] and result["reference_only_links"] == ["camera"]
    assert main(["audit", str(u), str(m)]) == 2
    assert main(["audit", str(u), str(m), "--shared"]) == 0
    m.write_text(XML.replace('name="tip"', 'name="other"'))
    assert audit(u, m, shared=True)["untested_joints"] == ["extend"]
    assert audit(u, m, shared=True)["status"] == "incomplete"


def test_name_inference_never_passes_silently(models):
    u, m = models
    m.write_text(XML.replace("turn", "joint1").replace("extend", "joint2"))
    result = audit(u, m, shared=True)
    assert result["renamed_joints"] == {"turn": "joint1", "extend": "joint2"}
    assert result["status"] == "different" and not result["motion_differences"]
    m.write_text(XML.replace('name="turn"', 'name="turn" type="slide"'))
    with pytest.raises(ValueError, match="joint types"):
        audit(u, m)


def test_coupled_paths_are_excluded(models):
    u, m = models
    u.write_text(ARM.replace('<axis xyz="1 0 0"/>', '<axis xyz="1 0 0"/><mimic joint="turn"/>'))
    report = audit(u, m, shared=True)
    assert report["status"] == "incomplete" and not report["peak_by_link"]
    assert report["coupled_joints"] == ["extend", "turn"]
    u.write_text(ARM)
    m.write_text(
        XML.replace("</mujoco>", '<equality><joint joint1="extend"/></equality></mujoco>')
    )
    report = audit(u, m, shared=True)
    assert report["status"] == "incomplete" and list(report["peak_by_link"]) == ["arm"]


def test_all_pairs_and_no_dynamic_markup(models, tmp_path, capsys):
    u, m = models
    assert len(audit_many(u, m, u)) == 3
    out = tmp_path / "report.html"
    args = ["audit", str(u), str(m), str(m), "--at", "turn=-.5", "--json", "--html", str(out)]
    assert main(args) == 0
    items = json.loads(capsys.readouterr().out)
    assert [i["pair"] for i in items] == [[0, 1], [0, 2], [1, 2]]
    assert all(i["requested_pose"] == {"turn": -0.5} for i in items)
    assert "jointprobe-data" in out.read_text()
    assert main(args) == 2
    value = "</script><script>bad</script>"
    html = render_audit({**items[0], "candidate": value})
    assert value not in html and html.count("</script>") == 2
    assert main(["audit", str(u), str(m), "--at", "turn=0", "--at", "turn=.4"]) == 2
    with pytest.raises(ValueError):
        render_audit()


@pytest.mark.parametrize(
    "kw",
    [
        {"at": {"turn": 2}},
        {"at": {"other": 1}},
        {"at": {"turn": math.nan}},
        {"angle": -1},
        {"distance": 0},
        {"tol_mm": math.inf},
        {"tol_limit": -1},
    ],
)
def test_invalid_settings(models, kw):
    with pytest.raises(ValueError):
        audit(*models, **kw)


def test_constant_mount_is_diagnosed_but_cannot_turn_raw_failure_into_pass(tmp_path):
    def mounted(xyz, rpy):
        head = f"""<link name="world"/><joint name="stand" type="fixed">
          <parent link="world"/><child link="base"/>
          <origin xyz="{xyz}" rpy="{rpy}"/></joint>"""
        return ARM.replace("</robot>", head + "</robot>")

    u, v = tmp_path / "a.urdf", tmp_path / "b.urdf"
    u.write_text(mounted(".05 .01 .697", "0 0 .2"))
    v.write_text(mounted("0 0 0", "0 0 0"))
    case = audit(u, v)
    assert case["status"] == "different"
    fit = case["fixed_frame_alignment"]
    assert fit["anchor"] == "base"
    assert fit["translation_mm"] == pytest.approx([50.0, 10.0, 697.0])
    assert fit["rotation_deg"] == pytest.approx(math.degrees(0.2))
    assert fit["remaining_links"] == [] and fit["max_residual_mm"] < 1e-10
    assert audit(u, v, at={})["fixed_frame_alignment"] is None

    v.write_text(v.read_text().replace('axis xyz="0 0 1"', 'axis xyz="0 0 -1"'))
    fit = audit(u, v)["fixed_frame_alignment"]
    assert fit["remaining_links"] == ["arm", "tip"]
    assert fit["max_residual_mm"] > 100 and fit["max_residual_deg"] > 50
