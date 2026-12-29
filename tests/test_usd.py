"""Test real USD layers and binary stages, including off-origin joint frames."""

import math

import numpy as np
import pytest

from jointprobe import audit
from jointprobe.tree import load_tree

pytest.importorskip("pxr")
from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics, UsdUtils

MJCF = """<mujoco>
<worldbody><body name="base">
<body name="arm" pos=".2 0 0">
<joint name="turn" axis="0 0 1" pos="-.1 0 0" range="-90 90"/>
<body name="tip" pos=".2 0 0">
<joint type="slide" name="extend" axis="1 0 0" range="-.05 .1"/>
<body name="camera" pos="0 .1 0"/>
</body></body></body></worldbody></mujoco>"""


def make_stage(file, *, change=None):
    stage = Usd.Stage.CreateNew(str(file))
    UsdGeom.SetStageMetersPerUnit(stage, 0.01)
    robot = UsdGeom.Xform.Define(stage, "/Robot")
    stage.SetDefaultPrim(robot.GetPrim())
    for name in ("base", "arm", "tip", "camera"):
        prim = UsdGeom.Xform.Define(stage, f"/Robot/{name}").GetPrim()
        UsdPhysics.RigidBodyAPI.Apply(prim)
    for kind, name, src, dst in [
        (UsdPhysics.RevoluteJoint, "turn", "base", "arm"),
        (UsdPhysics.PrismaticJoint, "extend", "arm", "tip"),
        (UsdPhysics.FixedJoint, "fixed", "tip", "camera"),
    ]:
        joint = kind.Define(stage, f"/Robot/{name}")
        joint.CreateBody0Rel().SetTargets([f"/Robot/{src}"])
        joint.CreateBody1Rel().SetTargets([f"/Robot/{dst}"])
        if name == "turn":
            joint.CreateAxisAttr("X")
            joint.CreateLowerLimitAttr(-90.0)
            joint.CreateUpperLimitAttr(90.0)
            q = Gf.Quatf(Gf.Rotation(Gf.Vec3d(0, 1, 0), -90.0).GetQuat())
            joint.CreateLocalRot0Attr(q)
            joint.CreateLocalRot1Attr(q)
            joint.CreateLocalPos0Attr(Gf.Vec3f(10, 0, 0))
            joint.CreateLocalPos1Attr(Gf.Vec3f(-10, 0, 0))
        elif name == "extend":
            joint.CreateAxisAttr("X")
            joint.CreateLowerLimitAttr(-5.0)
            joint.CreateUpperLimitAttr(10.0)
            joint.CreateLocalPos0Attr(Gf.Vec3f(20, 0, 0))
        else:
            joint.CreateLocalPos0Attr(Gf.Vec3f(0, 10, 0))
    if change:
        change(stage)
    stage.GetRootLayer().Save()


@pytest.mark.parametrize("ext", ["usd", "usda", "usdc", "usdz"])
def test_joint_offsets_axes_and_stage_units(tmp_path, ext):
    path = tmp_path / ("robot." + ext)
    xml = tmp_path / "candidate.xml"
    xml.write_text(MJCF)
    if ext == "usdz":
        layer = tmp_path / "inner.usdc"
        make_stage(layer)
        assert UsdUtils.CreateNewUsdzPackage(Sdf.AssetPath(str(layer)), str(path))
    else:
        make_stage(path)
    case = audit(path, xml)
    assert case["passed"] and case["formats"] == ["USD", "MJCF"]
    assert audit(xml, path)["passed"] and audit(path, path)["passed"]
    pose = audit(path, xml, at={"turn": math.pi / 2, "extend": 0.1})
    assert pose["peak_by_link"]["arm"]["reference_xyz_m"] == pytest.approx([0.1, 0.1, 0])
    assert pose["peak_by_link"]["tip"]["reference_xyz_m"] == pytest.approx([0.1, 0.4, 0])
    assert pose["peak_by_link"]["camera"]["reference_xyz_m"] == pytest.approx(
        [0, 0.4, 0], abs=1e-8
    )


def test_payload_composition_and_overrides(tmp_path):
    path = tmp_path / "robot.usda"
    make_stage(path)
    wrapper = tmp_path / "outer.usda"
    wrapper.write_text("""#usda 1.0
(
    metersPerUnit = 0.01
)
def Xform "Thing" (
    prepend payload = @robot.usda@
)
{
    over "turn"
    {
        float physics:upperLimit = 45
    }
}
""")
    result = audit(path, wrapper)
    assert result["status"] == "different" and not result["motion_differences"]
    (issue,) = result["limit_differences"]
    assert issue["candidate"][1] == pytest.approx(math.pi / 4)
    assert issue["changed"] == ["high"]
    wrapper.write_text(wrapper.read_text().replace("robot.usda", "missing.usda"))
    with pytest.raises(ValueError, match="composition"):
        load_tree(wrapper)


def bad_model(stage, case):
    prim = stage.GetPrimAtPath("/Robot/turn")
    joint = UsdPhysics.RevoluteJoint(prim)
    if case == "axis":
        joint.GetAxisAttr().Set("U")
    if case == "disabled":
        joint.CreateJointEnabledAttr(False)
    if case == "animated":
        joint.GetLocalRot1Attr().Set(Gf.Quatf(1), 1.0)
    if case == "scale":
        UsdGeom.Xformable(stage.GetDefaultPrim()).AddScaleOp().Set(Gf.Vec3f(2))
    if case == "target":
        joint.GetBody0Rel().SetTargets(["/Robot/missing"])
    if case == "duplicate":
        UsdPhysics.RigidBodyAPI.Apply(UsdGeom.Xform.Define(stage, "/Other/arm").GetPrim())
    if case == "quaternion":
        joint.CreateLocalRot0Attr().Set(Gf.Quatf(0))
    if case == "loop":
        extra = UsdPhysics.FixedJoint.Define(stage, "/Robot/weld")
        extra.CreateBody0Rel().SetTargets(["/Robot/arm"])
        extra.CreateBody1Rel().SetTargets(["/Robot/tip"])
    if case == "d6":
        stage.GetPrimAtPath("/Robot/turn").SetTypeName("PhysicsJoint")


@pytest.mark.parametrize(
    "case",
    [
        "axis",
        "disabled",
        "animated",
        "scale",
        "target",
        "duplicate",
        "quaternion",
        "loop",
        "d6",
    ],
)
def test_unsupported_usd_cannot_pass(tmp_path, case):
    path = tmp_path / "bad.usda"
    make_stage(path, change=lambda stage: bad_model(stage, case))
    with pytest.raises(ValueError):
        load_tree(path)


def test_default_meters_per_unit_and_anchor(tmp_path):
    p = tmp_path / "arm.usd"

    def anchor(stage):
        stage.ClearMetadata("metersPerUnit")
        joint = UsdPhysics.FixedJoint.Define(stage, "/Robot/world")
        joint.CreateBody1Rel().SetTargets(["/Robot/base"])

    make_stage(p, change=anchor)
    model = load_tree(p)
    xyz = model.forward({"turn": 0, "extend": 0})["camera"][:3, 3]
    np.testing.assert_allclose(xyz, [0.4, 0.1, 0], atol=1e-8)
