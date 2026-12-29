# Model audit experiments

What changes when the same arm is described for a different simulator? The [H2 wrist revision](https://github.com/unitreerobotics/unitree_mujoco/pull/136) gives a concrete test of moving frames. [Tola et al.](https://arxiv.org/abs/2302.13442) document practical URDF tooling and representation problems. [Klein-Seetharaman and Rakita](https://arxiv.org/abs/2512.23135) describe reusable derived robot information. Here we evaluate the existing descriptions in place and keep replay values tied to their joint names.

## Reproduce

Use Python 3.12 in an isolated environment from the checkout root. Review downloaded inputs and third-party scripts before running them. The pinned revisions are listed in [download.py](download.py), [models.sha256](models.sha256) and [usd.sha256](usd.sha256).

```sh
python -m pip install '.[usd]' mujoco==4.2.0 numpy==2.6.0 usd-core==26.11
python bench/download.py --full --suite
python bench/audit_models.py
bash bench/baselines.sh
```

The H2 experiment alone needs `python bench/download.py --usd`. This fetches five [Unitree USD layers](https://github.com/unitreerobotics/unitree_model/tree/b6a8942b0803b6c137e58cef12beb4b03e4a2fa7/H2) including the binary assets behind Git LFS. The command below creates a local report for all six pairs. Expect exit 1. Choose an unused output filename.

```sh
jointprobe audit bench/input/ref/H2.urdf bench/input/assets/unitree_h2/H2_dae.usd \
  bench/input/before.xml bench/input/proposed.xml --shared --html h2.html
```

## Real model files

[All 20 pairs](audit.csv) include the [original URDF and MJCF inputs](README.md#revisions), H2 USD, [Newton assets](https://github.com/newton-physics/newton-assets/tree/aec0b5b63528862ffb39235b5c6784d0d2f66ef4) and [LimX descriptions](https://github.com/limxdynamics/humanoid-description/tree/cfbacf6a8bf0e52f7fac98dcd34eedac0b9e9d30). Several rows reuse models or represent intentionally different revisions. The counts refer to model comparisons. They cannot establish independent defect rates or physical accuracy.

| At default tolerances | Different | Pass | Incomplete without a measured difference | Input rejected |
| --- | ---: | ---: | ---: | ---: |
| All named frames required | 10 | 0 | 7 | 3 |
| `--shared` | 10 | 6 | 1 | 3 |

15 pairs had coverage of all moving joints in shared frames. The two partial comparisons retained useful results for independent joints. OpenArm omitted four coupled finger joints and Seeed ReBot DevArm omitted two. Both reports flag incomplete coverage. The OpenArm pair also has a measured placement difference. Three inputs were rejected. The Wonik Allegro descriptions disagree on the base name and use different link naming conventions. The selected HU_D03 stage references a missing robot payload. HU_D04 has an empty authored axis token. Newton 1.9.0 loaded HU_D04, so this last rejection is a stricter interpretation by JointProbe.

| Observation | Results on these snapshots |
| --- | --- |
| H2, 31 moving joints | The [URDF](https://github.com/unitreerobotics/unitree_ros/blob/be7cab11443e37044c0b548a1073b0012f411133/robots/h2_description/H2.urdf) agrees with [proposed MJCF](https://github.com/unitreerobotics/unitree_mujoco/blob/d25dde28a71b87b2818106475264bedd277a0ee2/unitree_robots/h2/h2_mujoco.xml) on the 31 shared non-base frames. USD agrees with [base MJCF](https://github.com/unitreerobotics/unitree_mujoco/blob/1eb6642e3f3fdfb7fb13a9794fd6a2dd93ea0e7d/unitree_robots/h2/h2_mujoco.xml). Comparing URDF to USD, both pitch link origins already differ by 41.025 mm at home. The downstream hand and yaw links separate by 20.300 mm when their pitch joint turns 0.5 rad. |
| ANYmal C, URDF vs USD | All 16 shared non-base frames agree in 57 poses. The URDF has finite position bounds on 12 joints, the USD has unbounded intervals for those joints. |
| H1, URDF vs structured USD | 19 suggested renames by direct child body. Both hip pitch bounds change from about [−3.14, 2.53] to [−1.57, 1.57] rad, despite sampled motion agreement. Check the inferred correspondences. |
| OpenArm V2, URDF vs MJCF | Relative to `world`, all 16 tested frames differ by 697 mm. A single translation of the candidate by +697 mm along Z from `openarm_left_base_link` leaves every tested frame on both arms within 0.000001 mm over 59 poses. The mounting convention alone can explain this sampled difference. |

### A strong simple baseline

[The script](audit_models.py) reuses the same parsers, joint names, shared intervals, FK and 1 mm / 0.1° thresholds. It changes only the sampled poses. Home alone flagged 28 frame comparisons. Setting all tested hinges to home +0.5 rad and slides to home +0.05 m, clipped to common limits, flagged **66 of 467**. The complete audit flagged **the same 66**. Every reported failure was replayed with only the retained named positions. Multiple motions give small reproducers and separate placement from configuration-dependent errors. This corpus shows no additional frame detections from the larger search. A [synthetic two-slide case](../tests/test_audit.py) shows adjacent systematic errors that cancel at equal displacements.

The 14 position interval differences are separate from the motion counts. A range comparison using the same unit conversions can detect them directly.

### OpenArm with RTC Framework

[RTC Framework](https://github.com/hyujun/rtc-framework/blob/934ac9b6b91ef08c940a66345e8c2b6e42fcb1f0/rtc_tools/rtc_tools/validation/compare_mjcf_urdf.py) also checks masses, inertias, forces and axis lines. It supports manual alignment. [Our reproduction](openarm_rtc.py) first runs it on the original include-based `bimanual.xml`. It stops with no common inertial links. We then export expanded XML via `mj_saveLastXML` and rerun RTC with `world` as the alignment frame and `openarm_right_ee_base_link` as the tip. It finds the same 697 mm discrepancy. With `openarm_left_base_link` supplied for alignment, RTC reports the tip as matching, with three remaining structural or mass findings. JointProbe takes the original files with `--full`, suggests the alignment and checks its residual across motions. See [the H2 comparison](README.md#three-existing-tools-on-the-same-h2-pair) for the other tools.

## USD comparator and controlled changes

Download the [pinned urdf2any comparator](https://github.com/syundo0730/urdf2any/blob/b103edd8ca6d3fa7ae0caabaff6aaee154e0b28e/tools/compare_usd.py) to a fresh location. [The experiment](usd_parity.py) verifies the script digest and runs it without edits at its default relative tolerance and again at zero relative tolerance.

```sh
work=$(mktemp -d)
curl -fsSL https://raw.githubusercontent.com/syundo0730/urdf2any/b103edd8ca6d3fa7ae0caabaff6aaee154e0b28e/tools/compare_usd.py -o "$work/compare_usd.py"
python bench/usd_parity.py "$work/compare_usd.py"
```

[Raw results](usd_parity.csv) start with two unmodified USD pairs. In Newton's G1 models, urdf2any reports 113 field and naming differences, including nine bodies present only in the flat stage. The 43 common non-base frames agree on the tested motion. For H1, urdf2any reports 55 differences. JointProbe flags the `torso` to `torso_1` rename and finds no sampled motion or limit discrepancy. The tools answer different questions.

The next ten rows are **constructed tests on a single H2 stage**. New temporary root layers override one aspect at a time. The raw check compares exact stage units and named joint types, axes, limits, local positions and local rotations. It illustrates how far a small metadata script gets.

| Test group | urdf2any differences detected | Raw joint check | JointProbe |
| --- | ---: | ---: | ---: |
| 6 edits affecting kinematics or position bounds | 2/6 | 6/6 | 6/6 |
| 2 controls preserving kinematics | 0/2 | 1/2 | 0/2 |
| 2 dynamics-only edits | 2/2 | 0/2 | 0/2 |

The comparator's results for these edits were unchanged at zero relative tolerance. Both tools catch the axis token and upper limit edits. JointProbe additionally detects a transverse pivot displacement, rotation of both joint frames, opposing pitch and yaw offsets, and a stage unit change. The comparator's summary excludes the local joint frames and stage units. It alone detects the pelvis mass and drive stiffness edits. The raw check flags the harmless translation of both anchors along a hinge axis. A transverse shift of both anchors by 40 mm leaves the home pose unchanged but separates the yaw and hand positions by about 19.79 mm at 0.5 rad. These deliberately selected cases show coverage differences. They give no estimate of field failure rates.

## Independent forward kinematics

```sh
python -m pip install 'newton[importers]==1.9.0' warp-lang==1.20.1 scipy==1.18.1
python bench/newton_check.py
```

[The independent check](newton_check.py) loads six USD stages into [Newton 1.9.0](https://github.com/newton-physics/newton/releases/tag/v1.9.0) and runs `newton.eval_fk` on the CPU. It maps names to Newton's joint coordinate addresses, uses the same named poses, then compares transforms relative to the model root using SciPy rotations. Over [11,664 body-pose comparisons](newton.csv), the largest difference was 0.000622 mm and 0.000018°. These are implementation agreement measurements. Both sides read the same stages. The check excludes coupled fingers and cannot establish agreement with a real robot.

## What the audit samples

- Position limits are compared in radians or metres using an absolute tolerance of `1e-5` by default. Open endpoints are represented by JSON `null`. Missing, renamed and unmatched joints are reported. A direct-child correspondence between two differently named scalar joints is only a suggestion and keeps a nonzero exit.
- Each pair uses a common start by clamping zero into every shared interval. The checker samples both feasible single-joint directions, the all-low and all-high poses, and 30 seeded combinations inside the probe box. Sample bounds default to ±0.5 rad and ±0.05 m from the start. An explicit `--at` or `--home` replaces the pose sweep with one pose.
- A frame fails if either its Euclidean position error or relative rotation angle exceeds tolerance. `motion_differences` prefers the failing sample with the fewest changed coordinates on that path, breaking ties by the larger normalized error. `peak_by_link` retains the biggest normalized discrepancy. This is a finite search.
- The first shared stationary non-base frame alphabetically is the alignment candidate. The diagnostic runs if that frame exceeds tolerance at home. For its reference and candidate transforms `A` and `B`, it tests `A × inverse(B)` on every candidate pose. The raw status stays unchanged. A model comparison cannot determine which mounting represents the intended physical setup.
- The USD reader composes the stage, using its selected variants and payloads. Under the [OpenUSD physics convention](https://openusd.org/26.08/api/usd_physics_page_front.html), joint anchors are expressed in the two local body frames. The parent-to-child transform is `frame0 × motion(q) × inverse(frame1)`. Angular limits use degrees and lengths use the stage's `metersPerUnit`. The audit starts at joint coordinates, independently of the authored world-space starting pose.
- USD rigid bodies may translate and rotate over time. The audit checks each body's composed transform at default time, at the [sample times of the active transform operations](https://openusd.org/release/api/class_usd_geom_xformable.html) on the body and inherited ancestors, and halfway between consecutive samples. The midpoint catches scaling introduced by linear matrix interpolation between rigid keys. A reset transform stack ends inheritance. Scale, reflection, shear or invalid transforms at those checks stop the audit. This finite check cannot certify continuous animation. Joint frames, axes, enabled states and limits must be static.
- Each model must expose a named rooted tree and the two bases must have the same name. Supported motions are fixed, revolute and prismatic joints. A free MJCF base above the tree is permitted. USD uses unique rigid body leaf names and `body0` as parent. A single fixed root anchor is allowed. Invalid axes, scaled bodies, unresolved layers, unsupported joint schemas and loops can stop the audit. Keep the complete USD file set. A plain Git LFS pointer is insufficient. Engine-specific constraints outside these schemas require independent review.
