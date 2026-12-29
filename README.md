# JointProbe

**Do your USD, URDF and MuJoCo models move the same way?** Give JointProbe two or more files. It tests every pair, reports position limit changes and gives you joint values that reproduce each frame discrepancy. No hand-picked tip, recorded trajectory, motor parameters, Isaac Sim, ROS or GPU required.

[日本語の使い方](README.ja.md) · [Try all six H2 pairs](https://sige0002.github.io/jointprobe/audit.html) · [20 real model comparisons](bench/AUDIT.md) · [Replay the H2 wrist](https://sige0002.github.io/jointprobe/) · [Inspect the OpenArm wiring example](https://sige0002.github.io/jointprobe/#case-3)

```sh
jointprobe audit robot.urdf robot.usd robot.xml --html report.html
```

On [these Unitree H2 snapshots](bench/AUDIT.md#real-model-files), the USD agrees with the base MJCF and the URDF agrees with the proposed MJCF on shared frames. Across the two groups, moving one wrist pitch joint by 0.5 rad separates the hand frames by **20.30 mm**. The audit finds the mismatch without being told where to look.

[![The offline report shows all six pairs of four H2 files. Selecting a hand shows its 20.30 mm displacement and a single joint value for replay.](docs/audit.png)](https://sige0002.github.io/jointprobe/audit.html)

## Try the four H2 files

Use Python 3.10+ in a fresh environment. The USD extra installs OpenUSD's Python bindings. Use `python -m pip install .` if you only need URDF and MJCF.

```sh
git clone https://github.com/sige0002/jointprobe.git jointprobe
cd jointprobe
python -m pip install '.[usd]'
python bench/download.py --usd
jointprobe audit bench/input/ref/H2.urdf bench/input/assets/unitree_h2/H2_dae.usd \
  bench/input/before.xml bench/input/proposed.xml --shared --html h2.html
```

This command intentionally exits **1**. Open `h2.html` locally. Select a pair, then a link. Replay the shown absolute coordinates on that pair, in radians or metres.

```sh
jointprobe audit bench/input/ref/H2.urdf bench/input/assets/unitree_h2/H2_dae.usd \
  --shared --at right_wrist_pitch_joint=-0.5 --json
```

| Audit exit | Meaning |
| --- | --- |
| 0 | Sampled motion, named paths and position limits agree within the requested scope |
| 1 | At least one difference, possibly alongside incomplete coverage |
| 2 | Incomplete coverage without a measured difference, invalid input or output error |

- By default, missing named frames prevent a pass. Use `--shared` for models that intentionally omit links such as fixed camera mounts. Every moving joint must still affect a tested frame. Coupled fingers are reported separately. A suggested joint rename always keeps a nonzero exit.
- Use `--full` for trusted MJCF with includes and meshes. Keep the referenced USD layers and payloads together. Files should share a base name and describe a tree with fixed joints, hinges and slides. USD uses `body0` as parent. [Supported inputs and limits](bench/AUDIT.md#what-the-audit-samples).
- The default check uses 1 mm and 0.1° pose tolerances plus `1e-5` rad or m for joint bounds. `--at` and `--home` replace the motion search with one pose. JSON is an array in pair order. HTML is a standalone file with model names and coordinates. Choose a fresh output filename.
- Start with files you trust. This offline tool never commands a robot. It compares kinematics, leaving dynamics, collisions and hardware behavior unverified.

## What you can learn

| Situation | Observation |
| --- | --- |
| The entire robot appears shifted | On OpenArm V2, a single +697 mm installation offset explains the raw differences across 16 tested frames and 59 poses. The report estimates it from one fixed frame, retests the whole pose set and keeps the raw verdict. Four coupled finger joints remain untested. |
| Motion looks right but a controller sees different ranges | On ANYmal C, 16 shared frames agree across 57 poses. All 12 URDF joint bounds become unbounded in the selected USD. |
| A USD conversion changed the joint anchors | On six **injected** H2 edits affecting motion or position limits, JointProbe found all six and urdf2any found two. A strict metadata check found six and also flagged a harmless shift along a hinge axis. Only urdf2any detected both dynamics-only edits. |

[Methods, failures and raw data](bench/AUDIT.md) include an independent Newton FK comparison. In the real-file benchmark, one all-positive pose found the same 66 frame differences as the full search. Use the extra poses when you need a short reproduction or want to test the same installation correction across motions.

```python
from pathlib import Path
from jointprobe import audit_many, render_audit

reports = audit_many("robot.urdf", "robot.usd", "robot.xml")
Path("audit.html").write_text(render_audit(*reports), encoding="utf-8")
for result in reports:
    print(result["pair"], result["status"], result["motion_differences"])
```

## Trace one URDF to MJCF path

Use `compare` for detailed playback of one chain and checks against the actual MuJoCo index mapping. The [Unitree H2 wrist change](https://github.com/unitreerobotics/unitree_mujoco/pull/136) is a good example. The wrist origins agree within 0.00003 mm at zero. Rotate **only left_wrist_pitch_joint by +0.5 rad** and they separate by **20.30 mm**. The same move on the proposed revision leaves 0.000028 mm. The right wrist shows the same pattern.

[![The H2 wrist comparison with the selected joint, link positions and exact inputs for replay](docs/h2.png)](https://sige0002.github.io/jointprobe/)

From the checkout root, the [downloader](bench/download.py) checks SHA-256 digests and leaves existing files alone.

```sh
python bench/download.py
jointprobe compare bench/input/ref/H2.urdf bench/input/before.xml \
  --base pelvis --tip left_wrist_yaw_link --html before.html
```

The last command writes an offline report and exits with **1** because it found a difference. Open `before.html`, drag the chain to rotate it, scrub back to zero and press Play. Reuse the exact witness in CI after a change.

```sh
jointprobe compare bench/input/ref/H2.urdf bench/input/proposed.xml \
  --base pelvis --tip left_wrist_yaw_link --check-limits \
  --move left_wrist_pitch_joint=0.5 --tol-mm 1 --tol-deg 0.1 --json > result.json
```

`compare` retains its motion-only exit policy for existing pipelines. It reports range differences as advisories unless you add `--check-limits`. `audit` always checks the bounds. For `compare`, a failing motion, mapping, path or requested range check exits 1. Input, compiler and output errors exit 2.


## Check the actual array wiring

A gripper can add two positions and just one actuator. In the [OpenArm V2 bimanual model](https://github.com/enactic/openarm_mujoco/tree/e7deadedb4efab16f7ae9dae0261bcefc726ae6e/v2), the first right-arm joint uses **qpos[9] and ctrl[8]**. If the driver uses actuator slots as position indices, a request for right joint 2 moves joint 1. In this deliberately miswired example the tool positions differ by **295.61 mm** at +0.5 rad. Both arms agree with the published model layout.

Export joint names in the **actual order your runtime uses**, as a JSON array like [this one](bench/openarm-order.json). Get the expected addresses from MuJoCo.

```sh
python bench/download.py --full
model=bench/input/oa/v2/bimanual/bimanual.xml
jointprobe layout "$model" bench/openarm-order.json --full -o expected.json
jointprobe compare bench/input/openarm.urdf "$model" --full \
  --base openarm_right_base_link --tip openarm_right_ee_base_link \
  --wiring bench/openarm-injected.json --html slots.html
```

For a real audit, supply what your adapter **actually writes** to `--wiring`. Feeding `expected.json` back checks the nominal mapping only. A minimal wiring file can contain just `{"names":["elbow","wrist"],"qpos":[8,7]}`. Every moving URDF joint on the selected path must appear. Extra names can cover other chains.

| Field | Interpretation in `names` order |
| --- | --- |
| `target_names` | Optional MJCF aliases if joint names differ |
| `qpos` | Actual destination indices. A wrong valid slot is replayed against the joint it really moves |
| `qvel`, `actuators` | Optional velocity indices and lists of direct joint actuator indices. Checked by address only |
| `sign`, `offset` | Optional vectors defining absolute candidate position as `sign * q_urdf + offset`. Sign must be +1 or −1 |

Joint positions and offsets are in radians or metres. A wrong transmission, control mode, gear ratio or nonlinear action decoder can still pass. Empty actuator lists mean there are no direct joint slots. Tendon control requires separate interpretation.

## Integrate

```python
from pathlib import Path
from jointprobe import compare, render

pair = ("bench/input/ref/H2.urdf", "bench/input/before.xml")
results = [
    compare(*pair, base="pelvis", tip=f"{side}_wrist_yaw_link", label=side)
    for side in ("left", "right")
]
Path("wrists.html").write_text(render(*results), encoding="utf-8")
for result in results:
    witness = result["probes"][0]
    print(result["tip"], witness["joint"], witness["delta"], witness["peak_mm"])
```

The HTML contains joint names, filenames, any supplied wiring and sampled positions. Review it before sharing. It works locally with no network requests.

## What passing a path comparison means

If you give `--wiring`, the file must contain a JSON object. A null mapping fails with status 2. Omitting the option checks kinematics without testing your external layout. A displacement reported at the edge of a shared joint interval can be replayed with `--move` using the printed JSON value. The checker validates the signed displacement before reconstructing the endpoint to avoid a one-ULP rounding excursion.

A one-joint pass can hide a combined error. For example, two 50 mm slides tilted 0.015 rad in the same direction each contribute about 0.75 mm. Each can pass a 1 mm test separately while their combined error reaches 1.5 mm.

- Pick equivalent frames deliberately. Use `--candidate-base` and `--candidate-tip` for different body names. Each tip is expressed in its own named base. A mounting discrepancy above the base is invisible.
- The reference posture clamps zero into each joint's shared interval after accounting for sign and offset. MuJoCo starts all other positions at `qpos0`. A nonzero MJCF `ref` may require an explicit offset.
- By default, search both feasible directions, up to 0.5 rad per hinge or 0.05 m per slide. Each direction has 41 samples including the start. Change `--angle`, `--distance` or `--steps` to adjust coverage. A prescribed `--move` is a signed displacement from that posture.
- For each joint, keep the direction with the largest of `position_mm / tol_mm` and `angle_deg / tol_deg` across all samples. Rank by this score. The pose shown first is the peak for a search and the requested endpoint for a prescribed move. The pass criterion uses **all** samples. A discrepancy localizes a reproducible input. An upstream frame or a wrong adapter can be the root cause.
- Only independent named scalar hinges and slides on a serial path are supported, plus fixed URDF joints. Floating bases above the path are fine. Supply expanded URDF. Choose a body that survives compilation. Avoid closed loops and coupled mechanisms. In the lightweight mode JointProbe drops visual, inertial and contact data and supplies compiler mass bounds. Confirm against `--full` when compiler transformations matter.
- The comparison covers the selected motion samples. It cannot certify continuous agreement, simultaneous joint behavior, contacts, dynamics, collision clearance or safe deployment. JointProbe never sends motor commands.

For mass, inertia and axis-line checks, see [RTC Framework](https://github.com/hyujun/rtc-framework/blob/934ac9b6b91ef08c940a66345e8c2b6e42fcb1f0/rtc_tools/rtc_tools/validation/compare_mjcf_urdf.py). The [comparison notes](bench) include its findings, two other tools and an independent Pinocchio check. Code is [MIT licensed](LICENSE). Upstream robot assets retain their own terms.
