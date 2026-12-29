# Reproduce the motion and wiring checks

For whole-model URDF, MJCF and USD experiments, see [the audit benchmark](AUDIT.md).

The [table](results.csv) contains all 15 trials. It includes observed revision differences, same-revision controls and intentionally wrong arrays. Measurements are geometric differences between models on a CPU. They do not measure real robot tracking or task success.

## Evidence behind the design

The [H2 wrist pull request](https://github.com/unitreerobotics/unitree_mujoco/pull/136) supplies a concrete change to reproduce. [Isaac Lab users](https://github.com/isaac-sim/IsaacLab/issues/6485) have also asked how to determine joint order reliably. [An example of a manual sim-to-sim comparison](https://github.com/Open-X-Humanoid/TienKung-Lab/issues/10) motivated making the exact joint input portable.

The [product of exponentials formulation](https://modernrobotics.northwestern.edu/nu-gm-book-resource/4-1-1-product-of-exponentials-formula-in-the-space-frame/) separates the home transform from the axes generating motion. A home-pose test can miss an axis displacement. For parallel axes separated by a perpendicular distance `d` and a common home pose, rotating by `q` creates a separation of `2 d |sin(q/2)|`. For about 41.025 mm and 0.5 rad this predicts the observed 20.30 mm. [The synthetic pivot test](../tests/test_motion.py) checks that formula independently.

[Liu et al., section 4.1](https://arxiv.org/pdf/2512.18938) evaluated a trained controller at three end-effector poses using a 23-second command sequence across simulators. [Erez, Tassa and Todorov, section IV](https://homes.cs.washington.edu/~todorov/papers/ErezICRA15.pdf) discuss comparing physics engines. Such tests include effects that cannot be inferred from geometry. Check kinematics and addresses here before isolating controller, contact and solver effects in rollout tests.

## Revisions

The [downloader](download.py) uses exact upstream commits and a [SHA-256 manifest](models.sha256). Downloaded model files stay in `bench/input`. The demo page includes computed trajectories only.

| Pair | URDF | MJCF |
| --- | --- | --- |
| H2 | [unitree_ros](https://github.com/unitreerobotics/unitree_ros/blob/be7cab11443e37044c0b548a1073b0012f411133/robots/h2_description/H2.urdf) | [base](https://github.com/unitreerobotics/unitree_mujoco/blob/1eb6642e3f3fdfb7fb13a9794fd6a2dd93ea0e7d/unitree_robots/h2/h2_mujoco.xml) and [proposed revision](https://github.com/unitreerobotics/unitree_mujoco/blob/d25dde28a71b87b2818106475264bedd277a0ee2/unitree_robots/h2/h2_mujoco.xml) |
| G1 | [29 DOF and rev 1.0](https://github.com/unitreerobotics/unitree_ros/tree/be7cab11443e37044c0b548a1073b0012f411133/robots/g1_description) | Two XMLs from the same directory |
| OpenArm | [V2 example](https://github.com/enactic/openarm_description/blob/1717c4fa8948cb8156fb1eea48307f5634a269e2/assets/robot/openarm_v2.0/urdf/example/v2.urdf) | [bimanual.xml](https://github.com/enactic/openarm_mujoco/blob/e7deadedb4efab16f7ae9dae0261bcefc726ae6e/v2/bimanual/bimanual.xml) |

Run from the repository root in an isolated environment. We used CPython 3.12 on Linux, MuJoCo 4.2.0, NumPy 2.5.5 and Pinocchio 4.1.0.

```sh
python -m pip install . mujoco==4.2.0 numpy==2.5.5
python bench/download.py
python bench/run.py
```

To regenerate the published CSV and demo, download the H2 meshes and OpenArm sources as well. The extra `pin` dependency is only used by `--verify`.

```sh
python -m pip install pin==4.1.0
python bench/download.py --full
python bench/run.py --full --verify
```

The native URDF compiler resolves H2's compiler mesh directory and the additional `meshes/` prefix in its mesh filenames. The duplicate directory in `input/ref/meshes/meshes` preserves both. The two candidate revisions share the same pinned MJCF meshes. No XML is patched for the comparison.

## Results

| Motion | Starting distance | Distance after +0.5 rad |
| --- | ---: | ---: |
| H2 wrist pitch → wrist yaw link, base revision, either arm | 0.000028 mm | 20.299614 mm |
| H2, same input on proposed revision | 0.000028 mm | 0.000028 mm |
| G1 waist pitch → left shoulder pitch, mixed revisions, either direction | <0.000001 mm | 4.948079 mm |
| G1, either matched pair | <0.000001 mm | <0.000001 mm |
| OpenArm right joint 2, actuator slots injected as positions | <0.000001 mm | 295.612403 mm |
| OpenArm, same input with expected positions | <0.000001 mm | <0.000001 mm |

H2 and G1 use the lightweight MJCF path. H2 starts with a search over 10 joints per wrist. A pinned replay and a fresh search both pass on the proposed revision at 1 mm and 0.1°. G1 tests a prescribed motion. Different revisions can represent different physical robots. A mismatch alone does not identify which file to use.

OpenArm uses the complete model. The [14-joint input order](openarm-order.json) deliberately omits grippers. [MuJoCo's addresses](openarm-layout.json) skip two position slots after the left arm and one actuator slot. [The injected adapter](openarm-injected.json) copies each actuator address to `qpos`. The right-arm search finds joint 2 moving joint 1, with a 40.301° orientation error. A second injection assigns consecutive indices 0–13, producing 106.879 mm and 57.296° at joint 6. These are constructed integration mistakes. Both correct paths pass all seven probes.

The CSV records the peak normalized sample for each search and the endpoint for each prescribed move. The top joint of a passing search can vary with floating-point noise. All peak and endpoint errors remain available through the Python API.

### Independent check

For **2,911 retained H2 and OpenArm samples** the verification code recomputes URDF poses with Pinocchio and the candidate with full assets and `mj_forward`. It checks both tip positions and the relative rotation angle using `pin.log3`. Largest differences from JointProbe were 1.67 × 10⁻¹³ mm for reference position, 0 mm for candidate position and 1.43 × 10⁻¹⁴ degrees for the angle. This cross-check reuses the same candidate simulator, supplied mapping and inputs. It excludes G1. It only checks the calculations.

## Three existing tools on the same H2 pair

Run `bash bench/baselines.sh` on Linux after `python bench/download.py --full`. The [script](baselines.sh) downloads and runs the pinned Python tools unmodified after verifying their hashes. Read it first. It expects discrepancy exit codes for both snapshots and prints the detailed reports. When the OpenArm files are present, it also runs [the original and expanded OpenArm comparison](AUDIT.md#openarm-with-rtc-framework).

| Tool | Base | Proposed | What the comparison tells us |
| --- | --- | --- | --- |
| [urdf2any compare_mjcf](https://github.com/syundo0730/urdf2any/blob/b103edd8ca6d3fa7ae0caabaff6aaee154e0b28e/tools/compare_mjcf.py) | 2 differences | Same 2 | Floating base and number of degrees of freedom. These are third-party XMLs, outside the primary converter regression use case |
| [Unitree drift auditor](https://github.com/zbrteamo/unitree-urdf-mjcf-drift-auditor/blob/0fb82705b5635e9a50ac6e7ef4c3b7b633c5f1da/scripts/audit_urdf_mjcf_drift.py) | Reports 84.9 mm local wrist origin difference | Identical output except file path | Comparing the URDF origin to MJCF joint-local position does not resolve this change to body transforms |
| [RTC Framework](https://github.com/hyujun/rtc-framework/blob/934ac9b6b91ef08c940a66345e8c2b6e42fcb1f0/rtc_tools/rtc_tools/validation/compare_mjcf_urdf.py) | 11 mismatches, both pitch axes displaced 41.0252 mm | 9 mismatches, both pitch discrepancies resolved | Correctly identifies the underlying axis-line displacement. Remaining differences include mass and inertia |
| JointProbe | Both wrists fail a motion test | Both pass that motion test | Produces a named one-joint reproduction, the resulting tip displacement and an offline replay |

RTC Framework is especially useful for understanding the cause. JointProbe adds a motion test that can fail or pass independently of unrelated inertial differences and can replay an actual position index map. The three baselines check different properties. Counts across rows have different meanings. These trials provide no evidence of general superiority across robot families.
