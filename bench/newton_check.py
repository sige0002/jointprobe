"""Cross-check root-relative FK of supported USD assets with Newton on the CPU."""

import csv

import newton
import numpy as np
import warp as wp
from audit_models import H2, HERE, INPUT, USD
from scipy.spatial.transform import Rotation

from jointprobe.audit import _samples
from jointprobe.tree import load_tree


def check(path):
    tree = load_tree(path)
    builder = newton.ModelBuilder()
    builder.add_usd(
        str(path.resolve()),
        load_visual_shapes=False,
        load_static_visual_shapes=False,
        skip_mesh_approximation=True,
    )
    model = builder.finalize(device="cpu")
    state = model.state()
    bodies = [s.split("/")[-1] for s in model.body_label]
    joints = [s.split("/")[-1] for s in model.joint_label]
    assert set(tree.paths) == set(bodies)
    ids = {k: int(model.joint_q_start.numpy()[joints.index(k)]) for k in tree.joints}
    names = [
        k for k in tree.paths if k != tree.root and not tree.coupled.intersection(tree.paths[k])
    ]
    home = {k: max(v.low, min(0.0, v.high)) for k, v in tree.joints.items()}
    steps = {}
    for k, v in tree.joints.items():
        if k not in tree.coupled:
            d = 0.5 if v.unit == "rad" else 0.05
            steps[k] = (max(v.low, home[k] - d), min(v.high, home[k] + d))
    base_idx = bodies.index(tree.root)
    compare_idx = [bodies.index(k) for k in names]
    q = model.joint_q.numpy().copy()
    n = 0
    max_mm = max_deg = 0
    for _, values in _samples(home, steps, None):
        for k, v in values.items():
            q[ids[k]] = v
        model.joint_q.assign(q)
        newton.eval_fk(model, model.joint_q, model.joint_qd, state)
        raw = state.body_q.numpy().astype(float)
        poses = np.broadcast_to(np.eye(4), (len(raw), 4, 4)).copy()
        poses[:, :3, 3] = raw[:, :3]
        poses[:, :3, :3] = Rotation.from_quat(raw[:, 3:]).as_matrix()
        x = np.linalg.inv(poses[base_idx]) @ poses[compare_idx]
        actual = tree.forward(values)
        y = np.stack([actual[k] for k in names])
        error = np.linalg.inv(x) @ y
        mm = 1000 * np.linalg.norm(error[:, :3, 3], axis=1)
        deg = np.degrees(Rotation.from_matrix(error[:, :3, :3]).magnitude())
        n += 1
        max_mm = max(float(mm.max()), max_mm)
        max_deg = max(float(deg.max()), max_deg)
    assert max_mm < 0.01 and max_deg < 0.001
    return path.name, len(names), n, len(names) * n, f"{max_mm:.9f}", f"{max_deg:.9f}"


if __name__ == "__main__":
    wp.set_device("cpu")
    paths = [INPUT / H2[1]] + [
        INPUT / "assets" / USD[key] for key in ("anymal", "seeed", "g1", "h1", "allegro")
    ]
    rows = [check(p) for p in paths]
    with (HERE / "newton.csv").open("w", newline="") as f:
        writer = csv.writer(f, lineterminator="\n")
        writer.writerow(("usd", "frames", "poses", "comparisons", "max_mm", "max_deg"))
        writer.writerows(rows)
