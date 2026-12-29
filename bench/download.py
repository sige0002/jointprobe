"""Download only the benchmark inputs, from pinned revisions, verifying their hashes."""

import argparse
import hashlib
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from urllib.parse import quote
from urllib.request import urlopen

ROS = "unitreerobotics/unitree_ros/be7cab11443e37044c0b548a1073b0012f411133/robots/"
MUJOCO = "unitreerobotics/unitree_mujoco/{}/unitree_robots/h2/"
BASE = "1eb6642e3f3fdfb7fb13a9794fd6a2dd93ea0e7d"
HEAD = "d25dde28a71b87b2818106475264bedd277a0ee2"
OPENARM = "enactic/openarm_mujoco/e7deadedb4efab16f7ae9dae0261bcefc726ae6e/"
DESCRIPTION = "enactic/openarm_description/1717c4fa8948cb8156fb1eea48307f5634a269e2/"
H2_USD = "unitreerobotics/unitree_model/b6a8942b0803b6c137e58cef12beb4b03e4a2fa7/H2/"
NEWTON = "newton-physics/newton-assets/aec0b5b63528862ffb39235b5c6784d0d2f66ef4/"
LIMX = "limxdynamics/humanoid-description/cfbacf6a8bf0e52f7fac98dcd34eedac0b9e9d30/"
BENCH = Path(__file__).resolve().parent


def upstream(name):
    if name == "openarm.urdf":
        return DESCRIPTION + "assets/robot/openarm_v2.0/urdf/example/v2.urdf"
    if name.startswith("oa/"):
        return OPENARM + name[3:]
    if name.startswith("g1_"):
        return ROS + "g1_description/" + name
    if name.startswith("ref/"):
        return ROS + "h2_description/" + name[4:].removeprefix("meshes/")
    if name.startswith("meshes/"):
        return MUJOCO.format(BASE) + name
    return MUJOCO.format({"before.xml": BASE, "proposed.xml": HEAD}[name]) + "h2_mujoco.xml"


def source_url(name):
    if name.startswith("assets/unitree_h2/"):
        suffix = name.removeprefix("assets/unitree_h2/")
        return "https://media.githubusercontent.com/media/" + quote(H2_USD + suffix)
    if name.startswith("assets/"):
        base = LIMX if name.startswith("assets/HU_") else NEWTON
        source = base + name.removeprefix("assets/")
    else:
        source = upstream(name)
    return "https://raw.githubusercontent.com/" + quote(source)


def get(job):
    destination, name, sha = job
    path = destination / name
    if path.is_file():
        if hashlib.sha256(path.read_bytes()).hexdigest() != sha:
            raise ValueError(f"Existing file has the wrong checksum. Check {path}.")
        return
    url = source_url(name)
    for trial in range(3):
        try:
            with urlopen(url, timeout=45) as response:
                data = response.read()
            break
        except OSError:
            if trial == 2:
                raise
            time.sleep(1 + trial)
    if hashlib.sha256(data).hexdigest() != sha:
        raise ValueError(f"Unexpected SHA-256 for {name} from {url}")
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("xb") as stream:
        stream.write(data)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--full", action="store_true", help="Include H2 assets and OpenArm V2")
    parser.add_argument("--usd", action="store_true", help="Include the five H2 USD layers")
    parser.add_argument("--suite", action="store_true", help="Include all USD benchmark assets")
    parser.add_argument("--dest", type=Path, default=BENCH / "input")
    args = parser.parse_args()
    jobs = []
    for line in (BENCH / "models.sha256").read_text().splitlines():
        sha, name = line.split("  ", 1)
        if args.full or not name.startswith(("oa/", "openarm", "meshes/", "ref/meshes/")):
            jobs.append((args.dest, name, sha))
    if args.usd or args.suite:
        for line in (BENCH / "usd.sha256").read_text().splitlines():
            sha, name = line.split("  ", 1)
            if args.suite or name.startswith("assets/unitree_h2/"):
                jobs.append((args.dest, name, sha))
    with ThreadPoolExecutor(4) as pool:
        list(pool.map(get, jobs))
    print(f"Verified {len(jobs)} model files in {args.dest}")
