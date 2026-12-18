"""Prepare inputs for the headless cmcl demo.

config  <src.config> <map name> <num particles> <out dir>
    copy the map (yaml + png) next to a config derived from <src.config>
benchmark <out dir> [n]
    write two synthetic multi-modal particle sets (x, y, yaw, w) in the CSV
    layout expected by ncore/tst/BenchmarkClustering.cpp:
    <out dir>/<n>/1/particlesA_0.csv and particlesB_0.csv
"""
import json
import os
import shutil
import sys

import numpy as np


def make_config(src, map_name, num_particles, out_dir):
    os.makedirs(out_dir, exist_ok=True)
    data_dir = os.path.dirname(os.path.abspath(src))
    for ext in ("yaml", "png"):
        shutil.copy(os.path.join(data_dir, f"{map_name}.{ext}"), out_dir)
    with open(src, encoding="utf-8") as f:
        cfg = json.load(f)
    cfg["mapPath"] = f"{map_name}.yaml"
    cfg["numParticles"] = int(num_particles)
    cfg["tracking"]["mode"] = False
    path = os.path.join(out_dir, "cmcl.config")
    with open(path, "w", encoding="utf-8") as f:
        json.dump(cfg, f, indent=2)
    print(path)


def particle_set(rng, n, modes):
    idx = rng.integers(len(modes), size=n)
    centers = np.asarray(modes, dtype=float)[idx]
    xy = centers + rng.normal(scale=0.3, size=(n, 2))
    yaw = rng.uniform(-np.pi, np.pi, size=(n, 1))
    w = np.full((n, 1), 1.0 / n)
    return np.hstack([xy, yaw, w])


def make_benchmark(out_dir, n=10000):
    rng = np.random.default_rng(0)
    d = os.path.join(out_dir, str(n), "1")
    os.makedirs(d, exist_ok=True)
    a = particle_set(rng, n, [(1.0, 1.0), (-2.0, 3.0), (4.0, -1.5), (0.0, -4.0)])
    b = particle_set(rng, n, [(1.5, 1.2), (3.0, 3.0), (-3.0, -2.0)])
    np.savetxt(os.path.join(d, "particlesA_0.csv"), a, delimiter=",", fmt="%.6f")
    np.savetxt(os.path.join(d, "particlesB_0.csv"), b, delimiter=",", fmt="%.6f")
    print(d)


def main():
    if len(sys.argv) >= 6 and sys.argv[1] == "config":
        make_config(*sys.argv[2:6])
    elif len(sys.argv) >= 3 and sys.argv[1] == "benchmark":
        make_benchmark(sys.argv[2], *(int(v) for v in sys.argv[3:4]))
    else:
        sys.exit(__doc__)


if __name__ == "__main__":
    main()
