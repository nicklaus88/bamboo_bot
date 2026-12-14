"""Dev tool: render one clump's actual meshes (culms, stumps, branches) to a PNG with matplotlib.

    python -m bamboo_grove.render_clump --config configs/grove_default.yaml --seed 1 --out out/clump_branches.png

Left: whole clump. Right: close-up of the 0-3 m sensor band. Blue box = 1.75 m person stand-in.
"""

from __future__ import annotations

import argparse
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from mpl_toolkits.mplot3d.art3d import Poly3DCollection  # noqa: E402

from .branches import build_branch_mesh  # noqa: E402
from .clump import build_clump  # noqa: E402
from .config import load_config  # noqa: E402
from .mesh import build_culm_mesh  # noqa: E402

LIGHT = np.array([0.4, -0.6, 0.7]) / np.linalg.norm([0.4, -0.6, 0.7])


def _tris(mesh, offset):
    p = mesh.points.astype(float) + offset
    out, k = [], 0
    for n in mesh.face_vertex_counts:
        f = mesh.face_vertex_indices[k : k + n]
        out += [p[[f[0], f[i], f[i + 1]]] for i in range(1, n - 1)]
        k += n
    return np.asarray(out)


def _shade(tris, rgb):
    n = np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0])
    n /= np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-12)
    k = 0.45 + 0.55 * np.abs(n @ LIGHT)
    return np.clip(np.asarray(rgb)[None] * k[:, None], 0, 1)


def _person(ax, x=1.3, y=0.0):
    w, h = 0.2, 1.75
    v = np.array([[x - w, y - w, 0], [x + w, y - w, 0], [x + w, y + w, 0], [x - w, y + w, 0]], float)
    top = v + [0, 0, h]
    faces = [[v[i], v[(i + 1) % 4], top[(i + 1) % 4], top[i]] for i in range(4)] + [list(top)]
    ax.add_collection3d(Poly3DCollection(faces, facecolor=(0.3, 0.35, 0.6), edgecolor="none"))


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--config", required=True)
    ap.add_argument("--seed", type=int, required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--band-top", type=float, default=3.0, help="top of the close-up view (m)")
    args = ap.parse_args(argv)

    cfg = load_config(args.config)
    clump = build_clump(cfg, np.random.default_rng(np.random.SeedSequence(args.seed)), clump_id="Clump")

    groups = []  # (tris, rgb)
    for c in clump.culms:
        rgb = (0.45, 0.35, 0.22) if c.is_stump else (0.55, 0.62, 0.45)
        groups.append((_tris(build_culm_mesh(c, cfg.mesh), c.base_position), rgb))
        bm = build_branch_mesh(c, cfg.branches) if cfg.branches is not None else None
        if bm is not None:
            groups.append((_tris(bm, c.base_position), (0.75, 0.55, 0.15)))

    fig = plt.figure(figsize=(18, 10))
    views = [("Whole clump", 9.5, 4.0, (12, -60)), (f"Sensor band 0-{args.band_top:g} m (branches orange)", args.band_top, 1.6, (12, -60))]
    for k, (title, ztop, half, (el, az)) in enumerate(views):
        ax = fig.add_subplot(1, 2, k + 1, projection="3d")
        allt, allc = [], []
        for tris, rgb in groups:
            keep = tris[:, :, 2].min(axis=1) < ztop
            if k == 1:
                keep &= (np.abs(tris[:, :, :2]).max(axis=(1, 2)) < half + 0.5)
            allt.append(tris[keep])
            allc.append(_shade(tris[keep], rgb))
        ax.add_collection3d(Poly3DCollection(np.concatenate(allt), facecolors=np.concatenate(allc), edgecolor="none", linewidth=0))
        _person(ax, x=half * 0.85 if k == 1 else 1.6, y=-half * 0.6 if k == 1 else -1.0)
        ax.set_xlim(-half, half)
        ax.set_ylim(-half, half)
        ax.set_zlim(0, ztop)
        ax.set_box_aspect((2 * half, 2 * half, ztop))
        ax.view_init(elev=el, azim=az)
        ax.set_title(title)
        ax.set_xlabel("x (m)")
        ax.set_ylabel("y (m)")
        ax.set_zlabel("z (m)")

    gt = clump.ground_truth()
    nb = sum(len(c.branches) for c in clump.culms)
    fig.suptitle(f"seed {args.seed}: {gt['culm_count']} culms + {gt['stump_count']} stumps, {nb} branches below "
                 f"{cfg.branches.max_height_m if cfg.branches else 0:g} m  (blue = 1.75 m person stand-in)")
    Path(args.out).parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(args.out, dpi=110, bbox_inches="tight")
    print(f"wrote {args.out}")


if __name__ == "__main__":
    main()
