"""Dev tool: render a grove layout preview PNG (called by generate.py --png).

Panels: top view (culm centerlines projected, one color per clump, ideal grid points), side view
along the rows (canopy interleaving between in-row neighbors), and a shaded mesh close-up of the
lower 3 m of three neighboring clumps (culms, stumps, branches).
"""

from __future__ import annotations

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from mpl_toolkits.mplot3d.art3d import Poly3DCollection  # noqa: E402

from .branches import build_branch_mesh  # noqa: E402
from .mesh import build_culm_mesh  # noqa: E402
from .render_clump import _person, _shade, _tris  # noqa: E402


def render_grove(grove, cfg, out: str, band_top: float = 3.0) -> None:
    clumps = grove.clumps
    cmap = plt.get_cmap("tab10")
    fig = plt.figure(figsize=(20, 17))
    gs = fig.add_gridspec(3, 1, height_ratios=[1.0, 1.25, 1.6])

    # ---- top view
    ax = fig.add_subplot(gs[0])
    for k, cl in enumerate(clumps):
        col = cmap(k % 10)
        for c in cl.culms:
            if c.is_stump:
                ax.plot(c.base_position[1], c.base_position[0], "s", color=(0.45, 0.35, 0.22), ms=3)
                continue
            p = c.point(np.linspace(0, c.top_s, 20))
            ax.plot(p[:, 1], p[:, 0], color=col, lw=0.6, alpha=0.8)
            ax.plot(c.base_position[1], c.base_position[0], "o", color=col, ms=2)
    for s in grove.sites:
        ax.plot(s.ideal_xy[1], s.ideal_xy[0], "k+", ms=10, mew=1.2)
        if not s.present:
            ax.plot(s.ideal_xy[1], s.ideal_xy[0], "rx", ms=12)
    ax.set_aspect("equal")
    ax.set_xlabel("y (m), along the row")
    ax.set_ylabel("x (m), across rows")
    ax.set_title("Top view: culm centerlines base to tip (color = clump), + = ideal grid point, brown = stumps")

    # ---- side view along the rows (look along -x): canopy interleaving
    ax = fig.add_subplot(gs[1])
    r0 = [cl for cl in clumps if cl.extra.get("row", 0) == min(c.extra.get("row", 0) for c in clumps)]
    for k, cl in enumerate(r0):
        col = cmap(k % 10)
        for c in cl.culms:
            p = c.point(np.linspace(0, c.top_s, 30))
            ax.plot(p[:, 1], p[:, 2], color=(0.45, 0.35, 0.22) if c.is_stump else col, lw=1.2 if c.is_stump else 0.7)
    ax.add_patch(plt.Rectangle((-1.5, 0), 0.4, 1.75, color=(0.3, 0.35, 0.6)))
    ax.set_aspect("equal")
    ax.set_xlabel("y (m), along the row")
    ax.set_ylabel("z (m)")
    ax.set_title("Side view of the first row (color = clump; blue = 1.75 m person); neighboring canopies interleave without intersecting")

    # ---- mesh close-up of the sensor band for three neighboring clumps of the first row
    ax = fig.add_subplot(gs[2], projection="3d")
    mid = len(r0) // 2
    pick = r0[max(0, mid - 1) : mid + 2]
    allt, allc = [], []
    ctr = np.mean([cl.center for cl in pick], axis=0)
    hy = max(abs(cl.center[1] - ctr[1]) for cl in pick) + 1.6  # half-width along the row: fits three clumps
    for cl in pick:
        for c in cl.culms:
            groups = [(_tris(build_culm_mesh(c, cfg.mesh), c.base_position), (0.45, 0.35, 0.22) if c.is_stump else (0.55, 0.62, 0.45))]
            bm = build_branch_mesh(c, cfg.branches) if cfg.branches is not None else None
            if bm is not None:
                groups.append((_tris(bm, c.base_position), (0.75, 0.55, 0.15)))
            for tris, rgb in groups:
                tris = tris - [ctr[0], ctr[1], 0.0]
                keep = tris[:, :, 2].min(axis=1) < band_top
                keep &= np.abs(tris[:, :, 0]).max(axis=1) < 2.2
                keep &= np.abs(tris[:, :, 1]).max(axis=1) < hy + 0.2
                allt.append(tris[keep])
                allc.append(_shade(tris[keep], rgb))
    ax.add_collection3d(Poly3DCollection(np.concatenate(allt), facecolors=np.concatenate(allc), edgecolor="none", linewidth=0))
    _person(ax, x=1.6, y=-hy + 0.8)
    ax.set_xlim(-2.0, 2.0)
    ax.set_ylim(-hy, hy)
    ax.set_zlim(0, band_top)
    ax.set_box_aspect((4.0, 2 * hy, band_top))
    ax.view_init(elev=14, azim=-25)
    ax.set_xlabel("x (m)")
    ax.set_ylabel("y (m)")
    ax.set_zlabel("z (m)")
    ax.set_title(f"Sensor band 0-{band_top:g} m, three neighboring clumps (branches orange)")

    nb = sum(len(c.branches) for cl in clumps for c in cl.culms)
    nl = sum(not c.is_stump for cl in clumps for c in cl.culms)
    fig.suptitle(f"seed {grove.seed}: {len(clumps)} clumps, {nl} culms, {nb} branches "
                 f"(in-row gaps {_gap_text(grove)}, {cfg.layout.between_row_spacing_m:.2f} m between rows)",
                 fontsize=14)
    fig.tight_layout()
    fig.savefig(out, dpi=100)
    plt.close(fig)


def _gap_text(grove) -> str:
    g = [s.extra.get("gap_before_m") for s in grove.sites if s.extra.get("gap_before_m") is not None]
    return f"{min(g):.2f}-{max(g):.2f} m, mean {np.mean(g):.2f}" if g else "n/a"
