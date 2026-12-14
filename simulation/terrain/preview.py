"""Dev tool: height-map preview PNG (called by generate.py --png). Top: height relative to base height
(diverging, brown = low, teal = high, grey = base) with grove rows, aisles and clump-base extent.
Bottom: cross-section across the rows at the middle of the grove (shows the ruts)."""

from __future__ import annotations

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402


def render_heightmap(hf, cfg, info: dict, out: str) -> None:
    dz = (hf.z.astype(float) - cfg.base_height_m) * 100.0  # cm
    lim = float(np.abs(dz).max())
    x0, x1, y0, y1 = hf.extent
    fig, (ax, ax2) = plt.subplots(2, 1, figsize=(16, 10), height_ratios=[2.2, 1.0])

    im = ax.imshow(dz.T, origin="lower", extent=(y0, y1, x0, x1), cmap="BrBG", vmin=-lim, vmax=lim,
                   interpolation="nearest", aspect="equal")
    fig.colorbar(im, ax=ax, label="height relative to base (cm)", shrink=0.8)
    for xa in info["aisles_x_m"]:
        ax.axhline(xa, color="0.35", lw=0.8, ls=":")
    if "grove_base_extent" in info:
        gx0, gx1, gy0, gy1 = info["grove_base_extent"]
        ax.add_patch(plt.Rectangle((gy0, gx0), gy1 - gy0, gx1 - gx0, fill=False, ec="0.1", lw=1.2, ls="--"))
    ax.set_xlabel("y (m), along the rows")
    ax.set_ylabel("x (m), across rows")
    ax.set_title(f"Ground height, seed {hf.seed} (dotted = aisle centerlines, dashed = possible clump-base extent)")

    j = hf.shape[0] // 2
    ax2.plot(hf.xs, dz[j], color="0.2", lw=1.0)
    for xa in info["aisles_x_m"]:
        ax2.axvline(xa, color="0.6", lw=0.8, ls=":")
    ax2.set_xlabel("x (m), across rows")
    ax2.set_ylabel("height (cm)")
    ax2.set_title(f"Cross-section at y = {hf.ys[j]:.1f} m")
    ax2.grid(True, color="0.9")
    fig.tight_layout()
    fig.savefig(out, dpi=110)
    plt.close(fig)
